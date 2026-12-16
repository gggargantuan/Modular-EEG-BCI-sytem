/*
   ESP32-C3 Virtual ADS131M08 Simulator - BLE version
   --------------------------------------------------
   Same acquisition as before (8 channels, 250 Hz, 250-frame double buffer),
   but the data is sent over Bluetooth Low Energy instead of USB serial.

   *** CHANGE THE DEVICE NAME HERE ***
   This is the name you will see in the Bluetooth picker.
*/
#define DEVICE_NAME "ESP32-C3"

/*
   Packet format (one BLE notification = one frame = 24 bytes):
     8 channels x signed 24-bit little-endian, value in microvolts
   Decode example: v = b0 | (b1 << 8) | (b2 << 16); if (v & 0x800000) v -= 0x1000000;
*/

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// =====================================================
// SETTINGS
// =====================================================

#define SAMPLE_RATE_HZ       250
#define CHANNELS             8
#define ADC_PIN              0
#define SERIAL_BAUD          500000

// Set to 1 to also print the old CSV lines over USB (slows BLE sending).
#define SERIAL_OUTPUT        0

#define FRAMES_PER_BUFFER    250

#define VREF                 2.5
#define PGA                  24

#define MAX24                8388607L
#define MIN24               -8388608L

#define ADC_SCALE            32

// Custom UUIDs (random values, you may replace them with your own)
#define SERVICE_UUID         "12345678-1234-5678-1234-56789abcdef0"
#define CHAR_UUID            "12345678-1234-5678-1234-56789abcdef1"

// =====================================================
// DOUBLE BUFFER
// =====================================================

int32_t buffers[2][FRAMES_PER_BUFFER][CHANNELS];

volatile uint8_t  writeBuffer = 0;
volatile uint16_t writeFrame  = 0;
volatile bool bufferReady[2] = { false, false };

// =====================================================
// TIMING
// =====================================================

const uint32_t SAMPLE_PERIOD_US = 1000000UL / SAMPLE_RATE_HZ;

// BLE sending runs slightly faster than acquisition (90 % of the period)
// so the reader always catches up and the buffers do not overflow.
const uint32_t TX_PERIOD_US = SAMPLE_PERIOD_US * 9 / 10;

uint32_t nextSampleUs = 0;

uint32_t sampleCounter   = 0;
uint32_t overflowCounter = 0;

// =====================================================
// BLE
// =====================================================

BLEServer*         bleServer = nullptr;
BLECharacteristic* dataChar  = nullptr;
volatile bool      deviceConnected = false;

class ServerCallbacks : public BLEServerCallbacks
{
  void onConnect(BLEServer* server) override
  {
    deviceConnected = true;
  }

  void onDisconnect(BLEServer* server) override
  {
    deviceConnected = false;
    // allow a new connection
    BLEDevice::startAdvertising();
  }
};

void setupBle()
{
  BLEDevice::init(DEVICE_NAME);

  // Ask for a larger MTU so a 24-byte frame fits in one notification.
  // Needs MTU >= 27. The final value is negotiated with the browser.
  BLEDevice::setMTU(185);

  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new ServerCallbacks());

  BLEService* service = bleServer->createService(SERVICE_UUID);

  dataChar = service->createCharacteristic(
    CHAR_UUID,
    BLECharacteristic::PROPERTY_NOTIFY
  );
  dataChar->addDescriptor(new BLE2902());

  service->start();

  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
}

// =====================================================
// 24-BIT LIMIT
// =====================================================

int32_t clamp24(int32_t value)
{
  if (value > MAX24) return MAX24;
  if (value < MIN24) return MIN24;
  return value;
}

// =====================================================
// ADC -> uV CONVERSION (unchanged)
// =====================================================

long adcToMicrovoltInt(int32_t adc)
{
  const long fullScale_uV = (long)(VREF * 1000000.0 / PGA);
  return (long)(((int64_t)adc * fullScale_uV) / MAX24);
}

// =====================================================
// NOISE SOURCE + CHANNELS (unchanged)
// =====================================================

int32_t readNoiseSource()
{
  int32_t adc = analogRead(ADC_PIN);
  adc -= 2048;
  return adc;
}

void generateChannels(int32_t *channel)
{
  int32_t base = readNoiseSource();

  sampleCounter++;

  for (uint8_t ch = 0; ch < CHANNELS; ch++)
  {
    int32_t gain  = ADC_SCALE + ch * 2;
    int32_t value = base * gain;

    int32_t variation = ((sampleCounter * (ch + 3)) % 31) - 15;
    variation *= 8;

    value += variation;
    channel[ch] = clamp24(value);
  }
}

// =====================================================
// ACQUIRE ONE FRAME (unchanged)
// =====================================================

void acquireFrame()
{
  if (bufferReady[writeBuffer])
  {
    overflowCounter++;
    return;
  }

  int32_t channel[CHANNELS];
  generateChannels(channel);

  for (uint8_t ch = 0; ch < CHANNELS; ch++)
    buffers[writeBuffer][writeFrame][ch] = channel[ch];

  writeFrame++;

  if (writeFrame >= FRAMES_PER_BUFFER)
  {
    bufferReady[writeBuffer] = true;
    writeBuffer ^= 1;
    writeFrame = 0;
  }
}

// =====================================================
// SEND ONE FRAME
// =====================================================

void sendFrame(int32_t *raw)
{
  if (SERIAL_OUTPUT)
  {
    for (uint8_t ch = 0; ch < CHANNELS; ch++)
    {
      Serial.print(adcToMicrovoltInt(raw[ch]));
      if (ch < CHANNELS - 1) Serial.print(",");
    }
    Serial.println();
  }

  if (!deviceConnected) return;

  uint8_t packet[CHANNELS * 3];

  for (uint8_t ch = 0; ch < CHANNELS; ch++)
  {
    int32_t v = clamp24(adcToMicrovoltInt(raw[ch]));

    packet[ch * 3 + 0] = (uint8_t)(v & 0xFF);
    packet[ch * 3 + 1] = (uint8_t)((v >> 8) & 0xFF);
    packet[ch * 3 + 2] = (uint8_t)((v >> 16) & 0xFF);
  }

  dataChar->setValue(packet, sizeof(packet));
  dataChar->notify();
}

// =====================================================
// TRANSMIT (paced, one frame per TX period)
// =====================================================

void transmitBuffer()
{
  static uint8_t  readBuffer = 0;
  static uint16_t readFrame  = 0;
  static bool     sending    = false;
  static uint32_t nextTxUs   = 0;

  // Nobody connected and not mid-buffer: discard finished buffers
  // so acquisition never stalls.
  if (!deviceConnected && !sending)
  {
    bufferReady[0] = false;
    bufferReady[1] = false;
    return;
  }

  if (!sending)
  {
    if (bufferReady[readBuffer])
    {
      // use this buffer
    }
    else if (bufferReady[readBuffer ^ 1])
    {
      readBuffer ^= 1;
    }
    else
    {
      return;
    }

    sending   = true;
    readFrame = 0;
    nextTxUs  = micros();
  }

  if ((int32_t)(micros() - nextTxUs) < 0)
    return;

  nextTxUs += TX_PERIOD_US;

  sendFrame(buffers[readBuffer][readFrame]);
  readFrame++;

  if (readFrame >= FRAMES_PER_BUFFER)
  {
    bufferReady[readBuffer] = false;
    readBuffer ^= 1;
    sending = false;
  }
}

// =====================================================
// SETUP
// =====================================================

void setup()
{
  if (SERIAL_OUTPUT)
    Serial.begin(SERIAL_BAUD);

  pinMode(ADC_PIN, INPUT);
  analogReadResolution(12);

  setupBle();

  delay(500);
  nextSampleUs = micros();
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop()
{
  uint32_t now = micros();

  if ((int32_t)(now - nextSampleUs) >= 0)
  {
    nextSampleUs += SAMPLE_PERIOD_US;

    acquireFrame();

    if ((int32_t)(now - nextSampleUs) > (int32_t)(SAMPLE_PERIOD_US * 4))
      nextSampleUs = now + SAMPLE_PERIOD_US;
  }

  transmitBuffer();
}