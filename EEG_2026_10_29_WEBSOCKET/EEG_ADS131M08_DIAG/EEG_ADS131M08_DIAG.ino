// Experimental direct WebSocket buffer mode: 14-byte reserved WS header.
// Auto format: <=1000 Hz 24-bit/17 samples, 2000 Hz 24-bit/36, 4000 Hz 16-bit/50.
// No changes to arduinoWebSockets library or browser protocol.
/* XIAO ESP32-C3 + ADS131M08, 8x24-bit binary WebSocket
   Requires Arduino ESP32 core and WebSocketsServer (arduinoWebSockets) library.
   WebSocket port 81. STA IP printed to Serial; AP uses 192.168.4.1.
   Pins: SCLK=4 MISO=5 MOSI=6 CS=7 DRDY=3 SYNC/RESET=1.
   Boot: Fs=250 Hz, PGA=1x on all channels; SPI=4 MHz.
   WebSocket commands: PING, GET, START, STOP, REPORT, SET <fs> <batch> <buffers> 0 0,
                       GAIN GET, GAIN ALL <gain>, GAIN CH1..CH8 <gain>.
   Nonblocking v2: mutex never sleeps in acquisition/network path.
   SET/GAIN/DC mask DRDY interrupt during ADC register access.
   NOTE: Experimental firmware. Verify physical pinout, sample sequencing, and
   Wi-Fi performance before using in any critical application.
*/
#include <Arduino.h>
#include <math.h>
#include <SPI.h>
#include <WiFi.h>
#include <WebSocketsServer.h>
#include <freertos/FreeRTOS.h>
#include <soc/spi_struct.h>
#include <soc/soc.h>
#include <soc/gpio_reg.h>
#include <esp_cpu.h>
#include <esp_timer.h>

#define USE_AP_MODE 1
// 0: WiFi+WebSocket only; 1: plus SPI/ADC init; 2: plus DRDY/ADC task
#define TEST_STAGE 2
#define AP_SSID "EEG-ESP32"
#define AP_PASS "eeg12345"

#define WIFI_SSID "SSID"  // CHANGE: exact hotspot SSID
#define WIFI_PASS "password" // CHANGE: exact hotspot password
constexpr int SCLK_PIN=4,MISO_PIN=5,MOSI_PIN=6,CS_PIN=7,DRDY_PIN=3,RESET_PIN=1;
constexpr uint32_t SPI_HZ=4000000;
constexpr uint8_t MAX_BUFS=32;
// WS binary application payload <= 1024 bytes; 16-bit only at 4000 Hz.
constexpr uint16_t MAX_BATCH=50;
constexpr size_t WS_HEADROOM=14; // arduinoWebSockets sendFrame(headerToPayload=true)
constexpr uint16_t autoBatch(uint16_t rate){return rate>=4000 ? 50 : (rate>=2000 ? 36 : 17);}
constexpr uint8_t bitsForFs(uint16_t rate){return rate>=4000 ? 16 : 24;}
constexpr size_t sampleBytesForFs(uint16_t rate){return rate>=4000 ? 20 : 28;}
constexpr uint8_t SETTLING=8;
constexpr size_t FRAME_BYTES=30, HEADER_BYTES=16;
constexpr size_t allocBytes(uint16_t b,uint16_t rate){return WS_HEADROOM+HEADER_BYTES+size_t(b)*sampleBytesForFs(rate);}
// Keep the verified hardware pinout and WebSocket transport unchanged.
constexpr bool INVERT_CH8=true; // PCB CH8 differential inputs routed in reverse
// Boot at 17 samples/packet (492-byte EEG payload).
// Fs=2000 -> 36 samples / 24-bit (1024 bytes); Fs=4000 -> 50 / 16-bit (1016 bytes).
constexpr uint16_t BOOT_BATCH=17;


WebSocketsServer webSocket(81);
// Network diagnostics; no work is performed in an interrupt callback.
uint32_t wsConnectTotal=0, wsDisconnectTotal=0, wifiLossTotal=0;
uint32_t lastWifiCheckMs=0, lastWifiReconnectMs=0;
bool wifiWasConnected=false;
// No ADC FreeRTOS task. DRDY ISR owns SPI2 acquisition.
volatile bool irqAcquiring=false;
volatile uint32_t spiBusyErrors=0, spiTimeouts=0, spiMaxCycles=0;
volatile bool irqArmed=false;
volatile uint32_t drdyEdges=0;
// DRDY intervals in microseconds from monotonic esp_timer; SPI duration in CPU cycles.
// Measured DRDY interval includes GPIO ISR entry latency, not only ADC clock jitter.
// No floating point or serial printing in ISR.
volatile int64_t timingLastEdge=0; // esp_timer_get_time() microseconds
volatile uint32_t timingPeriodCount=0, timingSpiCount=0;
volatile uint64_t timingPeriodSum=0, timingPeriodSq=0;
volatile uint64_t timingSpiSum=0, timingSpiSq=0;
volatile uint32_t timingPeriodMax=0, timingSpiMax=0;

volatile bool adcEnabled=false;
volatile bool wsClientPresent=false;
uint8_t txFrame[FRAME_BYTES]={}, rxFrame[FRAME_BYTES]={};
uint16_t crcPoly=0x1021, fs=250, batch=BOOT_BATCH;
uint8_t dcBlockCode=0; // 0=OFF, 1..15=ADS131M08 DC-block coefficient
uint8_t nBuf=8, gain[8]={1,1,1,1,1,1,1,1};
uint8_t settling=0;
bool running=false; // START explicitly enables DRDY acquisition
uint8_t *pool[MAX_BUFS]={};
enum BufferState:uint8_t {FREE,FILLING,READY,SENDING};
BufferState states[MAX_BUFS]={};
uint8_t readyQueue[MAX_BUFS]={},head=0,tail=0,qCount=0,qPeak=0;
int current=-1;
uint16_t fill=0, sampleNumber=0;
uint32_t packetSequence=0, frames=0, crcErrors=0, crcOK=0, adcMissed=0;
uint32_t bufferDropped=0, sampleDropped=0, sendFailed=0, submitted=0, settlingDiscarded=0;
uint32_t lockDropped=0, queueDiscarded=0, maxSendUs=0;
uint64_t wsDurationSum5s=0;
uint32_t wsDurationCount5s=0, wsDurationMax5s=0;
uint32_t lastDiagMs=0;
uint32_t lastDiagFrames=0,lastDiagMissed=0,lastDiagDropped=0;
uint32_t consumedEdges=0;
uint16_t lastStatus=0;

volatile uint32_t mutexTimeouts=0;
// The Arduino loop is a FreeRTOS task, but ISR never calls FreeRTOS.
// Shared buffer state is protected by brief interrupt masking in loop().

// Hardware SPI2 transfer with 30 bytes in the SPI2 internal 64-byte data_buf.
// SPI2 configuration/pins/clock/mode are initialized using existing Arduino SPI code.
// This routine must ONLY run after the setup SPI transactions completed, and while
// foreground register access is disabled. It never calls Arduino SPI / FreeRTOS.
static inline bool IRAM_ATTR spiReadInIsr(uint8_t out[30]) {
  spi_dev_t *dev = reinterpret_cast<spi_dev_t *>(DR_REG_SPI2_BASE);
  if (dev->cmd.usr || dev->cmd.update) return false;
  // CPU-buffer mode, full-duplex; the existing SPI2 configuration uses Mode 1.
  // Normal ADC read clocks out 30 zero bytes.
  // ESP32-C3 SPI2 uses one combined TX/RX length register.
  dev->ms_dlen.ms_data_bitlen = FRAME_BYTES * 8 - 1;
  for (int i=0;i<8;i++) dev->data_buf[i]=0;
  dev->cmd.update=1;
  uint32_t guard=0;
  while(dev->cmd.update) if(++guard>20000) return false;
  REG_WRITE(GPIO_OUT_W1TC_REG, 1u<<CS_PIN);
  dev->cmd.usr=1;
  guard=0;
  while(dev->cmd.usr) {
    if(++guard>200000){ REG_WRITE(GPIO_OUT_W1TS_REG, 1u<<CS_PIN); return false; }
  }
  REG_WRITE(GPIO_OUT_W1TS_REG, 1u<<CS_PIN);
  for(int i=0;i<7;i++) {
    uint32_t w=dev->data_buf[i];
    out[4*i]=uint8_t(w);out[4*i+1]=uint8_t(w>>8);
    out[4*i+2]=uint8_t(w>>16);out[4*i+3]=uint8_t(w>>24);
  }
  uint32_t w=dev->data_buf[7];out[28]=uint8_t(w);out[29]=uint8_t(w>>8);
  return true;
}

static uint16_t IRAM_ATTR crcIsr(const uint8_t *p,size_t n){
  uint16_t c=0xffff,poly=crcPoly;
  for(size_t i=0;i<n;i++){
    c^=uint16_t(p[i])<<8;
    for(int b=0;b<8;b++) c=(c&0x8000)?uint16_t((c<<1)^poly):uint16_t(c<<1);
  }
  return c;
}
uint16_t crc16(const uint8_t *p,size_t n){uint16_t c=0xffff;for(size_t i=0;i<n;i++){c^=uint16_t(p[i])<<8;for(int b=0;b<8;b++)c=(c&0x8000)?uint16_t((c<<1)^crcPoly):uint16_t(c<<1);}return c;}
void spiFrame(uint16_t command){memset(txFrame,0,FRAME_BYTES);txFrame[0]=command>>8;txFrame[1]=command&255;SPI.beginTransaction(SPISettings(SPI_HZ,MSBFIRST,SPI_MODE1));digitalWrite(CS_PIN,LOW);SPI.transferBytes(txFrame,rxFrame,FRAME_BYTES);digitalWrite(CS_PIN,HIGH);SPI.endTransaction();}
uint16_t regRead(uint8_t addr){spiFrame(uint16_t(0xA000)|(uint16_t(addr&63)<<7));spiFrame(0);return (uint16_t(rxFrame[0])<<8)|rxFrame[1];}
void regWrite(uint8_t addr,uint16_t val){memset(txFrame,0,FRAME_BYTES);uint16_t cmd=uint16_t(0x6000)|(uint16_t(addr&63)<<7);txFrame[0]=cmd>>8;txFrame[1]=cmd;txFrame[3]=val>>8;txFrame[4]=val;SPI.beginTransaction(SPISettings(SPI_HZ,MSBFIRST,SPI_MODE1));digitalWrite(CS_PIN,LOW);SPI.transferBytes(txFrame,rxFrame,FRAME_BYTES);digitalWrite(CS_PIN,HIGH);SPI.endTransaction();}
uint8_t gainCode(unsigned g){for(uint8_t i=0;i<8;i++)if(g==(1u<<i))return i;return 0xff;}
// Verified diagnostic register map: CLOCK=0x03; GAIN1=0x04; GAIN2=0x05.
bool rateConfig(uint16_t rate){
  uint8_t osr;switch(rate){case 250:osr=7;break;case 500:osr=6;break;case 1000:osr=5;break;case 2000:osr=4;break;case 4000:osr=3;break;default:return false;}
  uint16_t old=regRead(0x03),target=(old&~uint16_t(0x001f))|(uint16_t(osr)<<2)|2u;
  if(target!=old)regWrite(0x03,target);
  uint16_t readback=regRead(0x03);Serial.printf("[FS] %u CLOCK expected=%04X actual=%04X %s\n",rate,target,readback,readback==target?"PASS":"FAIL");
  if(readback!=target)return false;fs=rate;settling=SETTLING;return true;
}
bool gainConfig(int channel,unsigned newGain){
  uint8_t code=gainCode(newGain);if(code>7||channel<-1||channel>7)return false;
  uint16_t r[2]={regRead(0x04),regRead(0x05)},target[2]={r[0],r[1]};
  for(int ch=0;ch<8;ch++)if(channel<0||channel==ch){int ix=ch/4,shift=(ch%4)*4;target[ix]=(target[ix]&~uint16_t(7u<<shift))|uint16_t(code<<shift);}
  for(int i=0;i<2;i++)if(target[i]!=r[i])regWrite(0x04+i,target[i]);
  bool ok=(regRead(0x04)==target[0]&&regRead(0x05)==target[1]);
  if(ok){for(int ch=0;ch<8;ch++)gain[ch]=uint8_t(1u<<((target[ch/4]>>((ch%4)*4))&7));settling=SETTLING;}
  Serial.printf("[PGA] GAIN1=%04X GAIN2=%04X %s\n",target[0],target[1],ok?"PASS":"FAIL");return ok;
}
// ADS131M08 CD_TH_LSB / THRSHLD_LSB (0x08), bits 3:0 = DCBLOCK.
// Preserve current-detect threshold bits. ADC task MUST be paused by caller.
bool dcBlockConfig(uint8_t code){
  if(code>15)return false;
  uint16_t old=regRead(0x08);
  uint16_t target=(old & uint16_t(0xFFF0)) | code;
  if(target!=old)regWrite(0x08,target);
  uint16_t actual=regRead(0x08);
  bool ok=(actual==target);
  if(ok){dcBlockCode=code;settling=SETTLING;}
  Serial.printf("[DC] code=%u expected=%04X actual=%04X %s\n",code,target,actual,ok?"PASS":"FAIL");
  return ok;
}
void discardPending(){
  for(uint8_t i=0;i<nBuf;i++)states[i]=FREE;
  head=tail=qCount=0;current=-1;fill=0;
}
void IRAM_ATTR initMessage(uint8_t idx){
  uint8_t *p=pool[idx]+WS_HEADROOM;for(int i=0;i<HEADER_BYTES;i++)p[i]=0;
  p[0]=0xcc;p[1]=0x34;p[2]=uint8_t(batch);p[3]=bitsForFs(fs);
  uint32_t seq=packetSequence++;for(int i=0;i<4;i++)p[4+i]=uint8_t(seq>>(8*i));
  uint32_t skipped=adcMissed+sampleDropped;for(int i=0;i<4;i++)p[8+i]=uint8_t(skipped>>(8*i));
  p[12]=uint8_t(fs);p[13]=uint8_t(fs>>8);p[14]=0;p[15]=1;
}
void IRAM_ATTR queueSample(const uint8_t *adc){
  if(!running)return;
  if(current<0){
    for(uint8_t i=0;i<nBuf;i++)if(states[i]==FREE){
      current=i;states[i]=FILLING;fill=0;initMessage(i);break;
    }
  }
  if(current<0 && qCount>0){
    // Real-time overflow policy: discard oldest READY batch, never SENDING.
    uint8_t old=readyQueue[head];head=(head+1)%nBuf;--qCount;
    states[old]=FILLING;current=old;fill=0;
    ++queueDiscarded;sampleDropped+=batch;bufferDropped+=batch;
    initMessage(old);
  }
  if(current<0){++sampleDropped;++bufferDropped;return;}
  uint8_t *p=pool[current]+WS_HEADROOM+HEADER_BYTES+size_t(fill)*sampleBytesForFs(fs);
  p[0]=0xaa;p[1]=0x55;
  const uint16_t ctr=sampleNumber;
  p[2]=uint8_t(ctr);p[3]=uint8_t(ctr>>8);
  for(int ch=0;ch<8;ch++){
    const uint8_t *a=adc+3+ch*3;
    uint8_t *out=p+4+ch*3;
    uint32_t u=(uint32_t(a[0])<<16)|(uint32_t(a[1])<<8)|uint32_t(a[2]);
    if(INVERT_CH8 && ch==7){
      // Two's-complement negate in 24 bits, including the -2^23 edge case.
      u=(0u-u)&0xFFFFFFu;
    }
    if(fs>=4000){
      // Truncate 8 LSBs: preserve sign and the 16 MSBs of the signed ADC code.
      // Browser converts back to ADC-code units by multiplying by 256.
      out=p+4+ch*2;
      out[0]=uint8_t(u>>8);out[1]=uint8_t(u>>16);
    }else{
      out[0]=uint8_t(u);out[1]=uint8_t(u>>8);out[2]=uint8_t(u>>16);
    }
  }
  if(++fill==batch){
    states[current]=READY;
    readyQueue[tail]=uint8_t(current);tail=(tail+1)%nBuf;
    ++qCount;if(qCount>qPeak)qPeak=qCount;
    current=-1;fill=0;
  }
}


void ARDUINO_ISR_ATTR drdyISR(){
  int64_t entryUs=esp_timer_get_time();
  ++drdyEdges;
  if(irqArmed && running && adcEnabled){
    // A pause/START resets the reference so it is not mistaken for jitter.
    if(timingLastEdge){
      const int64_t elapsedUs=entryUs-timingLastEdge;
      // A pause/restart resets timingLastEdge; retain long intervals for diagnostics.
      if (elapsedUs>0 && elapsedUs<=UINT32_MAX) {
        const uint32_t period=(uint32_t)elapsedUs;
        ++timingPeriodCount;
        timingPeriodSum+=period;
        timingPeriodSq+=uint64_t(period)*period;
        if(period>timingPeriodMax)timingPeriodMax=period;
      }
    }
    timingLastEdge=entryUs;
  }
  if(!irqArmed || !running || !adcEnabled) return;
  // Single-core: ISR cannot overlap itself; guard flags detect reentry.
  if(irqAcquiring){++spiBusyErrors;++adcMissed;++sampleNumber;return;}
  irqAcquiring=true;
  uint8_t local[FRAME_BYTES];
  uint32_t t0=esp_cpu_get_cycle_count();
  bool ok=spiReadInIsr(local);
  uint32_t cycles=esp_cpu_get_cycle_count()-t0;
  if(cycles>spiMaxCycles)spiMaxCycles=cycles;
  ++timingSpiCount;
  timingSpiSum+=cycles;
  timingSpiSq+=uint64_t(cycles)*cycles;
  if(cycles>timingSpiMax)timingSpiMax=cycles;
  if(!ok){++spiTimeouts;++adcMissed;++sampleNumber;irqAcquiring=false;return;}
  ++frames;
  lastStatus=(uint16_t(local[0])<<8)|local[1];
  uint16_t actual=(uint16_t(local[27])<<8)|local[28];
  if(actual!=crcIsr(local,27)){++crcErrors;++sampleNumber;irqAcquiring=false;return;}
  ++crcOK;++sampleNumber;
  if(settling){--settling;++settlingDiscarded;irqAcquiring=false;return;}
  if(wsClientPresent)queueSample(local);
  irqAcquiring=false;
}

// STOP and config require the DRDY ISR to be completely disabled before
// foreground Arduino SPI accesses the shared SPI2 registers.
void stopAcquisition(){
  irqArmed=false;
  detachInterrupt(digitalPinToInterrupt(DRDY_PIN));
  while(irqAcquiring) delayMicroseconds(1);
}
void startAcquisition(){
  if(!adcEnabled || !running)return;
  timingLastEdge=0;
  settling=SETTLING;
  irqArmed=true;
  attachInterrupt(digitalPinToInterrupt(DRDY_PIN),drdyISR,FALLING);
}
bool pauseForConfig(){
  stopAcquisition();
  return true;
}
void resumeAfterConfig(){
  if(running)startAcquisition();
}
void sendConfig(uint8_t id){
  uint16_t f,b;uint8_t nb,dc;bool run;uint32_t err;
  noInterrupts();
  f=fs;b=batch;nb=nBuf;dc=dcBlockCode;run=running;err=crcErrors;
  interrupts();
  char s[200];snprintf(s,sizeof(s),"CONFIG fs=%u batch=%u buffers=%u bits=%u mode=0 max=0 running=%u dc=%u CRC_ERR_total=%lu",f,b,nb,unsigned(bitsForFs(f)),unsigned(run),unsigned(dc),(unsigned long)err);
  webSocket.sendTXT(id,s);
}
void report(uint8_t id){
  uint16_t f;uint32_t dr,fr,mi,ok,err,sett,bd,sd,wsok,wsfail,ld,qd,busy,sendMax;
  uint8_t q,peak;
  noInterrupts();
  f=fs;dr=drdyEdges;fr=frames;mi=adcMissed;ok=crcOK;err=crcErrors;
  sett=settlingDiscarded;bd=bufferDropped;sd=sampleDropped;
  wsok=submitted;wsfail=sendFailed;q=qCount;peak=qPeak;
  ld=lockDropped;qd=queueDiscarded;busy=mutexTimeouts;sendMax=maxSendUs;
  interrupts();
  char s[520];snprintf(s,sizeof(s),"REPORT fs=%u DRDY=%lu SPIframes=%lu missed=%lu CRC_OK_total=%lu CRC_ERR_total=%lu settling_discarded=%lu buffer_drops=%lu sample_drops=%lu WS_submitted=%lu WS_failed=%lu queue=%u queuePeak=%u lockDrop=%lu queueDiscarded=%lu mutexBusy=%lu maxSendUs=%lu SPI_BUSY=%lu SPI_TIMEOUT=%lu SPI_MAX_CYC=%lu",f,(unsigned long)dr,(unsigned long)fr,(unsigned long)mi,(unsigned long)ok,(unsigned long)err,(unsigned long)sett,(unsigned long)bd,(unsigned long)sd,(unsigned long)wsok,(unsigned long)wsfail,q,peak,(unsigned long)ld,(unsigned long)qd,(unsigned long)busy,(unsigned long)sendMax,(unsigned long)spiBusyErrors,(unsigned long)spiTimeouts,(unsigned long)spiMaxCycles);
  webSocket.sendTXT(id,s);
}
void dcReport(uint8_t id){
  uint8_t dc;uint16_t f;
  noInterrupts();
  dc=dcBlockCode;f=fs;interrupts();
  char s[100];snprintf(s,sizeof(s),"DC code=%u fs=%u",unsigned(dc),unsigned(f));
  webSocket.sendTXT(id,s);
}
void gainsReport(uint8_t id){char s[160],*p=s;int n=snprintf(s,sizeof(s),"GAIN");p+=n;for(int ch=0;ch<8;ch++)p+=snprintf(p,sizeof(s)-(p-s)," CH%d=%ux",ch+1,gain[ch]);webSocket.sendTXT(id,s);}
bool resetStream(){noInterrupts();discardPending();interrupts();return true;}
bool applySettings(uint16_t newFs,uint16_t newBatch,uint8_t newCount){
  if(newCount<2||newCount>MAX_BUFS)return false; // browser batch is overridden below
  if(newFs!=250&&newFs!=500&&newFs!=1000&&newFs!=2000&&newFs!=4000)return false;
  // The browser may send its previous batch value; firmware chooses a safe
  // payload size automatically according to the requested ADC sampling rate.
  newBatch=autoBatch(newFs);
  size_t bytes=allocBytes(newBatch,newFs);
  uint8_t *fresh[MAX_BUFS]={};
  for(int i=0;i<newCount;i++){fresh[i]=(uint8_t*)malloc(bytes);if(!fresh[i]){for(int j=0;j<i;j++)free(fresh[j]);return false;}}
  if(!pauseForConfig()){for(int i=0;i<newCount;i++)free(fresh[i]);return false;}
  bool success=rateConfig(newFs);
  if(success){
    // Only loop() invokes callbacks and broadcastBIN(). DRDY ISR is disabled.
    {
      discardPending();
      for(int i=0;i<MAX_BUFS;i++){free(pool[i]);pool[i]=i<newCount?fresh[i]:nullptr;states[i]=FREE;}
      nBuf=newCount;batch=newBatch;
    }
  }
  resumeAfterConfig();
  if(!success)for(int i=0;i<newCount;i++)free(fresh[i]);
  return success;
}
void handleWs(uint8_t id,WStype_t type,uint8_t *payload,size_t len){
  if(type==WStype_CONNECTED){++wsConnectTotal;Serial.printf("[WS] client %u connected clients=%u ip=%s\n",id,webSocket.connectedClients(),WiFi.localIP().toString().c_str());sendConfig(id);return;}
  if(type==WStype_DISCONNECTED){++wsDisconnectTotal;Serial.printf("[WS] client %u disconnected clients=%u\n",id,webSocket.connectedClients());return;}
  if(type!=WStype_TEXT||len>=150)return;
  char c[150];memcpy(c,payload,len);c[len]=0;Serial.printf("[CMD] %s\n",c);
  if(!strcmp(c,"PING")){webSocket.sendTXT(id,"PONG");return;}
  if(!strcmp(c,"GET")){sendConfig(id);return;}
  if(!strcmp(c,"REPORT")){report(id);return;}
  if(!strcmp(c,"GAIN GET")){gainsReport(id);return;}
  if(!strcmp(c,"DC GET")){dcReport(id);return;}
  unsigned newDc=0; char extra;
  if(sscanf(c,"DC %u %c",&newDc,&extra)==1){
    bool ok=false;
    if(newDc<=15 && adcEnabled && pauseForConfig()){
      ok=dcBlockConfig(uint8_t(newDc));
      if(ok)resetStream();
      resumeAfterConfig();
    }
    if(ok){dcReport(id);sendConfig(id);}else webSocket.sendTXT(id,"ERR DC invalid / ADC unavailable");
    return;
  }
  if(!strcmp(c,"STOP")||!strcmp(c,"START")){
    stopAcquisition();
    noInterrupts();discardPending();interrupts();
    running=(!strcmp(c,"START"));
    if(running)startAcquisition();
    sendConfig(id);return;
  }
  unsigned f,b,n,m,x;char tail;
  if(sscanf(c,"SET %u %u %u %u %u %c",&f,&b,&n,&m,&x,&tail)==5){
    bool ok=m==0&&x==0&&f<=65535&&b<=255&&n<=32&&applySettings(f,b,n);
    if(ok){webSocket.sendTXT(id,"SEGMENT settings changed (automatic batch by Fs)");sendConfig(id);}else webSocket.sendTXT(id,"ERR SET invalid / memory / ADC register");return;
  }
  unsigned g,ch;
  int target=-2;
  if(sscanf(c,"GAIN ALL %u %c",&g,&tail)==1)target=-1;
  else if(sscanf(c,"GAIN CH%u %u %c",&ch,&g,&tail)==2&&ch>=1&&ch<=8)target=int(ch)-1;
  if(target!=-2){
    bool ok=false;if(gainCode(g)<8&&pauseForConfig()){
      ok=gainConfig(target,g);resetStream();resumeAfterConfig();
    }
    if(ok){webSocket.sendTXT(id,"SEGMENT gain changed");gainsReport(id);}else webSocket.sendTXT(id,"ERR GAIN invalid / ADC register");return;
  }
  webSocket.sendTXT(id,"ERR unknown command");
}
void fatal(const char *msg){Serial.println(msg);for(;;)delay(1000);}
void setup(){
  Serial.begin(1000000);delay(500);
  Serial.println("\n=== ADS131M08 SPI2 direct DRDY ISR experiment ===");
  // Wi-Fi + WebSocket initialization intentionally copied from WORKING simulator.
#if USE_AP_MODE
  WiFi.mode(WIFI_AP);
  if(!WiFi.softAP(AP_SSID,AP_PASS))fatal("AP failed");
  Serial.print("AP IP: ");Serial.println(WiFi.softAPIP());
#else
  WiFi.mode(WIFI_STA);WiFi.begin(WIFI_SSID,WIFI_PASS);
  uint32_t start=millis();
  while(WiFi.status()!=WL_CONNECTED){delay(250);if(millis()-start>30000)fatal("WiFi timeout; check hotspot settings");}
  Serial.print("STA IP: ");Serial.println(WiFi.localIP());
  WiFi.setAutoReconnect(true); wifiWasConnected=true;
#endif
  WiFi.setSleep(false);webSocket.begin();webSocket.onEvent(handleWs);
  Serial.println("WebSocket ready on port 81");
  Serial.println("[STAGE] Network startup finished");
  size_t bytes=allocBytes(batch,fs);
  for(int i=0;i<nBuf;i++){pool[i]=(uint8_t*)malloc(bytes);if(!pool[i])fatal("Buffer allocation failed");}
  Serial.printf("[STAGE] %d: network initialized, starting ADC hardware init only if stage>=1\n",TEST_STAGE);
#if TEST_STAGE >= 1
  pinMode(CS_PIN,OUTPUT);digitalWrite(CS_PIN,HIGH);
  pinMode(DRDY_PIN,INPUT_PULLUP);
  pinMode(RESET_PIN,OUTPUT);digitalWrite(RESET_PIN,HIGH);
  SPI.begin(SCLK_PIN,MISO_PIN,MOSI_PIN,CS_PIN);
  digitalWrite(RESET_PIN,LOW);delay(10);digitalWrite(RESET_PIN,HIGH);delay(100);
  uint16_t id=regRead(0x00),mode=regRead(0x02);
  crcPoly=(mode&0x0800)?0x8005:0x1021;
  Serial.printf("[ADC] ID=%04X MODE=%04X CRCpoly=%04X\n",id,mode,crcPoly);
  // Fail safely without disabling the already-established network.
  if((id&0xff00)!=0x2800||((mode>>8)&3)!=1){
    Serial.println("[ADC] Invalid ID/MODE; no acquisition, WebSocket still running");
    adcEnabled=false;return;
  }
  if(!rateConfig(250)||!gainConfig(-1,1)){
    Serial.println("[ADC] Register verification failed; WebSocket still running");
    adcEnabled=false;return;
  }
  dcBlockCode=uint8_t(regRead(0x08)&0x000F);
  Serial.printf("[DC] boot code=%u (%s)\n",unsigned(dcBlockCode),dcBlockCode?"ON":"OFF");
#endif
#if TEST_STAGE >= 2
  adcEnabled=true;
  running=false;
  Serial.println("[ADC] Direct SPI2 DRDY ISR armed on START; boot STOPPED");
  Serial.printf("[ADC] Fs=%u PGA=1x bits=%u batch=%u buffers=%u WS_payload=%u bytes\n",
      fs,unsigned(bitsForFs(fs)),batch,nBuf,unsigned(HEADER_BYTES+size_t(batch)*sampleBytesForFs(fs)));
#endif
  Serial.printf("[STAGE] setup complete stage=%d\n",TEST_STAGE);
}
void loop(){
  // Same network ownership as working simulator: only Arduino loop touches WebSocket.
  static int pendingRelease=-1;
  // A buffer that could not be released remains SENDING and is never recycled.
  // Do not process reconfiguration callbacks until this release completes.
  if(pendingRelease>=0){
    {noInterrupts();states[pendingRelease]=FREE;pendingRelease=-1;interrupts();}
  }
  // Maintain station association after a temporary Wi-Fi outage. The server
  // remains owned exclusively by loop(); we do not race begin() with callbacks.
#if !USE_AP_MODE
  if(millis()-lastWifiCheckMs>=1000){
    lastWifiCheckMs=millis();
    bool wifiUp=(WiFi.status()==WL_CONNECTED);
    if(wifiUp!=wifiWasConnected){
      if(!wifiUp){++wifiLossTotal;Serial.printf("[NET] DISCONNECTED count=%lu status=%d\n",(unsigned long)wifiLossTotal,int(WiFi.status()));}
      else{Serial.printf("[NET] RECONNECTED ip=%s rssi=%d\n",WiFi.localIP().toString().c_str(),WiFi.RSSI());}
      wifiWasConnected=wifiUp;
    }
    if(!wifiUp && millis()-lastWifiReconnectMs>=5000){
      lastWifiReconnectMs=millis();
      Serial.println("[NET] WiFi.reconnect() requested");
      WiFi.reconnect();
    }
  }
#endif
  webSocket.loop();
  static bool hadClient=false;
  bool connected=webSocket.connectedClients()>0;
  wsClientPresent=connected;
  if(!connected){
    if(hadClient){resetStream();hadClient=false;}
  }else{
    if(!hadClient){resetStream();hadClient=true;}
    if(running && adcEnabled){
      int idx=-1;size_t size=0;
      noInterrupts();
      if(qCount){
        idx=readyQueue[head];head=(head+1)%nBuf;qCount--;
        states[idx]=SENDING;
        size=HEADER_BYTES+size_t(batch)*sampleBytesForFs(fs);
      }
      interrupts();
      if(idx>=0){
        uint32_t t0=micros();
        // First 14 bytes belong to WebSockets; EEG payload starts at pool[idx]+14.
        // No intermediate per-frame malloc/memcpy in arduinoWebSockets.
        bool ok=webSocket.broadcastBIN(pool[idx],size,true);
        uint32_t duration=micros()-t0;
        // The SENDING buffer remains owned by loop; ADC can only use FREE buffers.
        // Non-blocking: the network task must not wait for the ADC mutex.
        // A successful library return is not a browser delivery acknowledgement.
        if(ok)++submitted;else ++sendFailed;
        if(duration>maxSendUs)maxSendUs=duration;
        wsDurationSum5s+=duration;
        ++wsDurationCount5s;
        if(duration>wsDurationMax5s)wsDurationMax5s=duration;
        noInterrupts();states[idx]=FREE;interrupts();
      }
    }
  }
  // Print three short records per five seconds; never print while holding mutex.
  static uint32_t lastDiagPrintMs=0, loopIterations=0;
  ++loopIterations;
  uint32_t now=millis();
  if(now-lastDiagPrintMs>=5000){
    uint32_t elapsed=now-lastDiagPrintMs;
    lastDiagPrintMs=now;
    uint32_t fr=0,mi=0,drop=0,err=0,wsok=0,wsfail=0,ld=0,qd=0,smax=0,busy=0;
    uint8_t q=0,peak=0; uint16_t rate=0;
    uint32_t pCount=0,sCount=0,pMax=0,sMax=0;
    uint64_t pSum=0,pSq=0,sSum=0,sSq=0;
    const uint32_t cpuMHz=getCpuFrequencyMhz();
    bool snap=true;
    noInterrupts();
    if(snap){
      fr=frames;mi=adcMissed;drop=sampleDropped;err=crcErrors;
      wsok=submitted;wsfail=sendFailed;q=qCount;peak=qPeak;rate=fs;
      ld=lockDropped;qd=queueDiscarded;smax=maxSendUs;busy=mutexTimeouts;
      pCount=timingPeriodCount;pSum=timingPeriodSum;pSq=timingPeriodSq;pMax=timingPeriodMax;
      sCount=timingSpiCount;sSum=timingSpiSum;sSq=timingSpiSq;sMax=timingSpiMax;
      timingPeriodCount=timingSpiCount=0;
      timingPeriodSum=timingPeriodSq=timingSpiSum=timingSpiSq=0;
      timingPeriodMax=timingSpiMax=0;
    }
    interrupts();
    uint32_t loopsPerSec=(uint64_t(loopIterations)*1000u)/elapsed;
    loopIterations=0;
    if(snap){
      Serial.printf("[ADC] Fs=%u frames/5s=%lu missed/5s=%lu CRC=%lu SPI_BUSY=%lu TIMEOUT=%lu\n",
        rate,(unsigned long)(fr-lastDiagFrames),(unsigned long)(mi-lastDiagMissed),(unsigned long)err,
        (unsigned long)spiBusyErrors,(unsigned long)spiTimeouts);
      Serial.printf("[BUF] dropped/5s=%lu lockDrop=%lu discarded=%lu q=%u peak=%u mutexBusy=%lu\n",
        (unsigned long)(drop-lastDiagDropped),(unsigned long)ld,(unsigned long)qd,q,peak,(unsigned long)busy);
      Serial.printf("[WS] sent=%lu fail=%lu maxUs=%lu loop/s=%lu RSSI=%d heap=%u\n",
        (unsigned long)wsok,(unsigned long)wsfail,(unsigned long)smax,
        (unsigned long)loopsPerSec,WiFi.RSSI(),unsigned(ESP.getFreeHeap()));
      Serial.printf("[NET] ws_clients=%u ws_connects=%lu ws_disconnects=%lu wifi_losses=%lu wifi_status=%d ip=%s\n",
          webSocket.connectedClients(),(unsigned long)wsConnectTotal,(unsigned long)wsDisconnectTotal,
          (unsigned long)wifiLossTotal,int(WiFi.status()),WiFi.localIP().toString().c_str());
      Serial.printf("[WS_TIME] n=%lu meanUs=%.2f maxUs5s=%lu\n",
        (unsigned long)wsDurationCount5s,
        wsDurationCount5s?double(wsDurationSum5s)/wsDurationCount5s:0.0,
        (unsigned long)wsDurationMax5s);
      wsDurationSum5s=0;wsDurationCount5s=0;wsDurationMax5s=0;
      // DRDY periods are already in microseconds (esp_timer monotonic clock).
      // SPI durations remain in CPU cycles and are converted in loop().
      // Do not change CPU frequency during a 5-second measurement.
      double pm=pCount?double(pSum)/pCount:0.0;
      double sm=sCount?double(sSum)/sCount:0.0;
      double pv=pCount?fmax(0.0,double(pSq)/pCount-pm*pm):0.0;
      double sv=sCount?fmax(0.0,double(sSq)/sCount-sm*sm):0.0;
      double mhz=cpuMHz?double(cpuMHz):160.0;
      Serial.printf("[TIME] DRDY_n=%lu meanUs=%.3f stdUs=%.3f maxUs=%.3f SPI_n=%lu meanUs=%.3f stdUs=%.3f maxUs=%.3f windowMs=%lu\n",
        (unsigned long)pCount,pm,sqrt(pv),double(pMax),
        (unsigned long)sCount,sm/mhz,sqrt(sv)/mhz,double(sMax)/mhz,(unsigned long)elapsed);
      lastDiagFrames=fr;lastDiagMissed=mi;lastDiagDropped=drop;
    }
  }
  delay(1);
}