# EEG ADS131M08 / ESP32-C3 — спецификация и промени

**Източник:** архивът `EEG_ADS131M08_SPI2_ISR_DRDY_TIMER_FIX_2026_10_18(2).zip`, съдържащ `.ino` и `.html`. Датата на тази преработка е 29.10.2026.

## 1. Предназначение и обхват
Осемканален експериментален EEG/EMG поток от ADS131M08 през XIAO/Waveshare ESP32-C3 към HTML монитор с WebSocket. Не е медицинско изделие. Запазени са нисконивовият SPI2 трансфер и обслужването на DRDY прекъсването; **не е направено физическо тестване на устройството**.

## 2. Хардуер и линии
- Контролер: ESP32-C3; АЦП: ADS131M08, осем диференциални 24-битови канала.
- SPI2: SCLK GPIO4, MISO GPIO5, MOSI GPIO6, CS GPIO7; DRDY GPIO3; RESET GPIO1.
- SPI 4 MHz, mode 1. Логиката за прочит директно в GPIO ISR и CRC16 е запазена.
- Предвидено е инвертиране на канал 8 (`INVERT_CH8=true`), съгласно оригиналното окабеляване.

## 3. Мрежа
- Wi-Fi STA (по подразбиране) с SSID/парола в началото на firmware; опционален AP режим `USE_AP_MODE=1`, SSID `EEG-ESP32`, IP типично 192.168.4.1.
- WebSocket TCP port 81; библиотека `arduinoWebSockets` / `WebSocketsServer.h` (Links2004).
- Сървърът се обслужва само от Arduino `loop()`, не от ISR. Няма TLS (`ws://`, не `wss://`).
- Новата версия отчита Wi-Fi отпадане/възстановяване и използва `WiFi.setAutoReconnect(true)` с ограничени опити за `WiFi.reconnect()` през 5 s при липса на връзка; това не е гаранция за възстановяване на всички TCP сесии.

## 4. Измерване и буфери
- Fs: 250 / 500 / 1000 / 2000 / 4000 Hz.
- 24-битов изход до 2000 Hz, 16-битов при 4000 Hz (изпращат се най-значимите 16 бита от 24-битов код).
- Автоматичен размер на пакет: 17 кадъра при 250/500/1000; 36 при 2000; 50 при 4000 Hz.
- При стартиране: Fs=250 Hz, PGA=1×, 8 буфера, 17 семпъла/пакет, режим STOP; `START` е необходим за семплиране.
- 8 кадъра се изхвърлят при settling след настройка, когато е приложимо.
- До 32 буфера; ISR маркира FREE/FILLING/READY, предаването е само в `loop()`; при препълване се отхвърля най-старият READY блок.

## 5. Двоичен WebSocket пакет (little-endian)
- 16-byte header: offset 0..1 `CC 34`, 2 `sample_count` (uint8), 3 `bits` (16/24), 4..7 `packet_sequence` (uint32), 8..11 `skipped` (uint32), 12..13 `Fs` (uint16), 14 reserve=0, 15 version=1.
- Следващи `sample_count` записи: `AA 55`, uint16 sample counter и 8 подписани канала в little-endian.
- 24-bit запис: 4+8×3 = 28 bytes; 16-bit запис: 4+8×2 = 20 bytes.
- Пример: 250 Hz → 16+17×28 = **492 bytes**; 2000 Hz → **1024 bytes**; 4000 Hz → **1016 bytes**.
- 14 byte предходен headroom се резервира за `arduinoWebSockets` и **не е част от application payload**.
- `skipped` е `adcMissed + sampleDropped`; загубени WS пакети се оценяват допълнително в HTML по `packet_sequence`.

## 6. Команди през WebSocket (текст)
| Команда | Действие |
|---|---|
| `PING` | Ново: отговор `PONG` |
| `GET` | Отговор `CONFIG fs=... batch=... buffers=... bits=... running=... dc=...` |
| `START`, `STOP` | Пускане/спиране на DRDY acquisition; отговор `CONFIG` |
| `REPORT` | Броячи: DRDY, SPIframes, CRC, missed, buffer/WS drops, SPI busy/timeout |
| `SET <fs> <batch> <buffers> 0 0` | Променя Fs/буфери; firmware автоматично избира batch по Fs |
| `GAIN GET` | Четене на канални усилвания |
| `GAIN ALL <gain>`, `GAIN CH<n> <gain>` | PGA настройки, поддържаните стойности са степени на 2 |
| `DC GET`, `DC <code>` | DSP DC-block 0=OFF, 1..15 задава коефициент |

## 7. Тестови етапи
`TEST_STAGE=0`: Wi-Fi + WS; `TEST_STAGE=1`: + SPI/ADS131M08 регистри; `TEST_STAGE=2`: + DRDY acquisition/буфери. Пълното измерване се включва само с `START`.

## 8. HTML клиент
- Оригиналните 8 графики, AGC/мащабиране, хост notch, възстановяване на закъснели пакети, буферна статистика и настройки са запазени.
- Новият `EEG_Monitor_DIAG.html` показва протокол на страницата, предупреждение за HTTPS→WS mixed content, отделни събития OPEN/ERROR/CLOSE с код/clean/duration, 8-s timeout за handshake, `PING` при успешен OPEN, защита от конкуриращи се CONNECT опити.
- `WS_Minimal_Test.html` е малка самостоятелна проба. Отваряй през локален `http://` сървър или `file://`, не през HTTPS визуализация в ChatGPT.

## 9. Допълнителни диагностики във firmware
- `[NET]` при отпаднала/възстановена Wi-Fi връзка.
- На всеки 5 s `[NET] ws_clients=... ws_connects=... ws_disconnects=... wifi_losses=... wifi_status=... ip=...`.
- `[WS]` connected/disconnected включват броя на клиентите; `PING` отговаря `PONG`.
- ISR, SPI2, sample packing, настройките на ADS131M08, CRC, FIFO и графиките са запазени без съществена промяна.

## 10. Приемателни тестове (неизпълнени върху хардуер)
1. `TEST_STAGE=0`: HTTP Upgrade да даде 101; `WS_Minimal_Test.html` да покаже OPEN и PONG.
2. `TEST_STAGE=1`: регистрите ID=2801/MODE=0510 (за конкретната ревизия), FS/PGA PASS; WS OPEN/PONG.
3. `TEST_STAGE=2`: OPEN/PONG в STOP; START при 250 Hz да даде ≈1250 frames/5s и да се получават binary пакети.
4. Изключване/връщане на Wi-Fi: да се появят `[NET] DISCONNECTED/RECONNECTED`, приложението да може да се свърже отново.
5. Проверка на SET за всички Fs, PGA, DC, CRC, seq gaps, dropped counts; тест при 4000 Hz без претенции за гарантиран беззагубен безжичен поток.

## 11. Ограничения
- Няма проведено компилиране с Arduino ESP32 core или проверка върху реалния ESP32-C3 в тази среда.
- Няма доказателство, че предишното `1006` произлиза от firmware; при тестовете има и HTTP 101, и последващо `No route to host`.
- Firmware SSID `123` и паролата от изходния архив са запазени: редактирай за избраната мрежа, преди да се качи.
- Устройството не трябва да се свързва към човек без съответната галванична изолация и входни защити.
