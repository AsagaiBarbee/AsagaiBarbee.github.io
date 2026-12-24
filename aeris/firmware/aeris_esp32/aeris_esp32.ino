// AERIS: fault-tolerant sensor node (ESP32 + 3x BMP280 + 1.54" ST7789 TFT)
//
// - A FreeRTOS sampler task reads three BMP280 sensors at 50 Hz and feeds
//   the fault manager (range, timeout, slew, stuck-at, 2-of-3 voting,
//   recovery hysteresis, failover latency).
// - The sampler is guarded by the ESP32 task watchdog (2 s). If it hangs,
//   the chip resets and reports the reset reason in a $BOOT frame.
// - Telemetry goes to the Raspberry Pi 5 over UART at 10 Hz as ASCII frames
//   protected by CRC-16. The Pi sends commands back, also CRC-protected.
//
// Libraries (Arduino Library Manager): Adafruit BMP280, Adafruit ST7735 and
// ST7789, Adafruit GFX. Board: "ESP32 Dev Module" (Arduino-ESP32 core 2.x or 3.x).
// BMP280 and BME280 boards both work (BME280 humidity is simply unused).
//
// Wiring (see aeris/README.md for the full table):
//   I2C bus 0  SDA 21 / SCL 22 : sensor B (0x76)
//   I2C bus 1  SDA 25 / SCL 26 : sensor C (0x77 or 0x76)
//   I2C bus 1  SDA 32 / SCL 33 : sensor A (0x76 or 0x77), powered from Pi GPIO23
//   Bus 1 is switched between C's pins and A's pins on every access, so A sits
//   on wires of its own: when its power is cut, no other board's pull-ups can
//   back-power it. (C moved off bus 0 because it jammed it when shared with B.)
//   TFT (SPI)  SCL 18, SDA 23, CS 5, DC 4, RES 27, BLK 3V3
//   UART2      TX 17 -> Pi GPIO15 (RXD), RX 16 <- Pi GPIO14 (TXD), GND-GND
//   Fault line GPIO19 -> Pi GPIO24: HIGH while sensor A is out of the vote,
//              so the Pi can time power-cut -> isolation with its own clock

#include <Adafruit_BMP280.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <SPI.h>
#include <Wire.h>
#include <driver/gpio.h>
#include <esp_system.h>
#include <esp_task_wdt.h>

#include "crc16.h"
#include "fault_manager.h"

using namespace aeris;

// ---------- pins and timing ----------
constexpr int kSda0 = 21, kScl0 = 22;
constexpr int kSda1 = 25, kScl1 = 26;  // sensor C
constexpr int kSdaA = 32, kSclA = 33;  // sensor A (also bus 1, own pins)
constexpr int kUartRx = 16, kUartTx = 17;
constexpr int kTftCs = 5, kTftDc = 4, kTftRst = 27;  // SPI: SCK 18, MOSI 23
constexpr int kFaultLinePin = 19;
// Ground-station link. true: frames go over the USB cable to a laptop running
// aeris.py (debug lines start with '#', which aeris.py ignores).
// false: frames go over UART2 (GPIO17/16) to a Raspberry Pi 5.
constexpr bool kLinkOverUsb = true;
HardwareSerial& gLink = kLinkOverUsb ? Serial : Serial2;
constexpr uint16_t kBus1TimeoutMs = 10;  // a dead sensor A must not stall anything
constexpr uint32_t kBaud = 115200;
constexpr uint32_t kSamplePeriodMs = 20;     // 50 Hz
constexpr uint32_t kTelemetryPeriodMs = 100; // 10 Hz
constexpr uint32_t kDisplayPeriodMs = 250;
constexpr uint32_t kWatchdogMs = 2000;
constexpr uint32_t kPiLinkTimeoutMs = 1000;  // Pi pings every 200 ms

TwoWire& bus0 = Wire;
TwoWire& bus1 = Wire1;
SemaphoreHandle_t busMutex[2];
SemaphoreHandle_t dataMutex;

struct Channel {
  const char* name;
  TwoWire* bus;
  int busIndex;
  uint8_t addr;
  uint8_t altAddr;  // tried if nothing answers at addr (0 = none)
  int sda, scl;     // pins this sensor's bus must use
  Adafruit_BMP280 dev;
  volatile bool ready;
};

Channel chans[kSensors] = {
    {"A", &bus1, 1, 0x76, 0x77, kSdaA, kSclA, Adafruit_BMP280(&bus1), false},
    {"B", &bus0, 0, 0x76, 0, kSda0, kScl0, Adafruit_BMP280(&bus0), false},
    {"C", &bus1, 1, 0x77, 0x76, kSda1, kScl1, Adafruit_BMP280(&bus1), false},
};

Adafruit_ST7789 tft(kTftCs, kTftDc, kTftRst);

// ---------- shared state (protected by dataMutex) ----------
FaultManager fm;
Output gOut;
SensorStatus gStat[kSensors];
float gRaw[kSensors] = {NAN, NAN, NAN};

// ---------- software fault injection (set by Pi commands) ----------
enum class Inject : uint8_t { None, Range, Spike, Stuck, Drift, Flicker, Dead };
Inject gInject[kSensors] = {Inject::None, Inject::None, Inject::None};
float gDrift[kSensors] = {0, 0, 0};
Sample gFrozen[kSensors];
bool gFrozenSet[kSensors] = {false, false, false};
uint32_t gFlickerTick[kSensors] = {0, 0, 0};
volatile bool gHang = false;
volatile int gBitflips = 0;
volatile uint32_t gMuteUntil = 0;
volatile uint32_t gLastPingMs = 0;
uint32_t gSeq = 0;
uint32_t gCmdErrors = 0;

// ---------- sensors ----------
// Bus 1 serves two sensors on different pins. Call with busMutex held.
static int gBus1Sda = kSda1, gBus1Scl = kScl1;
static void selectPins(Channel& c) {
  if (c.busIndex != 1 || (c.sda == gBus1Sda && c.scl == gBus1Scl)) return;
  bus1.end();
  bus1.begin(c.sda, c.scl, 400000);
  bus1.setTimeOut(kBus1TimeoutMs);
  gpio_pullup_dis((gpio_num_t)c.sda);  // each board has its own pull-ups
  gpio_pullup_dis((gpio_num_t)c.scl);
  gBus1Sda = c.sda;
  gBus1Scl = c.scl;
}

static bool present(Channel& c) {
  c.bus->beginTransmission(c.addr);
  return c.bus->endTransmission() == 0;
}

// ctrl_meas (0xF4) mode bits are 0b11 only while we have it in normal mode.
// After a power cycle the chip wakes in sleep mode with stale data registers,
// so this is how a reset is detected (the BMP280 driver does not flag it).
static bool inNormalMode(Channel& c) {
  c.bus->beginTransmission(c.addr);
  c.bus->write(0xF4);
  if (c.bus->endTransmission(false) != 0) return false;
  if (c.bus->requestFrom(c.addr, (uint8_t)1) != 1) return false;
  return (c.bus->read() & 0x03) == 0x03;
}

// Genuine BMP280 = 0x58, engineering samples 0x56/0x57, BME280 = 0x60.
static bool beginAnyChip(Channel& c) {
  const uint8_t ids[] = {0x58, 0x60, 0x57, 0x56};
  for (uint8_t id : ids) {
    if (c.dev.begin(c.addr, id)) return true;
  }
  return false;
}

static Sample readChannel(Channel& c) {
  Sample s{false, NAN, NAN};
  if (!c.ready) return s;  // re-init happens in reinitTask, never here
  if (xSemaphoreTake(busMutex[c.busIndex], 0) != pdTRUE) return s;
  selectPins(c);
  if (!present(c) || !inNormalMode(c)) {
    c.ready = false;  // unplugged, unpowered, or power-cycled -> re-initialise
  } else {
    float t = c.dev.readTemperature();
    float p = c.dev.readPressure();
    if (isnan(t) || isnan(p)) {
      c.ready = false;
    } else {
      s = {true, t, p};
    }
  }
  xSemaphoreGive(busMutex[c.busIndex]);
  return s;
}

static void applyInjection(int i, Sample& s) {
  if (!s.fresh) return;
  switch (gInject[i]) {
    case Inject::None:
      break;
    case Inject::Range:
      s.value = 150.0f;
      break;
    case Inject::Spike:
      s.value += 20.0f;
      gInject[i] = Inject::None;  // one sample only
      break;
    case Inject::Stuck:
      if (!gFrozenSet[i]) { gFrozen[i] = s; gFrozenSet[i] = true; }
      s = gFrozen[i];
      break;
    case Inject::Drift:
      gDrift[i] += 0.02f;  // 1 C/s: under the slew limit, so only the voter sees it
      s.value += gDrift[i];
      break;
    case Inject::Flicker:
      if ((gFlickerTick[i]++ / 3) % 2 == 0) s.value = 150.0f;
      break;
    case Inject::Dead:  // sensor goes silent, as if its power were cut
      s.fresh = false;
      s.value = NAN;
      break;
  }
}

static void addToWatchdog() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = kWatchdogMs;
  cfg.idle_core_mask = 0;
  cfg.trigger_panic = true;
  if (esp_task_wdt_init(&cfg) != ESP_OK) esp_task_wdt_reconfigure(&cfg);
#else
  esp_task_wdt_init(kWatchdogMs / 1000, true);
#endif
  esp_task_wdt_add(nullptr);
}

// Highest-priority task: deterministic 50 Hz sampling + fault management.
static void samplerTask(void*) {
  addToWatchdog();
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    if (gHang) {
      // Simulated firmware hang: stop feeding the watchdog.
      for (volatile uint32_t spin = 0;; spin++) {
      }
    }
    Sample s[kSensors];
    for (int i = 0; i < kSensors; i++) s[i] = readChannel(chans[i]);
    uint32_t now = millis();

    xSemaphoreTake(dataMutex, portMAX_DELAY);
    for (int i = 0; i < kSensors; i++) {
      applyInjection(i, s[i]);
      gRaw[i] = s[i].fresh ? s[i].value : NAN;
    }
    gOut = fm.update(now, s);
    for (int i = 0; i < kSensors; i++) gStat[i] = fm.status(i);
    bool aOut = !(gOut.voteMask & 1);
    xSemaphoreGive(dataMutex);
    digitalWrite(kFaultLinePin, aOut ? HIGH : LOW);

    esp_task_wdt_reset();
    vTaskDelayUntil(&last, pdMS_TO_TICKS(kSamplePeriodMs));
  }
}

// Low-priority task: (re)initialises sensors after boot or a power cut.
// The driver's begin() blocks briefly, so it must never run in the sampler.
static void reinitTask(void*) {
  for (;;) {
    for (auto& c : chans) {
      if (c.ready) continue;
      xSemaphoreTake(busMutex[c.busIndex], portMAX_DELAY);
      selectPins(c);
      if (!present(c) && c.altAddr) {  // wired with the other SDO level?
        uint8_t t = c.addr; c.addr = c.altAddr; c.altAddr = t;
      }
      if (present(c) && beginAnyChip(c)) {
        c.dev.setSampling(Adafruit_BMP280::MODE_NORMAL,
                          Adafruit_BMP280::SAMPLING_X1,  // temperature
                          Adafruit_BMP280::SAMPLING_X1,  // pressure
                          Adafruit_BMP280::FILTER_OFF,   // keep raw noise for stuck-at
                          Adafruit_BMP280::STANDBY_MS_1);
        c.ready = true;
      }
      xSemaphoreGive(busMutex[c.busIndex]);
    }
    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

// ---------- UART framing ----------
static void sendFrame(String body) {
  uint16_t crc = crc16_ccitt(reinterpret_cast<const uint8_t*>(body.c_str()), body.length());
  char tail[8];
  snprintf(tail, sizeof(tail), "*%04X", crc);
  String frame = "$" + body + tail;
  if (gBitflips > 0) {  // fault injection: corrupt one bit after the CRC is computed
    gBitflips--;
    int pos = 1 + (gSeq % (body.length() > 1 ? body.length() : 1));
    frame.setCharAt(pos, frame[pos] ^ 0x01);
  }
  gLink.print(frame);
  gLink.print("\r\n");
}

static String fmt(float v) { return isnan(v) ? String("nan") : String(v, 2); }

static const char* resetReasonName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_SW: return "SW";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT: return "WDT";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    default: return "OTHER";
  }
}

static void sendTelemetry() {
  Output o;
  SensorStatus st[kSensors];
  float raw[kSensors];
  xSemaphoreTake(dataMutex, portMAX_DELAY);
  o = gOut;
  for (int i = 0; i < kSensors; i++) { st[i] = gStat[i]; raw[i] = gRaw[i]; }
  xSemaphoreGive(dataMutex);

  String health;
  for (int i = 0; i < kSensors; i++) health += healthCode(st[i].health);
  // $AER,seq,ms,tA,tB,tC,health,mask,out,state,failovers,latency_ms,last*CRC
  String body = "AER," + String(gSeq++) + "," + String(millis()) + "," + fmt(raw[0]) + "," +
                fmt(raw[1]) + "," + fmt(raw[2]) + "," + health + "," + String(o.voteMask) + "," +
                (o.valid ? fmt(o.value) : String("nan")) + "," + stateName(o.state) + "," +
                String(o.failovers) + "," + String(o.lastLatencyMs) + "," +
                (o.lastExcluded >= 0 ? String(chans[o.lastExcluded].name) + ":" + healthCode(o.lastCause)
                                     : String("-"));
  sendFrame(body);
}

// Commands from the Pi:  !CMD args*CRC
static int sensorIndex(const String& n) {
  return n == "A" ? 0 : n == "B" ? 1 : n == "C" ? 2 : -1;
}

static void handleCommand(const String& line) {
  int star = line.lastIndexOf('*');
  if (!line.startsWith("!") || star < 0) { gCmdErrors++; return; }
  String body = line.substring(1, star);
  uint16_t want = strtoul(line.substring(star + 1).c_str(), nullptr, 16);
  if (crc16_ccitt(reinterpret_cast<const uint8_t*>(body.c_str()), body.length()) != want) {
    gCmdErrors++;
    return;
  }
  gLastPingMs = millis();  // any valid command proves the link is alive
  if (body == "PING") return;

  if (body == "CLEAR") {
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    for (int i = 0; i < kSensors; i++) {
      gInject[i] = Inject::None;
      gDrift[i] = 0;
      gFrozenSet[i] = false;
      gFlickerTick[i] = 0;
    }
    xSemaphoreGive(dataMutex);
  } else if (body.startsWith("INJ ")) {  // INJ <A|B|C> <RANGE|SPIKE|STUCK|DRIFT|FLICKER|DEAD>
    int sp = body.indexOf(' ', 4);
    int i = sensorIndex(body.substring(4, sp));
    String mode = body.substring(sp + 1);
    Inject m = mode == "RANGE" ? Inject::Range
             : mode == "SPIKE" ? Inject::Spike
             : mode == "STUCK" ? Inject::Stuck
             : mode == "DRIFT" ? Inject::Drift
             : mode == "FLICKER" ? Inject::Flicker
             : mode == "DEAD" ? Inject::Dead
                                 : Inject::None;
    if (i >= 0) {
      xSemaphoreTake(dataMutex, portMAX_DELAY);
      gInject[i] = m;
      gDrift[i] = 0;
      gFrozenSet[i] = false;
      gFlickerTick[i] = 0;
      xSemaphoreGive(dataMutex);
    }
  } else if (body.startsWith("BITFLIP ")) {
    gBitflips = body.substring(8).toInt();
  } else if (body.startsWith("MUTE ")) {
    gMuteUntil = millis() + body.substring(5).toInt();
  } else if (body == "HANG") {
    gHang = true;
  } else {
    gCmdErrors++;
  }
}

static void pollUart() {
  static String buf;
  while (gLink.available()) {
    char ch = gLink.read();
    if (ch == '\n' || ch == '\r') {
      if (buf.length()) handleCommand(buf);
      buf = "";
    } else if (buf.length() < 64) {
      buf += ch;
    }
  }
}

// ---------- display (1.54" ST7789, 240x240, SPI) ----------
// Text is drawn with a background colour so it overwrites in place (no flicker).
static uint16_t stateColor(SysState s) {
  switch (s) {
    case SysState::Nominal: return ST77XX_GREEN;
    case SysState::Degraded: return ST77XX_YELLOW;
    default: return ST77XX_RED;
  }
}

static void drawDisplay() {
  Output o;
  SensorStatus st[kSensors];
  float raw[kSensors];
  xSemaphoreTake(dataMutex, portMAX_DELAY);
  o = gOut;
  for (int i = 0; i < kSensors; i++) { st[i] = gStat[i]; raw[i] = gRaw[i]; }
  xSemaphoreGive(dataMutex);
  bool piOk = millis() - gLastPingMs < kPiLinkTimeoutMs;
  char line[32];

  // State banner
  uint16_t sc = stateColor(o.state);
  tft.setTextWrap(false);  // never spill onto the sensor rows
  tft.fillRect(0, 0, 240, 40, sc);
  tft.setTextSize(2);       // "AERIS DEGRADED" is 14 chars = 168 px, fits 240
  tft.setTextColor(ST77XX_BLACK, sc);
  tft.setCursor(8, 13);
  tft.print("AERIS ");
  tft.print(stateName(o.state));

  // One row per sensor: name, value, health, voting marker
  tft.setTextSize(2);
  for (int i = 0; i < kSensors; i++) {
    uint16_t c = st[i].inVote ? ST77XX_GREEN : (st[i].health == Health::Ok ? ST77XX_YELLOW : ST77XX_RED);
    tft.setTextColor(c, ST77XX_BLACK);
    tft.setCursor(8, 52 + i * 26);
    if (isnan(raw[i])) snprintf(line, sizeof(line), "%s  ----  %-8s", chans[i].name, healthName(st[i].health));
    else snprintf(line, sizeof(line), "%s %6.2f %-8s", chans[i].name, raw[i], st[i].inVote ? "VOTING" : healthName(st[i].health));
    tft.print(line);
  }

  // Voted output
  tft.setTextSize(3);
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setCursor(8, 140);
  if (o.valid) snprintf(line, sizeof(line), "%6.2f C ", o.value);
  else snprintf(line, sizeof(line), "INVALID  ");
  tft.print(line);

  // Metrics
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
  tft.setCursor(8, 180);
  snprintf(line, sizeof(line), "FO %-3u LAT %4ums", (unsigned)o.failovers, (unsigned)o.lastLatencyMs);
  tft.print(line);
  tft.setTextColor(piOk ? ST77XX_GREEN : ST77XX_RED, ST77XX_BLACK);
  tft.setCursor(8, 208);
  tft.print(piOk ? "LINK OK       " : "LINK LOST     ");
}

// Plain-text status on the USB serial port (Arduino Serial Monitor, 115200).
static void printDebug() {
  Output o;
  SensorStatus st[kSensors];
  float raw[kSensors];
  xSemaphoreTake(dataMutex, portMAX_DELAY);
  o = gOut;
  for (int i = 0; i < kSensors; i++) { st[i] = gStat[i]; raw[i] = gRaw[i]; }
  xSemaphoreGive(dataMutex);
  Serial.printf("# [%lus] %s out=%s", (unsigned long)(millis() / 1000), stateName(o.state),
                o.valid ? String(o.value, 2).c_str() : "INVALID");
  for (int i = 0; i < kSensors; i++) {
    Serial.printf("  %s:%s %s%s", chans[i].name, isnan(raw[i]) ? "----" : String(raw[i], 2).c_str(),
                  healthName(st[i].health), st[i].inVote ? "*" : "");
  }
  Serial.printf("  failovers=%u lat=%ums link=%s\n", (unsigned)o.failovers, (unsigned)o.lastLatencyMs,
                millis() - gLastPingMs < kPiLinkTimeoutMs ? "OK" : "LOST");
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(kBaud, SERIAL_8N1, kUartRx, kUartTx);
  bus0.begin(kSda0, kScl0, 400000);
  bus1.begin(kSda1, kScl1, 400000);
  bus1.setTimeOut(kBus1TimeoutMs);
  bus0.setTimeOut(kBus1TimeoutMs);  // a jammed bus must not stall the display
  // Sensor A's board has its own pull-ups on its switched supply. The ESP32's
  // internal pull-ups would otherwise back-power an unpowered sensor A through
  // its ESD diodes and keep it half-alive during the power-cut test.
  gpio_pullup_dis((gpio_num_t)kSda1);
  gpio_pullup_dis((gpio_num_t)kScl1);
  pinMode(kFaultLinePin, OUTPUT);
  digitalWrite(kFaultLinePin, HIGH);  // sensor A starts outside the vote
  busMutex[0] = xSemaphoreCreateMutex();
  busMutex[1] = xSemaphoreCreateMutex();
  dataMutex = xSemaphoreCreateMutex();

  // This module needs SPI mode 3 (found with tft_test), and it can ignore the
  // first init straight after a cold power-up, so wait and initialise twice.
  delay(150);
  tft.init(240, 240, SPI_MODE3);
  delay(50);
  tft.init(240, 240, SPI_MODE3);
  tft.setRotation(0);  // change to 1-3 if the screen is mounted sideways
  tft.fillScreen(ST77XX_BLACK);
  // Boot splash: if this shows but the status screen never follows, the
  // display is fine and the main loop is stuck; if it never shows, check the
  // screen's wiring.
  tft.setTextWrap(false);
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setCursor(20, 110);
  tft.print("AERIS starting...");
  Serial.println("# AERIS: display initialised");
  delay(800);
  tft.fillScreen(ST77XX_BLACK);  // clear the splash before the status screen

  // Tell the Pi why we booted (a TASK_WDT reason proves watchdog recovery).
  sendFrame(String("BOOT,") + resetReasonName(esp_reset_reason()));
  Serial.printf("# AERIS boot: reset reason %s\n", resetReasonName(esp_reset_reason()));

  xTaskCreatePinnedToCore(samplerTask, "sampler", 4096, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(reinitTask, "reinit", 4096, nullptr, 1, nullptr, 0);
}

void loop() {
  static uint32_t nextTx = 0, nextDraw = 0;
  pollUart();
  uint32_t now = millis();
  if ((int32_t)(now - nextTx) >= 0) {
    // Fixed-rate schedule: a slow screen redraw must not stretch the period.
    nextTx += kTelemetryPeriodMs;
    if ((int32_t)(now - nextTx) >= (int32_t)kTelemetryPeriodMs) nextTx = now + kTelemetryPeriodMs;
    if ((int32_t)(now - gMuteUntil) >= 0) sendTelemetry();  // MUTE simulates a dead link
  }
  if ((int32_t)(now - nextDraw) >= 0) {
    nextDraw = now + kDisplayPeriodMs;
    drawDisplay();
  }
  static uint32_t nextDebug = 0;
  if ((int32_t)(now - nextDebug) >= 0) {  // 1 Hz human-readable status on USB
    nextDebug = now + 1000;
    printDebug();
  }
  delay(2);
}
