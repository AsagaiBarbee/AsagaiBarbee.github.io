// AERIS: fault-tolerant sensor node (ESP32 + 3x BME280 + SSD1306)
//
// - A FreeRTOS sampler task reads three BME280 sensors at 50 Hz and feeds
//   the fault manager (range, timeout, slew, stuck-at, 2-of-3 voting,
//   recovery hysteresis, failover latency).
// - The sampler is guarded by the ESP32 task watchdog (2 s). If it hangs,
//   the chip resets and reports the reset reason in a $BOOT frame.
// - Telemetry goes to the Raspberry Pi 5 over UART at 10 Hz as ASCII frames
//   protected by CRC-16. The Pi sends commands back, also CRC-protected.
//
// Libraries (Arduino Library Manager): Adafruit BME280, Adafruit SSD1306,
// Adafruit GFX. Board: "ESP32 Dev Module" (Arduino-ESP32 core 2.x or 3.x).
//
// Wiring (see aeris/README.md for the full table):
//   I2C bus 0  SDA 21 / SCL 22 : sensor B (0x76), sensor C (0x77), OLED (0x3C)
//   I2C bus 1  SDA 25 / SCL 26 : sensor A (0x76), powered from Pi GPIO23
//   UART2      TX 17 -> Pi GPIO15 (RXD), RX 16 <- Pi GPIO14 (TXD), GND-GND

#include <Adafruit_BME280.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Wire.h>
#include <esp_system.h>
#include <esp_task_wdt.h>

#include "crc16.h"
#include "fault_manager.h"

using namespace aeris;

// ---------- pins and timing ----------
constexpr int kSda0 = 21, kScl0 = 22;
constexpr int kSda1 = 25, kScl1 = 26;
constexpr int kUartRx = 16, kUartTx = 17;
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
  Adafruit_BME280 dev;
  volatile bool ready;
};

Channel chans[kSensors] = {
    {"A", &bus1, 1, 0x76, Adafruit_BME280(), false},
    {"B", &bus0, 0, 0x76, Adafruit_BME280(), false},
    {"C", &bus0, 0, 0x77, Adafruit_BME280(), false},
};

Adafruit_SSD1306 oled(128, 64, &bus0, -1);
bool oledOk = false;

// ---------- shared state (protected by dataMutex) ----------
FaultManager fm;
Output gOut;
SensorStatus gStat[kSensors];
float gRaw[kSensors] = {NAN, NAN, NAN};

// ---------- software fault injection (set by Pi commands) ----------
enum class Inject : uint8_t { None, Range, Spike, Stuck, Drift, Flicker };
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
static bool present(Channel& c) {
  c.bus->beginTransmission(c.addr);
  return c.bus->endTransmission() == 0;
}

static Sample readChannel(Channel& c) {
  Sample s{false, NAN, NAN};
  if (!c.ready) return s;  // re-init happens in reinitTask, never here
  if (xSemaphoreTake(busMutex[c.busIndex], 0) != pdTRUE) return s;
  if (!present(c)) {
    c.ready = false;
  } else {
    float t = c.dev.readTemperature();
    float p = c.dev.readPressure();
    // After a power cycle the BME280 wakes in sleep mode and reports its
    // reset value, which the driver returns as NaN -> re-initialise.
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
    xSemaphoreGive(dataMutex);

    esp_task_wdt_reset();
    vTaskDelayUntil(&last, pdMS_TO_TICKS(kSamplePeriodMs));
  }
}

// Low-priority task: (re)initialises sensors after boot or a power cut.
// The driver's begin() blocks ~110 ms, so it must never run in the sampler.
static void reinitTask(void*) {
  for (;;) {
    for (auto& c : chans) {
      if (c.ready) continue;
      xSemaphoreTake(busMutex[c.busIndex], portMAX_DELAY);
      if (present(c) && c.dev.begin(c.addr, c.bus)) {
        c.dev.setSampling(Adafruit_BME280::MODE_NORMAL,
                          Adafruit_BME280::SAMPLING_X1,    // temperature
                          Adafruit_BME280::SAMPLING_X1,    // pressure
                          Adafruit_BME280::SAMPLING_NONE,  // humidity
                          Adafruit_BME280::FILTER_OFF,     // keep raw noise for stuck-at
                          Adafruit_BME280::STANDBY_MS_0_5);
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
  Serial2.print(frame);
  Serial2.print("\r\n");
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
  } else if (body.startsWith("INJ ")) {  // INJ <A|B|C> <RANGE|SPIKE|STUCK|DRIFT|FLICKER>
    int sp = body.indexOf(' ', 4);
    int i = sensorIndex(body.substring(4, sp));
    String mode = body.substring(sp + 1);
    Inject m = mode == "RANGE" ? Inject::Range
             : mode == "SPIKE" ? Inject::Spike
             : mode == "STUCK" ? Inject::Stuck
             : mode == "DRIFT" ? Inject::Drift
             : mode == "FLICKER" ? Inject::Flicker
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
  while (Serial2.available()) {
    char ch = Serial2.read();
    if (ch == '\n' || ch == '\r') {
      if (buf.length()) handleCommand(buf);
      buf = "";
    } else if (buf.length() < 64) {
      buf += ch;
    }
  }
}

// ---------- display ----------
static void drawDisplay() {
  if (!oledOk) return;
  Output o;
  SensorStatus st[kSensors];
  float raw[kSensors];
  xSemaphoreTake(dataMutex, portMAX_DELAY);
  o = gOut;
  for (int i = 0; i < kSensors; i++) { st[i] = gStat[i]; raw[i] = gRaw[i]; }
  xSemaphoreGive(dataMutex);
  bool piOk = millis() - gLastPingMs < kPiLinkTimeoutMs;

  if (xSemaphoreTake(busMutex[0], pdMS_TO_TICKS(10)) != pdTRUE) return;
  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 0);
  oled.printf("AERIS  %s\n", stateName(o.state));
  for (int i = 0; i < kSensors; i++) {
    if (isnan(raw[i])) oled.printf("%s  ----   %-8s%s\n", chans[i].name, healthName(st[i].health), st[i].inVote ? "*" : "");
    else oled.printf("%s %6.2f  %-8s%s\n", chans[i].name, raw[i], healthName(st[i].health), st[i].inVote ? "*" : "");
  }
  if (o.valid) oled.printf("OUT %6.2f C  FO:%u\n", o.value, (unsigned)o.failovers);
  else oled.printf("OUT  INVALID  FO:%u\n", (unsigned)o.failovers);
  oled.printf("LAT %ums\n", (unsigned)o.lastLatencyMs);
  oled.printf("PI LINK %s\n", piOk ? "OK" : "LOST");
  oled.display();
  xSemaphoreGive(busMutex[0]);
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(kBaud, SERIAL_8N1, kUartRx, kUartTx);
  bus0.begin(kSda0, kScl0, 400000);
  bus1.begin(kSda1, kScl1, 400000);
  busMutex[0] = xSemaphoreCreateMutex();
  busMutex[1] = xSemaphoreCreateMutex();
  dataMutex = xSemaphoreCreateMutex();

  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);

  // Tell the Pi why we booted (a TASK_WDT reason proves watchdog recovery).
  sendFrame(String("BOOT,") + resetReasonName(esp_reset_reason()));

  xTaskCreatePinnedToCore(samplerTask, "sampler", 4096, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(reinitTask, "reinit", 4096, nullptr, 1, nullptr, 0);
}

void loop() {
  static uint32_t nextTx = 0, nextDraw = 0;
  pollUart();
  uint32_t now = millis();
  if ((int32_t)(now - nextTx) >= 0) {
    nextTx = now + kTelemetryPeriodMs;
    if ((int32_t)(now - gMuteUntil) >= 0) sendTelemetry();  // MUTE simulates a dead link
  }
  if ((int32_t)(now - nextDraw) >= 0) {
    nextDraw = now + kDisplayPeriodMs;
    drawDisplay();
  }
  delay(2);
}
