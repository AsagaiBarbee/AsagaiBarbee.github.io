// AERIS fault manager: per-sensor fault detection, 2-out-of-3 voting,
// recovery hysteresis and failover-latency measurement.
//
// Pure C++ with no Arduino dependencies, so the same file runs on the
// ESP32 and in the host unit tests (aeris/test/test_fault_manager.cpp).
#pragma once
#include <stdint.h>

namespace aeris {

constexpr int kSensors = 3;

// Why a sensor is (or was last) out of the vote.
enum class Health : uint8_t {
  Ok = 0,     // healthy and voting (or earning its way back in)
  NoData,     // no fresh sample for longer than timeoutMs
  Range,      // value outside the physically valid range
  Slew,       // rate of change faster than physically possible
  Stuck,      // identical readings for stuckSamples in a row
  Disagree,   // healthy-looking but far from the other two sensors
};

enum class SysState : uint8_t {
  Nominal = 0,  // 3 sensors voting (full TMR)
  Degraded,     // 2 sensors voting
  Critical,     // 1 sensor left, no cross-check possible
  Failed,       // no valid output
};

struct Config {
  float minValid = -40.0f;       // BME280 rated range, deg C
  float maxValid = 85.0f;
  float maxSlewPerSec = 5.0f;    // deg C per second
  uint32_t timeoutMs = 200;      // missing data for this long -> NoData
  int stuckSamples = 50;         // identical temp AND pressure (1 s at 50 Hz)
  float disagreeLimit = 1.5f;    // deg C from the median of all three
  int disagreeSamples = 10;      // consecutive samples before excluding
  int recoverSamples = 10;       // hysteresis: good samples before rejoining
};

struct Sample {
  bool fresh;   // false when the read failed (no I2C ACK, NaN, not ready)
  float value;  // temperature, deg C (the voted quantity)
  float aux;    // pressure, Pa (used only for stuck-at detection)
};

struct SensorStatus {
  Health health = Health::Ok;
  bool inVote = false;        // every sensor must earn its place at boot
  bool hasLast = false;
  float last = 0.0f;          // last in-range value
  float lastAux = 0.0f;
  uint32_t lastSampleMs = 0;
  uint32_t lastSeenMs = 0;    // last fresh sample of any kind
  int stuckRun = 0;
  uint32_t stuckStartMs = 0;
  int disagreeRun = 0;
  uint32_t disagreeStartMs = 0;
  int goodRun = 0;            // consecutive clean samples (for hysteresis)
};

struct Output {
  bool valid = false;
  float value = 0.0f;
  uint8_t voteMask = 0;           // bit i set = sensor i is voting
  SysState state = SysState::Failed;
  uint32_t failovers = 0;         // sensors removed from the vote, total
  uint32_t lastLatencyMs = 0;     // fault onset -> exclusion, most recent
  int8_t lastExcluded = -1;       // sensor index of the most recent exclusion
  Health lastCause = Health::Ok;
};

class FaultManager {
 public:
  explicit FaultManager(const Config& cfg = Config()) : cfg_(cfg) {}

  // Call once per sample period with one sample per sensor.
  Output update(uint32_t nowMs, const Sample in[kSensors]);

  const SensorStatus& status(int i) const { return st_[i]; }
  const Output& output() const { return out_; }
  const Config& config() const { return cfg_; }

 private:
  bool checkSensor(int i, uint32_t nowMs, const Sample& s);
  void fault(int i, Health h, uint32_t onsetMs, uint32_t nowMs);

  Config cfg_;
  SensorStatus st_[kSensors];
  Output out_;
};

const char* healthName(Health h);
char healthCode(Health h);  // one letter, used in telemetry frames
const char* stateName(SysState s);

}  // namespace aeris
