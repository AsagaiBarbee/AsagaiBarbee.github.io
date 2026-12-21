// Host unit tests for the AERIS fault manager.
// Build and run from this folder:
//   g++ -std=c++17 -Wall -Wextra -O2 -I../firmware/aeris_esp32
//       test_fault_manager.cpp ../firmware/aeris_esp32/fault_manager.cpp -o t && ./t
#include <math.h>
#include <stdio.h>

#include "fault_manager.h"

using namespace aeris;

static int failures = 0;
#define CHECK(cond, ...)                                         \
  do {                                                           \
    if (!(cond)) {                                               \
      failures++;                                                \
      printf("  FAIL %s:%d: %s -- ", __FILE__, __LINE__, #cond); \
      printf(__VA_ARGS__);                                       \
      printf("\n");                                              \
    }                                                            \
  } while (0)

constexpr uint32_t kDt = 20;  // 50 Hz, same as the firmware

// A simple bench: three sensors near 22 C with small, deterministic noise.
struct Bench {
  FaultManager fm;
  uint32_t now = 0;
  int tick = 0;
  Sample s[kSensors];
  Output out;

  float noise(int i) const { return 0.01f * static_cast<float>((tick * 7 + i * 3) % 5 - 2); }
  void healthy() {
    for (int i = 0; i < kSensors; i++) {
      s[i] = {true, 22.0f + noise(i), 101325.0f + static_cast<float>((tick * 13 + i * 5) % 9)};
    }
  }
  void step() {
    now += kDt;
    tick++;
    out = fm.update(now, s);
  }
  void run(int n) {
    for (int k = 0; k < n; k++) { healthy(); step(); }
  }
};

static void test_boot_to_nominal() {
  printf("boot reaches NOMINAL after the recovery window\n");
  Bench b;
  b.run(9);
  CHECK(b.out.state == SysState::Failed, "state=%s after 9 samples", stateName(b.out.state));
  b.run(1);
  CHECK(b.out.state == SysState::Nominal, "state=%s", stateName(b.out.state));
  CHECK(b.out.voteMask == 0x7, "mask=%d", b.out.voteMask);
  CHECK(fabsf(b.out.value - 22.0f) < 0.05f, "value=%f", b.out.value);
  CHECK(b.out.failovers == 0, "failovers=%u", b.out.failovers);
}

static void test_no_data_failover() {
  printf("primary stops responding -> excluded after the timeout\n");
  Bench b;
  b.run(20);
  int ticks = 0;
  while (b.out.voteMask & 1) {
    b.healthy();
    b.s[0].fresh = false;
    b.step();
    if (++ticks > 100) break;
  }
  CHECK(b.fm.status(0).health == Health::NoData, "health=%s", healthName(b.fm.status(0).health));
  CHECK(b.out.state == SysState::Degraded, "state=%s", stateName(b.out.state));
  CHECK(b.out.valid && fabsf(b.out.value - 22.0f) < 0.05f, "output must stay valid, value=%f", b.out.value);
  CHECK(b.out.lastLatencyMs > 200 && b.out.lastLatencyMs <= 220, "latency=%u", b.out.lastLatencyMs);
  CHECK(b.out.failovers == 1, "failovers=%u", b.out.failovers);
}

static void test_out_of_range_rejected() {
  printf("out-of-range reading is rejected immediately and never voted\n");
  Bench b;
  b.run(20);
  b.healthy();
  b.s[0].value = 150.0f;
  b.step();
  CHECK(!(b.out.voteMask & 1), "A should be excluded at once");
  CHECK(b.fm.status(0).health == Health::Range, "health=%s", healthName(b.fm.status(0).health));
  CHECK(b.out.lastLatencyMs == 0, "latency=%u", b.out.lastLatencyMs);
  CHECK(b.out.value < 85.0f, "invalid value leaked into output: %f", b.out.value);
}

static void test_spike_and_hysteresis() {
  printf("spike is caught by the slew check; rejoin needs 10 clean samples\n");
  Bench b;
  b.run(20);
  b.healthy();
  b.s[1].value += 20.0f;  // +20 C in 20 ms
  b.step();
  CHECK(b.fm.status(1).health == Health::Slew, "health=%s", healthName(b.fm.status(1).health));
  CHECK(!(b.out.voteMask & 2), "B should be excluded");
  b.run(1);  // the drop back down is a slew too
  b.run(9);
  CHECK(!(b.out.voteMask & 2), "B rejoined before 10 clean samples");
  b.run(1);
  CHECK(b.out.voteMask & 2, "B should rejoin after 10 clean samples");
  CHECK(b.out.state == SysState::Nominal, "state=%s", stateName(b.out.state));
}

static void test_stuck_at() {
  printf("frozen sensor (identical temp and pressure) is excluded after ~1 s\n");
  Bench b;
  b.run(20);
  b.healthy();
  Sample frozen = b.s[2];
  int ticks = 0;
  while (b.out.voteMask & 4) {
    b.healthy();
    b.s[2] = frozen;
    b.step();
    if (++ticks > 200) break;
  }
  CHECK(b.fm.status(2).health == Health::Stuck, "health=%s", healthName(b.fm.status(2).health));
  CHECK(b.out.lastLatencyMs >= 960 && b.out.lastLatencyMs <= 1000, "latency=%u", b.out.lastLatencyMs);
}

static void test_constant_temperature_is_not_stuck() {
  printf("a steady temperature with live pressure noise is NOT a stuck fault\n");
  Bench b;
  for (int k = 0; k < 500; k++) {
    b.healthy();
    for (int i = 0; i < kSensors; i++) b.s[i].value = 22.0f;
    b.step();
  }
  CHECK(b.out.state == SysState::Nominal, "state=%s", stateName(b.out.state));
  CHECK(b.out.failovers == 0, "failovers=%u", b.out.failovers);
}

static void test_drift_identified_by_voter() {
  printf("slow drift (under the slew limit) is caught by the 2-of-3 voter\n");
  Bench b;
  b.run(20);
  float drift = 0.0f;
  int ticks = 0;
  while (b.out.voteMask & 1) {
    b.healthy();
    drift += 0.02f;  // 1 C/s, well under the 5 C/s slew limit
    b.s[0].value += drift;
    b.step();
    if (++ticks > 500) break;
  }
  CHECK(b.fm.status(0).health == Health::Disagree, "health=%s", healthName(b.fm.status(0).health));
  CHECK(b.out.voteMask == 0x6, "only A should be out, mask=%d", b.out.voteMask);
  CHECK(fabsf(b.out.value - 22.0f) < 0.05f, "value=%f", b.out.value);
}

static void test_no_chattering() {
  printf("intermittent sensor is excluded once and never flaps back in\n");
  Bench b;
  b.run(20);
  int exclusions = 0, rejoins = 0;
  bool wasIn = true;
  for (int k = 0; k < 150; k++) {  // 3 s of flicker
    b.healthy();
    if ((k / 3) % 2 == 0) b.s[0].value = 150.0f;  // bad 3, good 3, ...
    b.step();
    bool isIn = b.out.voteMask & 1;
    if (wasIn && !isIn) exclusions++;
    if (!wasIn && isIn) rejoins++;
    wasIn = isIn;
  }
  CHECK(exclusions == 1, "exclusions=%d", exclusions);
  CHECK(rejoins == 0, "rejoins=%d", rejoins);
}

static void test_total_failure() {
  printf("all sensors lost -> FAILED and output invalid\n");
  Bench b;
  b.run(20);
  for (int k = 0; k < 20; k++) {
    b.healthy();
    for (int i = 0; i < kSensors; i++) b.s[i].fresh = false;
    b.step();
  }
  CHECK(b.out.state == SysState::Failed, "state=%s", stateName(b.out.state));
  CHECK(!b.out.valid, "output should be invalid");
  CHECK(b.out.failovers == 3, "failovers=%u", b.out.failovers);
}

static void test_full_recovery() {
  printf("after a power cut the sensor comes back and the system returns to NOMINAL\n");
  Bench b;
  b.run(20);
  for (int k = 0; k < 30; k++) { b.healthy(); b.s[0].fresh = false; b.step(); }
  CHECK(b.out.state == SysState::Degraded, "state=%s", stateName(b.out.state));
  b.run(10);
  CHECK(b.out.state == SysState::Nominal, "state=%s", stateName(b.out.state));
}

int main() {
  test_boot_to_nominal();
  test_no_data_failover();
  test_out_of_range_rejected();
  test_spike_and_hysteresis();
  test_stuck_at();
  test_constant_temperature_is_not_stuck();
  test_drift_identified_by_voter();
  test_no_chattering();
  test_total_failure();
  test_full_recovery();
  if (failures) {
    printf("\n%d check(s) FAILED\n", failures);
    return 1;
  }
  printf("\nAll tests passed\n");
  return 0;
}
