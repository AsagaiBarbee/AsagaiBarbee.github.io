#include "fault_manager.h"

#include <math.h>

namespace aeris {

static float median3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { b = c; }
  return a > b ? a : b;
}

void FaultManager::fault(int i, Health h, uint32_t onsetMs, uint32_t nowMs) {
  SensorStatus& s = st_[i];
  s.health = h;
  s.goodRun = 0;
  if (s.inVote) {
    s.inVote = false;
    out_.failovers++;
    out_.lastLatencyMs = nowMs - onsetMs;
    out_.lastExcluded = static_cast<int8_t>(i);
    out_.lastCause = h;
  }
}

// Per-sensor checks: freshness/timeout, range, slew rate, stuck-at.
// Returns true if this sample is clean as far as the sensor alone can tell.
bool FaultManager::checkSensor(int i, uint32_t nowMs, const Sample& in) {
  SensorStatus& s = st_[i];

  if (!in.fresh || isnan(in.value)) {
    if (nowMs - s.lastSeenMs > cfg_.timeoutMs) {
      fault(i, Health::NoData, s.lastSeenMs, nowMs);
    }
    s.goodRun = 0;
    return false;
  }
  s.lastSeenMs = nowMs;

  if (in.value < cfg_.minValid || in.value > cfg_.maxValid) {
    fault(i, Health::Range, nowMs, nowMs);
    s.stuckRun = 0;
    return false;  // never let an impossible value become the slew baseline
  }

  bool ok = true;
  if (s.hasLast) {
    uint32_t dt = nowMs - s.lastSampleMs;
    if (dt == 0) dt = 1;
    float rate = fabsf(in.value - s.last) * 1000.0f / static_cast<float>(dt);
    if (rate > cfg_.maxSlewPerSec) {
      fault(i, Health::Slew, nowMs, nowMs);
      ok = false;
    }
    if (in.value == s.last && in.aux == s.lastAux) {
      if (s.stuckRun == 0) s.stuckStartMs = s.lastSampleMs;
      s.stuckRun++;
      if (s.stuckRun >= cfg_.stuckSamples - 1) {
        fault(i, Health::Stuck, s.stuckStartMs, nowMs);
        ok = false;
      }
    } else {
      s.stuckRun = 0;
    }
  }
  s.last = in.value;
  s.lastAux = in.aux;
  s.lastSampleMs = nowMs;
  s.hasLast = true;
  return ok;
}

Output FaultManager::update(uint32_t nowMs, const Sample in[kSensors]) {
  bool pass[kSensors];
  int nPass = 0;
  for (int i = 0; i < kSensors; i++) {
    pass[i] = checkSensor(i, nowMs, in[i]);
    if (pass[i]) nPass++;
  }

  // Cross-check: with three clean samples, the median identifies which
  // sensor is lying (drift). With fewer, a disagreement can't be resolved.
  if (nPass == kSensors) {
    float m = median3(in[0].value, in[1].value, in[2].value);
    for (int i = 0; i < kSensors; i++) {
      SensorStatus& s = st_[i];
      if (fabsf(in[i].value - m) > cfg_.disagreeLimit) {
        if (s.disagreeRun == 0) s.disagreeStartMs = nowMs;
        s.disagreeRun++;
        if (s.disagreeRun >= cfg_.disagreeSamples) {
          fault(i, Health::Disagree, s.disagreeStartMs, nowMs);
        }
        pass[i] = false;  // a suspect sample never counts toward recovery
      } else {
        s.disagreeRun = 0;
      }
    }
  } else {
    for (int i = 0; i < kSensors; i++) st_[i].disagreeRun = 0;
  }

  // Recovery hysteresis: an excluded sensor must deliver recoverSamples
  // consecutive clean samples before it may vote again (no chattering).
  for (int i = 0; i < kSensors; i++) {
    SensorStatus& s = st_[i];
    if (pass[i]) {
      s.goodRun++;
      if (!s.inVote && s.goodRun >= cfg_.recoverSamples) {
        s.inVote = true;
        s.health = Health::Ok;
      }
    } else if (in[i].fresh) {
      s.goodRun = 0;
    }
  }

  // Vote: median of three, mean of two, or the last sensor standing.
  float v[kSensors];
  int n = 0;
  uint8_t mask = 0;
  for (int i = 0; i < kSensors; i++) {
    if (st_[i].inVote) {
      v[n++] = st_[i].last;
      mask |= static_cast<uint8_t>(1u << i);
    }
  }
  out_.voteMask = mask;
  out_.valid = n > 0;
  if (n == 3) out_.value = median3(v[0], v[1], v[2]);
  else if (n == 2) out_.value = (v[0] + v[1]) * 0.5f;
  else if (n == 1) out_.value = v[0];
  out_.state = n == 3 ? SysState::Nominal
             : n == 2 ? SysState::Degraded
             : n == 1 ? SysState::Critical
                      : SysState::Failed;
  return out_;
}

const char* healthName(Health h) {
  switch (h) {
    case Health::Ok: return "OK";
    case Health::NoData: return "NO DATA";
    case Health::Range: return "RANGE";
    case Health::Slew: return "SLEW";
    case Health::Stuck: return "STUCK";
    case Health::Disagree: return "DISAGREE";
  }
  return "?";
}

char healthCode(Health h) {
  switch (h) {
    case Health::Ok: return 'O';
    case Health::NoData: return 'N';
    case Health::Range: return 'R';
    case Health::Slew: return 'S';
    case Health::Stuck: return 'K';
    case Health::Disagree: return 'D';
  }
  return '?';
}

const char* stateName(SysState s) {
  switch (s) {
    case SysState::Nominal: return "NOMINAL";
    case SysState::Degraded: return "DEGRADED";
    case SysState::Critical: return "CRITICAL";
    case SysState::Failed: return "FAILED";
  }
  return "?";
}

}  // namespace aeris
