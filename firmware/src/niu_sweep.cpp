#include "niu_sweep.h"

#include <math.h>
#include <stdlib.h>

namespace niu {
namespace {

constexpr float kCountsPerDeg = 10.0f;  // EM-2030: 0.1 deg per count
constexpr float kEps = 1e-4f;           // float sums of 0.02 s steps

}  // namespace

const char* SweepEndName(SweepEnd e) {
  switch (e) {
    case SweepEnd::kNone: return "none";
    case SweepEnd::kDone: return "done";
    case SweepEnd::kLag: return "lag";
    case SweepEnd::kCurrent: return "current";
    case SweepEnd::kServoLost: return "servo_lost";
    case SweepEnd::kLowVolt: return "low_volt";
    case SweepEnd::kOff: return "off";
    case SweepEnd::kCommand: return "command";
    case SweepEnd::kFault: return "fault";
    case SweepEnd::kArm: return "arm";
  }
  return "?";
}

const char* Sweep::PhaseName(Phase p) {
  switch (p) {
    case Phase::kIdle: return "idle";
    case Phase::kToLo: return "to_lo";
    case Phase::kToHi: return "to_hi";
    case Phase::kBack: return "back";
    case Phase::kHold: return "hold";
  }
  return "?";
}

float Sweep::PlannedSeconds(int start, int lo, int hi, float deg_per_s) {
  const float counts = static_cast<float>(abs(start - lo) + (hi - lo) + abs(hi - start));
  return counts / (deg_per_s * kCountsPerDeg) + kSweepHoldS;
}

const char* Sweep::Start(int joint, int start, int lo, int hi, float deg_per_s, float max_ma) {
  if (active()) return "a sweep is running";
  if (joint < 0 || joint >= kJoints) return "no such joint";
  if (lo < kCountMargin || hi > kCountMax - kCountMargin) return "lo / hi outside 20..2980";
  if (!(lo < hi)) return "lo must be below hi";
  if (start < 0 || start > kCountMax) return "servo position outside 0..3000";
  if (!(deg_per_s >= 1.0f && deg_per_s <= kSweepMaxDegS)) return "speed outside 1..120 deg/s";
  if (!(max_ma >= kSweepMinMaxMa && max_ma <= kSweepMaxMaxMa)) return "current limit outside 100..800 mA";
  report_ = SweepReport();
  report_.joint = joint;
  report_.start = start;
  report_.lo = lo;
  report_.hi = hi;
  report_.deg_per_s = deg_per_s;
  report_.max_ma = max_ma;
  goal_ = static_cast<float>(start);
  goal_sent_ = start;
  counts_per_s_ = deg_per_s * kCountsPerDeg;
  lag_s_ = current_s_ = hold_s_ = 0.0f;
  miss_ = volt_low_ = 0;
  last_lag_deg_ = 0.0f;
  phase_ = Phase::kToLo;
  return nullptr;
}

bool Sweep::End(SweepEnd why) {
  if (!active()) return false;
  report_.end = why;
  report_.phase_at_end = PhaseName(phase_);
  report_.goal_at_end = goal_sent_;
  phase_ = Phase::kIdle;
  return false;
}

void Sweep::Abort(SweepEnd why) { End(why); }

bool Sweep::Step(float dt_s, bool read_ok, int pos, float current_ma, float volt_v, int* goal) {
  *goal = goal_sent_;
  if (!active()) return false;
  report_.seconds += dt_s;

  // ---- checks, against the goal sent last cycle ----
  if (!read_ok) {
    if (++miss_ >= kMissOff) return End(SweepEnd::kServoLost);
  } else {
    miss_ = 0;
    if (!report_.have_pos || pos < report_.min_pos) report_.min_pos = pos;
    if (!report_.have_pos || pos > report_.max_pos) report_.max_pos = pos;
    report_.have_pos = true;
    last_lag_deg_ = fabsf(static_cast<float>(pos - goal_sent_)) / kCountsPerDeg;
    if (last_lag_deg_ > report_.max_lag_deg) report_.max_lag_deg = last_lag_deg_;
    lag_s_ = last_lag_deg_ > kSweepLagDeg ? lag_s_ + dt_s : 0.0f;
    if (lag_s_ >= kSweepLagS - kEps) return End(SweepEnd::kLag);
    const float ma = fabsf(current_ma);
    if (ma > report_.peak_ma) report_.peak_ma = ma;
    current_s_ = ma > report_.max_ma ? current_s_ + dt_s : 0.0f;
    if (current_s_ >= kSweepCurrentS - kEps) return End(SweepEnd::kCurrent);
  }
  if (volt_v > 0.0f) {
    if (report_.min_volt == 0.0f || volt_v < report_.min_volt) report_.min_volt = volt_v;
    volt_low_ = volt_v < kVoltOffV ? volt_low_ + 1 : 0;
    if (volt_low_ >= kVoltLowCycles) return End(SweepEnd::kLowVolt);
  }

  // ---- move the goal (held while the servo does not answer) ----
  if (read_ok) {
    float step = counts_per_s_ * dt_s;
    // Each end is sent exactly (the goal stops there for this cycle); a phase that has nothing to do (start == lo)
    // passes its step on to the next one.
    for (int k = 0; k < 3 && step > 0.0f && phase_ != Phase::kHold; ++k) {
      const float target = phase_ == Phase::kToLo ? static_cast<float>(report_.lo)
                         : phase_ == Phase::kToHi ? static_cast<float>(report_.hi)
                                                  : static_cast<float>(report_.start);
      const float d = target - goal_;
      if (fabsf(d) <= step) {
        goal_ = target;
        if (fabsf(d) > 0.0f) step = 0.0f;
        phase_ = phase_ == Phase::kToLo ? Phase::kToHi : phase_ == Phase::kToHi ? Phase::kBack : Phase::kHold;
      } else {
        goal_ += d > 0.0f ? step : -step;
        step = 0.0f;
      }
    }
    if (phase_ == Phase::kHold) {
      hold_s_ += dt_s;
      if (hold_s_ >= kSweepHoldS - kEps) {
        goal_sent_ = static_cast<int>(lroundf(goal_));
        *goal = goal_sent_;
        return End(SweepEnd::kDone);
      }
    }
  }
  goal_sent_ = static_cast<int>(lroundf(goal_));
  *goal = goal_sent_;
  return true;
}

}  // namespace niu
