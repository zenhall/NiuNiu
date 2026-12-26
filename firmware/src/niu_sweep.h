// Bench sweep of one servo through its raw travel (`sweep`, USB only): no calibration needed, so it is the first move a
// servo of this robot ever makes. main.cpp arms the one servo (gains as `stand`, first goal = measured position) with
// every other servo torque off, then calls Step() once per 20 ms cycle with that servo's reading and sends the goal it
// returns. The goal moves at a constant speed start -> lo -> hi -> start, holds kSweepHoldS, and the sweep ends.
//
// Ends early (torque must go off at once) when:
//   lag:        |position - last goal| > kSweepLagDeg for kSweepLagS (something in the way, or the servo cannot follow)
//   current:    |current| > max_ma for kSweepCurrentS
//   servo_lost: kMissOff reads in a row missed (the goal is held while reads fail)
//   low_volt:   the lowest servo voltage under kVoltOffV for kVoltLowCycles
//   off / command / fault / arm: Abort() from main.cpp (`off`, any other command, a SafetyMonitor fault, arming failed)
// Pure logic, no Arduino: test/run_native.sh.

#pragma once

#include <stdint.h>

#include "niu_config.h"

namespace niu {

enum class SweepEnd : uint8_t {
  kNone = 0, kDone, kLag, kCurrent, kServoLost, kLowVolt, kOff, kCommand, kFault, kArm
};
const char* SweepEndName(SweepEnd e);

struct SweepReport {
  int joint = -1;
  int start = 0, lo = 0, hi = 0;       // counts
  float deg_per_s = 0.0f, max_ma = 0.0f;
  bool have_pos = false;
  int min_pos = 0, max_pos = 0;        // counts, over the reads that came back
  float max_lag_deg = 0.0f;
  float peak_ma = 0.0f;                // largest |current|
  float min_volt = 0.0f;               // lowest servo voltage seen; 0 = none read
  float seconds = 0.0f;
  int goal_at_end = 0;
  const char* phase_at_end = "";
  SweepEnd end = SweepEnd::kNone;
};

class Sweep {
 public:
  // Checks the arguments (lo < hi, both inside kCountMargin..kCountMax-kCountMargin, start inside 0..kCountMax,
  // 1 <= deg_per_s <= kSweepMaxDegS, kSweepMinMaxMa <= max_ma <= kSweepMaxMaxMa) and starts at `start` (the measured
  // position, where the servo is armed). nullptr when started, else why not (nothing changes then).
  const char* Start(int joint, int start, int lo, int hi, float deg_per_s, float max_ma);
  // One cycle. read_ok / pos / current_ma: this cycle's reading of the swept servo; volt_v: the lowest servo voltage
  // this cycle (0 = none read). Checks the reading against the goal sent last cycle, then moves the goal (not while the
  // read fails). *goal: the goal to send now. True while the sweep goes on; false once it ended (report().end).
  bool Step(float dt_s, bool read_ok, int pos, float current_ma, float volt_v, int* goal);
  // Ends it now (no-op when not active).
  void Abort(SweepEnd why);

  bool active() const { return phase_ != Phase::kIdle; }
  int joint() const { return report_.joint; }
  int goal() const { return goal_sent_; }
  float lag_deg() const { return last_lag_deg_; }
  const char* phase_name() const { return PhaseName(phase_); }
  const SweepReport& report() const { return report_; }
  // Seconds the whole sweep takes when nothing stops it.
  static float PlannedSeconds(int start, int lo, int hi, float deg_per_s);

 private:
  enum class Phase : uint8_t { kIdle, kToLo, kToHi, kBack, kHold };
  static const char* PhaseName(Phase p);
  bool End(SweepEnd why);

  Phase phase_ = Phase::kIdle;
  SweepReport report_;
  float goal_ = 0.0f;       // counts, moving
  int goal_sent_ = 0;
  float counts_per_s_ = 0.0f;
  float lag_s_ = 0.0f, current_s_ = 0.0f, hold_s_ = 0.0f;
  int miss_ = 0, volt_low_ = 0;
  float last_lag_deg_ = 0.0f;
};

}  // namespace niu
