// Modes and safety of the NiuNiu firmware, without the hardware (main.cpp does the bus, the IMU and the links).
//
// Modes:   OFF -stand-> STAND_RAMP (1.5 s or longer from a far pose, measured pose -> q = 0) -> STAND (hold q = 0)
//          STAND -run-> RUN (policy)
//          RUN -stop-> STOP_RAMP (0.75 s, last targets -> 0) -> STAND;   any -off-> OFF;   OFF -jog-> JOG
//          STAND -kick-> KICK (scripted left-front kick, ~2.5 s) -> STAND; `stop` in its first three phases returns
//          FL to 0 (kKickReturnS), then the weight shift (t_shift); later phases already return
//          OFF -sweep-> SWEEP (one servo through raw counts, main.cpp + niu_sweep.h; no calibration, no targets here)
//          any fault -> FAULT (torque off, latched until `off`)
// Limits:  per joint and asymmetric (JointLimits, niu_calib.h): STAND / RUN within the travel intersected with the
//          policy's +-LIM, JOG within the whole travel. Until SetLimits the policy's +-LIM serves for both.
// Safety:  targets clamped to those limits and rate limited per cycle (ShapeTargets); faults (SafetyMonitor)
//          for tilt, a servo that stops answering, low voltage, loop overruns, a stale IMU; the command falls back to 0
//          when none came for kCmdTimeoutMs (CommandHolder); a page-started run stops when its commands stop for
//          kRunLeaseMs (RunLease); start conditions (CanStand / CanRun).
// Start:   `stand` accepts the torque-off rest pose with the waist sagged: the mid body (not the cross) must be upright,
//          the waist joints may start anywhere inside their servo travel and ramp from the measured angle, the legs
//          inside their policy range; during the stand ramp the tilt fault watches the mid body. `run` needs the
//          finished stand, the cross itself upright and every joint measured inside its policy range.
// Pure logic, no Arduino: test/run_native.sh.

#pragma once

#include <stdint.h>

#include "niu_calib.h"
#include "niu_config.h"

namespace niu {

enum class Mode : uint8_t {
  kOff = 0, kJog = 1, kStandRamp = 2, kStand = 3, kRun = 4, kStopRamp = 5, kFault = 6, kSweep = 7, kKick = 8
};
// Phases of the kick (KickTargets) and of a `stop` during it.
enum class KickPhase : uint8_t {
  kIdle = 0, kShift = 1, kWind = 2, kStrike = 3, kReturn = 4, kUnshift = 5, kDone = 6, kStopLeg = 7, kStopShift = 8
};
const char* KickPhaseName(KickPhase p);
enum class Fault : uint8_t {
  kNone = 0,
  kTilt = 1,         // cross tilted past kTiltOffDeg
  kServoLost = 2,    // a servo missed kMissOff reads in a row
  kLowVolt = 3,      // lowest servo voltage under kVoltOffV for kVoltLowCycles
  kOverrun = 4,      // control period too long
  kImuStale = 5,     // no new IMU sample for kImuStaleUs
  kBadValue = 6,     // a NaN / inf reached the targets
  kTorqueWrite = 7,  // a servo did not take its gains / first goal
  kRemote = 8,       // `off` from WiFi /off or USB while running (not an error; logged as the reason)
};

const char* ModeName(Mode m);
const char* FaultName(Fault f);

// Per-cycle sensing, as the safety check needs it.
struct Sense {
  bool read_ok[kJoints] = {};
  float min_volt_v = 0.0f;   // over the servos that answered this cycle; 0 if none
  float tilt_deg = 0.0f;       // the cross
  float mid_tilt_deg = 0.0f;   // the mid body (MidBodyTiltDeg)
  bool standing_up = false;    // STAND_RAMP: the tilt fault watches mid_tilt_deg instead of tilt_deg
  bool imu_fresh = false;
  bool tilt_valid = false;   // IMU mount calibrated
  uint32_t period_us = 0;    // since the previous cycle's start; 0 on the first
};

class SafetyMonitor {
 public:
  void Reset();
  // Counts only while `torque` is on (Reset at torque on). Returns the first fault found, kNone otherwise; *joint is
  // the servo for kServoLost (else -1).
  Fault Check(const Sense& s, bool torque, uint8_t torque_mask, int* joint);

 private:
  int miss_[kJoints] = {};
  int volt_low_ = 0;
  int overrun_ = 0;
};

// want (rad) -> out: clamped to [lo, hi], then at most kMaxStepRad away from prev (when have_prev). Non-finite -> prev
// (or 0); returns false if any value was non-finite. Joints in free_mask (bit j) skip the rate limit (still clamped):
// only the kick's strike, KickPhase::kStrike, uses it, for FL.
bool ShapeTargets(const float want[kJoints], const float prev[kJoints], bool have_prev, const float lo[kJoints],
                  const float hi[kJoints], float out[kJoints], uint8_t free_mask = 0);

class CommandHolder {
 public:
  // Clamped to [kVxMin, kVxMax] x [-kWzMax, kWzMax]. Returns false (and keeps nothing) for non-finite values.
  bool Set(float vx, float wz, uint32_t now_ms);
  void Clear() { have_ = false; }
  // The command now: 0, 0 once kCmdTimeoutMs passed since the last Set.
  void Get(uint32_t now_ms, float cmd[2]) const;
  bool fresh(uint32_t now_ms) const { return have_ && now_ms - at_ms_ <= kCmdTimeoutMs; }

 private:
  bool have_ = false;
  float vx_ = 0.0f, wz_ = 0.0f;
  uint32_t at_ms_ = 0;
};

struct Readiness {
  bool calib = false;          // zero, all signs, IMU mount
  bool limits_ok = false;      // every joint keeps kMinSideRad on each side (JointLimits::ok)
  bool all_present = false;    // all six servos answered the last read
  bool imu_ok = false;         // IMU found and fresh
  bool bias_ok = false;        // gyro bias found from a still second
  bool policy_on_base = false; // the embedded policy was trained with the IMU on the cross
  bool joints_in_range = false;  // every joint measured inside its policy range (+ kBeyondLimitRad): Modes::InRange
  float tilt_deg = 180.0f;       // the cross
  float stand_tilt_deg = 180.0f; // the mid body (MidBodyTiltDeg)
  float min_volt_v = 0.0f;
};
// nullptr when allowed, else the reason (English, short; the host tool and the phone page translate the common ones).
// CanStand: the mid body within kTiltStartDeg and the cross within kTiltStandCrossMaxDeg. CanRun: everything of
// CanStand, plus the cross itself within kTiltStartDeg, every joint inside its policy range, the gyro bias, the policy.
const char* CanStand(const Readiness& r);
const char* CanRun(const Readiness& r);
// The kick: CanStand, the cross itself within kTiltStartDeg and every joint inside its policy range (as `run`), without
// the policy's own needs (gyro bias, IMU body). The mode (a finished STAND) is Modes::Kick's.
const char* CanKick(const Readiness& r);

// ---- kick keyframes (sim/kick.py targets(); test: sim/results/kick_vectors.json) ----
// p: kKickParams values in kKickNames order. Total length 2 t_shift + t_wind + kKickHoldS + kKickReturnS.
float KickDuration(const float p[kKickParams]);
// The six targets (policy order) at time t (s) since the kick started, and the phase; true once t >= the duration (the
// targets are then 0, the stand).
bool KickTargets(const float p[kKickParams], float t, float out[kJoints], KickPhase* phase);
// Index of a parameter name (kKickNames), or -1.
int KickParamIndex(const char* name);

// `run lease` (the phone page): the run goes back to the stand once no command came for kRunLeaseMs.
class RunLease {
 public:
  void Start(uint32_t now_ms) { on_ = true; at_ms_ = now_ms; }
  void Touch(uint32_t now_ms) { at_ms_ = now_ms; }  // a `cmd` arrived
  void Clear() { on_ = false; }
  bool on() const { return on_; }
  bool Expired(uint32_t now_ms) const { return on_ && now_ms - at_ms_ > kRunLeaseMs; }

 private:
  bool on_ = false;
  uint32_t at_ms_ = 0;
};

class Modes {
 public:
  Modes();
  Mode mode() const { return mode_; }
  Fault fault() const { return fault_; }
  int fault_joint() const { return fault_joint_; }
  bool torque_on() const { return mode_ != Mode::kOff && mode_ != Mode::kFault; }
  // Servos that have torque (bit j): all six except in JOG and SWEEP.
  uint8_t torque_mask() const;
  // Whether the policy must run this cycle.
  bool policy_active() const { return mode_ == Mode::kRun; }

  // Requests: nullptr when accepted, else why not. Start conditions (CanStand / CanRun) are the caller's.
  // OFF / JOG -> STAND_RAMP from the measured pose (jogged joints: their held target). Refused when a leg is beyond its
  // policy range or a waist joint beyond its servo travel (each by more than kBeyondLimitRad).
  const char* Stand(const float q_meas[kJoints]);
  const char* Run();                               // STAND -> RUN
  // STAND -> KICK with these parameters (copied). Refused when a keyframe angle lies more than kKickCutRad outside the
  // joint's policy range (smaller excesses are clamped), or a parameter is outside kKickLo..kKickHi.
  const char* Kick(const float p[kKickParams]);
  // RUN -> STOP_RAMP; KICK in shift / wind / strike -> FL back to 0, then the shift back to 0 (KickPhase kStopLeg,
  // kStopShift), all from the current targets; KICK returning already: no change; else no-op.
  const char* Stop();
  void Off();                                      // any -> OFF, clears a fault
  void Trip(Fault f, int joint);                   // -> FAULT
  // OFF / JOG: joint j (torqued from now on) to its current target (or q_meas[j] when new) + delta, within the travel.
  const char* Jog(int j, float delta, const float q_meas[kJoints]);
  // OFF -> SWEEP of joint j (torque on that servo only; main.cpp drives its goal in raw counts). Off() ends it.
  const char* Sweep(int j);
  int sweep_joint() const { return mode_ == Mode::kSweep ? sweep_joint_ : -1; }

  // Limits from the calibration (ComputeLimits); before the first call +-LIM for both paths.
  void SetLimits(const JointLimits& l);
  const float* lo() const { return lo_; }
  const float* hi() const { return hi_; }
  // Every joint of q within its policy range + slack (what `run` needs measured).
  bool InRange(const float q[kJoints], float slack) const;

  // This cycle's targets (rad), shaped (ShapeTargets against the previous cycle's, the policy's limits); `policy_target`
  // (RUN) may be null otherwise. dt_s: cycle period. False if a non-finite value had to be replaced (a fault).
  bool Targets(float dt_s, const float* policy_target, float out[kJoints]);
  // The targets of the last Targets() call (or where a ramp / jog starts).
  const float* last() const { return last_; }
  float ramp_fraction() const { return t_ramp_ / (ramp_s_ > 0 ? ramp_s_ : 1.0f); }
  float ramp_seconds() const { return ramp_s_; }
  KickPhase kick_phase() const { return mode_ == Mode::kKick ? kick_phase_ : KickPhase::kIdle; }
  float kick_time() const { return kick_t_; }        // since the kick (or its stop) started
  const float* kick_params() const { return kick_p_; }

 private:
  // from: clamped to [lo, hi] (STOP_RAMP), or for a stand (wide) the waist to its travel; the ramp's own limits
  // cover from..0, so its first target is `from` and nothing jumps.
  void StartRamp(const float from[kJoints], float seconds, Mode m, bool wide);

  Mode mode_ = Mode::kOff;
  Fault fault_ = Fault::kNone;
  int fault_joint_ = -1;
  uint8_t jog_mask_ = 0;
  int sweep_joint_ = -1;
  float lo_[kJoints], hi_[kJoints];    // STAND / RUN
  float tlo_[kJoints], thi_[kJoints];  // JOG (the whole travel)
  bool InPolicyRange(int j, float v, float slack) const { return v >= lo_[j] - slack && v <= hi_[j] + slack; }
  float jog_target_[kJoints] = {};
  float ramp_from_[kJoints] = {};
  float rlo_[kJoints] = {}, rhi_[kJoints] = {};  // the running ramp's limits
  float kick_p_[kKickParams] = {};
  float kick_t_ = 0.0f;
  KickPhase kick_phase_ = KickPhase::kIdle;
  float stop_from_[kJoints] = {};   // targets when a `stop` came during the kick
  float stop_leg_s_ = 0.0f;         // FL's return in that stop (0 when FL was at 0 already)
  float ramp_s_ = 0.0f;
  float t_ramp_ = 0.0f;
  float last_[kJoints] = {};
};

// Smoothstep 0..1 (zero velocity at both ends).
float Smooth(float x);
// The stand ramp's length for a start `from` (rad): kStandRampS, longer when the farthest joint would move faster than
// kStandRampAvgRadS on average, at most kStandRampMaxS.
float StandRampSeconds(const float from[kJoints]);
// The waist joints (waist_yaw, waist_pitch): `stand` may start them anywhere inside their travel.
inline bool IsWaist(int j) { return j == 0 || j == 1; }
constexpr int kWaistPitch = 1;

}  // namespace niu
