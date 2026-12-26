#include "niu_control.h"

#include <math.h>
#include <string.h>

#include "niu_policy_data.h"

namespace niu {

const char* ModeName(Mode m) {
  switch (m) {
    case Mode::kOff: return "off";
    case Mode::kJog: return "jog";
    case Mode::kStandRamp: return "stand_ramp";
    case Mode::kStand: return "stand";
    case Mode::kRun: return "run";
    case Mode::kStopRamp: return "stop_ramp";
    case Mode::kFault: return "fault";
    case Mode::kSweep: return "sweep";
    case Mode::kKick: return "kick";
  }
  return "?";
}

const char* KickPhaseName(KickPhase p) {
  switch (p) {
    case KickPhase::kIdle: return "idle";
    case KickPhase::kShift: return "shift";
    case KickPhase::kWind: return "wind";
    case KickPhase::kStrike: return "strike";
    case KickPhase::kReturn: return "return";
    case KickPhase::kUnshift: return "unshift";
    case KickPhase::kDone: return "done";
    case KickPhase::kStopLeg: return "stop_leg";
    case KickPhase::kStopShift: return "stop_shift";
  }
  return "?";
}

const char* FaultName(Fault f) {
  switch (f) {
    case Fault::kNone: return "none";
    case Fault::kTilt: return "tilt";
    case Fault::kServoLost: return "servo_lost";
    case Fault::kLowVolt: return "low_volt";
    case Fault::kOverrun: return "overrun";
    case Fault::kImuStale: return "imu_stale";
    case Fault::kBadValue: return "bad_value";
    case Fault::kTorqueWrite: return "torque_write";
    case Fault::kRemote: return "remote_off";
  }
  return "?";
}

float Smooth(float x) {
  if (x <= 0.0f) return 0.0f;
  if (x >= 1.0f) return 1.0f;
  return x * x * (3.0f - 2.0f * x);
}

float StandRampSeconds(const float from[kJoints]) {
  float far = 0.0f;
  for (int j = 0; j < kJoints; ++j) {
    if (isfinite(from[j]) && fabsf(from[j]) > far) far = fabsf(from[j]);
  }
  float t = far / kStandRampAvgRadS;
  if (t < kStandRampS) t = kStandRampS;
  if (t > kStandRampMaxS) t = kStandRampMaxS;
  return t;
}

// ---- SafetyMonitor -------------------------------------------------------------------------------------------------

void SafetyMonitor::Reset() {
  for (int j = 0; j < kJoints; ++j) miss_[j] = 0;
  volt_low_ = 0;
  overrun_ = 0;
}

Fault SafetyMonitor::Check(const Sense& s, bool torque, uint8_t mask, int* joint) {
  *joint = -1;
  if (!torque) {
    Reset();
    return Fault::kNone;
  }
  for (int j = 0; j < kJoints; ++j) {
    miss_[j] = s.read_ok[j] ? 0 : miss_[j] + 1;
  }
  for (int j = 0; j < kJoints; ++j) {
    if (((mask >> j) & 1u) && miss_[j] >= kMissOff) {
      *joint = j;
      return Fault::kServoLost;
    }
  }
  if (s.period_us > kOverrunHardUs) return Fault::kOverrun;
  overrun_ = s.period_us > kOverrunUs ? overrun_ + 1 : 0;
  if (overrun_ >= kOverrunCycles) return Fault::kOverrun;
  // A cycle where no servo answered says nothing about the voltage (the servo-lost check covers it).
  if (s.min_volt_v > 0.0f) volt_low_ = s.min_volt_v < kVoltOffV ? volt_low_ + 1 : 0;
  if (volt_low_ >= kVoltLowCycles) return Fault::kLowVolt;
  // JOG holds single joints on the bench: the robot may lie in any pose, so neither the IMU nor the tilt counts there.
  const bool whole_robot = mask == (1u << kJoints) - 1u;
  if (whole_robot && !s.imu_fresh) return Fault::kImuStale;
  // STAND_RAMP from the sagged rest pose: the cross may start near 41 deg; the mid body is what says "fallen" there.
  const float tilt = s.standing_up ? s.mid_tilt_deg : s.tilt_deg;
  if (whole_robot && s.tilt_valid && !(tilt <= kTiltOffDeg)) return Fault::kTilt;
  return Fault::kNone;
}

bool ShapeTargets(const float want[kJoints], const float prev[kJoints], bool have_prev, const float lo[kJoints],
                  const float hi[kJoints], float out[kJoints], uint8_t free_mask) {
  bool finite = true;
  for (int j = 0; j < kJoints; ++j) {
    float v = want[j];
    if (!isfinite(v)) {
      finite = false;
      v = have_prev ? prev[j] : 0.0f;
    }
    if (v > hi[j]) v = hi[j];
    if (v < lo[j]) v = lo[j];
    if (have_prev && !((free_mask >> j) & 1u)) {
      if (v > prev[j] + kMaxStepRad) v = prev[j] + kMaxStepRad;
      if (v < prev[j] - kMaxStepRad) v = prev[j] - kMaxStepRad;
    }
    out[j] = v;
  }
  return finite;
}

// ---- CommandHolder -------------------------------------------------------------------------------------------------

bool CommandHolder::Set(float vx, float wz, uint32_t now_ms) {
  if (!isfinite(vx) || !isfinite(wz)) return false;
  vx_ = vx < kVxMin ? kVxMin : (vx > kVxMax ? kVxMax : vx);
  wz_ = wz < -kWzMax ? -kWzMax : (wz > kWzMax ? kWzMax : wz);
  at_ms_ = now_ms;
  have_ = true;
  return true;
}

void CommandHolder::Get(uint32_t now_ms, float cmd[2]) const {
  if (fresh(now_ms)) {
    cmd[0] = vx_;
    cmd[1] = wz_;
  } else {
    cmd[0] = cmd[1] = 0.0f;
  }
}

// ---- start conditions ----------------------------------------------------------------------------------------------

const char* CanStand(const Readiness& r) {
  if (!r.calib) return "calibration incomplete";
  if (!r.limits_ok) return "joint range too small (calib show)";
  if (!r.all_present) return "not all six servos answer";
  if (!r.imu_ok) return "no IMU";
  if (r.min_volt_v < kVoltStartV) return "battery low";
  if (!(r.stand_tilt_deg <= kTiltStartDeg) || !(r.tilt_deg <= kTiltStandCrossMaxDeg)) return "not upright";
  return nullptr;
}

const char* CanRun(const Readiness& r) {
  const char* s = CanStand(r);
  if (s != nullptr) return s;
  if (!(r.tilt_deg <= kTiltStartDeg)) return "not upright";
  if (!r.joints_in_range) return "not at the stand pose yet (a joint is outside its walking range)";
  if (!r.bias_ok) return "gyro bias: no still second yet";
  if (!r.policy_on_base) return "policy was not trained with the IMU on the cross";
  return nullptr;
}

const char* CanKick(const Readiness& r) {
  const char* s = CanStand(r);
  if (s != nullptr) return s;
  if (!(r.tilt_deg <= kTiltStartDeg)) return "not upright";
  if (!r.joints_in_range) return "not at the stand pose yet (a joint is outside its walking range)";
  return nullptr;
}

// ---- kick keyframes ------------------------------------------------------------------------------------------------

namespace {
enum { kYaw = 0, kPitch, kFR, kRL, kRR, kWindup, kStrikeAngle, kTShift, kTWind };
constexpr int kFL = 2;
// The weight-shift pose in policy order (FL 0).
void KickPose(const float p[kKickParams], float pose[kJoints]) {
  pose[0] = p[kYaw];
  pose[1] = p[kPitch];
  pose[2] = 0.0f;
  pose[3] = p[kFR];
  pose[4] = p[kRL];
  pose[5] = p[kRR];
}
}  // namespace

float KickDuration(const float p[kKickParams]) {
  return 2.0f * p[kTShift] + p[kTWind] + kKickHoldS + kKickReturnS;
}

int KickParamIndex(const char* name) {
  if (name == nullptr) return -1;
  for (int i = 0; i < kKickParams; ++i) {
    if (!strcmp(name, kKickNames[i])) return i;
  }
  return -1;
}

bool KickTargets(const float p[kKickParams], float t, float out[kJoints], KickPhase* phase) {
  float pose[kJoints];
  KickPose(p, pose);
  const float t1 = p[kTShift], t2 = t1 + p[kTWind], t3 = t2 + kKickHoldS, t4 = t3 + kKickReturnS, t5 = t4 + p[kTShift];
  KickPhase ph;
  if (t < t1) {
    const float s = Smooth(t / t1);
    for (int j = 0; j < kJoints; ++j) out[j] = pose[j] * s;
    ph = KickPhase::kShift;
  } else if (t < t4) {
    for (int j = 0; j < kJoints; ++j) out[j] = pose[j];
    if (t < t2) {
      out[kFL] = p[kWindup] * Smooth((t - t1) / p[kTWind]);
      ph = KickPhase::kWind;
    } else if (t < t3) {
      out[kFL] = p[kStrikeAngle];  // the target jumps: the servo swings as fast as it can
      ph = KickPhase::kStrike;
    } else {
      out[kFL] = p[kStrikeAngle] * (1.0f - Smooth((t - t3) / kKickReturnS));
      ph = KickPhase::kReturn;
    }
  } else {
    const float s = Smooth((t - t4) / p[kTShift]);
    for (int j = 0; j < kJoints; ++j) out[j] = pose[j] * (1.0f - s);
    ph = t >= t5 ? KickPhase::kDone : KickPhase::kUnshift;
  }
  if (phase != nullptr) *phase = ph;
  return t >= t5;
}

// ---- Modes ---------------------------------------------------------------------------------------------------------

Modes::Modes() {
  for (int j = 0; j < kJoints; ++j) {
    lo_[j] = tlo_[j] = -pol::kLim[j];
    hi_[j] = thi_[j] = pol::kLim[j];
  }
}

void Modes::SetLimits(const JointLimits& l) {
  if (!l.have) return;
  for (int j = 0; j < kJoints; ++j) {
    lo_[j] = l.lo[j];
    hi_[j] = l.hi[j];
    tlo_[j] = l.travel_lo[j];
    thi_[j] = l.travel_hi[j];
  }
}

uint8_t Modes::torque_mask() const {
  if (!torque_on()) return 0;
  if (mode_ == Mode::kJog) return jog_mask_;
  if (mode_ == Mode::kSweep) return static_cast<uint8_t>(1u << sweep_joint_);
  return static_cast<uint8_t>((1u << kJoints) - 1u);
}

bool Modes::InRange(const float q[kJoints], float slack) const {
  for (int j = 0; j < kJoints; ++j) {
    if (!InPolicyRange(j, q[j], slack)) return false;  // NaN fails too
  }
  return true;
}

void Modes::StartRamp(const float from[kJoints], float seconds, Mode m, bool wide) {
  for (int j = 0; j < kJoints; ++j) {
    const bool travel = wide && IsWaist(j);
    const float lo = travel ? tlo_[j] : lo_[j], hi = travel ? thi_[j] : hi_[j];
    float v = from[j];
    if (!isfinite(v)) v = 0.0f;
    if (v > hi) v = hi;
    if (v < lo) v = lo;
    ramp_from_[j] = v;
    last_[j] = v;
    // The ramp runs monotonically from v to 0: its own limits are the policy range widened to include v.
    rlo_[j] = v < lo_[j] ? v : lo_[j];
    rhi_[j] = v > hi_[j] ? v : hi_[j];
  }
  ramp_s_ = seconds;
  t_ramp_ = 0.0f;
  mode_ = m;
}

const char* Modes::Stand(const float q_meas[kJoints]) {
  if (mode_ == Mode::kFault) return "fault: send off first";
  if (mode_ == Mode::kStand || mode_ == Mode::kStandRamp) return nullptr;
  if (mode_ == Mode::kRun || mode_ == Mode::kStopRamp) return "running: use stop";
  if (mode_ == Mode::kKick) return "kicking: wait or stop";
  if (mode_ == Mode::kSweep) return "sweeping: send off first";
  // From JOG: start where the jogged joints are held, the rest where they are. The legs inside the policy's range (a jog
  // may have gone beyond it, into the rest of the travel); the waist anywhere inside its travel: with the torque off it
  // sags far beyond the policy's +-0.6 rad, and the ramp starts at the measured angle, so its target never jumps.
  float from[kJoints];
  for (int j = 0; j < kJoints; ++j) {
    from[j] = (mode_ == Mode::kJog && ((jog_mask_ >> j) & 1u)) ? jog_target_[j] : q_meas[j];
    if (!isfinite(from[j])) return "joint not read";
    if (IsWaist(j)) {
      if (!(from[j] >= tlo_[j] - kBeyondLimitRad && from[j] <= thi_[j] + kBeyondLimitRad)) return "waist beyond its travel";
    } else if (!InPolicyRange(j, from[j], kBeyondLimitRad)) {
      return "a joint is beyond its limit: turn it toward 0 by hand";
    }
  }
  jog_mask_ = 0;
  StartRamp(from, StandRampSeconds(from), Mode::kStandRamp, true);
  return nullptr;
}

const char* Modes::Run() {
  if (mode_ == Mode::kRun) return nullptr;
  if (mode_ == Mode::kKick) return "kicking: wait or stop";
  if (mode_ != Mode::kStand) return mode_ == Mode::kStandRamp || mode_ == Mode::kStopRamp ? "wait for the stand" : "stand first";
  mode_ = Mode::kRun;
  return nullptr;
}

const char* Modes::Kick(const float p[kKickParams]) {
  if (mode_ == Mode::kKick) return "kick already playing";
  if (mode_ == Mode::kRun || mode_ == Mode::kStopRamp) return "running: use stop";
  if (mode_ != Mode::kStand) return mode_ == Mode::kStandRamp ? "wait for the stand" : "stand first";
  for (int i = 0; i < kKickParams; ++i) {
    if (!(p[i] >= kKickLo[i] && p[i] <= kKickHi[i])) return "kick parameter out of bounds (kick show)";
  }
  // Every keyframe angle against the joint's policy range: the pose, then FL's wind-up and strike.
  float pose[kJoints];
  KickPose(p, pose);
  for (int j = 0; j < kJoints; ++j) {
    if (j == kFL) continue;
    if (pose[j] > hi_[j] + kKickCutRad || pose[j] < lo_[j] - kKickCutRad) return "kick: the weight-shift pose is beyond a joint limit";
  }
  if (p[kWindup] > hi_[kFL] + kKickCutRad) return "kick: the wind-up is beyond FL's limit";
  if (p[kStrikeAngle] < lo_[kFL] - kKickCutRad) return "kick: the kick angle is beyond FL's limit";
  memcpy(kick_p_, p, sizeof(kick_p_));
  kick_t_ = 0.0f;
  kick_phase_ = KickPhase::kShift;
  mode_ = Mode::kKick;
  return nullptr;
}

const char* Modes::Stop() {
  if (mode_ == Mode::kRun) StartRamp(last_, kStopRampS, Mode::kStopRamp, false);
  if (mode_ == Mode::kKick &&
      (kick_phase_ == KickPhase::kShift || kick_phase_ == KickPhase::kWind || kick_phase_ == KickPhase::kStrike)) {
    // From the current targets: the leg first (still on three feet in the shift pose), then the shift.
    memcpy(stop_from_, last_, sizeof(stop_from_));
    stop_leg_s_ = fabsf(last_[kFL]) > 0.005f ? kKickReturnS : 0.0f;
    kick_t_ = 0.0f;
    kick_phase_ = stop_leg_s_ > 0.0f ? KickPhase::kStopLeg : KickPhase::kStopShift;
  }
  return nullptr;
}

void Modes::Off() {
  mode_ = Mode::kOff;
  fault_ = Fault::kNone;
  fault_joint_ = -1;
  jog_mask_ = 0;
  sweep_joint_ = -1;
  kick_phase_ = KickPhase::kIdle;
}

void Modes::Trip(Fault f, int joint) {
  mode_ = Mode::kFault;
  fault_ = f;
  fault_joint_ = joint;
  jog_mask_ = 0;
  sweep_joint_ = -1;
  kick_phase_ = KickPhase::kIdle;
}

const char* Modes::Sweep(int j) {
  if (j < 0 || j >= kJoints) return "no such joint";
  if (mode_ != Mode::kOff) return mode_ == Mode::kFault ? "fault latched: send off first" : "torque on: send off first";
  sweep_joint_ = j;
  jog_mask_ = 0;
  mode_ = Mode::kSweep;
  return nullptr;
}

const char* Modes::Jog(int j, float delta, const float q_meas[kJoints]) {
  if (j < 0 || j >= kJoints) return "no such joint";
  if (mode_ != Mode::kOff && mode_ != Mode::kJog) return "jog only with the torque off (send off first)";
  if (!isfinite(delta) || fabsf(delta) > kJogMaxRad + 1e-6f) return "jog step larger than 10 deg";
  if (mode_ == Mode::kOff) jog_mask_ = 0;
  const float base = ((jog_mask_ >> j) & 1u) ? jog_target_[j] : q_meas[j];
  if (!isfinite(base)) return "joint not read";
  if (!(base >= tlo_[j] - kBeyondLimitRad && base <= thi_[j] + kBeyondLimitRad)) return "joint beyond its travel";
  float t = base + delta;
  if (t > thi_[j]) t = thi_[j];
  if (t < tlo_[j]) t = tlo_[j];
  if (!((jog_mask_ >> j) & 1u)) {
    // A newly torqued joint starts at its measured position (no jump), then moves by delta through ShapeTargets.
    last_[j] = q_meas[j];
  }
  jog_target_[j] = t;
  jog_mask_ = static_cast<uint8_t>(jog_mask_ | (1u << j));
  mode_ = Mode::kJog;
  return nullptr;
}

bool Modes::Targets(float dt_s, const float* policy_target, float out[kJoints]) {
  float want[kJoints];
  switch (mode_) {
    case Mode::kStandRamp:
    case Mode::kStopRamp: {
      t_ramp_ += dt_s;
      const float s = t_ramp_ >= ramp_s_ - 1e-4f ? 1.0f : Smooth(t_ramp_ / ramp_s_);
      for (int j = 0; j < kJoints; ++j) want[j] = ramp_from_[j] * (1.0f - s);
      if (t_ramp_ >= ramp_s_ - 1e-4f) mode_ = Mode::kStand;  // float sum of 0.02 s steps
      break;
    }
    case Mode::kStand:
      for (int j = 0; j < kJoints; ++j) want[j] = 0.0f;
      break;
    case Mode::kRun:
      for (int j = 0; j < kJoints; ++j) want[j] = policy_target != nullptr ? policy_target[j] : last_[j];
      break;
    case Mode::kJog:
      for (int j = 0; j < kJoints; ++j) want[j] = ((jog_mask_ >> j) & 1u) ? jog_target_[j] : last_[j];
      break;
    case Mode::kKick: {
      kick_t_ += dt_s;
      if (kick_phase_ == KickPhase::kStopLeg || kick_phase_ == KickPhase::kStopShift) {
        // `stop` during the kick: FL from where it was to 0, the rest held; then everything to 0 over t_shift.
        const float t_shift = kick_p_[kTShift];
        for (int j = 0; j < kJoints; ++j) want[j] = stop_from_[j];
        if (kick_t_ < stop_leg_s_) {
          want[kFL] = stop_from_[kFL] * (1.0f - Smooth(kick_t_ / stop_leg_s_));
          kick_phase_ = KickPhase::kStopLeg;
        } else {
          const float s = Smooth((kick_t_ - stop_leg_s_) / t_shift);
          for (int j = 0; j < kJoints; ++j) want[j] = stop_from_[j] * (1.0f - s);
          want[kFL] = 0.0f;
          kick_phase_ = KickPhase::kStopShift;
          if (kick_t_ >= stop_leg_s_ + t_shift - 1e-4f) mode_ = Mode::kStand;
        }
      } else if (KickTargets(kick_p_, kick_t_, want, &kick_phase_)) {
        mode_ = Mode::kStand;
      }
      break;
    }
    case Mode::kOff:
    case Mode::kFault:
    case Mode::kSweep:
      for (int j = 0; j < kJoints; ++j) want[j] = last_[j];
      break;
  }
  if (!torque_on() || mode_ == Mode::kSweep) {  // SWEEP: the goal is main.cpp's, in raw counts
    for (int j = 0; j < kJoints; ++j) out[j] = last_[j];
    return true;
  }
  const bool jog = mode_ == Mode::kJog;
  const bool ramp = mode_ == Mode::kStandRamp || mode_ == Mode::kStopRamp;
  const float* lo = jog ? tlo_ : ramp ? rlo_ : lo_;
  const float* hi = jog ? thi_ : ramp ? rhi_ : hi_;
  // The strike is the point of the kick: FL's target jumps from the wind-up to the kick angle in one cycle (1.6 rad with
  // the defaults), and the servo's own speed is the limit, as in the sim. Only there, only FL; still clamped.
  const uint8_t free_mask = (mode_ == Mode::kKick && kick_phase_ == KickPhase::kStrike) ? (1u << kFL) : 0u;
  const bool finite = ShapeTargets(want, last_, true, lo, hi, out, free_mask);
  for (int j = 0; j < kJoints; ++j) last_[j] = out[j];
  return finite;
}

}  // namespace niu
