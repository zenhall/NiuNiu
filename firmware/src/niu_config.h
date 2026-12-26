// NiuNiu firmware: the fixed numbers in one place (firmware/README.md, sim/onboard/README.md).
//
// Pure data, no Arduino: the native tests (test/run_native.sh) include it too.

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace niu {

constexpr int kJoints = 6;
// Joint / policy / bus-slot order (model/README.md).
constexpr const char* kJointNames[kJoints] = {"waist_yaw", "waist_pitch", "FL", "FR", "RL", "RR"};
// Servo IDs (firmware/README.md): none of them is an OpenOstr ID (11-15, 21-25, 31-35) or the factory ID 1.
constexpr uint8_t kServoIds[kJoints] = {41, 42, 43, 44, 45, 46};
constexpr uint8_t kIdMin = 41;
constexpr uint8_t kIdMax = 46;

// Gains as the model was fitted (onboard.md): P 8000, D 600; I, deadband and punch left as the servo has them;
// mode-1 acceleration / deceleration 0 (no profile), as OpenOstr's on-board runs.
constexpr uint16_t kGainP = 8000;
constexpr uint16_t kGainD = 600;
constexpr uint8_t kGoalAcc = 0;
constexpr uint8_t kGoalDec = 0;

// EM-2030 register units: 0..3000 counts over 300 deg, i.e. 0.1 deg per count (EM3
// counts_per_rad). The position and the goal move in steps of 3-4 counts (10-bit, 0.322 deg), but the unit stays 0.1 deg.
constexpr float kCountsPerRad = 572.957795f;   // 3000 / radians(300)
constexpr int kCountMax = 3000;
constexpr int kCountMargin = 20;                // a goal never closer than 2 deg to either end of the travel

// ---- Timing ---------------------------------------------------------------------------------------------------------
constexpr uint32_t kPeriodUs = 20000;            // 50 Hz, the policy's rate
constexpr uint32_t kServoReplyTimeoutUs = 1500;
// Goals go out this long after the cycle start (the servo reads happen in its first ~4 ms). The policy was trained with a
// goal acting 10-30 ms after the readings (sim/onboard/README.md "Latency", nominal 22 ms); sending at once would
// be ~5 ms, faster than anything it saw. 12 ms puts reading -> goal at about 9-14 ms. `delay <ms>` changes it (0..16,
// RAM only, back to this at boot).
constexpr uint32_t kGoalOffsetUs = 12000;
constexpr uint32_t kGoalOffsetMaxUs = 16000;

// ---- Safety (README "安全") ------------------------------------------------------------------------------------------
// Largest change of any joint target from one 20 ms cycle to the next: 0.25 rad = 12.5 rad/s, twice the servo's free
// speed (spec: about 5.8 rad/s) and above the policy's own swing (sim peak target rate 6-7 rad/s, 0.12-0.14 rad per
// cycle): it only cuts glitches, not the gait.
constexpr float kMaxStepRad = 0.25f;
// Torque off when the cross tilts more than this from upright (training ended episodes at 60 deg).
constexpr float kTiltOffDeg = 45.0f;
// `stand` and `run` only start this close to upright. `run` (and the tilt fault once the stand ramp is over) measure the
// cross itself; `stand` and its ramp measure the mid body (MidBodyTilt, niu_calib.h): the cross turned by half the
// waist pitch, the frame halfway between the rear and the front. With the torque off the waist sags (measured
// 2026-12-18: waist_pitch about -60 deg, cross 27 deg, all four feet down): the mid body is then about 3 deg, while a
// robot on its side (90 deg) or back (>= 135 deg) stays far beyond.
constexpr float kTiltStartDeg = 20.0f;
// `stand` also refuses a cross tilted more than this whatever the waist says: a fold with the feet down tilts the cross
// by about 0.45 x the waist pitch, 41 deg at the waist's +-90 deg collision-free end; beyond that something is wrong.
constexpr float kTiltStandCrossMaxDeg = 50.0f;
// Torque off when any servo misses this many reads in a row (60 ms).
constexpr int kMissOff = 3;
// Torque off when the lowest servo voltage stays under this for kVoltLowCycles (2S LiPo: 3.2 V per cell);
// `stand` refused under kVoltStartV.
constexpr float kVoltOffV = 6.4f;
constexpr int kVoltLowCycles = 25;               // 0.5 s: steps sag the bus for a few ms
constexpr float kVoltStartV = 6.8f;
// Torque off when the cycle period exceeds kOverrunUs kOverrunCycles times in a row, or once exceeds kOverrunHardUs.
constexpr uint32_t kOverrunUs = 40000;
constexpr int kOverrunCycles = 3;
constexpr uint32_t kOverrunHardUs = 100000;
// Torque off when no new IMU sample came for this long while the torque is on.
constexpr uint32_t kImuStaleUs = 50000;
// The velocity command falls back to 0 when none has arrived for this long (USB or WiFi).
constexpr uint32_t kCmdTimeoutMs = 1000;
// Commands are clamped to what the policy does in the sim (sim/onboard/README.md "Commands").
// vx above 0.18 is outside the trained range: checked in the sim (256 robots, 10 s): 0.22 -> 0.147 m/s,
// 0.25 -> 0.155 m/s, no fall; at 0.30 the speed no longer rises.
constexpr float kVxMin = -0.06f;
constexpr float kVxMax = 0.25f;
constexpr float kWzMax = 0.40f;

// ---- Modes ---------------------------------------------------------------------------------------------------------
// Stand ramp, measured pose -> q = 0 (smoothstep): kStandRampS, or longer when a joint starts far from 0, so that the
// mean speed of the farthest joint stays at kStandRampAvgRadS (smoothstep peak 1.5x: 34 deg/s). Every pose inside the
// policy range (<= 0.6 rad) keeps 1.5 s; the sagged waist (-60 deg) takes 2.6 s, a -90 deg fold 3.9 s.
constexpr float kStandRampS = 1.5f;
constexpr float kStandRampAvgRadS = 0.40f;
constexpr float kStandRampMaxS = 6.0f;
constexpr float kStopRampS = 0.75f;   // policy targets -> q = 0 when a run stops
constexpr float kJogMaxRad = 0.1745f; // 10 deg per jog command
// `stand` / `jog` refuse a joint measured farther than this beyond its limit (it would jump to the limit). For `stand`
// the legs' limit is the policy range; the two waist joints may start anywhere inside their servo travel (the ramp
// starts at the measured angle, so nothing jumps), see Modes::Stand.
constexpr float kBeyondLimitRad = 0.05f;
// A walking `run` that the phone page started (`run lease`) goes back to the stand (as `stop`) when no `cmd` came for
// this long: the page sends one at least every 0.5 s while it is open, so this only fires when the phone locked, the
// page went away or the WiFi dropped. The 1 s command timeout has already zeroed the speed by then.
constexpr uint32_t kRunLeaseMs = 3000;

// ---- Kick (left front leg; scripted keyframes from sim/kick.py, no policy) ----------------------------------------
// From the stand at q = 0: (1) t_shift s smoothstep into the weight-shift pose (yaw, pitch, FR, RL, RR; FL stays 0),
// (2) t_wind s smoothstep of FL to `windup`, (3) the FL target jumps to `kick` and is held kKickHoldS (the servo swings
// as fast as it can), (4) kKickReturnS smoothstep of FL back to 0, (5) t_shift s back to q = 0. Parameters in rad / s,
// policy sign (hip + = foot back). Defaults: sim/results/kick_params.json "0.4" (fitted at drive 0.40 N*m; in the
// sim 200/200 randomized robots stay up at 0.20 and 0.40, worst tilt 5 deg, ball 0.6-1.2 m/s). `kick set` changes them
// in RAM (back to these at boot) within kKickLo..kKickHi.
constexpr int kKickParams = 9;
constexpr const char* kKickNames[kKickParams] = {"yaw", "pitch", "FR", "RL", "RR", "windup", "kick", "t_shift", "t_wind"};
constexpr float kKickDefault[kKickParams] = {0.14905211f, -0.02370808f, 0.20321756f, 0.01585162f, 0.36161305f,
                                             0.62304132f, -1.01031695f, 0.58133857f, 0.41608293f};
// kick.py's search box, with the two times allowed slower (tuning on the robot goes toward slower, not faster).
constexpr float kKickLo[kKickParams] = {-0.6f, -0.6f, -0.9f, -0.9f, -0.9f, 0.0f, -1.29f, 0.3f, 0.15f};
constexpr float kKickHi[kKickParams] = {0.6f, 0.6f, 0.9f, 0.9f, 0.9f, 0.95f, -0.3f, 2.0f, 1.5f};
constexpr float kKickHoldS = 0.35f;
constexpr float kKickReturnS = 0.5f;
// `kick` is refused when the calibrated joint limits would cut a keyframe angle by more than this (smaller cuts: clamped).
constexpr float kKickCutRad = 0.05f;

// ---- Joint limits ---------------------------------------------------------------------------------------------------
// Per joint the usable range is the servo travel kCountMargin..kCountMax-kCountMargin seen from the calibrated zero and
// sign; it need not be symmetric (the hips' horns put the servo centre at the leg pointing forward / backward, so from
// the leg-down zero a hip has ~45-56 deg on one side and ~240 deg on the other). `jog` may use all of it; `stand` and
// `run` use it intersected with the policy's +-LIM. `calib zero` (and `stand`) refuse a joint that keeps less than this
// on either side: waist +-0.6 rad (the policy's LIM); hips 0.70 rad = 40 deg (walking in the sim uses up to ~0.6 rad).
constexpr float kMinSideRad[kJoints] = {0.60f, 0.60f, 0.70f, 0.70f, 0.70f, 0.70f};

// ---- Bench sweep (`sweep`, USB only, no calibration needed) --------------------------------------------------------
// One servo through raw counts lo -> hi -> back at a constant speed, every other servo torque off.
constexpr int kSweepDefaultLo = kCountMargin;               // 20
constexpr int kSweepDefaultHi = kCountMax - kCountMargin;   // 2980
constexpr float kSweepDefaultDegS = 45.0f;
constexpr float kSweepMaxDegS = 120.0f;
// Stops (torque off) when the position lags the goal by more than kSweepLagDeg for kSweepLagS: something in the way.
constexpr float kSweepLagDeg = 15.0f;
constexpr float kSweepLagS = 0.3f;
// ... or when |current| stays above the limit for kSweepCurrentS. 300 mA: OpenOstr sets the EM-2030's own stall
// threshold (reg 0x14) to 400 mA for a loaded leg; a hanging NiuNiu leg moving at 45 deg/s needs a small fraction of
// that (gravity ~0.01 N*m + gear friction ~0.03 N*m, under 10 % PWM). `sweep ... <max_ma>` changes it (100..800).
constexpr float kSweepDefaultMaxMa = 300.0f;
constexpr float kSweepMinMaxMa = 100.0f;
constexpr float kSweepMaxMaxMa = 800.0f;
constexpr float kSweepCurrentS = 0.2f;
constexpr float kSweepHoldS = 0.3f;          // hold at the start position before the torque goes off
constexpr uint32_t kSweepProgressMs = 100;   // a progress line every this often

// ---- Calibration ---------------------------------------------------------------------------------------------------
constexpr int kZeroSamples = 25;            // 0.5 s of sweeps
constexpr int kZeroMaxSpread = 7;           // counts (two 10-bit steps) between the lowest and highest reading
constexpr float kSignMinRad = 0.1745f;      // the hand turn for a sign check: at least 10 deg ...
constexpr float kSignMaxRad = 2.0944f;      // ... and less than 120 deg (a wrap or the wrong joint)
constexpr int kImuPoseSamples = 240;        // 1 s at the IMU's 240 Hz
constexpr float kImuPoseMaxGyroSpread = 0.1745f;  // 10 deg/s peak to peak: held in the hands (3 deg/s was refused at 6.0 on the robot, 2026-12-18; the gravity is a 1 s mean)
constexpr float kImuPoseMaxAccelDev = 0.08f;      // |a| within 8 % of 1 g
constexpr float kImuPoseMinDeg = 20.0f;     // the nose-down pose differs from the level one by at least this ...
constexpr float kImuPoseMaxDeg = 100.0f;    // ... and at most this
constexpr float kImuAxisWarnDeg = 15.0f;    // mount farther than this from an axis-aligned one: warned

// ---- Image tag -----------------------------------------------------------------------------------------------------
// In the image so that tools can tell what it is: OpenOstr's OTA tool (scripts/ostrbot_wifi.py) reads
// OSTRBOT_BOARD=niuniu_ostr_v1 and refuses it for its robot; the NiuNiu firmware and niuniu.py refuse images without
// NIUNIU_IMAGE=1.
#define NIU_IMAGE_TAG "OSTRBOT_BOARD=niuniu_ostr_v1;NIUNIU_IMAGE=1;"
constexpr const char* kImageNeedle = "NIUNIU_IMAGE=1;";
constexpr const char* kBoardName = "niuniu_ostr_v1";

}  // namespace niu
