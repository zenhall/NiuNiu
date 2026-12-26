// Native tests of the NiuNiu firmware's pure logic (no Arduino, no board): test/run_native.sh.
//
//  - policy: the export's test vectors (sim/onboard/<name>_vectors.json via tools/gen_policy.py): network pairs,
//    the clock over a command sequence, and the closed-loop record rebuilt step by step through PolicyRunner
//  - calibration: zero, travel, sign, IMU mount from two poses (identity, 90 deg about each axis, combinations, an
//    arbitrary rotation, a vertical board), rejections, gravity from the quaternion, roll / pitch signs, CRC
//  - safety and modes: target shaping, the fault monitor, command clamp and timeout, start conditions, mode transitions
//  - joint limits: asymmetric travel from zero and sign (the robot's real hip zeros, both signs), the policy path's
//    intersection with +-LIM, the 40 deg minimum; modes against those limits
//  - the bench sweep: the ramp start -> lo -> hi -> start, the hold, and every abort
//  - the EM3 ID write packet niuniu's setid sends

#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#include <initializer_list>
#include <string>
#include <vector>

#include "drivers/em3.h"
#include "niu_calib.h"
#include "niu_cmd_access.h"
#include "niu_config.h"
#include "niu_control.h"
#include "niu_log.h"
#include "niu_policy.h"
#include "niu_policy_vectors.h"
#include "niu_sweep.h"
#include "niu_tag.h"
#include "niu_web_page.h"

using namespace niu;

static int g_fail = 0, g_checks = 0;

#define CHECK(cond, ...)                         \
  do {                                           \
    ++g_checks;                                  \
    if (!(cond)) {                               \
      ++g_fail;                                  \
      printf("FAIL %s:%d: ", __FILE__, __LINE__); \
      printf(__VA_ARGS__);                       \
      printf("\n");                              \
    }                                            \
  } while (0)

static void TestPolicy() {
  CHECK(niu_vec::kPolicyId == pol::kId, "vectors are for another policy");
  const PolicyNet net = PolicyNetFlash();
  // (1) network pairs
  float worst = 0.0f;
  for (int i = 0; i < niu_vec::kPairs; ++i) {
    float a[6];
    PolicyForward(net, niu_vec::kPairObs + 29 * i, a);
    for (int j = 0; j < 6; ++j) worst = fmaxf(worst, fabsf(a[j] - niu_vec::kPairAct[6 * i + j]));
  }
  CHECK(worst < 1e-4f, "pairs max |da| %.3g", worst);
  printf("  policy %08x: %d pairs, max |da| %.2e\n", pol::kId, niu_vec::kPairs, worst);

  // RAM copy gives the same numbers
  static float buf[kPolicyFloats];
  const PolicyNet ram = PolicyNetToRam(buf);
  float a1[6], a2[6];
  PolicyForward(net, niu_vec::kPairObs, a1);
  PolicyForward(ram, niu_vec::kPairObs, a2);
  CHECK(memcmp(a1, a2, sizeof(a1)) == 0, "RAM copy differs");

  // (2) clock: PolicyRunner's phase, with the commands of the clock rows (obs[27], obs[28] carry sin / cos)
  {
    PolicyRunner r(net);
    const float zero6[6] = {};
    r.Start(zero6);
    double e = 0.0;
    for (int k = 0; k < niu_vec::kClockRows; ++k) {
      const double* row = niu_vec::kClock + 6 * k;
      e = fmax(e, fabs(r.phase() - row[2]));
      e = fmax(e, fabs(ClockHz(row[0], row[1]) - row[5]));
      float obs[29], act[6], tgt[6];
      const float g[3] = {0, 0, -1}, w[3] = {0, 0, 0};
      const float cmd[2] = {static_cast<float>(row[0]), static_cast<float>(row[1])};
      r.Step(w, g, cmd, zero6, obs, act, tgt);
      e = fmax(e, fabs(obs[27] - row[3]));
      e = fmax(e, fabs(obs[28] - row[4]));
    }
    CHECK(e < 2e-5, "clock max err %.3g", e);
    printf("  clock: %d steps, max err %.2e\n", niu_vec::kClockRows, e);
  }

  // (3) closed loop: rebuild obs from gyro, gravity, q, cmd and the runner's own state
  {
    PolicyRunner r(net);
    const float zero6[6] = {};
    r.Start(zero6);
    float eo = 0.0f, ea = 0.0f, et = 0.0f;
    double ep = 0.0;
    int worst_k = -1, worst_i = -1;
    for (int k = 0; k < niu_vec::kSteps; ++k) {
      const float* in = niu_vec::kStepIn + 14 * k;
      float obs[29], act[6], tgt[6];
      ep = fmax(ep, fabs(r.phase() - niu_vec::kStepPhase[k]));
      r.Step(in, in + 3, in + 12, in + 6, obs, act, tgt);
      for (int i = 0; i < 29; ++i) {
        const float d = fabsf(obs[i] - niu_vec::kStepObs[29 * k + i]);
        if (d > eo) {
          eo = d;
          worst_k = k;
          worst_i = i;
        }
      }
      for (int j = 0; j < 6; ++j) {
        ea = fmaxf(ea, fabsf(act[j] - niu_vec::kStepAct[6 * k + j]));
        et = fmaxf(et, fabsf(tgt[j] - niu_vec::kStepTarget[6 * k + j]));
      }
    }
    CHECK(eo < 2e-5f, "closed loop max |dobs| %.3g at step %d entry %d", eo, worst_k, worst_i);
    CHECK(ea < 1e-4f, "closed loop max |da| %.3g", ea);
    CHECK(et < 1e-4f, "closed loop max |dtarget| %.3g", et);
    CHECK(ep < 2e-5, "closed loop max |dphase| %.3g", ep);
    printf("  closed loop: %d steps, max |dobs| %.2e |da| %.2e |dtarget| %.2e |dphase| %.2e%s\n", niu_vec::kSteps, eo,
           ea, et, ep, niu_vec::kClosedLoopFell ? " (the sim robot fell in this record)" : "");
  }

  // Start from a hold that is not 0: previous action = hold / 0.5, clipped
  {
    PolicyRunner r(net);
    const float hold[6] = {0.1f, -0.2f, 3.0f, 0, 0, 0};
    r.Start(hold);
    CHECK(fabsf(r.prev_action()[0] - 0.2f) < 1e-6f && fabsf(r.prev_action()[1] + 0.4f) < 1e-6f &&
              r.prev_action()[2] == 5.0f,
          "start: previous action from the hold");
  }
  // A non-finite network input cannot produce a non-finite target
  {
    PolicyRunner r(net);
    const float zero6[6] = {};
    r.Start(zero6);
    float obs[29], act[6], tgt[6];
    const float g[3] = {NAN, 0, -1}, w[3] = {0, 0, 0}, cmd[2] = {0, 0};
    r.Step(w, g, cmd, zero6, obs, act, tgt);
    bool fin = true;
    for (int j = 0; j < 6; ++j) fin = fin && isfinite(tgt[j]) && fabsf(tgt[j]) <= pol::kLim[j];
    CHECK(fin, "NaN input -> finite clipped targets");
  }
  // ClockHz examples from the README
  CHECK(fabs(ClockHz(0.04, 0) - 0.508) < 1e-3 && fabs(ClockHz(0.08, 0) - 0.719) < 1e-3 &&
            fabs(ClockHz(0.18, 0) - 0.949) < 1e-3 && fabs(ClockHz(0, 0.4) - 0.631) < 1e-3 && ClockHz(0, 0) == 0.6,
        "README clock examples");
  // above the trained range the stride stays at its maximum and the clock speeds up (sim cadence(): 1.0762, 1.1600 Hz)
  CHECK(fabs(ClockHz(0.22, 0) - 1.0762) < 1e-3 && fabs(ClockHz(0.25, 0) - 1.1600) < 1e-3, "clock above 0.18 m/s matches the sim");
}

// ---- calibration ----------------------------------------------------------------------------------------------------

static void MatMul(const float* A, const float* B, float* C) {
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) C[3 * r + c] = A[3 * r] * B[c] + A[3 * r + 1] * B[3 + c] + A[3 * r + 2] * B[6 + c];
}

static void RotAxis(int axis, float deg, float* R) {  // body -> rotated, about x / y / z
  const float a = deg * static_cast<float>(M_PI) / 180.0f, c = cosf(a), s = sinf(a);
  const float X[9] = {1, 0, 0, 0, c, -s, 0, s, c}, Y[9] = {c, 0, s, 0, 1, 0, -s, 0, c}, Z[9] = {c, -s, 0, s, c, 0, 0, 0, 1};
  memcpy(R, axis == 0 ? X : axis == 1 ? Y : Z, sizeof(X));
}

// Chip mounted so that v_body = M v_chip. Pose: body rotated nose down by `pitch` (and right side down by `roll`)
// relative to the world. The accelerometer (chip) reads "up" (+1 g).
static void AccelInPose(const float M[9], float pitch_deg, float roll_deg, float a_chip[3]) {
  float Ry[9], Rx[9], Rb[9];
  RotAxis(1, pitch_deg, Ry);
  RotAxis(0, roll_deg, Rx);
  MatMul(Ry, Rx, Rb);  // body -> world
  // up in body = Rb^T z
  const float up_b[3] = {Rb[6], Rb[7], Rb[8]};
  // chip = M^T body
  for (int k = 0; k < 3; ++k) a_chip[k] = M[k] * up_b[0] + M[3 + k] * up_b[1] + M[6 + k] * up_b[2];
}

static float MaxDiff9(const float* a, const float* b) {
  float m = 0.0f;
  for (int i = 0; i < 9; ++i) m = fmaxf(m, fabsf(a[i] - b[i]));
  return m;
}

static void CheckMount(const char* name, const float M[9]) {
  float a1[3], a2[3], R[9], ang = 0.0f;
  char err[120];
  AccelInPose(M, 0.0f, 0.0f, a1);
  AccelInPose(M, 40.0f, 0.0f, a2);
  const bool ok = MountFromPoses(a1, a2, R, &ang, err, sizeof(err));
  CHECK(ok, "%s: %s", name, err);
  if (!ok) return;
  CHECK(MaxDiff9(R, M) < 1e-4f, "%s: mount off by %.3g", name, MaxDiff9(R, M));
  CHECK(fabsf(ang - 40.0f) < 0.05f, "%s: angle %.2f", name, ang);
  CHECK(IsRotation(R, 1e-4f), "%s: not a rotation", name);
  // with this mount, a chip reading in another pose gives the pose back
  float a3[3], g_chip[3], g_body[3], roll, pitch, tilt;
  AccelInPose(M, 12.0f, -25.0f, a3);
  for (int k = 0; k < 3; ++k) g_chip[k] = -a3[k];
  Rotate(R, g_chip, g_body);
  RollPitchTilt(g_body, &roll, &pitch, &tilt);
  CHECK(fabsf(roll + 25.0f) < 0.05f && fabsf(pitch - 12.0f) < 0.05f, "%s: roll %.2f pitch %.2f", name, roll, pitch);
}

static void TestCalib() {
  // zero / travel / sign
  uint16_t s[5] = {1500, 1503, 1497, 1500, 1501}, z = 0;
  int spread = 0;
  CHECK(ZeroFromSamples(s, 5, &z, &spread) && z == 1500 && spread == 6, "zero %u spread %d", z, spread);
  uint16_t moving[3] = {1500, 1510, 1520};
  CHECK(!ZeroFromSamples(moving, 3, &z, &spread), "moving joint accepted as zero");
  float below, above;
  CHECK(ZeroLeavesRoom(1500, 1.3f, &below, &above) && fabsf(below - 1480 / kCountsPerRad) < 1e-5f &&
        fabsf(above - 1480 / kCountsPerRad) < 1e-5f, "room at 1500: %.4f %.4f", below, above);
  CHECK(ZeroLeavesRoom(400, 0.6f, &below, &above), "waist zero 400 with 0.6 rad refused (%.3f)", below);
  CHECK(SignFromDelta(200) == 1 && SignFromDelta(-300) == -1, "sign from delta");
  CHECK(SignFromDelta(90) == 0 && SignFromDelta(-1300) == 0, "too small / too large turns accepted");

  Calib c;
  c.zero[2] = 1400;
  c.sign[2] = -1;
  CHECK(fabsf(CountsToRad(c, 2, 1400 - 573) - 1.0f) < 2e-3f, "counts -> rad with sign -1");
  CHECK(RadToCounts(c, 2, 1.0f) == 827, "rad -> counts %u", RadToCounts(c, 2, 1.0f));
  c.zero[0] = 30;
  c.sign[0] = 1;
  CHECK(RadToCounts(c, 0, -1.0f) == kCountMargin, "goal clamped to the travel margin");
  char missing[80];
  CHECK(!CalibComplete(c, missing, sizeof(missing)), "incomplete calibration reported complete");
  for (int j = 0; j < kJoints; ++j) c.sign[j] = 1;
  c.zero_set = 1;
  CHECK(!CalibComplete(c, missing, sizeof(missing)) && strcmp(missing, "imu") == 0, "missing: '%s'", missing);
  c.mount_set = 1;
  CHECK(CalibComplete(c, missing, sizeof(missing)), "complete calibration: '%s'", missing);
  CalibSeal(&c);
  CHECK(CalibValid(c), "sealed calibration not valid");
  c.zero[1] ^= 1;
  CHECK(!CalibValid(c), "corrupted calibration valid");
  CHECK(Crc32("123456789", 9) == 0xCBF43926u, "crc32 check value");

  // IMU mount: identity, 90 deg about each axis (both ways), 180, combinations, a vertical board, an arbitrary one
  const float I[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  CheckMount("identity", I);
  const char* axes = "xyz";
  for (int ax = 0; ax < 3; ++ax) {
    for (float deg : {90.0f, -90.0f, 180.0f}) {
      float M[9];
      RotAxis(ax, deg, M);
      char name[32];
      snprintf(name, sizeof(name), "%+.0f about %c", deg, axes[ax]);
      CheckMount(name, M);
    }
  }
  {
    float A[9], B[9], M[9];
    RotAxis(0, 90.0f, A);   // board standing up (vertical) ...
    RotAxis(2, -90.0f, B);  // ... and facing sideways
    MatMul(A, B, M);
    CheckMount("vertical, sideways", M);
    float N[9];
    if (NearestAxisAligned(M, N) < 0.01f) CHECK(MaxDiff9(M, N) < 1e-5f, "nearest axis-aligned");
  }
  {
    float A[9], B[9], C[9], T[9], M[9];
    RotAxis(0, 23.0f, A);
    RotAxis(1, -71.0f, B);
    RotAxis(2, 137.0f, C);
    MatMul(A, B, T);
    MatMul(T, C, M);
    CheckMount("arbitrary", M);
    float N[9];
    const float d = NearestAxisAligned(M, N);
    CHECK(d > kImuAxisWarnDeg, "arbitrary mount looks axis-aligned (%.1f deg)", d);
  }
  {
    float M[9], N[9];
    RotAxis(1, 93.0f, M);  // 3 deg off a vertical mount
    const float d = NearestAxisAligned(M, N);
    CHECK(fabsf(d - 3.0f) < 0.05f, "3 deg off axis-aligned: %.2f", d);
  }
  // rejections
  {
    float a1[3], a2[3], R[9], ang;
    char err[120];
    AccelInPose(I, 0, 0, a1);
    AccelInPose(I, 10, 0, a2);
    CHECK(!MountFromPoses(a1, a2, R, &ang, err, sizeof(err)), "poses 10 deg apart accepted");
    AccelInPose(I, 150, 0, a2);
    CHECK(!MountFromPoses(a1, a2, R, &ang, err, sizeof(err)), "poses 150 deg apart accepted");
    AccelInPose(I, 40, 0, a2);
    for (float& v : a2) v *= 1.3f;
    CHECK(!MountFromPoses(a1, a2, R, &ang, err, sizeof(err)), "1.3 g accepted");
    // a roll in the nose-down pose is attributed to the mount: 40 deg nose down with 5 deg roll -> axes off by < 8 deg
    AccelInPose(I, 40, 5, a2);
    for (float& v : a2) v /= 1.0f;
    CHECK(MountFromPoses(a1, a2, R, &ang, err, sizeof(err)), "40 + 5 deg roll refused: %s", err);
    float N[9];
    CHECK(NearestAxisAligned(R, N) < 8.0f, "a 5 deg roll moved the mount by %.1f deg", NearestAxisAligned(R, N));
  }
  // gravity from the Mahony quaternion: identity -> (0, 0, -1); 30 deg about chip y (nose down for identity mount)
  {
    const float q0[4] = {1, 0, 0, 0};
    float g[3], roll, pitch, tilt;
    GravityFromQuat(q0, g);
    CHECK(fabsf(g[2] + 1.0f) < 1e-6f && fabsf(g[0]) < 1e-6f, "gravity identity");
    const float h = 15.0f * static_cast<float>(M_PI) / 180.0f;
    const float qy[4] = {cosf(h), 0, sinf(h), 0};  // chip -> world: rotation about +y by 30 deg = nose down
    GravityFromQuat(qy, g);
    RollPitchTilt(g, &roll, &pitch, &tilt);
    CHECK(fabsf(pitch - 30.0f) < 1e-3f && fabsf(roll) < 1e-3f && fabsf(tilt - 30.0f) < 1e-3f, "pitch %.3f roll %.3f", pitch, roll);
    const float qx[4] = {cosf(h), sinf(h), 0, 0};  // about +x: left side up = right side down = roll +
    GravityFromQuat(qx, g);
    RollPitchTilt(g, &roll, &pitch, &tilt);
    CHECK(fabsf(roll - 30.0f) < 1e-3f && fabsf(pitch) < 1e-3f, "roll %.3f pitch %.3f", roll, pitch);
    float zero3[3] = {0, 0, 0};
    Normalize3(zero3);
    CHECK(zero3[2] == -1.0f, "normalize zero vector");
  }
}

// ---- safety and modes -----------------------------------------------------------------------------------------------

static void TestSafety() {
  // shaping
  {
    const float want[6] = {2.0f, -0.1f, 0.5f, NAN, -3.0f, 0.0f}, prev[6] = {0.55f, 0, 0, 0.3f, -1.2f, 0};
    float out[6];
    float lo[6], hi[6];
    for (int j = 0; j < 6; ++j) {
      lo[j] = -pol::kLim[j];
      hi[j] = pol::kLim[j];
    }
    hi[5] = 0.1f;
    const bool fin = ShapeTargets(want, prev, true, lo, hi, out);
    CHECK(!fin, "NaN not reported");
    CHECK(fabsf(out[0] - 0.6f) < 1e-6f, "clamp to limit %.3f", out[0]);
    CHECK(fabsf(out[2] - kMaxStepRad) < 1e-6f, "rate limit %.3f", out[2]);
    CHECK(out[3] == 0.3f, "NaN -> previous");
    CHECK(fabsf(out[4] + 1.3f) < 1e-6f, "clamp low %.3f", out[4]);
    const float want2[6] = {0, 0, 0, 0, 0, 0.5f}, prev2[6] = {0, 0, 0, 0, 0, 0.05f};
    ShapeTargets(want2, prev2, true, lo, hi, out);
    CHECK(fabsf(out[5] - 0.1f) < 1e-6f, "asymmetric clamp high %.3f", out[5]);
  }
  // monitor
  {
    SafetyMonitor m;
    Sense s;
    for (bool& b : s.read_ok) b = true;
    s.min_volt_v = 7.4f;
    s.imu_fresh = true;
    s.tilt_valid = true;
    s.tilt_deg = 5;
    s.period_us = 20000;
    int j;
    CHECK(m.Check(s, true, 0x3F, &j) == Fault::kNone, "healthy cycle faulted");
    s.read_ok[3] = false;
    CHECK(m.Check(s, true, 0x3F, &j) == Fault::kNone && m.Check(s, true, 0x3F, &j) == Fault::kNone, "lost too early");
    CHECK(m.Check(s, true, 0x3F, &j) == Fault::kServoLost && j == 3, "servo lost not after 3 misses");
    m.Reset();
    CHECK(m.Check(s, true, 0x01, &j) == Fault::kNone, "jog: a servo without torque faults");  // only joint 0 torqued
    s.read_ok[3] = true;
    m.Reset();
    s.min_volt_v = 6.0f;
    Fault f = Fault::kNone;
    int n = 0;
    while (f == Fault::kNone && n < 100) {
      f = m.Check(s, true, 0x3F, &j);
      ++n;
    }
    CHECK(f == Fault::kLowVolt && n == kVoltLowCycles, "low voltage after %d cycles", n);
    m.Reset();
    s.min_volt_v = 7.4f;
    s.tilt_deg = 50;
    CHECK(m.Check(s, true, 0x3F, &j) == Fault::kTilt, "tilt");
    CHECK(m.Check(s, true, 0x01, &j) == Fault::kNone, "tilt in jog");
    s.tilt_deg = 5;
    s.period_us = 45000;
    CHECK(m.Check(s, true, 0x3F, &j) == Fault::kNone && m.Check(s, true, 0x3F, &j) == Fault::kNone &&
              m.Check(s, true, 0x3F, &j) == Fault::kOverrun,
          "overrun x3");
    m.Reset();
    s.period_us = 150000;
    CHECK(m.Check(s, true, 0x3F, &j) == Fault::kOverrun, "hard overrun");
    s.period_us = 20000;
    s.imu_fresh = false;
    CHECK(m.Check(s, true, 0x3F, &j) == Fault::kImuStale, "stale IMU");
    CHECK(m.Check(s, false, 0, &j) == Fault::kNone, "torque off faults");
  }
  // command
  {
    CommandHolder c;
    float cmd[2];
    c.Get(0, cmd);
    CHECK(cmd[0] == 0 && cmd[1] == 0, "no command -> 0");
    c.Set(0.5f, -2.0f, 1000);
    c.Get(1500, cmd);
    CHECK(cmd[0] == kVxMax && cmd[1] == -kWzMax, "clamp %.2f %.2f", cmd[0], cmd[1]);
    c.Get(1000 + kCmdTimeoutMs + 1, cmd);
    CHECK(cmd[0] == 0 && cmd[1] == 0, "timeout -> 0");
    CHECK(!c.Set(NAN, 0, 0), "NaN command accepted");
  }
  // start conditions
  {
    Readiness r;
    r.calib = r.limits_ok = r.all_present = r.imu_ok = r.bias_ok = r.policy_on_base = r.joints_in_range = true;
    r.tilt_deg = 3;
    r.stand_tilt_deg = 3;
    r.min_volt_v = 7.6f;
    CHECK(CanStand(r) == nullptr && CanRun(r) == nullptr, "ready refused");
    r.bias_ok = false;
    CHECK(CanStand(r) == nullptr && CanRun(r) != nullptr, "run without gyro bias");
    r.bias_ok = true;
    r.policy_on_base = false;
    CHECK(CanRun(r) != nullptr, "run with a policy trained for the IMU elsewhere");
    r.policy_on_base = true;
    r.calib = false;
    CHECK(CanStand(r) != nullptr, "stand without calibration");
    r.calib = true;
    r.limits_ok = false;
    CHECK(CanStand(r) != nullptr, "stand with a joint range below the minimum");
    r.limits_ok = true;
    r.min_volt_v = 6.5f;
    CHECK(CanStand(r) != nullptr, "stand on a low battery");
    r.min_volt_v = 7.6f;
    r.tilt_deg = r.stand_tilt_deg = 30;
    CHECK(CanStand(r) != nullptr, "stand while tilted");
  }
  // modes
  {
    Modes m;
    float out[6];
    const float q[6] = {0.1f, -0.1f, 0.5f, -0.5f, 0.3f, 0.2f};
    CHECK(m.Run() != nullptr, "run from off");
    CHECK(m.Stand(q) == nullptr && m.mode() == Mode::kStandRamp && m.torque_mask() == 0x3F, "stand");
    m.Targets(0.02f, nullptr, out);
    CHECK(fabsf(out[2] - 0.5f) < 0.01f, "ramp starts at the measured pose (%.3f)", out[2]);
    CHECK(m.Run() != nullptr, "run during the ramp");
    float maxstep = 0;
    float prev = out[2];
    for (int k = 0; k < 74; ++k) {
      m.Targets(0.02f, nullptr, out);
      maxstep = fmaxf(maxstep, fabsf(out[2] - prev));
      prev = out[2];
    }
    CHECK(m.mode() == Mode::kStand && fabsf(out[2]) < 1e-6f, "ramp ends at 0 after 1.5 s (mode %s, %.4f)",
          ModeName(m.mode()), out[2]);
    CHECK(maxstep < 0.02f, "ramp step %.4f", maxstep);
    CHECK(m.Run() == nullptr && m.policy_active(), "run from stand");
    const float pt[6] = {0.6f, 0.0f, 1.0f, -1.0f, 0.0f, 0.0f};
    m.Targets(0.02f, pt, out);
    CHECK(fabsf(out[2] - kMaxStepRad) < 1e-6f && fabsf(out[0] - kMaxStepRad) < 1e-6f, "policy targets rate limited");
    for (int k = 0; k < 10; ++k) m.Targets(0.02f, pt, out);
    CHECK(fabsf(out[2] - 1.0f) < 1e-6f, "policy target reached");
    CHECK(m.Stop() == nullptr && m.mode() == Mode::kStopRamp, "stop");
    for (int k = 0; k < 40; ++k) m.Targets(0.02f, nullptr, out);
    CHECK(m.mode() == Mode::kStand && fabsf(out[2]) < 1e-6f, "stop ramp back to the stand");
    m.Trip(Fault::kTilt, -1);
    CHECK(!m.torque_on() && m.Stand(q) != nullptr, "stand from a fault");
    m.Off();
    CHECK(m.mode() == Mode::kOff && m.fault() == Fault::kNone, "off clears the fault");
    // beyond the limit
    const float far[6] = {0, 0, 1.5f, 0, 0, 0};
    CHECK(m.Stand(far) != nullptr, "stand with a joint beyond its limit");
    // jog
    CHECK(m.Jog(2, 0.1f, q) == nullptr && m.mode() == Mode::kJog && m.torque_mask() == 0x04, "jog");
    m.Targets(0.02f, nullptr, out);
    CHECK(fabsf(out[2] - 0.6f) < 1e-6f, "jog target %.3f", out[2]);
    CHECK(m.Jog(2, 0.1f, q) == nullptr, "second jog");
    m.Targets(0.02f, nullptr, out);
    CHECK(fabsf(out[2] - 0.7f) < 1e-6f, "jog accumulates %.3f", out[2]);
    CHECK(m.Jog(2, 0.5f, q) != nullptr, "jog step > 10 deg accepted");
    CHECK(m.Jog(3, -0.05f, q) == nullptr && m.torque_mask() == 0x0C, "jog a second joint");
    CHECK(m.Stand(q) == nullptr && m.torque_mask() == 0x3F, "stand from jog");
    m.Targets(0.02f, nullptr, out);
    CHECK(fabsf(out[2] - 0.7f) < 0.01f, "stand ramp from the jogged target (%.3f)", out[2]);
    CHECK(m.Jog(1, 0.05f, q) != nullptr, "jog while standing");
  }
}

// ---- joint limits --------------------------------------------------------------------------------------------------

static Calib CalibWith(const uint16_t zero[6], const int8_t sign[6]) {
  Calib c;
  for (int j = 0; j < 6; ++j) {
    c.zero[j] = zero[j];
    c.sign[j] = sign[j];
  }
  c.zero_set = 1;
  return c;
}

static void TestLimits() {
  const float d = 57.2957795f;
  // The robot's raw positions standing with the legs straight down (2026-12-17); the horns put the servo centre (1500)
  // at the front legs pointing forward and the rear legs backward.
  const uint16_t zero[6] = {1418, 1589, 544, 2415, 2527, 569};
  for (int s : {1, -1}) {
    const int8_t sign[6] = {static_cast<int8_t>(s), static_cast<int8_t>(s), static_cast<int8_t>(s),
                            static_cast<int8_t>(s), static_cast<int8_t>(s), static_cast<int8_t>(s)};
    const Calib c = CalibWith(zero, sign);
    JointLimits L;
    char why[112];
    ComputeLimits(c, pol::kLim, &L, why, sizeof(why));
    CHECK(L.have && L.ok, "real zeros, sign %+d: %s", s, why);
    for (int j = 0; j < 6; ++j) {
      // travel seen from the zero: toward count 20 is -sign, toward 2980 is +sign
      const float to20 = -s * (zero[j] - 20) / kCountsPerRad, to2980 = s * (2980 - zero[j]) / kCountsPerRad;
      const float tlo = fminf(to20, to2980), thi = fmaxf(to20, to2980);
      CHECK(fabsf(L.travel_lo[j] - tlo) < 1e-4f && fabsf(L.travel_hi[j] - thi) < 1e-4f,
            "%s sign %+d travel %.1f..%.1f deg, want %.1f..%.1f", kJointNames[j], s, L.travel_lo[j] * d,
            L.travel_hi[j] * d, tlo * d, thi * d);
      CHECK(fabsf(L.lo[j] - fmaxf(tlo, -pol::kLim[j])) < 1e-5f && fabsf(L.hi[j] - fminf(thi, pol::kLim[j])) < 1e-5f,
            "%s sign %+d policy limits %.3f..%.3f", kJointNames[j], s, L.lo[j], L.hi[j]);
      float below, above;
      CHECK(ZeroLeavesRoom(zero[j], kMinSideRad[j], &below, &above), "%s zero %u refused", kJointNames[j], zero[j]);
    }
    // the short side of each hip, in degrees (the counts to the near end of the travel / 10)
    const float shortside[4] = {52.4f, 56.5f, 45.3f, 54.9f};
    for (int h = 0; h < 4; ++h) {
      const int j = 2 + h;
      const float s_lo = -L.travel_lo[j] * d, s_hi = L.travel_hi[j] * d;
      const float shorter = fminf(s_lo, s_hi), longer = fmaxf(s_lo, s_hi);
      CHECK(fabsf(shorter - shortside[h]) < 0.06f && longer > 235.0f, "%s sign %+d short side %.1f long %.1f",
            kJointNames[j], s, shorter, longer);
      // policy path: short side kept, long side cut at 1.3 rad
      const float pol_short = fminf(-L.lo[j], L.hi[j]), pol_long = fmaxf(-L.lo[j], L.hi[j]);
      CHECK(fabsf(pol_short * d - shortside[h]) < 0.06f && fabsf(pol_long - 1.3f) < 1e-6f, "%s policy %.3f %.3f",
            kJointNames[j], pol_short, pol_long);
    }
    // FL, FR short side is on the - side for sign +1 when the zero is below 1500 (FL: 544) and above (FR: 2415)
    if (s == 1) CHECK(L.travel_lo[2] > -1.0f && L.travel_hi[3] < 1.0f, "FL short side low, FR short side high");
  }
  // centred zero: symmetric, the policy's +-LIM
  {
    const uint16_t z[6] = {1500, 1500, 1500, 1500, 1500, 1500};
    const int8_t sg[6] = {1, -1, 1, -1, 1, -1};
    JointLimits L;
    char why[112];
    ComputeLimits(CalibWith(z, sg), pol::kLim, &L, why, sizeof(why));
    CHECK(L.ok, "centred: %s", why);
    for (int j = 0; j < 6; ++j) {
      CHECK(fabsf(L.lo[j] + pol::kLim[j]) < 1e-6f && fabsf(L.hi[j] - pol::kLim[j]) < 1e-6f, "centred %s %.3f..%.3f",
            kJointNames[j], L.lo[j], L.hi[j]);
      CHECK(fabsf(L.travel_hi[j] - 1480 / kCountsPerRad) < 1e-4f && fabsf(L.travel_lo[j] + 1480 / kCountsPerRad) < 1e-4f,
            "centred travel %s", kJointNames[j]);
    }
  }
  // less than 40 deg on one side: refused by `calib zero` (ZeroLeavesRoom) and by the limits (stand)
  {
    float below, above;
    CHECK(!ZeroLeavesRoom(400, kMinSideRad[2], &below, &above) && fabsf(below * d - 38.0f) < 0.01f,
          "hip zero 400 (38 deg) accepted");
    CHECK(!ZeroLeavesRoom(2600, kMinSideRad[2], &below, &above) && fabsf(above * d - 38.0f) < 0.01f,
          "hip zero 2600 (38 deg) accepted");
    CHECK(ZeroLeavesRoom(422, kMinSideRad[2], &below, &above), "hip zero 422 (40.2 deg) refused");
    CHECK(!ZeroLeavesRoom(421, kMinSideRad[2], &below, &above), "hip zero 421 (40.1 deg, 401 counts < 0.70 rad) accepted");
    CHECK(ZeroLeavesRoom(364, kMinSideRad[0], &below, &above) && !ZeroLeavesRoom(363, kMinSideRad[0], &below, &above),
          "waist boundary at 344 counts");
    const uint16_t z[6] = {1500, 1500, 1500, 400, 1500, 1500};
    for (int s : {1, -1}) {
      const int8_t sg[6] = {1, 1, 1, static_cast<int8_t>(s), 1, 1};
      JointLimits L;
      char why[112];
      ComputeLimits(CalibWith(z, sg), pol::kLim, &L, why, sizeof(why));
      CHECK(L.have && !L.ok && strstr(why, "FR") != nullptr, "FR with 38 deg, sign %+d: ok=%d '%s'", s, L.ok, why);
    }
    const uint16_t z2[6] = {1500, 1500, 1500, 422, 1500, 1500};
    const int8_t sg2[6] = {1, 1, 1, -1, 1, 1};
    JointLimits L;
    char why[112];
    ComputeLimits(CalibWith(z2, sg2), pol::kLim, &L, why, sizeof(why));
    CHECK(L.ok, "FR with 40.2 deg refused: %s", why);
    const uint16_t z3[6] = {363, 1500, 1500, 1500, 1500, 1500};
    ComputeLimits(CalibWith(z3, sg2), pol::kLim, &L, why, sizeof(why));
    CHECK(!L.ok && strstr(why, "waist_yaw") != nullptr, "waist with 343 counts accepted");
  }
  // missing sign / zero: no limits
  {
    Calib c;
    JointLimits L;
    char why[112];
    ComputeLimits(c, pol::kLim, &L, why, sizeof(why));
    CHECK(!L.have && !L.ok, "limits without calibration");
    const uint16_t z[6] = {1500, 1500, 1500, 1500, 1500, 1500};
    const int8_t sg[6] = {1, 1, 1, 0, 1, 1};
    ComputeLimits(CalibWith(z, sg), pol::kLim, &L, why, sizeof(why));
    CHECK(!L.have && !L.ok, "limits with a sign missing");
  }
  // modes on the real FL zero, sign +1: policy range -52.4..+74.5 deg, jog over the whole travel
  {
    const int8_t sg[6] = {1, 1, 1, 1, 1, 1};
    JointLimits L;
    char why[112];
    ComputeLimits(CalibWith(zero, sg), pol::kLim, &L, why, sizeof(why));
    Modes m;
    m.SetLimits(L);
    CHECK(fabsf(m.lo()[2] - L.lo[2]) < 1e-6f && fabsf(m.hi()[2] - 1.3f) < 1e-6f, "modes limits FL");
    float out[6];
    const float q[6] = {0, 0, -0.5f, 0, 0, 0};
    CHECK(m.Stand(q) == nullptr, "stand");
    for (int k = 0; k < 80; ++k) m.Targets(0.02f, nullptr, out);
    CHECK(m.Run() == nullptr, "run");
    const float pt[6] = {0, 0, -1.2f, 0, 0, 0};
    for (int k = 0; k < 10; ++k) m.Targets(0.02f, pt, out);
    CHECK(fabsf(out[2] - L.lo[2]) < 1e-6f, "policy target cut at the short side %.3f (limit %.3f)", out[2], L.lo[2]);
    const float pt2[6] = {0, 0, 1.6f, 0, 0, 0};
    for (int k = 0; k < 20; ++k) m.Targets(0.02f, pt2, out);
    CHECK(fabsf(out[2] - 1.3f) < 1e-6f, "policy target cut at +LIM on the long side %.3f", out[2]);
    m.Off();
    const float qfar[6] = {0, 0, -0.95f, 0, 0, 0};  // past the short side's -0.915 + 0.05? no: -0.95 is inside slack
    CHECK(m.Stand(qfar) == nullptr, "stand 2 deg past the short side (inside the 0.05 rad slack)");
    m.Off();
    const float qfar2[6] = {0, 0, -1.0f, 0, 0, 0};
    CHECK(m.Stand(qfar2) != nullptr, "stand 5 deg past the short side accepted");
    // jog: beyond the policy's +1.3 into the rest of the travel ...
    const float qj[6] = {0, 0, 1.25f, 0, 0, 0};
    CHECK(m.Jog(2, 0.17f, qj) == nullptr, "jog");
    for (int k = 0; k < 3; ++k) m.Targets(0.02f, nullptr, out);
    CHECK(fabsf(out[2] - 1.42f) < 1e-5f, "jog past the policy's limit %.3f", out[2]);
    // ... but stand will not start from there
    CHECK(m.Stand(qj) != nullptr, "stand from a jog beyond the policy range accepted");
    m.Off();
    // jog toward the short side stops at the travel
    const float qs[6] = {0, 0, -0.85f, 0, 0, 0};
    CHECK(m.Jog(2, -0.17f, qs) == nullptr, "jog short side");
    for (int k = 0; k < 3; ++k) m.Targets(0.02f, nullptr, out);
    CHECK(fabsf(out[2] - L.travel_lo[2]) < 1e-5f, "jog stops at the end of the travel %.4f (%.4f)", out[2], L.travel_lo[2]);
    m.Off();
  }
}

// ---- start from the sagged rest pose (the waist folded with the torque off, 2026-12-18) ---------------------------

static void GravPitchRoll(float pitch_deg, float roll_deg, float g[3]) {  // RollPitchTilt's convention
  const float p = pitch_deg / 57.2958f, r = roll_deg / 57.2958f;
  g[0] = sinf(p);
  g[1] = -cosf(p) * sinf(r);
  g[2] = -cosf(p) * cosf(r);
}

static void TestFoldedStart() {
  const float kDeg = 1.0f / 57.2958f;
  // mid-body tilt
  {
    float g[3], roll, pitch, tilt;
    GravPitchRoll(27, 0, g);
    RollPitchTilt(g, &roll, &pitch, &tilt);
    CHECK(fabsf(MidBodyTiltDeg(g, 0.0f) - tilt) < 1e-3f, "mid body at waist 0 = the cross");
    CHECK(fabsf(MidBodyTiltDeg(g, -60 * kDeg) - 3.0f) < 0.05f, "sagged waist: cross 27 + waist -60 -> %.2f (3)",
          MidBodyTiltDeg(g, -60 * kDeg));
    CHECK(fabsf(MidBodyTiltDeg(g, NAN) - tilt) < 1e-3f, "mid body without a waist reading = the cross");
    // a hump the other way round, and a deep fold at the waist's collision-free end
    GravPitchRoll(-27, 0, g);
    CHECK(MidBodyTiltDeg(g, 60 * kDeg) < 3.1f, "hump: cross -27 + waist +60");
    GravPitchRoll(41, 0, g);
    CHECK(MidBodyTiltDeg(g, -90 * kDeg) < 4.1f, "fold -90: cross 41 -> %.1f", MidBodyTiltDeg(g, -90 * kDeg));
    // the waist reading does not explain the tilt: a sign mix-up or a robot held nose down
    GravPitchRoll(-27, 0, g);
    CHECK(MidBodyTiltDeg(g, -60 * kDeg) > 56.0f, "cross -27 with waist -60 reads %.1f", MidBodyTiltDeg(g, -60 * kDeg));
    GravPitchRoll(-60, 0, g);
    CHECK(MidBodyTiltDeg(g, 0.0f) > 59.0f, "held on its hind legs");
    // on its side / back, whatever the waist
    for (float w : {-90.0f, -60.0f, 0.0f, 60.0f, 90.0f}) {
      GravPitchRoll(0, 90, g);
      CHECK(MidBodyTiltDeg(g, w * kDeg) > 89.0f, "on its side, waist %.0f: %.1f", w, MidBodyTiltDeg(g, w * kDeg));
      GravPitchRoll(10, -80, g);  // half a fold can take ~5 deg off a side lie, never anywhere near 20
      CHECK(MidBodyTiltDeg(g, w * kDeg) > 70.0f, "on its other side, waist %.0f: %.1f", w, MidBodyTiltDeg(g, w * kDeg));
      const float back[3] = {0, 0, 1};
      CHECK(MidBodyTiltDeg(back, w * kDeg) > 134.0f, "on its back, waist %.0f: %.1f", w, MidBodyTiltDeg(back, w * kDeg));
      GravPitchRoll(0, 30, g);
      CHECK(MidBodyTiltDeg(g, w * kDeg) > 29.0f, "rolled 30 deg, waist %.0f", w);
    }
  }
  // start conditions: the sagged pose is accepted for stand, not for run
  {
    Readiness r;
    r.calib = r.limits_ok = r.all_present = r.imu_ok = r.bias_ok = r.policy_on_base = true;
    r.min_volt_v = 7.6f;
    float g[3], roll, pitch, tilt;
    GravPitchRoll(27, 0, g);
    RollPitchTilt(g, &roll, &pitch, &tilt);
    r.tilt_deg = tilt;
    r.stand_tilt_deg = MidBodyTiltDeg(g, -60 * kDeg);
    r.joints_in_range = false;  // the waist is at -60 deg
    CHECK(CanStand(r) == nullptr, "stand refused from the sagged pose: %s", CanStand(r));
    CHECK(CanRun(r) != nullptr && strstr(CanRun(r), "upright") != nullptr, "run from the sagged pose");
    r.tilt_deg = 3;
    CHECK(CanRun(r) != nullptr && strstr(CanRun(r), "stand pose") != nullptr, "run with the waist out of range");
    r.joints_in_range = true;
    CHECK(CanRun(r) == nullptr, "run once up");
    r.tilt_deg = 21;
    r.stand_tilt_deg = 2;
    CHECK(CanStand(r) == nullptr && CanRun(r) != nullptr, "run needs the cross itself within 20 deg");
    r.tilt_deg = 52;
    CHECK(CanStand(r) != nullptr, "stand with the cross at 52 deg");
    GravPitchRoll(0, 90, g);
    RollPitchTilt(g, &roll, &pitch, &tilt);
    r.tilt_deg = tilt;
    r.stand_tilt_deg = MidBodyTiltDeg(g, -60 * kDeg);
    CHECK(CanStand(r) != nullptr && CanRun(r) != nullptr, "stand on its side");
    r.tilt_deg = 180;
    r.stand_tilt_deg = 150;
    CHECK(CanStand(r) != nullptr, "stand on its back");
    r.tilt_deg = 3;
    r.stand_tilt_deg = NAN;
    CHECK(CanStand(r) != nullptr, "stand with a NaN tilt");
  }
  // the tilt fault: the mid body during the stand ramp, the cross otherwise
  {
    SafetyMonitor m;
    Sense s;
    for (bool& b : s.read_ok) b = true;
    s.min_volt_v = 7.4f;
    s.imu_fresh = s.tilt_valid = true;
    s.period_us = 20000;
    int j;
    s.tilt_deg = 41;
    s.mid_tilt_deg = 4;
    s.standing_up = true;
    CHECK(m.Check(s, true, 0x3F, &j) == Fault::kNone, "stand ramp from a deep fold faulted");
    s.mid_tilt_deg = 46;
    CHECK(m.Check(s, true, 0x3F, &j) == Fault::kTilt, "fall during the stand ramp");
    s.standing_up = false;
    s.tilt_deg = 46;
    s.mid_tilt_deg = 4;
    CHECK(m.Check(s, true, 0x3F, &j) == Fault::kTilt, "standing / walking: the cross past 45 deg");
    s.tilt_deg = 44;
    s.mid_tilt_deg = 90;
    CHECK(m.Check(s, true, 0x3F, &j) == Fault::kNone, "after the ramp the mid body does not count");
    s.tilt_deg = NAN;
    CHECK(m.Check(s, true, 0x3F, &j) == Fault::kTilt, "NaN tilt");
  }
  // ramp length
  {
    const float a[6] = {0.1f, -0.5f, 0.6f, -0.3f, 0.2f, 0.0f};
    CHECK(fabsf(StandRampSeconds(a) - kStandRampS) < 1e-6f, "1.5 s inside the policy range (%.2f)", StandRampSeconds(a));
    const float b[6] = {0, -60 * kDeg, 0.2f, 0, 0, 0};
    CHECK(fabsf(StandRampSeconds(b) - 60 * kDeg / kStandRampAvgRadS) < 1e-4f, "sagged waist %.2f s", StandRampSeconds(b));
    const float c[6] = {0, -3.0f, 0, 0, 0, 0};
    CHECK(fabsf(StandRampSeconds(c) - kStandRampMaxS) < 1e-6f, "cap");
  }
  // modes on the robot's calibration of 2026-12-18 (zeros 1524 1518 576 2410 2463 537)
  {
    const uint16_t z[6] = {1524, 1518, 576, 2410, 2463, 537};
    for (int sg1 : {1, -1}) {
      const int8_t sg[6] = {1, static_cast<int8_t>(sg1), 1, -1, -1, 1};
      JointLimits L;
      char why[112];
      ComputeLimits(CalibWith(z, sg), pol::kLim, &L, why, sizeof(why));
      CHECK(L.have && L.ok, "12-18 calibration: %s", why);
      Modes m;
      m.SetLimits(L);
      const float q[6] = {-8 * kDeg, -60 * kDeg, 0.25f, -0.2f, 0.3f, -0.1f};
      CHECK(!m.InRange(q, kBeyondLimitRad), "sagged waist counted as in range");
      CHECK(m.Stand(q) == nullptr && m.mode() == Mode::kStandRamp, "stand from the sagged waist (sign %+d)", sg1);
      const float T = m.ramp_seconds();
      CHECK(fabsf(T - 60 * kDeg / kStandRampAvgRadS) < 1e-4f, "ramp %.2f s", T);
      float out[6], prev[6];
      m.Targets(0.02f, nullptr, out);
      float first_jump = 0.0f;
      for (int k = 0; k < 6; ++k) first_jump = fmaxf(first_jump, fabsf(out[k] - q[k]));
      CHECK(first_jump < 0.002f, "first target %.4f rad from the measured pose", first_jump);
      memcpy(prev, out, sizeof(out));
      float maxstep = 0.0f, wmin = 0.0f, wmax = -9.0f;
      int cycles = 1;
      while (m.mode() == Mode::kStandRamp && cycles < 1000) {
        m.Targets(0.02f, nullptr, out);
        for (int k = 0; k < 6; ++k) maxstep = fmaxf(maxstep, fabsf(out[k] - prev[k]));
        wmin = fminf(wmin, out[1]);
        wmax = fmaxf(wmax, out[1]);
        memcpy(prev, out, sizeof(out));
        ++cycles;
      }
      CHECK(m.mode() == Mode::kStand && abs(cycles - static_cast<int>(lroundf(T / 0.02f))) <= 1, "ramp took %d cycles", cycles);
      CHECK(maxstep < 0.02f, "ramp step %.4f rad", maxstep);
      CHECK(wmin >= q[1] - 1e-5f && wmax <= 1e-6f, "waist target left from..0: %.3f..%.3f", wmin, wmax);
      CHECK(fabsf(out[1]) < 1e-6f && fabsf(out[2]) < 1e-6f, "ramp ends at 0");
      // up: the policy path's limits are back (waist +-0.6, no wider)
      const float up[6] = {0, -3 * kDeg, 0.02f, 0, 0, 0};
      CHECK(m.InRange(up, kBeyondLimitRad) && m.Run() == nullptr, "run after the stand");
      const float pt[6] = {0, -1.0f, 0, 0, 0, 0};
      for (int k = 0; k < 10; ++k) m.Targets(0.02f, pt, out);
      CHECK(fabsf(out[1] - m.lo()[1]) < 1e-6f && m.lo()[1] > -0.61f, "walking waist target cut at %.3f", out[1]);
      m.Stop();
      for (int k = 0; k < 40; ++k) m.Targets(0.02f, nullptr, out);
      CHECK(m.mode() == Mode::kStand && fabsf(out[1]) < 1e-6f, "stop ramp");
      m.Off();
      // legs keep their limit; the waist must be inside its travel
      const float leg_far[6] = {0, -60 * kDeg, 1.5f, 0, 0, 0};
      CHECK(m.Stand(leg_far) != nullptr && m.mode() == Mode::kOff, "stand with a leg beyond its limit");
      const float waist_far[6] = {0, L.travel_lo[1] - 0.1f, 0, 0, 0, 0};
      CHECK(m.Stand(waist_far) != nullptr, "stand with the waist beyond its travel");
      const float waist_edge[6] = {L.travel_hi[0] - 0.01f, L.travel_lo[1] + 0.01f, 0, 0, 0, 0};
      CHECK(m.Stand(waist_edge) == nullptr && m.ramp_seconds() == kStandRampMaxS, "stand from the end of the waist travel");
      m.Targets(0.02f, nullptr, out);
      CHECK(fabsf(out[0] - waist_edge[0]) < 0.002f && fabsf(out[1] - waist_edge[1]) < 0.002f, "no jump at the travel end");
      m.Off();
      const float nan_q[6] = {0, NAN, 0, 0, 0, 0};
      CHECK(m.Stand(nan_q) != nullptr, "stand with an unread waist");
      // from a jog of the waist far beyond the policy range: the held target is the start
      const float q0[6] = {0, -51 * kDeg, 0, 0, 0, 0};
      CHECK(m.Jog(1, -9 * kDeg, q0) == nullptr, "jog the waist");
      for (int k = 0; k < 3; ++k) m.Targets(0.02f, nullptr, out);
      CHECK(m.Stand(q0) == nullptr, "stand from the jogged waist");
      m.Targets(0.02f, nullptr, out);
      CHECK(fabsf(out[1] + 60 * kDeg) < 0.002f, "stand ramp from the jogged waist target %.3f", out[1]);
      m.Off();
    }
  }
  // run lease (the phone page)
  {
    RunLease l;
    CHECK(!l.Expired(100000), "lease off expires");
    l.Start(1000);
    CHECK(!l.Expired(1000 + kRunLeaseMs) && l.Expired(1001 + kRunLeaseMs), "lease after %lu ms",
          static_cast<unsigned long>(kRunLeaseMs));
    l.Touch(3500);
    CHECK(!l.Expired(3500 + kRunLeaseMs) && l.Expired(3501 + kRunLeaseMs), "cmd renews the lease");
    l.Clear();
    CHECK(!l.on() && !l.Expired(1000000), "cleared lease");
    l.Start(0xFFFFFC00u);  // 1024 ms before millis() wraps
    CHECK(!l.Expired(0x00000100u) && l.Expired(0xFFFFFC00u + kRunLeaseMs + 1), "millis wrap");
  }
}

// ---- bench sweep ---------------------------------------------------------------------------------------------------

// Runs a sweep against a servo that follows the previous goal exactly (pos = last goal); returns the cycles taken.
static int RunFollower(Sweep& s, int start, int* goal_min, int* goal_max, int* max_step) {
  int pos = start, goal = start, cycles = 0;
  *goal_min = *goal_max = start;
  *max_step = 0;
  while (cycles < 100000) {
    int g = 0;
    const bool on = s.Step(0.02f, true, pos, 40.0f, 7.8f, &g);
    ++cycles;
    if (abs(g - goal) > *max_step) *max_step = abs(g - goal);
    if (g < *goal_min) *goal_min = g;
    if (g > *goal_max) *goal_max = g;
    pos = goal;  // the servo reaches the goal sent last cycle
    goal = g;
    if (!on) break;
  }
  return cycles;
}

static void TestSweep() {
  // arguments
  {
    Sweep s;
    CHECK(s.Start(2, 544, 2980, 20, 45, 300) != nullptr, "lo > hi accepted");
    CHECK(s.Start(2, 544, 10, 2980, 45, 300) != nullptr, "lo < 20 accepted");
    CHECK(s.Start(2, 544, 20, 2990, 45, 300) != nullptr, "hi > 2980 accepted");
    CHECK(s.Start(2, 544, 20, 2980, 0, 300) != nullptr, "0 deg/s accepted");
    CHECK(s.Start(2, 544, 20, 2980, 121, 300) != nullptr, "121 deg/s accepted");
    CHECK(s.Start(2, 544, 20, 2980, 45, 50) != nullptr, "50 mA accepted");
    CHECK(s.Start(2, 544, 20, 2980, 45, 900) != nullptr, "900 mA accepted");
    CHECK(s.Start(7, 544, 20, 2980, 45, 300) != nullptr, "joint 7 accepted");
    CHECK(!s.active(), "a refused start left it active");
    CHECK(s.Start(2, 544, 20, 2980, 120, 800) == nullptr && s.active(), "120 deg/s, 800 mA refused");
    CHECK(s.Start(2, 544, 20, 2980, 45, 300) != nullptr, "second start while running accepted");
  }
  // the ramp: FL from its leg-down position 544 -> 20 -> 2980 -> 544, 45 deg/s = 9 counts per cycle, hold, done
  {
    Sweep s;
    CHECK(s.Start(2, 544, 20, 2980, 45, 300) == nullptr, "start");
    int gmin, gmax, maxstep;
    const int cycles = RunFollower(s, 544, &gmin, &gmax, &maxstep);
    const SweepReport& r = s.report();
    CHECK(!s.active() && r.end == SweepEnd::kDone, "ended %s", SweepEndName(r.end));
    CHECK(gmin == 20 && gmax == 2980, "goal range %d..%d", gmin, gmax);
    CHECK(maxstep == 9, "goal step %d counts per cycle (45 deg/s)", maxstep);
    CHECK(r.goal_at_end == 544, "back at the start %d", r.goal_at_end);
    const float planned = Sweep::PlannedSeconds(544, 20, 2980, 45);
    CHECK(fabsf(planned - (524 + 2960 + 2436) / 450.0f - 0.3f) < 1e-3f, "planned %.2f s", planned);
    CHECK(fabsf(r.seconds - planned) < 0.05f && abs(cycles - static_cast<int>(lroundf(planned / 0.02f))) <= 2,
          "took %.2f s (%d cycles), planned %.2f", r.seconds, cycles, planned);
    CHECK(r.have_pos && r.min_pos == 20 && r.max_pos == 2980, "reached %d..%d", r.min_pos, r.max_pos);
    CHECK(r.max_lag_deg <= 0.9f + 1e-4f, "follower lag %.2f deg", r.max_lag_deg);
    CHECK(fabsf(r.peak_ma - 40.0f) < 1e-4f && fabsf(r.min_volt - 7.8f) < 1e-4f, "peak %.0f mA, min %.1f V", r.peak_ma,
          r.min_volt);
    int g;
    CHECK(!s.Step(0.02f, true, 544, 0, 7.8f, &g) && g == 544, "step after the end");
  }
  // the hold: 0.3 s at the start after the last ramp; a start already at lo; 120 deg/s
  {
    Sweep s;
    s.Start(0, 1000, 1000, 1100, 120, 300);  // 24 counts per cycle
    int gmin, gmax, maxstep;
    const int cycles = RunFollower(s, 1000, &gmin, &gmax, &maxstep);
    CHECK(s.report().end == SweepEnd::kDone && gmin == 1000 && gmax == 1100 && maxstep == 24,
          "start at lo: %s %d..%d step %d", SweepEndName(s.report().end), gmin, gmax, maxstep);
    // 200 counts at 24 per cycle = 8.33 cycles, then 15 cycles of hold
    CHECK(cycles >= 23 && cycles <= 25, "short sweep %d cycles", cycles);
  }
  // abort: lag. The leg meets something at 400 on the way down: position stays, the goal goes on.
  {
    Sweep s;
    s.Start(2, 544, 20, 2980, 45, 800);
    int goal = 544, pos = 544, g = 0, over = 0, k = 0;
    bool on = true;
    for (; k < 1000 && on; ++k) {
      on = s.Step(0.02f, true, pos, 100.0f, 7.8f, &g);
      if (s.lag_deg() > kSweepLagDeg) ++over;
      pos = goal > 400 ? goal : 400;
      goal = g;
    }
    CHECK(!on && s.report().end == SweepEnd::kLag, "blocked leg ended %s", SweepEndName(s.report().end));
    CHECK(over == 15, "lag over 15 deg for %d cycles before the stop (0.3 s = 15)", over);
    CHECK(s.report().max_lag_deg > 15.0f && s.report().max_lag_deg < 15.0f + 15 * 0.9f + 0.9f, "max lag %.1f",
          s.report().max_lag_deg);
    CHECK(strcmp(s.report().phase_at_end, "to_lo") == 0, "phase %s", s.report().phase_at_end);
  }
  // lag just under the time: 14 cycles over, then caught up: goes on
  {
    Sweep s;
    s.Start(2, 1500, 1000, 2000, 45, 800);
    int g = 0;
    for (int k = 0; k < 14; ++k) s.Step(0.02f, true, 1500 + 200, 0.0f, 7.8f, &g);
    CHECK(s.active(), "14 cycles of lag stopped it");
    s.Step(0.02f, true, g, 0.0f, 7.8f, &g);
    for (int k = 0; k < 14; ++k) s.Step(0.02f, true, g + 200, 0.0f, 7.8f, &g);
    CHECK(s.active(), "lag timer not reset after catching up");
    s.Step(0.02f, true, g + 200, 0.0f, 7.8f, &g);
    CHECK(!s.active() && s.report().end == SweepEnd::kLag, "15 cycles of lag did not stop it");
  }
  // abort: current. 9 cycles over the limit, then under: goes on; 10 in a row (0.2 s): stops. Negative counts too.
  {
    Sweep s;
    s.Start(3, 1500, 1000, 2000, 45, 300);
    int g = 1500;
    for (int k = 0; k < 9; ++k) s.Step(0.02f, true, g, 350.0f, 7.8f, &g);
    s.Step(0.02f, true, g, 100.0f, 7.8f, &g);
    CHECK(s.active(), "9 cycles over the current limit stopped it");
    for (int k = 0; k < 9; ++k) s.Step(0.02f, true, g, -350.0f, 7.8f, &g);
    CHECK(s.active(), "stopped early");
    s.Step(0.02f, true, g, -350.0f, 7.8f, &g);
    CHECK(!s.active() && s.report().end == SweepEnd::kCurrent && fabsf(s.report().peak_ma - 350.0f) < 1e-4f,
          "current: %s peak %.0f", SweepEndName(s.report().end), s.report().peak_ma);
  }
  // abort: servo lost. Two misses hold the goal; the third in a row stops it.
  {
    Sweep s;
    s.Start(4, 1500, 1000, 2000, 45, 300);
    int g = 0, g0 = 0;
    s.Step(0.02f, true, 1500, 0.0f, 7.8f, &g0);
    s.Step(0.02f, false, 0, 0.0f, 7.8f, &g);
    CHECK(g == g0, "goal moved while the servo did not answer (%d -> %d)", g0, g);
    s.Step(0.02f, false, 0, 0.0f, 7.8f, &g);
    s.Step(0.02f, true, g, 0.0f, 7.8f, &g);
    s.Step(0.02f, false, 0, 0.0f, 7.8f, &g);
    s.Step(0.02f, false, 0, 0.0f, 7.8f, &g);
    CHECK(s.active(), "two misses stopped it");
    s.Step(0.02f, false, 0, 0.0f, 0.0f, &g);
    CHECK(!s.active() && s.report().end == SweepEnd::kServoLost, "three misses: %s", SweepEndName(s.report().end));
  }
  // abort: low voltage, 0.5 s under 6.4 V; a cycle with no voltage read does not count either way
  {
    Sweep s;
    s.Start(5, 1500, 1000, 2000, 45, 300);
    int g = 1500;
    for (int k = 0; k < kVoltLowCycles - 1; ++k) s.Step(0.02f, true, g, 0.0f, 6.3f, &g);
    s.Step(0.02f, true, g, 0.0f, 0.0f, &g);
    CHECK(s.active(), "low voltage stopped it early");
    s.Step(0.02f, true, g, 0.0f, 6.3f, &g);
    CHECK(!s.active() && s.report().end == SweepEnd::kLowVolt && fabsf(s.report().min_volt - 6.3f) < 1e-4f,
          "low volt: %s", SweepEndName(s.report().end));
  }
  // abort from outside: off, another command, a fault
  for (SweepEnd e : {SweepEnd::kOff, SweepEnd::kCommand, SweepEnd::kFault}) {
    Sweep s;
    s.Start(2, 544, 20, 2980, 45, 300);
    int g;
    s.Step(0.02f, true, 544, 0.0f, 7.8f, &g);
    s.Abort(e);
    CHECK(!s.active() && s.report().end == e, "abort %s", SweepEndName(e));
    s.Abort(SweepEnd::kDone);
    CHECK(s.report().end == e, "a second abort overwrote the reason");
  }
  // modes: only from off, one servo, ends with off
  {
    Modes m;
    const float q[6] = {};
    CHECK(m.Sweep(2) == nullptr && m.mode() == Mode::kSweep && m.torque_on() && m.torque_mask() == 0x04 &&
          m.sweep_joint() == 2, "sweep mode");
    float out[6];
    CHECK(m.Targets(0.02f, nullptr, out), "targets in sweep");
    CHECK(m.Stand(q) != nullptr && m.Jog(2, 0.1f, q) != nullptr && m.Run() != nullptr && m.Sweep(3) != nullptr,
          "other modes from sweep");
    m.Off();
    CHECK(m.mode() == Mode::kOff && m.torque_mask() == 0 && m.sweep_joint() == -1, "off ends the sweep");
    CHECK(m.Stand(q) == nullptr && m.Sweep(2) != nullptr, "sweep while standing");
    m.Trip(Fault::kServoLost, 2);
    CHECK(m.Sweep(2) != nullptr, "sweep from a fault");
    m.Off();
    CHECK(m.Jog(2, 0.1f, q) == nullptr && m.Sweep(2) != nullptr, "sweep while jogging");
  }
}

static void TestEm3() {
  // setid: WRITE ID register (0x07) of servo 1 to 43: FF FF 01 04 03 07 2B CHK
  const uint8_t params[2] = {0x07, 43};
  uint8_t out[16];
  const size_t n = ostr::em3::BuildPacket(1, ostr::em3::kInstWrite, params, 2, out, sizeof(out));
  const uint8_t want[8] = {0xFF, 0xFF, 0x01, 0x04, 0x03, 0x07, 0x2B, static_cast<uint8_t>(~(0x01 + 0x04 + 0x03 + 0x07 + 0x2B))};
  CHECK(n == 8 && memcmp(out, want, 8) == 0, "ID write packet");
  // flash switch register is 0x2E
  CHECK(ostr::em3::kRegFlashSwitch == 0x2E, "flash switch register");
  CHECK(sizeof(CycleFrame) == 292 && sizeof(MetaFrame) == 154, "log frame sizes %zu %zu", sizeof(CycleFrame), sizeof(MetaFrame));
}

static void TestTag() {
  // the tag found whole, split across two chunks at every position, split into 1-byte chunks; not found in other bytes
  const char* tag = kImageNeedle;
  const size_t L = strlen(tag);
  char img[200];
  memset(img, 'x', sizeof(img));
  memcpy(img + 90, tag, L);
  bool all = true;
  for (size_t cut = 0; cut <= sizeof(img); ++cut) {
    TagFinder f(tag);
    f.Feed(reinterpret_cast<const uint8_t*>(img), cut);
    f.Feed(reinterpret_cast<const uint8_t*>(img) + cut, sizeof(img) - cut);
    all = all && f.found();
  }
  CHECK(all, "tag split in two chunks");
  TagFinder ones(tag);
  for (size_t i = 0; i < sizeof(img); ++i) ones.Feed(reinterpret_cast<const uint8_t*>(img) + i, 1);
  CHECK(ones.found(), "tag fed byte by byte");
  const char other[] = "....OSTRBOT_BOARD=ostr_v1;....NIUNIU_IMAGE=0;NIUNIUNIU_IMAG";
  TagFinder none(tag);
  none.Feed(reinterpret_cast<const uint8_t*>(other), sizeof(other) - 1);
  CHECK(!none.found(), "another robot's image accepted");
  const char tricky[] = "NIUNIUNIU_IMAGE=1;";
  TagFinder t3(tag);
  for (size_t i = 0; i < sizeof(tricky) - 1; i += 2) t3.Feed(reinterpret_cast<const uint8_t*>(tricky) + i, (sizeof(tricky) - 1 - i) < 2 ? 1 : 2);
  CHECK(t3.found(), "overlapping prefix");
}

// Writes a MetaFrame and three CycleFrames with known values for tools/test_niuniu_tool.py (the host decoder).
static void WriteFrames(const char* path) {
  FILE* f = fopen(path, "wb");
  if (f == nullptr) return;
  MetaFrame m;
  m.policy_id = 0xaeb6e009u;
  m.boot_id = 0x12345678u;
  m.uptime_ms = 4242;
  for (int j = 0; j < 6; ++j) {
    m.zero[j] = static_cast<uint16_t>(1500 + j);
    m.sign[j] = j % 2 ? -1 : 1;
    m.lim[j] = pol::kLim[j];
  }
  for (int k = 0; k < 9; ++k) m.mount[k] = k % 4 == 0 ? 1.0f : 0.0f;
  m.counts_per_rad = kCountsPerRad;
  m.gain_p = kGainP;
  m.gain_d = kGainD;
  m.period_us = kPeriodUs;
  strncpy(m.build, "test build", sizeof(m.build) - 1);
  fwrite(&m, sizeof(m), 1, f);
  for (int k = 0; k < 3; ++k) {
    CycleFrame c;
    c.mode = 4;
    c.read_ok = 0x3F;
    c.t_us = 20000u * k;
    c.period_us = 20000;
    c.work_us = 5000 + k;
    c.bus_us = 3500;
    c.infer_us = 400;
    for (int i = 0; i < 29; ++i) c.obs[i] = 0.01f * i + k;
    for (int j = 0; j < 6; ++j) {
      c.act[j] = -0.5f * j;
      c.target[j] = 0.1f * j;
      c.pos[j] = static_cast<uint16_t>(1500 + j + 100 * k);
      c.goal[j] = static_cast<uint16_t>(1600 + j);
      c.current_ma[j] = static_cast<int16_t>(-50 * j);
      c.pwm[j] = static_cast<int16_t>(-3 * j);
      c.speed[j] = static_cast<int16_t>(20 * j);
      c.volt_dv[j] = 74;
      c.temp_c[j] = static_cast<uint8_t>(30 + j);
    }
    if (k == 2) c.pos[5] = 0xFFFF;
    c.cmd[0] = 0.08f;
    c.cmd[1] = -0.2f;
    c.phase = 0.25f * k;
    c.gyro_chip[0] = 0.5f;
    c.acc_chip[2] = 1.0f;
    c.vbat_v = 7.9f;
    fwrite(&c, sizeof(c), 1, f);
  }
  fclose(f);
}

// ---- the kick (left front leg) against sim/results/kick_vectors.json ----------------------------------------

struct KickVectors {
  bool ok = false;
  float params[kKickParams] = {};
  std::vector<float> rows;  // 6 per cycle, 20 ms apart, from t = 0
};

static KickVectors LoadKickVectors(const char* path) {
  KickVectors v;
  FILE* f = path ? fopen(path, "rb") : nullptr;
  if (f == nullptr) return v;
  std::string text;
  char buf[4096];
  size_t got;
  while ((got = fread(buf, 1, sizeof(buf), f)) > 0) text.append(buf, got);
  fclose(f);
  const size_t pp = text.find("\"params\"");
  if (pp == std::string::npos) return v;
  for (int i = 0; i < kKickParams; ++i) {
    const std::string key = std::string("\"") + kKickNames[i] + "\":";
    const size_t k = text.find(key, pp);
    if (k == std::string::npos) return v;
    v.params[i] = static_cast<float>(strtod(text.c_str() + k + key.size(), nullptr));
  }
  const size_t tp = text.find("\"targets\"");
  if (tp == std::string::npos) return v;
  const char* c = text.c_str() + tp + 10;
  while (*c && *c != '}') {
    if (*c == '-' || (*c >= '0' && *c <= '9')) {
      char* end = nullptr;
      v.rows.push_back(static_cast<float>(strtod(c, &end)));
      c = end;
    } else {
      ++c;
    }
  }
  v.ok = !v.rows.empty() && v.rows.size() % 6 == 0;
  return v;
}

// Modes standing at q = 0 on the robot's limits (12-18 calibration).
static Modes StandingModes(const JointLimits& L) {
  Modes m;
  m.SetLimits(L);
  const float q0[6] = {};
  m.Stand(q0);
  float out[6];
  for (int k = 0; k < 100 && m.mode() != Mode::kStand; ++k) m.Targets(0.02f, nullptr, out);
  return m;
}

static void TestKick() {
  const KickVectors v = LoadKickVectors(getenv("NIU_KICK_VECTORS"));
  CHECK(v.ok, "kick vectors not loaded (NIU_KICK_VECTORS=%s)", getenv("NIU_KICK_VECTORS") ? getenv("NIU_KICK_VECTORS") : "");
  if (!v.ok) return;
  const int rows = static_cast<int>(v.rows.size() / 6);
  CHECK(rows == 123, "kick vectors: %d rows", rows);
  // the firmware's defaults are the shipped parameters
  for (int i = 0; i < kKickParams; ++i) {
    CHECK(fabsf(kKickDefault[i] - v.params[i]) < 1e-6f, "default %s %.8f vs %.8f", kKickNames[i], kKickDefault[i], v.params[i]);
    CHECK(kKickDefault[i] >= kKickLo[i] && kKickDefault[i] <= kKickHi[i], "default %s outside its bounds", kKickNames[i]);
  }
  CHECK(fabsf(KickDuration(kKickDefault) - 2.4288f) < 1e-3f, "duration %.4f", KickDuration(kKickDefault));
  // (1) the keyframe function, row by row
  {
    float worst = 0.0f;
    int done_at = -1;
    for (int k = 0; k < rows; ++k) {
      float out[6];
      KickPhase ph;
      const bool done = KickTargets(kKickDefault, k * 0.02f, out, &ph);
      for (int j = 0; j < 6; ++j) worst = fmaxf(worst, fabsf(out[j] - v.rows[6 * k + j]));
      if (done && done_at < 0) done_at = k;
    }
    CHECK(worst < 1e-5f, "KickTargets vs kick_vectors.json: max |d| %.2e", worst);
    CHECK(done_at == rows - 1, "kick done at row %d (expected %d)", done_at, rows - 1);
    printf("  kick: %d rows (%.2f s), max |d| %.1e vs sim/results/kick_vectors.json\n", rows, (rows - 1) * 0.02f, worst);
    float out[6];
    KickPhase ph;
    KickTargets(kKickDefault, 0.3f, out, &ph);
    CHECK(ph == KickPhase::kShift && out[2] == 0.0f, "phase at 0.3 s");
    KickTargets(kKickDefault, 0.8f, out, &ph);
    CHECK(ph == KickPhase::kWind, "phase at 0.8 s");
    KickTargets(kKickDefault, 1.1f, out, &ph);
    CHECK(ph == KickPhase::kStrike && out[2] == kKickDefault[6], "phase at 1.1 s");
    KickTargets(kKickDefault, 1.5f, out, &ph);
    CHECK(ph == KickPhase::kReturn, "phase at 1.5 s");
    KickTargets(kKickDefault, 2.0f, out, &ph);
    CHECK(ph == KickPhase::kUnshift, "phase at 2.0 s");
    CHECK(KickParamIndex("windup") == 5 && KickParamIndex("t_wind") == 8 && KickParamIndex("nope") < 0, "param names");
  }
  // the robot's limits (12-18 calibration; front hips -74..+56 deg, rear -52..+74, waist +-34)
  const uint16_t z[6] = {1524, 1518, 576, 2410, 2463, 537};
  const int8_t sg[6] = {1, 1, -1, 1, -1, 1};  // the signs that give the README's -74..+56 / -52..+74
  JointLimits L;
  char why[112];
  ComputeLimits(CalibWith(z, sg), pol::kLim, &L, why, sizeof(why));
  CHECK(fabsf(L.lo[2] * 57.2958f + 74.5f) < 1.0f && fabsf(L.hi[2] * 57.2958f - 55.6f) < 1.0f &&
            fabsf(L.lo[4] * 57.2958f + 51.7f) < 1.0f && fabsf(L.hi[5] * 57.2958f - 74.5f) < 1.0f,
        "12-18 limits FL %.1f..%.1f RL %.1f.. RR ..%.1f deg", L.lo[2] * 57.2958f, L.hi[2] * 57.2958f, L.lo[4] * 57.2958f,
        L.hi[5] * 57.2958f);
  CHECK(L.ok && L.hi[2] > kKickDefault[5] && L.lo[2] < kKickDefault[6], "FL limits %.3f..%.3f", L.lo[2], L.hi[2]);
  // (2) through Modes: the same targets cycle by cycle, one jump (FL, at the strike), back to STAND by itself
  {
    Modes m = StandingModes(L);
    CHECK(m.mode() == Mode::kStand, "standing");
    CHECK(m.Kick(kKickDefault) == nullptr && m.mode() == Mode::kKick && m.torque_mask() == 0x3F, "kick from the stand");
    CHECK(m.Kick(kKickDefault) != nullptr && strstr(m.Kick(kKickDefault), "already") != nullptr, "second kick while playing");
    const float q0[6] = {};
    CHECK(m.Run() != nullptr && m.Stand(q0) != nullptr && m.Jog(2, 0.1f, q0) != nullptr, "run / stand / jog during the kick");
    float out[6], prev[6] = {};
    float worst = 0.0f;
    int big = 0, big_joint = -1, cycles = 0;
    bool inside = true;
    KickPhase big_phase = KickPhase::kIdle;
    while (m.mode() == Mode::kKick && cycles < 400) {
      m.Targets(0.02f, nullptr, out);
      ++cycles;
      for (int j = 0; j < 6; ++j) {
        if (cycles < rows) worst = fmaxf(worst, fabsf(out[j] - v.rows[6 * cycles + j]));
        if (fabsf(out[j] - prev[j]) > kMaxStepRad) {
          ++big;
          big_joint = j;
          big_phase = m.kick_phase();
        }
        if (!(out[j] >= m.lo()[j] - 1e-6f && out[j] <= m.hi()[j] + 1e-6f)) inside = false;
      }
      memcpy(prev, out, sizeof(out));
    }
    CHECK(inside, "a kick target outside the joint limits");
    CHECK(cycles == rows - 1 && m.mode() == Mode::kStand, "kick took %d cycles, mode %s", cycles, ModeName(m.mode()));
    CHECK(worst < 1e-4f, "Modes kick targets vs vectors %.2e", worst);
    CHECK(big == 1 && big_joint == 2 && big_phase == KickPhase::kStrike, "jumps: %d (joint %d, phase %s)", big,
          big_joint, KickPhaseName(big_phase));
    CHECK(fabsf(out[0]) + fabsf(out[2]) + fabsf(out[5]) < 1e-6f, "kick ends at q = 0");
    CHECK(m.Run() == nullptr, "run after the kick");
    CHECK(m.Kick(kKickDefault) != nullptr, "kick while running");
    m.Off();
    CHECK(m.Kick(kKickDefault) != nullptr, "kick with the torque off");
  }
  // (3) stop in each phase: no jump, FL back first, then the shift, back to STAND
  for (KickPhase at : {KickPhase::kShift, KickPhase::kWind, KickPhase::kStrike, KickPhase::kReturn, KickPhase::kUnshift}) {
    Modes m = StandingModes(L);
    m.Kick(kKickDefault);
    float out[6], prev[6] = {};
    int k = 0;
    while (m.kick_phase() != at && k < 200) {
      m.Targets(0.02f, nullptr, out);
      memcpy(prev, out, sizeof(out));
      ++k;
    }
    for (int extra = 0; extra < 3; ++extra) {  // a few cycles into the phase (the strike's jump is behind us)
      m.Targets(0.02f, nullptr, out);
      memcpy(prev, out, sizeof(out));
      ++k;
    }
    const float fl_at_stop = prev[2];
    CHECK(m.Stop() == nullptr && m.mode() == Mode::kKick, "stop in %s", KickPhaseName(at));
    const bool aborts = at == KickPhase::kShift || at == KickPhase::kWind || at == KickPhase::kStrike;
    float maxstep = 0.0f, fl_when_shift_starts = 99.0f;
    int cycles = 0;
    bool leg_first = true;
    float off_rows = 0.0f;
    while (m.mode() == Mode::kKick && cycles < 400) {
      m.Targets(0.02f, nullptr, out);
      ++cycles;
      for (int j = 0; j < 6; ++j) maxstep = fmaxf(maxstep, fabsf(out[j] - prev[j]));
      if (m.kick_phase() == KickPhase::kStopLeg) {
        for (int j = 0; j < 6; ++j) {
          if (j != 2 && fabsf(out[j] - prev[j]) > 1e-6f) leg_first = false;  // only FL moves in the leg stage
        }
      }
      if (m.kick_phase() == KickPhase::kStopShift && fl_when_shift_starts > 98.0f) fl_when_shift_starts = out[2];
      if (!aborts && (k + cycles) < rows) {
        for (int j = 0; j < 6; ++j) off_rows = fmaxf(off_rows, fabsf(out[j] - v.rows[6 * (k + cycles) + j]));
      }
      memcpy(prev, out, sizeof(out));
    }
    CHECK(off_rows < 1e-4f, "stop in %s changed the return (%.3g)", KickPhaseName(at), off_rows);
    CHECK(m.mode() == Mode::kStand, "stop in %s: mode %s", KickPhaseName(at), ModeName(m.mode()));
    CHECK(maxstep < 0.1f, "stop in %s: largest step %.3f rad", KickPhaseName(at), maxstep);
    float sum = 0.0f;
    for (float x : out) sum += fabsf(x);
    CHECK(sum < 1e-6f, "stop in %s ends at q = 0", KickPhaseName(at));
    if (aborts) {
      CHECK(leg_first, "stop in %s: the shift moved while FL returned", KickPhaseName(at));
      CHECK(at == KickPhase::kShift || fabsf(fl_when_shift_starts) < 1e-6f, "stop in %s: FL %.3f when the shift returns",
            KickPhaseName(at), fl_when_shift_starts);
      const float want_s = (fabsf(fl_at_stop) > 0.005f ? kKickReturnS : 0.0f) + kKickDefault[7];
      CHECK(fabsf(cycles * 0.02f - want_s) <= 0.021f, "stop in %s took %.2f s (%.2f)", KickPhaseName(at), cycles * 0.02f, want_s);
    }
  }
  // (4) faults and off during the kick
  {
    Modes m = StandingModes(L);
    m.Kick(kKickDefault);
    float out[6];
    for (int k = 0; k < 60; ++k) m.Targets(0.02f, nullptr, out);
    m.Trip(Fault::kTilt, -1);
    CHECK(m.mode() == Mode::kFault && !m.torque_on() && m.kick_phase() == KickPhase::kIdle, "fault during the kick");
    m.Off();
    const float q0[6] = {};
    CHECK(m.Stand(q0) == nullptr, "stand after a kick fault and off");
    // the kick's tilt check is the stand's: the cross itself past 45 deg
    SafetyMonitor mon;
    Sense s;
    for (bool& b : s.read_ok) b = true;
    s.min_volt_v = 7.4f;
    s.imu_fresh = s.tilt_valid = true;
    s.period_us = 20000;
    s.tilt_deg = 46;
    s.mid_tilt_deg = 3;
    int j;
    CHECK(mon.Check(s, true, 0x3F, &j) == Fault::kTilt, "tilt fault during the kick");
  }
  // (5) limits: clamp a small excess, refuse a large one; parameter bounds
  {
    JointLimits N = L;
    N.hi[2] = 0.60f;  // FL can go back only 34 deg: the 0.623 wind-up is 0.023 over -> clamped
    Modes m = StandingModes(N);
    CHECK(m.Kick(kKickDefault) == nullptr, "wind-up 1.3 deg over the limit refused");
    float out[6], fl_max = -9.0f;
    while (m.mode() == Mode::kKick) {
      m.Targets(0.02f, nullptr, out);
      fl_max = fmaxf(fl_max, out[2]);
    }
    CHECK(fabsf(fl_max - 0.60f) < 1e-6f, "wind-up clamped to %.3f", fl_max);
    N.hi[2] = 0.55f;
    Modes m2 = StandingModes(N);
    const char* r = m2.Kick(kKickDefault);
    CHECK(r != nullptr && strstr(r, "wind-up") != nullptr && m2.mode() == Mode::kStand, "wind-up 4 deg over accepted");
    N = L;
    N.lo[2] = -0.95f;
    Modes m3 = StandingModes(N);
    r = m3.Kick(kKickDefault);
    CHECK(r != nullptr && strstr(r, "kick angle") != nullptr, "kick angle 3.5 deg over accepted");
    N = L;
    N.hi[5] = 0.30f;
    Modes m4 = StandingModes(N);
    r = m4.Kick(kKickDefault);
    CHECK(r != nullptr && strstr(r, "weight-shift") != nullptr, "RR shift beyond its limit accepted");
    Modes m5 = StandingModes(L);
    float p[kKickParams];
    memcpy(p, kKickDefault, sizeof(p));
    p[7] = 0.1f;
    CHECK(m5.Kick(p) != nullptr, "t_shift below its bound accepted");
    p[7] = NAN;
    CHECK(m5.Kick(p) != nullptr, "NaN parameter accepted");
  }
  // (6) the start gate: as `run` (cross <= 20, joints in range), without the policy's needs
  {
    Readiness r;
    r.calib = r.limits_ok = r.all_present = r.imu_ok = r.joints_in_range = true;
    r.tilt_deg = r.stand_tilt_deg = 3;
    r.min_volt_v = 7.6f;
    CHECK(CanKick(r) == nullptr, "kick gate refused");
    r.tilt_deg = 27;
    CHECK(CanKick(r) != nullptr, "kick with the cross at 27 deg");
    r.tilt_deg = 3;
    r.joints_in_range = false;
    CHECK(CanKick(r) != nullptr, "kick with the waist out of range");
    r.joints_in_range = true;
    r.min_volt_v = 6.5f;
    CHECK(CanKick(r) != nullptr, "kick on a low battery");
  }
  // the rate limit's bypass is per joint and only where asked
  {
    float lo[6], hi[6], out[6];
    for (int j = 0; j < 6; ++j) {
      lo[j] = -1.3f;
      hi[j] = 1.3f;
    }
    const float want[6] = {1, 1, -1.0f, 1, 1, 1}, prev[6] = {0, 0, 0.62f, 0, 0, 0};
    ShapeTargets(want, prev, true, lo, hi, out, 1u << 2);
    CHECK(out[2] == -1.0f && out[0] == kMaxStepRad && out[3] == kMaxStepRad, "free mask");
    const float want2[6] = {0, 0, -2.0f, 0, 0, 0};
    ShapeTargets(want2, prev, true, lo, hi, out, 1u << 2);
    CHECK(out[2] == -1.3f, "free joint still clamped");
  }
}

// ---- the phone page (niu_web_page.h): self-contained, uses only the existing endpoints ---------------------------------

// Which /cmd lines go without the token (niu_cmd_access.h).
static void TestCmdAccess() {
  for (const char* open : {"stand", "run", "run lease", "cmd 0.08 0", "cmd 0 0", "stop", "off", "kick", "kick show",
                           "kick bounds", "kick reset", "kick set yaw 0.1", "hello", "status", "stats", "calib show",
                           "log list", "imu", "delay", "  stop", "\tstand\r\n", "stop\n", "imu  ", "calib show x",
                           "stand\ncalib zero", "stand calib zero", "stop\0calib zero", "calib\nshow"}) {
    CHECK(CommandIsOpen(open), "'%s' should be open", open);
  }
  for (const char* tok : {"calib", "calib zero", "calib sign FL begin", "calib imu level", "calib clear all", "setid 41",
                          "sweep", "sweep last", "sweep FL", "jog FL 5", "scan", "wifi", "wifi show", "wifi set a b",
                          "reboot", "rec on", "rec off", "log", "log get 3", "log ack 3", "log del 3", "imu bias",
                          "delay 10", "delay 0", "watch", "watch 10", "STAND", "Stop", "stand2", "standx", "",
                          "   ", "\n", "log listx", "calib showx", "xxxxxxxxxxxxxxxxxxxxxxxxstand",
                          "\0stand"}) {
    CHECK(!CommandIsOpen(tok), "'%s' should need the token", tok);
  }
  CHECK(!CommandIsOpen(nullptr), "null line");
  // Exec (main.cpp Words) splits on the same " \t\r\n": "calib\nshow" is `calib show` there too.
  // a word of exactly 15 chars is read whole, 16 is too long (refused, not truncated into an open word)
  CHECK(!CommandIsOpen("stopxxxxxxxxxxx") && !CommandIsOpen("stopxxxxxxxxxxxx"), "long first words");
  CHECK(!CommandIsOpen("calib showxxxxxxxxxxxx"), "long second word");
}

static void TestWebPage() {
  const char* p = kWebPage;
  const size_t n = strlen(p);
  CHECK(n == sizeof(kWebPage) - 1 && n > 4000 && n < 24 * 1024, "page size %zu", n);
  CHECK(strncmp(p, "<!doctype html>", 15) == 0 && strstr(p, "</html>") != nullptr, "page framing");
  // nothing loaded from anywhere: no external script / style / font / image, no CDN
  for (const char* bad : {"src=", "<link rel=\"stylesheet", "@import", "url(", "@font-face", "href=\"http", "fetch(\"http",
                          "//cdn", "googleapis", "WebSocket"}) {
    CHECK(strstr(p, bad) == nullptr, "page contains '%s'", bad);
  }
  // no pairing left (2026-12-19): no token, no signature, nothing stored
  for (const char* bad : {"X-Ostr-Auth", "sha256", "hmac", "localStorage.setItem", "#k=", "token&&", "bPair", "配对这台"}) {
    CHECK(strstr(p, bad) == nullptr, "page still contains '%s'", bad);
  }
  // every line the page sends is open
  for (const char* line : {"stand", "run lease", "stop", "kick", "cmd 0 0", "cmd 0.22 -0.4"}) {
    CHECK(CommandIsOpen(line), "page line '%s' is not open", line);
    CHECK(strstr(p, line) != nullptr || !strncmp(line, "cmd 0.", 6), "page lacks '%s'", line);
  }
  for (const char* need : {"name=\"viewport\"", "user-scalable=no", "touch-action:none", "overscroll-behavior:none",
                           "\"/status\"", "\"/off\"", "\"/cmd\"", "headers:{\"X-NiuNiu\":\"page\"}",
                           "localStorage.removeItem(\"niuniu_token\")", "history.replaceState", "run lease",
                           "visibilitychange", "pagehide", "keepalive", "cmd 0 0", "pointercancel", "卸 力", "站立", "行走",
                           "停止", "踢球", "act(\"kick\"", "bKick\").disabled=m!==\"stand\"", "data-v=\"0.06\"", "data-v=\"0.22\"", "not upright", "battery low"}) {
    CHECK(strstr(p, need) != nullptr, "page lacks '%s'", need);
  }
  // the page's clamps are the firmware's
  CHECK(strstr(p, "VX_MIN=-0.06") != nullptr && kVxMin == -0.06f, "page vx min");
  CHECK(strstr(p, "WZ_MAX=0.40") != nullptr && kWzMax == 0.40f, "page wz max");
  CHECK(0.22f <= kVxMax, "page speed limits above the firmware clamp");
  // the timing the page relies on: stick every 150 ms, idle 500 ms, both well inside the 1 s timeout and the lease
  CHECK(strstr(p, "per=150") != nullptr && strstr(p, "per=500") != nullptr && kCmdTimeoutMs >= 1000 && kRunLeaseMs >= 2000,
        "page / firmware timing");
}

int main() {
  printf("NiuNiu firmware native tests\n");
  TestPolicy();
  TestCalib();
  TestSafety();
  TestLimits();
  TestFoldedStart();
  TestKick();
  TestSweep();
  TestEm3();
  TestTag();
  TestCmdAccess();
  TestWebPage();
  if (getenv("NIU_FRAMES_OUT") != nullptr) WriteFrames(getenv("NIU_FRAMES_OUT"));
  printf("%d checks, %d failed\n", g_checks, g_fail);
  return g_fail == 0 ? 0 : 1;
}
