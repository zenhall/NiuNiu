// Calibration kept on the board (NVS), never compiled in: per-joint zero and sign, and the IMU mount rotation.
//
//   q (rad, spec frame) = sign * (counts - zero) / kCountsPerRad
//   v_body = R * v_chip    (R row-major; rows are the body's X, Y, Z axes written in the chip's axes)
//
// Body = the cross (`base`), robot-aligned: +X forward, +Y left, +Z up at q = 0.
// Pure logic, no Arduino: test/run_native.sh.

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "niu_config.h"

namespace niu {

struct Calib {
  uint32_t magic = kMagic;
  uint16_t version = kVersion;
  uint16_t size = sizeof(Calib);
  uint16_t zero[kJoints] = {};
  int8_t sign[kJoints] = {};     // +1 / -1; 0 = not checked yet
  uint8_t zero_set = 0;          // 1 once `calib zero` succeeded (all six at once)
  uint8_t mount_set = 0;
  float mount[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  uint32_t crc = 0;

  static constexpr uint32_t kMagic = 0x4C41434Eu;  // "NCAL"
  static constexpr uint16_t kVersion = 1;
};

// What is missing, as text for the host tool ("zero", "sign FL RR", "imu"); empty when complete. Returns true if complete.
bool CalibComplete(const Calib& c, char* missing, size_t n);
bool SignsComplete(const Calib& c);
// CRC over everything before `crc`; Seal writes it, Valid checks magic, version, size and CRC.
void CalibSeal(Calib* c);
bool CalibValid(const Calib& c);
uint32_t Crc32(const void* data, size_t n);  // zlib semantics

float CountsToRad(const Calib& c, int j, int counts);
// The goal for `rad`, rounded, clamped to [kCountMargin, kCountMax - kCountMargin].
uint16_t RadToCounts(const Calib& c, int j, float rad);

// ---- zero ----
// Readings of one joint over the capture window: ok when the spread is at most kZeroMaxSpread; *zero = rounded mean.
bool ZeroFromSamples(const uint16_t* samples, int n, uint16_t* zero, int* spread);
// The travel left on each side of `zero` (rad, both >= 0 when the zero is inside kCountMargin..kCountMax-kCountMargin):
// *below toward count kCountMargin, *above toward kCountMax - kCountMargin. True when both are at least min_side_rad.
// Sign-independent, so `calib zero` can check it before the signs are known.
bool ZeroLeavesRoom(uint16_t zero, float min_side_rad, float* below_rad, float* above_rad);

// ---- joint limits (spec frame, rad) ----
// have: zero and all signs set; then travel_lo/hi is the servo travel seen from the zero and sign (asymmetric in
// general), and lo/hi the limits of the policy path (stand / run): the travel intersected with +-lim. ok: have, and
// every joint keeps kMinSideRad[j] on each side of 0 in lo/hi; otherwise why names the first joint that does not.
struct JointLimits {
  bool have = false;
  bool ok = false;
  float travel_lo[kJoints] = {};
  float travel_hi[kJoints] = {};
  float lo[kJoints] = {};
  float hi[kJoints] = {};
};
void ComputeLimits(const Calib& c, const float lim[kJoints], JointLimits* out, char* why, size_t n);

// ---- sign ----
// The joint was turned by hand in its positive direction (model/README.md); the count moved by `delta`. Returns +1 / -1, or 0
// when the turn is too small (< kSignMinRad) or too large (>= kSignMaxRad).
int SignFromDelta(int delta_counts);

// ---- IMU mount ----
// Accelerometer means (g, chip axes) in pose 1 (standing level) and pose 2 (held nose down by a clear angle). Up in pose
// 1 is body +Z; the change from pose 1 to pose 2 points to body -X (nose down tilts "up" backwards in the body).
// Fails (err filled) when a pose is not about 1 g or the two are under kImuPoseMinDeg / over kImuPoseMaxDeg apart.
bool MountFromPoses(const float a_level[3], const float a_nose[3], float R[9], float* angle_deg, char* err, size_t n);
// The nearest rotation whose entries are 0 / +-1, and the angle (deg) between it and R.
float NearestAxisAligned(const float R[9], float axis[9]);
// R is a rotation (orthonormal rows, det +1) within `tol`.
bool IsRotation(const float R[9], float tol);

// ---- attitude ----
void Rotate(const float R[9], const float v[3], float out[3]);
// Gravity direction (unit, "down") in the chip's axes from the Mahony quaternion (w x y z, chip -> world, z up).
void GravityFromQuat(const float q[4], float g[3]);
// Normalises g; (0, 0, -1) if it is zero.
void Normalize3(float g[3]);
// From the body gravity direction: Z-Y-X Euler roll (+ = right side down, about +X) and pitch (+ = nose down, about +Y),
// and the tilt from upright; degrees.
void RollPitchTilt(const float g_body[3], float* roll_deg, float* pitch_deg, float* tilt_deg);
// Tilt from upright (deg) of the mid body: the cross's frame turned about its +Y axis (the waist pitch axis) by half the
// waist pitch, i.e. the frame halfway between the rear (which pitches with the cross) and the front. g_body: the
// cross's gravity direction as above; waist_pitch_rad: + = front nose down relative to the cross. Equals the cross's
// tilt at waist_pitch 0; a sagged waist with all four feet down reads near 0, a robot on its side or back does not.
float MidBodyTiltDeg(const float g_body[3], float waist_pitch_rad);

}  // namespace niu
