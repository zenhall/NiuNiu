#include "niu_calib.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

namespace niu {
namespace {

constexpr float kRadToDeg = 57.2957795f;

float Dot(const float* a, const float* b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

void Cross(const float* a, const float* b, float* out) {
  out[0] = a[1] * b[2] - a[2] * b[1];
  out[1] = a[2] * b[0] - a[0] * b[2];
  out[2] = a[0] * b[1] - a[1] * b[0];
}

float Norm(const float* a) { return sqrtf(Dot(a, a)); }

}  // namespace

uint32_t Crc32(const void* data, size_t n) {
  const uint8_t* p = static_cast<const uint8_t*>(data);
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < n; ++i) {
    crc ^= p[i];
    for (int k = 0; k < 8; ++k) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
  }
  return ~crc;
}

void CalibSeal(Calib* c) {
  c->magic = Calib::kMagic;
  c->version = Calib::kVersion;
  c->size = sizeof(Calib);
  c->crc = Crc32(c, offsetof(Calib, crc));
}

bool CalibValid(const Calib& c) {
  return c.magic == Calib::kMagic && c.version == Calib::kVersion && c.size == sizeof(Calib) &&
         c.crc == Crc32(&c, offsetof(Calib, crc));
}

bool SignsComplete(const Calib& c) {
  for (int j = 0; j < kJoints; ++j) {
    if (c.sign[j] != 1 && c.sign[j] != -1) return false;
  }
  return true;
}

bool CalibComplete(const Calib& c, char* missing, size_t n) {
  size_t k = 0;
  if (n > 0) missing[0] = '\0';
  auto add = [&](const char* s) {
    if (n == 0) return;
    const int w = snprintf(missing + k, n - k, "%s%s", k ? " " : "", s);
    if (w > 0) k = (k + static_cast<size_t>(w) < n) ? k + static_cast<size_t>(w) : n - 1;
  };
  if (!c.zero_set) add("zero");
  if (!SignsComplete(c)) {
    add("sign:");
    for (int j = 0; j < kJoints; ++j) {
      if (c.sign[j] != 1 && c.sign[j] != -1) add(kJointNames[j]);
    }
  }
  if (!c.mount_set) add("imu");
  return c.zero_set && SignsComplete(c) && c.mount_set;
}

float CountsToRad(const Calib& c, int j, int counts) {
  return static_cast<float>(c.sign[j]) * static_cast<float>(counts - static_cast<int>(c.zero[j])) / kCountsPerRad;
}

uint16_t RadToCounts(const Calib& c, int j, float rad) {
  float v = static_cast<float>(c.zero[j]) + static_cast<float>(c.sign[j]) * rad * kCountsPerRad;
  if (!isfinite(v)) v = static_cast<float>(c.zero[j]);
  long r = lroundf(v);
  if (r < kCountMargin) r = kCountMargin;
  if (r > kCountMax - kCountMargin) r = kCountMax - kCountMargin;
  return static_cast<uint16_t>(r);
}

bool ZeroFromSamples(const uint16_t* samples, int n, uint16_t* zero, int* spread) {
  if (n <= 0) return false;
  int lo = samples[0], hi = samples[0];
  long sum = 0;
  for (int i = 0; i < n; ++i) {
    if (samples[i] < lo) lo = samples[i];
    if (samples[i] > hi) hi = samples[i];
    sum += samples[i];
  }
  *spread = hi - lo;
  *zero = static_cast<uint16_t>((sum + n / 2) / n);
  return *spread <= kZeroMaxSpread;
}

bool ZeroLeavesRoom(uint16_t zero, float min_side_rad, float* below_rad, float* above_rad) {
  const int below = static_cast<int>(zero) - kCountMargin;
  const int above = (kCountMax - kCountMargin) - static_cast<int>(zero);
  *below_rad = static_cast<float>(below) / kCountsPerRad;
  *above_rad = static_cast<float>(above) / kCountsPerRad;
  // Compared in counts (the unit the zero has): the side must hold ceil(min_side_rad) counts.
  const int need = static_cast<int>(ceilf(min_side_rad * kCountsPerRad - 1e-3f));
  return below >= need && above >= need;
}

void ComputeLimits(const Calib& c, const float lim[kJoints], JointLimits* out, char* why, size_t n) {
  *out = JointLimits();
  if (n > 0) why[0] = '\0';
  if (!c.zero_set || !SignsComplete(c)) {
    snprintf(why, n, "zero and signs first");
    return;
  }
  out->have = true;
  out->ok = true;
  for (int j = 0; j < kJoints; ++j) {
    const float a = CountsToRad(c, j, kCountMargin);
    const float b = CountsToRad(c, j, kCountMax - kCountMargin);
    out->travel_lo[j] = a < b ? a : b;
    out->travel_hi[j] = a < b ? b : a;
    out->lo[j] = out->travel_lo[j] > -lim[j] ? out->travel_lo[j] : -lim[j];
    out->hi[j] = out->travel_hi[j] < lim[j] ? out->travel_hi[j] : lim[j];
    // 1e-4 rad: the waist's minimum equals its LIM; finer than a count (1.7e-3 rad), so this agrees with ZeroLeavesRoom.
    const float need = kMinSideRad[j] - 1e-4f;
    if (out->ok && (out->lo[j] > -need || out->hi[j] < need)) {
      out->ok = false;
      snprintf(why, n, "%s range %.0f..%+.0f deg: needs %.0f deg on each side of the zero", kJointNames[j],
               out->lo[j] * kRadToDeg, out->hi[j] * kRadToDeg, kMinSideRad[j] * kRadToDeg);
    }
  }
}

int SignFromDelta(int delta_counts) {
  const float rad = fabsf(static_cast<float>(delta_counts)) / kCountsPerRad;
  if (rad < kSignMinRad || rad >= kSignMaxRad) return 0;
  return delta_counts > 0 ? 1 : -1;
}

bool MountFromPoses(const float a_level[3], const float a_nose[3], float R[9], float* angle_deg, char* err, size_t n) {
  const float n1 = Norm(a_level), n2 = Norm(a_nose);
  if (!(fabsf(n1 - 1.0f) <= kImuPoseMaxAccelDev) || !(fabsf(n2 - 1.0f) <= kImuPoseMaxAccelDev)) {
    snprintf(err, n, "accel not ~1 g (level %.3f g, nose %.3f g): hold it still", n1, n2);
    return false;
  }
  float up1[3], up2[3];
  for (int k = 0; k < 3; ++k) {
    up1[k] = a_level[k] / n1;  // the accelerometer reads +1 g on the axis pointing up
    up2[k] = a_nose[k] / n2;
  }
  float c = Dot(up1, up2);
  if (c > 1.0f) c = 1.0f;
  if (c < -1.0f) c = -1.0f;
  const float ang = acosf(c) * kRadToDeg;
  if (angle_deg != nullptr) *angle_deg = ang;
  if (ang < kImuPoseMinDeg) {
    snprintf(err, n, "poses only %.1f deg apart (need >= %.0f): tilt the nose further down", ang, kImuPoseMinDeg);
    return false;
  }
  if (ang > kImuPoseMaxDeg) {
    snprintf(err, n, "poses %.1f deg apart (> %.0f): nose down by 30-60 deg, not upside down", ang, kImuPoseMaxDeg);
    return false;
  }
  // z = up in pose 1. x = -(up2 - up1) with its z part removed: nose down by theta makes "up" lean to body -X.
  float x[3], y[3];
  const float d0 = up2[0] - up1[0], d1 = up2[1] - up1[1], d2 = up2[2] - up1[2];
  const float dz = d0 * up1[0] + d1 * up1[1] + d2 * up1[2];
  x[0] = -(d0 - dz * up1[0]);
  x[1] = -(d1 - dz * up1[1]);
  x[2] = -(d2 - dz * up1[2]);
  const float nx = Norm(x);
  if (!(nx > 1e-3f)) {
    snprintf(err, n, "no forward direction found");
    return false;
  }
  for (int k = 0; k < 3; ++k) x[k] /= nx;
  Cross(up1, x, y);  // z x x = y
  for (int k = 0; k < 3; ++k) {
    R[0 + k] = x[k];
    R[3 + k] = y[k];
    R[6 + k] = up1[k];
  }
  if (err != nullptr && n > 0) err[0] = '\0';
  return true;
}

float NearestAxisAligned(const float R[9], float axis[9]) {
  // Each row: its largest component becomes +-1. Rows that collide make no rotation: then fall back to R itself.
  int used = 0;
  for (int r = 0; r < 3; ++r) {
    int best = 0;
    for (int k = 1; k < 3; ++k) {
      if (fabsf(R[3 * r + k]) > fabsf(R[3 * r + best])) best = k;
    }
    for (int k = 0; k < 3; ++k) axis[3 * r + k] = 0.0f;
    axis[3 * r + best] = R[3 * r + best] >= 0.0f ? 1.0f : -1.0f;
    used |= 1 << best;
  }
  if (used != 7 || !IsRotation(axis, 1e-3f)) {
    for (int k = 0; k < 9; ++k) axis[k] = R[k];
    return 180.0f;
  }
  // angle of axis^T R: acos((trace - 1) / 2)
  float tr = 0.0f;
  for (int i = 0; i < 3; ++i) {
    for (int k = 0; k < 3; ++k) tr += axis[3 * k + i] * R[3 * k + i];
  }
  float c = (tr - 1.0f) * 0.5f;
  if (c > 1.0f) c = 1.0f;
  if (c < -1.0f) c = -1.0f;
  return acosf(c) * kRadToDeg;
}

bool IsRotation(const float R[9], float tol) {
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      const float d = Dot(R + 3 * r, R + 3 * c);
      if (!isfinite(d) || fabsf(d - (r == c ? 1.0f : 0.0f)) > tol) return false;
    }
  }
  float z[3];
  Cross(R, R + 3, z);
  return Dot(z, R + 6) > 0.0f;
}

void Rotate(const float R[9], const float v[3], float out[3]) {
  const float a = v[0], b = v[1], c = v[2];
  for (int r = 0; r < 3; ++r) out[r] = R[3 * r] * a + R[3 * r + 1] * b + R[3 * r + 2] * c;
}

void GravityFromQuat(const float q[4], float g[3]) {
  // The world's (0, 0, -1) in the chip frame: -(third row of the chip -> world rotation).
  const float w = q[0], x = q[1], y = q[2], z = q[3];
  g[0] = -(2.0f * (x * z - w * y));
  g[1] = -(2.0f * (y * z + w * x));
  g[2] = -(1.0f - 2.0f * (x * x + y * y));
}

void Normalize3(float g[3]) {
  const float n = Norm(g);
  if (n > 1e-6f && isfinite(n)) {
    for (int k = 0; k < 3; ++k) g[k] /= n;
  } else {
    g[0] = g[1] = 0.0f;
    g[2] = -1.0f;
  }
}

void RollPitchTilt(const float g[3], float* roll_deg, float* pitch_deg, float* tilt_deg) {
  // Z-Y-X Euler angles of the body (yaw, then pitch about Y, then roll about X): g = (sin p, -cos p sin r, -cos p cos r).
  // Nose down = pitch +, right side down = roll +.
  *pitch_deg = atan2f(g[0], sqrtf(g[1] * g[1] + g[2] * g[2])) * kRadToDeg;
  *roll_deg = atan2f(-g[1], -g[2]) * kRadToDeg;
  float c = -g[2];
  if (c > 1.0f) c = 1.0f;
  if (c < -1.0f) c = -1.0f;
  *tilt_deg = acosf(c) * kRadToDeg;
}

float MidBodyTiltDeg(const float g[3], float waist_pitch_rad) {
  // Components in a frame pitched nose down by a = half the waist more than the cross: for g = (sin p, 0, -cos p) this
  // gives (sin(p + a), 0, -cos(p + a)). Only the Z component matters for the tilt.
  const float a = isfinite(waist_pitch_rad) ? 0.5f * waist_pitch_rad : 0.0f;
  float c = -(g[0] * sinf(a) + g[2] * cosf(a));
  if (!(c > -1.0f)) c = -1.0f;  // also NaN: reads as upside down (refused)
  if (c > 1.0f) c = 1.0f;
  return acosf(c) * kRadToDeg;
}

}  // namespace niu
