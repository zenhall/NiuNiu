#include "niu_policy.h"

#include <math.h>
#include <string.h>

// The Arduino build compiles with -Os; the forward pass is the one hot loop.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize("O2")
#endif

namespace niu {
namespace {

inline float Elu(float x) { return x > 0.0f ? x : expm1f(x); }

void Dense(const float* w, const float* b, const float* x, int in, int out, float* y) {
  for (int r = 0; r < out; ++r) {
    const float* row = w + r * in;
    float acc0 = 0.0f, acc1 = 0.0f, acc2 = 0.0f, acc3 = 0.0f;
    int c = 0;
    for (; c + 3 < in; c += 4) {
      acc0 += row[c] * x[c];
      acc1 += row[c + 1] * x[c + 1];
      acc2 += row[c + 2] * x[c + 2];
      acc3 += row[c + 3] * x[c + 3];
    }
    for (; c < in; ++c) acc0 += row[c] * x[c];
    y[r] = ((acc0 + acc1) + (acc2 + acc3)) + b[r];
  }
}

inline float Clip(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

const float* Copy(float*& p, const float* src, unsigned n) {
  memcpy(p, src, n * sizeof(float));
  const float* out = p;
  p += n;
  return out;
}

}  // namespace

PolicyNet PolicyNetFlash() {
  PolicyNet n;
  n.mean = pol::kObsMean;
  n.std = pol::kObsStd;
  n.w0 = pol::kW0;
  n.b0 = pol::kB0;
  n.w1 = pol::kW1;
  n.b1 = pol::kB1;
  n.w2 = pol::kW2;
  n.b2 = pol::kB2;
  return n;
}

PolicyNet PolicyNetToRam(float* buf) {
  float* p = buf;
  PolicyNet n;
  n.mean = Copy(p, pol::kObsMean, 29);
  n.std = Copy(p, pol::kObsStd, 29);
  n.w0 = Copy(p, pol::kW0, 128 * 29);
  n.b0 = Copy(p, pol::kB0, 128);
  n.w1 = Copy(p, pol::kW1, 128 * 128);
  n.b1 = Copy(p, pol::kB1, 128);
  n.w2 = Copy(p, pol::kW2, 6 * 128);
  n.b2 = Copy(p, pol::kB2, 6);
  return n;
}

void PolicyForward(const PolicyNet& net, const float obs[29], float act[6]) {
  float x[29], h1[128], h2[128];
  for (int i = 0; i < 29; ++i) x[i] = Clip((obs[i] - net.mean[i]) / net.std[i], -pol::kObsClip, pol::kObsClip);
  Dense(net.w0, net.b0, x, 29, 128, h1);
  for (int i = 0; i < 128; ++i) h1[i] = Elu(h1[i]);
  Dense(net.w1, net.b1, h1, 128, 128, h2);
  for (int i = 0; i < 128; ++i) h2[i] = Elu(h2[i]);
  Dense(net.w2, net.b2, h2, 128, 6, act);
}

double ClockHz(double vx, double wz) {
  const double l = fabs(vx - wz * pol::kClockB), r = fabs(vx + wz * pol::kClockB);
  const double sp = l > r ? l : r;
  if (sp <= 0.02) return pol::kHzStill;
  double f = sp / pol::kVmax;
  if (f < 0.0) f = 0.0;
  if (f > 1.0) f = 1.0;
  const double a = pol::kAmin + (pol::kAmax - pol::kAmin) * f;
  return 1.0 / (2.0 * pol::kLegL * sin(a) / sp + pol::kTsw);
}

void PolicyRunner::Start(const float hold_target[6]) {
  have_q_ = false;
  phase_ = 0.0;
  for (int j = 0; j < 6; ++j) a_prev_[j] = Clip(hold_target[j] / pol::kActScale, -pol::kActClip, pol::kActClip);
}

void PolicyRunner::Step(const float gyro[3], const float gravity[3], const float cmd[2], const float q[6],
                        float obs[29], float act_raw[6], float target[6]) {
  for (int k = 0; k < 3; ++k) {
    obs[k] = gyro[k] * pol::kGyroScale;
    obs[3 + k] = gravity[k] * pol::kGravityScale;
  }
  obs[6] = cmd[0] * pol::kCmdVxScale;
  obs[7] = 0.0f;
  obs[8] = cmd[1] * pol::kCmdWzScale;
  for (int j = 0; j < 6; ++j) {
    obs[9 + j] = q[j] * pol::kQScale;
    const float dq = have_q_ ? (q[j] - q_prev_[j]) / 0.02f : 0.0f;  // the constant 0.02 s, as the sim
    obs[15 + j] = dq * pol::kDqScale;
    obs[21 + j] = a_prev_[j];
  }
  const double ang = 2.0 * M_PI * phase_;
  obs[27] = static_cast<float>(sin(ang));
  obs[28] = static_cast<float>(cos(ang));

  PolicyForward(net_, obs, act_raw);
  for (int j = 0; j < 6; ++j) {
    const float a = isfinite(act_raw[j]) ? Clip(act_raw[j], -pol::kActClip, pol::kActClip) : 0.0f;
    a_prev_[j] = a;
    target[j] = Clip(pol::kActScale * a, -pol::kLim[j], pol::kLim[j]);
    q_prev_[j] = q[j];
  }
  have_q_ = true;
  phase_ += ClockHz(cmd[0], cmd[1]) * 0.02;
  phase_ -= floor(phase_);
}

}  // namespace niu
