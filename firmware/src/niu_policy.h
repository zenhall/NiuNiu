// The walking policy on the board: observation builder, clock, network, action -> joint targets.
//
// Exactly sim/onboard/README.md (its check_vectors.py is the reference; test/run_native.sh replays the export's
// vectors through this code). Per 50 Hz step k, with the policy's own state (previous q, previous action, phase):
//
//   obs = [gyro*0.25, gravity, vx*2, 0, wz*0.5, q, (q - q_prev)/0.02*0.05, a_prev, sin 2 pi ph, cos 2 pi ph]
//   a = net(obs);  a_prev = clip(a, +-5);  target = clip(0.5 a_prev, +-LIM);  q_prev = q;  ph += hz(cmd) * 0.02 (mod 1)
//
// Start(): phase 0, a_prev = hold_target / 0.5, dq 0 at the first step (q_prev = q_0).
// Pure logic, no Arduino.

#pragma once

#include <stdint.h>

#include "niu_policy_data.h"

namespace niu {

// The weights the forward pass reads (flash, or a RAM copy: PolicyNetToRam).
struct PolicyNet {
  const float* mean;
  const float* std;
  const float* w0;
  const float* b0;
  const float* w1;
  const float* b1;
  const float* w2;
  const float* b2;
};

PolicyNet PolicyNetFlash();
// Bytes PolicyNetToRam needs; it copies every array into `buf` and returns a PolicyNet pointing at the copies.
constexpr unsigned kPolicyFloats = 29 * 2 + 128 * 29 + 128 + 128 * 128 + 128 + 6 * 128 + 6;
PolicyNet PolicyNetToRam(float* buf);

void PolicyForward(const PolicyNet& net, const float obs[29], float act[6]);

// Clock rate (Hz) for a command (README "Clock").
double ClockHz(double vx, double wz);

class PolicyRunner {
 public:
  explicit PolicyRunner(const PolicyNet& net) : net_(net) {}
  void set_net(const PolicyNet& net) { net_ = net; }

  // A run starts from a hold at `hold_target` (rad; 0 for the stand).
  void Start(const float hold_target[6]);

  // One step. gyro (rad/s) and gravity (unit "down") in the body's robot-aligned axes, cmd = vx, wz (already clamped),
  // q (rad). Writes the observation, the raw network output and the joint targets (rad, clipped to LIM).
  void Step(const float gyro[3], const float gravity[3], const float cmd[2], const float q[6], float obs[29],
            float act_raw[6], float target[6]);

  double phase() const { return phase_; }
  const float* prev_action() const { return a_prev_; }

 private:
  PolicyNet net_;
  bool have_q_ = false;
  float q_prev_[6] = {};
  float a_prev_[6] = {};
  double phase_ = 0.0;
};

}  // namespace niu
