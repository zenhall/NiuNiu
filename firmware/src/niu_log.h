// The run log's frames (stored through firmware/src/md_run_log.h, one record per run, downloaded by niuniu.py logs).
//
// A record is: one MetaFrame, then one CycleFrame per 50 Hz cycle, little-endian, packed, no padding (the static_asserts
// pin the sizes; tools/niuniu.py decodes the same layout). 292 B per cycle = 14.6 KB/s, so one record
// (1020 KB) holds about 70 s.
//
// Pure data, no Arduino.

#pragma once

#include <stdint.h>

namespace niu {

#pragma pack(push, 1)

struct MetaFrame {
  uint16_t magic = kMagic;      // "NM"
  uint8_t version = 1;
  uint8_t joints = 6;
  uint32_t policy_id = 0;
  uint32_t boot_id = 0;
  uint32_t uptime_ms = 0;
  uint16_t zero[6] = {};
  int8_t sign[6] = {};
  float mount[9] = {};
  float counts_per_rad = 0.0f;
  float lim[6] = {};
  uint16_t gain_p = 0, gain_d = 0;
  uint32_t period_us = 0;
  char build[48] = {};  // (goal offset: see each frame's work_us)

  static constexpr uint16_t kMagic = 0x4D4E;
};

struct CycleFrame {
  uint16_t magic = kMagic;      // "NC"
  uint8_t mode = 0;             // niu::Mode
  uint8_t read_ok = 0;          // bit j: servo j answered this cycle
  uint32_t t_us = 0;            // cycle start, since the record started
  uint16_t period_us = 0;       // since the previous cycle's start (saturated)
  uint16_t work_us = 0;         // cycle start -> goals sent (includes the goal offset, `delay`)
  uint16_t bus_us = 0;          // the six status reads
  uint16_t infer_us = 0;        // observation + network
  float obs[29] = {};           // as fed to the network (RUN), else built the same way without the network
  float act[6] = {};            // raw network output (RUN), else 0
  float target[6] = {};         // rad, after the safety shaping (what was sent)
  float cmd[2] = {};            // vx, wz as used (after clamp and timeout)
  float phase = 0.0f;           // the phase used in obs
  uint16_t pos[6] = {};         // counts as read (0xFFFF: no answer)
  uint16_t goal[6] = {};        // counts sent (0 with torque off)
  int16_t current_ma[6] = {};   // PRESENT_CURRENT
  int16_t pwm[6] = {};          // PRESENT_PWM, raw register (two's complement, x0.1 %)
  int16_t speed[6] = {};        // PRESENT_VELOCITY, raw register
  uint8_t volt_dv[6] = {};      // PRESENT_VOLTAGE x0.1 V
  uint8_t temp_c[6] = {};
  float gyro_chip[3] = {};      // rad/s, bias removed, chip axes
  float acc_chip[3] = {};       // g, chip axes, the last sample
  float vbat_v = 0.0f;          // the board's own battery reading (GPIO1)

  static constexpr uint16_t kMagic = 0x434E;
};

#pragma pack(pop)

static_assert(sizeof(MetaFrame) == 4 + 12 + 12 + 6 + 36 + 4 + 24 + 4 + 4 + 48, "MetaFrame layout");
static_assert(sizeof(CycleFrame) == 4 + 4 + 8 + 116 + 24 + 24 + 8 + 4 + 12 + 12 + 12 + 12 + 12 + 6 + 6 + 12 + 12 + 4,
              "CycleFrame layout");

}  // namespace niu
