// NiuNiu firmware (env niuniu_ostr): six EM-2030s, the IMU on the cross, the walking policy on board, on the one-piece
// OstrBot controller board v1 (ESP32-S3, native USB, LSM6DSV16X). README.md (Chinese) has the commands, the bring-up
// checklist and what is untested.
//
// Core 1 (Arduino loop): the 50 Hz control cycle (six status reads, IMU attitude, policy, safety, one SYNC WRITE of the
// goals), the USB command line, calibration, the run log. Core 0: WiFi and the HTTP servers (niu_net.cpp), which only pass
// text commands in and read status / logs out.
//
// Torque is off after boot and after any fault. Nothing here is compiled-in calibration: zero, sign and IMU mount live in
// NVS ("niucal"), written by the `calib` commands.

#include "hal/usb_serial_jtag_ll.h"
#include <Arduino.h>
#include <Preferences.h>
#include <SPI.h>
#include <WiFi.h>
#include <esp_heap_caps.h>
#include <esp_ota_ops.h>
#include <esp_random.h>
#include <esp_task_wdt.h>
#include <freertos/semphr.h>

#include <math.h>
#include <stdarg.h>
#include <string.h>

#include "drivers/em3.h"
#include "drivers/em3_bus.h"
#include "drivers/gyro_bias.h"
#include "drivers/lsm6dsv16x.h"
#include "drivers/mahony.h"
#include "drivers/md_flash_esp.h"
#include "drivers/md_run_log.h"
#include "niu_calib.h"
#include "niu_config.h"
#include "niu_control.h"
#include "niu_log.h"
#include "niu_net.h"
#include "niu_policy.h"
#include "niu_sweep.h"

using ostr::Em3Bus;
using ostr::GyroBias;
using ostr::Lsm6dsv16x;
using ostr::Mahony;
using ostr::MdRunLog;
namespace em3 = ostr::em3;

namespace niu {
namespace {

// ---- board v1 pins (OpenOstr's firmware/src/board_config.h, OSTR_BOARD_V1) --
constexpr int kServoTxPin = 17;
constexpr int kServoRxPin = 18;
constexpr int kImuSckPin = 39;
constexpr int kImuMosiPin = 40;
constexpr int kImuMisoPin = 41;
constexpr int kImuCsPin = 42;
constexpr uint32_t kImuSpiHz = 1000000;
constexpr int kVbatSensePin = 1;
constexpr float kVbatDivider = 133.0f / 33.0f;
constexpr int kStatusLedPin = 2;
constexpr uint32_t kWatchdogS = 2;

// The image tag, kept in the binary (printed by `hello`; the OTA checks look for it).
__attribute__((used)) const char kImageTag[] = NIU_IMAGE_TAG;

// ---- state ----------------------------------------------------------------------------------------------------------
Em3Bus g_bus;
Lsm6dsv16x g_imu;
Mahony g_filter(1.0f, 0.15f);  // kp, accelerometer gate (g)
GyroBias g_bias;
Preferences g_prefs;
Calib g_cal;
JointLimits g_lim;          // from g_cal (RefreshLimits), asymmetric per joint
char g_lim_why[112] = "";
Modes g_modes;
Sweep g_sweep;
uint32_t g_sweep_progress_ms = 0;
char g_sweep_last[320] = "no sweep since boot";
SafetyMonitor g_mon;
CommandHolder g_cmd;
RunLease g_lease;
float g_kick_p[kKickParams];  // `kick` parameters (RAM; kKickDefault at boot, `kick set` / `kick reset`)  // `run lease` (the phone page): back to the stand when its commands stop
PolicyNet g_net = PolicyNetFlash();
PolicyRunner g_runner(g_net);
bool g_net_in_ram = false;
uint32_t g_infer_bench_us = 0;

bool g_imu_present = false, g_filter_ready = false;
uint32_t g_imu_last_us = 0, g_imu_retry_us = 0;
float g_gyro_chip[3] = {}, g_acc_chip[3] = {0, 0, 1};

struct ServoState {
  bool ok = false;
  uint16_t pos = 0xFFFF;
  uint8_t volt = 0, temp = 0;
  int16_t pwm = 0, speed = 0, current = 0;
  uint32_t missed = 0;
};
ServoState g_sv[kJoints];
uint8_t g_present = 0;      // bit j answered the last sweep
float g_q[kJoints] = {};    // rad, last valid reading (calibrated joints)
bool g_q_valid = false;
uint8_t g_torqued = 0;      // servos we switched on
uint16_t g_goal[kJoints] = {};

// sensing, this cycle
float g_gyro_body[3] = {}, g_grav_body[3] = {0, 0, -1};
float g_roll = 0, g_pitch = 0, g_tilt = 180;
float g_mid_tilt = 180;     // the mid body (cross turned by half the waist pitch): `stand` and its ramp
float g_min_volt = 0.0f, g_vbat = 0.0f;
float g_cmd_now[2] = {};
float g_obs[29] = {}, g_act[6] = {}, g_target[kJoints] = {};
float g_phase_used = 0.0f;

// timing
uint32_t g_goal_offset_us = kGoalOffsetUs;
uint32_t g_next_cycle_us = 0, g_last_start_us = 0, g_record_t0_us = 0;
struct Timing {
  uint32_t cycles = 0, period_min = 0, period_max = 0, work_max = 0, bus_max = 0, infer_max = 0, over_25ms = 0;
  uint64_t period_sum = 0;
  uint32_t last_period = 0, last_work = 0, last_bus = 0, last_infer = 0;
} g_tm;

// run log
ostr::EspMdFlash g_log_flash;
MdRunLog g_log;
bool g_rec_manual = false;
uint32_t g_rec_after_run_until_ms = 0;

// links
uint32_t g_boot_id = 0;
char g_build[96] = "";
char g_usb_line[256];
size_t g_usb_len = 0;
uint32_t g_usb_dropped = 0;
uint32_t g_watch_period_ms = 0, g_watch_next_ms = 0;
bool g_ota_pending_verify = false, g_ota_active = false;
uint32_t g_healthy_cycles = 0;
volatile bool g_net_off = false;

// calibration in progress
float g_imu_level[3] = {};
bool g_have_level = false;
int g_sign_joint = -1;
uint16_t g_sign_start = 0;

// USB log export
struct Export {
  bool active = false;
  uint32_t seq = 0, length = 0, crc = 0, offset = 0, handle = 0;
  const uint8_t* data = nullptr;
  char tag[16] = "";
} g_export;

// status JSON for the network task
portMUX_TYPE g_status_mux = portMUX_INITIALIZER_UNLOCKED;
char g_status_json[2560] = "{}";
uint32_t g_status_next_ms = 0;

// network command slot
enum class Source : uint8_t { kUsb = 0, kNet = 1 };
struct NetCall {
  const char* line;
  char* reply;
  size_t n;
  int code;
};
QueueHandle_t g_net_q = nullptr;
SemaphoreHandle_t g_net_done = nullptr;
SemaphoreHandle_t g_net_mutex = nullptr;

// ---- small helpers ----------------------------------------------------------------------------------------------------

void UsbWrite(const char* s, size_t n) {
  if (Serial.availableForWrite() >= static_cast<int>(n)) {
    Serial.write(reinterpret_cast<const uint8_t*>(s), n);
  } else {
    ++g_usb_dropped;
  }
}

void UsbLine(const char* fmt, ...) {
  static char buf[1200];  // core 1 only (the network task's lines go through NetTakeLog)
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf) - 1, fmt, ap);
  va_end(ap);
  if (n < 0) return;
  if (n > static_cast<int>(sizeof(buf)) - 2) n = sizeof(buf) - 2;
  buf[n++] = '\n';
  UsbWrite(buf, static_cast<size_t>(n));
}

// "# ..." lines: events the host prints (faults, WiFi, log saved).
#define EVENT(...) UsbLine("# " __VA_ARGS__)

struct Reply {
  char* buf;
  size_t n;
  size_t len = 0;
  int code = 0;  // 0 ok; else HTTP-like (400 refused, 403 not from here, 409 busy)
  Reply(char* b, size_t cap) : buf(b), n(cap) { if (n) buf[0] = '\0'; }
  void Add(const char* fmt, ...) {
    if (len + 1 >= n) return;
    va_list ap;
    va_start(ap, fmt);
    const int w = vsnprintf(buf + len, n - len, fmt, ap);
    va_end(ap);
    if (w > 0) len = (len + static_cast<size_t>(w) < n) ? len + static_cast<size_t>(w) : n - 1;
  }
  void Err(int c, const char* fmt, ...) {
    code = c;
    len = 0;
    buf[0] = '\0';
    va_list ap;
    va_start(ap, fmt);
    const int w = vsnprintf(buf, n, fmt, ap);
    va_end(ap);
    if (w > 0) len = static_cast<size_t>(w) < n ? static_cast<size_t>(w) : n - 1;
  }
};

int JointIndex(const char* s) {
  if (s == nullptr) return -1;
  for (int j = 0; j < kJoints; ++j) {
    if (!strcasecmp(s, kJointNames[j])) return j;
  }
  if (!strcasecmp(s, "yaw")) return 0;
  if (!strcasecmp(s, "pitch")) return 1;
  if (s[0] >= '0' && s[0] <= '5' && s[1] == '\0') return s[0] - '0';
  return -1;
}

void FeedWdt() { esp_task_wdt_reset(); }

void RefreshLimits() {
  ComputeLimits(g_cal, pol::kLim, &g_lim, g_lim_why, sizeof(g_lim_why));
  g_modes.SetLimits(g_lim);
}

// "FL:-52..+74" per joint (policy path), or travel, in degrees; "unset" without zero and signs.
void LimitsText(char* out, size_t n, bool travel) {
  size_t k = 0;
  out[0] = '\0';
  for (int j = 0; j < kJoints; ++j) {
    const float lo = travel ? g_lim.travel_lo[j] : g_lim.lo[j], hi = travel ? g_lim.travel_hi[j] : g_lim.hi[j];
    const int w = g_lim.have ? snprintf(out + k, n - k, "%s%s:%.0f..%+.0f", j ? "," : "", kJointNames[j], lo * 57.2958f, hi * 57.2958f)
                             : snprintf(out + k, n - k, "%s%s:unset", j ? "," : "", kJointNames[j]);
    if (w > 0 && k + w < n) k += w;
  }
}

void SaveCalib() {
  RefreshLimits();
  CalibSeal(&g_cal);
  if (g_prefs.begin("niucal", false)) {
    g_prefs.putBytes("cal", &g_cal, sizeof(g_cal));
    g_prefs.end();
  }
}

void LoadCalib() {
  Calib c;
  bool ok = false;
  if (g_prefs.begin("niucal", true)) {
    ok = g_prefs.getBytes("cal", &c, sizeof(c)) == sizeof(c) && CalibValid(c);
    g_prefs.end();
  }
  g_cal = ok ? c : Calib();
  RefreshLimits();
}

bool CalibZeroSigns() { return g_cal.zero_set && SignsComplete(g_cal); }

// ---- servo bus --------------------------------------------------------------------------------------------------------

// Voltage, temperature, PWM, profile velocity, profile position, velocity, position, current: 0x40..0x4D in one read.
constexpr uint8_t kReadLen = 14;

bool ReadServo(int j) {
  uint8_t r[kReadLen];
  ServoState& s = g_sv[j];
  if (!g_bus.Read(kServoIds[j], em3::kRegPresentVoltage, r, kReadLen)) {
    s.ok = false;
    ++s.missed;
    return false;
  }
  s.ok = true;
  s.volt = r[0];
  s.temp = r[1];
  s.pwm = static_cast<int16_t>(em3::GetU16(r + 2));
  s.speed = static_cast<int16_t>(em3::GetU16(r + 8));
  s.pos = em3::GetU16(r + 10);
  s.current = static_cast<int16_t>(em3::GetU16(r + 12));
  return true;
}

void SetReturnDelay(uint8_t id) {
  uint8_t d = 0;
  if (!g_bus.ReadU8(id, em3::kRegReturnDelay, &d) || d == em3::kReturnDelay) return;
  g_bus.WriteU8(id, em3::kRegReturnDelay, em3::kReturnDelay);
  if (!(g_bus.ReadU8(id, em3::kRegReturnDelay, &d) && d == em3::kReturnDelay)) {
    g_bus.WriteU8(id, em3::kRegReturnDelay, em3::kReturnDelayFactory);  // back to what answers
  }
}

void TorqueOffAll() {
  g_bus.BroadcastTorque(false);
  for (int j = 0; j < kJoints; ++j) g_bus.SetTorque(kServoIds[j], false);
  g_torqued = 0;
  digitalWrite(kStatusLedPin, LOW);
}

// Gains (RAM only: the flash switch is made 0 first), mode 1, then the first goal at `counts`, which switches the torque on.
bool ArmServo(int j, uint16_t counts, char* why, size_t n) {
  const uint8_t id = kServoIds[j];
  uint8_t st[em3::kSettingsLen];
  if (!g_bus.Read(id, em3::kRegCwDeadband, st, sizeof(st))) {
    snprintf(why, n, "%s (ID %u): settings not read", kJointNames[j], id);
    return false;
  }
  if (st[em3::kRegFlashSwitch - em3::kRegCwDeadband] != 0 && !g_bus.WriteU8(id, em3::kRegFlashSwitch, 0)) {
    snprintf(why, n, "%s: flash switch not cleared", kJointNames[j]);
    return false;
  }
  if (st[em3::kRegControlMode - em3::kRegCwDeadband] != em3::kModeVelocityPosition &&
      !g_bus.WriteU8(id, em3::kRegControlMode, em3::kModeVelocityPosition)) {
    snprintf(why, n, "%s: control mode not set", kJointNames[j]);
    return false;
  }
  em3::Gains g;
  em3::ParseGainBlock(st, &g);
  g.p = kGainP;
  g.d = kGainD;
  uint8_t blk[em3::kGainBlockLen], back[em3::kGainBlockLen];
  em3::EncodeGainBlock(g, blk);
  g_bus.Write(id, em3::kRegCwDeadband, blk, sizeof(blk));
  if (!g_bus.Read(id, em3::kRegCwDeadband, back, sizeof(back)) || memcmp(blk, back, sizeof(blk)) != 0) {
    snprintf(why, n, "%s: gains P %u D %u not taken", kJointNames[j], kGainP, kGainD);
    return false;
  }
  if (!g_bus.WriteArmGoal(id, counts, kGoalAcc, kGoalDec)) {
    snprintf(why, n, "%s: first goal not acknowledged", kJointNames[j]);
    return false;
  }
  uint8_t torque = 0;
  if (!g_bus.ReadU8(id, em3::kRegTorqueSwitch, &torque) || torque != 1) {
    snprintf(why, n, "%s: torque did not switch on", kJointNames[j]);
    return false;
  }
  g_torqued |= static_cast<uint8_t>(1u << j);
  g_goal[j] = counts;
  return true;
}

// Switches on the servos in `mask` that are off, each at its measured position.
bool ArmMask(uint8_t mask, char* why, size_t n) {
  for (int j = 0; j < kJoints; ++j) {
    if (!((mask >> j) & 1u) || ((g_torqued >> j) & 1u)) continue;
    if (!g_sv[j].ok) {
      snprintf(why, n, "%s not read", kJointNames[j]);
      return false;
    }
    if (!ArmServo(j, g_sv[j].pos, why, n)) return false;
  }
  digitalWrite(kStatusLedPin, HIGH);
  return true;
}

// ---- IMU --------------------------------------------------------------------------------------------------------------

bool StartImu() {
  g_imu_present = g_imu.Begin(kImuSckPin, kImuMisoPin, kImuMosiPin, kImuCsPin, kImuSpiHz);
  g_filter_ready = false;
  if (!g_imu_present) return false;
  const uint32_t t0 = millis();  // the gyro's ~200 ms power-up transient stays out of the filter and the bias
  Lsm6dsv16x::Sample s{};
  while (millis() - t0 < 200) {
    if (g_imu.DataReady()) g_imu.Read(&s);
  }
  if (!g_bias.calibrated()) g_bias.Start();
  return true;
}

// Raw samples for a pose capture (calibration), fed by PollImu.
struct PoseCapture {
  bool active = false;
  int n = 0;
  float acc[3] = {};
  float lo[3] = {}, hi[3] = {};
} g_pose;

void PollImu() {
  if (!g_imu_present || !g_imu.DataReady()) return;
  Lsm6dsv16x::Sample s{};
  g_imu.Read(&s);
  const uint32_t now = micros();
  if (g_bias.active() && g_modes.mode() != Mode::kRun && g_bias.Feed(s.gyro_rad_s)) {
    const float* b = g_bias.bias();
    EVENT("imu bias found: %.2f %.2f %.2f deg/s", b[0] * 57.2958f, b[1] * 57.2958f, b[2] * 57.2958f);
  }
  const float* bias = g_bias.bias();
  for (int k = 0; k < 3; ++k) {
    g_gyro_chip[k] = s.gyro_rad_s[k] - bias[k];
    g_acc_chip[k] = s.accel_g[k];
  }
  if (g_pose.active && g_pose.n < kImuPoseSamples) {
    for (int k = 0; k < 3; ++k) {
      g_pose.acc[k] += s.accel_g[k];
      if (g_pose.n == 0 || s.gyro_rad_s[k] < g_pose.lo[k]) g_pose.lo[k] = s.gyro_rad_s[k];
      if (g_pose.n == 0 || s.gyro_rad_s[k] > g_pose.hi[k]) g_pose.hi[k] = s.gyro_rad_s[k];
    }
    ++g_pose.n;
  }
  if (!g_filter_ready) {
    g_filter.InitFromAccel(s.accel_g);
    g_filter_ready = true;
  } else {
    float dt = static_cast<float>(now - g_imu_last_us) * 1e-6f;
    if (dt > 0.02f) dt = 0.02f;
    g_filter.Update(g_gyro_chip, s.accel_g, dt);
  }
  g_imu_last_us = now;
}

bool ImuFresh() { return g_imu_present && g_filter_ready && micros() - g_imu_last_us <= kImuStaleUs; }

void UpdateAttitude() {
  float g_chip[3];
  GravityFromQuat(g_filter.quaternion(), g_chip);
  if (g_cal.mount_set) {
    Rotate(g_cal.mount, g_gyro_chip, g_gyro_body);
    Rotate(g_cal.mount, g_chip, g_grav_body);
  } else {
    for (int k = 0; k < 3; ++k) {
      g_gyro_body[k] = g_gyro_chip[k];
      g_grav_body[k] = g_chip[k];
    }
  }
  Normalize3(g_grav_body);
  RollPitchTilt(g_grav_body, &g_roll, &g_pitch, &g_tilt);
  // Without a waist reading the mid body is the cross (MidBodyTiltDeg at 0).
  const bool waist = g_q_valid && g_sv[kWaistPitch].ok;
  g_mid_tilt = MidBodyTiltDeg(g_grav_body, waist ? g_q[kWaistPitch] : 0.0f);
}

// ---- run log ----------------------------------------------------------------------------------------------------------

// True when this run (or kick) is being recorded from now on.
bool RecStart(uint8_t source) {
  if (g_log.recording()) return true;
  if (!g_log.ok() || g_log.saving()) return false;
  const uint32_t ids[3] = {pol::kId, 0, 0};
  if (!g_log.Start(1, source, millis(), ids)) {
    EVENT("run log not ready (%s): this run is not recorded", g_log.full() ? "full: run `logs` to download or delete" : "preparing");
    return false;
  }
  g_record_t0_us = micros();
  MetaFrame m;
  m.policy_id = pol::kId;
  m.boot_id = g_boot_id;
  m.uptime_ms = millis();
  for (int j = 0; j < kJoints; ++j) {
    m.zero[j] = g_cal.zero[j];
    m.sign[j] = g_cal.sign[j];
    m.lim[j] = pol::kLim[j];
  }
  memcpy(m.mount, g_cal.mount, sizeof(m.mount));
  m.counts_per_rad = kCountsPerRad;
  m.gain_p = kGainP;
  m.gain_d = kGainD;
  m.period_us = kPeriodUs;
  strncpy(m.build, g_build, sizeof(m.build) - 1);
  g_log.Append(reinterpret_cast<const uint8_t*>(&m), sizeof(m));
  EVENT("recording run log");
  return true;
}

void RecFinish() {
  if (g_log.recording()) {
    g_log.Finish();
    g_rec_manual = false;
    g_rec_after_run_until_ms = 0;
  }
}

void RecFrame(uint32_t start_us, uint32_t period_us, uint32_t work_us, uint32_t bus_us, uint32_t infer_us) {
  if (!g_log.recording()) return;
  CycleFrame f;
  auto sat = [](uint32_t v) { return static_cast<uint16_t>(v > 65535 ? 65535 : v); };
  f.mode = static_cast<uint8_t>(g_modes.mode());
  f.read_ok = g_present;
  f.t_us = start_us - g_record_t0_us;
  f.period_us = sat(period_us);
  f.work_us = sat(work_us);
  f.bus_us = sat(bus_us);
  f.infer_us = sat(infer_us);
  memcpy(f.obs, g_obs, sizeof(f.obs));
  memcpy(f.act, g_act, sizeof(f.act));
  memcpy(f.target, g_target, sizeof(f.target));
  memcpy(f.cmd, g_cmd_now, sizeof(f.cmd));
  f.phase = g_phase_used;
  if (g_modes.mode() == Mode::kKick) {
    // Kick frames (mode 8): obs[0..8] = the nine kick parameters, phase = KickPhase number, act[0] = time in the kick
    // (or in its stop) in s. The policy does not run, so nothing else in obs / act means anything there.
    memset(f.obs, 0, sizeof(f.obs));
    memset(f.act, 0, sizeof(f.act));
    memcpy(f.obs, g_modes.kick_params(), kKickParams * sizeof(float));
    f.phase = static_cast<float>(g_modes.kick_phase());
    f.act[0] = g_modes.kick_time();
  }
  for (int j = 0; j < kJoints; ++j) {
    f.pos[j] = g_sv[j].ok ? g_sv[j].pos : 0xFFFF;
    f.goal[j] = ((g_torqued >> j) & 1u) ? g_goal[j] : 0;
    f.current_ma[j] = g_sv[j].current;
    f.pwm[j] = g_sv[j].pwm;
    f.speed[j] = g_sv[j].speed;
    f.volt_dv[j] = g_sv[j].volt;
    f.temp_c[j] = g_sv[j].temp;
  }
  memcpy(f.gyro_chip, g_gyro_chip, sizeof(f.gyro_chip));
  memcpy(f.acc_chip, g_acc_chip, sizeof(f.acc_chip));
  f.vbat_v = g_vbat;
  g_log.Append(reinterpret_cast<const uint8_t*>(&f), sizeof(f));
}

// ---- faults -----------------------------------------------------------------------------------------------------------

// Reports a sweep that just ended (Step returned false or Abort): one event line, kept for `sweep last`.
void SweepReportOut() {
  const SweepReport& s = g_sweep.report();
  snprintf(g_sweep_last, sizeof(g_sweep_last),
           "joint=%s reason=%s pos_min=%d pos_max=%d span_deg=%.1f max_lag_deg=%.1f peak_ma=%.0f min_volt=%.1f "
           "seconds=%.1f phase=%s goal=%d start=%d lo=%d hi=%d speed=%.0f max_ma=%.0f",
           s.joint >= 0 ? kJointNames[s.joint] : "?", SweepEndName(s.end), s.have_pos ? s.min_pos : -1,
           s.have_pos ? s.max_pos : -1, s.have_pos ? (s.max_pos - s.min_pos) * 0.1f : 0.0f, s.max_lag_deg, s.peak_ma,
           s.min_volt, s.seconds, s.phase_at_end, s.goal_at_end, s.start, s.lo, s.hi, s.deg_per_s, s.max_ma);
  EVENT("sweep end %s", g_sweep_last);
}

// Ends a running sweep for `why` (torque handling is the caller's).
void SweepAbort(SweepEnd why) {
  if (!g_sweep.active()) return;
  g_sweep.Abort(why);
  SweepReportOut();
}

void Trip(Fault f, int joint) {
  SweepAbort(SweepEnd::kFault);
  TorqueOffAll();
  g_modes.Trip(f, joint);
  g_cmd.Clear();
  EVENT("FAULT %s%s%s: torque off (send `off` to clear)", FaultName(f), joint >= 0 ? " " : "",
        joint >= 0 ? kJointNames[joint] : "");
}

void GoOff(Reply* r) {
  SweepAbort(SweepEnd::kOff);
  TorqueOffAll();
  g_modes.Off();
  g_cmd.Clear();
  if (r) r->Add("torque off");
}

// ---- the 50 Hz cycle --------------------------------------------------------------------------------------------------

void Cycle() {
  const uint32_t start = micros();
  const uint32_t period = g_last_start_us ? start - g_last_start_us : 0;
  g_last_start_us = start;

  // six status reads
  g_bus.WaitQuiet();
  const uint32_t bus0 = micros();
  uint8_t present = 0;
  float vmin = 0.0f;
  for (int j = 0; j < kJoints; ++j) {
    if (ReadServo(j)) {
      present |= static_cast<uint8_t>(1u << j);
      const float v = g_sv[j].volt * 0.1f;
      if (vmin == 0.0f || v < vmin) vmin = v;
    }
  }
  const uint32_t bus_us = micros() - bus0;
  g_present = present;
  g_min_volt = vmin;
  if (CalibZeroSigns()) {
    for (int j = 0; j < kJoints; ++j) {
      if (g_sv[j].ok) g_q[j] = CountsToRad(g_cal, j, g_sv[j].pos);
    }
    g_q_valid = true;
  }
  UpdateAttitude();

  // bench sweep: its own checks first (lag, current, missed reads, voltage); it ends with the torque off
  int sweep_goal = -1;
  if (g_modes.mode() == Mode::kSweep && !g_sweep.active()) {  // cannot happen; never leave a servo held without one
    TorqueOffAll();
    g_modes.Off();
  } else if (g_modes.mode() == Mode::kSweep) {
    const int j = g_sweep.joint();
    const float dt_sw = period ? (period > 50000 ? 0.05f : period * 1e-6f) : kPeriodUs * 1e-6f;
    if (g_sweep.Step(dt_sw, g_sv[j].ok, g_sv[j].pos, static_cast<float>(g_sv[j].current), vmin, &sweep_goal)) {
      if (millis() - g_sweep_progress_ms >= kSweepProgressMs) {
        g_sweep_progress_ms = millis();
        UsbLine("~ sweep joint=%s phase=%s goal=%d pos=%d lag_deg=%.1f ma=%d volt=%.1f t=%.2f", kJointNames[j],
                g_sweep.phase_name(), sweep_goal, g_sv[j].ok ? g_sv[j].pos : -1, g_sweep.lag_deg(),
                static_cast<int>(g_sv[j].current), vmin, g_sweep.report().seconds);
      }
    } else {
      TorqueOffAll();
      g_modes.Off();
      SweepReportOut();
      sweep_goal = -1;
    }
  }

  // safety
  Sense s;
  for (int j = 0; j < kJoints; ++j) s.read_ok[j] = g_sv[j].ok;
  s.min_volt_v = vmin;
  s.tilt_deg = g_tilt;
  s.mid_tilt_deg = g_mid_tilt;
  s.standing_up = g_modes.mode() == Mode::kStandRamp;
  s.tilt_valid = g_cal.mount_set != 0;
  s.imu_fresh = ImuFresh();
  s.period_us = period;
  int fj = -1;
  const Fault f = g_mon.Check(s, g_modes.torque_on(), g_modes.torque_mask(), &fj);
  if (f != Fault::kNone) Trip(f, fj);

  // a run the phone page started: back to the stand when its commands stopped (phone locked, page gone, WiFi down)
  if (g_modes.mode() != Mode::kRun) {
    g_lease.Clear();
  } else if (g_lease.Expired(millis())) {
    g_lease.Clear();
    g_modes.Stop();
    g_cmd.Clear();
    if (g_log.recording() && !g_rec_manual) g_rec_after_run_until_ms = millis() + 2000;
    EVENT("run lease: no command for %lu ms: stop (back to the stand)", static_cast<unsigned long>(kRunLeaseMs));
  }

  // command, policy
  g_cmd.Get(millis(), g_cmd_now);
  uint32_t infer_us = 0;
  float ptarget[kJoints];
  const float* pt = nullptr;
  if (g_modes.policy_active()) {
    const uint32_t t0 = micros();
    g_phase_used = static_cast<float>(g_runner.phase());
    g_runner.Step(g_gyro_body, g_grav_body, g_cmd_now, g_q, g_obs, g_act, ptarget);
    infer_us = micros() - t0;
    pt = ptarget;
  } else {
    for (float& a : g_act) a = 0.0f;
  }

  // targets, goals
  float dt = period ? period * 1e-6f : kPeriodUs * 1e-6f;
  if (dt > 0.05f) dt = 0.05f;
  const bool finite = g_modes.Targets(dt, pt, g_target);
  if (!finite) Trip(Fault::kBadValue, -1);
  const uint8_t mask = g_modes.torque_mask() & g_torqued;
  if (mask != 0) {
    uint8_t ids[kJoints];
    uint16_t counts[kJoints];
    uint8_t n = 0;
    for (int j = 0; j < kJoints; ++j) {
      if (!((mask >> j) & 1u)) continue;
      if (g_modes.mode() == Mode::kSweep) {
        if (sweep_goal < 0) continue;
        g_goal[j] = static_cast<uint16_t>(sweep_goal);
      } else {
        g_goal[j] = RadToCounts(g_cal, j, g_target[j]);
      }
      ids[n] = kServoIds[j];
      counts[n] = g_goal[j];
      ++n;
    }
    while (micros() - start < g_goal_offset_us) PollImu();  // README: reading -> goal 10-30 ms in training
    if (n > 0) g_bus.SyncWriteGoalPositions(ids, counts, n);
  }
  const uint32_t work = micros() - start;

  // log, stats
  RecFrame(start, period, work, bus_us, infer_us);
  Timing& t = g_tm;
  t.last_period = period;
  t.last_work = work;
  t.last_bus = bus_us;
  t.last_infer = infer_us;
  if (period) {
    if (t.cycles == 0 || period < t.period_min) t.period_min = period;
    if (period > t.period_max) t.period_max = period;
    t.period_sum += period;
    ++t.cycles;
    if (period > 25000) ++t.over_25ms;
  }
  if (work > t.work_max) t.work_max = work;
  if (bus_us > t.bus_max) t.bus_max = bus_us;
  if (infer_us > t.infer_max) t.infer_max = infer_us;

  // OTA image on trial: valid after 5 s with the IMU up, else back to the previous image after 60 s
  if (g_ota_pending_verify) {
    g_healthy_cycles = ImuFresh() ? g_healthy_cycles + 1 : 0;
    if (g_healthy_cycles >= 250) {
      g_ota_pending_verify = false;
      EVENT("ota: new image marked valid (%s)", esp_ota_mark_app_valid_cancel_rollback() == ESP_OK ? "ok" : "FAILED");
    } else if (millis() > 60000 && !g_modes.torque_on()) {
      EVENT("ota: not healthy in 60 s: rolling back");
      delay(50);
      esp_ota_mark_app_invalid_rollback_and_reboot();
    }
  }
}

// ---- status -----------------------------------------------------------------------------------------------------------

void QDeg(char* out, size_t n) {
  size_t k = 0;
  for (int j = 0; j < kJoints; ++j) {
    const int w = (g_q_valid && g_sv[j].ok) ? snprintf(out + k, n - k, "%s%.1f", j ? "," : "", g_q[j] * 57.2958f)
                                            : snprintf(out + k, n - k, "%snull", j ? "," : "");
    if (w > 0 && k + w < n) k += w;
  }
}

// [[lo,hi],...] in degrees (policy path, or travel), or null without zero and signs.
void LimitsJson(char* out, size_t n, bool travel) {
  if (!g_lim.have) {
    snprintf(out, n, "null");
    return;
  }
  size_t k = 0;
  for (int j = 0; j < kJoints; ++j) {
    const float lo = travel ? g_lim.travel_lo[j] : g_lim.lo[j], hi = travel ? g_lim.travel_hi[j] : g_lim.hi[j];
    const int w = snprintf(out + k, n - k, "%s[%.1f,%.1f]", j ? "," : "[", lo * 57.2958f, hi * 57.2958f);
    if (w > 0 && k + w < n) k += w;
  }
  if (k + 1 < n) {
    out[k++] = ']';
    out[k] = '\0';
  }
}

void RenderStatusJson() {
  char q[96], pos[64], desc[64], missing[64], lim[96], trav[96];
  QDeg(q, sizeof(q));
  LimitsJson(lim, sizeof(lim), false);
  LimitsJson(trav, sizeof(trav), true);
  size_t k = 0;
  for (int j = 0; j < kJoints; ++j) {
    const int w = snprintf(pos + k, sizeof(pos) - k, "%s%u", j ? "," : "", g_sv[j].ok ? g_sv[j].pos : 0);
    if (w > 0 && k + w < sizeof(pos)) k += w;
  }
  NetDescribe(desc, sizeof(desc));
  CalibComplete(g_cal, missing, sizeof(missing));
  const double mean = g_tm.cycles ? static_cast<double>(g_tm.period_sum) / g_tm.cycles : 0.0;
  static char json[sizeof(g_status_json)];
  snprintf(json, sizeof(json),
           "{\"robot\":\"niuniu\",\"boot_id\":\"%08lx\",\"build\":\"%s\",\"net\":\"%s\",\"uptime_ms\":%lu,"
           "\"mode\":\"%s\",\"fault\":\"%s\",\"fault_joint\":%d,\"torque_on\":%s,"
           "\"calib_missing\":\"%s\",\"limits\":{\"ok\":%s,\"deg\":%s,\"travel_deg\":%s},"
           "\"sweep\":{\"active\":%s,\"joint\":\"%s\",\"phase\":\"%s\",\"goal\":%d},\"servos\":{\"present\":%u,\"volt_min\":%.1f,\"pos\":[%s],\"q_deg\":[%s]},"
           "\"imu\":{\"ok\":%s,\"bias\":%s,\"roll_deg\":%.1f,\"pitch_deg\":%.1f,\"tilt_deg\":%.1f,\"mid_tilt_deg\":%.1f},"
           "\"cmd\":[%.3f,%.3f],\"lease\":%s,\"ramp_s\":%.1f,"
           "\"kick\":{\"phase\":\"%s\",\"t\":%.2f,\"T\":%.2f,\"p\":[%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f]},\"policy\":{\"id\":\"%s\",\"name\":\"%s\",\"imu_body\":\"%s\",\"ram\":%s,\"bench_us\":%lu},"
           "\"timing\":{\"goal_offset_us\":%lu,\"cycles\":%lu,\"period_mean_us\":%.0f,\"period_min_us\":%lu,\"period_max_us\":%lu,"
           "\"over_25ms\":%lu,\"work_max_us\":%lu,\"bus_max_us\":%lu,\"infer_max_us\":%lu},"
           "\"log\":{\"ok\":%s,\"recording\":%s,\"saving\":%s,\"full\":%s,\"records\":%u,\"last_seq\":%lu},"
           "\"ota\":{\"active\":%s,\"pending_verify\":%s},"
           "\"hw\":{\"board\":\"%s\",\"vbat\":%.2f,\"usb_dropped\":%lu}}",
           static_cast<unsigned long>(g_boot_id), g_build, desc, static_cast<unsigned long>(millis()),
           ModeName(g_modes.mode()), FaultName(g_modes.fault()), g_modes.fault_joint(), g_modes.torque_on() ? "true" : "false",
           missing, g_lim.ok ? "true" : "false", lim, trav, g_sweep.active() ? "true" : "false",
           g_sweep.active() ? kJointNames[g_sweep.joint()] : "", g_sweep.active() ? g_sweep.phase_name() : "",
           g_sweep.active() ? g_sweep.goal() : -1, g_present, g_min_volt, pos, q, ImuFresh() ? "true" : "false", g_bias.calibrated() ? "true" : "false",
           g_roll, g_pitch, g_tilt, g_mid_tilt, g_cmd_now[0], g_cmd_now[1], g_lease.on() ? "true" : "false",
           g_modes.ramp_seconds(), KickPhaseName(g_modes.kick_phase()), g_modes.kick_time(), KickDuration(g_kick_p),
           g_kick_p[0], g_kick_p[1], g_kick_p[2], g_kick_p[3], g_kick_p[4], g_kick_p[5], g_kick_p[6], g_kick_p[7], g_kick_p[8],
           pol::kIdHex, pol::kName, pol::kImuBody,
           g_net_in_ram ? "true" : "false", static_cast<unsigned long>(g_infer_bench_us),
           static_cast<unsigned long>(g_goal_offset_us), static_cast<unsigned long>(g_tm.cycles), mean,
           static_cast<unsigned long>(g_tm.period_min),
           static_cast<unsigned long>(g_tm.period_max), static_cast<unsigned long>(g_tm.over_25ms),
           static_cast<unsigned long>(g_tm.work_max), static_cast<unsigned long>(g_tm.bus_max),
           static_cast<unsigned long>(g_tm.infer_max), g_log.ok() ? "true" : "false",
           g_log.recording() ? "true" : "false", g_log.saving() ? "true" : "false", g_log.full() ? "true" : "false",
           static_cast<unsigned>(g_log.record_count()), static_cast<unsigned long>(g_log.last_saved_seq()),
           g_ota_active ? "true" : "false", g_ota_pending_verify ? "true" : "false", kBoardName, g_vbat,
           static_cast<unsigned long>(g_usb_dropped));
  portENTER_CRITICAL(&g_status_mux);
  memcpy(g_status_json, json, sizeof(json));
  portEXIT_CRITICAL(&g_status_mux);
}

void StatusLine(Reply* r) {
  char q[96], missing[64], desc[64], lim[160];
  QDeg(q, sizeof(q));
  LimitsText(lim, sizeof(lim), false);
  CalibComplete(g_cal, missing, sizeof(missing));
  NetDescribe(desc, sizeof(desc));
  const double mean = g_tm.cycles ? static_cast<double>(g_tm.period_sum) / g_tm.cycles : 0.0;
  r->Add("mode=%s fault=%s%s%s torque=%s present=0x%02X q_deg=[%s] volt_min=%.1f vbat=%.2f imu=%s bias=%s roll=%.1f "
         "pitch=%.1f tilt=%.1f mid_tilt=%.1f cmd=%.3f,%.3f calib_missing='%s' limits_deg='%s'%s policy=%s:%s imu_body=%s period_mean_us=%.0f "
         "period_max_us=%lu work_max_us=%lu bus_max_us=%lu infer_max_us=%lu infer_bench_us=%lu goal_offset_ms=%lu log=%s%s%s records=%u wifi='%s'",
         ModeName(g_modes.mode()), FaultName(g_modes.fault()), g_modes.fault_joint() >= 0 ? "@" : "",
         g_modes.fault_joint() >= 0 ? kJointNames[g_modes.fault_joint()] : "", g_modes.torque_on() ? "on" : "off",
         g_present, q, g_min_volt, g_vbat, ImuFresh() ? "ok" : "MISSING", g_bias.calibrated() ? "ok" : "searching",
         g_roll, g_pitch, g_tilt, g_mid_tilt, g_cmd_now[0], g_cmd_now[1], missing, lim,
         g_lim.have && !g_lim.ok ? " limits=TOO_SMALL" : "", pol::kIdHex, pol::kName, pol::kImuBody, mean,
         static_cast<unsigned long>(g_tm.period_max), static_cast<unsigned long>(g_tm.work_max),
         static_cast<unsigned long>(g_tm.bus_max), static_cast<unsigned long>(g_tm.infer_max),
         static_cast<unsigned long>(g_infer_bench_us), static_cast<unsigned long>(g_goal_offset_us / 1000),
         g_log.ok() ? "ok" : "none", g_log.recording() ? ",recording" : "",
         g_log.full() ? ",FULL" : "", static_cast<unsigned>(g_log.record_count()), desc);
}

Readiness Ready() {
  Readiness r;
  char missing[64];
  r.calib = CalibComplete(g_cal, missing, sizeof(missing));
  r.limits_ok = g_lim.ok;
  r.all_present = g_present == (1u << kJoints) - 1u;
  r.imu_ok = ImuFresh();
  r.bias_ok = g_bias.calibrated();
  r.policy_on_base = pol::kImuOnBase;
  r.tilt_deg = g_cal.mount_set ? g_tilt : 180.0f;
  r.stand_tilt_deg = g_cal.mount_set ? g_mid_tilt : 180.0f;
  r.joints_in_range = g_q_valid && r.all_present && g_modes.InRange(g_q, kBeyondLimitRad);
  r.min_volt_v = g_min_volt;
  return r;
}

// ---- synchronous helpers for calibration (torque off: blocking the loop is harmless) ----------------------------------

// Reads all six `rounds` times, 20 ms apart. samples[j][k]; returns the mask that answered every time.
uint8_t SampleCounts(uint16_t samples[kJoints][kZeroSamples], int rounds) {
  uint8_t all = (1u << kJoints) - 1u;
  for (int k = 0; k < rounds; ++k) {
    const uint32_t t0 = millis();
    g_bus.WaitQuiet();
    for (int j = 0; j < kJoints; ++j) {
      if (ReadServo(j)) samples[j][k] = g_sv[j].pos;
      else all &= static_cast<uint8_t>(~(1u << j));
    }
    FeedWdt();
    while (millis() - t0 < 20) PollImu();
  }
  return all;
}

bool CapturePose(float acc[3], char* why, size_t n) {
  if (!ImuFresh()) {
    snprintf(why, n, "IMU not running");
    return false;
  }
  g_pose = PoseCapture();
  g_pose.active = true;
  const uint32_t t0 = millis();
  while (g_pose.n < kImuPoseSamples && millis() - t0 < 2000) {
    PollImu();
    FeedWdt();
  }
  g_pose.active = false;
  if (g_pose.n < kImuPoseSamples) {
    snprintf(why, n, "only %d IMU samples in 2 s", g_pose.n);
    return false;
  }
  float spread = 0.0f;
  for (int k = 0; k < 3; ++k) {
    acc[k] = g_pose.acc[k] / g_pose.n;
    spread = fmaxf(spread, g_pose.hi[k] - g_pose.lo[k]);
  }
  if (spread > kImuPoseMaxGyroSpread) {
    snprintf(why, n, "moved during the capture (gyro spread %.1f deg/s > %.1f): hold still", spread * 57.2958f,
             kImuPoseMaxGyroSpread * 57.2958f);
    return false;
  }
  const float g = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
  if (fabsf(g - 1.0f) > kImuPoseMaxAccelDev) {
    snprintf(why, n, "accel %.3f g, not ~1 g: hold still", g);
    return false;
  }
  return true;
}

// ---- commands ---------------------------------------------------------------------------------------------------------

void CmdScan(Reply* r) {
  r->Add("ids:");
  int found = 0;
  for (int id = 0; id <= 253; ++id) {
    if (id % 16 == 0) FeedWdt();
    if (!g_bus.Ping(static_cast<uint8_t>(id))) continue;
    uint16_t model = 0;
    const bool m = g_bus.ReadWord(static_cast<uint8_t>(id), em3::kRegModelNumber, &model);
    r->Add(" %d(model %s%u)", id, m ? "" : "?", m ? model : 0);
    ++found;
  }
  if (found == 0) r->Add(" none");
  r->Add(" count=%d", found);
}

void CmdSetId(int new_id, Reply* r) {
  if (new_id < kIdMin || new_id > kIdMax) return r->Err(400, "ID %d refused: NiuNiu uses %u-%u", new_id, kIdMin, kIdMax);
  int only = -1, count = 0;
  for (int id = 0; id <= 253; ++id) {
    if (id % 16 == 0) FeedWdt();
    if (g_bus.Ping(static_cast<uint8_t>(id))) {
      only = id;
      ++count;
    }
  }
  if (count != 1) return r->Err(400, "%d servos answer (need exactly one: plug in one servo cable only)", count);
  if (only == new_id) {
    r->Add("servo already has ID %d", new_id);
    return;
  }
  const uint8_t old_id = static_cast<uint8_t>(only), nid = static_cast<uint8_t>(new_id);
  // EEPROM area: FLASH_SWITCH 1 -> write ID -> FLASH_SWITCH 0 on the new ID. The EM3
  // answers the ID write from neither ID, so success is judged by pinging the new one.
  uint8_t sw = 0;
  if (!g_bus.WriteU8(old_id, em3::kRegFlashSwitch, 1) || !g_bus.ReadU8(old_id, em3::kRegFlashSwitch, &sw) || sw != 1) {
    return r->Err(400, "ID %u: flash switch not set", old_id);
  }
  bool moved = false;
  for (int attempt = 0; attempt < 5 && !moved; ++attempt) {
    g_bus.WriteU8(old_id, 0x07, nid);  // REG_ID; unanswered
    const uint32_t t0 = millis();
    while (millis() - t0 < 300 && !moved) {
      moved = g_bus.Ping(nid);
      FeedWdt();
    }
  }
  if (!moved) {
    g_bus.WriteU8(old_id, em3::kRegFlashSwitch, 0);
    return r->Err(400, "servo did not answer as ID %d after the write (still %u?)", new_id, old_id);
  }
  const bool relocked = g_bus.WriteU8(nid, em3::kRegFlashSwitch, 0) && g_bus.ReadU8(nid, em3::kRegFlashSwitch, &sw) && sw == 0;
  uint8_t idreg = 0;
  bool id_ok = false;
  for (int k = 0; k < 3 && !id_ok; ++k) id_ok = g_bus.ReadU8(nid, 0x07, &idreg) && idreg == nid;
  const bool old_gone = !g_bus.Ping(old_id);
  if (!relocked || !id_ok || !old_gone) {
    return r->Err(400, "ID %u -> %d written but checks failed: relocked %d, ID reads %u, old ID silent %d", old_id, new_id,
                  relocked, idreg, old_gone);
  }
  SetReturnDelay(nid);
  g_bus.SetTorque(nid, false);
  r->Add("ID %u -> %d done (%s); kept over power cycles (flash switch 1 during the write, 0 again)", old_id, new_id,
         kJointNames[new_id - kIdMin]);
}

// sweep <joint> [lo hi] [deg_per_s] [max_ma]: raw counts, no calibration needed (niu_sweep.h).
void CmdSweep(char* w[6], int n, Reply* r) {
  if (g_ota_active) return r->Err(409, "OTA in progress");
  if (g_modes.mode() == Mode::kFault) return r->Err(409, "fault latched: send off first");
  if (g_modes.mode() != Mode::kOff) return r->Err(409, "torque on: send off first");
  const int j = JointIndex(n > 1 ? w[1] : nullptr);
  if (j < 0) return r->Err(400, "sweep <joint> [lo hi] [deg_per_s] [max_ma]; joint: waist_yaw waist_pitch FL FR RL RR");
  if (n == 3) return r->Err(400, "give both lo and hi (counts), or neither");
  const int lo = n > 3 ? atoi(w[2]) : kSweepDefaultLo;
  const int hi = n > 3 ? atoi(w[3]) : kSweepDefaultHi;
  const float speed = n > 4 ? strtof(w[4], nullptr) : kSweepDefaultDegS;
  const float max_ma = n > 5 ? strtof(w[5], nullptr) : kSweepDefaultMaxMa;
  TorqueOffAll();  // every other servo hangs free
  g_bus.WaitQuiet();
  if (!ReadServo(j)) return r->Err(400, "%s (ID %u) does not answer", kJointNames[j], kServoIds[j]);
  const float volt = g_sv[j].volt * 0.1f;
  if (volt < kVoltStartV) return r->Err(400, "battery low (%.1f V < %.1f V)", volt, kVoltStartV);
  const int start = g_sv[j].pos;
  const char* why = g_sweep.Start(j, start, lo, hi, speed, max_ma);
  if (why) return r->Err(400, "%s", why);
  const char* m = g_modes.Sweep(j);
  if (m) {
    g_sweep.Abort(SweepEnd::kArm);
    return r->Err(409, "%s", m);
  }
  char err[96];
  if (!ArmServo(j, static_cast<uint16_t>(start), err, sizeof(err))) {
    TorqueOffAll();
    g_modes.Off();
    g_sweep.Abort(SweepEnd::kArm);
    SweepReportOut();
    return r->Err(400, "%s: torque off", err);
  }
  digitalWrite(kStatusLedPin, HIGH);
  g_mon.Reset();
  g_sweep_progress_ms = 0;
  r->Add("sweeping %s (ID %u): %d -> %d -> %d -> %d counts at %.0f deg/s, about %.0f s, gains P %u D %u; stops on lag > %.0f "
         "deg for %.1f s, |current| > %.0f mA for %.1f s, %d missed reads, < %.1f V for %.1f s, `off` or any command",
         kJointNames[j], kServoIds[j], start, lo, hi, start, speed, Sweep::PlannedSeconds(start, lo, hi, speed), kGainP,
         kGainD, kSweepLagDeg, kSweepLagS, max_ma, kSweepCurrentS, kMissOff, kVoltOffV, kVoltLowCycles * kPeriodUs * 1e-6f);
}

void CmdCalibZero(Reply* r) {
  static uint16_t s[kJoints][kZeroSamples];
  const uint8_t ok = SampleCounts(s, kZeroSamples);
  if (ok != (1u << kJoints) - 1u) return r->Err(400, "not all six servos answered (mask 0x%02X)", ok);
  uint16_t zero[kJoints];
  for (int j = 0; j < kJoints; ++j) {
    int spread = 0;
    if (!ZeroFromSamples(s[j], kZeroSamples, &zero[j], &spread)) {
      return r->Err(400, "%s moved during the capture (%d counts): hold the robot still", kJointNames[j], spread);
    }
    float below = 0.0f, above = 0.0f;
    if (!ZeroLeavesRoom(zero[j], kMinSideRad[j], &below, &above)) {
      return r->Err(400, "%s zero %u leaves %.0f deg toward count %d and %.0f deg toward %d: needs %.0f deg on each side; "
                    "re-seat the horn so that the zero pose is farther from the end of the travel", kJointNames[j], zero[j],
                    below * 57.2958f, kCountMargin, above * 57.2958f, kCountMax - kCountMargin, kMinSideRad[j] * 57.2958f);
    }
  }
  for (int j = 0; j < kJoints; ++j) g_cal.zero[j] = zero[j];
  g_cal.zero_set = 1;
  SaveCalib();
  r->Add("zero saved:");
  for (int j = 0; j < kJoints; ++j) r->Add(" %s=%u", kJointNames[j], zero[j]);
  if (g_lim.have) {
    char lim[160];
    LimitsText(lim, sizeof(lim), false);
    r->Add("; limits_deg %s%s%s", lim, g_lim.ok ? "" : "; ", g_lim.ok ? "" : g_lim_why);
  } else {
    r->Add("; limits once the signs are in");
  }
}

void CmdCalibSign(int j, const char* step, Reply* r) {
  if (j < 0) return r->Err(400, "joint? (waist_yaw waist_pitch FL FR RL RR)");
  if (!g_sv[j].ok && !ReadServo(j)) return r->Err(400, "%s does not answer", kJointNames[j]);
  const uint16_t now = g_sv[j].pos;
  if (!strcmp(step, "begin")) {
    g_sign_joint = j;
    g_sign_start = now;
    r->Add("%s start %u", kJointNames[j], now);
    return;
  }
  if (g_sign_joint != j) return r->Err(400, "send `calib sign %s begin` first", kJointNames[j]);
  const int delta = static_cast<int>(now) - static_cast<int>(g_sign_start);
  if (!strcmp(step, "peek")) {
    r->Add("%s delta %d counts = %.1f deg (servo direction)", kJointNames[j], delta, delta / kCountsPerRad * 57.2958f);
    return;
  }
  if (strcmp(step, "end") != 0) return r->Err(400, "begin | peek | end");
  const int sign = SignFromDelta(delta);
  if (sign == 0) {
    return r->Err(400, "%s turned %.1f deg: need %.0f..%.0f deg", kJointNames[j], fabsf(delta / kCountsPerRad) * 57.2958f,
                  kSignMinRad * 57.2958f, kSignMaxRad * 57.2958f);
  }
  g_cal.sign[j] = static_cast<int8_t>(sign);
  g_sign_joint = -1;
  SaveCalib();
  r->Add("%s sign %+d saved (turned %.1f deg)", kJointNames[j], sign, fabsf(delta / kCountsPerRad) * 57.2958f);
  if (g_cal.zero_set) {
    const float lo = CountsToRad(g_cal, j, sign > 0 ? kCountMargin : kCountMax - kCountMargin);
    const float hi = CountsToRad(g_cal, j, sign > 0 ? kCountMax - kCountMargin : kCountMargin);
    r->Add("; travel %.0f..%+.0f deg", lo * 57.2958f, hi * 57.2958f);
  }
  if (g_lim.have && !g_lim.ok) r->Add("; %s", g_lim_why);
}

void CmdCalibImu(const char* step, Reply* r) {
  char why[120];
  float a[3];
  if (!strcmp(step, "level")) {
    if (!CapturePose(a, why, sizeof(why))) return r->Err(400, "%s", why);
    memcpy(g_imu_level, a, sizeof(a));
    g_have_level = true;
    r->Add("level pose: accel %.3f %.3f %.3f g", a[0], a[1], a[2]);
    return;
  }
  if (strcmp(step, "nose") != 0) return r->Err(400, "level | nose");
  if (!g_have_level) return r->Err(400, "capture the level pose first (`calib imu level`)");
  if (!CapturePose(a, why, sizeof(why))) return r->Err(400, "%s", why);
  float R[9], ang = 0.0f;
  if (!MountFromPoses(g_imu_level, a, R, &ang, why, sizeof(why))) return r->Err(400, "%s", why);
  memcpy(g_cal.mount, R, sizeof(R));
  g_cal.mount_set = 1;
  g_have_level = false;
  SaveCalib();
  float N[9];
  const float off = NearestAxisAligned(R, N);
  UpdateAttitude();
  r->Add("mount saved: poses %.1f deg apart; rows X=(%.3f %.3f %.3f) Y=(%.3f %.3f %.3f) Z=(%.3f %.3f %.3f) chip axes; "
         "%.1f deg from the nearest axis-aligned mount%s; now roll %.1f pitch %.1f",
         ang, R[0], R[1], R[2], R[3], R[4], R[5], R[6], R[7], R[8], off,
         off > kImuAxisWarnDeg ? " (WARNING: large; was the robot level and the tilt a pure nose-down?)" : "", g_roll, g_pitch);
}

void CmdCalibShow(Reply* r) {
  char missing[64];
  const bool complete = CalibComplete(g_cal, missing, sizeof(missing));
  r->Add("complete=%s missing='%s' zero%s:", complete ? "yes" : "no", missing, g_cal.zero_set ? "" : "(unset)");
  for (int j = 0; j < kJoints; ++j) r->Add(" %s=%u/%+d", kJointNames[j], g_cal.zero[j], g_cal.sign[j]);
  const float* R = g_cal.mount;
  r->Add(" mount%s=[%.3f %.3f %.3f; %.3f %.3f %.3f; %.3f %.3f %.3f]", g_cal.mount_set ? "" : "(unset)", R[0], R[1], R[2],
         R[3], R[4], R[5], R[6], R[7], R[8]);
  char lim[160];
  LimitsText(lim, sizeof(lim), false);
  r->Add(" limits_deg=[%s]", lim);
  LimitsText(lim, sizeof(lim), true);
  r->Add(" travel_deg=[%s] limits=%s", lim, g_lim.ok ? "ok" : g_lim_why);
}

// base64 of up to 48 bytes
size_t B64(const uint8_t* d, size_t n, char* out) {
  static const char k[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  size_t o = 0;
  for (size_t i = 0; i < n; i += 3) {
    const uint32_t v = (static_cast<uint32_t>(d[i]) << 16) | (i + 1 < n ? d[i + 1] << 8 : 0) | (i + 2 < n ? d[i + 2] : 0);
    out[o++] = k[(v >> 18) & 63];
    out[o++] = k[(v >> 12) & 63];
    out[o++] = i + 1 < n ? k[(v >> 6) & 63] : '=';
    out[o++] = i + 2 < n ? k[v & 63] : '=';
  }
  return o;
}

void PumpExport() {
  if (!g_export.active) return;
  char line[80];
  while (g_export.offset < g_export.length && Serial.availableForWrite() >= 80) {
    const size_t n = g_export.length - g_export.offset < 48 ? g_export.length - g_export.offset : 48;
    line[0] = '=';
    size_t k = 1 + B64(g_export.data + g_export.offset, n, line + 1);
    line[k++] = '\n';
    Serial.write(reinterpret_cast<const uint8_t*>(line), k);
    g_export.offset += n;
  }
  if (g_export.offset >= g_export.length) {
    g_log.flash()->Unmap(g_export.handle);
    g_log.Unpin();
    g_export.active = false;
    UsbLine("@%s ok end seq=%lu length=%lu crc32=%lu", g_export.tag, static_cast<unsigned long>(g_export.seq),
            static_cast<unsigned long>(g_export.length), static_cast<unsigned long>(g_export.crc));
  }
}

void CmdLog(const char* sub, const char* arg, const char* tag, Source src, Reply* r) {
  if (!g_log.ok()) return r->Err(400, "no run log (partition or PSRAM missing)");
  if (!strcmp(sub, "list")) {
    static MdRunLog::Info list[MdRunLog::kListMax];
    const size_t n = g_log.List(list, MdRunLog::kListMax, true);
    r->Add("runs=%u", static_cast<unsigned>(n));
    for (size_t k = 0; k < n && r->len + 80 < r->n; ++k) {
      r->Add(" %lu:%lu:%lu:%s%s", static_cast<unsigned long>(list[k].seq), static_cast<unsigned long>(list[k].length),
             static_cast<unsigned long>(list[k].crc), list[k].downloaded() ? "d" : "-",
             (list[k].flags & MdRunLog::kTruncated) ? "t" : "");
    }
    return;
  }
  const uint32_t seq = arg ? static_cast<uint32_t>(strtoul(arg, nullptr, 10)) : 0;
  if (!strcmp(sub, "ack")) {
    if (!g_log.MarkDownloaded(seq)) return r->Err(400, "no run %lu", static_cast<unsigned long>(seq));
    r->Add("run %lu marked downloaded", static_cast<unsigned long>(seq));
    return;
  }
  if (!strcmp(sub, "del")) {
    if (!g_log.Delete(seq)) return r->Err(400, "no run %lu", static_cast<unsigned long>(seq));
    r->Add("run %lu deleted", static_cast<unsigned long>(seq));
    return;
  }
  if (!strcmp(sub, "get")) {
    if (src != Source::kUsb) return r->Err(403, "over WiFi use GET /logs/<seq> on port 8080");
    if (g_modes.torque_on() || g_log.recording() || g_export.active) return r->Err(409, "torque on, recording or exporting");
    MdRunLog::Info info;
    if (!g_log.Pin(seq, &info)) return r->Err(400, "no run %lu", static_cast<unsigned long>(seq));
    uint32_t h = 0;
    const uint8_t* d = g_log.flash()->MapRange(info.data_offset(), info.length, &h);
    if (d == nullptr) {
      g_log.Unpin();
      return r->Err(400, "map failed");
    }
    g_export = Export();
    g_export.active = true;
    g_export.seq = seq;
    g_export.length = info.length;
    g_export.crc = info.crc;
    g_export.data = d;
    g_export.handle = h;
    strncpy(g_export.tag, tag, sizeof(g_export.tag) - 1);
    r->Add("begin seq=%lu length=%lu crc32=%lu", static_cast<unsigned long>(seq), static_cast<unsigned long>(info.length),
           static_cast<unsigned long>(info.crc));
    return;
  }
  r->Err(400, "log list | get <seq> | ack <seq> | del <seq>");
}

int HexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

void CmdWifi(const char* sub, const char* key, const char* hex, Reply* r) {
  if (!strcmp(sub, "show")) {
    char s[160], d[64];
    NetSettingsSummary(s, sizeof(s));
    NetDescribe(d, sizeof(d));
    r->Add("settings: %s; now: %s", s, d);
    return;
  }
  if (g_modes.torque_on()) return r->Err(409, "torque on: send off first");
  if (!strcmp(sub, "apply")) {
    NetRequestApply();
    r->Add("restarting WiFi with the stored settings");
    return;
  }
  if (!strcmp(sub, "clear")) {
    r->Add(NetClearSettings() ? "WiFi settings and token erased" : "erase failed");
    return;
  }
  if (strcmp(sub, "set") != 0 || key == nullptr) return r->Err(400, "wifi show | set <ssid|pass|host|appass|mode|token> <hex> | apply | clear");
  uint8_t v[80];
  size_t n = 0;
  const char* h = hex ? hex : "";
  if (strlen(h) % 2 != 0 || strlen(h) / 2 > sizeof(v)) return r->Err(400, "value: even number of hex digits, at most 80 bytes");
  for (; h[2 * n]; ++n) {
    const int a = HexVal(h[2 * n]), b = HexVal(h[2 * n + 1]);
    if (a < 0 || b < 0) return r->Err(400, "value not hex");
    v[n] = static_cast<uint8_t>(a * 16 + b);
  }
  if (!NetSetSetting(key, v, n)) return r->Err(400, "%s refused (token: 32 bytes; appass: 8..64; mode: sta|ap|sta+ap|off)", key);
  r->Add("%s stored (%u bytes)", key, static_cast<unsigned>(n));
}

// Split `line` (modified) into up to 6 words.
int Words(char* line, char* w[6]) {
  int n = 0;
  for (char* p = strtok(line, " \t\r\n"); p != nullptr && n < 6; p = strtok(nullptr, " \t\r\n")) w[n++] = p;
  return n;
}

void KickShow(Reply* r) {
  for (int i = 0; i < kKickParams; ++i) {
    const bool time = i >= kKickParams - 2;
    r->Add("%s%s=%.3f", i ? " " : "", kKickNames[i], g_kick_p[i]);
    if (!time) r->Add("(%.1fdeg)", g_kick_p[i] * 57.2958f);
  }
  r->Add(" duration=%.2fs (rad / s; hip + = foot back; RAM only, defaults at boot; bounds: kick bounds)", KickDuration(g_kick_p));
}

// kick | kick show | kick bounds | kick set <name> <value> | kick reset
void CmdKick(char* w[], int n, Source src, Reply* r) {
  const char* sub = n > 1 ? w[1] : "";
  if (!strcmp(sub, "show")) return KickShow(r);
  if (!strcmp(sub, "bounds")) {
    for (int i = 0; i < kKickParams; ++i) r->Add("%s%s=%.2f..%.2f", i ? " " : "", kKickNames[i], kKickLo[i], kKickHi[i]);
    return;
  }
  if (!strcmp(sub, "set") || !strcmp(sub, "reset")) {
    if (g_modes.mode() == Mode::kKick) return r->Err(409, "kick playing: change the parameters after it");
    if (!strcmp(sub, "reset")) {
      memcpy(g_kick_p, kKickDefault, sizeof(g_kick_p));
      return KickShow(r);
    }
    if (n < 4) return r->Err(400, "kick set <name> <value> (names: yaw pitch FR RL RR windup kick t_shift t_wind; rad, s)");
    const int i = KickParamIndex(w[2]);
    if (i < 0) return r->Err(400, "kick set: no parameter '%s' (yaw pitch FR RL RR windup kick t_shift t_wind)", w[2]);
    char* end = nullptr;
    const float v = strtof(w[3], &end);
    if (end == w[3] || *end != '\0' || !isfinite(v)) return r->Err(400, "kick set: bad number '%s'", w[3]);
    if (v < kKickLo[i] || v > kKickHi[i]) return r->Err(400, "kick set: %s must be within %.2f..%.2f", kKickNames[i], kKickLo[i], kKickHi[i]);
    g_kick_p[i] = v;
    return KickShow(r);
  }
  if (sub[0] != '\0') return r->Err(400, "kick [show | bounds | set <name> <value> | reset]");
  if (g_ota_active) return r->Err(409, "OTA in progress");
  if (g_modes.mode() == Mode::kKick) return r->Err(409, "kick already playing");
  if (g_modes.mode() != Mode::kStand) {
    const char* m = g_modes.Kick(g_kick_p);  // only gives the mode's reason here (it starts from STAND only)
    return r->Err(400, "%s", m ? m : "stand first");
  }
  const char* why = CanKick(Ready());
  if (why) return r->Err(400, "%s", why);
  const char* m = g_modes.Kick(g_kick_p);
  if (m) return r->Err(400, "%s", m);
  g_lease.Clear();
  g_cmd.Clear();
  g_rec_after_run_until_ms = 0;
  const bool rec = RecStart(static_cast<uint8_t>(src));
  r->Add("kick: %.2f s (FL windup %.0f deg, kick %.0f deg); %s", KickDuration(g_kick_p), g_kick_p[5] * 57.2958f,
         g_kick_p[6] * 57.2958f, rec ? "recording" : "NOT recorded (run log not ready: off, then stand again)");
}

void Exec(char* line, Source src, const char* tag, Reply* r) {
  char* w[6] = {};
  const int n = Words(line, w);
  if (n == 0) return r->Err(400, "empty");
  const char* c = w[0];
  // A sweep is a bench move with someone holding the robot: `off` ends it, and so does any other command (which is
  // then not executed: send it again).
  if (g_modes.mode() == Mode::kSweep && strcmp(c, "off") != 0) {
    SweepAbort(SweepEnd::kCommand);
    TorqueOffAll();
    g_modes.Off();
    g_cmd.Clear();
    return r->Err(409, "sweep stopped by '%s': torque off (send the command again)", c);
  }
  const bool off = g_modes.mode() == Mode::kOff || g_modes.mode() == Mode::kFault;
  auto need_off = [&]() {
    if (!off || g_modes.mode() == Mode::kFault) {
      if (!off) r->Err(409, "torque on: send off first");
      else r->Err(409, "fault latched: send off first");
      return false;
    }
    return true;
  };

  if (!strcmp(c, "hello")) {
    r->Add("niuniu build='%s' policy=%s:%s imu_body=%s board=%s tag='%s' boot=%08lx", g_build, pol::kIdHex, pol::kName,
           pol::kImuBody, kBoardName, kImageTag, static_cast<unsigned long>(g_boot_id));
  } else if (!strcmp(c, "status")) {
    StatusLine(r);
  } else if (!strcmp(c, "off")) {
    if (g_modes.torque_on() && g_log.recording()) g_rec_after_run_until_ms = millis() + 500;
    GoOff(r);
  } else if (!strcmp(c, "stand")) {
    if (g_ota_active) return r->Err(409, "OTA in progress");
    if (g_modes.mode() == Mode::kStand || g_modes.mode() == Mode::kStandRamp) return r->Add("standing");
    if (g_modes.mode() == Mode::kRun || g_modes.mode() == Mode::kStopRamp) return r->Err(409, "running: use stop");
    if (g_modes.mode() == Mode::kFault) return r->Err(409, "fault latched: send off first");
    const char* why = CanStand(Ready());
    if (why) return r->Err(400, "%s", why);
    const char* m = g_modes.Stand(g_q);
    if (m) return r->Err(400, "%s", m);
    char err[96];
    if (!ArmMask((1u << kJoints) - 1u, err, sizeof(err))) {
      Trip(Fault::kTorqueWrite, -1);
      return r->Err(400, "%s: torque off", err);
    }
    g_mon.Reset();
    r->Add("standing up over %.1f s from waist_pitch %.0f deg, mid body %.0f deg, cross %.0f deg (gains P %u D %u)",
           g_modes.ramp_seconds(), g_q[kWaistPitch] * 57.2958f, g_mid_tilt, g_tilt, kGainP, kGainD);
  } else if (!strcmp(c, "run")) {
    const bool lease = n > 1 && !strcmp(w[1], "lease");
    if (g_modes.mode() == Mode::kRun) {
      if (lease) g_lease.Start(millis());  // the page takes over a run started elsewhere: its lease from now on
      return r->Add("running%s", lease ? "; lease on" : "");
    }
    const char* why = CanRun(Ready());
    if (why) return r->Err(400, "%s", why);
    const char* m = g_modes.Run();
    if (m) return r->Err(400, "%s", m);
    // `run lease`: the phone page; it keeps sending `cmd`, and the run stops kRunLeaseMs after the last one.
    if (lease) g_lease.Start(millis());
    else g_lease.Clear();
    const float hold[kJoints] = {};
    g_runner.Start(hold);
    g_rec_after_run_until_ms = 0;
    RecStart(static_cast<uint8_t>(src));
    r->Add("policy %s running; cmd %.3f %.3f%s", pol::kIdHex, g_cmd_now[0], g_cmd_now[1],
           g_lease.on() ? "; lease: back to the stand when no cmd comes for 3 s" : "");
  } else if (!strcmp(c, "cmd")) {
    if (n < 3) return r->Err(400, "cmd <vx m/s> <wz rad/s>");
    const float vx = strtof(w[1], nullptr), wz = strtof(w[2], nullptr);
    if (!g_cmd.Set(vx, wz, millis())) return r->Err(400, "bad numbers");
    g_lease.Touch(millis());
    float now[2];
    g_cmd.Get(millis(), now);
    r->Add("cmd %.3f %.3f (clamped to vx %.2f..%.2f, |wz| <= %.2f; 0 after %lu ms without a new one)", now[0], now[1],
           kVxMin, kVxMax, kWzMax, static_cast<unsigned long>(kCmdTimeoutMs));
  } else if (!strcmp(c, "kick")) {
    CmdKick(w, n, src, r);
  } else if (!strcmp(c, "stop")) {
    g_modes.Stop();
    g_cmd.Clear();
    if (g_log.recording() && !g_rec_manual) g_rec_after_run_until_ms = millis() + 2000;
    r->Add("%s", ModeName(g_modes.mode()));
  } else if (!strcmp(c, "jog")) {
    if (n < 3) return r->Err(400, "jog <joint> <deg>");
    const int j = JointIndex(w[1]);
    if (j < 0) return r->Err(400, "joint? (waist_yaw waist_pitch FL FR RL RR)");
    if (!CalibZeroSigns()) return r->Err(400, "zero and signs first");
    if (g_modes.mode() == Mode::kFault) return r->Err(409, "fault latched: send off first");
    const float deg = strtof(w[2], nullptr);
    if (!g_sv[j].ok) return r->Err(400, "%s does not answer", kJointNames[j]);
    const char* m = g_modes.Jog(j, deg / 57.2958f, g_q);
    if (m) return r->Err(400, "%s", m);
    char err[96];
    if (!ArmMask(g_modes.torque_mask(), err, sizeof(err))) {
      Trip(Fault::kTorqueWrite, j);
      return r->Err(400, "%s: torque off", err);
    }
    g_mon.Reset();
    r->Add("%s -> %.1f deg (held; `off` releases)", kJointNames[j], (g_q[j] * 57.2958f) + deg);
  } else if (!strcmp(c, "sweep")) {
    if (n > 1 && !strcmp(w[1], "last")) return r->Add("%s", g_sweep_last);
    if (src != Source::kUsb) return r->Err(403, "sweep only over USB");
    CmdSweep(w, n, r);
  } else if (!strcmp(c, "scan")) {
    if (!need_off()) return;
    CmdScan(r);
  } else if (!strcmp(c, "setid")) {
    if (src != Source::kUsb) return r->Err(403, "setid only over USB");
    if (!need_off()) return;
    if (n < 2) return r->Err(400, "setid <41..46>");
    CmdSetId(atoi(w[1]), r);
  } else if (!strcmp(c, "calib")) {
    const char* sub = n > 1 ? w[1] : "";
    if (!strcmp(sub, "show")) return CmdCalibShow(r);
    if (!need_off()) return;
    if (!strcmp(sub, "zero")) return CmdCalibZero(r);
    if (!strcmp(sub, "sign")) return CmdCalibSign(JointIndex(n > 2 ? w[2] : nullptr), n > 3 ? w[3] : "", r);
    if (!strcmp(sub, "imu")) return CmdCalibImu(n > 2 ? w[2] : "", r);
    if (!strcmp(sub, "clear")) {
      if (src != Source::kUsb) return r->Err(403, "calib clear only over USB");
      const char* what = n > 2 ? w[2] : "all";
      if (!strcmp(what, "all")) g_cal = Calib();
      else if (!strcmp(what, "zero")) g_cal.zero_set = 0;
      else if (!strcmp(what, "sign")) memset(g_cal.sign, 0, sizeof(g_cal.sign));
      else if (!strcmp(what, "imu")) g_cal.mount_set = 0;
      else return r->Err(400, "calib clear [all|zero|sign|imu]");
      SaveCalib();
      g_q_valid = false;
      return r->Add("cleared %s", what);
    }
    r->Err(400, "calib show | zero | sign <joint> begin|peek|end | imu level|nose | clear [all|zero|sign|imu]");
  } else if (!strcmp(c, "imu")) {
    if (n > 1 && !strcmp(w[1], "bias")) {
      if (g_modes.mode() == Mode::kRun) return r->Err(409, "not while running");
      g_bias.Start();
      return r->Add("gyro bias search restarted: keep the robot still for a second");
    }
    r->Add("roll %.1f pitch %.1f tilt %.1f gyro_body %.3f %.3f %.3f rad/s grav_body %.3f %.3f %.3f acc_chip %.3f %.3f %.3f "
           "bias %s", g_roll, g_pitch, g_tilt, g_gyro_body[0], g_gyro_body[1], g_gyro_body[2], g_grav_body[0], g_grav_body[1],
           g_grav_body[2], g_acc_chip[0], g_acc_chip[1], g_acc_chip[2], g_bias.calibrated() ? "ok" : "searching");
  } else if (!strcmp(c, "watch")) {
    const float hz = n > 1 ? strtof(w[1], nullptr) : 10.0f;
    g_watch_period_ms = hz > 0.0f ? static_cast<uint32_t>(1000.0f / (hz > 25.0f ? 25.0f : hz)) : 0;
    r->Add(g_watch_period_ms ? "watch on" : "watch off");
  } else if (!strcmp(c, "rec")) {
    const char* sub = n > 1 ? w[1] : "";
    if (!strcmp(sub, "on")) {
      RecStart(static_cast<uint8_t>(src));
      g_rec_manual = g_log.recording();
      return g_log.recording() ? r->Add("recording") : r->Err(409, "run log not ready");
    }
    if (!strcmp(sub, "off")) {
      RecFinish();
      return r->Add("recording stopped");
    }
    r->Err(400, "rec on | off");
  } else if (!strcmp(c, "log")) {
    CmdLog(n > 1 ? w[1] : "", n > 2 ? w[2] : nullptr, tag, src, r);
  } else if (!strcmp(c, "wifi")) {
    if (src != Source::kUsb) return r->Err(403, "wifi settings only over USB");
    CmdWifi(n > 1 ? w[1] : "show", n > 2 ? w[2] : nullptr, n > 3 ? w[3] : nullptr, r);
  } else if (!strcmp(c, "delay")) {
    if (n > 1) {
      const long ms = strtol(w[1], nullptr, 10);
      if (ms < 0 || static_cast<uint32_t>(ms) * 1000u > kGoalOffsetMaxUs) return r->Err(400, "delay 0..%lu ms", static_cast<unsigned long>(kGoalOffsetMaxUs / 1000));
      g_goal_offset_us = static_cast<uint32_t>(ms) * 1000u;
    }
    r->Add("goals go out %lu ms after the cycle start (reads in the first ~4 ms)", static_cast<unsigned long>(g_goal_offset_us / 1000));
  } else if (!strcmp(c, "stats")) {
    g_tm = Timing();
    r->Add("timing stats reset");
  } else if (!strcmp(c, "reboot")) {
    if (!need_off()) return;
    r->Add("rebooting");
    UsbLine("@%s ok rebooting", tag);
    delay(100);
    ESP.restart();
  } else {
    r->Err(400, "unknown command '%s'", c);
  }
}

// ---- links ------------------------------------------------------------------------------------------------------------

void HandleUsbLine(char* line) {
  // "<tag> <command>" where tag is digits (the host tool's request id), else the whole line is the command.
  const char* tag = "-";
  char* cmd = line;
  char tagbuf[16] = "-";
  if (line[0] >= '0' && line[0] <= '9') {
    char* sp = strchr(line, ' ');
    if (sp != nullptr && sp - line < static_cast<int>(sizeof(tagbuf))) {
      memcpy(tagbuf, line, sp - line);
      tagbuf[sp - line] = '\0';
      tag = tagbuf;
      cmd = sp + 1;
    }
  }
  static char out[1024];
  Reply r(out, sizeof(out));
  Exec(cmd, Source::kUsb, tag, &r);
  UsbLine("@%s %s %s", tag, r.code == 0 ? "ok" : "err", out);
}

// Bytes the host sent before Serial.begin() (during the boot, or left from before a reset: the USB-Serial-JTAG
// peripheral survives a chip reset) sit in the hardware OUT fifo. HWCDC::begin() clears the receive interrupt flag
// without reading them, the fifo never empties, the endpoint stops taking packets and the board is deaf until the
// ROM loader drains it (found on the board 2026-12-17: every host command went unanswered). Read them out here,
// with the peripheral's interrupts masked so that HWCDC's handler does not read the fifo at the same time, and
// give them to the line parser.
char g_usb_boot[192];
size_t g_usb_boot_len = 0, g_usb_boot_pos = 0;

void DrainUsbBootBytes() {
  usb_serial_jtag_ll_disable_intr_mask(USB_SERIAL_JTAG_INTR_SERIAL_OUT_RECV_PKT);
  uint8_t tmp[64];
  for (int round = 0; round < 8 && usb_serial_jtag_ll_rxfifo_data_available(); ++round) {
    const int n = usb_serial_jtag_ll_read_rxfifo(tmp, sizeof(tmp));
    for (int i = 0; i < n && g_usb_boot_len < sizeof(g_usb_boot); ++i) g_usb_boot[g_usb_boot_len++] = static_cast<char>(tmp[i]);
  }
  usb_serial_jtag_ll_clr_intsts_mask(USB_SERIAL_JTAG_INTR_SERIAL_OUT_RECV_PKT);
  usb_serial_jtag_ll_ena_intr_mask(USB_SERIAL_JTAG_INTR_SERIAL_OUT_RECV_PKT);
}

void UsbChar(int ch) {
  if (ch == '\n' || ch == '\r') {
    if (g_usb_len > 0) {
      g_usb_line[g_usb_len] = '\0';
      g_usb_len = 0;
      HandleUsbLine(g_usb_line);
    }
  } else if (g_usb_len + 1 < sizeof(g_usb_line)) {
    g_usb_line[g_usb_len++] = static_cast<char>(ch);
  }
}

void PumpUsb() {
  while (g_usb_boot_pos < g_usb_boot_len) UsbChar(g_usb_boot[g_usb_boot_pos++]);
  int budget = 256;
  while (Serial.available() > 0 && budget-- > 0) {
    const int ch = Serial.read();
    if (ch < 0) break;
    UsbChar(ch);
  }
}

void PumpNet() {
  if (g_net_off) {
    g_net_off = false;
    if (g_modes.torque_on()) {
      if (g_log.recording()) g_rec_after_run_until_ms = millis() + 500;
      GoOff(nullptr);
      EVENT("torque off from WiFi /off");
    }
  }
  NetCall* call = nullptr;
  if (g_net_q != nullptr && xQueueReceive(g_net_q, &call, 0) == pdTRUE && call != nullptr) {
    char line[160];
    strncpy(line, call->line, sizeof(line) - 1);
    line[sizeof(line) - 1] = '\0';
    Reply r(call->reply, call->n);
    Exec(line, Source::kNet, "net", &r);
    call->code = r.code;
    xSemaphoreGive(g_net_done);
  }
  char text[72];
  while (NetTakeLog(text, sizeof(text))) EVENT("%s", text);
}

void Watch() {
  if (!g_watch_period_ms || g_export.active) return;
  const uint32_t now = millis();
  if (static_cast<int32_t>(now - g_watch_next_ms) < 0) return;
  g_watch_next_ms = now + g_watch_period_ms;
  char q[96];
  QDeg(q, sizeof(q));
  UsbLine("~ mode=%s roll=%.1f pitch=%.1f tilt=%.1f q_deg=[%s] pos=[%u,%u,%u,%u,%u,%u] present=0x%02X volt=%.1f bias=%s",
          ModeName(g_modes.mode()), g_roll, g_pitch, g_tilt, q, g_sv[0].pos, g_sv[1].pos, g_sv[2].pos, g_sv[3].pos,
          g_sv[4].pos, g_sv[5].pos, g_present, g_min_volt, g_bias.calibrated() ? "ok" : "searching");
}

void Idle() {
  const uint32_t now_us = micros();
  const bool slack = static_cast<int32_t>(g_next_cycle_us - now_us) >= 3000;
  // run log: finish after a run, save pages, pre-erase while the torque is off
  if (g_log.recording() && !g_rec_manual) {
    const bool running = g_modes.mode() == Mode::kRun || g_modes.mode() == Mode::kStopRamp || g_modes.mode() == Mode::kKick;
    if (running) {
      g_rec_after_run_until_ms = 0;
    } else if (g_rec_after_run_until_ms == 0) {
      g_rec_after_run_until_ms = millis() + 2000;
    } else if (static_cast<int32_t>(millis() - g_rec_after_run_until_ms) >= 0) {
      RecFinish();
    }
  }
  if (g_log.saving() && slack) {
    const auto res = g_log.SaveStep();
    if (res == MdRunLog::Save::kSaved) EVENT("run log saved #%lu", static_cast<unsigned long>(g_log.last_saved_seq()));
    if (res == MdRunLog::Save::kFailed) EVENT("run log flash write FAILED");
  } else if (!g_modes.torque_on() && !g_log.recording() && !g_log.saving() && !g_export.active && slack) {
    if (g_log.flags_pending()) g_log.FlagStep();
    else if (g_log.preparing()) g_log.PrepareStep();
  }
  // battery at the board, 10 Hz
  static uint32_t vbat_next = 0;
  if (slack && static_cast<int32_t>(millis() - vbat_next) >= 0) {
    vbat_next = millis() + 100;
    const float v = static_cast<float>(analogReadMilliVolts(kVbatSensePin)) * 1e-3f * kVbatDivider;
    g_vbat = g_vbat == 0.0f ? v : g_vbat + 0.3f * (v - g_vbat);
  }
  // LED: on with torque, else blinks
  const bool led = g_modes.torque_on() || ((millis() / 500) & 1u);
  digitalWrite(kStatusLedPin, led ? HIGH : LOW);
  // status JSON for WiFi, 10 Hz
  if (slack && static_cast<int32_t>(millis() - g_status_next_ms) >= 0) {
    g_status_next_ms = millis() + 100;
    RenderStatusJson();
  }
  // an IMU that failed at boot is retried while the torque is off
  if (!g_imu_present && !g_modes.torque_on() && static_cast<int32_t>(millis() - g_imu_retry_us) >= 0) {
    g_imu_retry_us = millis() + 2000;
    if (StartImu()) EVENT("imu found");
  }
}

void BenchInference() {
  float obs[29], act[6];
  for (int i = 0; i < 29; ++i) obs[i] = pol::kObsMean[i];
  const uint32_t t0 = micros();
  for (int k = 0; k < 20; ++k) PolicyForward(g_net, obs, act);
  g_infer_bench_us = (micros() - t0) / 20;
}

}  // namespace

// ---- network bridge (niu_net.h), called from the network task ----------------------------------------------------------

bool NetSubmit(const char* line, char* reply, size_t n, int* code, uint32_t timeout_ms) {
  if (g_net_q == nullptr) return false;
  if (xSemaphoreTake(g_net_mutex, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) return false;
  NetCall call{line, reply, n, 0};
  NetCall* p = &call;
  bool ok = false;
  if (xQueueSend(g_net_q, &p, 0) == pdTRUE) {
    ok = xSemaphoreTake(g_net_done, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
    if (!ok) {
      // Take the call back if the control loop has not picked it up; if it has, it is running (calibration captures take
      // up to ~2 s): wait for it, so that it never writes into this function's dead frame.
      NetCall* back = nullptr;
      if (!(xQueueReceive(g_net_q, &back, 0) == pdTRUE && back == p)) {
        xSemaphoreTake(g_net_done, portMAX_DELAY);
        ok = true;
      }
    }
  }
  *code = call.code;
  xSemaphoreGive(g_net_mutex);
  return ok;
}

void NetRequestOff() { g_net_off = true; }

size_t NetStatusJson(char* out, size_t n) {
  portENTER_CRITICAL(&g_status_mux);
  strncpy(out, g_status_json, n - 1);
  out[n - 1] = '\0';
  portEXIT_CRITICAL(&g_status_mux);
  return strlen(out);
}

ostr::MdRunLog& NetRunLog() { return g_log; }
const char* NetBuildId() { return g_build; }
uint32_t NetBootId() { return g_boot_id; }
bool NetBusy() { return g_modes.torque_on() || g_log.recording() || g_export.active; }

bool NetOtaBegin(char* why, size_t n) {
  if (g_modes.torque_on()) {
    snprintf(why, n, "torque on: send off first");
    return false;
  }
  if (g_log.recording() || g_log.saving()) {
    snprintf(why, n, "run log being written");
    return false;
  }
  g_ota_active = true;
  return true;
}

void NetOtaEnd() { g_ota_active = false; }

}  // namespace niu

using namespace niu;

void setup() {
  g_boot_id = esp_random();
  Serial.setRxBufferSize(1024);
  Serial.setTxBufferSize(4096);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);  // never wait on a USB host (native USB)
  DrainUsbBootBytes();
  pinMode(kStatusLedPin, OUTPUT);
  digitalWrite(kStatusLedPin, LOW);
  analogSetPinAttenuation(kVbatSensePin, ADC_11db);
  g_vbat = static_cast<float>(analogReadMilliVolts(kVbatSensePin)) * 1e-3f * kVbatDivider;

  Serial2.begin(em3::kBaud, SERIAL_8N1, kServoRxPin, kServoTxPin);
  Serial2.setTimeout(0);
  g_bus.Begin(&Serial2, kServoReplyTimeoutUs);
  // Torque off whatever the servos were doing: they keep torque and goal across an ESP32 reset.
  TorqueOffAll();
  for (int j = 0; j < kJoints; ++j) {
    if (g_bus.Ping(kServoIds[j])) {
      SetReturnDelay(kServoIds[j]);
      g_bus.SetTorque(kServoIds[j], false);
    }
  }
  memcpy(g_kick_p, kKickDefault, sizeof(g_kick_p));
  LoadCalib();
  StartImu();
  g_imu_retry_us = millis() + 2000;

  {
    uint8_t sha[32] = {};
    const esp_partition_t* running = esp_ota_get_running_partition();
    esp_partition_get_sha256(running, sha);
#ifndef NIU_GIT
#define NIU_GIT "nogit"
#endif
    snprintf(g_build, sizeof(g_build), "%s %s %s img %02x%02x%02x%02x %s", NIU_GIT, __DATE__, __TIME__, sha[0], sha[1],
             sha[2], sha[3], running ? running->label : "?");
    esp_ota_img_states_t state;
    if (running != nullptr && esp_ota_get_state_partition(running, &state) == ESP_OK && state == ESP_OTA_IMG_PENDING_VERIFY) {
      g_ota_pending_verify = true;
    }
  }
  uint8_t* capture = static_cast<uint8_t*>(heap_caps_malloc(MdRunLog::kCapacity, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!g_log_flash.Begin() || capture == nullptr || !g_log.Begin(&g_log_flash, capture, g_boot_id)) {
    EVENT("run log unavailable (mdlog partition or PSRAM)");
  }

  g_net_q = xQueueCreate(1, sizeof(NetCall*));
  g_net_done = xSemaphoreCreateBinary();
  g_net_mutex = xSemaphoreCreateMutex();
  NetStart();
  // WiFi takes its internal RAM first; what is left holds the weights (84 KB) if it can, else they stay in flash.
  NetWaitDriver(3000);
  float* buf = static_cast<float*>(heap_caps_malloc(kPolicyFloats * sizeof(float), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  if (buf != nullptr) {
    g_net = PolicyNetToRam(buf);
    g_net_in_ram = true;
  }
  g_runner.set_net(g_net);
  BenchInference();

  esp_task_wdt_init(kWatchdogS, true);
  esp_task_wdt_add(nullptr);
  g_next_cycle_us = micros();
  RenderStatusJson();
  EVENT("niuniu ready: %s, policy %s (%s, IMU %s), servos present at boot via ping, calib %s, inference %lu us (%s)",
        g_build, pol::kIdHex, pol::kName, pol::kImuBody, CalibValid(g_cal) ? "loaded" : "none",
        static_cast<unsigned long>(g_infer_bench_us), g_net_in_ram ? "RAM" : "flash");
}

void loop() {
  PollImu();
  if (g_export.active) {
    PumpExport();
  } else {
    PumpUsb();
  }
  PumpNet();
  const uint32_t now = micros();
  if (static_cast<int32_t>(now - g_next_cycle_us) >= 0) {
    g_next_cycle_us += kPeriodUs;
    if (static_cast<int32_t>(now - g_next_cycle_us) >= 0) g_next_cycle_us = now + kPeriodUs;  // fell behind: no burst
    Cycle();
    Watch();
  }
  Idle();
  FeedWdt();
}
