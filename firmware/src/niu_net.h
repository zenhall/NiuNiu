// What the control task (main.cpp, Arduino loop on core 1) and the network task (niu_net.cpp, core 0) share. Modelled
// on OpenOstr's firmware/src/net_bridge.h: the network task never touches the servo bus, the IMU or the policy; it hands
// text commands to the control loop and waits for the answer, reads a status JSON the control loop renders, and reads
// stored run logs (MdRunLog's own locking).

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "drivers/md_run_log.h"

namespace niu {

// ---- control-task side (main.cpp), called from the network task ----
// One command line, as typed over USB. *code: 0 ok, else an HTTP status (400 refused / bad, 403 not over WiFi,
// 409 busy, 503 no answer). False: the control loop did not answer in time.
bool NetSubmit(const char* line, char* reply, size_t n, int* code, uint32_t timeout_ms);
void NetRequestOff();            // torque off at the next loop pass, whatever runs (WiFi /off, no auth)
size_t NetStatusJson(char* out, size_t n);  // the latest status the control loop rendered
ostr::MdRunLog& NetRunLog();
const char* NetBuildId();
uint32_t NetBootId();
bool NetBusy();                  // torque on or a run log being recorded: no log downloads, no OTA
// OTA: the control loop refuses to start while one is received (torque stays off). False: not allowed now.
bool NetOtaBegin(char* why, size_t n);
void NetOtaEnd();

// ---- network-task side (niu_net.cpp) ----
void NetStart();                 // NVS settings, WiFi, mDNS, both HTTP servers, on core 0
bool NetWaitDriver(uint32_t timeout_ms);
void NetRequestApply();          // settings changed over USB: restart WiFi with them
void NetDescribe(char* out, size_t n);   // "sta 192.168.1.23 -61dBm", "ap ...", "off: ..."
bool NetTakeLog(char* out, size_t n);    // a line the network task wants on USB

// Settings in NVS namespace "niunet" (provisioned over USB only; never sent back): ssid, pass, host, appass, mode, token.
bool NetSetSetting(const char* key, const uint8_t* value, size_t n);
bool NetClearSettings();
// Which settings are present (names only, never values): "ssid pass token host=niuniu mode=sta+ap".
void NetSettingsSummary(char* out, size_t n);

}  // namespace niu
