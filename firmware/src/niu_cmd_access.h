// Which WiFi command lines (POST /cmd) need niuniu.py's token and which any device on the LAN may send (2026-12-19:
// the phone page drives the robot without pairing). Pure, no Arduino: niu_net.cpp and the native test include it, and
// tools/niuniu_web_mock.py reads kOpenCommands from this file.
//
//   open:      driving and reading: stand, run [lease], cmd, stop, off, kick (and kick show / bounds / set / reset:
//              bounded, RAM only), hello, status, stats, `calib show`, `log list`, `imu` and `delay` without arguments.
//              Needs only a marker header (X-NiuNiu, or niuniu.py's X-Ostr-Auth, not checked): a browser adds a
//              custom header cross-origin only after a CORS preflight the board never answers, so another web page
//              opened on some LAN device cannot drive the robot; the robot's own page (same origin) can.
//   token:     everything else (an allowlist: unknown words too): calib zero / sign / imu / clear, setid, sweep, jog,
//              scan, wifi, reboot, rec, log get / ack / del, `imu bias`, `delay <ms>`. Plus POST /ota and the log
//              endpoints on 8080 (niu_net.cpp), as before.
//
// The first two words are taken exactly as Exec (main.cpp) takes them: split on space, tab, CR, LF; case-sensitive;
// the line ends at the first NUL (as PumpNet's copy does). Exec only ever runs the first word's command, so words after
// an open command cannot smuggle in a protected one.

#pragma once

#include <stddef.h>
#include <string.h>

namespace niu {

struct OpenCommand {
  const char* word;
  const char* sub;  // nullptr: any arguments; "": no arguments; else exactly this second word
};

constexpr OpenCommand kOpenCommands[] = {
    {"stand", nullptr}, {"run", nullptr},  {"cmd", nullptr},    {"stop", nullptr},  {"off", nullptr},
    {"kick", nullptr},  {"hello", nullptr}, {"status", nullptr}, {"stats", nullptr}, {"calib", "show"},
    {"log", "list"},    {"imu", ""},        {"delay", ""},
};

namespace cmd_access_detail {
inline bool Sep(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; }
// The next word of s from *i into out (at most n - 1 chars; longer words come back truncated and marked by *too_long).
inline void NextWord(const char* s, size_t* i, char* out, size_t n, bool* too_long) {
  while (s[*i] != '\0' && Sep(s[*i])) ++*i;
  size_t k = 0;
  *too_long = false;
  while (s[*i] != '\0' && !Sep(s[*i])) {
    if (k + 1 < n) out[k++] = s[*i];
    else *too_long = true;
    ++*i;
  }
  out[k] = '\0';
}
}  // namespace cmd_access_detail

// True when `line` may be sent without the token (with the marker header only).
inline bool CommandIsOpen(const char* line) {
  if (line == nullptr) return false;
  char w0[16], w1[16];
  bool long0 = false, long1 = false;
  size_t i = 0;
  cmd_access_detail::NextWord(line, &i, w0, sizeof(w0), &long0);
  cmd_access_detail::NextWord(line, &i, w1, sizeof(w1), &long1);
  if (long0 || w0[0] == '\0') return false;
  for (const OpenCommand& c : kOpenCommands) {
    if (strcmp(w0, c.word) != 0) continue;
    if (c.sub == nullptr) return true;
    if (long1) return false;
    return strcmp(w1, c.sub) == 0;
  }
  return false;
}

}  // namespace niu
