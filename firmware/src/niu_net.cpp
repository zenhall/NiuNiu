// WiFi, mDNS and the two HTTP servers of the NiuNiu firmware, on core 0. Adapted from OpenOstr's
// firmware/src/net_server.cpp (same station / access-point logic, same request authentication, same log and OTA
// handling); what differs: its own NVS namespace ("niunet", so the token is NiuNiu's own), host name "niuniu", text
// commands instead of OpenOstr's run requests, and the OTA refuses images without NiuNiu's tag.
//
//   port 80   GET  /              no auth: the phone remote page (niu_web_page.h; needs no pairing)
//             GET  /status        no auth: the control loop's status JSON (10 Hz)
//             POST /off           no auth: torque off now (only ever makes it safer)
//             POST /cmd           body = one command line as over USB (stand, run, cmd 0.08 0, stop, calib ..., log list)
//                                 driving / reading commands (niu_cmd_access.h) with a marker header only (X-NiuNiu,
//                                 or X-Ostr-Auth unchecked); everything else with the token as below
//   port 8080 GET  /logs          the stored runs (newest first); they count as seen from now on
//             GET  /logs/<seq>    one run's bytes; X-Run-Length / X-Run-Crc32 / X-Run-Flags
//             POST /logs/<seq>/ack | /logs/<seq>/delete
//             POST /ota           the .bin; X-Ota-Sha256 (hex of the whole file); only with the torque off
//
// Auth (everything but /, /status, /off and the open /cmd lines): X-Ostr-Auth: "<counter>:<hex HMAC-SHA256(token, msg)>",
// msg = "<boot_id as 8 hex>|<counter>|<METHOD>|<uri>|<hex SHA-256 of the body>" (for /ota the declared X-Ota-Sha256,
// checked against the streamed image before it boots). The counter must grow within a boot; the boot id changes every
// boot. The 32-byte token is provisioned over USB (niuniu.py wifi) and kept in NVS and in ~/.config/ostrbot/niuniu.json.

#include <Arduino.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_heap_caps.h>
#include <esp_http_server.h>
#include <esp_ota_ops.h>
#include <esp_wifi.h>
#include <mbedtls/md.h>
#include <mbedtls/sha256.h>

#include <ctype.h>
#include <string.h>

#include <atomic>

#include "niu_cmd_access.h"
#include "niu_config.h"
#include "niu_net.h"
#include "niu_tag.h"
#include "niu_web_page.h"

namespace niu {
namespace {

constexpr uint32_t kStaTimeoutMs = 15000;
constexpr size_t kBodyMax = 256;
constexpr const char* kNvs = "niunet";

struct NetConfig {
  char ssid[33] = "";
  char pass[65] = "";
  char host[33] = "niuniu";
  char appass[65] = "";
  char mode[8] = "sta+ap";
  uint8_t token[32] = {};
  bool have_token = false;
};

NetConfig g_cfg;
std::atomic<bool> g_apply{false};
portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
char g_desc[64] = "starting";
uint64_t g_last_counter = 0;
httpd_handle_t g_ctl = nullptr;
httpd_handle_t g_bulk = nullptr;
constexpr int kLogQueue = 8;
char g_log_msg[kLogQueue][64] = {};
int g_log_head = 0, g_log_count = 0;
volatile int g_disc_reason = 0;

void SetDesc(const char* text) {
  portENTER_CRITICAL(&g_mux);
  strncpy(g_desc, text, sizeof(g_desc) - 1);
  g_desc[sizeof(g_desc) - 1] = '\0';
  portEXIT_CRITICAL(&g_mux);
}

void Say(const char* text) {
  portENTER_CRITICAL(&g_mux);
  if (g_log_count < kLogQueue) {
    char* slot = g_log_msg[(g_log_head + g_log_count) % kLogQueue];
    strncpy(slot, text, 63);
    slot[63] = '\0';
    ++g_log_count;
  }
  portEXIT_CRITICAL(&g_mux);
}

void LoadConfig() {
  g_cfg = NetConfig();
  Preferences p;
  if (!p.begin(kNvs, true)) return;
  p.getString("ssid", g_cfg.ssid, sizeof(g_cfg.ssid));
  p.getString("pass", g_cfg.pass, sizeof(g_cfg.pass));
  if (p.isKey("host")) p.getString("host", g_cfg.host, sizeof(g_cfg.host));
  p.getString("appass", g_cfg.appass, sizeof(g_cfg.appass));
  if (p.isKey("mode")) p.getString("mode", g_cfg.mode, sizeof(g_cfg.mode));
  g_cfg.have_token = p.getBytes("token", g_cfg.token, sizeof(g_cfg.token)) == sizeof(g_cfg.token);
  p.end();
  if (g_cfg.host[0] == '\0') strcpy(g_cfg.host, "niuniu");
}

void Hex(const uint8_t* d, size_t n, char* out) {
  static const char k[] = "0123456789abcdef";
  for (size_t i = 0; i < n; ++i) {
    out[2 * i] = k[d[i] >> 4];
    out[2 * i + 1] = k[d[i] & 15];
  }
  out[2 * n] = '\0';
}

void Sha256Hex(const uint8_t* d, size_t n, char out[65]) {
  uint8_t h[32];
  mbedtls_sha256_ret(d, n, h, 0);
  Hex(h, 32, out);
}

// 0 ok, else the HTTP status to answer with.
int CheckAuth(httpd_req_t* req, const char* body_sha_hex) {
  if (!g_cfg.have_token) return 403;
  char hdr[128];
  if (httpd_req_get_hdr_value_str(req, "X-Ostr-Auth", hdr, sizeof(hdr)) != ESP_OK) return 401;
  char* colon = strchr(hdr, ':');
  if (colon == nullptr || strlen(colon + 1) != 64) return 401;
  *colon = '\0';
  char* end = nullptr;
  const uint64_t counter = strtoull(hdr, &end, 10);
  if (end == hdr || *end != '\0') return 401;
  const char* method = req->method == HTTP_GET ? "GET" : req->method == HTTP_POST ? "POST" : "?";
  char msg[700];
  const int n = snprintf(msg, sizeof(msg), "%08lx|%llu|%s|%s|%s", static_cast<unsigned long>(NetBootId()),
                         static_cast<unsigned long long>(counter), method, req->uri, body_sha_hex);
  if (n <= 0 || n >= static_cast<int>(sizeof(msg))) return 400;
  uint8_t mac[32];
  if (mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), g_cfg.token, sizeof(g_cfg.token),
                      reinterpret_cast<const uint8_t*>(msg), n, mac) != 0) {
    return 500;
  }
  char want[65];
  Hex(mac, 32, want);
  uint8_t diff = 0;
  for (int i = 0; i < 64; ++i) diff |= static_cast<uint8_t>(want[i] ^ tolower(colon[1 + i]));
  if (diff != 0) return 401;
  bool fresh = false;
  portENTER_CRITICAL(&g_mux);
  if (counter > g_last_counter) {
    g_last_counter = counter;
    fresh = true;
  }
  portEXIT_CRITICAL(&g_mux);
  return fresh ? 0 : 409;
}

const char* StatusText(int code) {
  return code == 200 ? "OK" : code == 401 ? "Unauthorized" : code == 403 ? "Forbidden" : code == 404 ? "Not Found"
         : code == 409 ? "Conflict" : code == 400 ? "Bad Request" : code == 503 ? "Service Unavailable" : "Error";
}

esp_err_t Send(httpd_req_t* req, int code, const char* json) {
  char status[32];
  snprintf(status, sizeof(status), "%d %s", code, StatusText(code));
  httpd_resp_set_status(req, status);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_sendstr(req, json);
}

// JSON string body: quotes and backslashes escaped, control characters dropped.
void JsonEscape(const char* in, char* out, size_t n) {
  size_t k = 0;
  for (; *in && k + 2 < n; ++in) {
    const char c = *in;
    if (c == '"' || c == '\\') {
      out[k++] = '\\';
      out[k++] = c;
    } else if (static_cast<unsigned char>(c) >= 0x20) {
      out[k++] = c;
    }
  }
  out[k] = '\0';
}

esp_err_t SendError(httpd_req_t* req, int code, const char* text) {
  char esc[200], json[260];
  JsonEscape(text, esc, sizeof(esc));
  snprintf(json, sizeof(json), "{\"ok\":false,\"code\":%d,\"error\":\"%s\"}", code, esc);
  return Send(req, code, json);
}

const char* AuthText(int code) {
  return code == 403 ? "no token provisioned (niuniu.py wifi)" : code == 409 ? "replayed counter"
                     : "bad or missing X-Ostr-Auth (this command needs niuniu.py's token)";
}

// The body into `body` (NUL-terminated); false (answered) when too large or broken.
bool ReadBody(httpd_req_t* req, char* body, size_t cap) {
  body[0] = '\0';
  if (req->content_len >= cap) {
    SendError(req, 400, "body too large");
    return false;
  }
  size_t got = 0;
  while (got < req->content_len) {
    const int n = httpd_req_recv(req, body + got, req->content_len - got);
    if (n == HTTPD_SOCK_ERR_TIMEOUT) continue;
    if (n <= 0) {
      SendError(req, 400, "body");
      return false;
    }
    got += n;
  }
  body[got] = '\0';
  return true;
}

bool BodyAuthed(httpd_req_t* req, const char* body) {
  char sha[65];
  Sha256Hex(reinterpret_cast<const uint8_t*>(body), req->content_len, sha);
  const int a = CheckAuth(req, sha);
  if (a != 0) {
    SendError(req, a, AuthText(a));
    return false;
  }
  return true;
}

bool ReadAuthed(httpd_req_t* req, char* body, size_t cap) {
  return ReadBody(req, body, cap) && BodyAuthed(req, body);
}

// ---- port 80 ------------------------------------------------------------------------------------------------------------

esp_err_t HandleStatus(httpd_req_t* req) {
  static char json[2600];  // one handler task per server: not re-entered (status is at most 2560)
  NetStatusJson(json, sizeof(json));
  return Send(req, 200, json);
}

esp_err_t HandleIndex(httpd_req_t* req) {
  // From flash, in one send on the network core; the control loop is not involved.
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");  // a new image's page shows at once
  return httpd_resp_send(req, kWebPage, sizeof(kWebPage) - 1);
}

esp_err_t HandleOff(httpd_req_t* req) {
  NetRequestOff();
  vTaskDelay(pdMS_TO_TICKS(60));  // three control periods: the loop has taken it
  return Send(req, 200, "{\"ok\":true,\"text\":\"torque off requested\"}");
}

esp_err_t HandleCmd(httpd_req_t* req) {
  char body[kBodyMax];
  if (!ReadBody(req, body, sizeof(body))) return ESP_OK;
  if (CommandIsOpen(body)) {
    // Driving and reading: no token (the phone page), but a custom header, which a foreign web page cannot add to a
    // cross-origin request without a CORS preflight (never answered here).
    const bool marked =
        httpd_req_get_hdr_value_len(req, "X-NiuNiu") > 0 || httpd_req_get_hdr_value_len(req, "X-Ostr-Auth") > 0;
    if (!marked) return SendError(req, 400, "missing X-NiuNiu header");
  } else if (!BodyAuthed(req, body)) {
    return ESP_OK;
  }
  static char reply[1024], esc[1100], json[1200];
  int code = 0;
  if (!NetSubmit(body, reply, sizeof(reply), &code, 5000)) return SendError(req, 503, "control loop did not answer");
  JsonEscape(reply, esc, sizeof(esc));
  const int http = code == 0 ? 200 : code;
  snprintf(json, sizeof(json), "{\"ok\":%s,\"code\":%d,\"text\":\"%s\"}", code == 0 ? "true" : "false", http, esc);
  return Send(req, http, json);
}

// ---- port 8080 ----------------------------------------------------------------------------------------------------------

bool AuthNoBody(httpd_req_t* req) {
  char sha[65];
  Sha256Hex(nullptr, 0, sha);
  const int a = CheckAuth(req, sha);
  if (a != 0) SendError(req, a, AuthText(a));
  return a == 0;
}

esp_err_t HandleLogList(httpd_req_t* req) {
  if (!AuthNoBody(req)) return ESP_OK;
  static ostr::MdRunLog::Info list[ostr::MdRunLog::kListMax];
  const size_t n = NetRunLog().List(list, ostr::MdRunLog::kListMax, true);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_sendstr_chunk(req, "{\"ok\":true,\"runs\":[");
  for (size_t k = 0; k < n; ++k) {
    const ostr::MdRunLog::Info& i = list[k];
    char row[256];
    snprintf(row, sizeof(row),
             "%s{\"seq\":%lu,\"length\":%lu,\"crc32\":%lu,\"truncated\":%s,\"boot_id\":\"%08lx\",\"uptime_ms\":%lu,"
             "\"source\":%u,\"policy_id\":\"%08lx\",\"downloaded\":%s}",
             k ? "," : "", static_cast<unsigned long>(i.seq), static_cast<unsigned long>(i.length),
             static_cast<unsigned long>(i.crc), (i.flags & ostr::MdRunLog::kTruncated) ? "true" : "false",
             static_cast<unsigned long>(i.boot_id), static_cast<unsigned long>(i.uptime_ms), i.source,
             static_cast<unsigned long>(i.policy_id[0]), i.downloaded() ? "true" : "false");
    httpd_resp_sendstr_chunk(req, row);
  }
  httpd_resp_sendstr_chunk(req, "]}");
  return httpd_resp_sendstr_chunk(req, nullptr);
}

bool ParseLogUri(const char* uri, uint32_t* seq, char* action, size_t n) {
  if (strncmp(uri, "/logs/", 6) != 0) return false;
  char* end = nullptr;
  *seq = static_cast<uint32_t>(strtoul(uri + 6, &end, 10));
  if (end == uri + 6) return false;
  action[0] = '\0';
  if (*end == '/') {
    strncpy(action, end + 1, n - 1);
    action[n - 1] = '\0';
  } else if (*end != '\0') {
    return false;
  }
  return true;
}

esp_err_t HandleLogGet(httpd_req_t* req) {
  uint32_t seq = 0;
  char action[16];
  if (!ParseLogUri(req->uri, &seq, action, sizeof(action)) || action[0] != '\0') return SendError(req, 404, "uri");
  if (!AuthNoBody(req)) return ESP_OK;
  // Not while the robot is powered: streaming from flash slows the control core's own flash fetches.
  if (NetBusy()) return SendError(req, 409, "not while the torque is on or a run is being recorded: off first");
  ostr::MdRunLog& log = NetRunLog();
  ostr::MdRunLog::Info info;
  if (!log.Pin(seq, &info)) return SendError(req, 404, "no such run (or another download is running)");
  uint32_t handle = 0;
  const uint8_t* data = log.flash()->MapRange(info.data_offset(), info.length, &handle);
  if (data == nullptr) {
    log.Unpin();
    return SendError(req, 500, "map failed");
  }
  char v[16], crc[16], flags[8];
  httpd_resp_set_type(req, "application/octet-stream");
  snprintf(v, sizeof(v), "%lu", static_cast<unsigned long>(info.length));
  httpd_resp_set_hdr(req, "X-Run-Length", v);
  snprintf(crc, sizeof(crc), "%lu", static_cast<unsigned long>(info.crc));
  httpd_resp_set_hdr(req, "X-Run-Crc32", crc);
  snprintf(flags, sizeof(flags), "%lu", static_cast<unsigned long>(info.flags));
  httpd_resp_set_hdr(req, "X-Run-Flags", flags);
  esp_err_t err = ESP_OK;
  for (size_t off = 0; off < info.length && err == ESP_OK; off += 4096) {
    const size_t n = info.length - off < 4096 ? info.length - off : 4096;
    err = httpd_resp_send_chunk(req, reinterpret_cast<const char*>(data + off), n);
  }
  if (err == ESP_OK) err = httpd_resp_send_chunk(req, nullptr, 0);
  log.flash()->Unmap(handle);
  log.Unpin();
  return err;
}

esp_err_t HandleLogPost(httpd_req_t* req) {
  uint32_t seq = 0;
  char action[16];
  if (!ParseLogUri(req->uri, &seq, action, sizeof(action))) return SendError(req, 404, "uri");
  char body[kBodyMax];
  if (!ReadAuthed(req, body, sizeof(body))) return ESP_OK;
  ostr::MdRunLog& log = NetRunLog();
  bool ok = false;
  if (!strcmp(action, "ack")) ok = log.MarkDownloaded(seq);
  else if (!strcmp(action, "delete")) ok = log.Delete(seq);
  else return SendError(req, 404, "action: ack|delete");
  return ok ? Send(req, 200, "{\"ok\":true}") : SendError(req, 404, "no such run (or being downloaded)");
}

esp_err_t HandleOta(httpd_req_t* req) {
  char sha_decl[80] = "";
  if (httpd_req_get_hdr_value_str(req, "X-Ota-Sha256", sha_decl, sizeof(sha_decl)) != ESP_OK || strlen(sha_decl) != 64) {
    return SendError(req, 400, "X-Ota-Sha256 missing");
  }
  for (char* c = sha_decl; *c; ++c) *c = static_cast<char>(tolower(*c));
  const int a = CheckAuth(req, sha_decl);
  if (a != 0) return SendError(req, a, AuthText(a));
  if (req->content_len < 1024) return SendError(req, 400, "image too small");
  const esp_partition_t* part = esp_ota_get_next_update_partition(nullptr);
  if (part == nullptr || req->content_len > part->size) return SendError(req, 400, "no OTA slot / image too large");
  char why[64];
  if (!NetOtaBegin(why, sizeof(why))) return SendError(req, 409, why);
  Say("ota: receiving");
  esp_ota_handle_t h = 0;
  if (esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &h) != ESP_OK) {
    NetOtaEnd();
    return SendError(req, 500, "esp_ota_begin");
  }
  mbedtls_sha256_context ctx;
  mbedtls_sha256_init(&ctx);
  mbedtls_sha256_starts_ret(&ctx, 0);
  TagFinder tag(kImageNeedle);
  uint8_t* buf = static_cast<uint8_t*>(malloc(4096));
  size_t left = req->content_len;
  int timeouts = 0;
  const char* fail = nullptr;
  while (left > 0 && fail == nullptr && buf != nullptr) {
    const int n = httpd_req_recv(req, reinterpret_cast<char*>(buf), left < 4096 ? left : 4096);
    if (n == HTTPD_SOCK_ERR_TIMEOUT) {
      if (++timeouts > 10) fail = "receive timeout";
      continue;
    }
    if (n <= 0) {
      fail = "receive";
      break;
    }
    timeouts = 0;
    mbedtls_sha256_update_ret(&ctx, buf, n);
    tag.Feed(buf, n);
    if (esp_ota_write(h, buf, n) != ESP_OK) fail = "flash write";
    left -= n;
  }
  if (buf == nullptr) fail = "no memory";
  free(buf);
  uint8_t digest[32];
  mbedtls_sha256_finish_ret(&ctx, digest);
  mbedtls_sha256_free(&ctx);
  char got[65];
  Hex(digest, 32, got);
  if (fail == nullptr && strcmp(got, sha_decl) != 0) fail = "SHA-256 mismatch";
  if (fail == nullptr && !tag.found()) fail = "not a NiuNiu image (no NIUNIU_IMAGE tag): refused";
  if (fail != nullptr) {
    esp_ota_abort(h);
    NetOtaEnd();
    Say("ota: refused / failed");
    return SendError(req, 400, fail);
  }
  if (esp_ota_end(h) != ESP_OK) {
    NetOtaEnd();
    return SendError(req, 400, "image invalid (esp_ota_end)");
  }
  if (esp_ota_set_boot_partition(part) != ESP_OK) {
    NetOtaEnd();
    return SendError(req, 500, "set boot partition");
  }
  char json[160];
  snprintf(json, sizeof(json), "{\"ok\":true,\"partition\":\"%s\",\"sha256\":\"%s\",\"rebooting\":true}", part->label, got);
  Send(req, 200, json);
  Say("ota: image ok; rebooting");
  vTaskDelay(pdMS_TO_TICKS(600));
  esp_restart();
  return ESP_OK;
}

// ---- WiFi ---------------------------------------------------------------------------------------------------------------

void Reg(httpd_handle_t h, const char* uri, httpd_method_t method, esp_err_t (*fn)(httpd_req_t*)) {
  httpd_uri_t u = {};
  u.uri = uri;
  u.method = method;
  u.handler = fn;
  u.user_ctx = nullptr;
  httpd_register_uri_handler(h, &u);
}

void StartServers() {
  if (g_ctl == nullptr) {
    httpd_config_t c = HTTPD_DEFAULT_CONFIG();
    c.server_port = 80;
    c.ctrl_port = 32768;
    c.core_id = 0;
    c.task_priority = 5;
    c.stack_size = 6144;
    c.max_uri_handlers = 6;
    c.lru_purge_enable = true;
    if (httpd_start(&g_ctl, &c) == ESP_OK) {
      Reg(g_ctl, "/", HTTP_GET, HandleIndex);
      Reg(g_ctl, "/status", HTTP_GET, HandleStatus);
      Reg(g_ctl, "/off", HTTP_POST, HandleOff);
      Reg(g_ctl, "/cmd", HTTP_POST, HandleCmd);
    }
  }
  if (g_bulk == nullptr) {
    httpd_config_t c = HTTPD_DEFAULT_CONFIG();
    c.server_port = 8080;
    c.ctrl_port = 32769;
    c.core_id = 0;
    c.task_priority = 4;
    c.stack_size = 8192;
    c.max_uri_handlers = 6;
    c.lru_purge_enable = true;
    c.recv_wait_timeout = 10;
    c.send_wait_timeout = 10;
    c.uri_match_fn = httpd_uri_match_wildcard;
    if (httpd_start(&g_bulk, &c) == ESP_OK) {
      Reg(g_bulk, "/logs", HTTP_GET, HandleLogList);
      Reg(g_bulk, "/logs/*", HTTP_GET, HandleLogGet);
      Reg(g_bulk, "/logs/*", HTTP_POST, HandleLogPost);
      Reg(g_bulk, "/ota", HTTP_POST, HandleOta);
    }
  }
}

void DiagnoseSta() {
  char line[64];
  const int reason = g_disc_reason;
  const char* what = reason == 201 ? "no AP found" : reason == 202 ? "auth failed" : reason == 15 ? "4-way handshake (password?)"
                     : reason == 204 ? "handshake timeout (password?)" : reason == 203 ? "assoc failed" : "";
  snprintf(line, sizeof(line), "wifi: sta failed reason %d %s", reason, what);
  Say(line);
  WiFi.disconnect(false);
  vTaskDelay(pdMS_TO_TICKS(300));
  const int n = WiFi.scanNetworks(false, true);
  int found = -1;
  for (int i = 0; i < n; ++i) {
    if (WiFi.SSID(i) == g_cfg.ssid) found = i;
  }
  if (found >= 0) {
    snprintf(line, sizeof(line), "wifi: network seen ch %ld %ld dBm", static_cast<long>(WiFi.channel(found)),
             static_cast<long>(WiFi.RSSI(found)));
  } else {
    snprintf(line, sizeof(line), "wifi: network not among %d 2.4 GHz ones", n);
  }
  Say(line);
  WiFi.scanDelete();
}

bool ConnectSta() {
  if (g_cfg.ssid[0] == '\0') return false;
  static bool hooked = false;
  if (!hooked) {
    WiFi.onEvent([](arduino_event_id_t, arduino_event_info_t info) { g_disc_reason = info.wifi_sta_disconnected.reason; },
                 ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
    hooked = true;
  }
  g_disc_reason = 0;
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(g_cfg.host);
  WiFi.setAutoReconnect(true);
  WiFi.begin(g_cfg.ssid, g_cfg.pass);
  SetDesc("connecting");
  const uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < kStaTimeoutMs) vTaskDelay(pdMS_TO_TICKS(100));
  if (WiFi.status() == WL_CONNECTED) return true;
  DiagnoseSta();
  return false;
}

bool StartAp() {
  if (strlen(g_cfg.appass) < 8) return false;  // never an open access point
  uint8_t mac[6];
  WiFi.macAddress(mac);
  char ssid[24];
  snprintf(ssid, sizeof(ssid), "NiuNiu-%02X%02X", mac[4], mac[5]);
  WiFi.mode(WIFI_AP);
  return WiFi.softAP(ssid, g_cfg.appass);
}

SemaphoreHandle_t g_driver_sem = nullptr;
bool g_driver_ok = false;

void InitDriver() {
  LoadConfig();
  if (strcmp(g_cfg.mode, "off") != 0) {
    WiFi.persistent(false);
    g_driver_ok = WiFi.mode(WIFI_STA);
  }
  xSemaphoreGive(g_driver_sem);
}

void Bring() {
  LoadConfig();
  WiFi.persistent(false);
  WiFi.softAPdisconnect(false);
  WiFi.disconnect(false);
  const bool sta_mode = strcmp(g_cfg.mode, "ap") != 0 && strcmp(g_cfg.mode, "off") != 0;
  const bool ap_mode = !strcmp(g_cfg.mode, "ap") || !strcmp(g_cfg.mode, "sta+ap");
  if (!strcmp(g_cfg.mode, "off")) {
    WiFi.mode(WIFI_OFF);
    SetDesc("off");
    Say("wifi: off (mode off)");
    return;
  }
  char text[64];
  if (sta_mode && ConnectSta()) {
    esp_wifi_set_ps(WIFI_PS_NONE);  // no modem sleep: an `off` must not wait for a beacon
    snprintf(text, sizeof(text), "sta %s", WiFi.localIP().toString().c_str());
  } else if (ap_mode && StartAp()) {
    snprintf(text, sizeof(text), "ap %s %s", WiFi.softAPIP().toString().c_str(), WiFi.softAPSSID().c_str());
  } else {
    WiFi.mode(WIFI_OFF);
    SetDesc(g_cfg.ssid[0] ? "off: network not joined, no AP password" : "off: not provisioned");
    Say(g_cfg.ssid[0] ? "wifi: not joined; no AP password: off" : "wifi: not provisioned (niuniu.py wifi)");
    return;
  }
  MDNS.end();
  if (MDNS.begin(g_cfg.host)) {
    MDNS.addService("http", "tcp", 80);
    MDNS.addService("niuniu", "tcp", 80);
  }
  StartServers();
  SetDesc(text);
  char say[128];
  snprintf(say, sizeof(say), "wifi: %s %s.local%s", text, g_cfg.host, g_cfg.have_token ? "" : " NO TOKEN");
  Say(say);
}

void NetTask(void*) {
  InitDriver();
  vTaskDelay(pdMS_TO_TICKS(200));
  Bring();
  for (;;) {
    if (g_apply.exchange(false)) {
      Say("wifi: applying new settings");
      vTaskDelay(pdMS_TO_TICKS(100));
      Bring();
    }
    if (WiFi.getMode() == WIFI_STA) {
      char text[64];
      if (WiFi.status() == WL_CONNECTED) {
        snprintf(text, sizeof(text), "sta %s %ddBm", WiFi.localIP().toString().c_str(), WiFi.RSSI());
      } else {
        snprintf(text, sizeof(text), "sta reconnecting");
      }
      SetDesc(text);
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

}  // namespace

void NetStart() {
  g_driver_sem = xSemaphoreCreateBinary();
  xTaskCreatePinnedToCore(NetTask, "net", 6144, nullptr, 2, nullptr, 0);
}

bool NetWaitDriver(uint32_t timeout_ms) {
  return g_driver_sem != nullptr && xSemaphoreTake(g_driver_sem, pdMS_TO_TICKS(timeout_ms)) == pdTRUE && g_driver_ok;
}

void NetRequestApply() { g_apply.store(true); }

void NetDescribe(char* out, size_t n) {
  portENTER_CRITICAL(&g_mux);
  strncpy(out, g_desc, n - 1);
  out[n - 1] = '\0';
  portEXIT_CRITICAL(&g_mux);
}

bool NetTakeLog(char* out, size_t n) {
  bool have = false;
  portENTER_CRITICAL(&g_mux);
  if (g_log_count > 0) {
    strncpy(out, g_log_msg[g_log_head], n - 1);
    out[n - 1] = '\0';
    g_log_head = (g_log_head + 1) % kLogQueue;
    --g_log_count;
    have = true;
  }
  portEXIT_CRITICAL(&g_mux);
  return have;
}

bool NetSetSetting(const char* key, const uint8_t* value, size_t n) {
  Preferences p;
  if (!p.begin(kNvs, false)) return false;
  bool ok = false;
  char s[81];
  const size_t m = n < sizeof(s) - 1 ? n : sizeof(s) - 1;
  memcpy(s, value, m);
  s[m] = '\0';
  if (!strcmp(key, "token")) {
    ok = n == 32 && p.putBytes("token", value, n) == n;
  } else if (!strcmp(key, "ssid")) {
    ok = n >= 1 && n <= 32 && p.putString("ssid", s) == n;
  } else if (!strcmp(key, "pass")) {
    ok = n <= 64 && (n == 0 ? p.remove("pass") || true : p.putString("pass", s) == n);
  } else if (!strcmp(key, "host")) {
    bool clean = n >= 1 && n <= 32;
    for (size_t i = 0; i < n && clean; ++i) clean = isalnum(s[i]) || s[i] == '-';
    ok = clean && p.putString("host", s) == n;
  } else if (!strcmp(key, "appass")) {
    ok = (n == 0 || (n >= 8 && n <= 64)) && (n == 0 ? p.remove("appass") || true : p.putString("appass", s) == n);
  } else if (!strcmp(key, "mode")) {
    ok = (!strcmp(s, "sta") || !strcmp(s, "ap") || !strcmp(s, "sta+ap") || !strcmp(s, "off")) && p.putString("mode", s) == n;
  }
  p.end();
  return ok;
}

bool NetClearSettings() {
  Preferences p;
  if (!p.begin(kNvs, false)) return false;
  const bool ok = p.clear();
  p.end();
  return ok;
}

void NetSettingsSummary(char* out, size_t n) {
  Preferences p;
  if (!p.begin(kNvs, true)) {
    snprintf(out, n, "none");
    return;
  }
  char host[33] = "niuniu", mode[8] = "sta+ap";
  if (p.isKey("host")) p.getString("host", host, sizeof(host));
  if (p.isKey("mode")) p.getString("mode", mode, sizeof(mode));
  snprintf(out, n, "%s%s%s%shost=%s mode=%s", p.isKey("ssid") ? "ssid " : "", p.isKey("pass") ? "pass " : "",
           p.isKey("appass") ? "appass " : "", p.isKey("token") ? "token " : "NO-TOKEN ", host, mode);
  p.end();
}

}  // namespace niu
