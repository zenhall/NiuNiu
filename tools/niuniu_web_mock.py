#!/usr/bin/env python3
"""NiuNiu 手机网页的模拟板子：不用机器人，在电脑（或同一 WiFi 的手机）上打开遥控网页。

它提供和固件一样的 GET /、GET /status、POST /off、POST /cmd，页面就是固件里嵌的那一份
（从 firmware/src/niu_web_page.h 的 NIUWEB 标记之间读出）。模拟的板子按固件的规则走：起始时卸力、腰部塌着
（waist_pitch −60°、十字倾斜 27°、整体 3°），`stand` 按新规则判断并从实测姿态起立（2.6 s），`run lease`、指令限幅、
1 s 指令超时、3 s 租约到期回到站立、`stop`、`off`、`kick`。/cmd 的权限也和固件一样（不需要配对）：
niu_cmd_access.h 的 kOpenCommands 里的驾驶 / 只读命令只要带 X-NiuNiu 头（或 X-Ostr-Auth，不校验），其余命令要
niuniu.py 那样的 HMAC 签名；POST /ota 一律要签名（模拟板子只检查签名，不收镜像）。

    python3 tools/niuniu_web_mock.py                 # http://127.0.0.1:8765/
    python3 tools/niuniu_web_mock.py --lan           # 让同一 WiFi 的手机也能打开（监听 0.0.0.0）
    python3 tools/niuniu_web_mock.py --pose side     # 侧躺：stand 应被拒绝
    python3 tools/niuniu_web_mock.py --volt 6.6      # 电池低：stand 应被拒绝

模拟断网：POST /mock/drop?s=5（之后 5 s 内所有请求都不回答）。签名用的 token 是每次启动随机生成的模拟值，不是板子的。
只用标准库，不下载任何东西。
"""
from __future__ import annotations

import argparse
import hashlib
import hmac
import json
import math
import re
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

PAGE_H = Path(__file__).resolve().parents[1] / "firmware" / "src" / "niu_web_page.h"
CONFIG_H = PAGE_H.parent / "niu_config.h"
ACCESS_H = PAGE_H.parent / "niu_cmd_access.h"


def page_text() -> str:
    s = PAGE_H.read_text(encoding="utf-8")
    m = re.search(r'R"NIUWEB\((.*)\)NIUWEB"', s, re.S)
    if not m:
        raise SystemExit(f"NIUWEB markers not found in {PAGE_H}")
    return m.group(1)


def open_commands() -> list:
    """kOpenCommands of niu_cmd_access.h as (word, sub) pairs; sub None = any arguments, "" = none."""
    text = ACCESS_H.read_text()
    m = re.search(r"kOpenCommands\[\]\s*=\s*\{(.*?)\};", text, re.S)
    if not m:
        raise SystemExit(f"kOpenCommands not found in {ACCESS_H}")
    out = []
    for word, sub in re.findall(r'\{\s*"([^"]+)"\s*,\s*(nullptr|"[^"]*")\s*\}', m.group(1)):
        out.append((word, None if sub == "nullptr" else sub.strip('"')))
    if not out:
        raise SystemExit(f"kOpenCommands is empty in {ACCESS_H}")
    return out


OPEN_COMMANDS = open_commands()


def command_is_open(line: str) -> bool:  # CommandIsOpen
    line = line.split("\0", 1)[0]
    words = re.split(r"[ \t\r\n]+", line.strip(" \t\r\n"))
    w0 = words[0] if words and words[0] else ""
    w1 = words[1] if len(words) > 1 else ""
    if not w0 or len(w0) > 15:
        return False
    for word, sub in OPEN_COMMANDS:
        if w0 == word:
            if sub is None:
                return True
            return len(w1) <= 15 and w1 == sub
    return False


def config_value(name: str) -> float:
    m = re.search(rf"constexpr \w+ {name} = (-?[\d.]+)f?;", CONFIG_H.read_text())
    if not m:
        raise SystemExit(f"{name} not in {CONFIG_H}")
    return float(m.group(1))


VX_MIN, VX_MAX, WZ_MAX = config_value("kVxMin"), config_value("kVxMax"), config_value("kWzMax")
CMD_TIMEOUT = config_value("kCmdTimeoutMs") / 1000
LEASE = config_value("kRunLeaseMs") / 1000
TILT_START, TILT_CROSS_MAX, TILT_OFF = config_value("kTiltStartDeg"), config_value("kTiltStandCrossMaxDeg"), config_value("kTiltOffDeg")
RAMP_MIN, RAMP_AVG, RAMP_MAX = config_value("kStandRampS"), config_value("kStandRampAvgRadS"), config_value("kStandRampMaxS")
STOP_RAMP = config_value("kStopRampS")


def config_array(name: str) -> list:
    m = re.search(rf"constexpr \w+(?: \w+)?\*? {name}\[\w+\] = \{{([^}}]*)\}};", CONFIG_H.read_text())
    if not m:
        raise SystemExit(f"{name} not in {CONFIG_H}")
    return [x.strip().strip('"').rstrip("f") for x in m.group(1).split(",")]


KICK_NAMES = config_array("kKickNames")
KICK_DEFAULT = [float(x) for x in config_array("kKickDefault")]
KICK_LO = [float(x) for x in config_array("kKickLo")]
KICK_HI = [float(x) for x in config_array("kKickHi")]
KICK_HOLD, KICK_RETURN = config_value("kKickHoldS"), config_value("kKickReturnS")


def kick_phase(p: list, t: float) -> str:  # KickTargets' phases
    t1 = p[7]; t2 = t1 + p[8]; t3 = t2 + KICK_HOLD; t4 = t3 + KICK_RETURN; t5 = t4 + p[7]
    return ("shift" if t < t1 else "wind" if t < t2 else "strike" if t < t3 else "return" if t < t4 else
            "unshift" if t < t5 else "done")

POSES = {  # cross pitch, cross roll (deg), waist pitch (deg) with the torque off
    "folded": (27.0, 0.0, -60.0),
    "upright": (1.0, 0.5, -3.0),
    "side": (5.0, 88.0, -20.0),
    "back": (175.0, 0.0, -30.0),
}


def tilt_of(pitch: float, roll: float) -> float:
    p, r = math.radians(pitch), math.radians(roll)
    return math.degrees(math.acos(max(-1.0, min(1.0, math.cos(p) * math.cos(r)))))


def mid_tilt(pitch: float, roll: float, waist_deg: float) -> float:  # MidBodyTiltDeg
    p, r, a = math.radians(pitch), math.radians(roll), math.radians(waist_deg) / 2
    g = (math.sin(p), -math.cos(p) * math.sin(r), -math.cos(p) * math.cos(r))
    c = -(g[0] * math.sin(a) + g[2] * math.cos(a))
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


class Board:
    def __init__(self, pose: str, volt: float, refuse: str | None, token: bytes):
        self.lock = threading.Lock()
        self.token = token
        self.boot_id = f"{secrets.randbits(32):08x}"
        self.last_counter = 0
        self.rest = POSES[pose]
        self.pitch, self.roll, self.waist = self.rest
        self.volt = volt
        self.refuse = refuse
        self.mode, self.fault = "off", "none"
        self.cmd, self.cmd_at = (0.0, 0.0), -1e9
        self.lease, self.lease_at = False, 0.0
        self.ramp_t = self.ramp_s = 0.0
        self.ramp_from = 0.0
        self.recording = False
        self.kick_p = list(KICK_DEFAULT)
        self.kick_t, self.kick_ph, self.stop_leg = 0.0, "idle", 0.0
        self.drop_until = 0.0
        self.t0 = time.monotonic()
        threading.Thread(target=self._loop, daemon=True).start()

    def say(self, text: str) -> None:
        print(f"[{time.monotonic() - self.t0:7.2f}] {text}", flush=True)

    # ---- the 50 Hz loop ----
    def _loop(self) -> None:
        last = time.monotonic()
        while True:
            time.sleep(0.02)
            now = time.monotonic()
            with self.lock:
                self._cycle(min(0.1, now - last))
            last = now

    def _cycle(self, dt: float) -> None:
        now = time.monotonic()
        if self.mode in ("stand_ramp", "stop_ramp"):
            self.ramp_t += dt
            s = min(1.0, self.ramp_t / self.ramp_s)
            s = s * s * (3 - 2 * s)
            if self.mode == "stand_ramp":
                self.waist = self.ramp_from * (1 - s)
                self.pitch = self.rest[0] * (1 - s) if self.rest[1] < 45 else self.pitch
            if self.ramp_t >= self.ramp_s - 1e-4:
                self.mode = "stand"
                self.say("ramp done: stand")
        elif self.mode in ("off", "fault"):  # the waist sags back
            k = 1 - math.exp(-dt / 0.4)
            self.waist += (self.rest[2] - self.waist) * k
            self.pitch += (self.rest[0] - self.pitch) * k
        if self.mode == "kick":
            self.kick_t += dt
            if self.kick_ph in ("stop_leg", "stop_shift"):
                self.kick_ph = "stop_leg" if self.kick_t < self.stop_leg else "stop_shift"
                if self.kick_t >= self.stop_leg + self.kick_p[7]:
                    self.mode, self.kick_ph = "stand", "idle"
                    self.say("kick stopped: stand")
            else:
                self.kick_ph = kick_phase(self.kick_p, self.kick_t)
                if self.kick_ph == "done":
                    self.mode, self.kick_ph = "stand", "idle"
                    self.say("kick done: stand")
        if self.mode == "run":
            if self.lease and now - self.lease_at > LEASE:
                self.lease = False
                self.mode, self.ramp_t, self.ramp_s = "stop_ramp", 0.0, STOP_RAMP
                self.cmd_at = -1e9
                self.say(f"run lease: no command for {LEASE:.0f} s: stop (back to the stand)")
        else:
            self.lease = False
        if self.mode not in ("run", "stop_ramp", "kick") and self.recording:
            self.recording = False
            self.say("run log closed")
        tilt = tilt_of(self.pitch, self.roll)
        watched = mid_tilt(self.pitch, self.roll, self.waist) if self.mode == "stand_ramp" else tilt
        if self.mode not in ("off", "fault") and watched > TILT_OFF:
            self.mode, self.fault = "fault", "tilt"
            self.say("FAULT tilt")

    def cmd_now(self) -> tuple[float, float]:
        return self.cmd if time.monotonic() - self.cmd_at <= CMD_TIMEOUT else (0.0, 0.0)

    def status(self) -> dict:
        with self.lock:
            tilt = tilt_of(self.pitch, self.roll)
            return {
                "robot": "niuniu", "boot_id": self.boot_id, "build": "mock", "net": "sta 127.0.0.1 -58dBm",
                "uptime_ms": int((time.monotonic() - self.t0) * 1000), "mode": self.mode, "fault": self.fault,
                "fault_joint": -1, "torque_on": self.mode not in ("off", "fault"), "calib_missing": "",
                "servos": {"present": 63, "volt_min": self.volt,
                           "q_deg": [0.0, round(self.waist, 1), 0.0, 0.0, 0.0, 0.0]},
                "imu": {"ok": True, "bias": True, "roll_deg": round(self.roll, 1), "pitch_deg": round(self.pitch, 1),
                        "tilt_deg": round(tilt, 1), "mid_tilt_deg": round(mid_tilt(self.pitch, self.roll, self.waist), 1)},
                "cmd": [round(c, 3) for c in self.cmd_now()], "lease": self.lease, "ramp_s": round(self.ramp_s, 1),
                "kick": {"phase": self.kick_ph if self.mode == "kick" else "idle", "t": round(self.kick_t, 2),
                         "T": round(2 * self.kick_p[7] + self.kick_p[8] + KICK_HOLD + KICK_RETURN, 2),
                         "p": [round(x, 3) for x in self.kick_p]},
                "log": {"ok": True, "recording": self.recording, "saving": False, "full": False},
                "hw": {"board": "niuniu_ostr_v1", "vbat": self.volt},
            }

    def auth(self, header: str | None, method: str, uri: str, body, sha_hex: bool = False) -> int:
        if not header or ":" not in header:
            return 401
        c, mac = header.split(":", 1)
        if not c.isdigit() or len(mac) != 64:
            return 401
        digest = body if sha_hex else hashlib.sha256(body).hexdigest()  # /ota: the declared X-Ota-Sha256
        msg = f"{self.boot_id}|{c}|{method}|{uri}|{digest}".encode()
        if not hmac.compare_digest(hmac.new(self.token, msg, hashlib.sha256).hexdigest(), mac.lower()):
            return 401
        with self.lock:
            if int(c) <= self.last_counter:
                return 409
            self.last_counter = int(c)
        return 0

    def _kick_show(self) -> str:
        T = 2 * self.kick_p[7] + self.kick_p[8] + KICK_HOLD + KICK_RETURN
        return " ".join(f"{n}={v:.3f}" for n, v in zip(KICK_NAMES, self.kick_p)) + f" duration={T:.2f}s"

    def _kick(self, w: list, tilt: float) -> tuple[int, str]:  # under the lock
        sub = w[1] if len(w) > 1 else ""
        if sub == "show":
            return 0, self._kick_show()
        if sub == "bounds":
            return 0, " ".join(f"{n}={lo:.2f}..{hi:.2f}" for n, lo, hi in zip(KICK_NAMES, KICK_LO, KICK_HI))
        if sub in ("set", "reset"):
            if self.mode == "kick":
                return 409, "kick playing: change the parameters after it"
            if sub == "reset":
                self.kick_p = list(KICK_DEFAULT)
                return 0, self._kick_show()
            if len(w) < 4 or w[2] not in KICK_NAMES:
                return 400, "kick set <name> <value> (names: " + " ".join(KICK_NAMES) + "; rad, s)"
            i = KICK_NAMES.index(w[2])
            try:
                v = float(w[3])
            except ValueError:
                return 400, f"kick set: bad number '{w[3]}'"
            if not (KICK_LO[i] <= v <= KICK_HI[i]):
                return 400, f"kick set: {w[2]} must be within {KICK_LO[i]:.2f}..{KICK_HI[i]:.2f}"
            self.kick_p[i] = v
            return 0, self._kick_show()
        if sub:
            return 400, "kick [show | bounds | set <name> <value> | reset]"
        if self.mode == "kick":
            return 409, "kick already playing"
        if self.mode in ("run", "stop_ramp"):
            return 400, "running: use stop"
        if self.mode != "stand":
            return 400, "wait for the stand" if self.mode == "stand_ramp" else "stand first"
        if not (tilt <= TILT_START):
            return 400, "not upright"
        self.mode, self.kick_t, self.kick_ph, self.recording = "kick", 0.0, "shift", True
        T = 2 * self.kick_p[7] + self.kick_p[8] + KICK_HOLD + KICK_RETURN
        self.say(f"kick ({T:.2f} s)")
        return 0, (f"kick: {T:.2f} s (FL windup {math.degrees(self.kick_p[5]):.0f} deg, kick "
                   f"{math.degrees(self.kick_p[6]):.0f} deg); recording")

    def off(self, why: str) -> None:
        with self.lock:
            if self.mode != "off":
                self.say(f"torque off ({why})")
            self.mode, self.fault, self.lease, self.cmd_at = "off", "none", False, -1e9

    def exec(self, line: str) -> tuple[int, str]:
        w = line.split()
        if not w:
            return 400, "empty"
        c = w[0]
        with self.lock:
            tilt = tilt_of(self.pitch, self.roll)
            mid = mid_tilt(self.pitch, self.roll, self.waist)
            if c == "stand":
                if self.mode == "kick":
                    return 400, "kicking: wait or stop"
                if self.mode in ("stand", "stand_ramp"):
                    return 0, "standing"
                if self.mode in ("run", "stop_ramp"):
                    return 409, "running: use stop"
                if self.mode == "fault":
                    return 409, "fault latched: send off first"
                if self.refuse:
                    return 400, self.refuse
                if self.volt < 6.8:
                    return 400, "battery low"
                if not (mid <= TILT_START and tilt <= TILT_CROSS_MAX):
                    return 400, "not upright"
                self.ramp_from = self.waist
                self.ramp_s = min(RAMP_MAX, max(RAMP_MIN, abs(math.radians(self.waist)) / RAMP_AVG))
                self.ramp_t, self.mode = 0.0, "stand_ramp"
                self.say(f"stand from waist {self.waist:.0f} deg, mid {mid:.0f}, cross {tilt:.0f}: ramp {self.ramp_s:.1f} s")
                return 0, (f"standing up over {self.ramp_s:.1f} s from waist_pitch {self.waist:.0f} deg, mid body "
                           f"{mid:.0f} deg, cross {tilt:.0f} deg (gains P 8000 D 600)")
            if c == "run":
                lease = len(w) > 1 and w[1] == "lease"
                if self.mode == "kick":
                    return 400, "kicking: wait or stop"
                if self.mode == "run":
                    if lease:
                        self.lease, self.lease_at = True, time.monotonic()
                    return 0, "running" + ("; lease on" if lease else "")
                if self.mode == "fault":
                    return 400, "fault latched: send off first"
                if not (tilt <= TILT_START):
                    return 400, "not upright"
                if self.mode in ("stand_ramp", "stop_ramp"):
                    return 400, "wait for the stand"
                if self.mode != "stand":
                    return 400, "stand first"
                self.mode, self.recording = "run", True
                self.lease, self.lease_at = lease, time.monotonic()
                self.say(f"run{' lease' if lease else ''}")
                return 0, "policy 7a759462 running; cmd 0.000 0.000" + ("; lease: back to the stand when no cmd comes for 3 s" if lease else "")
            if c == "cmd":
                try:
                    vx, wz = float(w[1]), float(w[2])
                except (IndexError, ValueError):
                    return 400, "cmd <vx m/s> <wz rad/s>"
                if not (math.isfinite(vx) and math.isfinite(wz)):
                    return 400, "bad numbers"
                self.cmd = (min(VX_MAX, max(VX_MIN, vx)), min(WZ_MAX, max(-WZ_MAX, wz)))
                self.cmd_at = self.lease_at = time.monotonic()
                if vx or wz:
                    self.say(f"cmd {self.cmd[0]:.3f} {self.cmd[1]:.3f}")
                return 0, (f"cmd {self.cmd[0]:.3f} {self.cmd[1]:.3f} (clamped to vx {VX_MIN:.2f}..{VX_MAX:.2f}, "
                           f"|wz| <= {WZ_MAX:.2f}; 0 after 1000 ms without a new one)")
            if c == "kick":
                return self._kick(w, tilt)
            if c == "stop":
                if self.mode == "kick" and self.kick_ph in ("shift", "wind", "strike"):
                    self.stop_leg = KICK_RETURN if self.kick_ph != "shift" else 0.0
                    self.kick_t, self.kick_ph = 0.0, "stop_leg" if self.stop_leg else "stop_shift"
                    self.say("stop during the kick")
                if self.mode == "run":
                    self.mode, self.ramp_t, self.ramp_s = "stop_ramp", 0.0, STOP_RAMP
                    self.say("stop")
                self.cmd_at = -1e9
                return 0, self.mode
        if c == "off":
            self.off("cmd off")
            return 0, "torque off"
        if c in ("status", "hello"):
            return 0, json.dumps(self.status())
        return 400, f"unknown command '{c}' (mock)"


AUTH_TEXT = {401: "bad or missing X-Ostr-Auth (this command needs niuniu.py's token)", 409: "replayed counter"}


def make_handler(board: Board, page: bytes):
    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):  # quiet: the board's events are printed instead
            pass

        def _dropped(self) -> bool:
            if time.monotonic() < board.drop_until:
                time.sleep(max(0.0, board.drop_until - time.monotonic()))
                self.close_connection = True
                return True
            return False

        def _send(self, code: int, ctype: str, data: bytes, cache=False):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            if not cache:
                self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def _json(self, code: int, d: dict):
            self._send(code, "application/json", json.dumps(d).encode())

        def do_GET(self):
            if self._dropped():
                return
            path = urlparse(self.path).path
            if path == "/":
                return self._send(200, "text/html; charset=utf-8", page)
            if path == "/status":
                return self._json(200, board.status())
            return self._json(404, {"ok": False, "code": 404, "error": "Not Found"})

        def do_POST(self):
            u = urlparse(self.path)
            n = int(self.headers.get("Content-Length") or 0)
            body = self.rfile.read(n) if n else b""
            if u.path == "/mock/drop":
                s = float(parse_qs(u.query).get("s", ["5"])[0])
                board.drop_until = time.monotonic() + s
                board.say(f"mock: WiFi dropped for {s:.0f} s")
                return self._json(200, {"ok": True})
            if self._dropped():
                return
            if u.path == "/off":
                board.off("WiFi /off")
                return self._json(200, {"ok": True, "text": "torque off requested"})
            if u.path == "/ota":  # only the auth: a signed upload is answered, nothing is flashed
                a = board.auth(self.headers.get("X-Ostr-Auth"), "POST", "/ota", self.headers.get("X-Ota-Sha256", ""),
                               sha_hex=True)
                if a:
                    return self._json(a, {"ok": False, "code": a, "error": AUTH_TEXT.get(a, AUTH_TEXT[401])})
                return self._json(400, {"ok": False, "code": 400, "error": "mock: no OTA"})
            if u.path == "/cmd":
                line = body.decode("utf-8", "replace")
                if command_is_open(line):
                    if not (self.headers.get("X-NiuNiu") or self.headers.get("X-Ostr-Auth")):
                        board.say(f"refused '{line}': missing X-NiuNiu header")
                        return self._json(400, {"ok": False, "code": 400, "error": "missing X-NiuNiu header"})
                else:
                    a = board.auth(self.headers.get("X-Ostr-Auth"), "POST", "/cmd", body)
                    if a:
                        text = AUTH_TEXT.get(a, AUTH_TEXT[401])
                        board.say(f"auth refused ({a}) for '{line}': {text}")
                        return self._json(a, {"ok": False, "code": a, "error": text})
                code, text = board.exec(body.decode("utf-8", "replace"))
                if code:
                    board.say(f"refused '{body.decode()}': {text}")
                http = code or 200
                return self._json(http, {"ok": code == 0, "code": http, "text": text})
            return self._json(404, {"ok": False, "code": 404, "error": "Not Found"})

    return H


def serve(port: int, lan: bool, pose: str, volt: float, refuse: str | None, token: bytes | None = None):
    token = token or secrets.token_bytes(32)
    board = Board(pose, volt, refuse, token)
    srv = ThreadingHTTPServer(("0.0.0.0" if lan else "127.0.0.1", port), make_handler(board, page_text().encode()))
    srv.daemon_threads = True
    return srv, board


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--lan", action="store_true", help="监听 0.0.0.0（手机经 WiFi 打开）")
    ap.add_argument("--pose", choices=sorted(POSES), default="folded", help="卸力时的姿态（默认 folded：腰塌着）")
    ap.add_argument("--volt", type=float, default=7.6)
    ap.add_argument("--refuse", default=None, help="stand 一律以这个理由拒绝，例如 'not all six servos answer'")
    a = ap.parse_args()
    srv, board = serve(a.port, a.lan, a.pose, a.volt, a.refuse)
    host = "<这台电脑的 IP>" if a.lan else "127.0.0.1"
    print(f"模拟板子：http://{host}:{a.port}/   （不需要配对，Ctrl-C 结束）", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
