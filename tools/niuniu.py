#!/usr/bin/env python3
"""NiuNiu 的上位机工具：经 USB 串口或 WiFi 跟板子上的 NiuNiu 固件（firmware）说话。

在仓库根目录运行（用仓库的 .venv）：

    .venv/bin/python tools/niuniu.py status                 # USB（自动找 /dev/cu.usbmodem*、/dev/ttyACM*）
    .venv/bin/python tools/niuniu.py --wifi status          # WiFi（niuniu.local，或 --wifi 192.168.x.y）
    .venv/bin/python tools/niuniu.py scan
    .venv/bin/python tools/niuniu.py setid --all            # 逐个关节分配 ID 41-46（每次只插一根舵机线）
    .venv/bin/python tools/niuniu.py calib zero | signs | imu | show
    .venv/bin/python tools/niuniu.py jog FL 5
    .venv/bin/python tools/niuniu.py sweep FL               # 台架：单个舵机走全行程（不需要标定，只能 USB）
    .venv/bin/python tools/niuniu.py stand | run [vx wz] | cmd vx wz | stop | off
    .venv/bin/python tools/niuniu.py logs                   # 下载新的运行记录到 robot_logs/
    .venv/bin/python tools/niuniu.py wifi                   # 经 USB 配网（密码在你自己的终端里输入，不落盘）
    .venv/bin/python tools/niuniu.py flash | ota <bin>      # 只打印将要做什么；加 --yes 才真的执行
    .venv/bin/python tools/niuniu.py raw "calib show"       # 任意一条固件命令

每一步都会用中文写出你下一步要在机器人上做什么。固件命令和安全规则见 firmware/README.md。
WiFi 的 token 和地址存在 ~/.config/ostrbot/niuniu.json（权限 600，不在仓库里）。
"""

from __future__ import annotations

import argparse
import getpass
import glob
import hashlib
import hmac
import http.client
import json
import os
import re
import secrets
import select
import struct
import subprocess
import sys
import time
import zlib
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
FW = REPO / "firmware"
LOGS = REPO / "robot_logs"
CONFIG = Path(os.environ.get("NIUNIU_CONFIG", Path.home() / ".config" / "ostrbot" / "niuniu.json"))
IMAGE_TAG = b"NIUNIU_IMAGE=1;"
JOINTS = ["waist_yaw", "waist_pitch", "FL", "FR", "RL", "RR"]
IDS = dict(zip(JOINTS, range(41, 47)))
ZH = {"waist_yaw": "腰部 yaw（水平转）", "waist_pitch": "腰部 pitch（俯仰）", "FL": "左前腿 FL", "FR": "右前腿 FR",
      "RL": "左后腿 RL", "RR": "右后腿 RR"}
POSITIVE = {
    "waist_yaw": "前半身相对后半身向左转（从上往下看是逆时针）",
    "waist_pitch": "前半身低头（鼻子朝下）",
    "FL": "脚往后摆（腿从竖直向下转向机器人尾部）",
    "FR": "脚往后摆（腿从竖直向下转向机器人尾部）",
    "RL": "脚往后摆（腿从竖直向下转向机器人尾部）",
    "RR": "脚往后摆（腿从竖直向下转向机器人尾部）",
}
# Common firmware refusals, in Chinese.
REASONS = {
    "calibration incomplete": "标定没做完（先 calib zero / signs / imu）",
    "not all six servos answer": "不是六个舵机都在回答（检查线和电池）",
    "no IMU": "IMU 没有数据",
    "battery low": "电池电压低（< 6.8 V），先充电",
    "not upright": "机身没摆正：stand 要整体（腰部折中后）倾斜 ≤ 20°、十字 ≤ 50°；run 要十字本身 ≤ 20°。侧躺/翻倒先扶正",
    "not at the stand pose": "还没站好：有关节不在行走范围内（腰 ±34°）。等站立完成，或 off 后重新 stand",
    "waist beyond its travel": "腰部超出舵机行程：用手把腰往直的方向拨回一些",
    "gyro bias: no still second yet": "陀螺零偏还没测到：让机器人静止 1 秒（或 raw \"imu bias\" 后静止）",
    "policy was not trained with the IMU on the cross": "固件里的策略不是按 IMU 在十字件上训练的（需要 niuniu_walk_base 导出后重新生成）",
    "torque on: send off first": "舵机正上力：先 off",
    "fault latched: send off first": "有保护触发过：先 off 清除",
    "stand first": "先 stand",
    "wait for the stand": "等站立过渡（1.5 s）结束",
    "joint range too small": "有关节零点一侧剩的行程不够（腿每侧至少 40°，腰每侧 34°）：`calib show` 看是哪个，必要时把舵盘换个齿重装",
    "sweeping: send off first": "正在 sweep：先 off",
    "kick already playing": "正在踢球",
    "kicking: wait or stop": "正在踢球：等它做完（约 2.5 s），或 stop",
    "wind-up is beyond": "后摆角度超出左前腿限位：kick set windup 调小",
    "kick angle is beyond": "踢出角度超出左前腿限位：kick set kick 调小（绝对值）",
    "weight-shift pose is beyond": "重心转移姿态超出关节限位：调小 yaw / pitch / FR / RL / RR",
    "kick parameter out of bounds": "踢球参数超出允许范围：kick show / kick bounds",
}


def say(text: str) -> None:
    print(f"\n>>> {text}", flush=True)


def wait_enter(text: str) -> None:
    say(text)
    input("    准备好了按回车（Ctrl-C 取消）… ")


def zh_reason(text: str) -> str:
    for k, v in REASONS.items():
        if k in text:
            return f"{text}\n    → {v}"
    return text


class Refused(RuntimeError):
    pass


# ---- transports -------------------------------------------------------------------------------------------------------

class Usb:
    """Line protocol: send '<tag> <command>', the board answers '@<tag> ok|err <text>'. '#' lines are events, '~' watch."""

    def __init__(self, port: str | None):
        import serial  # pyserial, in the repo's .venv

        if port is None:
            ports = sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*"))  # macOS, Linux
            if not ports:
                raise SystemExit("找不到 /dev/cu.usbmodem* 或 /dev/ttyACM*：板子没插 USB，或者没烧固件（空白模组会反复重启）。用 --port 指定。")
            if len(ports) > 1:
                raise SystemExit(f"有多个 USB 串口 {ports}：用 --port 指定 NiuNiu 的那个")
            port = ports[0]
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = 115200
        self.ser.timeout = 0.05
        # DTR and RTS stay asserted (pyserial's default). Measured on the board 2026-12-17: with both lowered before the
        # open, macOS's driver raises them and pyserial then drops DTR first, which the USB-Serial-JTAG reads as a
        # reset request, so every command rebooted the board (torque off, calibration poses lost). With both left
        # high neither the open nor the close resets it.
        self.ser.open()
        self.tag = int(time.time()) % 100000
        self.buf = b""
        self.on_line = None

    def _lines(self, timeout: float):
        # Lines that came in with an earlier read (after the reply that ended the last request) first.
        while b"\n" in self.buf:
            line, self.buf = self.buf.split(b"\n", 1)
            yield line.decode("utf-8", "replace").rstrip("\r")
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            chunk = self.ser.read(4096)
            if chunk:
                self.buf += chunk
                while b"\n" in self.buf:
                    line, self.buf = self.buf.split(b"\n", 1)
                    yield line.decode("utf-8", "replace").rstrip("\r")
            elif not chunk:
                continue

    def request(self, cmd: str, timeout: float = 5.0, raw_lines=None) -> str:
        self.tag += 1
        tag = str(self.tag)
        self.ser.write(f"{tag} {cmd}\n".encode())
        for line in self._lines(timeout):
            if line.startswith(f"@{tag} "):
                _, status, *rest = line.split(" ", 2)
                text = rest[0] if rest else ""
                if raw_lines is not None and status == "ok" and text.startswith("begin"):
                    return text
                if status != "ok":
                    raise Refused(text)
                return text
            if raw_lines is not None and line.startswith("="):
                raw_lines.append(line)
            elif line.startswith("#"):
                print(f"    [板子] {line[2:]}")
            elif line.startswith("~") and self.on_line:
                self.on_line(line)
        raise SystemExit(f"板子 {timeout:.0f} s 内没有回答 '{cmd}'（固件没跑？另一个程序占着串口？）")

    def read_export(self, timeout: float = 120.0) -> tuple[bytes, dict]:
        out = bytearray()
        import base64
        for line in self._lines(timeout):
            if line.startswith("="):
                out += base64.b64decode(line[1:])
            elif line.startswith("@") and " ok end " in line:
                info = dict(kv.split("=") for kv in line.split(" ok end ", 1)[1].split())
                return bytes(out), info
            elif line.startswith("#"):
                print(f"    [板子] {line[2:]}")
        raise SystemExit("记录下载超时")

    def poll_watch(self, seconds: float, show) -> None:
        for line in self._lines(seconds):
            if line.startswith("~"):
                show(line)
            elif line.startswith("#"):
                print(f"    [板子] {line[2:]}")


def load_config() -> dict:
    return json.loads(CONFIG.read_text()) if CONFIG.exists() else {}


def save_config(cfg: dict) -> None:
    CONFIG.parent.mkdir(parents=True, exist_ok=True)
    tmp = CONFIG.with_suffix(".tmp")
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as f:
        json.dump(cfg, f, indent=1)
    os.replace(tmp, CONFIG)
    os.chmod(CONFIG, 0o600)


class Wifi:
    """HTTP on :80 (status, off, cmd) and :8080 (logs, ota); auth: HMAC-SHA256 with the board's token."""

    def __init__(self, host: str | None):
        cfg = load_config()
        self.host = host or cfg.get("host") or "niuniu.local"
        self.token = bytes.fromhex(cfg["token"]) if cfg.get("token") else None
        self.boot_id = None
        import socket
        try:
            self.addr = socket.getaddrinfo(self.host, None, socket.AF_INET)[0][4][0]
        except OSError:
            self.addr = self.host
        self.on_line = None

    def _req(self, port, method, uri, body=b"", auth=True, sha=None, timeout=8.0, headers=None):
        h = dict(headers or {})
        if auth:
            if self.token is None:
                raise SystemExit(f"没有 token：先经 USB 运行 `niuniu.py wifi`（{CONFIG}）")
            if self.boot_id is None:
                self.boot_id = self.status()["boot_id"]
            counter = time.time_ns()
            digest = sha or hashlib.sha256(body).hexdigest()
            msg = f"{self.boot_id}|{counter}|{method}|{uri}|{digest}".encode()
            h["X-Ostr-Auth"] = f"{counter}:{hmac.new(self.token, msg, hashlib.sha256).hexdigest()}"
        c = http.client.HTTPConnection(self.addr, port, timeout=timeout)
        c.request(method, uri, body=body, headers=h)
        r = c.getresponse()
        data = r.read()
        return r.status, dict(r.getheaders()), data

    def status(self) -> dict:
        st, _, data = self._req(80, "GET", "/status", auth=False, timeout=3)
        d = json.loads(data)
        if d.get("robot") != "niuniu":
            raise SystemExit(f"{self.host} 上跑的不是 NiuNiu 固件（/status 没有 robot=niuniu）：停止")
        return d

    def request(self, cmd: str, timeout: float = 8.0, raw_lines=None) -> str:
        st, _, data = self._req(80, "POST", "/cmd", body=cmd.encode(), timeout=timeout)
        if st == 401 or st == 409 and b"replayed" in data:
            self.boot_id = None  # the board rebooted: new boot id
            st, _, data = self._req(80, "POST", "/cmd", body=cmd.encode(), timeout=timeout)
        d = json.loads(data)
        if not d.get("ok"):
            raise Refused(d.get("text") or d.get("error") or str(st))
        return d["text"]

    def off(self) -> None:
        self._req(80, "POST", "/off", auth=False, timeout=2)


def cmd_phone(link, a) -> int:
    """The phone page's address. No pairing since 2026-12-19: the page's driving commands need no token."""
    if isinstance(link, Wifi):
        desc = link.status().get("net") or ""
    else:
        m = re.search(r"wifi='([^']*)'", must(link, "status"))
        desc = m.group(1) if m else ""
    words = desc.split()
    if len(words) > 1 and words[0] in ("sta", "ap"):
        ip = words[1]
    elif isinstance(link, Wifi):
        ip = link.addr
    else:
        raise SystemExit(f"机器人还没连上 WiFi（{desc or '没有 WiFi 状态'}）")
    say(f"遥控网页：http://{ip}/（不需要配对；手机和机器人在同一个 WiFi 里，用手机浏览器打开）")
    return 0


def open_link(a):
    return Wifi(a.wifi if isinstance(a.wifi, str) else None) if a.wifi is not None else Usb(a.port)


def kv(text: str) -> dict:
    out = {}
    for part in text.replace("~ ", "").split():
        if "=" in part:
            k, v = part.split("=", 1)
            out[k] = v.strip("'")
    return out


def must(link, cmd: str, timeout: float = 5.0) -> str:
    try:
        return link.request(cmd, timeout=timeout)
    except Refused as e:
        raise SystemExit(f"!! 板子拒绝了 '{cmd}'：{zh_reason(str(e))}")


# ---- commands ---------------------------------------------------------------------------------------------------------

def print_limits(text: str) -> None:
    """The per-joint limits in a firmware reply (limits_deg=FL:-52..+74,... and travel_deg=...), as a table."""
    d = kv(text.replace("[", "").replace("]", ""))
    pol = d.get("limits_deg", "")
    trav = d.get("travel_deg", "")
    if not pol or "unset" in pol:
        print("    关节限位：零点和方向都标定后才有")
        return
    tr = dict(x.split(":", 1) for x in trav.split(",") if ":" in x) if trav else {}
    print("    关节限位（度，相对零位；站立/行走用的 = 舵机行程 ∩ 策略的 ±LIM）：")
    for part in pol.split(","):
        if ":" not in part:
            continue
        name, rng = part.split(":", 1)
        extra = f"   舵机全行程 {tr[name]}" if name in tr else ""
        print(f"      {name:<12} {rng:>12}{extra}")


def cmd_status(link, a) -> int:
    if a.watch:
        try:
            while True:
                print(datetime.now().strftime("%H:%M:%S"), must(link, "status"), flush=True)
                time.sleep(a.watch)
        except KeyboardInterrupt:
            return 0
    text = must(link, "status")
    print(text)
    print_limits(text)
    if " limits=TOO_SMALL" in text:
        say("有关节的可用范围不够：`stand` 会被拒绝。用 `calib show` 看是哪个。")
    if isinstance(link, Wifi):
        print(json.dumps(link.status(), indent=1, ensure_ascii=False))
    return 0


def cmd_scan(link, a) -> int:
    say("扫描总线上所有回答的舵机 ID（约 0.5 s）…")
    text = must(link, "scan", timeout=10)
    print("   ", text)
    ids = [int(x.split("(")[0]) for x in text.split() if x[0].isdigit() and "(" in x]
    want = set(range(41, 47))
    if set(ids) == want:
        say("六个舵机都在：ID 41-46。")
    elif ids:
        missing = sorted(want - set(ids))
        other = sorted(set(ids) - want)
        if missing:
            say("缺少：" + ", ".join(f"{i} ({JOINTS[i - 41]})" for i in missing))
        if other:
            say(f"还有不是 NiuNiu 编号的 ID：{other}（出厂 ID 是 1；用 setid 改）")
    return 0


def setid_one(link, joint: str) -> bool:
    new = IDS[joint]
    wait_enter(f"只把 {ZH[joint]} 的舵机线插在板子上（其它五根都拔掉；线要用 1、3 脚对调过的那种），电池接上。"
               f"\n    它将被设成 ID {new}。")
    try:
        print("   ", link.request(f"setid {new}", timeout=15))
        return True
    except Refused as e:
        print(f"!! {e}")
        if "servos answer" in str(e):
            print("    → 总线上不是正好一个舵机：检查是不是只插了一根线、电池有没有电。")
        return False


def cmd_setid(link, a) -> int:
    if isinstance(link, Wifi):
        raise SystemExit("setid 只能经 USB")
    joints = JOINTS if a.all else [a.target if a.target in JOINTS else JOINTS[int(a.target) - 41]]
    say("给舵机写 ID：每次只插一根舵机线。固件只在总线上正好有一个舵机回答时才写，写完读回核对，只接受 41-46。")
    for j in joints:
        while not setid_one(link, j):
            if input("    重试这个关节？[Y/n] ").strip().lower() == "n":
                return 1
    wait_enter("把六根舵机线全部插回去（顺序无所谓，总线是并联的）。然后断电再上电一次，确认 ID 断电后还在。")
    return cmd_scan(link, a)


def cmd_calib(link, a) -> int:
    if a.what == "show":
        text = must(link, "calib show")
        print(text)
        print_limits(text)
        return 0
    if a.what == "zero":
        must(link, "off")
        wait_enter("零位：舵机不上力。双手扶住机器人摆成零位：四条腿都竖直朝下，腰部伸直（前后身在一条直线上、不扭不弯），"
                   "\n    保持不动约 1 秒。")
        print("   ", must(link, "calib zero", timeout=10))
        say("零位已存进板子。接下来做 calib signs（方向做完后 `calib show` 显示每个关节两侧能转多少度）。")
        return 0
    if a.what == "signs":
        must(link, "off")
        joints = a.joints or JOINTS
        bad = [j for j in joints if j not in JOINTS]
        if bad:
            raise SystemExit(f"不认识的关节 {bad}；可选 {JOINTS}")
        for j in joints:
            while True:
                wait_enter(f"{ZH[j]}：先让它停在零位附近不动。")
                must(link, f"calib sign {j} begin")
                say(f"现在用手把 {ZH[j]} 往【正方向】转 20-40°：{POSITIVE[j]}。转到位后停住，按回车。")
                print("    （下面实时显示舵机读到的转角，正负号是舵机自己的方向，不用管）")
                while True:
                    r, _, _ = select.select([sys.stdin], [], [], 0.3)
                    if r:
                        sys.stdin.readline()
                        break
                    try:
                        t = link.request(f"calib sign {j} peek", timeout=3)
                        print(f"\r    {t}      ", end="", flush=True)
                    except Refused as e:
                        print(f"\r    {e}", end="", flush=True)
                print()
                try:
                    print("   ", link.request(f"calib sign {j} end"))
                    break
                except Refused as e:
                    print(f"!! {e}\n    → 转的角度要在 10°-120° 之间，再来一次。")
        say("方向已存进板子。可以用 jog 检查：例如 `niuniu.py jog FL 5` 应该让左前腿的脚往后摆 5°。")
        return 0
    if a.what == "imu":
        must(link, "off")
        wait_enter("IMU 安装方向，第 1 个姿态：把机器人四脚着地放在【水平】桌面上，腿竖直、腰伸直，手离开（或轻扶），"
                   "\n    1 秒内不要动。")
        print("   ", must(link, "calib imu level", timeout=10))
        wait_enter("第 2 个姿态：双手拿起机器人，整体【低头】30-60°（鼻子朝下，左右不要歪），稳住 1 秒。")
        print("   ", must(link, "calib imu nose", timeout=10))
        say("现在请把机器人放回桌面，然后按下面的提示倾斜它，看数字对不对（15 秒）：\n"
            "    水平放：roll≈0 pitch≈0；低头（鼻子朝下）：pitch 为正；抬头：pitch 为负；\n"
            "    右侧放低（向右倾）：roll 为正；左侧放低：roll 为负。")
        show_attitude(link, 15)
        say("如果符号不对：重新做 calib imu（两个姿态之间一定要是纯粹的低头）。")
        return 0
    raise SystemExit("calib zero | signs | imu | show")


def show_attitude(link, seconds: float) -> None:
    if isinstance(link, Wifi):
        end = time.time() + seconds
        while time.time() < end:
            st = link.status()["imu"]
            print(f"\r    roll {st['roll_deg']:6.1f}  pitch {st['pitch_deg']:6.1f}  tilt {st['tilt_deg']:5.1f}   ", end="", flush=True)
            time.sleep(0.2)
        print()
        return
    must(link, "watch 5")
    try:
        link.poll_watch(seconds, lambda line: print(
            "\r    roll {roll:>6}  pitch {pitch:>6}  tilt {tilt:>5}  q_deg {q_deg}   ".format(**kv(line)), end="", flush=True))
    finally:
        print()
        link.request("watch 0")


def cmd_jog(link, a) -> int:
    say(f"{a.joint} 将上力并转 {a.deg:+.1f}°（单次最多 10°）。正方向：{POSITIVE.get(a.joint, '?')}。手别挡着。")
    print("   ", must(link, f"jog {a.joint} {a.deg}"))
    say("看对了吗？不对就 `niuniu.py off` 然后重做 calib signs。检查完用 `niuniu.py off` 卸力。")
    return 0


SWEEP_END = {
    "done": "正常走完",
    "lag": "位置跟不上目标超过 15° 达 0.3 s（被挡住了？或者舵机带不动）",
    "current": "电流超过上限达 0.2 s",
    "servo_lost": "舵机连续 3 个周期没回答",
    "low_volt": "电压低于 6.4 V 达 0.5 s",
    "off": "收到 off",
    "command": "收到了别的命令（sweep 期间任何命令都会让它停下）",
    "fault": "其他保护触发（周期超时）",
    "arm": "上力失败",
}


def cmd_sweep(link, a) -> int:
    if isinstance(link, Wifi):
        raise SystemExit("sweep 只能经 USB")
    if a.joint.startswith("waist") and (a.lo is None or a.hi is None):
        raise SystemExit("腰部的无碰撞范围只有约 ±90°，全行程 296° 会让前后身相撞。"
                         "\n    腰部请明确给 --lo 和 --hi（舵机原始读数；先 `niuniu.py status` 看当前读数，例如当前 ±500）。")
    a.lo = 20 if a.lo is None else a.lo
    a.hi = 2980 if a.hi is None else a.hi
    if not (20 <= a.lo < a.hi <= 2980):
        raise SystemExit("--lo / --hi 必须满足 20 <= lo < hi <= 2980（舵机原始读数，0.1°/count）")
    if not (1 <= a.speed <= 120):
        raise SystemExit("--speed 1..120 °/s")
    if not (100 <= a.max_ma <= 800):
        raise SystemExit("--max-ma 100..800")
    worst = (2 * (a.hi - a.lo)) / (a.speed * 10) + 0.3
    say(f"台架扫描 {ZH[a.joint]}（ID {IDS[a.joint]}）：只有这一个舵机上力（P 8000 D 600），其它五个都卸力。"
        f"\n    它从当前位置以 {a.speed:.0f}°/s 匀速转到读数 {a.lo}，再到 {a.hi}，再回到起点，停 0.3 s 后卸力；"
        f"\n    全程最多约 {worst:.0f} s，范围 {(a.hi - a.lo) / 10:.0f}°（几乎转一整圈）。"
        "\n    开始前请："
        "\n      1. 双手拿着机身悬空（握住中间的十字件附近），四只脚都离开桌面；"
        "\n      2. 其它三条腿自然竖直下垂，让被扫的这条腿转一圈也碰不到它们（同侧另一条腿也竖直朝下）；"
        "\n      3. 手指和线都离开这条腿转动的平面；第一次不确定腿转过头顶会不会碰到机身，就先用小一点的 --lo/--hi；"
        "\n      4. 随时 Ctrl-C = 发 off，舵机立刻卸力。"
        f"\n    固件自己会在这些情况下立刻卸力：位置落后目标 > 15° 持续 0.3 s、电流 > {a.max_ma:.0f} mA 持续 0.2 s、"
        "\n    连续 3 次读不到、电压 < 6.4 V 持续 0.5 s、收到任何命令。")
    if not a.yes:
        input("    准备好了按回车（Ctrl-C 取消）… ")
    text = must(link, f"sweep {a.joint} {a.lo} {a.hi} {a.speed:g} {a.max_ma:g}")
    print("   ", text)
    report = None
    try:
        for line in link._lines(worst + 10):
            if line.startswith("~ sweep"):
                d = kv(line)
                print(f"\r    {d.get('phase', ''):<6} 目标 {d.get('goal', ''):>5}  位置 {d.get('pos', ''):>5}  "
                      f"落后 {d.get('lag_deg', ''):>5}°  电流 {d.get('ma', ''):>5} mA  电压 {d.get('volt', '')} V  "
                      f"{d.get('t', '')} s   ", end="", flush=True)
            elif line.startswith("# sweep end"):
                report = kv(line[len("# sweep end"):])
                break
            elif line.startswith("#"):
                print(f"\n    [板子] {line[2:]}")
    except KeyboardInterrupt:
        print("\n    Ctrl-C：发 off（卸力）")
        try:
            link.request("off")
        except Refused as e:
            print(f"!! {e}")
        for line in link._lines(1.0):
            if line.startswith("# sweep end"):
                report = kv(line[len("# sweep end"):])
                break
    print()
    if report is None:
        print("!! 没收到结束报告：发 off 保险")
        try:
            print("   ", link.request("off"))
            report = kv(link.request("sweep last"))
        except Refused as e:
            print(f"!! {e}")
            return 1
    reason = report.get("reason", "?")
    say(f"扫描结束：{SWEEP_END.get(reason, reason)}。舵机已卸力。")
    print(f"    到过的位置：{report.get('pos_min')} .. {report.get('pos_max')}（共 {report.get('span_deg')}°）"
          f"；起点 {report.get('start')}，要求 {report.get('lo')} .. {report.get('hi')}")
    print(f"    最大落后 {report.get('max_lag_deg')}°，峰值电流 {report.get('peak_ma')} mA，最低电压 {report.get('min_volt')} V，"
          f"用时 {report.get('seconds')} s（结束在 {report.get('phase')} 阶段，目标 {report.get('goal')}）")
    return 0 if reason == "done" else 1


def cmd_stand(link, a) -> int:
    say("机器人将上力，用 1.5 s 从当前姿态过渡到零位（腿竖直、腰伸直）并保持。"
        "\n    第一次请拿在手里悬空做（脚离开桌面），手握住中间的十字件附近。")
    print("   ", must(link, "stand"))
    return 0


def cmd_kick(link, a) -> int:
    """kick | kick show | kick bounds | kick reset | kick set <name> <value> (the board's own command, RAM only)."""
    if a.what in ("show", "bounds", "reset") or a.what == "set":
        line = "kick " + a.what + (f" {a.name} {a.value}" if a.what == "set" else "")
        if a.what == "set" and (a.name is None or a.value is None):
            raise SystemExit("用法：niuniu.py kick set <名字> <值>（yaw pitch FR RL RR windup kick t_shift t_wind；rad、s）")
        print("   ", must(link, line))
        return 0
    say("左前腿踢球（约 2.5 s）：先把重心移到另外三条腿，左前腿后摆，再全速往前踢，收腿，回到站立。"
        "\n    要求：已经 stand 站稳。球的边缘放在左前脚正前方 1–5 cm、左右 ±1.5 cm 内。随时 stop（收腿后回正）或 off。")
    print("   ", must(link, "kick"))
    return 0


def hold_cmd(link, vx: float, wz: float, seconds: float) -> None:
    """Resends the command every 0.3 s (the board falls back to 0 after 1 s without one). Ctrl-C: stop."""
    end = time.time() + seconds if seconds > 0 else float("inf")
    print(f"    指令 vx={vx} m/s wz={wz} rad/s，每 0.3 s 重发一次；Ctrl-C 结束（会发 stop）")
    try:
        while time.time() < end:
            link.request(f"cmd {vx} {wz}")
            time.sleep(0.3)
    except KeyboardInterrupt:
        pass
    except Refused as e:
        print(f"!! {zh_reason(str(e))}")
    finally:
        print("   ", must(link, "stop"))


def cmd_run(link, a) -> int:
    say("策略接管六个关节（必须先 stand 且已站稳）。随时 Ctrl-C = stop（回到站立），`niuniu.py off` 或 WiFi /off = 卸力。")
    print("   ", must(link, "run"))
    if a.vx or a.wz or a.hold:
        hold_cmd(link, a.vx, a.wz, a.hold)
    return 0


def cmd_cmd(link, a) -> int:
    if a.hold:
        hold_cmd(link, a.vx, a.wz, a.hold)
    else:
        print("   ", must(link, f"cmd {a.vx} {a.wz}"))
        print("    注意：1 s 内没有新指令，板子会把速度指令回落到 0。持续行走用 --hold 秒数。")
    return 0


def cmd_simple(link, a) -> int:
    if a.cmd == "off" and isinstance(link, Wifi):
        link.off()
        print("    torque off requested")
        return 0
    print("   ", must(link, a.cmd))
    return 0


def cmd_raw(link, a) -> int:
    try:
        print(link.request(a.line, timeout=a.timeout))
        return 0
    except Refused as e:
        print(f"!! {zh_reason(str(e))}")
        return 1


# ---- logs -------------------------------------------------------------------------------------------------------------

META = struct.Struct("<HBBIII6H6b9ff6fHHI48s")
CYCLE_FMT = ("<HBBIHHHH" + "29f" + "6f" + "6f" + "2f" + "f" + "6H" + "6H" + "6h" + "6h" + "6h" + "6B" + "6B" + "3f" + "3f" + "f")
CYCLE = struct.Struct(CYCLE_FMT)
assert META.size == 154 and CYCLE.size == 292, (META.size, CYCLE.size)


def decode_run(data: bytes) -> dict:
    """MetaFrame + CycleFrames (firmware/src/niu_log.h) -> arrays."""
    import numpy as np

    m = META.unpack_from(data, 0)
    if m[0] != 0x4D4E:
        raise ValueError("no MetaFrame at the start")
    meta = dict(version=m[1], policy_id=f"{m[3]:08x}", boot_id=f"{m[4]:08x}", uptime_ms=m[5], zero=list(m[6:12]),
                sign=list(m[12:18]), mount=list(m[18:27]), counts_per_rad=m[27], lim=list(m[28:34]), gain_p=m[34],
                gain_d=m[35], period_us=m[36], build=m[37].split(b"\0")[0].decode())
    body = data[META.size:]
    n = len(body) // CYCLE.size
    rows = [CYCLE.unpack_from(body, k * CYCLE.size) for k in range(n)]
    rows = [r for r in rows if r[0] == 0x434E]
    R = np.array(rows, dtype=np.float64) if rows else np.zeros((0, len(CYCLE.unpack(bytes(CYCLE.size)))))
    col = 0
    out = {}

    def take(name, k, dtype=np.float32):
        nonlocal col
        out[name] = R[:, col:col + k].astype(dtype) if k > 1 else R[:, col].astype(dtype)
        col += k

    take("magic", 1, np.uint16); take("mode", 1, np.uint8); take("read_ok", 1, np.uint8); take("t_us", 1, np.uint32)
    take("period_us", 1, np.uint16); take("work_us", 1, np.uint16); take("bus_us", 1, np.uint16); take("infer_us", 1, np.uint16)
    take("obs", 29); take("act", 6); take("target", 6); take("cmd", 2); take("phase", 1)
    take("pos", 6, np.uint16); take("goal", 6, np.uint16); take("current_ma", 6, np.int16); take("pwm", 6, np.int16)
    take("speed", 6, np.int16); take("volt_dv", 6, np.uint8); take("temp_c", 6, np.uint8)
    take("gyro_chip", 3); take("acc_chip", 3); take("vbat_v", 1)
    del out["magic"]
    zero, sign = np.array(meta["zero"], float), np.array(meta["sign"], float)
    pos = out["pos"].astype(float)
    pos[pos == 0xFFFF] = np.nan
    out["q"] = (sign * (pos - zero) / meta["counts_per_rad"]).astype(np.float32)
    out["t"] = (out["t_us"] / 1e6).astype(np.float64)
    return dict(meta=meta, **out)


def save_run(data: bytes, seq: int, crc: int) -> Path:
    import numpy as np

    got = zlib.crc32(data) & 0xFFFFFFFF
    if got != crc:
        raise SystemExit(f"!! 记录 #{seq} CRC 不对（{got:08x} != {crc:08x}）：没有保存，也没有标记为已下载")
    LOGS.mkdir(parents=True, exist_ok=True)
    d = decode_run(data)
    stem = LOGS / f"{datetime.now():%Y%m%d-%H%M%S}_boot{d['meta']['boot_id']}_run{seq}"
    stem.with_suffix(".bin").write_bytes(data)
    arrays = {k: v for k, v in d.items() if k != "meta"}
    np.savez_compressed(stem.with_suffix(".npz"), meta=json.dumps(d["meta"]), **arrays)
    n = len(d["t"])
    per = d["period_us"][1:] if n > 1 else d["period_us"]
    print(f"    #{seq}: {n} 个周期 ({n / 50:.1f} s)，周期 均值 {per.mean() / 1000:.2f} ms 最大 {per.max() / 1000:.2f} ms，"
          f"工作时间最大 {d['work_us'].max() / 1000:.2f} ms，推理最大 {d['infer_us'].max()} us → {stem.with_suffix('.npz').relative_to(REPO)}")
    return stem


def cmd_logs(link, a) -> int:
    if isinstance(link, Wifi):
        st, _, data = link._req(8080, "GET", "/logs")
        runs = json.loads(data).get("runs", [])
        todo = [r for r in runs if a.all or not r["downloaded"]]
        print(f"    板子上 {len(runs)} 条记录，要下载 {len(todo)} 条")
        for r in todo:
            st, hdrs, body = link._req(8080, "GET", f"/logs/{r['seq']}", timeout=60)
            if st != 200:
                print(f"!! #{r['seq']}: HTTP {st} {body[:120]!r}")
                continue
            save_run(body, r["seq"], int(hdrs.get("X-Run-Crc32", r["crc32"])))
            link._req(8080, "POST", f"/logs/{r['seq']}/ack")
        return 0
    text = must(link, "log list")
    runs = []
    for part in text.split()[1:]:
        seq, length, crc, flags = part.split(":")
        runs.append(dict(seq=int(seq), length=int(length), crc=int(crc), downloaded="d" in flags))
    todo = [r for r in runs if a.all or not r["downloaded"]]
    print(f"    板子上 {len(runs)} 条记录，要下载 {len(todo)} 条（USB）")
    for r in todo:
        must(link, f"log get {r['seq']}")
        data, info = link.read_export()
        save_run(data, r["seq"], int(info["crc32"]))
        must(link, f"log ack {r['seq']}")
    return 0


# ---- WiFi provisioning, flashing --------------------------------------------------------------------------------------

def cmd_wifi(link, a) -> int:
    if isinstance(link, Wifi):
        raise SystemExit("配网只能经 USB")
    if a.show:
        print(must(link, "wifi show"))
        return 0
    say("经 USB 配网：WiFi 名称和密码在这里输入（不回显、不写盘、不打印）；板子只存在自己的 NVS 里，从不发回来。")
    ssid = input("    WiFi 名称（2.4 GHz）：").strip()
    pw = getpass.getpass("    WiFi 密码：")
    appass = getpass.getpass("    连不上时板子自己开热点 NiuNiu-xxxx 的密码（至少 8 位；直接回车 = 不开热点）：")
    cfg = load_config()
    token = cfg.get("token") if cfg.get("token") and not a.new_token else secrets.token_hex(32)
    hx = lambda s: s.encode().hex()
    must(link, f"wifi set ssid {hx(ssid)}")
    must(link, f"wifi set pass {hx(pw)}")
    if appass:
        if len(appass) < 8:
            raise SystemExit("热点密码至少 8 位")
        must(link, f"wifi set appass {hx(appass)}")
    must(link, f"wifi set mode {hx(a.mode)}")
    must(link, f"wifi set host {hx(a.host)}")
    must(link, f"wifi set token {token}")
    cfg.update(host=f"{a.host}.local", token=token)
    save_config(cfg)
    print("   ", must(link, "wifi apply"))
    say(f"token 存在 {CONFIG}（权限 600）。约 15 s 后用 `niuniu.py --wifi status` 检查。")
    return 0


def check_image(path: Path) -> bytes:
    data = path.read_bytes()
    if IMAGE_TAG not in data:
        raise SystemExit(f"!! {path} 里没有 NIUNIU_IMAGE 标记：不是 NiuNiu 固件，拒绝")
    return data


def cmd_flash(link_unused, a) -> int:
    bin_path = FW / ".pio" / "build" / "niuniu_ostr" / "firmware.bin"
    pio = Path(sys.executable).parent / "pio"  # the .venv's PlatformIO, else the one on PATH
    cmd = [str(pio) if pio.exists() else "pio", "run", "-d", str(FW), "-e", "niuniu_ostr", "-t", "upload"] + (["--upload-port", a.port] if a.port else [])
    say("经 USB 第一次烧录（或换分区表时）。将要执行：\n    " + " ".join(cmd) +
        "\n    它会先编译，再用 esptool 以 115200 烧到 USB 口上的板子。空白模组每 ~3 s 重启一次、USB 口会掉：烧不上就重试，"
          "\n    或者按住 BOOT 再点一下 RST。烧之前确认 USB 上插的是 NiuNiu 的板子。")
    if not a.yes:
        print("    （只打印；加 --yes 才执行）")
        return 0
    rc = subprocess.call(cmd)
    if rc == 0 and bin_path.exists():
        check_image(bin_path)
    return rc


def cmd_ota(link, a) -> int:
    if not isinstance(link, Wifi):
        raise SystemExit("ota 经 WiFi：加 --wifi")
    path = Path(a.bin)
    image = check_image(path)
    st = link.status()
    if st.get("hw", {}).get("board") != "niuniu_ostr_v1":
        raise SystemExit(f"!! 目标板子报告 board={st.get('hw', {}).get('board')}，不是 niuniu_ostr_v1：拒绝")
    sha = hashlib.sha256(image).hexdigest()
    say(f"OTA：把 {path}（{len(image) / 1024:.0f} KB，sha256 {sha[:16]}…）传给 {link.host}，正在运行 {st['build']}。"
        "\n    只在舵机卸力时允许；新固件 5 s 内 IMU 正常才算数，否则 60 s 后自动回到旧固件。")
    if not a.yes:
        print("    （只打印；加 --yes 才执行）")
        return 0
    stc, _, body = link._req(8080, "POST", "/ota", body=image, sha=sha, timeout=120,
                             headers={"X-Ota-Sha256": sha, "Content-Type": "application/octet-stream"})
    print(f"    HTTP {stc}: {body[:200].decode(errors='replace')}")
    if stc != 200:
        return 1
    before = st["boot_id"]
    time.sleep(4)
    for _ in range(30):
        try:
            s2 = link.status()
            if s2["boot_id"] != before:
                print(f"    重启完成，现在运行：{s2['build']}  (ota pending_verify={s2['ota']['pending_verify']})")
                return 0
        except (OSError, SystemExit):
            pass
        time.sleep(1)
    print("!! 板子没有经 WiFi 回来：用 USB 检查")
    return 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="USB 串口（默认自动找 /dev/cu.usbmodem*、/dev/ttyACM*）")
    ap.add_argument("--wifi", nargs="?", const=True, default=None, help="经 WiFi（可给主机名或 IP）")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("status"); p.add_argument("--watch", type=float, default=0); p.set_defaults(fn=cmd_status)
    sub.add_parser("scan").set_defaults(fn=cmd_scan)
    p = sub.add_parser("setid"); p.add_argument("target", nargs="?", help="关节名或 41-46"); p.add_argument("--all", action="store_true")
    p.set_defaults(fn=cmd_setid)
    p = sub.add_parser("calib"); p.add_argument("what", choices=["zero", "signs", "imu", "show"])
    p.add_argument("joints", nargs="*", help="signs：只做这些关节（" + " ".join(JOINTS) + "）"); p.set_defaults(fn=cmd_calib)
    p = sub.add_parser("jog"); p.add_argument("joint", choices=JOINTS); p.add_argument("deg", type=float); p.set_defaults(fn=cmd_jog)
    p = sub.add_parser("sweep", help="台架：单个舵机匀速走 lo -> hi -> 起点（原始读数，不需要标定；只能 USB）")
    p.add_argument("joint", choices=JOINTS)
    p.add_argument("--lo", type=int, default=None, help="原始读数下限（腿默认 20；腰部必须给）")
    p.add_argument("--hi", type=int, default=None, help="原始读数上限（腿默认 2980；腰部必须给）")
    p.add_argument("--speed", type=float, default=45.0, help="°/s（默认 45，最大 120）")
    p.add_argument("--max-ma", type=float, default=300.0, help="电流上限 mA，超过 0.2 s 就停（默认 300，100..800）")
    p.add_argument("--yes", action="store_true", help="不等回车")
    p.set_defaults(fn=cmd_sweep)
    sub.add_parser("stand").set_defaults(fn=cmd_stand)
    p = sub.add_parser("run"); p.add_argument("vx", nargs="?", type=float, default=0.0); p.add_argument("wz", nargs="?", type=float, default=0.0)
    p.add_argument("--hold", type=float, default=0.0, help="持续发送指令这么多秒（0 = 不发）"); p.set_defaults(fn=cmd_run)
    p = sub.add_parser("cmd"); p.add_argument("vx", type=float); p.add_argument("wz", type=float, nargs="?", default=0.0)
    p.add_argument("--hold", type=float, default=0.0); p.set_defaults(fn=cmd_cmd)
    for c in ("stop", "off"):
        p = sub.add_parser(c); p.set_defaults(fn=cmd_simple)
    p = sub.add_parser("logs"); p.add_argument("--all", action="store_true", help="也下载已下载过的"); p.set_defaults(fn=cmd_logs)
    p = sub.add_parser("wifi"); p.add_argument("--mode", default="sta+ap", choices=["sta", "ap", "sta+ap", "off"])
    p.add_argument("--host", default="niuniu"); p.add_argument("--new-token", action="store_true"); p.add_argument("--show", action="store_true")
    p.set_defaults(fn=cmd_wifi)
    p = sub.add_parser("flash"); p.add_argument("--yes", action="store_true"); p.set_defaults(fn=cmd_flash, nolink=True)
    p = sub.add_parser("ota"); p.add_argument("bin", nargs="?", default=str(FW / ".pio/build/niuniu_ostr/firmware.bin"))
    p.add_argument("--yes", action="store_true"); p.set_defaults(fn=cmd_ota)
    p = sub.add_parser("kick", help="左前腿踢球（站稳后）；kick show / bounds / reset / set <名字> <值> 调参数（只在 RAM）")
    p.add_argument("what", nargs="?", default="go", choices=["go", "show", "bounds", "reset", "set"])
    p.add_argument("name", nargs="?"); p.add_argument("value", nargs="?", type=float); p.set_defaults(fn=cmd_kick)
    p = sub.add_parser("phone", help="手机遥控网页的地址（不需要配对）")
    p.add_argument("--show", action="store_true", help=argparse.SUPPRESS); p.set_defaults(fn=cmd_phone)
    p = sub.add_parser("raw"); p.add_argument("line"); p.add_argument("--timeout", type=float, default=10.0); p.set_defaults(fn=cmd_raw)
    a = ap.parse_args()
    if getattr(a, "nolink", False):
        return a.fn(None, a)
    link = open_link(a)
    try:
        return a.fn(link, a)
    except KeyboardInterrupt:
        print("\n    已取消")
        return 130


if __name__ == "__main__":
    sys.exit(main())
