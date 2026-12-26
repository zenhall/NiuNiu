"""Checks of the phone page without a robot (firmware/test/run_native.sh runs this):

1. the page's script parses (node --check, skipped when node is not installed) and has no pairing left: no token, no
   X-Ostr-Auth, the marker header X-NiuNiu on every /cmd;
2. the mock board (niuniu_web_mock.py) driven the way the page drives it (marker header only, no token): it serves
   the firmware's page, accepts `stand` from the sagged waist, refuses it on the side, `run lease` stops 3 s after the
   last `cmd`, the command times out after 1 s, the kick plays from a stand and returns to it (also when stopped),
   refusals come back as text;
3. the line between open and protected commands (niu_cmd_access.h): open ones need the marker header (or niuniu.py's
   X-Ostr-Auth), protected ones and POST /ota are refused without niuniu.py's signature and accepted with it.
"""
import hashlib
import hmac
import json
import re
import shutil
import tempfile
import subprocess
import sys
import threading
import time
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import niuniu_web_mock as mock  # noqa: E402

ok = True


def check(cond, what):
    global ok
    if not cond:
        ok = False
        print("FAIL web:", what)


page = mock.page_text()

# ---- 1. the page's script, no pairing left ----
script = page[page.index("<script>") + len("<script>"):page.index("</script>")]
for bad in ("X-Ostr-Auth", "sha256", "hmac", "localStorage.setItem", "#k=", "token&&", "bPair"):
    check(bad not in script, f"page still has {bad!r}")
check('headers:{"X-NiuNiu":"page"}' in script and 'localStorage.removeItem("niuniu_token")' in script,
      "page sends X-NiuNiu and deletes an old token")
node = shutil.which("node")
if node:
    with tempfile.NamedTemporaryFile("w", suffix=".js", delete=False) as f:
        f.write(script)
    r = subprocess.run([node, "--check", f.name], capture_output=True, text=True, timeout=30)
    Path(f.name).unlink()
    check(r.returncode == 0, f"node --check: {r.stderr[:300]}")
    print("  web: page script parses (node --check)")
else:
    print("  web: node not found: page script syntax check skipped")

# ---- 2. the mock board ----
srv, board = mock.serve(0, False, "folded", 7.6, None)
port = srv.server_address[1]
threading.Thread(target=srv.serve_forever, daemon=True).start()
base = f"http://127.0.0.1:{port}"


def get(path):
    with urllib.request.urlopen(base + path, timeout=3) as r:
        return r.status, r.read()


def status():
    return json.loads(get("/status")[1])


def post(path, body, headers):
    req = urllib.request.Request(base + path, data=body, method="POST", headers=headers)
    try:
        with urllib.request.urlopen(req, timeout=3) as r:
            return json.loads(r.read())
    except urllib.error.HTTPError as e:
        return json.loads(e.read())


def signed(path, digest, counter=None):  # X-Ostr-Auth exactly as niuniu.py makes it
    c = counter or time.time_ns()
    m = f"{status()['boot_id']}|{c}|POST|{path}|{digest}".encode()
    return {"X-Ostr-Auth": f"{c}:{hmac.new(board.token, m, hashlib.sha256).hexdigest()}"}


def cmd(line):  # as the page sends it: the marker header, no token
    return post("/cmd", line.encode(), {"X-NiuNiu": "page"})


def cmd_signed(line, counter=None):  # as niuniu.py sends it
    return post("/cmd", line.encode(), signed("/cmd", hashlib.sha256(line.encode()).hexdigest(), counter))


board.say = lambda text: None  # quiet
code, html = get("/")
check(code == 200 and html.decode() == page, "GET / is the firmware's page")
s = status()
check(s["mode"] == "off" and s["imu"]["tilt_deg"] > 25 and s["imu"]["mid_tilt_deg"] < 5, f"sagged start {s['imu']}")
check(not cmd("run lease")["ok"], "run from off")
r = cmd("stand")
check(r["ok"] and "2.6 s" in r["text"], f"stand from the sagged waist: {r}")
check(not cmd("run")["ok"], "run during the ramp")
time.sleep(2.9)
s = status()
check(s["mode"] == "stand" and abs(s["servos"]["q_deg"][1]) < 0.5, f"stood up: {s['mode']} {s['servos']['q_deg']}")
r = cmd("run lease")
check(r["ok"] and "lease" in r["text"] and status()["lease"], f"run lease: {r}")
r = cmd("cmd 0.5 -1")
check(r["ok"] and status()["cmd"] == [mock.VX_MAX, -mock.WZ_MAX], "clamped command")
time.sleep(1.2)
check(status()["cmd"] == [0, 0] and status()["mode"] == "run", "command timeout -> 0, still running")
time.sleep(2.0)
check(status()["mode"] in ("stop_ramp", "stand") and not status()["lease"], f"lease ended the run: {status()['mode']}")
# the kick: from a finished stand only, once at a time, back to the stand by itself; parameters in RAM
time.sleep(0.9)  # the lease's stop ramp (0.75 s) back to the stand
check(status()["mode"] == "stand", "stand before the kick")
check(not cmd("kick set windup 2")["ok"] and not cmd("kick set nope 1")["ok"], "kick set out of bounds / unknown")
r = cmd("kick set t_wind 0.5")
check(r["ok"] and "t_wind=0.500" in r["text"] and status()["kick"]["p"][8] == 0.5, f"kick set: {r}")
r = cmd("kick")
check(r["ok"] and "2.51 s" in r["text"] and status()["mode"] == "kick", f"kick: {r}")
check(not cmd("kick")["ok"] and not cmd("kick set yaw 0")["ok"] and not cmd("run lease")["ok"], "kick / set / run during the kick")
time.sleep(1.2)
check(status()["kick"]["phase"] in ("wind", "strike"), f"kick phase {status()['kick']}")
time.sleep(1.5)
check(status()["mode"] == "stand", "back to the stand after the kick")
check(cmd("kick reset")["ok"] and status()["kick"]["p"][8] == round(mock.KICK_DEFAULT[8], 3), "kick reset")
r = cmd("kick")
time.sleep(0.8)
check(cmd("stop")["ok"] and status()["kick"]["phase"].startswith("stop"), f"stop during the kick {status()['kick']}")
time.sleep(1.3)
check(status()["mode"] == "stand", "stopped kick back to the stand")
# ---- 3. open and protected commands ----
r = post("/cmd", b"stop", {})
check(not r["ok"] and r["code"] == 400 and "X-NiuNiu" in r["error"], f"open command without the marker header: {r}")
check(cmd_signed("stop")["ok"] and post("/cmd", b"stop", {"X-Ostr-Auth": "1:" + "0" * 64})["ok"],
      "open command with niuniu.py's header (not checked)")
for line in ("calib zero", "calib clear", "setid 41", "sweep last", "jog FL 5", "scan", "wifi show", "reboot",
             "rec on", "log del 3", "log ack 3", "imu bias", "delay 10", "watch 10", "STAND", "nope"):
    r = cmd(line)
    check(not r["ok"] and r["code"] == 401 and "niuniu.py" in r["error"], f"protected '{line}' with the marker only: {r}")
    r = post("/cmd", line.encode(), {})
    check(r["code"] == 401, f"protected '{line}' with no header: {r}")
r = post("/cmd", b"reboot", {"X-Ostr-Auth": "1:" + "0" * 64})
check(r["code"] == 401, f"protected command with a bad signature: {r}")
r = cmd_signed("calib zero")
check(r["code"] not in (401, 403, 409), f"signed protected command passes the auth: {r}")
c = time.time_ns()
check(cmd_signed("reboot", counter=c)["code"] not in (401, 409) and cmd_signed("reboot", counter=c)["code"] == 409,
      "replayed counter refused")
image_sha = hashlib.sha256(b"image").hexdigest()
r = post("/ota", b"image", {"X-NiuNiu": "page", "X-Ota-Sha256": image_sha})
check(r["code"] == 401, f"/ota with the marker only: {r}")
r = post("/ota", b"image", dict(signed("/ota", image_sha), **{"X-Ota-Sha256": image_sha}))
check(r["code"] not in (401, 409), f"signed /ota passes the auth: {r}")
req = urllib.request.Request(base + "/off", data=b"", method="POST")
with urllib.request.urlopen(req, timeout=3) as r:
    check(json.loads(r.read())["ok"] and status()["mode"] == "off", "/off without auth")
srv.shutdown()

srv, board = mock.serve(0, False, "side", 7.6, None)
port = srv.server_address[1]
base = f"http://127.0.0.1:{port}"
threading.Thread(target=srv.serve_forever, daemon=True).start()
board.say = lambda text: None
r = cmd("stand")
check(not r["ok"] and r["text"] == "not upright" and r["code"] == 400, f"stand on its side: {r}")
srv.shutdown()

print(f"  web: mock board {'ok' if ok else 'FAILED'}")
sys.exit(0 if ok else 1)
