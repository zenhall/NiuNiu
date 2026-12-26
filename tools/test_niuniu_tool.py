"""Checks tools/niuniu.py's run-log decoder against frames the firmware's own C structs wrote
(firmware/test/run_native.sh runs this with the file test_main.cpp wrote)."""
import math
import sys
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import niuniu  # noqa: E402

data = Path(sys.argv[1]).read_bytes()
d = niuniu.decode_run(data)
m = d["meta"]
ok = True


def check(cond, what):
    global ok
    if not cond:
        ok = False
        print("FAIL host decoder:", what)


check(m["policy_id"] == "aeb6e009" and m["boot_id"] == "12345678" and m["uptime_ms"] == 4242, "meta ids")
check(m["zero"] == [1500, 1501, 1502, 1503, 1504, 1505] and m["sign"] == [1, -1, 1, -1, 1, -1], "zero/sign")
check(m["gain_p"] == 8000 and m["gain_d"] == 600 and m["period_us"] == 20000 and m["build"] == "test build", "gains/build")
check(len(d["t"]) == 3 and list(d["t_us"]) == [0, 20000, 40000], "cycles")
check(abs(d["obs"][1, 28] - (0.28 + 1)) < 1e-6 and abs(d["act"][0, 5] + 2.5) < 1e-6, "obs/act")
check(list(d["pos"][1]) == [1600 + j for j in range(6)] and d["pos"][2, 5] == 0xFFFF, "pos")
check(list(d["current_ma"][0]) == [-50 * j for j in range(6)] and list(d["pwm"][0]) == [-3 * j for j in range(6)], "signed")
check(abs(d["cmd"][0, 1] + 0.2) < 1e-6 and abs(d["phase"][2] - 0.5) < 1e-6 and abs(d["vbat_v"][0] - 7.9) < 1e-6, "cmd/phase/vbat")
q = d["q"]
check(abs(q[1, 1] - (-1) * (1601 - 1501) / m["counts_per_rad"]) < 1e-6 and math.isnan(q[2, 5]), "q from pos")
check(list(d["work_us"]) == [5000, 5001, 5002] and list(d["volt_dv"][0]) == [74] * 6, "timing/volt")
print("host decoder: %s (%d cycles, crc %08x)" % ("ok" if ok else "FAILED", len(d["t"]), zlib.crc32(data)))
sys.exit(0 if ok else 1)
