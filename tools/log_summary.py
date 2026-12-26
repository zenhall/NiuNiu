"""Summary of one NiuNiu run log (robot_logs/*.npz, written by niuniu.py logs): walking segment only.

    .venv/bin/python tools/log_summary.py robot_logs/<run>.npz
"""
import sys
import numpy as np

J = ["waist_yaw", "waist_pitch", "FL", "FR", "RL", "RR"]
d = np.load(sys.argv[1], allow_pickle=False)
t = d["t"]; cmd = d["cmd"]; q = np.degrees(d["q"]); tg = np.degrees(d["target"]); obs = d["obs"]
walk = np.abs(cmd).sum(1) > 1e-6
if walk.sum() < 50:
    print("no walking segment (command stayed 0)"); walk = np.ones(len(t), bool)
i0 = np.argmax(walk); sel = walk.copy(); sel[: i0 + 50] = False          # skip the first second of the walk
print(f"{len(t)} cycles, {t[-1]-t[0]:.1f} s; command vx {cmd[walk,0].mean():.3f} wz {cmd[walk,1].mean():.3f}; walking part analysed: {sel.sum()*0.02:.1f} s")
g = obs[:, 3:6]; roll = np.degrees(np.arctan2(-g[:, 1], -g[:, 2])); pitch = np.degrees(np.arctan2(g[:, 0], -g[:, 2]))
print(f"roll {roll[sel].min():+.1f}..{roll[sel].max():+.1f} deg, pitch {pitch[sel].min():+.1f}..{pitch[sel].max():+.1f} deg (from the gravity observation; sign as the firmware's)")
gy = obs[:, 0:3] / 0.25
print(f"mean yaw rate (gyro z of the cross) {gy[sel,2].mean():+.3f} rad/s = turned {np.degrees(gy[sel,2].sum()*0.02):+.0f} deg in {sel.sum()*0.02:.1f} s; commanded {cmd[sel,1].mean():+.2f} rad/s")
print(f"gyro rms rad/s x {gy[sel,0].std():.2f} y {gy[sel,1].std():.2f} z {gy[sel,2].std():.2f}")
# stride frequency from the FL hip angle
x = q[sel, 2] - q[sel, 2].mean(); n = len(x); sp = np.abs(np.fft.rfft(x * np.hanning(n))); fr = np.fft.rfftfreq(n, 0.02)
k = 1 + np.argmax(sp[1:]); print(f"stride frequency (FL hip) {fr[k]:.2f} Hz; clock phase advanced {(np.unwrap(2*np.pi*d['phase'][sel])[-1]-np.unwrap(2*np.pi*d['phase'][sel])[0])/(2*np.pi)/(sel.sum()*0.02):.2f} Hz")
print(f"{'joint':12s} {'q range deg':>16s} {'target range':>16s} {'|target-q| mean/max':>20s} {'speed max deg/s':>16s} {'current max':>12s} {'pwm max':>8s} {'temp':>5s}")
for j, name in enumerate(J):
    e = np.abs(tg[sel, j] - q[sel, j]); v = np.abs(np.gradient(q[:, j], 0.02))[sel]
    print(f"{name:12s} {q[sel,j].min():+7.1f}..{q[sel,j].max():+6.1f} {tg[sel,j].min():+8.1f}..{tg[sel,j].max():+6.1f} {e.mean():10.1f} /{e.max():5.1f} {v.max():16.0f} {np.abs(d['current_ma'][sel,j]).max():12d} {np.abs(d['pwm'][sel,j]).max():8d} {d['temp_c'][sel,j].max():5d}")
print(f"servo voltage min {d['volt_dv'][sel].min()/10:.1f} V, battery {d['vbat_v'][sel].min():.2f}..{d['vbat_v'][sel].max():.2f} V; period max {d['period_us'].max()/1000:.2f} ms, missed reads {(~d['read_ok'].astype(bool)).sum() if d['read_ok'].dtype==bool else int((d['read_ok']!=0x3F).sum())}")
