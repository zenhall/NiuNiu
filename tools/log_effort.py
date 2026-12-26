"""Drive, torque and speed used in NiuNiu run logs, per joint, walking part only (first second skipped).

    .venv/bin/python tools/log_effort.py robot_logs/<run>.npz [more.npz ...]

Measured: PWM (register in 0.1 %), servo speed register (deg/s), current register (mA as reported).
Estimated: drive = KT x PWM (what the simulation limits at 0.20 N*m, i.e. 43.5 % PWM);
link torque = drive - viscous x speed - friction (constants from OpenOstr's EM-2030 hanging sweeps).
The last line checks the servo law on the log; the goal of the previous cycle is the one the reading saw.
"""
import sys
import numpy as np

J = ["waist_yaw", "waist_pitch", "FL", "FR", "RL", "RR"]
KT, VISC, FRIC = 0.0046, 0.031, 0.02     # N*m per % PWM, N*m*s/rad, N*m
SIM_LIM, CLUTCH, ICAP = 0.20, 0.20, 400.0

for f in sys.argv[1:]:
    d = np.load(f, allow_pickle=False)
    cmd = d["cmd"]; walk = np.abs(cmd).sum(1) > 1e-6
    idx = np.where(walk)[0]; idx = idx[idx > idx[0] + 50]
    pwm = d["pwm"][idx] / 10.0; sv = d["speed"][idx].astype(float); cur = np.abs(d["current_ma"][idx].astype(float))
    drive = KT * np.abs(pwm)
    link = np.abs(KT * pwm - VISC * np.radians(sv) - FRIC * np.sign(sv) * (np.abs(sv) > 10))
    print(f"\n{f.split('/')[-1]}: vx {cmd[idx, 0].mean():.2f} wz {cmd[idx, 1].mean():+.2f}, {len(idx) * 0.02:.1f} s, battery {d['vbat_v'][idx].min():.2f} V min")
    print(f"{'joint':12s}{'PWM % mean/p95/max':>20s}{'>43.5 %':>9s}{'drive N*m p95/max':>19s}{'link N*m mean/p95/max':>24s}{'mA p95/max':>12s}{'deg/s p95/max':>15s}")
    for j, n in enumerate(J):
        a = np.abs(pwm[:, j]); s = np.abs(sv[:, j])
        print(f"{n:12s}{a.mean():9.0f} /{np.percentile(a, 95):3.0f} /{a.max():3.0f}{100 * (a > 100 * SIM_LIM / KT / 100).mean():8.1f}%"
              f"{np.percentile(drive[:, j], 95):11.2f} /{drive[:, j].max():5.2f}"
              f"{link[:, j].mean():11.3f} /{np.percentile(link[:, j], 95):6.3f} /{link[:, j].max():6.3f}"
              f"{np.percentile(cur[:, j], 95):7.0f} /{cur[:, j].max():4.0f}{np.percentile(s, 95):9.0f} /{s.max():4.0f}")
    X = np.concatenate([np.stack([(d["goal"][idx - 1, j].astype(float) - d["pos"][idx, j]) * 0.1, sv[:, j]], 1) for j in range(2, 6)])
    y = np.concatenate([pwm[:, j] for j in range(2, 6)])
    c, *_ = np.linalg.lstsq(X, y, rcond=None)
    print(f"servo law on the hips: PWM % = {c[0]:.2f} x error deg {c[1]:+.4f} x speed deg/s, r2 {1 - (y - X @ c).var() / y.var():.3f}")
