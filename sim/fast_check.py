"""The robot policy at commands above its trained range (vx > 0.18 m/s), 256 randomized robots, 10 s each, with the trained
servo drive limit and a higher one (the robot's front hips were measured at up to 77 % PWM, about 0.35 N*m of drive).

    .venv/bin/python sim/fast_check.py [policy.pt]

Result for niuniu_walk_base: cmd 0.18 -> 0.126 m/s, 0.22 -> 0.147, 0.25 -> 0.155, 0.30 -> 0.158, no falls; the stride stops growing
above 0.18 and only the clock speeds up. With the drive limit at 0.32 N*m: 0.25 -> 0.168, 0.30 -> 0.190.
"""
import os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import play as P, env as E, model as M

pol = P.load(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "policy", "niuniu_walk_base.pt"))
ts0 = M.TS
for ts in (ts0, 0.32):
    M.TS = ts
    print(f"drive limit {ts:.2f} N*m")
    for vx in (0.18, 0.20, 0.22, 0.25, 0.30):
        a0, L = P.run_cmd(pol, vx, 0.0, shove=False); a1, _ = P.run_cmd(pol, vx, 0.0, shove=True)
        ok = a0; r, p = P.roll_pitch(L["g"][:, ok]); q = np.degrees(L["q"][:, ok]); frc = L["frc"][:, ok]
        hz = E.cadence(np.array([[vx, 0.0]]))[0][0]
        print(f"  cmd {vx:.2f}: vx {L['vx'][:, ok].mean():+.3f}, falls {256 - a0.sum()} / shoved {256 - a1.sum()}, clock {hz:.2f} Hz, roll {np.percentile(r, 2):+.1f}..{np.percentile(r, 98):+.1f}, "
              f"pitch {np.percentile(p, 2):+.1f}..{np.percentile(p, 98):+.1f}, FL {np.percentile(q[:, :, 2], 2):+.0f}..{np.percentile(q[:, :, 2], 98):+.0f}, RL {np.percentile(q[:, :, 4], 2):+.0f}..{np.percentile(q[:, :, 4], 98):+.0f}, "
              f"drive mean/p99 {frc.mean():.3f}/{np.percentile(frc, 99):.3f} N*m, joint speed p99.5 {np.percentile(np.abs(L['dq'][:, ok, 2:]), 99.5):.1f} rad/s", flush=True)
M.TS = ts0
