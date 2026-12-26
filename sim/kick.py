"""Scripted kick with the left front leg (no training): keyframes on the six joint targets, tried in the walking sim's model.

    .venv/bin/python sim/kick.py search            # CEM over the keyframe parameters, writes results/kick_params.json
    .venv/bin/python sim/kick.py check             # 200 randomized robots with the saved parameters, both drive limits
    .venv/bin/python sim/kick.py vectors           # results/kick_vectors.json: the targets every 20 ms, for the firmware's test

The set fitted at drive 0.40 ("0.4" in the json) is the firmware's default. It was searched with 110 mm legs in the model; on the real
83 mm legs it stays up 200/200 at both drive limits (worst tilt 5 deg), ball 0.45 m/s (drive 0.20) to 0.9 m/s (0.40); the ball must sit
5-50 mm ahead of the left front foot, within +-15 mm sideways.

Joint order waist_yaw, waist_pitch, FL, FR, RL, RR (policy order). Hip angle + = foot back, - = foot forward.
Ball: 40 mm, 2.7 g (table tennis), centre BALL_D ahead of the standing FL foot.
"""
import sys, os, json, math, types
import numpy as np
import mujoco
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import model as M

BALL_R, BALL_M, BALL_D = 0.020, 0.0027, 0.035
NAMES = ["yaw", "pitch", "FR", "RL", "RR", "windup", "kick", "t_shift", "t_wind"]
LO = np.array([-0.6, -0.6, -0.9, -0.9, -0.9, 0.0, -1.29, 0.3, 0.15])
HI = np.array([0.6, 0.6, 0.9, 0.9, 0.9, 0.95, -0.3, 1.0, 0.6])


def build(drive=0.20, visual=False):
    cap = []
    real = mujoco.MjModel.from_xml_string
    M.mujoco = types.SimpleNamespace(MjModel=types.SimpleNamespace(from_xml_string=lambda s: (cap.append(s), real(s))[1]))
    try: M.build(visual=visual)
    finally: M.mujoco = mujoco
    root = ET.fromstring(cap[-1]); wb = root.find("worldbody")
    for kf in root.findall("keyframe"): root.remove(kf)
    b = ET.SubElement(wb, "body", name="ball", pos=f"{M.HIP_X + BALL_D + BALL_R + M.FOOT_R} {M.LEG_Y} {BALL_R}")
    ET.SubElement(b, "freejoint", name="ball")
    I = 2 / 3 * BALL_M * BALL_R ** 2                           # hollow shell
    ET.SubElement(b, "inertial", pos="0 0 0", mass=str(BALL_M), diaginertia=f"{I} {I} {I}")
    ET.SubElement(b, "geom", name="ball", type="sphere", size=str(BALL_R), mass=str(BALL_M), contype="1", conaffinity="1", condim="6", priority="1",
                  friction="0.5 0.005 0.0004", solref="0.005 1", rgba="1 .55 .1 1")
    m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    m.actuator_forcerange[:, 0] = -drive; m.actuator_forcerange[:, 1] = drive
    return m


def targets(p, t):
    """Six joint targets (policy order) at time t (s) of the kick; returns (target, done)."""
    yaw, pitch, fr, rl, rr, wind, kick, t_shift, t_wind = p
    s = lambda u: (lambda x: x * x * (3 - 2 * x))(min(max(u, 0.0), 1.0))
    pose = np.array([yaw, pitch, 0.0, fr, rl, rr])
    t1 = t_shift; t2 = t1 + t_wind; t3 = t2 + 0.35; t4 = t3 + 0.5; t5 = t4 + t_shift
    q = pose * s(t / t1)
    if t < t1: return q, False
    q = pose.copy()
    if t < t2: q[2] = wind * s((t - t1) / t_wind); return q, False
    if t < t3: q[2] = kick; return q, False                    # the kick: the target jumps, the servo goes as fast as it can
    if t < t4: q[2] = kick * (1 - s((t - t3) / 0.5)); return q, False
    return pose * (1 - s((t - t4) / t_shift)), t >= t5


def rollout(m, p, rng=None, record=None):
    d = mujoco.MjData(m); mujoco.mj_resetData(m, d)
    jq = [m.joint(j).qposadr[0] for j in M.JOINTS]; act = [m.actuator(j).id for j in M.JOINTS]
    bq = m.joint("ball").qposadr[0]; bv = m.joint("ball").dofadr[0]
    zero = np.zeros(6); delay = 10
    if rng is not None:
        zero = np.radians(rng.uniform(-2, 2, 6)); delay = int(rng.integers(5, 16))
        d.qpos[bq:bq + 2] += rng.uniform(-0.008, 0.008, 2)
    for _ in range(500):                                       # settle in the stand
        d.ctrl[act] = zero; mujoco.mj_step(m, d)
    x0 = d.qpos[0:2].copy(); ball0 = d.qpos[bq:bq + 3].copy()
    T = 0.0; done = False; vmax = 0.0; tilt = 0.0; pend = []; cur = zero.copy(); k = 0; hit_t = None; qmax = 0.0; fl_speed = 0.0
    while True:
        tg, fin = targets(p, T)
        pend.append((k + delay, tg + zero))
        for _ in range(10):
            while pend and pend[0][0] <= k: cur = pend.pop(0)[1]
            d.ctrl[act] = cur; mujoco.mj_step(m, d); k += 1
            v = float(np.hypot(d.qvel[bv], d.qvel[bv + 1]))
            if v > 0.05 and hit_t is None: hit_t = T
            if hit_t is None: fl_speed = max(fl_speed, abs(d.qvel[m.joint("FL").dofadr[0]]))
            vmax = max(vmax, v)
            z = d.xmat[m.body("rear").id].reshape(3, 3)[2, 2]; tilt = max(tilt, math.degrees(math.acos(min(1, max(-1, z)))))
            if record is not None and k % 10 == 0: record(d)
        T += 0.02
        if fin and T > 0: break
    for _ in range(400):
        d.ctrl[act] = zero; mujoco.mj_step(m, d)
        if record is not None and _ % 10 == 0: record(d)
    feet = d.sensordata[12:16] > 1e-4
    zc = d.xmat[m.body("base").id].reshape(3, 3)[2, 2]
    ballv = d.qvel[bv:bv + 2].copy(); ball = d.qpos[bq:bq + 3] - ball0
    return dict(vmax=vmax, tilt=tilt, end_tilt=math.degrees(math.acos(min(1, zc))), feet=int(feet.sum()), move=float(np.hypot(*(d.qpos[0:2] - x0))),
                ball_dir=math.degrees(math.atan2(ball[1], ball[0])), ball_dist=float(np.hypot(ball[0], ball[1])), hit=hit_t, fl_speed=fl_speed, T=T)


def score(r):
    s = r["vmax"]
    s -= 0.05 * max(0, r["tilt"] - 6) + 0.3 * max(0, r["end_tilt"] - 5) + 5.0 * r["move"]
    s -= 0.01 * abs(r["ball_dir"]) if r["ball_dist"] > 0.02 else 1.0
    return s


def search(drive, iters=24, pop=72, seed=0):
    m = build(drive); rng = np.random.default_rng(seed)
    mu = np.array([0.0, 0.0, 0.0, 0.0, 0.3, 0.5, -1.0, 0.6, 0.3]); sd = (HI - LO) * 0.25; best = (-1e9, None)
    for it in range(iters):
        P = np.clip(mu + sd * rng.standard_normal((pop, len(mu))), LO, HI); P[0] = mu
        S = []
        for p in P:
            sc = [score(rollout(m, p, np.random.default_rng(100 + i))) for i in range(4)]      # four perturbed robots each
            S.append(np.mean(sc) - 0.5 * np.std(sc))
        S = np.array(S); el = P[np.argsort(-S)[:pop // 6]]
        mu = el.mean(0); sd = el.std(0) + 0.01 * (HI - LO)
        if S.max() > best[0]: best = (S.max(), P[S.argmax()].copy())
        if it % 5 == 0 or it == iters - 1: print(f"it {it}: best {S.max():.3f} mean elite {np.sort(S)[-pop // 6:].mean():.3f}", flush=True)
    return best[1]


def check(p, drive, n=200):
    m = build(drive); R = [rollout(m, p, np.random.default_rng(1000 + i)) for i in range(n)]
    ok = [r for r in R if r["end_tilt"] < 10 and r["tilt"] < 35]     # a rigid four-legged stand with zero errors rests on three feet: not counted
    hit = [r for r in R if r["ball_dist"] > 0.05]
    g = lambda k, rs=R: np.array([r[k] for r in rs])
    print(f"drive {drive:.2f} N*m: stays up {len(ok)}/{n}, ball hit {len(hit)}/{n}; ball speed max m/s mean {g('vmax', hit).mean():.2f} (p10 {np.percentile(g('vmax', hit), 10):.2f}, p90 {np.percentile(g('vmax', hit), 90):.2f}); "
          f"ball direction deg mean {g('ball_dir', hit).mean():+.0f} sd {g('ball_dir', hit).std():.0f}; trunk tilt max mean {g('tilt').mean():.1f} worst {g('tilt').max():.1f}; "
          f"robot moved mm mean {1000 * g('move').mean():.0f}; FL speed before contact rad/s mean {g('fl_speed').mean():.1f}; duration {R[0]['T']:.2f} s")


if __name__ == "__main__":
    out = os.path.join(HERE, "results", "kick_params.json")
    if sys.argv[1] == "search":
        res = {}
        for drive in (0.20, 0.40):
            p = search(drive); res[str(drive)] = dict(zip(NAMES, map(float, p))); print(drive, res[str(drive)]); check(p, drive)
        json.dump(res, open(out, "w"), indent=1)
    elif sys.argv[1] == "vectors":
        v = json.load(open(out))["0.4"]; p = np.array([v[n] for n in NAMES]); rows = []; t = 0.0
        while True:
            tg, fin = targets(p, t); rows.append([round(float(x), 6) for x in tg]); t = round(t + 0.02, 6)
            if fin: break
        json.dump(dict(joints=M.JOINTS, dt=0.02, params=v, targets=rows), open(os.path.join(HERE, "results", "kick_vectors.json"), "w"))
        print(len(rows), "cycles,", len(rows) * 0.02, "s")
    elif sys.argv[1] == "check":
        res = json.load(open(out))
        for k, v in res.items():
            p = np.array([v[n] for n in NAMES])
            for drive in (0.20, 0.40): print("params fitted at", k, end=": "); check(p, drive)
