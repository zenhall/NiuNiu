"""Reference implementation of the firmware side, from the exported JSON only (no env.py): clock, observation builder and
network. Checks it against the test vectors. From the repo root:
    .venv/bin/python -I sim/onboard/check_vectors.py sim/onboard/niuniu_walk_base
Every rule here is what sim/onboard/README.md states."""
import hashlib, json, math, sys
import numpy as np


def main(stem):
    P = json.load(open(stem + ".json")); V = json.load(open(stem + "_vectors.json"))
    f = lambda x: np.array(x, np.float32)
    mean, std = f(P["obs_mean"]), f(P["obs_std"])
    L = [(f(l["W"]), f(l["b"])) for l in P["layers"]]
    h = hashlib.sha256()
    for a in [mean, std] + [x for wb in L for x in wb]: h.update(a.astype("<f4").tobytes())
    assert h.hexdigest()[:8] == P["policy_id"] == V["policy_id"], "policy id"
    G = P["clock"]["G"]; LEG = P["clock"]["leg_length"]

    def net(o):
        x = np.clip((f(o) - mean) / std, -8, 8).astype(np.float32)
        for i, (W, b) in enumerate(L):
            x = (W @ x + b).astype(np.float32)
            if i < 2: x = np.where(x > 0, x, np.expm1(x)).astype(np.float32)
        return x

    def hz(vx, wz):
        sp = max(abs(vx - wz * G["B"]), abs(vx + wz * G["B"]))
        if sp <= 0.02: return G["hz_still"]
        A = G["amin"] + (G["amax"] - G["amin"]) * min(max(sp / G["vmax"], 0.0), 1.0)
        return 1.0 / (2 * LEG * math.sin(A) / sp + G["tsw"])

    # (1) pairs
    O, A = f(V["pairs"]["obs"]), f(V["pairs"]["action"])
    e1 = max(np.abs(net(o) - a).max() for o, a in zip(O, A))
    # (2) clock
    ph, e2 = 0.0, 0.0
    for vx, wz, p, s, c, r in V["clock"]["rows"]:
        e2 = max(e2, abs(p - ph), abs(math.sin(2 * math.pi * ph) - s), abs(math.cos(2 * math.pi * ph) - c), abs(hz(vx, wz) - r))
        ph = (ph + hz(vx, wz) * 0.02) % 1.0
    # (3) closed loop: rebuild every observation from gyro, gravity, q, cmd and the builder's own state
    ph, q_prev, a_prev = 0.0, None, np.zeros(6, np.float32); e3o = e3a = 0.0
    for st in V["closed_loop"]["steps"]:
        q = f(st["q"]); vx, wz = st["cmd"]
        dq = np.zeros(6, np.float32) if q_prev is None else (q - q_prev) / 0.02
        o = np.concatenate([f(st["gyro"]) * 0.25, f(st["gravity"]), [vx * 2, 0, wz * 0.5], q, dq * 0.05, a_prev,
                            [math.sin(2 * math.pi * ph), math.cos(2 * math.pi * ph)]]).astype(np.float32)
        a = net(o)
        e3o = max(e3o, np.abs(o - f(st["obs"])).max()); e3a = max(e3a, np.abs(a - f(st["action"])).max())
        a_prev = np.clip(a, -5, 5); q_prev = q; ph = (ph + hz(vx, wz) * 0.02) % 1.0
    print(f"policy {P['policy_id']}: pairs max |da| {e1:.2e}; clock max err {e2:.2e}; closed loop max |dobs| {e3o:.2e} max |da| {e3a:.2e}")


if __name__ == "__main__":
    main(sys.argv[1])
