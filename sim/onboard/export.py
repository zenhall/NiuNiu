"""Export a NiuNiu walking policy for the firmware: weights as JSON (float32 values), and test vectors. From the repo root:
    .venv/bin/python sim/onboard/export.py sim/policy/niuniu_walk_base.pt --name niuniu_walk_base
Writes sim/onboard/<name>.json (weights, normalisation, clock constants, policy id) and
sim/onboard/<name>_vectors.json (obs -> action pairs, a clock sequence, a closed-loop record of the nominal robot).
The observation, clock and action rules are in sim/onboard/README.md; this file and env.py are what they describe."""
import argparse, hashlib, json, math, os, sys
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import env as E
import model as M
from train import AC, Norm


def f32(x): return np.asarray(x, np.float32)


def fl(x):                                            # float32 values -> JSON lists with 9 significant digits (exact round trip)
    a = f32(x)
    if a.ndim == 0: return float("%.9g" % a)
    return [fl(v) for v in a]


def load(path):
    ck = torch.load(path, weights_only=False)
    E.settings(ck)
    ac = AC(E.WalkEnv.n_obs, E.WalkEnv.n_priv, 6); ac.load_state_dict(ck["ac"]); n = Norm(E.WalkEnv.n_obs); n.load(ck["obs_norm"])
    return ck, ac, n


def weights(ck, n):
    sd = ck["ac"]
    L = [(f32(sd[f"actor.{i}.weight"].numpy()), f32(sd[f"actor.{i}.bias"].numpy())) for i in (0, 2, 4)]
    mean, std = f32(n.mean), f32(np.sqrt(n.var + 1e-8))
    h = hashlib.sha256()
    for a in [mean, std] + [x for wb in L for x in wb]: h.update(np.ascontiguousarray(a, "<f4").tobytes())
    return mean, std, L, h.hexdigest()[:8]


def forward(mean, std, L, obs):
    """The firmware's computation in float32: normalise, clip +-8, Linear-ELU-Linear-ELU-Linear."""
    x = np.clip((f32(obs) - mean) / std, -8, 8).astype(np.float32)
    for i, (Wt, b) in enumerate(L):
        x = (x @ Wt.T + b).astype(np.float32)
        if i < 2: x = np.where(x > 0, x, np.expm1(x)).astype(np.float32)
    return x


def target_of(a):                                     # action -> joint goals (rad, robot joint frame)
    return np.clip(E.ACT_SCALE * np.clip(a, -5, 5), -E.LIM, E.LIM)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("policy"); ap.add_argument("--name", required=True)
    ap.add_argument("--pairs", type=int, default=300)
    a = ap.parse_args()
    ck, ac, n = load(a.policy)
    mean, std, L, pid = weights(ck, n)
    src_sha = hashlib.sha256(open(a.policy, "rb").read()).hexdigest()
    G = {k: (list(v) if isinstance(v, tuple) else v) for k, v in E.G.items()}
    doc = dict(
        policy_id=pid, source=os.path.relpath(a.policy, os.path.join(HERE, "..", "..")), source_sha256=src_sha, iteration=int(ck["it"]),
        id_rule="sha256 over the little-endian float32 bytes of obs_mean, obs_std, W0, b0, W1, b1, W2, b2 (W row-major, out x in); first 8 hex digits",
        joints=M.JOINTS, control_hz=50, obs_size=29, act_size=6,
        obs_scale=dict(gyro=0.25, gravity=1.0, cmd_vx=2.0, cmd_vy=0.0, cmd_wz=0.5, q=1.0, dq=0.05, prev_action=1.0, clock=1.0),
        obs_mean=fl(mean), obs_std=fl(std), obs_clip=8.0,
        layers=[dict(W=fl(Wt), b=fl(b), activation=("elu" if i < 2 else "none")) for i, (Wt, b) in enumerate(L)],
        action_clip=5.0, action_scale=E.ACT_SCALE, target_limit=fl(E.LIM),
        clock=dict(G=G, leg_length=E.G["leg"], rule="see README"),
        model_imu_body=None,
        training=dict(latency_ms=[2 * E.G["delay_lo"], 2 * E.G["delay_hi"]], nominal_latency_ms=2 * E.G["nom_delay"],
                      imu_mount_error_deg=E.G["mount_deg"], joint_zero_error_deg=E.G["zero_deg"], hold_start_share=E.G["hold_p"],
                      still_command_share=E.G["still_p"], servo=dict(kp_Nm_per_rad=M.KP, torque_limit_Nm=M.TS, P=8000, D=600),
                      fall_gravity_z=-0.5, fall_cross_height_m=0.06))
    # ---- test vectors -----------------------------------------------------------------------------------------------
    pol32 = lambda o: forward(mean, std, L, o).astype(np.float64)
    torch_pol = lambda o: ac.actor(torch.from_numpy(n(o))).detach().numpy()
    vec = dict(policy_id=pid)
    # (1) obs -> action pairs from randomized rollouts (with shoves) over a spread of commands
    rng = np.random.default_rng(7); P_o, P_a = [], []
    cmds = [(0, 0), (0.04, 0), (0.08, 0), (0.12, 0), (0.18, 0), (0.08, 0.4), (0.08, -0.4), (0, 0.3), (-0.05, 0), (0.15, 0.2)]
    for i, c in enumerate(cmds):
        env = E.WalkEnv(16, seed=100 + i, randomize=True, threads=8, episode_s=1e6); env.cmd_fixed = np.array(c, float); env.cmd[:] = env.cmd_fixed
        obs, _ = env.reset()
        for t in range(150):
            if t >= 50 and t % 10 == 0:
                for e in rng.choice(16, 3, replace=False): P_o.append(f32(obs[e])); P_a.append(None)
            obs, *_ = env.step(pol32(obs))
    P_o = np.array(P_o)[: a.pairs]; P_a = forward(mean, std, L, P_o)
    err = np.abs(P_a - torch_pol(P_o)).max()
    vec["pairs"] = dict(note="raw observation (before normalisation) -> raw network output (before the +-5 clip)", obs=fl(P_o), action=fl(P_a))
    # (2) the clock alone: commands per step -> phase (the value used in that step's observation), sin, cos, rate
    seq = [(50, 0, 0), (100, 0.04, 0), (60, 0.12, 0), (40, 0.18, 0), (80, 0.08, 0.4), (60, 0, -0.4), (40, 0.15, 0.2), (50, -0.06, 0), (80, 0, 0)]
    ph = 0.0; C = []
    for k, vx, wz in seq:
        for _ in range(k):
            hz = float(E.cadence(np.array([[vx, wz]]))[0][0])
            C.append([vx, wz, ph, math.sin(2 * math.pi * ph), math.cos(2 * math.pi * ph), hz])
            ph = (ph + hz * M.DT * E.SUB) % 1.0
    C = np.array(C)
    vec["clock"] = dict(note="phase starts at 0; per 50 Hz step k: obs uses sin/cos(2 pi phase_k); then phase_{k+1} = (phase_k + hz(cmd_k) * 0.02) mod 1",
                        columns=["cmd_vx", "cmd_wz", "phase", "sin", "cos", "hz"], rows=[[float("%.9g" % x) for x in r] for r in C])
    # (3) closed loop, nominal robot (no randomisation, no noise): standing hold at q = 0, zero command, then command steps
    env = E.WalkEnv(1, randomize=False, threads=1, episode_s=1e6)
    script = [(50, 0, 0), (200, 0.06, 0), (150, 0.14, 0), (150, 0.08, 0.4), (150, 0, 0)]
    obs, _ = env.reset(); R = []; fell = False
    for k, vx, wz in script:
        for _ in range(k):
            env.cmd_fixed = np.array([vx, wz]); env.cmd[:] = env.cmd_fixed
            o = obs.copy(); o[0, 6] = vx * 2; o[0, 8] = wz * 0.5           # the command for this step enters this step's obs
            act = forward(mean, std, L, o)
            R.append(dict(gyro=fl(o[0, 0:3] / 0.25), gravity=fl(o[0, 3:6]), q=fl(o[0, 9:15]), cmd=[vx, wz], phase=float("%.9g" % env.ph[0]),
                          obs=fl(o[0]), action=fl(act[0]), target=fl(target_of(act[0].astype(np.float64)))))
            obs, _, _, done, info = env.step(act.astype(np.float64)); fell |= bool(info["fell"][0])
    vec["closed_loop"] = dict(note=("nominal robot in the sim; inputs per step: gyro (rad/s, IMU frame), gravity (unit vector, IMU frame), q (joint "
                                    "readings, rad, on the 10-bit grid), cmd (vx m/s, wz rad/s); the firmware rebuilds obs from these plus its own "
                                    "previous q, previous action and clock, and must match obs and action. Step 0 starts from a standing hold at q = 0 "
                                    "(prev action 0, dq 0, phase 0)."), fell=fell, steps=R)
    vec["max_abs_diff_float32_vs_torch"] = float(err)
    doc["model_imu_body"] = env.base.body(int(env.base.site_bodyid[env.base.site("imu").id])).name
    with open(os.path.join(HERE, f"{a.name}.json"), "w") as f: json.dump(doc, f, separators=(",", ":"))
    with open(os.path.join(HERE, f"{a.name}_vectors.json"), "w") as f: json.dump(vec, f, separators=(",", ":"))
    print(f"policy id {pid}; {len(P_o)} pairs (float32 vs torch max diff {err:.2e}); clock {len(C)} steps; closed loop {len(R)} steps, fell {fell}")
    print("G", G)


if __name__ == "__main__":
    main()
