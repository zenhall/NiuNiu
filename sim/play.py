"""Evaluate, print and film a NiuNiu walking policy. From the repo root:
    .venv/bin/python sim/play.py sim/runs/r1/policy_800.pt --stats [--md out.md]
    .venv/bin/python sim/play.py POLICY --gait --vx 0.12 [--wz 0] [--rows 60]
    .venv/bin/python sim/play.py POLICY --video sim/video/niuniu_walk.mp4 [--sheet sheet.png]
--stats: 256 randomized robots per command, 10 s each, with and without random shoves.
--gait: one nominal robot, sample-by-sample joint angles, contacts, roll, pitch, joint speeds, reference.
--video: nominal robot on a scripted command sequence, real meshes, 50 mm grid."""
import argparse, math, os, subprocess, sys
import numpy as np
import torch, mujoco
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import env as E
import model as M
from train import AC, Norm

SCRIPT = [(2.0, 0.0, 0.0, "stand"), (6.0, 0.06, 0.0, "slow walk vx 0.06 m/s"), (6.0, 0.14, 0.0, "faster walk vx 0.14 m/s"),
          (6.0, 0.08, 0.4, "turn left: vx 0.08, wz +0.40 rad/s"), (6.0, 0.08, -0.4, "turn right: vx 0.08, wz -0.40 rad/s"),
          (4.0, -0.05, 0.0, "backward vx -0.05 m/s"), (3.0, 0.0, 0.0, "stand")]
CMDS = ((0.0, 0.0), (0.04, 0.0), (0.08, 0.0), (0.12, 0.0), (0.16, 0.0), (0.18, 0.0), (0.08, 0.4), (0.08, -0.4), (0.0, 0.4), (0.0, -0.4), (-0.06, 0.0))


def load(path):
    ck = torch.load(path, weights_only=False)
    E.settings(ck)
    ac = AC(E.WalkEnv.n_obs, E.WalkEnv.n_priv, 6); ac.load_state_dict(ck["ac"]); n = Norm(E.WalkEnv.n_obs); n.load(ck["obs_norm"])
    return lambda o: ac.actor(torch.from_numpy(n(o))).detach().numpy().astype(np.float64)


def roll_pitch(g):                                   # gravity in the base frame -> roll, pitch (deg; pitch + = nose down)
    return np.degrees(np.arctan2(g[..., 1], -g[..., 2])), np.degrees(np.arcsin(np.clip(g[..., 0], -1, 1)))


def run_cmd(pol, vx, wz, shove, n=256, seconds=10.0, seed=1):
    env = E.WalkEnv(n, seed=seed, randomize=True, threads=8, episode_s=1e6); env.shove = shove
    env.t[:] = 0; env.cmd_fixed = np.array([vx, wz]); env.cmd[:] = env.cmd_fixed
    obs, _ = env.reset(); alive = np.ones(n, bool); L = {k: [] for k in ("vx", "wz", "contact", "slip", "frc", "g", "q", "dq", "fv", "fh")}
    for t in range(int(seconds * 50)):
        obs, _, _, done, info = env.step(pol(obs))
        alive &= ~info["fell"]
        if t >= 100:
            for k in L: L[k].append(info[k])
    return alive, {k: np.array(v) for k, v in L.items()}


SEQ = ((1.0, 0.0, 0.0), (4.0, 0.12, 0.0), (3.0, 0.0, 0.0), (3.0, 0.08, 0.3), (3.0, 0.0, 0.0))


def run_seq(pol, shove, n=256, seed=2, seq=SEQ):
    """Start/stop as the firmware does it: standing hold at q = 0 (reading), phase 0, zero command; then command steps.
    Returns falls and, for each zero-command segment after walking, its last second: cross speed, leg joint speed,
    largest |reading| of a joint, share of time with all four feet down."""
    hp = E.G["hold_p"]; E.G["hold_p"] = 1.0
    env = E.WalkEnv(n, seed=seed, randomize=True, threads=8, episode_s=1e6); E.G["hold_p"] = hp
    env.shove = shove; env.t[:] = 0; env.t_res[:] = 10 ** 9
    obs, _ = env.reset(); alive = np.ones(n, bool); out = []
    for dur, vx, wz in seq:
        env.cmd_fixed = np.array([vx, wz]); env.cmd[:] = env.cmd_fixed; L = []
        for t in range(int(dur * 50)):
            obs, _, _, done, info = env.step(pol(obs)); alive &= ~info["fell"]
            L.append((np.abs(info["vx"]), np.abs(info["dq"][:, 2:]).mean(1), np.abs(info["q"] + env.zero_err).max(1), info["contact"].all(1)))
        if vx == 0 and wz == 0:
            last = [np.array([x[i] for x in L[-50:]]) for i in range(4)]
            out.append((last[0][:, alive].mean(), last[1][:, alive].mean(), np.degrees(last[2][-1, alive]).max(), last[3][:, alive].mean()))
    return n - alive.sum(), out


def seq_rows(pol):
    rows = ["", "Start/stop (256 robots, hold at q = 0 then " + " -> ".join(f"({vx:g}, {wz:g}) {d:g} s" for d, vx, wz in SEQ) + "):", "",
            "| shoves | falls/256 | zero-command segments, last 1 s: cross speed mm/s, leg joint speed rad/s, largest joint reading deg (worst robot), all four feet down |",
            "|---|---|---|"]
    for sh in (False, True):
        f, out = run_seq(pol, sh)
        rows.append(f"| {'yes' if sh else 'no'} | {f} | " + "; ".join(f"{v * 1000:.1f}, {w:.2f}, {qm:.1f}, {c * 100:.0f} %" for v, w, qm, c in out) + " |")
    print("\n".join(rows), flush=True)
    return rows


def swings(C, FH, min_air=5):
    """Real steps: air phases of >= min_air samples (0.1 s); a short unloading while the body rocks is not a step.
    Returns steps per foot (mean over robots and feet) and the median of each swing's highest foot point (mm)."""
    T, N, F = C.shape; n = 0; hs = []
    for e in range(N):
        for f in range(F):
            c = C[:, e, f]; t = 0
            while t < T:
                if not c[t]:
                    t1 = t
                    while t1 < T and not c[t1]: t1 += 1
                    if t1 - t >= min_air and t > 0 and t1 < T: n += 1; hs.append(FH[t:t1, e, f].max())
                    t = t1
                else: t += 1
    return n / (N * F), (np.median(hs) * 1000 if hs else float("nan"))


def stats(pol, md=None):
    hdr = ("| cmd vx | cmd wz | vx reached | wz reached | falls/256 no shove | falls/256 shoves | steps/s per foot (air ≥0.1 s) | duty FL FR RL RR | slip loaded mm/s | "
           "swing clearance mm | roll deg | pitch deg | hip range L (FL, RL) deg | hip range R (FR, RR) deg | waist yaw / pitch deg | torque mean/p99 % | peak joint speed rad/s |")
    rows = [hdr, "|" + "---|" * (hdr.count("|") - 1)]
    print(hdr)
    for vx, wz in CMDS:
        alive0, L = run_cmd(pol, vx, wz, shove=False)
        alive, _ = run_cmd(pol, vx, wz, shove=True)
        ok = alive0                                               # gait numbers from the unshoved robots that stayed up
        C = L["contact"][:, ok]                                   # t x env x foot
        steps, clear = swings(C, L["fh"][:, ok])
        td = steps / ((len(C) - 1) * 0.02)
        duty = C.mean((0, 1))
        sp = (L["fv"][:, ok, :, :2] ** 2).sum(-1)
        slip = math.sqrt((sp * C).sum() / max(C.sum(), 1)) * 1000
        r, p = roll_pitch(L["g"][:, ok])
        q = np.degrees(L["q"][:, ok])                             # t x env x 6
        rng = lambda j: f"{np.percentile(q[:, :, j], 2):+.0f}..{np.percentile(q[:, :, j], 98):+.0f}"
        frc = L["frc"][:, ok]
        row = (f"| {vx:+.2f} | {wz:+.2f} | {L['vx'][:, ok].mean():+.3f} | {L['wz'][:, ok].mean():+.2f} | {256 - alive0.sum()} | {256 - alive.sum()} | "
               f"{td:.2f} | {' '.join(f'{x:.2f}' for x in duty)} | {slip:.0f} | {clear:.0f} | {np.percentile(r, 2):+.1f}..{np.percentile(r, 98):+.1f} | "
               f"{np.percentile(p, 2):+.1f}..{np.percentile(p, 98):+.1f} | {rng(2)}, {rng(4)} | {rng(3)}, {rng(5)} | {rng(0)} / {rng(1)} | "
               f"{frc.mean() / M.TS * 100:.0f} / {np.percentile(frc, 99) / M.TS * 100:.0f} | {np.percentile(np.abs(L['dq'][:, ok, 2:]), 99.5):.1f} |")
        print(row, flush=True); rows.append(row)
    rows += seq_rows(pol)
    if md:
        with open(md, "w") as f: f.write("\n".join(rows) + "\n")


def gait(pol, vx, wz, rows, steps=400):
    env = E.WalkEnv(1, randomize=False, threads=1, episode_s=1e6); env.cmd_fixed = np.array([vx, wz]); env.cmd[:] = env.cmd_fixed
    obs, _ = env.reset(); L = []
    for t in range(steps):
        obs, _, _, _, info = env.step(pol(obs))
        r, p = roll_pitch(info["g"][0])
        L.append(np.r_[t * 0.02, np.degrees(info["q"][0]), r, p, info["dq"][0, 2:], info["contact"][0], info["vx"][0], info["wz"][0],
                       info["slip"][0], info["swing"][0], np.degrees(info["qref"][0]), info["fh"][0] * 1000, info["z"][0] * 1000, env.phase()[0]])
    L = np.array(L)[150:]
    # columns: 0 t | 1-6 q | 7 roll | 8 pitch | 9-12 qd legs | 13-16 contact | 17 vx | 18 wz | 19 slip | 20-23 swing | 24-27 ref | 28-31 foot h | 32 z | 33 phase
    C = L[:, 13:17]
    print(f"cmd vx {vx} wz {wz}: reached vx {L[:, 17].mean():+.3f} wz {L[:, 18].mean():+.2f}; base height {L[:, 32].min():.0f}..{L[:, 32].max():.0f} mm")
    print("joint range deg:", " ".join(f"{n} {L[:, 1 + i].min():+.0f}..{L[:, 1 + i].max():+.0f}" for i, n in enumerate(M.JOINTS)))
    print(f"roll {L[:, 7].min():+.1f}..{L[:, 7].max():+.1f} pitch {L[:, 8].min():+.1f}..{L[:, 8].max():+.1f}  peak |qd| legs {np.abs(L[:, 9:13]).max(0).round(1)}")
    print("duty FL FR RL RR:", C.mean(0).round(2), " touchdowns/s:", ((C[1:] > C[:-1]).sum(0) / (len(C) * 0.02)).round(2),
          " foot height max mm:", L[:, 28:32].max(0).round(0))
    print("\n t    phase yawJ pitJ    FL   FR   RL   RR | ref FL FR RL RR  | roll pitch | qd FL  FR   RL   RR  | foot h mm FL FR RL RR | contact | sched swing | z")
    for r in L[:rows]:
        print(f"{r[0]:5.2f} {r[33]:.2f} " + " ".join(f"{x:4.0f}" for x in r[1:7]) + " | " + " ".join(f"{x:4.0f}" for x in r[24:28])
              + f" | {r[7]:+5.1f} {r[8]:+5.1f} | " + " ".join(f"{x:+4.1f}" for x in r[9:13]) + " | " + " ".join(f"{x:4.0f}" for x in r[28:32])
              + " | " + "".join("#" if c else "." for c in r[13:17]) + " | " + "".join("s" if c else "-" for c in r[20:24]) + f" | {r[32]:.0f}")


def text(dr, xy, s, font, fill):
    x, y = xy
    for dx, dy in ((-2, 0), (2, 0), (0, -2), (0, 2)): dr.text((x + dx, y + dy), s, fill=(255, 255, 255), font=font)
    dr.text(xy, s, fill=fill, font=font)


def video(pol, out, sheet=None, fps=50, size=(1280, 720), script=SCRIPT):
    env = E.WalkEnv(1, randomize=False, threads=1, episode_s=1e6)
    vm = M.build(visual=True); vd = mujoco.MjData(vm)
    assert vm.nq == env.base.nq
    ren = mujoco.Renderer(vm, height=size[1], width=size[0])
    small = mujoco.Renderer(vm, height=216, width=320)
    vm.vis.global_.offwidth = size[0]
    opt = mujoco.MjvOption(); opt.geomgroup[:] = [1, 1, 1, 0, 0, 0]
    side = mujoco.MjvCamera(); side.type = mujoco.mjtCamera.mjCAMERA_FREE; side.distance, side.elevation = 0.46, -12
    tq = mujoco.MjvCamera(); tq.type = mujoco.mjtCamera.mjCAMERA_FREE; tq.distance, tq.elevation = 0.40, -22
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{size[0]}x{size[1]}",
                           "-r", str(fps), "-i", "-", "-pix_fmt", "yuv420p", "-crf", "18", out], stdin=subprocess.PIPE)
    font, fs = ImageFont.load_default(28), ImageFont.load_default(20)
    obs, _ = env.reset(); look = np.array([0.0, 0.0, 0.08]); rows = []; T = 0.0; frames = {}; head = None
    mass = env.base.body_subtreemass[1] * 1000
    for si, (dur, vx, wz, label) in enumerate(script):
        env.cmd_fixed = np.array([vx, wz]); env.cmd[:] = env.cmd_fixed
        p0 = env.state[0, 1:3].copy(); V = []; Wz = []; fell = False
        for t in range(int(dur * 50)):
            obs, _, _, done, info = env.step(pol(obs), substates=True)
            fell |= bool(info["fell"][0]); V.append(info["vx"][0]); Wz.append(info["wz"][0]); T += 0.02
            vd.qpos[:] = info["sub"][0, -1, 1:1 + vm.nq]; mujoco.mj_forward(vm, vd)
            # heading of the robot (base yaw - waist yaw / 2): the side camera looks across it from the robot's right
            psi = E.quat_rot_z(vd.qpos[None, 3:7])[0] - 0.5 * vd.qpos[env.jq[0]]
            if head is None: head = psi
            head += 0.04 * ((psi - head + math.pi) % (2 * math.pi) - math.pi)
            look = 0.92 * look + 0.08 * np.array([vd.qpos[0], vd.qpos[1], 0.075])
            side.lookat[:] = look; side.azimuth = math.degrees(head) + 90       # looks along the robot's +Y: from its right side
            ren.update_scene(vd, side, opt); raw = ren.render().copy(); im = Image.fromarray(raw)
            tq.lookat[:] = look; tq.azimuth = math.degrees(head) + 140      # from the front right
            small.update_scene(vd, tq, opt); ims = Image.fromarray(small.render())
            im.paste(ims, (size[0] - 320 - 16, 16)); dr = ImageDraw.Draw(im)
            dr.rectangle([size[0] - 320 - 17, 15, size[0] - 16, 16 + 216], outline=(60, 60, 60), width=2)
            va = np.mean(V[-50:]); wa = np.mean(Wz[-50:])
            text(dr, (28, 20), f"NiuNiu ({mass:.0f} g), 6 x EM-2030, simulation   floor squares 50 mm", fs, (40, 40, 40))
            text(dr, (28, 52), f"command: {label}", font, (170, 40, 20))
            text(dr, (28, 90), f"actual (1 s mean): vx {va:+.3f} m/s   yaw rate {wa:+.2f} rad/s", font, (20, 70, 150))
            text(dr, (28, 128), f"t {T:5.1f} s", fs, (40, 40, 40))
            text(dr, (size[0] - 320 - 16, 16 + 220), "three-quarter view (front right)", fs, (40, 40, 40))
            ff.stdin.write(im.tobytes())
            per = 1.0 / E.cadence(env.cmd)[0][0]
            if sheet and si in (1, 2) and dur * 50 - 1.2 * 50 * per <= t:
                frames.setdefault(si, []).append((T, raw))
        d = env.state[0, 1:3] - p0
        rows.append(f"  {label:32s} {dur:.1f} s: moved {np.hypot(*d) * 1000:5.0f} mm, heading vx mean {np.mean(V):+.3f} m/s, yaw rate mean {np.mean(Wz):+.2f} rad/s (turned {math.degrees(np.sum(Wz) * 0.02):+.0f} deg)" + (" FELL" if fell else ""))
    ff.stdin.close(); ff.wait(); print("\n".join(rows)); print("wrote", out)
    for si, fr in frames.items():
        k = 12; per = 1.0 / E.cadence(np.array([script[si][1:3]]))[0][0]; t0 = fr[-1][0] - per
        pick = [min(fr, key=lambda f: abs(f[0] - (t0 + i * per / k)))[1] for i in range(k)]
        crop = [Image.fromarray(p).crop((size[0] // 2 - 360, 150, size[0] // 2 + 360, 600)).resize((480, 300)) for p in pick]
        S = Image.new("RGB", (480 * 4, 300 * 3 + 40), (255, 255, 255)); dr = ImageDraw.Draw(S)
        for i, c in enumerate(crop):
            S.paste(c, ((i % 4) * 480, 40 + (i // 4) * 300)); dr.text(((i % 4) * 480 + 8, 44 + (i // 4) * 300), f"{i}/{k} ({per * i / k:.2f} s)", fill=(0, 0, 0), font=fs)
        dr.text((8, 8), f"one stride ({per:.2f} s), command: {script[si][3]}; side view from the robot's right, front to the right, 50 mm squares", fill=(0, 0, 0), font=fs)
        out_s = sheet.replace(".png", f"_{'slow' if si == 1 else 'fast'}.png"); S.save(out_s); print("wrote", out_s)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("policy")
    ap.add_argument("--stats", action="store_true"); ap.add_argument("--md", default=None)
    ap.add_argument("--gait", action="store_true"); ap.add_argument("--vx", type=float, default=0.12); ap.add_argument("--wz", type=float, default=0.0)
    ap.add_argument("--rows", type=int, default=60)
    ap.add_argument("--video", default=None); ap.add_argument("--sheet", default=None)
    a = ap.parse_args(); pol = load(a.policy)
    if a.gait: gait(pol, a.vx, a.wz, a.rows)
    if a.stats: stats(pol, a.md)
    if a.video: video(pol, a.video, a.sheet)
