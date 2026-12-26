"""Batched NiuNiu walking env on mujoco.rollout (CPU threads).

Policy interface (as Felis's): obs 29 = gyro 3 (IMU site of the model: `base` since 2026-12-17), gravity in the IMU frame 3, command (vx, 0, wz) 3,
joint angles 6, joint rates 6, previous action 6, clock sin/cos 2; action 6 = joint targets / ACT_SCALE in the order
waist_yaw, waist_pitch, FL, FR, RL, RR; 50 Hz. Joint angles are on the 10-bit grid (0.322 deg), commands arrive 10-30 ms late.

Gait prior: a diagonal-sequence four-beat walk like Felis's own rollout (swing order FR, RL, FL, RR; a front leg's diagonal
rear partner swings LAG of a cycle later), slowed to the EM-2030: clock HZ, swing share SWING. Hip reference per leg: stance =
linear sweep from -A (foot forward) to +A (foot back), swing = A*cos(pi*u) back to -A. A per side from the command:
v_side = vx -/+ wz*B, sin(A) = v_side * stance_time / (2 L). Rewards follow it loosely (imitation), plus the command tracking.

Robot round (2026-12-17): IMU on the cross (`base`), mount error, joint zero error, 10-30 ms goal latency and starts from a
standing hold: see G (delay_lo .. still_p).

Not modelled: the servo dead zone, gear play, structural elasticity (legs, waist, horns)."""
import copy, math
import numpy as np
import mujoco
from mujoco import rollout
import model as M

SUB = 10                                   # 50 Hz control at dt 2 ms
ACT_SCALE = 0.5
LIM = np.array([0.6, 0.6, 1.3, 1.3, 1.3, 1.3])
COUNT = math.radians(330.0 / 1024)
G = dict(hz=0.9, swing=0.34, lag=0.17, B=0.10, amax=math.radians(34), vx=(0.0, 0.18), wz=0.5, back=False,
         leg=M.LEG_L,                                                    # m, leg length in the gait clock; see settings()
         cadence=False, tsw=0.37, amin=math.radians(12), vmax=0.18, hz_still=0.6,
         # robot realism (2026-12-17, IMU on base): goal latency in 2 ms substeps (5..15 = 10..30 ms; up to r5 anything above
         # 10 substeps acted as exactly 20 ms), nominal latency (one 20 ms cycle + bus), IMU mount error (deg per axis), joint
         # zero error (deg), share of episodes that start from a standing hold at q = 0 with zero command, share of still commands
         delay_lo=5, delay_hi=15, nom_delay=11, mount_deg=3.0, zero_deg=2.0, hold_p=0.0, still_p=0.12)
OFF = lambda: np.array([0.5, 0.0, G["lag"], 0.5 + G["lag"]])         # swing start phase, FL FR RL RR


def settings(ck):
    """Take over a checkpoint's settings. The shipped policies were trained with a 110 mm leg in the model, before leg.stl was corrected
    to 83 mm, and their gait clock (here and in the firmware) keeps that number; checkpoints without G["leg"] are from that time."""
    G.update({"leg": 0.110, **ck.get("G", {})}); W.update(ck.get("W", {}))


def cadence(cmd):
    """Clock rate (Hz), swing share S and hip amplitude per side (left, right) from the command.
    Fixed mode: G hz/swing, amplitude from the side speed. Cadence mode (G["cadence"]): a swing always takes about G tsw s and
    the stride grows from amin (slow) to amax (vmax); a slower walk is a longer stance (higher duty, fewer steps per second),
    not a shorter step, as in animals' walks."""
    vx, wz = cmd[:, 0], cmd[:, 1]
    vl, vr = vx - wz * G["B"], vx + wz * G["B"]
    L2 = 2 * G["leg"]
    if not G["cadence"]:
        st = (1 - G["swing"]) / G["hz"]
        sa = math.sin(G["amax"])
        return (np.full(len(vx), G["hz"]), np.full(len(vx), G["swing"]),
                np.arcsin(np.clip(vl * st / L2, -sa, sa)), np.arcsin(np.clip(vr * st / L2, -sa, sa)))
    sp = np.maximum(np.abs(vl), np.abs(vr))
    A = G["amin"] + (G["amax"] - G["amin"]) * np.clip(sp / G["vmax"], 0, 1)
    st = L2 * np.sin(A) / np.maximum(sp, 0.02)                        # stance time for the faster side
    cyc = st + G["tsw"]
    hz = np.where(sp > 0.02, 1.0 / cyc, G["hz_still"]); S = np.where(sp > 0.02, G["tsw"] / cyc, 0.3)
    sa = math.sin(G["amax"])
    return hz, S, np.arcsin(np.clip(vl * st / L2, -sa, sa)), np.arcsin(np.clip(vr * st / L2, -sa, sa))
# reward weights (round-to-round changes go through W)
W = dict(track_v=2.0, track_w=1.0, prog_w=0.0, clear_h=0.010, waist_lim=0.35, imit_turn=1.0, imit=1.5, swing_contact=-1.0, clear=1.0, slip=-15.0, tilt=-2.0, height=-200.0, rate=-0.02,
         act_rate=-0.01, acc=-2e-5, waist=-0.3, torque=-0.5, still=-0.5, alive=0.3, vy=-2.0, collide=-1.0)


def quat_rot_z(q):                          # yaw of a wxyz quaternion
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def quat_mat(q):
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], 1),
                     np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], 1),
                     np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], 1)], 1)


def reference(phase, cmd):
    """Hip targets (n, 4: FL FR RL RR), swing mask, swing progress u, amplitude per leg, from the clock phase and command."""
    vx, wz = cmd[:, 0], cmd[:, 1]
    hz, S, al, ar = cadence(cmd)
    A = np.stack([al, ar, al, ar], 1); S = S[:, None]
    lag = (S * 0.5) if G["cadence"] else G["lag"]                      # diagonal rear partner half a swing later
    off = np.stack([np.full(len(vx), 0.5), np.zeros(len(vx)), np.zeros(len(vx)) + lag[:, 0] if G["cadence"] else np.full(len(vx), lag),
                    0.5 + (lag[:, 0] if G["cadence"] else np.full(len(vx), lag))], 1)
    rel = (phase[:, None] - off) % 1.0
    sw = rel < S
    u_sw = rel / S; u_st = (rel - S) / (1 - S)
    q = np.where(sw, A * np.cos(math.pi * u_sw), -A + 2 * A * u_st)
    moving = (np.abs(vx) > 0.02) | (np.abs(wz) > 0.1)
    q = q * moving[:, None]
    return q, sw & moving[:, None], u_sw, A


# mirror (left <-> right): obs and action maps used by the symmetry loss
def mirror_obs(o):
    m = o.copy()
    m[:, 0] = -o[:, 0]; m[:, 2] = -o[:, 2]                              # gyro x, z
    m[:, 4] = -o[:, 4]                                                  # gravity y
    m[:, 7] = -o[:, 7]; m[:, 8] = -o[:, 8]                              # cmd vy, wz
    for b in (9, 15, 21):                                               # q, dq, prev action
        m[:, b] = -o[:, b]; m[:, b + 1] = o[:, b + 1]
        m[:, b + 2], m[:, b + 3] = o[:, b + 3], o[:, b + 2]
        m[:, b + 4], m[:, b + 5] = o[:, b + 5], o[:, b + 4]
    m[:, 27] = -o[:, 27]; m[:, 28] = -o[:, 28]                          # clock + half a cycle
    return m


def mirror_act(a):
    m = a.copy()
    m[:, 0] = -a[:, 0]; m[:, 2], m[:, 3] = a[:, 3], a[:, 2]; m[:, 4], m[:, 5] = a[:, 5], a[:, 4]
    return m


class WalkEnv:
    n_obs, n_priv, n_act = 29, 29 + 3 + 4 + 1 + 4 + 4, 6

    def __init__(self, n, seed=0, randomize=True, threads=8, episode_s=10.0, visual=False):
        self.n, self.rng, self.randomize = n, np.random.default_rng(seed), randomize
        base = M.build(visual=visual); M.check(base)
        self.base = base
        self.models = [copy.copy(base) for _ in range(n)]
        self.datas = [mujoco.MjData(base) for _ in range(threads)]
        self.jq = np.array([base.jnt_qposadr[base.joint(j).id] for j in M.JOINTS])
        self.jv = np.array([base.jnt_dofadr[base.joint(j).id] for j in M.JOINTS])
        self.foot_g = [base.geom(f"{j}_foot").id for j in M.LEGS]
        self.rod_g = [base.geom(f"{j}_rod").id for j in M.LEGS] if base.ngeom and "FL_rod" in [base.geom(i).name for i in range(base.ngeom)] else []
        self.body_ids = list(range(1, base.nbody))
        if randomize:
            for m in self.models: self._randomize(m)
        self.nstate = mujoco.mj_stateSize(base, mujoco.mjtState.mjSTATE_FULLPHYSICS)
        d = mujoco.MjData(base)
        if base.nkey: mujoco.mj_resetDataKeyframe(base, d, 0)
        mujoco.mj_forward(base, d)
        self.z0 = float(d.qpos[2])
        self.state0 = np.zeros(self.nstate)
        mujoco.mj_getState(base, d, self.state0, mujoco.mjtState.mjSTATE_FULLPHYSICS)
        self.max_steps = int(episode_s / (M.DT * SUB))
        self.state = np.tile(self.state0, (n, 1))
        self.prev_act = np.zeros((n, 6)); self.prev_target = np.zeros((n, 6)); self.prev_q = np.zeros((n, 6)); self.prev_dq = np.zeros((n, 6))
        self.cmd = np.zeros((n, 2)); self.t = np.zeros(n, int); self.phase0 = np.zeros(n); self.ph = np.zeros(n)
        self.delay = np.full(n, G["nom_delay"], int); self.enc_off = np.zeros((n, 6)); self.gyro_bias = np.zeros((n, 3))
        self.zero_err = np.zeros((n, 6)); self.prev_target2 = np.zeros((n, 6)); self.t_res = np.full(n, 200)
        self.cmd_fixed = None; self.shove = randomize; self.shove_v = 0.25
        self._reset(np.arange(n))
        if randomize: self.t[:] = self.rng.integers(0, self.max_steps, n); self.t_res[:] = self.t + self.rng.integers(1, 200, n)

    def _randomize(self, m):
        r, b = self.rng, self.base
        for i in self.body_ids:                                          # +-15 %, each body on its own (nothing was weighed)
            s = r.uniform(0.85, 1.15); m.body_mass[i] = b.body_mass[i] * s; m.body_inertia[i] = b.body_inertia[i] * s
        for name, sx in (("rear", 0.010), ("front", 0.006), ("base", 0.004)):  # CoM placement (battery, board)
            i = b.body(name).id; m.body_ipos[i] = b.body_ipos[i] + r.uniform(-1, 1, 3) * [sx, sx * 0.4, sx * 0.6]
        m.actuator_gainprm[:, 0] = M.KP * r.uniform(0.8, 1.3, 6); m.actuator_biasprm[:, 1] = -m.actuator_gainprm[:, 0]
        ts = M.TS * r.uniform(0.8, 1.15, 6); m.actuator_forcerange[:, 0] = -ts; m.actuator_forcerange[:, 1] = ts
        m.dof_damping[self.jv] = M.DAMP * r.uniform(0.7, 1.4, 6); m.dof_frictionloss[self.jv] = M.FRIC * r.uniform(0.5, 1.5, 6)
        m.dof_armature[self.jv] = M.ARM * r.uniform(0.7, 1.4, 6)
        if G["mount_deg"] > 0:                                           # IMU mount error: rotate the site (gyro and gravity read in it)
            i = b.site("imu").id; e = np.radians(r.uniform(-1, 1, 3) * G["mount_deg"]); a = np.linalg.norm(e)
            dq = np.r_[math.cos(a / 2), math.sin(a / 2) * e / max(a, 1e-12)]; qq = np.zeros(4)
            mujoco.mju_mulQuat(qq, b.site_quat[i], dq); m.site_quat[i] = qq
        mu = r.uniform(0.6, 1.2)
        for g in self.foot_g: m.geom_friction[g, 0] = mu * r.uniform(0.9, 1.1)

    def phase(self, idx=slice(None)):
        return self.ph[idx]

    def _reset(self, idx):
        k = len(idx)
        if k == 0: return
        r = self.rng
        s = np.tile(self.state0, (k, 1)); hold = np.zeros(k, bool)
        if self.randomize:
            self.zero_err[idx] = np.radians(r.uniform(-1, 1, (k, 6)) * G["zero_deg"])   # reading = true angle + zero error
            hold = r.random(k) < G["hold_p"]                              # standing hold: servos at reading 0, phase 0, zero command
            s[:, 1 + self.jq] += np.where(hold[:, None], -self.zero_err[idx], r.uniform(-0.1, 0.1, (k, 6)))
            s[:, 1 + 2] += np.where(hold, 0.0, 0.003)
            self.delay[idx] = r.integers(G["delay_lo"], G["delay_hi"] + 1, k)
            self.enc_off[idx] = r.uniform(0, COUNT, (k, 6)); self.gyro_bias[idx] = r.normal(0, 0.02, (k, 3))
            self.phase0[idx] = np.where(hold, 0.0, r.uniform(0, 1, k))
        else:
            self.phase0[idx] = 0.0; self.delay[idx] = G["nom_delay"]
        self.ph[idx] = self.phase0[idx]
        self.state[idx] = s
        qr = s[:, 1 + self.jq] + self.zero_err[idx]                        # what the servos read
        self.prev_act[idx] = np.where(hold[:, None], 0.0, qr / ACT_SCALE); self.prev_target[idx] = np.where(hold[:, None], 0.0, qr)
        self.prev_target2[idx] = self.prev_target[idx]
        self.prev_q[idx] = self._enc(s[:, 1 + self.jq], idx); self.prev_dq[idx] = 0
        self.t[idx] = 0; self.t_res[idx] = 200
        self._sample_cmd(idx)
        if hold.any():
            h = idx[hold]
            if self.cmd_fixed is None: self.cmd[h] = 0.0
            self.t_res[h] = r.integers(25, 150, len(h))                 # the command steps in after 0.5..3 s

    def _sample_cmd(self, idx):
        k = len(idx)
        if k == 0: return
        if self.cmd_fixed is not None:
            self.cmd[idx] = self.cmd_fixed; return
        r = self.rng
        vx = r.uniform(*G["vx"], k)
        if G["back"]: vx = np.where(r.random(k) < 0.15, r.uniform(-0.08, -0.03, k), vx)
        wz = np.where(r.random(k) < 0.5, 0.0, r.uniform(-G["wz"], G["wz"], k))
        turn_only = r.random(k) < 0.1
        vx = np.where(turn_only, 0.0, vx); wz = np.where(turn_only, np.sign(r.uniform(-1, 1, k)) * r.uniform(0.25, G["wz"], k), wz)
        still = r.random(k) < G["still_p"]
        self.cmd[idx, 0] = np.where(still, 0.0, vx); self.cmd[idx, 1] = np.where(still, 0.0, wz)

    def _enc(self, q, idx=slice(None)):
        return np.floor((q + self.zero_err[idx] + self.enc_off[idx]) / COUNT) * COUNT - self.enc_off[idx] + COUNT / 2

    def _grav_imu(self, rot):               # rot: site x/y/z axes in world (n, 9) -> gravity in the site frame
        return -np.stack([rot[:, 2], rot[:, 5], rot[:, 8]], 1)

    def _obs(self, gyro, rot):
        q = self._enc(self.state[:, 1 + self.jq])
        dq = (q - self.prev_q) / (M.DT * SUB)
        self.prev_q = q
        ph = 2 * math.pi * self.phase()
        g = self._grav_imu(rot)
        if self.randomize:
            g = g + self.rng.normal(0, 0.015, g.shape); gyro = gyro + self.gyro_bias + self.rng.normal(0, 0.03, gyro.shape)
        return np.concatenate([gyro * 0.25, g, self.cmd[:, :1] * 2, np.zeros((self.n, 1)), self.cmd[:, 1:] * 0.5,
                               q, dq * 0.05, self.prev_act, np.sin(ph)[:, None], np.cos(ph)[:, None]], 1).astype(np.float32)

    def reset(self):
        d = mujoco.MjData(self.base)
        if self.base.nkey: mujoco.mj_resetDataKeyframe(self.base, d, 0)
        mujoco.mj_forward(self.base, d)
        rot = np.tile(np.r_[d.sensordata[3:12]], (self.n, 1))
        self.last = dict(vel=np.zeros((self.n, 3)), touch=np.ones((self.n, 4)), fh=np.zeros((self.n, 4)), ref=np.zeros((self.n, 4)))
        o = self._obs(np.zeros((self.n, 3)), rot)
        return o, self._priv(o)

    def _priv(self, o):
        return np.concatenate([o, self.last["vel"], (self.last["touch"] > 0).astype(np.float32), self.state[:, 1 + 2:1 + 3] * 10,
                               self.last["fh"] * 50, self.last["ref"]], 1).astype(np.float32)

    def kin(self, st):
        """Heading-frame base velocity (heading = base yaw - waist yaw / 2), yaw rate of that heading, base rotation matrix."""
        qp = st[:, 1:1 + self.base.nq]; qv = st[:, 1 + self.base.nq:1 + self.base.nq + self.base.nv]
        R = quat_mat(qp[:, 3:7])
        psi = quat_rot_z(qp[:, 3:7]) - 0.5 * qp[:, self.jq[0]]
        c, s = np.cos(psi), np.sin(psi)
        vx = c * qv[:, 0] + s * qv[:, 1]; vy = -s * qv[:, 0] + c * qv[:, 1]
        wz = (R @ qv[:, 3:6, None])[:, 2, 0] - 0.5 * qv[:, self.jv[0]]
        return vx, vy, qv[:, 2], wz, R

    def step(self, act, substates=False):
        n = self.n
        act = np.clip(act, -5, 5)
        target = np.clip(ACT_SCALE * act, -LIM, LIM)
        # goal latency D substeps after the observation: target_k acts from substep D of this window on (D >= SUB: next window)
        j = np.arange(SUB)[None, :]; D = self.delay[:, None]
        use1 = ((j < D) & (j >= D - SUB))[:, :, None]; use2 = (j < D - SUB)[:, :, None]
        ctrl = np.where(use1, self.prev_target[:, None, :], np.where(use2, self.prev_target2[:, None, :], target[:, None, :]))
        ctrl = ctrl - self.zero_err[:, None, :]                           # the servo holds its reading, i.e. true angle = goal - zero error
        if self.randomize and self.shove:
            kick = self.rng.random(n) < (M.DT * SUB) / 3.0
            self.state[kick, 1 + self.base.nq:1 + self.base.nq + 2] += self.rng.uniform(-self.shove_v, self.shove_v, (int(kick.sum()), 2))
        st, sd = rollout.rollout(self.models, self.datas, self.state, ctrl, nstep=SUB, persistent_pool=True)
        self.state = st[:, -1].copy()
        S = M.SENS
        gyro = sd[:, -1, S["gyro"][0]:S["gyro"][1]]; rot = sd[:, -1, S["rot"][0]:S["rot"][1]]
        touch = sd[:, :, S["touch"][0]:S["touch"][1]]; cfrac = (touch > 0).mean(1); contact = cfrac > 0.5
        fv = sd[:, :, S["fvel"][0]:S["fvel"][1]].reshape(n, SUB, 4, 3)
        fz = sd[:, :, S["fpos"][0]:S["fpos"][1]].reshape(n, SUB, 4, 3)[:, :, :, 2] - M.FOOT_R
        frc = sd[:, :, S["frc"][0]:S["frc"][1]]
        vx, vy, vz, wz, R = self.kin(self.state)
        g = -R[:, 2, :]                                                   # gravity in the base frame
        z = self.state[:, 1 + 2]
        q = self.state[:, 1 + self.jq]; dq = self.state[:, 1 + self.base.nq + self.jv]
        cx, cw = self.cmd[:, 0], self.cmd[:, 1]
        moving = (np.abs(cx) > 0.02) | (np.abs(cw) > 0.1)
        self.t += 1
        self.ph = (self.ph + cadence(self.cmd)[0] * M.DT * SUB) % 1.0
        qref, sw, u, A = reference(self.phase(), self.cmd)
        mid = sw & (u > 0.2) & (u < 0.8)
        fh = fz.mean(1)
        slip = ((fv[:, :, :, :2] ** 2).sum(3) * (touch > 0)).mean(1).sum(1)   # loaded feet, horizontal speed^2
        qr = q + self.zero_err                                            # joint readings (what the policy controls)
        e_ref = ((qr[:, 2:] - qref) ** 2).mean(1)
        sig = 0.12 + 0.5 * np.abs(A).mean(1)                              # looser when the stride is large
        # front and rear feet of one side closer than 25 mm along the heading (they collide in the sim; the reward keeps them apart)
        fp = sd[:, -1, S["fpos"][0]:S["fpos"][1]].reshape(n, 4, 3)
        psi = quat_rot_z(self.state[:, 4:8]) - 0.5 * q[:, 0]
        hx = fp[:, :, 0] * np.cos(psi)[:, None] + fp[:, :, 1] * np.sin(psi)[:, None]
        collide = np.clip(0.025 - (hx[:, 0] - hx[:, 2]), 0, None) / 0.025 + np.clip(0.025 - (hx[:, 1] - hx[:, 3]), 0, None) / 0.025
        r = dict(
            track_v=np.exp(-(cx - vx) ** 2 / 0.003),
            track_w=np.exp(-(cw - wz) ** 2 / 0.04),
            prog_w=np.clip(wz * np.sign(cw), -np.abs(cw), np.abs(cw)),    # linear: the exponential is flat far from the command
            imit=np.exp(-e_ref / sig ** 2 * 4) * np.where((np.abs(cx) < 0.02) & (np.abs(cw) > 0.1), W["imit_turn"], 1.0),   # turning in place: own pattern allowed
            swing_contact=(sw * cfrac).sum(1),
            clear=(np.clip(fh, 0, W["clear_h"]) / W["clear_h"] * mid).sum(1),
            slip=slip,
            tilt=g[:, 0] ** 2 + g[:, 1] ** 2,
            height=np.clip(self.z0 - 0.012 - z, 0, None) ** 2 * 100,
            rate=sd[:, -1, 0] ** 2 + sd[:, -1, 1] ** 2,
            act_rate=((act - self.prev_act) ** 2).sum(1),
            acc=(((dq - self.prev_dq) / (M.DT * SUB)) ** 2).sum(1),
            waist=qr[:, 0] ** 2 + qr[:, 1] ** 2 + 4 * np.clip(np.abs(qr[:, :2]) - W["waist_lim"], 0, None).sum(1),
            torque=(frc ** 2).mean(1).sum(1) / M.TS ** 2 * 0.05,
            still=(np.abs(dq).sum(1) * 0.1 + (np.abs(qr)).sum(1)) * (~moving),
            alive=np.ones(n),
            vy=vy ** 2 * 10,
            collide=collide)
        rew = sum(W[k] * v for k, v in r.items())
        fell = (g[:, 2] > -0.5) | (z < 0.52 * self.z0)
        timeout = self.t >= self.max_steps
        rew = rew - 10.0 * fell
        info = dict(terms={k: float((W[k] * v).mean()) for k, v in r.items()}, vx=vx.copy(), vy=vy.copy(), wz=wz.copy(), fell=fell.copy(),
                    timeout=timeout & ~fell, frc=np.abs(frc).max(1), contact=contact, cfrac=cfrac, slip=slip, z=z.copy(), swing=sw, qref=qref,
                    fh=fh, q=q.copy(), dq=dq.copy(), g=g.copy(), fv=fv[:, -1].copy())
        if substates: info["sub"] = st
        self.prev_act = act.copy(); self.prev_target2 = self.prev_target; self.prev_target = target; self.prev_dq = dq
        self.last = dict(vel=np.stack([vx, vy, vz], 1), touch=touch[:, -1], fh=fh, ref=qref)
        rs = np.flatnonzero((self.t >= self.t_res) & ~fell & ~timeout)
        self._sample_cmd(rs); self.t_res[rs] = self.t[rs] + int(4.0 / (M.DT * SUB))
        done = fell | timeout
        obs = self._obs(gyro, rot); priv = self._priv(obs)
        info["final_priv"] = priv
        if done.any():
            idx = np.flatnonzero(done)
            self._reset(idx)
            self.last["vel"][idx] = 0; self.last["touch"][idx] = 1; self.last["fh"][idx] = 0; self.last["ref"][idx] = 0
            obs[idx] = self._obs_rows(idx, rot[idx]); priv = self._priv(obs)
        return obs, priv, rew.astype(np.float32), done, info

    def _obs_rows(self, idx, rot):
        k = len(idx)
        ph = 2 * math.pi * self.phase(idx)
        return np.concatenate([np.zeros((k, 3)), np.tile([0, 0, -1.0], (k, 1)), self.cmd[idx, :1] * 2, np.zeros((k, 1)),
                               self.cmd[idx, 1:] * 0.5, self.prev_q[idx], np.zeros((k, 6)), self.prev_act[idx],
                               np.sin(ph)[:, None], np.cos(ph)[:, None]], 1).astype(np.float32)
