"""Build the NiuNiu model from the CAD parts. From the repo root:
    .venv/bin/python model/build.py

Writes
  mechanical/stl/body-front.stl          only when mechanical/stl/body-forward.stl is missing: a generated front body, frame F, mm
  model/assets/*.stl         all meshes in robot frame R (mm; the MJCF scales them by 0.001)
  model/assets/voxels.npz    0.5 mm voxel grids of cross / rear / front (mass properties, waist sweep)
  model/niuniu.xml           the robot (conventions: model/README.md)

Frames: F = the CAD file frame; R = robot frame, X = -x_F, Y = -y_F, Z = z_F + 33 (origin at the waist centre).

The front body is mechanical/stl/body-forward.stl. It is drawn in the rear body's place in F with
its ears on the pitch axis (horn plate at F y -37..-33, idler at +29..+37); it goes to the front by a half turn about the pitch
axis (R: X -> -X, Z -> -Z), which puts its horn plate at R +Y, on the cross's pitch servo shaft (F y -32.5). The part is
symmetric top/bottom to 0.04 cm3, so the half turn only swaps its top and bottom.

Fallback when body-forward.stl is missing: the front body is the rear body mirrored front-to-back, with its waist end (|X| < CUT) turned a quarter turn about the
body axis: the rear's top/bottom ears (on the yaw axis) become side ears on the pitch axis, the rear's side cut-outs (yaw travel)
become top/bottom cut-outs (pitch travel). The hip ring (pockets, holes) is the plain mirror. The cross is symmetric under that
quarter turn (both arms 16 mm wide, ends 32.5 from the waist centre), so the interface is the same as the rear's.

The controller board (with the IMU) is on the cross (body base), vertical, on the cross's front face; site imu is on base with the
robot-frame axes (the firmware rotates the real IMU into them by a measured mount rotation).
"""
import json, os, struct
for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"): os.environ.setdefault(_v, "1")   # stay light
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
STL = os.path.join(os.path.dirname(HERE), "mechanical", "stl")
ASSETS = os.path.join(HERE, "assets")

# ---------------------------------------------------------------- parameters (mm, g) — one edit each
HUB_R, FOOT_R, ROD_R = 7.0, 4.0, 2.0     # leg.stl: hub disc, foot ball, rod; the leg length is measured from the STL (leg_length)
HIP_X = 70.0           # |X| of the hip axes
LEG_Y = 42.0           # |Y| of the leg plane: middle of the hub (|Y| 40..44, on the servo horn) and of the foot ball
HORN_Y = 39.5          # |Y| of the hip servo shaft tip (outer face of the pocket)
CUT = 37.0             # |X| where the front body switches from the turned waist end to the mirrored hip ring
BATTERY_C = (-55.0, 0.0, -23.0)   # battery centre in R (55 along X, 30 along Y, 17 along Z); bottom at Z -31.5
# controller board (one-piece PCB with the IMU) on the cross, vertical: its plane is perpendicular to the body axis, against the
# cross's front face (X 24.6), 50.8 side vertical (Z), 43.2 across (Y), parts toward +X. Chosen by sweep.py ("board_faces"):
# the only one of the four face/orientation options that is collision-free over the waist range (see README).
BOARD_LO = (24.6, -21.6, -25.4)   # board envelope lower corner in R
BOARD_SIZE = (12.0, 43.2, 50.8)   # envelope X (PCB + tallest part) x Y x Z
IMU_POS = (26.6, 0.0, 0.0)        # site imu: outline centre, on the parts side of the PCB (chip position on the board unknown)
GUSSET_Y = 33.0       # front only: the ear gussets (|Y| 30..35 in the rear) start at |Y| 33, clear of the cross's
                       # forward half (the cross reaches X +24.6 forward but only -11 back, so the mirrored gusset would cut it)
VOX = 0.5              # voxel size for mass properties and the waist sweep
PLA = 1.24e-3          # g / mm^3
M = dict(servo=9.0, cross=18.0, battery=60.0, board=14.0, wires_rear=4.0, wires_front=4.0)   # rear, front, leg: STL volume x PLA
WAIST_LIM = 0.7        # target; build uses waist_ranges.json (written by sweep.py) when it is narrower
HIP_LIM = 2.618
# servo constants (spec)
KP, TS, ARM, FRIC, DAMP = 0.68, 0.20, 5.06e-4, 0.02, 0.031


# ---------------------------------------------------------------- STL io
def load_stl(p):
    b = open(p, "rb").read()
    n = struct.unpack("<I", b[80:84])[0]
    assert 84 + 50 * n == len(b), f"{p}: not a binary STL"
    a = np.frombuffer(b[84:], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n)
    return a["v"].astype(float)


def save_stl(p, t, name="niuniu"):
    t = np.asarray(t, float)
    nrm = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-12)
    a = np.zeros(len(t), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    a["n"], a["v"] = nrm, t
    with open(p, "wb") as f:
        f.write(name.encode().ljust(80, b" ")[:80]); f.write(struct.pack("<I", len(t))); f.write(a.tobytes())


def F_to_R(t):
    t = np.array(t, float); t[..., 0] *= -1; t[..., 1] *= -1; t[..., 2] += 33.0; return t


def R_to_F(t):
    t = np.array(t, float); t[..., 0] *= -1; t[..., 1] *= -1; t[..., 2] -= 33.0; return t


def mesh_volume(t):
    return np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() / 6


# ---------------------------------------------------------------- triangle clipping by a plane X = c
def clip(t, c, keep_below):
    """Keep the part of the triangle soup with X <= c (keep_below) or X >= c. Cut edges are left open."""
    s = (t[:, :, 0] - c) * (1 if keep_below else -1)     # <= 0 means kept
    inside = s <= 0
    out = [t[inside.all(1)]]
    for tri, si in zip(t[~inside.all(1) & inside.any(1)], s[~inside.all(1) & inside.any(1)]):
        poly = []
        for i in range(3):
            a, b, sa, sb = tri[i], tri[(i + 1) % 3], si[i], si[(i + 1) % 3]
            if sa <= 0: poly.append(a)
            if (sa <= 0) != (sb <= 0):
                poly.append(a + sa / (sa - sb) * (b - a))
        for k in range(1, len(poly) - 1):
            out.append(np.array([[poly[0], poly[k], poly[k + 1]]]))
    return np.concatenate(out)


# ---------------------------------------------------------------- voxels (common grid in R, symmetric about the X axis and X = 0)
NX, NYZ = int(180 / VOX), int(84 / VOX)
GX = -90 + VOX * (np.arange(NX) + 0.5)
GYZ = -42 + VOX * (np.arange(NYZ) + 0.5)


def voxelize(t):
    """Solid of a closed triangle soup on the R grid, by ray parity along X."""
    jit = np.array([1.37e-4, 2.71e-4])
    hits_c, hits_x = [], []
    for tri in t:
        y, z = tri[:, 1], tri[:, 2]
        iy0, iy1 = np.searchsorted(GYZ, y.min()), np.searchsorted(GYZ, y.max())
        iz0, iz1 = np.searchsorted(GYZ, z.min()), np.searchsorted(GYZ, z.max())
        if iy1 <= iy0 or iz1 <= iz0: continue
        IY, IZ = np.meshgrid(np.arange(iy0, iy1), np.arange(iz0, iz1), indexing="ij")
        py, pz = GYZ[IY] + jit[0], GYZ[IZ] + jit[1]
        (y0, y1, y2), (z0, z1, z2) = y, z
        d = (y1 - y0) * (z2 - z0) - (y2 - y0) * (z1 - z0)
        if abs(d) < 1e-12: continue
        u = ((py - y0) * (z2 - z0) - (y2 - y0) * (pz - z0)) / d
        v = ((y1 - y0) * (pz - z0) - (py - y0) * (z1 - z0)) / d
        m = (u >= 0) & (v >= 0) & (u + v <= 1)
        if not m.any(): continue
        x = tri[0, 0] + u[m] * (tri[1, 0] - tri[0, 0]) + v[m] * (tri[2, 0] - tri[0, 0])
        hits_c.append(IY[m] * NYZ + IZ[m]); hits_x.append(x)
    c, x = np.concatenate(hits_c), np.concatenate(hits_x)
    o = np.lexsort((x, c)); c, x = c[o], x[o]
    vox = np.zeros((NX, NYZ * NYZ), bool)
    starts = np.r_[0, np.nonzero(np.diff(c))[0] + 1, len(c)]
    bad = 0
    for a, b in zip(starts[:-1], starts[1:]):
        if (b - a) % 2: bad += 1; continue
        xs = x[a:b]
        for x0, x1 in zip(xs[0::2], xs[1::2]):
            i0, i1 = np.searchsorted(GX, x0), np.searchsorted(GX, x1)
            vox[i0:i1, c[a]] = True
    if bad: print(f"  voxelize: {bad} odd columns skipped")
    return vox.reshape(NX, NYZ, NYZ)


def quarter_turn_waist(vox, cut):
    """Rear grid -> front grid: turn the |X| < cut part so +Z goes to +Y, then mirror X."""
    out = vox.copy()
    w = GX > -cut
    IY, IZ = np.meshgrid(np.arange(NYZ), np.arange(NYZ), indexing="ij")
    # new(Y', Z') = old(-Z', Y')
    out[w] = vox[w][:, NYZ - 1 - IZ, IY]
    return out[::-1]


def quarter_turn_tris(t, cut):
    a, b = clip(t, -cut, True), clip(t, -cut, False)        # hip ring (X <= -cut), waist end (X >= -cut)
    b = b.copy(); y, z = b[..., 1].copy(), b[..., 2].copy(); b[..., 1], b[..., 2] = z, -y   # (Y, Z) -> (Z, -Y)
    t = np.concatenate([a, b]); t[..., 0] *= -1
    return t[:, ::-1]                                          # the mirror flips the winding


def fix_gussets_tris(t):
    v = t.reshape(-1, 3).copy()
    m = (np.abs(v[:, 2]) <= 1.6) & (np.abs(np.abs(v[:, 1]) - 30) < 0.1) & (v[:, 0] > 20) & (v[:, 0] < CUT)
    assert m.sum() == 24, m.sum()      # the four inner-edge corners of the two gussets
    v[m, 1] = np.sign(v[m, 1]) * GUSSET_Y
    return v.reshape(-1, 3, 3)


def fix_gussets_vox(vox):
    X, Y, Z = np.meshgrid(GX, GYZ, GYZ, indexing="ij")
    cut = (X > 6.5) & (X < 30) & (np.abs(Y) > 25) & (np.abs(Y) < GUSSET_Y) & (np.abs(Z) < 1.6)
    out = vox & ~cut
    print(f"  gussets: removed {int((vox & cut).sum())} front voxels ({(vox & cut).sum() * VOX ** 3:.0f} mm3)")
    return out


def vox_props(vox, mass):
    idx = np.nonzero(vox)
    p = np.stack([GX[idx[0]], GYZ[idx[1]], GYZ[idx[2]]], 1)
    return point_props(p, mass)


def point_props(p, mass):
    """Mass, CoM and inertia about the CoM (mm, g) of `mass` spread evenly over points p (voxel centres)."""
    c = p.mean(0); q = p - c; m = mass / len(p)
    I = m * (np.eye(3) * (q * q).sum() - q.T @ q) + np.eye(3) * mass * VOX ** 2 / 6
    return mass, c, I


def box_props(mass, centre, size, R=np.eye(3)):
    sx, sy, sz = size
    I = mass / 12 * np.diag([sy * sy + sz * sz, sx * sx + sz * sz, sx * sx + sy * sy])
    return mass, np.asarray(centre, float), R @ I @ R.T


def combine(parts):
    mt = sum(p[0] for p in parts)
    c = sum(p[0] * p[1] for p in parts) / mt
    I = np.zeros((3, 3))
    for m, ci, Ii in parts:
        d = ci - c; I += Ii + m * (np.eye(3) * (d @ d) - np.outer(d, d))
    return mt, c, I


# ---------------------------------------------------------------- primitive meshes
# ---------------------------------------------------------------- the leg (one part, used four times)
def leg_tris(side):
    """leg.stl in the leg frame (mm): hip axis = Y axis, origin on the hip axis in the leg plane, foot toward -Z. The file is drawn in
    place as the front right leg; the left ones (side +1) are the same part turned half way round about the vertical."""
    t = F_to_R(load_stl(os.path.join(STL, "leg.stl"))) - [HIP_X, -LEG_Y, 0]
    if side > 0: t[..., :2] *= -1
    return t


def leg_length():
    """Hip axis to foot-ball centre, from the STL (the hub disc is its top, the ball its bottom). Checks the constants above on the way."""
    p = leg_tris(-1).reshape(-1, 3); lo, hi = p.min(0), p.max(0)
    assert np.allclose([lo[0], hi[0], hi[2]], [-HUB_R, HUB_R, HUB_R], atol=0.1), "leg.stl: the hub is not on the hip axis (HIP_X, HUB_R)"
    assert np.allclose([lo[1], hi[1]], [-FOOT_R, FOOT_R], atol=0.1), "leg.stl: the foot ball is not in the leg plane (LEG_Y, FOOT_R)"
    return round(float(-lo[2] - FOOT_R), 1)


def solid_props(t, mass):
    """(mass, centre of mass, inertia about it) of a closed triangle mesh with uniform density."""
    a, b, c = t[:, 0], t[:, 1], t[:, 2]; v6 = np.einsum("ij,ij->i", a, np.cross(b, c)); V = v6.sum() / 6
    com = (v6[:, None] * (a + b + c)).sum(0) / (24 * V); s = a + b + c
    S = sum(np.einsum("i,ij,ik->jk", v6, p, p) for p in (a, b, c, s)) / 120 / V * mass      # second moments about the origin
    S -= mass * np.outer(com, com)
    return mass, com, np.trace(S) * np.eye(3) - S


# ---------------------------------------------------------------- servo placements (mesh frame: output axis +z, shaft tip z = 0,
# case 28.8 x 12 x 22.5, long side toward -x; see trunk_servo.stl)
SERVO_BOX = ((-8.2, 0.0, -11.25), (28.8, 12.0, 22.5))


def rot_cols(ex, ey, ez):
    Rm = np.array([ex, ey, ez], float).T
    assert abs(np.linalg.det(Rm) - 1) < 1e-9
    return Rm


def servo_places():
    """name -> (body, pos R mm, rotation R) of each EM-2030 mesh."""
    P = {}
    # yaw servo in the cross: axis up, shaft tip under the rear's top ear (F z = -0.5 -> Z 32.5), long side toward +X
    P["servo_yaw"] = ("base", (0, 0, 32.5), rot_cols([-1, 0, 0], [0, -1, 0], [0, 0, 1]))
    # pitch servo in the cross: shaft toward +Y (F y = -32.5), long side toward +X
    P["servo_pitch"] = ("base", (0, 32.5, 0), rot_cols([-1, 0, 0], [0, 0, 1], [0, 1, 0]))
    for body, sx in (("front", 1), ("rear", -1)):
        for sy, nm in ((1, "L"), (-1, "R")):
            # shaft outward (+-Y) at the pocket face, long side toward the waist
            ex = [sx, 0, 0]; ez = [0, sy, 0]; ey = np.cross(ez, ex)   # mesh -x (long side) toward the waist
            P[f"servo_{body}_{nm}"] = (body, (sx * HIP_X, sy * HORN_Y, 0), rot_cols(ex, ey, ez))
    return P


def battery_place():
    # trunk_battery.stl: x -46.09..-29.09 (17), y +-15 (30), z -5..50 (55). Mesh z -> -X, mesh x -> +Z.
    Rm = rot_cols([0, 0, 1], [0, 1, 0], [-1, 0, 0])
    c_mesh = np.array([-37.59, 0, 22.5])
    return np.asarray(BATTERY_C) - Rm @ c_mesh, Rm


def board_place():
    # trunk_board.stl: x 0..50.8 (outline), y 0..43.2, z -0.41..11.64 (PCB underside .. tallest part). Mesh x -> +Z (50.8 vertical),
    # mesh z -> +X (parts forward, away from the cross), mesh y -> -Y.
    Rm = rot_cols([0, 0, 1], [0, -1, 0], [1, 0, 0])
    lo = np.asarray(BOARD_LO, float)
    # mesh (x, y, z) -> (X, Y, Z) = (z, -y, x) + p; want X from lo.x (underside on the cross face), Y from lo.y, Z from lo.z
    p = np.array([lo[0] + 0.41, lo[1] + 43.2, lo[2]])
    return p, Rm


def content_boxes(body):
    """Axis-aligned boxes (lo, hi in R mm) of the servo cases, battery and board carried by `body` (all axis-aligned at q = 0)."""
    out = []
    for n, (b, p, Rm) in servo_places().items():
        if b != body: continue
        c = np.asarray(p) + Rm @ np.array(SERVO_BOX[0]); h = np.abs(Rm) @ np.array(SERVO_BOX[1]) / 2
        out.append((c - h, c + h))
    if body == "rear":
        c, h = np.asarray(BATTERY_C, float), np.array([55, 30, 17]) / 2; out.append((c - h, c + h))
    if body == "base":
        lo = np.asarray(BOARD_LO, float); out.append((lo, lo + BOARD_SIZE))
    return out


def fmt(v, k=6):
    return " ".join(f"{x:.{k}g}" for x in np.ravel(v))


def quat(Rm):
    import mujoco
    q = np.zeros(4); mujoco.mju_mat2Quat(q, np.asarray(Rm, float).ravel()); return q


def inertial_xml(props):
    m, c, I = props
    I = I * 1e-9  # g mm^2 -> kg m^2
    return (f'<inertial pos="{fmt(c * 1e-3)}" mass="{m * 1e-3:.6g}" '
            f'fullinertia="{I[0, 0]:.6g} {I[1, 1]:.6g} {I[2, 2]:.6g} {I[0, 1]:.6g} {I[0, 2]:.6g} {I[1, 2]:.6g}"/>')


def waist_ranges():
    p = os.path.join(HERE, "waist_ranges.json")
    r = dict(waist_yaw=[-WAIST_LIM, WAIST_LIM], waist_pitch=[-WAIST_LIM, WAIST_LIM])
    if os.path.exists(p):
        for k, (lo, hi) in json.load(open(p))["mjcf"].items():
            r[k] = [max(lo, -WAIST_LIM), min(hi, WAIST_LIM)]
    return r


def main():
    os.makedirs(ASSETS, exist_ok=True)
    cross = F_to_R(load_stl(os.path.join(STL, "base-link.stl")))
    rear = F_to_R(load_stl(os.path.join(STL, "body-back.stl")))
    front_stl = os.path.join(STL, "body-forward.stl")
    if os.path.exists(front_stl):
        front = F_to_R(load_stl(front_stl)); front[..., 0] *= -1; front[..., 2] *= -1     # half turn about Y (winding kept)
        front_src = "body-forward, half turn about the pitch axis"
    else:
        front = fix_gussets_tris(quarter_turn_tris(rear, CUT)); front_src = "generated from body-back"
        save_stl(os.path.join(STL, "body-front.stl"), R_to_F(front), "NiuNiu body-front, frame F, mm")
    save_stl(os.path.join(ASSETS, "base_link.stl"), cross, "base-link in R")
    save_stl(os.path.join(ASSETS, "body_back.stl"), rear, "body-back in R")
    save_stl(os.path.join(ASSETS, "body_front.stl"), front, "front body in R")
    legL, legR = leg_tris(1), leg_tris(-1)
    save_stl(os.path.join(ASSETS, "leg_L.stl"), legL); save_stl(os.path.join(ASSETS, "leg_R.stl"), legR)
    LEG = leg_length()
    # trunk_servo.stl, trunk_board.stl, trunk_battery.stl in ASSETS are OpenOstr's meshes (EM-2030, controller board, battery): inputs, not generated

    # voxels and mass properties
    vc, vr = voxelize(cross), voxelize(rear)
    vf = voxelize(front) if os.path.exists(front_stl) else fix_gussets_vox(quarter_turn_waist(vr, CUT))
    # the same grids with the parts each body carries (servo cases, battery, board) as boxes: used by the waist sweep
    def with_boxes(v, body):
        v = v.copy(); X, Y, Z = np.meshgrid(GX, GYZ, GYZ, indexing="ij")
        for lo, hi in content_boxes(body):
            v |= (X > lo[0]) & (X < hi[0]) & (Y > lo[1]) & (Y < hi[1]) & (Z > lo[2]) & (Z < hi[2])
        return v
    np.savez_compressed(os.path.join(ASSETS, "voxels.npz"), cross=vc, rear=vr, front=vf, gx=GX, gyz=GYZ, vox=VOX,
                        cross_full=with_boxes(vc, "base"), rear_full=with_boxes(vr, "rear"), front_full=with_boxes(vf, "front"))
    vol = {k: v.sum() * VOX ** 3 for k, v in (("cross", vc), ("rear", vr), ("front", vf))}
    print("voxel volumes cm3:", {k: round(v / 1000, 2) for k, v in vol.items()},
          " mesh volumes:", round(mesh_volume(cross) / 1000, 2), round(mesh_volume(rear) / 1000, 2), round(mesh_volume(front) / 1000, 2))
    M["rear"] = round(mesh_volume(rear) * PLA, 1)                                   # watertight CAD part
    M["front"] = round((mesh_volume(front) if os.path.exists(front_stl) else vol["front"]) * PLA, 1)   # generated one is open
    M["leg"] = round(mesh_volume(legL) * PLA, 1)
    print("front:", front_src)

    def servo_props(name):
        body, p, Rm = servo_places()[name]
        return box_props(M["servo"], np.asarray(p) + Rm @ np.array(SERVO_BOX[0]), SERVO_BOX[1], Rm)

    bat_c = np.asarray(BATTERY_C, float)
    board_c = np.asarray(BOARD_LO) + np.asarray(BOARD_SIZE) / 2
    table = {
        "base": [("cross", vox_props(vc, M["cross"])), ("servo_yaw", servo_props("servo_yaw")), ("servo_pitch", servo_props("servo_pitch")),
                 ("board", box_props(M["board"], board_c, BOARD_SIZE))],
        "rear": [("body_back", vox_props(vr, M["rear"])), ("servo_rear_L", servo_props("servo_rear_L")), ("servo_rear_R", servo_props("servo_rear_R")),
                 ("battery", box_props(M["battery"], bat_c, (55, 30, 17))),
                 ("wires", box_props(M["wires_rear"], (-45, 0, 0), (40, 40, 40)))],
        "front": [("body_front", vox_props(vf, M["front"])), ("servo_front_L", servo_props("servo_front_L")), ("servo_front_R", servo_props("servo_front_R")),
                  ("wires", box_props(M["wires_front"], (45, 0, 0), (40, 40, 40)))],
    }
    props = {b: combine([p for _, p in v]) for b, v in table.items()}
    props["leg"] = solid_props(legR, M["leg"]); props["leg_L"] = solid_props(legL, M["leg"])
    json.dump({b: {"parts": {n: round(p[0], 2) for n, p in v}, "mass": round(props[b][0], 2), "com_mm": np.round(props[b][1], 2).tolist()}
               for b, v in table.items()} | {"leg": {"mass": M["leg"], "com_mm": np.round(props["leg"][1], 2).tolist()}},
              open(os.path.join(HERE, "mass_table.json"), "w"), indent=1)

    rng = waist_ranges()
    sp = servo_places()

    def servo_geoms(body):
        return "".join(f'\n      <geom name="{n}" class="visual" type="mesh" mesh="servo" pos="{fmt(np.asarray(p) * 1e-3)}" quat="{fmt(quat(Rm))}" material="servo"/>'
                       for n, (b, p, Rm) in sp.items() if b == body)

    def leg(name, x, y):
        side = "L" if y > 0 else "R"
        return f'''
      <body name="{name}" pos="{x * 1e-3:.4g} {y * 1e-3:.4g} 0">
        {inertial_xml(props["leg_L" if side == "L" else "leg"])}
        <joint name="{name}" class="hip"/>
        <geom name="{name}_leg" class="visual" type="mesh" mesh="leg_{side}" material="leg"/>
        <geom name="{name}_foot" class="foot" type="sphere" pos="0 0 {-LEG * 1e-3:.4g}" size="{FOOT_R * 1e-3:.4g}"/>
        <site name="{name}_foot" pos="0 0 {-LEG * 1e-3:.4g}" size="{(FOOT_R + 1) * 1e-3:.4g}"/>
      </body>'''

    bp, bR = battery_place(); kp_, kR = board_place()
    xml = f'''<mujoco model="niuniu">
  <!-- Generated by model/build.py from mechanical/stl; do not edit by hand.
       Robot frame: origin at the waist centre, +X forward, +Y left, +Z up. Conventions: model/README.md -->
  <compiler angle="radian" meshdir="assets" inertiafromgeom="false"/>
  <option timestep="0.002" integrator="implicitfast"/>
  <default>
    <geom solref="0.005 1" friction="1.0 0.02 0.01" contype="1" conaffinity="0"/>
    <joint type="hinge" limited="true" armature="{ARM}" frictionloss="{FRIC}" damping="{DAMP}"/>
    <position kp="{KP}" forcerange="{-TS} {TS}" ctrllimited="true"/>
    <default class="visual"><geom contype="0" conaffinity="0" group="2" mass="0"/></default>
    <default class="coll"><geom group="3" rgba=".5 .5 .5 .3"/></default>
    <default class="foot"><geom friction="1.0 0.02 0.01" rgba=".9 .45 .1 1"/></default>
    <default class="hip"><joint axis="0 1 0" range="{-HIP_LIM} {HIP_LIM}"/></default>
  </default>
  <asset>
    <mesh name="base_link" file="base_link.stl" scale=".001 .001 .001"/>
    <mesh name="body_back" file="body_back.stl" scale=".001 .001 .001"/>
    <mesh name="body_front" file="body_front.stl" scale=".001 .001 .001"/>
    <mesh name="leg_L" file="leg_L.stl" scale=".001 .001 .001"/>
    <mesh name="leg_R" file="leg_R.stl" scale=".001 .001 .001"/>
    <mesh name="servo" file="trunk_servo.stl" scale=".001 .001 .001"/>
    <mesh name="board" file="trunk_board.stl" scale=".001 .001 .001"/>
    <mesh name="battery" file="trunk_battery.stl" scale=".001 .001 .001"/>
    <material name="cross" rgba=".35 .6 .9 1"/>
    <material name="rear" rgba=".95 .62 .2 1"/>
    <material name="front" rgba=".95 .78 .35 1"/>
    <material name="servo" rgba=".12 .12 .14 1"/>
    <material name="leg" rgba=".2 .2 .22 1"/>
    <material name="board" rgba=".1 .45 .25 1"/>
    <material name="battery" rgba=".25 .25 .6 1"/>
  </asset>
  <worldbody>
    <body name="base" pos="0 0 {(LEG + FOOT_R) * 1e-3:.4g}">
      <freejoint name="root"/>
      {inertial_xml(props["base"])}
      <geom name="base_mesh" class="visual" type="mesh" mesh="base_link" material="cross"/>{servo_geoms("base")}
      <geom name="board" class="visual" type="mesh" mesh="board" pos="{fmt(kp_ * 1e-3)}" quat="{fmt(quat(kR))}" material="board"/>
      <site name="imu" pos="{fmt(np.asarray(IMU_POS) * 1e-3)}" size="0.004"/>
      <geom name="base_col_v" class="coll" type="box" pos="{fmt(np.array([6.8, 0, 0]) * 1e-3)}" size="{fmt(np.array([17.8, 8, 32.5]) * 1e-3)}"/>
      <geom name="base_col_h" class="coll" type="box" pos="{fmt(np.array([6.8, 0, 0]) * 1e-3)}" size="{fmt(np.array([17.8, 32.5, 8]) * 1e-3)}"/>
      <body name="rear">
        {inertial_xml(props["rear"])}
        <joint name="waist_yaw" axis="0 0 -1" range="{rng["waist_yaw"][0]:.4f} {rng["waist_yaw"][1]:.4f}"/>
        <geom name="rear_mesh" class="visual" type="mesh" mesh="body_back" material="rear"/>{servo_geoms("rear")}
        <geom name="battery" class="visual" type="mesh" mesh="battery" pos="{fmt(bp * 1e-3)}" quat="{fmt(quat(bR))}" material="battery"/>
        <geom name="rear_col" class="coll" type="cylinder" fromto="-0.085 0 0 -0.012 0 0" size="0.037"/>{leg("RL", -HIP_X, LEG_Y)}{leg("RR", -HIP_X, -LEG_Y)}
      </body>
      <body name="front">
        {inertial_xml(props["front"])}
        <joint name="waist_pitch" axis="0 1 0" range="{rng["waist_pitch"][0]:.4f} {rng["waist_pitch"][1]:.4f}"/>
        <geom name="front_mesh" class="visual" type="mesh" mesh="body_front" material="front"/>{servo_geoms("front")}
        <geom name="front_col" class="coll" type="cylinder" fromto="0.012 0 0 0.085 0 0" size="0.037"/>{leg("FL", HIP_X, LEG_Y)}{leg("FR", HIP_X, -LEG_Y)}
      </body>
    </body>
  </worldbody>
  <actuator>
    <position name="waist_yaw" joint="waist_yaw" ctrlrange="{rng["waist_yaw"][0]:.4f} {rng["waist_yaw"][1]:.4f}"/>
    <position name="waist_pitch" joint="waist_pitch" ctrlrange="{rng["waist_pitch"][0]:.4f} {rng["waist_pitch"][1]:.4f}"/>
    <position name="FL" joint="FL" ctrlrange="{-HIP_LIM} {HIP_LIM}"/>
    <position name="FR" joint="FR" ctrlrange="{-HIP_LIM} {HIP_LIM}"/>
    <position name="RL" joint="RL" ctrlrange="{-HIP_LIM} {HIP_LIM}"/>
    <position name="RR" joint="RR" ctrlrange="{-HIP_LIM} {HIP_LIM}"/>
  </actuator>
  <keyframe>
    <key name="stand" qpos="0 0 {(LEG + FOOT_R) * 1e-3:.4g} 1 0 0 0 0 0 0 0 0 0" ctrl="0 0 0 0 0 0"/>
  </keyframe>
</mujoco>
'''
    open(os.path.join(HERE, "niuniu.xml"), "w").write(xml)
    tot = sum(props[b][0] for b in ("base", "rear", "front")) + 4 * M["leg"]
    print("leg:", LEG, "mm,", M["leg"], "g each;  shells: rear", M["rear"], "g, front", M["front"], "g;  bodies", {b: round(props[b][0], 1) for b in ("base", "rear", "front")}, " total", round(tot, 1), "g")
    print("waist ranges", rng)
    print("wrote", os.path.join(HERE, "niuniu.xml"))


if __name__ == "__main__":
    main()
