"""Collision-free waist travel and front/rear leg contact. From the repo root (after build.py):
    .venv/bin/python model/sweep.py
Then run build.py again to put the ranges into the MJCF (it reads waist_ranges.json).

Waist: the solids of the cross (user's base-link), the rear body (user's body-back) and the generated front body are voxelized at
0.5 mm (assets/voxels.npz, by build.py). For each waist pose the voxel centres of one part are moved into the other part's frame
and looked up in its grid; a pose collides when more than MIN_HITS voxels (MIN_HITS x 0.125 mm^3) overlap. Voxels within
BEARING mm of the joint axis being moved are left out: there the parts meet on purpose (servo horn on the ear, idler boss in the
ear hole). Resolution: an overlap shows once two parts interpenetrate by about one voxel (0.5 mm); the reported limit angles are
good to about +-0.01 rad plus that. The servo cases, the battery and the controller board ride along as boxes (the board as its
full 50.8 x 43.2 x 12 mm envelope on the cross). Before the waist sweep, the four ways of mounting the board vertically on the
cross (front or back face, 50.8 side vertical or across) are each swept against the moving bodies ("board_faces").

Legs: front and rear leg of one side share the plane |Y| = 42, hip axes 140 mm apart. Each leg is the hub disc, the rod and the
foot ball (sizes from build.py and leg.stl); the 2-D distance between the two legs is scanned over both hip angles."""
import json, os, sys
for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"): os.environ.setdefault(_v, "1")   # stay light
import numpy as np
import build as B

HERE = os.path.dirname(os.path.abspath(__file__))
MIN_HITS = 8
BEARING = 13.0      # mm around the moved joint's axis left out (boss r 11 + play)
STEP = 0.01


def rz(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def ry(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


class Grid:
    def __init__(self, vox, gx, gyz, h):
        self.v, self.h = vox, h
        self.o = np.array([gx[0], gyz[0], gyz[0]]) - h / 2
        self.n = np.array(vox.shape)

    def points(self):
        i = np.nonzero(self.v)
        return np.stack(i, 1) * self.h + self.o + self.h / 2

    def hits(self, p):
        i = np.floor((p - self.o) / self.h).astype(int)
        ok = np.all((i >= 0) & (i < self.n), 1)
        i = i[ok]
        return self.v[i[:, 0], i[:, 1], i[:, 2]]


def rect_r(lo, hi):
    """Smallest and largest distance from the origin of the 2-D rectangle [lo, hi]."""
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    near = np.clip(0, lo, hi); far = np.where(np.abs(lo) > np.abs(hi), lo, hi)
    return float(np.hypot(*near)), float(np.hypot(*far))


def board_faces(z, qs):
    """Collision-free yaw / pitch range of a board box on the cross, for each face and orientation. The board is the full
    50.8 x 43.2 outline, 12 mm thick (PCB + tallest part), centred on the body axis, flat against the face."""
    h = float(z["vox"]); gx = z["gx"]
    xs = gx[z["cross"].any((1, 2))]; front_x, back_x = float(xs.max() + h / 2), float(xs.min() - h / 2)
    faces = {}
    for face, (x0, x1) in (("front", (front_x, front_x + 12.0)), ("back", (back_x - 12.0, back_x))):
        for orient, (wy, wz) in (("50.8 vertical", (21.6, 25.4)), ("50.8 across", (25.4, 21.6))):
            faces[f"{face} face, {orient}"] = (np.array([x0, -wy, -wz]), np.array([x1, wy, wz]))
    pts = {}
    for k in ("rear", "front"):
        for full in (True, False):
            g = Grid(z[k + ("_full" if full else "")], z["gx"], z["gyz"], h); pts[k, full] = g.points()
    out = {}
    for name, (lo, hi) in faces.items():
        res = {}
        for joint, body, rot, a, b, c in (("waist_yaw", "rear", lambda q: rz(-q), 0, 1, 2), ("waist_pitch", "front", ry, 0, 2, 1)):
            r0, r1 = rect_r(lo[[a, b]], hi[[a, b]])
            for full in (True, False):
                p = pts[body, full]
                rr = np.hypot(p[:, a], p[:, b])
                p = p[(rr >= r0 - h) & (rr <= r1 + h) & (p[:, c] > lo[c] - h) & (p[:, c] < hi[c] + h)]     # only these can enter
                n = np.array([np.all((p @ rot(q).T > lo) & (p @ rot(q).T < hi), 1).sum() for q in qs])
                free = n <= MIN_HITS; i0 = len(qs) // 2
                if not free[i0]:
                    rng = None
                else:
                    i1 = i0
                    while i1 + 1 < len(qs) and free[i1 + 1]: i1 += 1
                    j = i0
                    while j - 1 >= 0 and free[j - 1]: j -= 1
                    rng = [float(qs[j]), float(qs[i1])]
                res[joint + ("" if full else " (shell only)")] = rng
        out[name] = dict(box_lo=lo.round(2).tolist(), box_hi=hi.round(2).tolist(), **res)
        print(f"  {name:26s} " + "  ".join(f"{k} {v}" for k, v in res.items()))
    return out


def main():
    z = np.load(os.path.join(HERE, "assets", "voxels.npz"))
    print("board on the cross, collision-free range per face (rear / front bodies with their contents, and shell only):")
    boards = board_faces(z, np.round(np.arange(-2.0, 2.0 + 1e-9, STEP), 3))
    if "--boards-only" in sys.argv: return
    G = {k: Grid(z[k + "_full"], z["gx"], z["gyz"], float(z["vox"])) for k in ("cross", "rear", "front")}   # parts + contents
    P = {k: g.points() for k, g in G.items()}
    near_z = lambda p: np.hypot(p[:, 0], p[:, 1]) < BEARING            # yaw axis = Z
    near_y = lambda p: np.hypot(p[:, 0], p[:, 2]) < BEARING            # pitch axis = Y
    Pr = P["rear"][~near_z(P["rear"])]
    Pf = P["front"][~near_y(P["front"])]
    # rear in base: R_z(-q) p (axis 0 0 -1); front in base: R_y(q) p

    def n_cross_rear(qy):
        return int(G["cross"].hits(Pr @ rz(-qy).T).sum())

    def n_cross_front(qp):
        return int(G["cross"].hits(Pf @ ry(qp).T).sum())

    def n_rear_front(qy, qp):
        # front points (minus both bearing zones) into the rear frame
        p = P["front"]; p = p[~near_y(p)] @ ry(qp).T
        p = p[~near_z(p)] @ rz(-qy)            # rz(-qy)^T = rz(qy)... applied as row vectors: p @ R == (R^T p^T)^T
        return int(G["rear"].hits(p).sum())

    qs = np.round(np.arange(-2.0, 2.0 + 1e-9, STEP), 3)
    res = {}
    print(f"baseline overlaps at zero: cross-rear {n_cross_rear(0)}, cross-front {n_cross_front(0)}, rear-front {n_rear_front(0, 0)} voxels")

    def limits(f):
        n = np.array([f(q) for q in qs]); free = n <= MIN_HITS
        i0 = len(qs) // 2
        assert free[i0], "collides at zero"
        hi = i0
        while hi + 1 < len(qs) and free[hi + 1]: hi += 1
        lo = i0
        while lo - 1 >= 0 and free[lo - 1]: lo -= 1
        return float(qs[lo]), float(qs[hi]), n

    ylo, yhi, _ = limits(n_cross_rear); res["yaw_vs_cross"] = [ylo, yhi]
    plo, phi, _ = limits(n_cross_front); res["pitch_vs_cross"] = [plo, phi]
    yl2, yh2, _ = limits(lambda q: n_rear_front(q, 0)); res["yaw_front_vs_rear(pitch 0)"] = [yl2, yh2]
    pl2, ph2, _ = limits(lambda q: n_rear_front(0, q)); res["pitch_front_vs_rear(yaw 0)"] = [pl2, ph2]
    for k, v in res.items(): print(f"  {k:30s} {v[0]:+.2f} .. {v[1]:+.2f} rad  ({np.degrees(v[0]):+.0f} .. {np.degrees(v[1]):+.0f} deg)")
    yaw = [max(ylo, yl2), min(yhi, yh2)]; pitch = [max(plo, pl2), min(phi, ph2)]

    # both together: front vs rear on a grid (cross pairs do not depend on the other joint)
    qa = np.round(np.arange(-1.6, 1.6 + 1e-9, 0.05), 3)
    M = np.array([[n_rear_front(a, b) for b in qa] for a in qa])
    free2 = M <= MIN_HITS
    box_ok = lambda Y, Pp: all(free2[i, j] for i, a in enumerate(qa) for j, b in enumerate(qa)
                               if Y[0] - 1e-9 <= a <= Y[1] + 1e-9 and Pp[0] - 1e-9 <= b <= Pp[1] + 1e-9)
    # largest symmetric-ish box inside the single-joint ranges that is free on the grid
    s = 1.0
    while s > 0 and not box_ok([yaw[0] * s, yaw[1] * s], [pitch[0] * s, pitch[1] * s]): s -= 0.02
    both = dict(waist_yaw=[round(yaw[0] * s, 3), round(yaw[1] * s, 3)], waist_pitch=[round(pitch[0] * s, 3), round(pitch[1] * s, 3)])
    print("  single-joint free ranges: yaw", yaw, " pitch", pitch)
    print(f"  both together: the box yaw x pitch is free when scaled by {s:.2f}: {both}")
    corners = {f"yaw {a:+.2f} pitch {b:+.2f}": n_rear_front(a, b) for a in (-0.7, 0.7) for b in (-0.7, 0.7)}
    print("  overlap voxels at the +-0.7 corners:", corners)

    # legs in one leg plane: hip axes at X = +70 (front) and -70 (rear); positive = foot moves backward
    L, RB, RR_, RH = B.leg_length(), B.FOOT_R, B.ROD_R, B.HUB_R
    def leg_segs(x0, q):
        d = np.array([-np.sin(q), -np.cos(q)])
        h = np.array([x0, 0.0])
        return [(h, h, RH), (h + d * RH, h + d * (L - RB), RR_), (h + d * L, h + d * L, RB)]

    def seg_dist(a0, a1, b0, b1):
        # distance between 2-D segments (no crossing test needed beyond the sampled check below)
        def pt_seg(p, s0, s1):
            v = s1 - s0; t = 0.0 if v @ v < 1e-12 else np.clip((p - s0) @ v / (v @ v), 0, 1); return np.linalg.norm(p - s0 - t * v)
        def cross(o, a, b): return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
        if (np.linalg.norm(a1 - a0) > 0 and np.linalg.norm(b1 - b0) > 0 and
                cross(a0, a1, b0) * cross(a0, a1, b1) < 0 and cross(b0, b1, a0) * cross(b0, b1, a1) < 0):
            return 0.0
        return min(pt_seg(a0, b0, b1), pt_seg(a1, b0, b1), pt_seg(b0, a0, a1), pt_seg(b1, a0, a1))

    def gap(qf, qr):
        return min(seg_dist(a0, a1, b0, b1) - ra - rb for a0, a1, ra in leg_segs(70.0, qf) for b0, b1, rb in leg_segs(-70.0, qr))

    lim = 2.618
    qq = np.round(np.arange(-lim, lim + 1e-9, 0.02), 3)
    T = np.array([[gap(a, b) <= 0 for b in qq] for a in qq])          # [front, rear]
    touch_any = T.any()
    # with the other leg straight down
    f_alone = [float(a) for a, row in zip(qq, T) if row[np.argmin(abs(qq))]]
    r_alone = [float(b) for b, col in zip(qq, T.T) if col[np.argmin(abs(qq))]]
    # boundary: for each front angle, the most forward rear angle that still touches
    bound = {}
    for a in np.round(np.arange(0.4, lim + 1e-9, 0.2), 2):
        i = np.argmin(abs(qq - a)); row = T[i]
        if row.any(): bound[float(a)] = float(qq[row][-1])      # rear angles <= this (more forward) touch
    print("legs (one side, hips 140 apart):")
    print("  front leg alone (rear at 0) touches at:", (min(f_alone), max(f_alone)) if f_alone else "never")
    print("  rear leg alone (front at 0) touches at:", (min(r_alone), max(r_alone)) if r_alone else "never")
    print("  touch when front leg swings back to qF and rear leg forward to qR <= value:", bound)
    # symmetric case: both swing toward each other by the same angle
    sym = [float(a) for a in qq if a > 0 and gap(a, -a) <= 0]
    print(f"  symmetric (qF = -qR): first touch at qF = {min(sym):.2f} rad ({np.degrees(min(sym)):.0f} deg)" if sym else "  symmetric: never")
    out = dict(method=__doc__.split("\n\n")[1], min_hits=MIN_HITS, bearing_mm=BEARING, board_faces=boards, single=res,
               single_free=dict(waist_yaw=yaw, waist_pitch=pitch), both_scale=s, mjcf=both,
               corners_07=corners, legs=dict(front_alone=f_alone[:1] + f_alone[-1:], rear_alone=r_alone[:1] + r_alone[-1:],
                                             boundary_front_to_rear_max=bound, symmetric_first_touch=min(sym) if sym else None))
    json.dump(out, open(os.path.join(HERE, "waist_ranges.json"), "w"), indent=1)
    print("wrote waist_ranges.json (mjcf ranges are clipped to +-0.7 by build.py)")


if __name__ == "__main__":
    main()
