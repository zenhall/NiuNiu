"""Check model/niuniu.xml against the interface in model/README.md. From the repo root:
    .venv/bin/python model/check.py
Asserts names, order, axes and signs (by moving each joint and looking where the feet / bodies go), prints the mass table,
total mass, centre of mass in R, the front/rear foot load share, and runs a 2 s stand on a floor with the servos holding zero."""
import json, os
import numpy as np
import mujoco

import build as B

HERE = os.path.dirname(os.path.abspath(__file__))
LEG, FOOT_R, HIP_X, LEG_Y = (x * 1e-3 for x in (B.leg_length(), B.FOOT_R, B.HIP_X, B.LEG_Y))      # m
XML = os.path.join(HERE, "niuniu.xml")
JOINTS = ["waist_yaw", "waist_pitch", "FL", "FR", "RL", "RR"]
FEET = ["FL", "FR", "RL", "RR"]


def with_floor(path=XML):
    spec = mujoco.MjSpec.from_file(path)
    g = spec.worldbody.add_geom(); g.name = "floor"; g.type = mujoco.mjtGeom.mjGEOM_PLANE; g.size = [1, 1, 0.1]
    g.contype = 1; g.conaffinity = 1
    return spec.compile()


def main():
    m = mujoco.MjModel.from_xml_path(XML); d = mujoco.MjData(m)
    ok = True

    def need(c, msg):
        nonlocal ok
        print(("  ok   " if c else "  FAIL ") + msg); ok &= bool(c)

    print("interface")
    for b in ["base", "rear", "front"] + FEET: need(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, b) >= 0, f"body {b}")
    need(m.joint("root").type == mujoco.mjtJoint.mjJNT_FREE and m.body(m.jnt_bodyid[m.joint("root").id]).name == "base", "free joint root on base")
    need([m.actuator(i).name for i in range(m.nu)] == JOINTS, f"actuator order {JOINTS}")
    need(all(m.joint(m.actuator_trnid[i, 0]).name == JOINTS[i] for i in range(m.nu)), "actuator i drives joint of the same name")
    need(np.allclose(m.actuator_ctrlrange, m.jnt_range[m.actuator_trnid[:, 0]]), "ctrlrange == joint range")
    parent = dict(waist_yaw="rear", waist_pitch="front", FL="FL", FR="FR", RL="RL", RR="RR")
    for j in JOINTS: need(m.body(m.jnt_bodyid[m.joint(j).id]).name == parent[j], f"joint {j} on body {parent[j]}")
    for f, p in zip(FEET, ["front", "front", "rear", "rear"]): need(m.body(m.body_parentid[m.body(f).id]).name == p, f"{f} hangs on {p}")
    for f in FEET:
        need(m.geom(f + "_foot").type == mujoco.mjtGeom.mjGEOM_SPHERE and abs(m.geom(f + "_foot").size[0] - FOOT_R) < 1e-9, f"{f}_foot sphere r {FOOT_R * 1e3:g} mm")
        need(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, f + "_foot") >= 0, f"site {f}_foot")
    need(m.body(int(m.site("imu").bodyid[0])).name == "base", "site imu on base (board on the cross)")
    need(np.allclose(m.site_quat[m.site("imu").id], [1, 0, 0, 0]), "site imu axes = robot frame (+X fwd, +Y left, +Z up)")
    need(m.body(int(m.geom("board").bodyid[0])).name == "base", "board geom on base")
    print("  qpos order (tree order, index by name):", [m.joint(i).name for i in range(m.njnt)])
    print("  ranges:", {j: np.round(m.jnt_range[m.joint(j).id], 3).tolist() for j in JOINTS})
    need(all(m.geom_contype[i] == 0 and m.geom_conaffinity[i] == 0 for i in range(m.ngeom) if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH), "meshes visual only")
    need(all(m.geom_conaffinity[i] == 0 for i in range(m.ngeom)), "robot geoms conaffinity 0 (no self-collision)")
    need(np.allclose(m.actuator_gainprm[:, 0], 0.68) and np.allclose(m.actuator_forcerange, [-0.2, 0.2]), "servo kp 0.68, force +-0.2")
    jd = [m.joint(j).dofadr[0] for j in JOINTS]
    need(np.allclose(m.dof_armature[jd], 5.06e-4) and np.allclose(m.dof_frictionloss[jd], 0.02) and np.allclose(m.dof_damping[jd], 0.031), "armature / friction / damping")
    need(m.opt.timestep == 0.002 and m.opt.integrator == mujoco.mjtIntegrator.mjINT_IMPLICITFAST, "dt 0.002 implicitfast")

    print("geometry and signs (at the stand keyframe)")
    k = m.key("stand").id
    mujoco.mj_resetDataKeyframe(m, d, k); mujoco.mj_forward(m, d)
    need(abs(d.xpos[m.body("base").id][2] - LEG - FOOT_R) < 1e-9, f"base at Z {LEG + FOOT_R:.4g}")
    for f, p in zip(FEET, [(HIP_X, LEG_Y), (HIP_X, -LEG_Y), (-HIP_X, LEG_Y), (-HIP_X, -LEG_Y)]):
        need(np.allclose(d.site(f + "_foot").xpos, [p[0], p[1], FOOT_R], atol=1e-6), f"{f} foot at ({p[0]:g}, {p[1]:g}), ball on the floor")
        need(np.allclose(d.xpos[m.body(f).id], [p[0], p[1], LEG + FOOT_R], atol=1e-6), f"{f} hip axis at X {p[0]:g} Z 0 (R)")

    def moved(j, q, what):
        mujoco.mj_resetDataKeyframe(m, d, k); mujoco.mj_forward(m, d); a = what().copy()
        d.qpos[m.joint(j).qposadr[0]] = q; mujoco.mj_forward(m, d); return what() - a

    for f in FEET:
        dx = moved(f, 0.3, lambda: d.site(f + "_foot").xpos)
        need(dx[0] < -0.02 and abs(dx[1]) < 1e-9, f"{f} +0.3: foot moves backward ({dx[0] * 1e3:.1f} mm)")
    # waist yaw +: the FRONT turned to the left relative to the rear: the front's +X, seen in the rear frame, gains +Y
    def front_x_in_rear():
        Rr = d.xmat[m.body("rear").id].reshape(3, 3); Rf = d.xmat[m.body("front").id].reshape(3, 3); return Rr.T @ Rf[:, 0]
    dx = moved("waist_yaw", 0.3, front_x_in_rear)
    need(dx[1] > 0.25, f"waist_yaw +0.3: front heading turns left in the rear frame (dY {dx[1]:.3f})")
    dx = moved("waist_pitch", 0.3, lambda: d.xpos[m.body("FL").id])
    need(dx[2] < -0.01, f"waist_pitch +0.3: nose down (FL hip dZ {dx[2] * 1e3:.1f} mm)")
    need(np.allclose(m.jnt_axis[m.joint("waist_yaw").id], [0, 0, -1]) and np.allclose(m.jnt_axis[m.joint("waist_pitch").id], [0, 1, 0]), "waist axes 0 0 -1 / 0 1 0")
    need(all(np.allclose(m.jnt_axis[m.joint(j).id], [0, 1, 0]) for j in FEET), "hip axes 0 1 0")

    print("mass table (g)")
    mt = json.load(open(os.path.join(HERE, "mass_table.json")))
    for b in ["base", "rear", "front"]:
        print(f"  {b:6s} {1e3 * m.body_mass[m.body(b).id]:6.1f}   " + ", ".join(f"{n} {v}" for n, v in mt[b]["parts"].items()))
    for f in FEET: print(f"  {f:6s} {1e3 * m.body_mass[m.body(f).id]:6.1f}   leg with foot")
    tot = m.body_subtreemass[m.body("base").id]
    mujoco.mj_resetDataKeyframe(m, d, k); mujoco.mj_forward(m, d)
    com = d.subtree_com[m.body("base").id] - d.xpos[m.body("base").id]
    print(f"  total {tot * 1e3:.1f} g;  CoM in R (mm): X {com[0] * 1e3:+.1f}  Y {com[1] * 1e3:+.1f}  Z {com[2] * 1e3:+.1f}")
    need(190 < tot * 1e3 < 250, "total mass about 220 g")
    share_front = (com[0] + HIP_X) / (2 * HIP_X)
    print(f"  static load share (lever rule): front feet {100 * share_front:.0f} %, rear feet {100 * (1 - share_front):.0f} %")

    print("2 s stand on a floor, servos holding zero")
    mf = with_floor(); df = mujoco.MjData(mf)
    mujoco.mj_resetDataKeyframe(mf, df, mf.key("stand").id); df.ctrl[:] = 0
    b = mf.body("base").id; p0 = df.qpos[:3].copy()
    fz = {f: [] for f in FEET}
    while df.time < 2.0:
        mujoco.mj_step(mf, df)
        if df.time > 1.5:
            for f in FEET:
                g = mf.geom(f + "_foot").id; s = 0.0
                for i in range(df.ncon):
                    c = df.contact[i]
                    if g in (c.geom1, c.geom2):
                        fr = np.zeros(6); mujoco.mj_contactForce(mf, df, i, fr); s += fr[0]
                fz[f].append(s)
    drift = df.qpos[:3] - p0
    up = df.xmat[b].reshape(3, 3)[:, 2]
    tilt = np.degrees(np.arccos(np.clip(up[2], -1, 1)))
    F = {f: np.mean(v) for f, v in fz.items()}; W = sum(F.values())
    print(f"  base drift X {drift[0] * 1e3:+.2f} Y {drift[1] * 1e3:+.2f} Z {drift[2] * 1e3:+.2f} mm, tilt {tilt:.2f} deg, |v| {np.linalg.norm(df.qvel[:3]) * 1e3:.2f} mm/s")
    print("  foot loads (last 0.5 s, % of weight): " + ", ".join(f"{f} {100 * F[f] / W:.0f}" for f in FEET) +
          f";  front {100 * (F['FL'] + F['FR']) / W:.0f} %, rear {100 * (F['RL'] + F['RR']) / W:.0f} %;  sum {W / (tot * 9.81):.3f} x weight")
    print("  joint angles (deg):", {j: round(float(np.degrees(df.qpos[mf.joint(j).qposadr[0]])), 2) for j in JOINTS})
    need(all(F[f] > 0.1 * W for f in FEET), "rests on all four feet")
    need(np.linalg.norm(drift[:2]) < 0.002 and abs(drift[2]) < 0.003 and tilt < 3, "no drift (< 2 mm, < 3 deg)")
    other = [i for i in range(df.ncon) if not any(mf.geom(g).name.endswith("_foot") for g in (df.contact[i].geom1, df.contact[i].geom2))]
    need(not other, "only the feet touch the floor")
    print("ALL OK" if ok else "SOME CHECKS FAILED")
    return ok


if __name__ == "__main__":
    raise SystemExit(0 if main() else 1)
