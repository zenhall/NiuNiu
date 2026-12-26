"""NiuNiu model loader: model/niuniu.xml plus floor, sensors, touch sites, leg-leg collision capsules and options.

build(visual=False): training model. Visual meshes are stripped and every body gets an explicit <inertial> copied from the
full compile, so the dynamics equal the full model's while each per-env model copy stays small.
build(visual=True): the full model with meshes plus a 50 mm grid floor, for the video (same qpos layout)."""
import copy, math, os
import xml.etree.ElementTree as ET
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
REAL = os.path.normpath(os.path.join(HERE, "..", "model", "niuniu.xml"))
JOINTS = ["waist_yaw", "waist_pitch", "FL", "FR", "RL", "RR"]
LEGS = JOINTS[2:]
TS, ARM, FRIC, DAMP, KP = 0.20, 5.06e-4, 0.02, 0.031, 0.68
DT = 0.002
_XML = ET.parse(REAL).getroot()                        # the leg as model/build.py measured it from leg.stl
_HIP = next(b for b in _XML.iter("body") if b.get("name") == "FL"); _FOOT = next(g for g in _HIP.iter("geom") if g.get("name") == "FL_foot")
HIP_X, LEG_Y = (float(x) for x in _HIP.get("pos").split()[:2])      # m: hip axis ahead of the waist, leg plane beside the middle
LEG_L, FOOT_R = -float(_FOOT.get("pos").split()[2]), float(_FOOT.get("size"))      # m: hip axis to foot-ball centre, ball radius


def _load_tree():
    root = copy.deepcopy(_XML); comp = root.find("compiler")
    comp.set("meshdir", os.path.join(os.path.dirname(REAL), comp.get("meshdir")))
    return root


def _bodies(root):
    return {b.get("name"): b for b in root.iter("body")}


def _strip_floor(root):
    wb = root.find("worldbody")
    for g in list(wb.findall("geom")):
        if g.get("type") == "plane": wb.remove(g)
    for l in list(wb.findall("light")): wb.remove(l)


def _foot_info(m):
    """Foot geom position in its leg body (the ball centre) and radius, from a compiled model."""
    out = {}
    for j in LEGS:
        g = m.geom(f"{j}_foot")
        out[j] = (np.array(g.pos), float(g.size[0]))
    return out


def build(visual=False, grid=True, leg_collide=True):
    root = _load_tree()
    _strip_floor(root)
    for tag in ("option",):
        for o in root.findall(tag): root.remove(o)
    opt = ET.Element("option", timestep=str(DT), integrator="implicitfast")
    root.insert(1, opt)
    vis = root.find("visual")
    if vis is None: vis = ET.SubElement(root, "visual")
    for gl in vis.findall("global"): vis.remove(gl)
    ET.SubElement(vis, "global", offwidth="1280", offheight="720")
    q = vis.find("quality")
    if q is None: ET.SubElement(vis, "quality", shadowsize="4096")
    full = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    feet = _foot_info(full)
    bodies = _bodies(root)
    # every robot body's inertia from the full compile, so stripping visual geoms keeps the dynamics
    if not visual:
        for i in range(1, full.nbody):
            name = full.body(i).name; b = bodies[name]
            for old in b.findall("inertial"): b.remove(old)
            ine = ET.Element("inertial", pos=" ".join(map(str, full.body_ipos[i])), quat=" ".join(map(str, full.body_iquat[i])),
                             mass=str(full.body_mass[i]), diaginertia=" ".join(map(str, np.maximum(full.body_inertia[i], 1e-9))))
            b.insert(0, ine)
        for b in root.iter("body"):
            for g in list(b.findall("geom")):
                if g.get("type") == "mesh" or g.get("mesh") is not None:
                    b.remove(g)
        asset = root.find("asset")
        if asset is not None:
            for mm in list(asset.findall("mesh")): asset.remove(mm)
    # feet: contact bits so that front legs (bit 2) meet rear legs (bit 4) and both meet the floor (bit 1)
    for j in LEGS:
        b = bodies[j]; pos, r = feet[j]
        bits = ("3", "4") if j[0] == "F" else ("5", "2")
        for g in b.iter("geom"):
            if g.get("name") == f"{j}_foot":
                g.set("contype", bits[0]); g.set("conaffinity", bits[1]); g.set("condim", "3")
                g.set("solref", "0.005 1"); g.set("friction", "1.0 0.02 0.01")
        ET.SubElement(b, "site", name=f"{j}_touch", pos=" ".join(map(str, pos)), size=str(r + 0.0015), rgba="0 0 0 0")
        if leg_collide:
            top = pos * 0.12                                    # rod from just below the hub to the ball
            ET.SubElement(b, "geom", name=f"{j}_rod", type="capsule", fromto=" ".join(map(str, np.r_[top, pos * 0.93])),
                          size="0.0025", mass="0", contype=bits[0], conaffinity=bits[1], rgba=".2 .2 .2 0", group="3")
    # floor, light, sky
    wb = root.find("worldbody")
    asset = root.find("asset")
    if asset is None: asset = ET.Element("asset"); root.insert(2, asset)
    ET.SubElement(asset, "texture", name="sky_t", type="skybox", builtin="gradient", rgb1=".93 .95 .98", rgb2=".75 .8 .88", width="256", height="256")
    if grid:
        # 2d checker: one texture repeat = 2 x 2 squares, so texrepeat = plane size / 0.05 gives 50 mm squares
        ET.SubElement(asset, "texture", name="grid_t", type="2d", builtin="checker", rgb1=".88 .89 .90", rgb2=".74 .76 .79", width="256", height="256",
                      mark="edge", markrgb=".55 .57 .6")
        ET.SubElement(asset, "material", name="grid_m", texture="grid_t", texrepeat="200 200", reflectance="0")
    wb.insert(0, ET.Element("light", pos="0.3 -0.5 1.5", dir="-0.2 0.3 -1", directional="true", castshadow="true", diffuse=".7 .7 .7"))
    wb.insert(0, ET.Element("light", pos="0 0 2", dir="0 0 -1", directional="true", castshadow="false", diffuse=".35 .35 .35"))
    fl = ET.Element("geom", name="floor", type="plane", size="10 10 0.1", contype="1", conaffinity="1", condim="3", solref="0.005 1",
                    friction="1.0 0.02 0.01")
    if grid: fl.set("material", "grid_m")
    wb.insert(0, fl)
    # sensors (order is relied on by env.py)
    for s in root.findall("sensor"): root.remove(s)
    sen = ET.SubElement(root, "sensor")
    ET.SubElement(sen, "gyro", site="imu")
    for ax in ("framexaxis", "frameyaxis", "framezaxis"): ET.SubElement(sen, ax, objtype="site", objname="imu")
    for j in LEGS: ET.SubElement(sen, "touch", site=f"{j}_touch")
    for j in LEGS: ET.SubElement(sen, "framelinvel", objtype="geom", objname=f"{j}_foot")
    for j in LEGS: ET.SubElement(sen, "framepos", objtype="geom", objname=f"{j}_foot")
    for j in JOINTS: ET.SubElement(sen, "actuatorfrc", actuator=j)
    m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    return m


SENS = dict(gyro=(0, 3), rot=(3, 12), touch=(12, 16), fvel=(16, 28), fpos=(28, 40), frc=(40, 46))


def check(m):
    """The interface the training relies on (spec): names, order, axes."""
    names = [m.joint(i).name for i in range(m.njnt)]
    assert names[0] == "root" and m.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE, names
    assert names[1:] == JOINTS or set(JOINTS) <= set(names), names
    acts = [m.actuator(i).name for i in range(m.nu)]
    assert acts == JOINTS, acts
    assert m.body(m.jnt_bodyid[0]).name == "base"
    ax = {j: np.array(m.joint(j).axis) for j in JOINTS}
    assert np.allclose(ax["waist_yaw"], [0, 0, -1]) and np.allclose(ax["waist_pitch"], [0, 1, 0]), ax
    for j in LEGS: assert np.allclose(ax[j], [0, 1, 0]), (j, ax[j])
    return True


if __name__ == "__main__":
    for v in (False, True):
        m = build(visual=v); check(m)
        d = mujoco.MjData(m)
        if m.nkey: mujoco.mj_resetDataKeyframe(m, d, 0)
        mujoco.mj_forward(m, d)
        print(f"visual={v}: nbody {m.nbody} ngeom {m.ngeom} nmesh {m.nmesh} mass {m.body_subtreemass[1] * 1000:.1f} g "
              f"(" + ", ".join(f"{m.body(i).name} {m.body_mass[i] * 1000:.1f}" for i in range(1, m.nbody)) + ")")
        print("  CoM in base frame (mm):", ((d.subtree_com[1] - d.xpos[1]) * 1000).round(1), " foot z (mm):",
              [round(float(d.geom(f'{j}_foot').xpos[2]) * 1000, 1) for j in LEGS], " ranges:",
              {j: m.joint(j).range.round(2).tolist() for j in JOINTS})
