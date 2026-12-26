"""Renders of the assembled NiuNiu model. From the repo root:
    .venv/bin/python model/render.py
Writes model/renders/stand.png (six views), inside.png (shells see-through: servos, board, battery),
waist_limits.png (waist at its range limits)."""
import os
import numpy as np
import mujoco
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "renders")
W, H = 800, 600


def model():
    spec = mujoco.MjSpec.from_file(os.path.join(HERE, "niuniu.xml"))
    t = spec.add_texture(); t.name = "grid"; t.type = mujoco.mjtTexture.mjTEXTURE_2D; t.builtin = mujoco.mjtBuiltin.mjBUILTIN_CHECKER
    t.rgb1 = [.88, .89, .9]; t.rgb2 = [.76, .78, .8]; t.width = t.height = 256
    mt = spec.add_material(); mt.name = "grid"; mt.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "grid"; mt.texrepeat = [40, 40]
    g = spec.worldbody.add_geom(); g.name = "floor"; g.type = mujoco.mjtGeom.mjGEOM_PLANE; g.size = [1, 1, .1]; g.material = "grid"
    sk = spec.add_texture(); sk.type = mujoco.mjtTexture.mjTEXTURE_SKYBOX; sk.builtin = mujoco.mjtBuiltin.mjBUILTIN_FLAT
    sk.rgb1 = sk.rgb2 = [1, 1, 1]; sk.width = sk.height = 8
    m = spec.compile()
    m.vis.global_.offwidth, m.vis.global_.offheight = W, H
    m.vis.headlight.ambient[:] = [.45, .45, .45]; m.vis.headlight.diffuse[:] = [.6, .6, .6]
    return m


def shot(m, d, r, az, el, dist=0.42, look=(0, 0, 0.09), label="", opt=None):
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.azimuth, cam.elevation, cam.distance = az, el, dist; cam.lookat[:] = look
    r.update_scene(d, cam, scene_option=opt)
    im = Image.fromarray(r.render()); ImageDraw.Draw(im).text((10, 10), label, fill=(0, 0, 0)); return im


def grid(ims, cols, path):
    rows = (len(ims) + cols - 1) // cols
    G = Image.new("RGB", (cols * W, rows * H), "white")
    for i, im in enumerate(ims): G.paste(im, ((i % cols) * W, (i // cols) * H))
    G.save(path); print("wrote", path)


def main():
    os.makedirs(OUT, exist_ok=True)
    m = model(); d = mujoco.MjData(m); r = mujoco.Renderer(m, H, W)
    opt = mujoco.MjvOption(); opt.geomgroup[:] = [1, 0, 1, 0, 0, 0]
    k = m.key("stand").id
    mujoco.mj_resetDataKeyframe(m, d, k); mujoco.mj_forward(m, d)
    views = [("iso front-left", 140, -20), ("iso rear-right", -40, -20), ("left side (+Y)", -90, 0),
             ("front (+X)", 180, 0), ("rear (-X)", 0, 0), ("top", 90, -89)]
    grid([shot(m, d, r, az, el, label=n, opt=opt) for n, az, el in views], 3, os.path.join(OUT, "stand.png"))

    # see-through shells
    alpha = {}
    for n in ("rear_mesh", "front_mesh", "base_mesh"):
        g = m.geom(n).id; alpha[g] = m.geom_rgba[g].copy(); m.geom_matid[g] = -1; m.geom_rgba[g] = [.8, .8, .8, .25]
    ims = [shot(m, d, r, az, el, dist=0.3, look=(0, 0, m.key("stand").qpos[2]), label="see-through: " + n, opt=opt)
           for n, az, el in [("iso", 140, -25), ("left side", -90, 0), ("top", 90, -89), ("front", 180, 0), ("bottom", 90, 89), ("iso below", -40, 25)]]
    grid(ims, 3, os.path.join(OUT, "inside.png"))
    for g in alpha: m.geom_rgba[g] = alpha[g]
    m.geom_matid[m.geom("rear_mesh").id] = m.material("rear").id; m.geom_matid[m.geom("front_mesh").id] = m.material("front").id
    m.geom_matid[m.geom("base_mesh").id] = m.material("cross").id

    ims = []
    for j, view in (("waist_yaw", ("top", 90, -89)), ("waist_pitch", ("left side", -90, 0))):
        lo, hi = m.jnt_range[m.joint(j).id]
        for q in (lo, hi):
            mujoco.mj_resetDataKeyframe(m, d, k); d.qpos[2] = 0.2; d.qpos[m.joint(j).qposadr[0]] = q; mujoco.mj_forward(m, d)
            ims.append(shot(m, d, r, view[1], view[2], dist=0.36, look=(0, 0, 0.2), label=f"{j} = {q:+.3f} rad ({np.degrees(q):+.1f} deg), {view[0]}", opt=opt))
    for qy, qp in ((m.jnt_range[m.joint("waist_yaw").id][1], m.jnt_range[m.joint("waist_pitch").id][1]),
                   (m.jnt_range[m.joint("waist_yaw").id][0], m.jnt_range[m.joint("waist_pitch").id][0])):
        mujoco.mj_resetDataKeyframe(m, d, k); d.qpos[2] = 0.2
        d.qpos[m.joint("waist_yaw").qposadr[0]] = qy; d.qpos[m.joint("waist_pitch").qposadr[0]] = qp; mujoco.mj_forward(m, d)
        ims.append(shot(m, d, r, 140, -20, dist=0.36, look=(0, 0, 0.2), label=f"yaw {qy:+.3f}, pitch {qp:+.3f} rad, iso", opt=opt))
    grid(ims, 3, os.path.join(OUT, "waist_limits.png"))


if __name__ == "__main__":
    main()
