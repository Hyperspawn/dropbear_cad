r"""Pictures for the locating-pin fix (tools/pin_clear.py): the ankle-B standoff before / after (the sweep had filled
its pin holes, the X6-60's pins stood inside it) and the left hip-pitch pin the hip-yaw motor cap runs into in a squat.

    python tools/pin_views.py        -> out/review/pins_ankle_b.png, out/review/pins_hip.png
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import pyvista as pv
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402
import cad_redesign as R  # noqa: E402
from mount_boost import load_body  # noqa: E402
from review_board import font, header, save  # noqa: E402

ROOT = C.ROOT
RED = json.loads((ROOT / "out/cad/redesign.json").read_text(encoding="utf-8"))
S = {s["joint"]: s for s in RED["slots"]}


def slot_part(data, s, b, n):
    bodies = json.loads((data / "bodies.json").read_text(encoding="utf-8"))
    names, ms = load_body(data, b)
    T = np.asarray(bodies[b]["T_world"])
    w = np.asarray(ms[n].vertices) @ T[:3, :3].T + T[:3, 3]
    Rf, Of = np.asarray(s["frame"]["R"]), np.asarray(s["frame"]["O_m"])
    return pv.make_tri_mesh((w - Of) @ Rf * 1000.0, np.asarray(ms[n].faces))


def pins(s, angles, h=3.0):
    mt = C.MOTORS[s["motor"]]["mount"]
    face = s["frame"]["mount_face_z_mm"]
    return [pv.Cylinder(center=(mt["pcd"] / 2 * math.cos(math.radians(a)), mt["pcd"] / 2 * math.sin(math.radians(a)),
                                face - h / 2), direction=(0, 0, 1), radius=2.5, height=h, resolution=40) for a in angles]


def shot(items, cam, tgt, up=(0, 0, 1), size=(900, 760)):
    pl = pv.Plotter(off_screen=True, window_size=list(size), lighting="three lights")
    pl.set_background("#0d0e11", top="#1e2127")
    for m, kw in items:
        pl.add_mesh(m, **kw)
    pl.enable_depth_peeling(8)
    pl.camera_position = [tuple(cam), tuple(tgt), tuple(up)]
    pl.camera.view_angle = 28
    pl.enable_anti_aliasing("ssaa")
    im = Image.fromarray(pl.screenshot(return_img=True))
    pl.close()
    return im


def label(im, t1, t2, col=(236, 238, 242)):
    d = ImageDraw.Draw(im)
    d.text((18, 14), t1, font=font(28, True), fill=col)
    d.text((18, 52), t2, font=font(20), fill=(176, 182, 192))
    return im


def ankle():
    s = S["LL_Revolute81"]
    _hb, hp = R.housing_layout("X6-60")
    a = hp[0]
    mt = C.MOTORS["X6-60"]["mount"]
    pc = np.array([mt["pcd"] / 2 * math.cos(math.radians(a)), mt["pcd"] / 2 * math.sin(math.radians(a)),
                   s["frame"]["mount_face_z_mm"]])
    import trimesh
    from manifold3d import Manifold
    tiles = []
    n = np.array([-math.sin(math.radians(a)), math.cos(math.radians(a)), 0.0])     # cut plane through the pin axis
    off = float(n @ pc)

    def cut(m, d=0.0):
        t = R.to_trimesh(m.trim_by_plane(n.tolist(), off - d))
        return pv.make_tri_mesh(np.asarray(t.vertices), np.asarray(t.faces))
    for tag, data in (("BEFORE", ROOT / "data/robot_final2_pre_pins"), ("AFTER", ROOT / "data/robot_final2")):
        plate = slot_part(data, s, s["stator_body"], s["mount_part"]["part"])
        motor = slot_part(data, s, s["stator_body"], f"ACT_X6-60_{s['joint']}")
        box = Manifold.cube([40, 40, 40], center=True).translate(pc.tolist())
        pm = R.to_manifold(trimesh.Trimesh(plate.points, plate.faces.reshape(-1, 4)[:, 1:], process=False)) ^ box
        mm = R.to_manifold(trimesh.Trimesh(motor.points, motor.faces.reshape(-1, 4)[:, 1:], process=False)) ^ box
        pin = Manifold.cylinder(3.0, 2.5, 2.5, 48).translate([pc[0], pc[1], pc[2] - 3.0])
        items = [(cut(pm), dict(color=(0.96, 0.62, 0.22), smooth_shading=False, specular=0.2,
                                opacity=0.5 if tag == "BEFORE" else 1.0)),
                 (cut(mm), dict(color=(0.14, 0.72, 0.46), opacity=0.55)),
                 (cut(pin, 0.3), dict(color=(0.95, 0.2, 0.22)))]
        cam = pc - n * 60 + np.array([0, 0, 6])
        im = shot(items, cam, pc - np.array([0, 0, 2]))
        tiles.append(label(im, f"{tag}: cut through one locating pin",
                           "red = the X6-60's pin (5 mm, 3 mm proud) inside the plate (amber); green = the motor"
                           if tag == "BEFORE" else "the pin sits in a 5.15 mm hole, 3.5 mm deep"))
    both = Image.new("RGB", (tiles[0].width * 2 + 6, tiles[0].height), (40, 42, 48))
    both.paste(tiles[0], (0, 0))
    both.paste(tiles[1], (tiles[0].width + 6, 0))
    save(header(both, "Your note on #24: the ankle-B plate ran into the motor",
                ["You were right. Making the 10 mm standoff swept the plate along the motor axis: through-holes survive "
                 "that, blind holes do not, so both X6-60 locating pins stood inside the plate (25 mm3 each, both legs). "
                 "Both pin holes are back (tools/pin_clear.py)."]), "pins_ankle_b")


def hip():
    s = S["LL_hip_joint"]
    a = 112.52
    q = -42.0                                    # the squat's deepest hip flexion in the recordings
    sg = -1.0                                    # LL hip pitch: the driven side turns -q about the slot axis
    data = ROOT / "data/robot_final2"
    cap = slot_part(data, s, s["output_body"], "motor_yaw_cap__1__1")
    motor = slot_part(data, s, s["stator_body"], f"ACT_X8-120_{s['joint']}")
    mt = C.MOTORS["X8-120"]["mount"]
    pc = np.array([mt["pcd"] / 2 * math.cos(math.radians(a)), mt["pcd"] / 2 * math.sin(math.radians(a)),
                   s["frame"]["mount_face_z_mm"]])
    tiles = []
    for tag, ang in (("at rest (q = 0)", 0.0), (f"squat (q = {q:.0f} deg)", sg * q)):
        c2 = cap.copy()
        c2.rotate_z(ang, point=(0, 0, 0), inplace=True)
        items = [(c2, dict(color=(0.62, 0.64, 0.70), smooth_shading=True, specular=0.3)),
                 (motor.clip_surface(pv.Sphere(radius=40, center=pc), invert=True), dict(color=(0.22, 0.48, 0.96), opacity=0.25))]
        items += [(p, dict(color=(0.95, 0.2, 0.22))) for p in pins(s, [a])]
        cam = pc + np.array([pc[0], pc[1], 0]) / np.linalg.norm(pc[:2]) * 70 + np.array([0, 0, -55])
        im = shot(items, cam, pc - np.array([0, 0, 4]))
        tiles.append(label(im, f"left hip pitch, {tag}",
                           "red = the X8-120's locating pin; grey = the hip-yaw motor cap (turns with the joint)"))
    both = Image.new("RGB", (tiles[0].width * 2 + 6, tiles[0].height), (40, 42, 48))
    both.paste(tiles[0], (0, 0))
    both.paste(tiles[1], (tiles[0].width + 6, 0))
    save(header(both, "A pin the hip-yaw motor cap would hit in a squat",
                ["The left hip-pitch X8-120's pin at 112.5 deg stands where the hip-yaw motor's cap passes from q = -30 deg "
                 "(hip flexion; the squat reaches -42, the stop is -50). On the right the other pin (292.5 deg) sat inside "
                 "that cap even at rest. Each hip-pitch motor keeps one pin (in the ring) + its spigot + 10 bolts; the "
                 "other is left out. Six other pin hits were stationary parts: they got holes."]), "pins_hip")


if __name__ == "__main__":
    ankle()
    hip()
