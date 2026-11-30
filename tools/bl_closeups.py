"""Blender (background): close-ups of the re-designed motor mounts in the review scene (out/scene/
robot_final2_review.blend from tools/bl_build_base.py ... review): new motors coloured by type, re-designed printed
parts amber, re-machined aluminium gold, everything else as built. Studio light, Cycles, denoised.

    blender -b out/scene/robot_final2_review.blend --python tools/bl_closeups.py -- <views.json> <out dir>

views.json: [{"name", "target": [x, y, z], "cam": [x, y, z], "lens": mm}] (world, metres; tools/render_cad_closeups.py)
"""
import json
import math
import os
import sys

import bpy
from mathutils import Vector

argv = sys.argv[sys.argv.index("--") + 1:]
views = json.load(open(argv[0]))
out = argv[1]
os.makedirs(out, exist_ok=True)
scene = bpy.context.scene
scene.render.engine = "CYCLES"
prefs = bpy.context.preferences.addons["cycles"].preferences
for kind in ("OPTIX", "CUDA"):
    try:
        prefs.compute_device_type = kind
        prefs.get_devices()
        for d in prefs.devices:
            d.use = d.type == kind
        scene.cycles.device = "GPU"
        break
    except Exception:  # noqa: BLE001
        continue
scene.cycles.samples = 64
scene.cycles.use_denoising = True
scene.render.resolution_x, scene.render.resolution_y = 1600, 1100
scene.render.film_transparent = False
scene.view_settings.view_transform = "AgX"
scene.view_settings.look = "AgX - Medium High Contrast"
world = bpy.data.worlds.new("studio")
world.use_nodes = True
bg = world.node_tree.nodes["Background"]
bg.inputs["Color"].default_value = (0.055, 0.056, 0.06, 1)
bg.inputs["Strength"].default_value = 0.35
scene.world = world

cam_data = bpy.data.cameras.new("cam")
cam = bpy.data.objects.new("cam", cam_data)
scene.collection.objects.link(cam)
scene.camera = cam
lights = []
for name, energy, size in (("key", 38.0, 0.6), ("fill", 12.0, 0.9), ("rim", 30.0, 0.5)):
    ld = bpy.data.lights.new(name, "AREA")
    ld.energy, ld.size = energy, size
    lo = bpy.data.objects.new(name, ld)
    scene.collection.objects.link(lo)
    lights.append(lo)


def aim(ob, target):
    d = Vector(target) - ob.location
    ob.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()


for v in views:
    t, c = Vector(v["target"]), Vector(v["cam"])
    cam.location = c
    aim(cam, t)
    cam_data.lens = v.get("lens", 50)
    cam_data.clip_start = 0.01
    d = (t - c).normalized()
    side = d.cross(Vector((0, 0, 1))).normalized()
    up = side.cross(d).normalized()
    dist = (t - c).length
    lights[0].location = c + side * dist * 0.8 + up * dist * 0.9
    lights[1].location = c - side * dist * 1.0 + up * dist * 0.2
    lights[2].location = t - d * dist * 0.9 + up * dist * 0.8
    for lo in lights:
        aim(lo, t)
    scene.render.filepath = os.path.join(out, v["name"] + ".png")
    bpy.ops.render.render(write_still=True)
    print("CLOSEUP", v["name"], flush=True)
