"""Blender: assemble the Actuator Lab's robot from tools/prep_lab_meshes.py output and export a Draco glTF.

One empty per robot body ("body|<name>") at the CAD rest pose, its meshes as children in the body's frame, so the
website can pose each body straight from the simulator's recorded body poses. Flat CAD parts are first reduced with a
planar dissolve (merges coplanar triangles, no change of shape), then collapsed to the part's share of the budget;
normals are smooth with sharp edges above 35 degrees, so curved shells read smooth and machined edges stay crisp.
Z stays up (the viewer turns the scene).

    blender -b --python tools/bl_export_lab.py -- out/lab_glb/index.json <out.glb>
"""
import json
import math
import os
import sys

import bmesh
import bpy
import numpy as np
from mathutils import Matrix

argv = sys.argv[sys.argv.index("--") + 1:]
IDX, OUT = argv[0], argv[1]
idx = json.load(open(IDX))
PARTS = os.path.join(os.path.dirname(IDX), "parts")
TARGET = {"frame": 330_000, "alu": 70_000, "motor": 150_000, "flange": 20_000, "hand": 70_000, "shell": 330_000}

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
col = bpy.data.collections.new("LAB")
scene.collection.children.link(col)


def mat(name, rgb, rough, metal, clearcoat=0.0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*rgb, 1.0)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    if clearcoat and "Coat Weight" in b.inputs:
        b.inputs["Coat Weight"].default_value = clearcoat
    return m


M = {   # linear colours
    "frame": mat("printed PLA", (0.024, 0.026, 0.030), 0.62, 0.0),
    "alu": mat("aluminium", (0.50, 0.52, 0.55), 0.32, 0.92),
    "motor": mat("motor", (0.030, 0.033, 0.040), 0.38, 0.55),
    "flange": mat("motor flange", (0.33, 0.35, 0.38), 0.30, 0.9),
    "hand:navy": mat("hand navy", (0.011, 0.023, 0.058), 0.45, 0.0),
    "hand:dark": mat("hand dark", (0.010, 0.010, 0.012), 0.5, 0.0),
    "hand:light": mat("hand light", (0.70, 0.67, 0.62), 0.55, 0.0),
    "hand:mid": mat("hand mid", (0.28, 0.29, 0.30), 0.5, 0.0),
    "hand:accent": mat("hand accent", (0.75, 0.12, 0.02), 0.4, 0.0),
    "hand:steel": mat("hand steel", (0.42, 0.44, 0.47), 0.3, 0.9),
    "shell:A": mat("panel A", (0.006, 0.006, 0.007), 0.16, 0.0, 0.5),
    "shell:B": mat("panel B", (0.36, 0.35, 0.34), 0.27, 1.0),
    "shell:C": mat("panel C", (1.0, 0.12, 0.02), 0.3, 0.0),
}

tot = {}
for p in idx["parts"]:
    tot[p["cat"]] = tot.get(p["cat"], 0) + p["tris_in"]

empties = {}
for b, T in idx["T_world"].items():
    e = bpy.data.objects.new("body|" + b, None)      # "|": three.js strips ":" from node names
    e.empty_display_size = 0.02
    col.objects.link(e)
    e.matrix_world = Matrix(T)
    empties[b] = e

n_out = 0
for p in idx["parts"]:
    z = np.load(os.path.join(PARTS, p["file"]))
    v, f = z["v"].astype(np.float32), z["f"].astype(np.int32)
    me = bpy.data.meshes.new(p["key"])
    me.vertices.add(len(v))
    me.vertices.foreach_set("co", v.ravel())
    me.loops.add(len(f) * 3)
    me.loops.foreach_set("vertex_index", f.ravel())
    me.polygons.add(len(f))
    me.polygons.foreach_set("loop_start", np.arange(0, len(f) * 3, 3, dtype=np.int32))
    me.polygons.foreach_set("loop_total", np.full(len(f), 3, dtype=np.int32))
    me.update()
    me.validate()
    target = max(400, int(TARGET[p["cat"]] * p["tris_in"] / max(1, tot[p["cat"]])))
    bm = bmesh.new()
    bm.from_mesh(me)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-5)
    if len(bm.faces) > 1.3 * target:       # flat CAD faces: merge coplanar triangles first (exact)
        bmesh.ops.dissolve_limit(bm, angle_limit=math.radians(0.6), verts=bm.verts, edges=bm.edges)
        bmesh.ops.triangulate(bm, faces=bm.faces)
    bm.to_mesh(me)
    bm.free()
    ob = bpy.data.objects.new(p["key"].replace(":", "|"), me)
    col.objects.link(ob)
    ob.parent = empties[p["body"]]
    ob.matrix_parent_inverse = Matrix.Identity(4)
    ob.matrix_basis = Matrix.Identity(4)
    key = p["cat"] if p["cat"] not in ("hand", "shell") else f"{p['cat']}:{p.get('tone') or 'A'}"
    me.materials.append(M.get(key, M["frame"]))
    if len(me.polygons) > 1.3 * target:
        mod = ob.modifiers.new("decimate", "DECIMATE")
        mod.ratio = target / len(me.polygons)
        mod.use_collapse_triangulate = True
        bpy.context.view_layer.objects.active = ob
        with bpy.context.temp_override(object=ob, active_object=ob, selected_objects=[ob]):
            bpy.ops.object.modifier_apply(modifier=mod.name)
    for poly in me.polygons:
        poly.use_smooth = True
    if hasattr(me, "set_sharp_from_angle"):
        me.set_sharp_from_angle(angle=math.radians(35))
    n_out += len(me.polygons)

print("LAB triangles", n_out)
os.makedirs(os.path.dirname(os.path.abspath(OUT)), exist_ok=True)
bpy.ops.export_scene.gltf(
    filepath=OUT, export_format="GLB", export_yup=False, export_apply=True, export_normals=True,
    export_materials="EXPORT", export_draco_mesh_compression_enable=True, export_draco_mesh_compression_level=6,
    export_draco_position_quantization=14, export_draco_normal_quantization=10, export_texcoords=False,
    export_animations=False, export_cameras=False, export_lights=False)
print("LAB wrote", OUT, os.path.getsize(OUT) // 1024, "KB")
