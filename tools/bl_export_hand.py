"""Blender (background, read-only on the source file): take the two hands out of the rigged robot.

usage: blender -b "<rigged>.blend" --python tools/bl_export_hand.py -- <out_dir>

The hands in the rigged file hang on their own armature (Hand_Rig) that follows the arm's wrist bone through a
constraint, so their rest pose is not where they sit on the arm.  This reads them posed, with the fingers put back to
their open rest shape, and carries them into the arm's rest pose through the wrist bone:
    x_rest = wrist_rest @ inverse(wrist_posed) @ x_posed
Writes hand_A.npz (the hand on the +X side of the rig) and hand_B.npz (-X side): verts (rig rest frame, metres),
faces, part_id, parts.  Nothing is saved back to the source file.
"""
import bpy, sys, os, json
import numpy as np
from mathutils import Matrix

out_dir = sys.argv[sys.argv.index("--") + 1]
os.makedirs(out_dir, exist_ok=True)
arms = bpy.data.objects["Arms_Rig"]
hand = bpy.data.objects["Hand_Rig"]
sc = bpy.context.scene
sc.frame_set(sc.frame_start)
# open hand: drop the finger animation, clear the finger pose (the constraints that tie the hand to the arm stay)
if hand.animation_data:
    hand.animation_data.action = None
for pb in hand.pose.bones:
    pb.location = (0, 0, 0)
    pb.rotation_quaternion = (1, 0, 0, 0)
    pb.rotation_euler = (0, 0, 0)
    pb.scale = (1, 1, 1)
bpy.context.view_layer.update()
deps = bpy.context.evaluated_depsgraph_get()


def color_of(o):
    for s in o.material_slots:
        m = s.material
        if m is None:
            continue
        if m.use_nodes and m.node_tree:
            for n in m.node_tree.nodes:
                if n.type == 'BSDF_PRINCIPLED':
                    c = n.inputs["Base Color"].default_value
                    return (c[0], c[1], c[2]), m.name
        c = m.diffuse_color
        return (c[0], c[1], c[2]), m.name
    return (0.5, 0.5, 0.5), ""


def tone(c, name):
    """Class of a hand material, mostly from its name (the CAD export names materials 'Opaque(r,g,b)')."""
    import re
    n = name.lower()
    m = re.search(r"\((\d+),\s*(\d+),\s*(\d+)\)", name)
    if m:
        c = tuple(int(x) / 255.0 for x in m.groups())
    elif "blue" in n:
        return "navy"
    elif "yellow" in n:
        return "accent"
    elif "chrome" in n or "silver" in n or "steel" in n or "metal" in n:
        return "steel"
    r, g, b = c
    lum = 0.2126 * r + 0.7152 * g + 0.0722 * b
    if max(r, g, b) - min(r, g, b) > 0.35:
        return "accent"
    if lum < 0.3:
        return "dark"
    if lum > 0.6:
        return "light"
    return "mid"


def wrist_world(name):
    pb = arms.pose.bones[name]
    posed = np.array(arms.matrix_world @ pb.matrix, dtype=np.float64)
    rest = np.array(arms.matrix_world @ pb.bone.matrix_local, dtype=np.float64)
    return posed, rest


WR = {"A": wrist_world("Arm_Bone7.R"), "B": wrist_world("Arm_Bone7.L")}
assert WR["A"][1][0, 3] > 0 > WR["B"][1][0, 3], "side A is the +X arm of the rig"

sides = {"A": dict(V=[], F=[], P=[], n=0, names=[]), "B": dict(V=[], F=[], P=[], n=0, names=[])}
parts = {}
for o in sc.objects:
    if o.type != 'MESH' or o.parent != hand or o.hide_render:
        continue
    ev = o.evaluated_get(deps)
    me = ev.to_mesh()
    me.calc_loop_triangles()
    nv, nt = len(me.vertices), len(me.loop_triangles)
    if nv == 0 or nt == 0:
        ev.to_mesh_clear()
        continue
    co = np.empty(nv * 3, np.float32)
    me.vertices.foreach_get("co", co)
    tri = np.empty(nt * 3, np.int32)
    me.loop_triangles.foreach_get("vertices", tri)
    M = np.array(ev.matrix_world, dtype=np.float64)
    ev.to_mesh_clear()
    w = co.reshape(-1, 3).astype(np.float64) @ M[:3, :3].T + M[:3, 3]
    if np.abs(w).max() > 5:
        continue
    c0 = w.mean(0)
    # which arm it hangs on: the nearer wrist, measured along the wrist bone so the long fingers do not confuse it
    side = min(WR, key=lambda k: np.linalg.norm((c0 - WR[k][0][:3, 3]) - WR[k][0][:3, 1] * ((c0 - WR[k][0][:3, 3]) @ WR[k][0][:3, 1])))
    posed, rest = WR[side]
    K = rest @ np.linalg.inv(posed)
    w = w @ K[:3, :3].T + K[:3, 3]
    zone = "finger" if any("Finger" in c.name for c in o.users_collection) or (o.parent_bone and not o.parent_bone.startswith("Arm_Bone")) else "palm"
    c, mname = color_of(o)
    pn = "aero_%s_%s" % (zone, tone(c, mname))
    pid = parts.setdefault(pn, len(parts))
    s = sides[side]
    s["V"].append(w.astype(np.float32)); s["F"].append(tri.reshape(-1, 3) + s["n"]); s["P"].append(np.full(nt, pid, np.int16))
    s["n"] += nv
    s["names"].append((o.name, o.parent_bone, pn, mname, [round(x, 3) for x in c]))
names = [k for k, _ in sorted(parts.items(), key=lambda kv: kv[1])]
info = {}
for side, s in sides.items():
    V = np.concatenate(s["V"]); F = np.concatenate(s["F"]); P = np.concatenate(s["P"])
    np.savez_compressed(os.path.join(out_dir, f"hand_{side}.npz"), verts=V, faces=F.astype(np.int32), part_id=P, parts=np.array(names))
    info[side] = dict(objects=len(s["names"]), verts=int(len(V)), faces=int(len(F)), lo=V.min(0).tolist(), hi=V.max(0).tolist(), list=s["names"])
    print("HAND", side, len(s["names"]), "objects", len(V), "verts", len(F), "faces", np.round(V.min(0), 3), np.round(V.max(0), 3))
json.dump(info, open(os.path.join(out_dir, "hand_export.json"), "w"), indent=0)
print("PARTS", names)
