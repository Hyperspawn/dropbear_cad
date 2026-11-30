"""Re-design the robot's motor mounts around the final actuators, as solids, and write the new CAD robot.

For every motor slot whose motor changes (dropbear-wbc docs/ACTUATORS.md section 1, with the 2026-11-29 CAD revision:
the elbow is an X8-120, because an X10-200 runs into the twist motor and a steel bearing, and the shoulder-pitch
X10-200 sits 14 mm further out, with the arm, to clear the neck steppers). Everything is done with exact solids
(manifold3d) in each slot's motor frame (mm; z along the motor axis from the old output face toward the motor's back):

1. the CAD motor parts come out; the new motor goes in as the drawing's solid (turned profile, output flange with its
   tapped holes and dowels, housing-face tapped holes and locating pins, bore). Its output flange is its own part on
   the driven body, so it turns with the joint. The output face stays where the old one was (no link moves), except
   the shoulder pitch, whose whole arm moves out with the motor;
2. CLEARANCE: every part that is not bolted to the new motor and runs into it loses the motor's volume plus 0.8 mm
   (printed parts: cut; aluminium / steel / motor parts: reported, never cut);
3. MOUNT: the stator-side bracket gets a mount ring on the new motor's mounting face, with its bolt circle
   (clearance holes, counterbores, locating-pin holes), fused into the bracket that held the old motor. Where the old
   bracket held the motor from its back, the ring reaches it through a 3 mm sleeve around the housing. The ring is
   then cut by the volume the driven parts sweep over their joint range plus 1 mm, so nothing that turns can touch it;
4. OUTPUT: the driven part bolted to the old output flange gets a 5 mm hub pad over the new flange (fills the old
   holes) with the new bolt circle, dowel holes and bolt-head pockets. Aluminium driven parts only get the new holes
   and are flagged for re-machining.

Writes data/robot_final2 (bodies.json, joints.json, mesh/, mesh_hi/: the generator's robot format), out/cad/parts/
<slot>/*.stl (every new or changed part, mm, ready for a slicer), out/cad/redesign.json (what changed, per part, with
volumes, bolt patterns and every check) and out/cad/REDESIGN.md.

    python tools/cad_redesign.py
"""
from __future__ import annotations

import json
import math
import os
import re
import shutil
import sys
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import CrossSection, Manifold, Mesh, OpType

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402

FRAMES = C.FRAMES_JSON
SRC = C.ROOT / "data/robot"
DST = C.ROOT / os.environ.get("CAD_OUT_DATA", "data/robot_final2")   # CAD_OUT_DATA: write elsewhere
OUT = C.ROOT / "out/cad"

# joint suffix -> (final motor, mount face). The motor's output face goes where the driven part's mating face is
# (measured: the plane where it touched the old motor), so no link moves; the shoulder pitch is the exception (below).
FINAL = {
    "leg_pitch": ("X8-120", "front"),          # hip roll
    "leg_roll": ("X8-120", "front"),           # hip yaw
    "hip_joint": ("X8-120", "front"),          # hip pitch
    "knee_actuator_joint": ("X10-200", "front"),
    "Revolute67": ("X6-60", "front"),          # ankle A
    "Revolute81": ("X6-60", "front"),          # ankle B
    "yaw": ("X10-200", "rear"),                # shoulder pitch: bolted by its back face; the arm moves out with it
    "pitch": ("X8-120", "front"),              # shoulder roll
    "elbow_joint": ("X8-120", "front"),        # elbow (an X10-200 does not fit the upper arm)
}
# the bracket that holds each new motor (the designer's pick, from out/cad/inventory.json and the section views):
# the stator-side part nearest the new mounting face among these
MOUNT = {
    "leg_pitch": r"^butt_center_rear_bracket",
    "leg_roll": r"^hip_roll_al_bracket",                       # aluminium plates: re-machined, no printed ring
    "hip_joint": r"^hip_motor_bracket_v5",
    "knee_actuator_joint": r"^hip_motor_bracket_v5",
    "Revolute67": r"^motor_calf_exal_mount",
    "Revolute81": r"^motor_calf_exal_mount",
    "yaw": r"^(right_shoulder_motor_adapter|rear_right_shoulder)",
    "pitch": r"^shoulder_motor_bicep_rotor_bracket",            # held the X8 Pro from its back: sleeve forward
    "elbow_joint": r"^(bicep_rotational_cuff_second_motor_bracket|elbow_hangar1)",
}
MOVE_WITH_MOTOR = ("yaw",)
# driven parts that become machined aluminium (tools/fea_parts.py: printed PLA breaks under the X6-60's torque):
# the X6-60 flange bolts straight to the crank's hub face, no printed pad
# (material, keep the hub pad): the ankle cranks bend too far in PLA; the hip-pitch hub carries the whole leg and its
# bolt holes bear too hard in PLA (tools/fea_parts.py), so it is made in aluminium in the same shape
MACHINED_OUTPUT = {"Revolute67": ("7075-T6", False), "Revolute81": ("7075-T6", False), "hip_joint": ("7075-T6", True),
                   "leg_pitch": ("7075-T6", True)}
# motors seated deeper into their (machined) driven part, mm toward it: the X6-60 is 16 mm longer than the X8 Pro and
# its back edge met the 290 mm ankle tie rod by up to 1.2 mm in the recorded motions (tools/cad_sweep.py); a 2.2 mm
# spot-face in the crank's hub for the flange spigot clears it, leaving 0.8 mm between housing and crank
SEAT_DEEPER: dict = {}
# (tried 2.2 mm for the ankles: the real X6-60 model met the rod MORE -- the rod sweeps across the back's hollow from
# the side -- so the ankle motors sit on the crank's face; their back edge still brushes the 290 mm rod by about 1 mm
# in big ankle moves: see docs/CAD_FINAL_HARDWARE.md)   # these slots move the whole driven side so the motor's back clears the neck steppers
KEEP = ("roll", "wrist_roll")                      # upper-arm twist and wrist keep their X8 Pros
PEAK = {"X8-120": 120.0, "X10-200": 170.0, "X6-60": 60.0}   # datasheet peak torque [N m]
CLR = 0.8          # radial / axial clearance from a motor to anything not bolted to it [mm]
SWEEP_CLR = 1.0    # clearance from a mount ring to the parts the joint turns [mm]
PAD_T = 5.0        # output hub pad thickness [mm]
RING_T = 10.0      # mount ring maximum thickness [mm]
SLEEVE_T = 3.0     # sleeve wall [mm]
REAR = {  # X10-200 back face: 4 pairs of M4 on PCD 115.6 (drawing: 4X2-M4 depth 6); pair spacing assumed 15 deg
    "X10-200": dict(pcd=115.6, angles=[a + d for a in (45.0, 135.0, 225.0, 315.0) for d in (-7.5, 7.5)], bolt="M4")}


def suffix_of(joint: str) -> str:
    return next(k for k in sorted(list(FINAL) + list(KEEP), key=len, reverse=True) if joint.endswith("_" + k))


# ------------------------------------------------------------------ mesh <-> manifold, frames
VOXELIZED: list = []


def to_manifold(tm: trimesh.Trimesh) -> Manifold | None:
    """Exact solid of a part, repairing small defects; None if it is not a closed solid."""
    for attempt in range(3):
        if attempt == 1:
            tm = tm.copy()
            tm.merge_vertices(digits_vertex=5)
            trimesh.repair.fill_holes(tm)
            trimesh.repair.fix_normals(tm)
        if attempt == 2:  # voxel remesh at 0.35 mm: closes anything, keeps the shape to the voxel size
            VOXELIZED.append(len(tm.faces))
            vox = tm.voxelized(0.35).fill()
            tm = vox.marching_cubes
            tm.apply_transform(vox.transform)
        m = Manifold(Mesh(vert_properties=np.asarray(tm.vertices, np.float32),
                          tri_verts=np.asarray(tm.faces, np.uint32)))
        if m.status().name == "NoError" and not m.is_empty() and m.volume() > 0:
            return m
    return None


def to_trimesh(m: Manifold) -> trimesh.Trimesh:
    me = m.to_mesh()
    return trimesh.Trimesh(np.asarray(me.vert_properties[:, :3], np.float64), np.asarray(me.tri_verts), process=False)


class SlotFrame:
    """World (m) <-> slot frame (mm): origin on the old output face, z toward the motor's back."""

    def __init__(self, anchor, axis, out_face_s, back):
        u, w, a = C.frame(anchor, axis)
        ez = back * a
        ex = u
        ey = np.cross(ez, ex)
        self.R = np.stack([ex, ey, ez], axis=1)
        self.O = np.asarray(anchor) + np.asarray(a) * out_face_s
        self.ez = ez

    def to_slot(self, p):
        return (np.asarray(p) - self.O) @ self.R * 1000.0

    def to_world(self, q):
        return np.asarray(q) / 1000.0 @ self.R.T + self.O

    def mesh_to_slot(self, tm):
        return trimesh.Trimesh(self.to_slot(tm.vertices), tm.faces, process=False)

    def mesh_to_world(self, tm):
        return trimesh.Trimesh(self.to_world(tm.vertices), tm.faces, process=False)


# ------------------------------------------------------------------ the motors, as solids (slot frame, mm)
def ring_holes(pcd, angles, d, z0, z1, seg=24):
    hs = [Manifold.cylinder(z1 - z0, d / 2, d / 2, seg).translate(
        [pcd / 2 * math.cos(math.radians(a)), pcd / 2 * math.sin(math.radians(a)), z0]) for a in angles]
    return Manifold.batch_boolean(hs, OpType.Add) if hs else Manifold()


VENDOR = C.ROOT / "data/vendor/myactuator"     # the official 3D models (tools/vendor_motors.py)
_VCACHE: dict = {}


def vendor(model):
    """The motor's official model: housing and rotor meshes (motor frame, mm, z from the output face), its section
    (largest radius per 0.5 mm along z) and its hole layout."""
    if model not in _VCACHE:
        z = np.load(VENDOR / f"{model}.npz")
        names = [str(x) for x in z["names"]]
        tags = [str(x) for x in z["tags"]]
        parts = {"housing": [], "rotor": []}
        body = []      # the turned body only: no locating pins (they get their own holes), no screws
        for i, t in enumerate(tags):
            m = trimesh.Trimesh(z[f"v{i}"].astype(np.float64), z[f"f{i}"], process=False)
            parts[t].append(m)
            if not any(k in names[i] for k in ("110_Default", "JBAU", "M1.", "M2X", "M2.5", "M3X", "M4X", "M5X", "GB_")):
                body.append(m)
        info = json.loads((VENDOR / "vendor_motors.json").read_text(encoding="utf-8"))[model]
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        from vendor_motors import section_holes
        solids = [(names[i], z[f"v{i}"].astype(np.float64), z[f"f{i}"]) for i in range(len(names))]
        L = info["length_mm"]
        rear = section_holes(solids, L - 0.4, REAR[model]["pcd"]) if model in REAR else []
        _VCACHE[model] = dict(body=trimesh.util.concatenate(body), housing=trimesh.util.concatenate(parts["housing"]),
                              rotor=trimesh.util.concatenate(parts["rotor"]) if parts["rotor"] else None,
                              section=np.asarray(info["section_r_mm"]), step=info["section_step_mm"], length=L,
                              layout=info["layout"], rear=[(round(h[0], 2), round(h[2], 2)) for h in rear])
    return _VCACHE[model]


def split_by_size(holes):
    """(bolts, others): the largest group of equal-size holes is the bolts."""
    if not holes:
        return [], []
    groups = {}
    for h in holes:
        groups.setdefault(round(h["d"] * 5) / 5, []).append(h)
    key = max(groups, key=lambda k: len(groups[k]))
    return [h["deg"] for h in groups[key]], [h["deg"] for k, g in groups.items() if k != key for h in g]


def housing_layout(model):
    """Angles of the housing-face bolt holes and locating pins, read off the official model."""
    lay = vendor(model)["layout"]
    return [h["deg"] for h in lay["mount"].get("bolts", [])], list(lay["pins"])


def flange_layout(model):
    """Angles of the output-flange bolt holes and dowel holes, read off the official model."""
    lay = vendor(model)["layout"]["flange"]
    return split_by_size(lay.get("bolts", []) + lay.get("other", []))


def vendor_section(model, st=0.25):
    """Largest radius of the official model per 0.25 mm along its axis, from dense surface samples (a point on a
    face at z = k belongs to the slice behind it, so a mounting face starts its slice exactly)."""
    v = vendor(model)
    if "sec025" not in v:
        rng = np.random.default_rng(0)
        mesh = v["body"]
        pts, _ = trimesh.sample.sample_surface(mesh, 600000, seed=rng.integers(1 << 30))
        pts = np.vstack([pts, mesh.vertices])
        n = int(np.ceil(v["length"] / st))
        k = np.clip(np.floor((pts[:, 2] + 1e-3) / st).astype(int), 0, n - 1)
        r = np.hypot(pts[:, 0], pts[:, 1])
        sec = np.zeros(n)
        np.maximum.at(sec, k, r)
        for i in range(n):                       # an empty slice takes its neighbours' radius
            if sec[i] == 0:
                j = next((d for d in range(1, n) if (i - d >= 0 and sec[i - d] > 0) or (i + d < n and sec[i + d] > 0)), 0)
                sec[i] = max(sec[i - j] if i - j >= 0 else 0, sec[i + j] if i + j < n else 0)
        v["sec025"] = sec
    return v["sec025"], st


def section_env(model, shift, g=0.0, front=True):
    """The motor's exact turned envelope (its official model's section) on the slot axis, grown by g mm."""
    v = vendor(model)
    sec, st = vendor_section(model)
    pts = [(0.0, shift - (g if front else 0.0))]
    for i, r in enumerate(sec):
        z0, z1 = shift + i * st, shift + min((i + 1) * st, v["length"])
        if r <= 0:
            continue
        pts += [(r + g, z0 - (g if i == 0 and front else 0.0)), (r + g, z1)]
    pts += [(sec[-1] + g if sec[-1] > 0 else pts[-1][0], shift + v["length"] + g), (0.0, shift + v["length"] + g)]
    # monotone outline in (r, z): keep the max r per z (the steps already are)
    poly = np.asarray(pts, float)
    cs = CrossSection([poly])
    return Manifold.revolve(cs, 160, 360.0)


def motor_solids(model, shift):
    """(housing mesh, rotor mesh, exact envelope) of the motor: the official model placed with its output face at
    z = shift on the slot axis, clocking as in the vendor file (the bracket holes are read off the same file)."""
    v = vendor(model)
    H = v["housing"].copy()
    H.apply_translation([0.0, 0.0, shift])
    Rt = None
    if v["rotor"] is not None:
        Rt = v["rotor"].copy()
        Rt.apply_translation([0.0, 0.0, shift])
    return H, Rt, section_env(model, shift)


def grown_envelope(model, shift, g, front=True):
    return section_env(model, shift, g, front)


def swept(parts_slot, angles_deg, clearance, zr, rmax):
    """Volume the given solids sweep turning about the slot z axis through angles_deg (relative to now), plus a
    clearance, clipped to z in zr and r < rmax. Each connected piece near the ring is taken as its convex hull grown by
    the clearance (hull of copies moved +-clearance along each axis), and the sweep is the union of the hulls of
    neighbouring angle steps: continuous, so a thin plate far from the axis leaves no fins of ring between its copies."""
    clip = Manifold.cylinder(zr[1] - zr[0], rmax, rmax, 96).translate([0, 0, zr[0]])
    dirs = ([0, 0, 0], [clearance, 0, 0], [-clearance, 0, 0], [0, clearance, 0], [0, -clearance, 0],
            [0, 0, clearance], [0, 0, -clearance])
    angs = sorted(float(x) for x in angles_deg)
    full = len(angs) > 2 and angs[-1] - angs[0] >= 350
    pieces = []
    for m in parts_slot:
        mm = m ^ clip
        if mm.is_empty():
            continue
        for c in mm.decompose():
            if c.volume() < 1.0:
                continue
            h = c.hull()
            g = Manifold.batch_hull([h.translate(d) for d in dirs])
            steps = list(zip(angs[:-1], angs[1:])) + ([(angs[-1], angs[0] + 360.0)] if full else [])
            if not steps:
                pieces.append(g)
            for a0, a1 in steps:
                pieces.append(Manifold.batch_hull([g.rotate([0, 0, a0]), g.rotate([0, 0, a1])]))
    return Manifold.batch_boolean(pieces, OpType.Add) if pieces else Manifold()


# ------------------------------------------------------------------ robot data
def arm_bodies(joints, root_joint):
    """Every body on the far side of root_joint (both tree and closure joints), not crossing back."""
    j0 = joints[root_joint]
    start, stop = j0["body1"], j0["body0"]
    adj = {}
    for j in joints.values():
        if j["body0"] and j["body1"]:
            adj.setdefault(j["body0"], set()).add(j["body1"])
            adj.setdefault(j["body1"], set()).add(j["body0"])
    seen, todo = {start}, [start]
    while todo:
        b = todo.pop()
        for o in adj.get(b, ()):
            if o != stop and o not in seen:
                seen.add(o)
                todo.append(o)
    return seen


def area_samples(tm: trimesh.Trimesh, density=0.3, lo=400, hi=20000):
    """Surface points, evenly by area (mm units): a small part does not outvote a big one."""
    if tm.area <= 0:
        return np.zeros((0, 3))
    return tm.sample(int(np.clip(tm.area * density, lo, hi)))


def keep_pieces(m: Manifold, floor=150.0):
    """Drop loose bits a cut leaves behind (< floor mm3 and < 1 % of the biggest piece); keep real multi-shell parts."""
    comps = m.decompose()
    if len(comps) <= 1:
        return m, 0.0, len(comps)
    big = max(c.volume() for c in comps)
    keep = [c for c in comps if c.volume() >= max(floor, 0.0) or c.volume() >= 0.05 * big]
    dropped = sum(c.volume() for c in comps) - sum(c.volume() for c in keep)
    return Manifold.batch_boolean(keep, OpType.Add), dropped, len(keep)


def main() -> int:  # noqa: C901
    np.random.seed(0)                                  # surface sampling: the same result every run
    frames = json.loads(FRAMES.read_text(encoding="utf-8"))["joints"]
    joints = {j["name"]: j for j in json.loads((SRC / "joints.json").read_text(encoding="utf-8"))}
    bodies, parts_w = C.load_parts(SRC)              # world frame, CAD rest pose
    slots = {r["joint"]: r for r in C.slots()}
    log, report = [], {"slots": [], "parts": {}}
    world_m: dict[tuple, Manifold] = {}              # original solids, world mm (as moved)
    current: dict[tuple, Manifold] = {}              # changed solids, world mm
    new_parts: dict[tuple, Manifold] = {}
    removed: set[tuple] = set()
    notes: dict[tuple, list[str]] = {}
    moved: dict[str, np.ndarray] = {}
    voxelized: list[str] = []

    def note(key, txt):
        notes.setdefault(key, []).append(txt)

    def wm(key):
        if key in current:
            return current[key]
        if key not in world_m:
            tm = parts_w[key].copy()
            tm.apply_scale(1000.0)
            n0 = len(VOXELIZED)
            world_m[key] = to_manifold(tm)
            if len(VOXELIZED) > n0:
                voxelized.append(f"{key[0]}/{key[1]}")
        return world_m[key]

    def geometry(jn):
        """slot frame, transforms, the old motor's points (slot mm), stator and driven bodies."""
        r = slots[jn]
        own = [tuple(x) for x in r["own_parts"]]
        stator_body = next((b for b, p in own if re.search("Stator", p)), own[0][0])
        out_body = frames[jn]["body1"] if frames[jn]["body0"] == stator_body else frames[jn]["body0"]
        anchor = np.asarray(r["anchor"]) + moved.get(stator_body, 0.0)
        sf = SlotFrame(anchor, r["axis"], r["out_face_s"], r["back"])
        A = np.zeros((3, 4))
        A[:, :3], A[:, 3] = sf.R.T, -sf.R.T @ (sf.O * 1000.0)
        Ainv = np.zeros((3, 4))
        Ainv[:, :3], Ainv[:, 3] = sf.R, sf.O * 1000.0
        old = np.vstack([sf.to_slot(parts_w[k].vertices) for k in own if k in parts_w])
        return r, own, stator_body, out_body, sf, A, Ainv, old

    def mating_face(jn, sf, own, out_body, old):
        """z of the plane where the driven body's parts touched the old motor (mode of the contact points)."""
        from scipy.spatial import cKDTree
        tree = cKDTree(old)
        zs, best = [], None
        for key, tm in parts_w.items():
            if key[0] != out_body or key in own:
                continue
            if np.linalg.norm(tm.bounds.mean(0) - sf.O) > 0.25:
                continue
            q = sf.to_slot(area_samples(trimesh.Trimesh(tm.vertices * 1000, tm.faces, process=False)) / 1000.0)
            d, _ = tree.query(q, distance_upper_bound=1.2)
            q = q[np.isfinite(d)]
            q = q[np.linalg.norm(q[:, :2], axis=1) < 60]
            if len(q) > (len(best[1]) if best else 30):
                best = (key, q)
        if best is None:
            return 0.0, None
        z = best[1][:, 2]
        h, e = np.histogram(z, bins=np.arange(z.min() - 0.25, z.max() + 0.5, 0.25))
        return float(np.round(e[np.argmax(h)] + 0.125, 2)), best[0]

    # ---- 0. slots that move their driven side: find how far the motor must sit out, move the arm first
    for jn in sorted(slots):
        sfx = suffix_of(jn)
        if sfx not in MOVE_WITH_MOTOR:
            continue
        model, _side = FINAL[sfx]
        r, own, stator_body, out_body, sf, A, Ainv, old = geometry(jn)
        L = sum(x[1] for x in C.MOTORS[model]["profile"])
        s_mate, mate_part = mating_face(jn, sf, own, out_body, old)
        old_back = float(np.percentile(old[:, 2], 99.8))
        hard = []
        for key, tm in parts_w.items():
            if key in own or key[0] == out_body or C.classify(key[1]) in ("printed", "hand"):
                continue
            if np.linalg.norm(tm.bounds.mean(0) - sf.O) < 0.25 and key[0] not in arm_bodies(joints, jn):
                m = wm(key)
                if m is not None:
                    hard.append((key, m.transform(A)))
        back = None
        for e in np.arange(4.0, -12.01, -0.5):        # the motor's back as far in as the hard parts allow
            env1 = grown_envelope(model, old_back + e - L, 1.0)
            if all((m ^ env1).volume() < 0.5 for _, m in hard):
                back = old_back + e
                break
        if back is None:
            raise SystemExit(f"{jn}: no position clears the hard parts")
        z_f = back - L
        d = sf.ez * (z_f - s_mate) / 1000.0
        arm = arm_bodies(joints, jn)
        for b in arm:
            moved[b] = d
            T = np.asarray(bodies[b]["T_world"])
            T[:3, 3] += d
            bodies[b]["T_world"] = T.tolist()
        for key in list(parts_w):
            if key[0] in arm:
                parts_w[key] = parts_w[key].copy()
                parts_w[key].apply_translation(d)
        log.append(f"{jn}: back face {back:.1f} mm (old {old_back:.1f}), output face {z_f:.1f}, driven side mates at "
                   f"{s_mate:.1f} ({mate_part[1] if mate_part else '-'}) -> {len(arm)} arm bodies move {z_f - s_mate:+.1f} mm")
        print(log[-1], flush=True)

    # every old motor comes out first, so no slot reports another slot's old motor as a conflict
    for jn in slots:
        if suffix_of(jn) in FINAL:
            removed.update(tuple(x) for x in slots[jn]["own_parts"])

    # ---- 1-4 per slot
    for jn in sorted(slots):
        sfx = suffix_of(jn)
        if sfx not in FINAL:
            continue
        model, side = FINAL[sfx]
        M = C.MOTORS[model]
        r, own, stator_body, out_body, sf, A, Ainv, old = geometry(jn)
        L = sum(x[1] for x in M["profile"])
        R_h = M["profile"][-1][0] / 2
        s_mate, mate_part = mating_face(jn, sf, own, out_body, old)
        shift = s_mate - SEAT_DEEPER.get(sfx, 0.0)       # output face on the driven part's mating face
        removed.update(own)
        housing, flange, env = motor_solids(model, shift)
        env_s = grown_envelope(model, shift, CLR, front=True)
        env_o = grown_envelope(model, shift, CLR, front=False)
        near = []
        for key, tm in parts_w.items():
            if key in own or C.LEGACY.search(key[1]) or key in removed:
                continue
            if np.linalg.norm(tm.bounds.mean(0) - sf.O) > 0.3:
                continue
            p = sf.to_slot(tm.vertices)
            rr = np.linalg.norm(p[:, :2], axis=1)
            if ((p[:, 2] > shift - 40) & (p[:, 2] < shift + L + 30) & (rr < R_h + 40)).any():
                near.append(key)
        rep = {"joint": jn, "slot": r["slot"], "motor": model, "output_face_mm": shift, "mates": mate_part[1] if mate_part
               else None, "mount": side, "stator_body": stator_body, "output_body": out_body, "cut": [],
               "remachine": [], "conflicts": [], "mount_part": None, "output_part": None}

        def sm(key):
            m = wm(key)
            return None if m is None else m.transform(A)

        def put(key, m_slot):
            current[key] = m_slot.transform(Ainv)

        out_keys = [k for k in near if k[0] == out_body]
        # mount part (needed before the clearance cut: it is not cut where the ring goes, the ring replaces that)
        mt = M["mount"]
        if side == "front":
            face = shift + mt["s"]
            r_in = (107.0 / 2 if model == "X10-200" else M["profile"][0][0] / 2) + CLR
            z0, z1 = face - RING_T, face
            R_ring = mt["pcd"] / 2 + HEAD_R(mt["bolt"]) + 2.5
        else:
            face = shift + L
            r_in = M["bore"] / 2 + 4.0
            z0, z1 = face, face + 6.0
            R_ring = REAR[model]["pcd"] / 2 + HEAD_R(REAR[model]["bolt"]) + 2.5
        cands = [k for k in near if k[0] == stator_body and re.search(MOUNT[sfx], k[1])]
        # 2. clearance cuts (the mount candidates too: the ring is added afterwards)
        for key in near:
            m = sm(key)
            if m is None:
                rep["conflicts"].append({"part": key[1], "why": "not a closed solid; left as is"})
                continue
            env_k = env_o if key[0] == out_body else env_s
            hit = m ^ env_k
            if hit.is_empty() or hit.volume() < 0.5:
                continue
            cls = C.classify(key[1])
            v = hit.volume()
            if cls == "printed":
                m2, dropped, _n = keep_pieces(m - env_k)
                put(key, m2)
                rep["cut"].append({"part": key[1], "body": key[0], "removed_mm3": round(m.volume() - m2.volume(), 1)})
                note(key, f"{jn}: cleared for the {model} ({m.volume() - m2.volume():.0f} mm3 removed)")
            elif cls == "aluminium" and v < 8000:
                put(key, m - env_k)
                rep["remachine"].append({"part": key[1], "removed_mm3": round(v, 1),
                                         "what": f"bore / relief for the {model} ({CLR} mm clearance)"})
                note(key, f"{jn}: RE-MACHINE: {v:.0f} mm3 relief for the {model}")
            else:
                rep["conflicts"].append({"part": key[1], "class": cls, "overlap_mm3": round(v, 1)})
        # driven parts' swept volume over the joint range
        j = joints.get(jn, {})
        lo, hi = float(j.get("lower", -180.0)), float(j.get("upper", 180.0))
        rng = hi - lo
        angs = np.arange(0, 360, 3.0) if (rng >= 300 or rng <= 0) else \
            np.unique(np.concatenate([np.arange(-rng, rng + 0.1, 2.0), [0.0]]))
        out_solids = [x for x in (sm(k) for k in out_keys) if x is not None]
        # 3. mount
        pts = []
        for k in cands:
            m = sm(k)
            if m is not None and not m.is_empty():
                pts.append((k, area_samples(to_trimesh(m)), C.classify(k[1])))
        best, best_n = None, 0
        for k, q, _c in pts:
            rr = np.linalg.norm(q[:, :2], axis=1)
            n = int(((q[:, 2] > z0 - 3) & (q[:, 2] < z1 + 3) & (rr > r_in - 1) & (rr < R_h + 30)).sum())
            if n > best_n:
                best, best_n = k, n
        sleeve = None
        mount_key = None
        if best is not None and best_n > 40:
            mount_key = best
            q = next(q for k, q, _ in pts if k == best)
            rr = np.linalg.norm(q[:, :2], axis=1)
            sel = (q[:, 2] > z0 - 3) & (q[:, 2] < z1 + 3) & (rr > r_in - 1)
            R_ring = max(R_ring, min(float(np.percentile(rr[sel], 5)) + 4.0, R_h + 30.0))
        elif pts:  # held from elsewhere along the motor: a sleeve around the housing reaches it
            cand = []
            for k, q, _c in pts:
                rr = np.linalg.norm(q[:, :2], axis=1)
                sel = (rr > R_h + CLR - 0.5) & (rr < R_h + 25) & (q[:, 2] > shift) & (q[:, 2] < shift + L + 10)
                if sel.sum() > 40:
                    cand.append((int(sel.sum()), k, q[sel]))
            if cand:
                cand.sort(key=lambda c: -c[0])
                _, mount_key, qs = cand[0]
                z_far = float(np.median(qs[:, 2]))
                r_sl = float(np.percentile(np.linalg.norm(qs[:, :2], axis=1), 10))
                r_sl_out = max(R_h + CLR + SLEEVE_T, r_sl + 3.0)
                zlo, zhi = sorted([z1 - 2.0, z_far + 3.0])
                sleeve = Manifold.cylinder(zhi - zlo, r_sl_out, r_sl_out, 160).translate([0, 0, zlo]) - \
                    Manifold.cylinder(zhi - zlo + 2, R_h + CLR, R_h + CLR, 160).translate([0, 0, zlo - 1])
                R_ring = max(R_ring, r_sl_out)
        if mount_key is None:
            rep["error"] = f"no part matching {MOUNT[sfx]!r} near the mounting face"
            report["slots"].append(rep)
            print(jn, rep["error"], flush=True)
            continue
        mcls = C.classify(mount_key[1])
        if side == "front":
            hb, hp = housing_layout(model)
            cd, hd = C.CLEAR[mt["bolt"]], C.HEAD[mt["bolt"]]
            holes = ring_holes(mt["pcd"], hb, cd, z0 - 30, z1 + 0.1)
            heads = ring_holes(mt["pcd"], hb, hd + 0.4, z0 - 30, z1 - 4.0)
            pins = ring_holes(mt["pcd"], hp, mt["pin_d"] + 0.15, z1 - 3.0, z1 + 0.1) if hp else Manifold()
            bolt_txt = f"{len(hb)} x {mt['bolt']} on PCD {mt['pcd']} into the housing face (4 mm under the head)" + \
                (f", {len(hp)} locating pins {mt['pin_d']} mm" if hp else "")
        else:
            rr_ = REAR[model]
            ang = split_by_size([{"deg": a, "d": d} for a, d in vendor(model)["rear"]])[0] or rr_["angles"]
            holes = ring_holes(rr_["pcd"], ang, C.CLEAR[rr_["bolt"]], z0 - 0.1, z1 + 30)
            heads = ring_holes(rr_["pcd"], ang, C.HEAD[rr_["bolt"]] + 0.4, z0 + 4.0, z1 + 30)
            pins = Manifold()
            bolt_txt = f"{len(ang)} x {rr_['bolt']} on PCD {rr_['pcd']} into the back face (positions from the official model)"
        sw = swept(out_solids, angs, SWEEP_CLR, (z0 - 2, z1 + 2), R_ring + 5) if out_solids else Manifold()
        base = sm(mount_key)
        before = (world_m.get(mount_key) or wm(mount_key)).volume()
        if mcls == "aluminium":   # existing aluminium plate: re-machine its bore and bolt circle, no printed ring
            fused = base - holes - pins - env_s
            rep["remachine"].append({"part": mount_key[1], "what": f"bore to the {model} + {bolt_txt}"})
            note(mount_key, f"{jn}: RE-MACHINE as the {model} mount: {bolt_txt}")
            npc = len(fused.decompose())
        else:
            ring = Manifold.cylinder(z1 - z0, R_ring, R_ring, 160).translate([0, 0, z0]) - \
                Manifold.cylinder(z1 - z0 + 2, r_in, r_in, 160).translate([0, 0, z0 - 1])
            if sleeve is not None:
                ring = ring + sleeve
            ring = ring - sw - env
            for key in near:
                if key == mount_key or key[0] == out_body:
                    continue
                m = sm(key)
                if m is not None:
                    ring = ring - m
            fused = ((base - sw) if not sw.is_empty() else base) + ring
            fused = fused - holes - heads - pins - env
            fused, dropped, npc = keep_pieces(fused)
            note(mount_key, f"{jn}: mount for the {model}: {bolt_txt}" + ("; sleeve to the old bracket" if sleeve else ""))
        put(mount_key, fused)
        rep["mount_part"] = {"part": mount_key[1], "body": mount_key[0], "class": mcls,
                             "ring_r_mm": [round(r_in, 1), round(R_ring, 1)], "ring_z_mm": [round(z0, 1), round(z1, 1)],
                             "sleeve": sleeve is not None, "bolts": bolt_txt, "pieces": npc,
                             "volume_change_mm3": round(fused.volume() - before, 1)}
        # 4. output hub
        f = M["flange"]
        fb, fd = flange_layout(model)
        r_sp = M["profile"][0][0] / 2
        best_o, best_on = None, 0.0
        for k in out_keys:
            m = sm(k)
            if m is None:
                continue
            v = (m ^ Manifold.cylinder(1.5, r_sp, r_sp, 96).translate([0, 0, shift - 1.5])).volume()
            if v > best_on:
                best_o, best_on = k, v
        fholes = ring_holes(f["pcd"], fb, C.CLEAR[f["bolt"]], shift - 40, shift + 0.1)
        fheads = ring_holes(f["pcd"], fb, C.HEAD[f["bolt"]] + 0.4, shift - 30, shift - PAD_T - 1.0)
        fdow = ring_holes(f["pcd"], fd, f["dowel_d"] + 0.1, shift - 4, shift + 0.1) if fd else Manifold()
        ftxt = f"{f['n']} x {f['bolt']} on PCD {f['pcd']}" + (f", {len(fd)} dowels {f['dowel_d']} mm" if fd else "")
        if best_o is not None:
            mo = sm(best_o)
            cls = C.classify(best_o[1])
            if sfx in MACHINED_OUTPUT and MACHINED_OUTPUT[sfx][1]:     # same shape as the printed design, in metal
                pad = Manifold.cylinder(PAD_T, r_sp, r_sp, 160).translate([0, 0, shift - PAD_T]) - \
                    Manifold.cylinder(PAD_T + 2, M["bore"] / 2 + 1.0, M["bore"] / 2 + 1.0, 48).translate(
                        [0, 0, shift - PAD_T - 1])
                for key in near:
                    if key != best_o:
                        m = sm(key)
                        if m is not None:
                            pad = pad - m
                new_o, _dr, _n = keep_pieces((mo + pad) - fholes - fheads - fdow - env_o)
            elif sfx in MACHINED_OUTPUT:
                new_o = mo - fholes - fdow - env_o
            if sfx in MACHINED_OUTPUT:
                put(best_o, new_o)
                rep["output_part"] = {"part": best_o[1], "class": "aluminium", "material": MACHINED_OUTPUT[sfx][0],
                                      "new_part": True, "bolts": ftxt,
                                      "volume_change_mm3": round(new_o.volume() - mo.volume(), 1)}
                spot = f", a {SEAT_DEEPER[sfx]:.1f} mm spot-face for the flange spigot" if sfx in SEAT_DEEPER else ""
                rep["remachine"].append({"part": best_o[1], "what": f"make it in {MACHINED_OUTPUT[sfx][0]} aluminium "
                                         f"(PLA is not strong enough here); {ftxt} for the {model} flange{spot}"})
                note(best_o, f"{jn}: NEW PART in {MACHINED_OUTPUT[sfx][0]}: {ftxt} for the {model} flange")
            elif cls == "printed":
                pad = Manifold.cylinder(PAD_T, r_sp, r_sp, 160).translate([0, 0, shift - PAD_T]) - \
                    Manifold.cylinder(PAD_T + 2, M["bore"] / 2 + 1.0, M["bore"] / 2 + 1.0, 48).translate(
                        [0, 0, shift - PAD_T - 1])
                for key in near:
                    if key != best_o:
                        m = sm(key)
                        if m is not None:
                            pad = pad - m
                new_o, _dr, _n = keep_pieces((mo + pad) - fholes - fheads - fdow - env_o)
                put(best_o, new_o)
                rep["output_part"] = {"part": best_o[1], "class": cls, "pad_mm": PAD_T, "bolts": ftxt,
                                      "volume_change_mm3": round(new_o.volume() - mo.volume(), 1)}
                note(best_o, f"{jn}: {PAD_T:.0f} mm hub pad + {ftxt} for the {model} flange")
            else:
                put(best_o, mo - fholes - fdow)
                rep["output_part"] = {"part": best_o[1], "class": cls, "bolts": ftxt}
                rep["remachine"].append({"part": best_o[1], "what": f"{ftxt} (clearance holes) for the {model} flange"})
                note(best_o, f"{jn}: RE-MACHINE: {ftxt} clearance holes for the {model} flange")
        Tw = np.eye(4)
        Tw[:3, :] = Ainv
        hw_ = housing.copy()
        hw_.apply_transform(Tw)
        new_parts[(stator_body, f"ACT_{model}_{jn}")] = hw_
        if flange is not None:
            fw_ = flange.copy()
            fw_.apply_transform(Tw)
            new_parts[(out_body, f"ACT_{model}_{jn}_flange")] = fw_
        inside = []
        for key in near:
            m = wm(key)
            if m is None:
                continue
            ov = (m.transform(A) ^ env).volume()
            if ov > 1.0:
                inside.append({"part": key[1], "class": C.classify(key[1]), "overlap_mm3": round(ov, 1)})
        rep["still_inside_motor"] = inside
        a_w = np.asarray(frames[jn]["anchor0_w"]) + moved.get(frames[jn]["body0"], 0.0)
        rep["frame"] = {"O_m": sf.O.tolist(), "R": sf.R.tolist(), "joint_anchor_z_mm": round(float(sf.to_slot(a_w[None])[0, 2]), 2),
                        "mount_face_z_mm": round(z1 if side == "front" else z0, 2), "ring_r_mm": [round(r_in, 2), round(R_ring, 2)],
                        "flange_face_z_mm": shift, "flange_r_mm": r_sp, "child_link": frames[jn]["body1"],
                        "parent_link": frames[jn]["body0"], "peak_torque_Nm": PEAK[model]}
        report["slots"].append(rep)
        log.append(f"{jn:<24} {model:<8} face {shift:+5.1f}  mount {mount_key[1][:34]:<34} ({mcls[:3]}, {npc} pc)  out "
                   f"{(best_o[1][:30] if best_o else '-'):<30} cut {len(rep['cut'])} remach {len(rep['remachine'])} "
                   f"conflict {len(rep['conflicts'])} inside {len(inside)}")
        print(log[-1], flush=True)
    report["voxel_remeshed"] = voxelized       # not closed solids in the CAD export: rebuilt from 0.35 mm voxels
    print("voxel-remeshed parts:", voxelized)
    write_robot(bodies, current, new_parts, removed, notes, world_m, moved, report, log)
    return 0


MOTOR_TRIS = 40_000   # a motor's official model is 0.5-2.4 M triangles: too heavy for the panel generator and viewers


def light(tm: trimesh.Trimesh, target: int = MOTOR_TRIS) -> trimesh.Trimesh:
    """Quadric-simplified copy (fast_simplification) for the robot data."""
    if len(tm.faces) <= target:
        return tm
    import fast_simplification
    v, f = fast_simplification.simplify(np.asarray(tm.vertices, np.float32), np.asarray(tm.faces, np.int32),
                                        target_reduction=1.0 - target / len(tm.faces))
    return trimesh.Trimesh(v, f, process=False)


def write_robot(bodies, current, new_parts, removed, notes, world_m, moved, report, log):
    if DST.exists():
        shutil.rmtree(DST)
    # the post-steps' backups (tools/trim_fins.py, tools/ankle_b_offset.py) belong to the old output: drop them
    for old in (C.ROOT / ".tmp/trim_fins_backup", C.ROOT / f"data/{DST.name}_pre_ankle_b"):
        if old.exists():
            shutil.rmtree(old)
    (DST / "mesh").mkdir(parents=True)
    shutil.copy2(SRC / "joints.json", DST / "joints.json")
    if (SRC / "mesh_hi").is_dir():
        shutil.copytree(SRC / "mesh_hi", DST / "mesh_hi")
    if (OUT / "parts").exists():
        shutil.rmtree(OUT / "parts")
    (OUT / "parts").mkdir(parents=True)
    changed_bodies = {k[0] for k in list(current) + list(new_parts)} | {k[0] for k in removed}
    for b in bodies:
        f = SRC / "mesh" / f"{b}.npz"
        if not f.exists():
            continue
        if b not in changed_bodies:
            shutil.copy2(f, DST / "mesh" / f.name)
            continue
        z = np.load(f)
        names = [str(x) for x in z["parts"]]
        Ti = np.linalg.inv(np.asarray(bodies[b]["T_world"]))
        V, F, P, out_names = [], [], [], []
        nv = 0

        def add(v, fi, nm):
            nonlocal nv
            V.append(v)
            F.append(fi + nv)
            P.append(np.full(len(fi), len(out_names)))
            out_names.append(nm)
            nv += len(v)

        for i, nm in enumerate(names):
            key = (b, nm)
            if key in removed:
                continue
            if key in current:
                tm = to_trimesh(current[key])
                add((tm.vertices / 1000.0) @ Ti[:3, :3].T + Ti[:3, 3], tm.faces, nm)
            else:
                fi0 = z["faces"][z["part_id"] == i]
                used = np.unique(fi0)
                remap = -np.ones(len(z["verts"]), np.int64)
                remap[used] = np.arange(len(used))
                add(z["verts"][used].astype(np.float64), remap[fi0], nm)
        for key, m in new_parts.items():
            if key[0] == b:
                tm = m if isinstance(m, trimesh.Trimesh) else to_trimesh(m)
                tm = light(tm)      # the robot data carries a light copy; out/cad/parts keeps the full model
                add((tm.vertices / 1000.0) @ Ti[:3, :3].T + Ti[:3, 3], tm.faces, key[1])
        np.savez_compressed(DST / "mesh" / f"{b}.npz", verts=np.vstack(V).astype(np.float32), faces=np.vstack(F),
                            part_id=np.concatenate(P).astype(np.int32), parts=np.asarray(out_names))
        bodies[b]["parts"] = out_names
        bodies[b]["n_verts"], bodies[b]["n_faces"] = int(nv), int(sum(len(x) for x in F))
    (DST / "bodies.json").write_text(json.dumps(bodies, indent=1), encoding="utf-8")
    for key, m in list(current.items()) + list(new_parts.items()):
        slot = next((s["joint"] for s in report["slots"] if key[1] in json.dumps(s)), "misc")
        d = OUT / "parts" / slot
        d.mkdir(parents=True, exist_ok=True)
        tm = m if isinstance(m, trimesh.Trimesh) else to_trimesh(m)
        tm.export(d / f"{key[0]}__{key[1]}.stl")
        cls = "motor" if key[1].startswith("ACT_") else C.classify(key[1])
        o = world_m.get(key)
        vol = abs(tm.volume) if isinstance(m, trimesh.Trimesh) else m.volume()
        report["parts"][f"{key[0]}/{key[1]}"] = {
            "class": cls, "volume_cm3": round(vol / 1000, 2),
            "old_volume_cm3": round(o.volume() / 1000, 2) if o is not None else None,
            "pla_g": round(vol / 1000 * 1.24, 1) if cls == "printed" else None,
            "notes": notes.get(key, []), "stl": f"out/cad/parts/{slot}/{key[0]}__{key[1]}.stl"}
    report["moved_bodies_mm"] = {b: [round(x * 1000, 2) for x in d] for b, d in moved.items()}
    report["removed"] = [f"{b}/{p}" for b, p in sorted(removed)]
    report["log"] = log
    (OUT / "redesign.json").write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8")
    print(f"wrote {DST}  ({len(current)} changed parts, {len(new_parts)} new, {len(removed)} removed)")


def HEAD_R(bolt):  # noqa: N802
    return C.HEAD[bolt] / 2


if __name__ == "__main__":
    raise SystemExit(main())
