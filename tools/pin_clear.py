r"""Locating pins: every part a motor's two locating pins run into gets a pin hole, or the pin is left out.

The new motors' official models carry their two 5 mm locating pins, standing ~2-3 mm proud of the housing face.
tools/cad_redesign.py drilled pin holes only in the mount ring; tools/ankle_b_offset.py's sweep then filled the
ankle-B plate's (a blind hole does not survive a sweep along its axis). An exact check of every motor against every
other part (manifold booleans, CAD rest pose) finds the pins in 7 parts. Per hit:

  part on the motor's own body (stationary)   -> a pin hole: d 5.15 mm, 3.5 mm deep from the motor face
  part on the driven body (it turns)          -> the pin is left out: removed from the motor model, noted per slot

    python tools/pin_clear.py            -> data/robot_final2 (backup data/robot_final2_pre_pins),
                                                         out/cad/parts/pins/*.stl, out/cad/pins.json, redesign.json
"""
from __future__ import annotations

import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold, OpType

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402
import cad_redesign as R  # noqa: E402
from mount_boost import load_body, save_body  # noqa: E402

ROOT = C.ROOT
DATA = ROOT / "data/robot_final2"
BACKUP = ROOT / "data/robot_final2_pre_pins"
PIN_D, PIN_DEPTH, PIN_CLR = 5.0, 3.5, 0.15


def main() -> int:
    if not BACKUP.exists():
        shutil.copytree(DATA, BACKUP)
        print("backup:", BACKUP)
    red_p = ROOT / "out/cad/redesign.json"
    red = json.loads(red_p.read_text(encoding="utf-8"))
    bodies = json.loads((DATA / "bodies.json").read_text(encoding="utf-8"))
    out_dir = ROOT / "out/cad/parts/pins"
    out_dir.mkdir(parents=True, exist_ok=True)
    log = []
    cache = {}

    def body(b):
        if b not in cache:
            cache[b] = load_body(DATA, b)
        return cache[b]

    for s in red["slots"]:
        if "error" in s or s.get("mount") != "front":
            continue
        jn, model = s["joint"], s["motor"]
        mt = C.MOTORS[model]["mount"]
        _hb, hp = R.housing_layout(model)
        if not hp:
            continue
        Rf, Of = np.asarray(s["frame"]["R"]), np.asarray(s["frame"]["O_m"])
        face = s["frame"]["mount_face_z_mm"]

        def to_slot(tm, b):
            T = np.asarray(bodies[b]["T_world"])
            w = np.asarray(tm.vertices) @ T[:3, :3].T + T[:3, 3]
            return trimesh.Trimesh((w - Of) @ Rf * 1000.0, tm.faces, process=False)

        def to_local(tm_slot, b):
            T = np.asarray(bodies[b]["T_world"])
            w = np.asarray(tm_slot.vertices) / 1000.0 @ Rf.T + Of
            Ti = np.linalg.inv(T)
            return trimesh.Trimesh(w @ Ti[:3, :3].T + Ti[:3, 3], tm_slot.faces, process=False)

        pins = {a: Manifold.cylinder(PIN_DEPTH + 0.1, (PIN_D + PIN_CLR) / 2, (PIN_D + PIN_CLR) / 2, 32).translate(
            [mt["pcd"] / 2 * math.cos(math.radians(a)), mt["pcd"] / 2 * math.sin(math.radians(a)), face - PIN_DEPTH])
            for a in hp}
        allp = Manifold.batch_boolean(list(pins.values()), OpType.Add)
        # the pins themselves (no clearance, 3 mm proud): what finds a hit; mount rings with their pin holes pass
        bare = {a: Manifold.cylinder(3.0, PIN_D / 2, PIN_D / 2, 32).translate(
            [mt["pcd"] / 2 * math.cos(math.radians(a)), mt["pcd"] / 2 * math.sin(math.radians(a)), face - 3.0])
            for a in hp}
        allbare = Manifold.batch_boolean(list(bare.values()), OpType.Add)
        lo = np.array([-mt["pcd"] / 2 - 6, -mt["pcd"] / 2 - 6, face - PIN_DEPTH - 1])
        hi = np.array([mt["pcd"] / 2 + 6, mt["pcd"] / 2 + 6, face + 1])
        omitted = []
        for b in bodies:
            if not (DATA / "mesh" / f"{b}.npz").exists():
                continue
            names, meshes = body(b)
            changed = False
            for n in names:
                if n.startswith("ACT_") or C.LEGACY.search(n):
                    continue
                tm = to_slot(meshes[n], b)
                if (tm.bounds[1] < lo).any() or (tm.bounds[0] > hi).any():
                    continue
                m = R.to_manifold(tm)
                if m is None:
                    continue
                hit = m ^ allbare
                if hit.is_empty() or hit.volume() < 0.5:
                    continue
                angs = [a for a, p in bare.items() if (m ^ p).volume() >= 0.5]
                if b == s["stator_body"] and C.classify(n) == "printed":
                    m2 = (m - allp).simplify(0.01)
                    meshes[n] = to_local(R.to_trimesh(m2), b)
                    changed = True
                    w = R.to_trimesh(m2)
                    w = trimesh.Trimesh((np.asarray(w.vertices) / 1000.0 @ Rf.T + Of) * 1000.0, w.faces, process=False)
                    w.export(out_dir / f"{b}__{n}.stl")
                    log.append({"slot": jn, "part": n, "body": b, "action": "pin hole", "pins_deg": angs,
                                "removed_mm3": round(hit.volume(), 1)})
                else:
                    omitted += angs
                    log.append({"slot": jn, "part": n, "body": b, "action": "pin left out (part turns or is not printed)",
                                "pins_deg": angs, "overlap_mm3": round(hit.volume(), 1)})
            if changed:
                save_body(DATA, b, names, meshes, bodies)
        # pins a turning part sweeps through anywhere in the joint's range (the generator's +-(upper - lower), so
        # either turning direction): the left hip-pitch pin at 112.5 deg meets the hip-yaw motor cap from q = -30 deg
        joints = {j["name"]: j for j in json.loads((DATA / "joints.json").read_text(encoding="utf-8"))}
        jr = joints.get(jn, {})
        lo_, hi_ = float(jr.get("lower", -180.0)), float(jr.get("upper", 180.0))
        rng = hi_ - lo_
        angs = np.arange(0, 360, 2.0) if (rng >= 300 or rng <= 0) else np.arange(-rng, rng + 0.1, 1.0)
        names, meshes = body(s["output_body"])
        turning = []
        for n in names:
            if n.startswith("ACT_") or C.LEGACY.search(n):
                continue
            tm = to_slot(meshes[n], s["output_body"])
            c = tm.bounds.mean(0)
            if np.linalg.norm(c[:2]) > mt["pcd"] / 2 + 60 or not (face - 40 < c[2] < face + 30):
                continue
            m = R.to_manifold(tm)
            if m is not None:
                turning.append((n, m))
        for a, pin in bare.items():
            if a in omitted:
                continue
            hit = [(n, float(g)) for n, m in turning for g in angs if (m.rotate([0, 0, float(g)]) ^ pin).volume() > 0.05]
            if hit:
                omitted.append(a)
                gs = [g for _, g in hit]
                log.append({"slot": jn, "part": hit[0][0], "body": s["output_body"],
                            "action": "pin left out (the part sweeps through it as the joint turns)", "pins_deg": [a],
                            "slot_angles_deg": [min(gs), max(gs)]})
        if omitted:   # take the pin out of the motor model: the part of it standing proud of the housing face
            b = s["stator_body"]
            names, meshes = body(b)
            act = f"ACT_{model}_{jn}"
            m = R.to_manifold(to_slot(meshes[act], b))
            cut = Manifold.batch_boolean([Manifold.cylinder(PIN_DEPTH + 1.0, PIN_D / 2 + 0.4, PIN_D / 2 + 0.4, 32).translate(
                [mt["pcd"] / 2 * math.cos(math.radians(a)), mt["pcd"] / 2 * math.sin(math.radians(a)), face - PIN_DEPTH - 1.0])
                for a in sorted(set(omitted))], OpType.Add)
            meshes[act] = to_local(R.to_trimesh(m - cut), b)
            save_body(DATA, b, names, meshes, bodies)
            s["pins_omitted_deg"] = sorted(set(round(a, 1) for a in omitted))
        s["pin_holes"] = [x for x in log if x["slot"] == jn and x["action"] == "pin hole"]
    (DATA / "bodies.json").write_text(json.dumps(bodies, indent=1), encoding="utf-8")
    red_p.write_text(json.dumps(red, indent=1) + "\n", encoding="utf-8")
    (ROOT / "out/cad/pins.json").write_text(json.dumps(log, indent=1) + "\n", encoding="utf-8")
    for x in log:
        print(x)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
