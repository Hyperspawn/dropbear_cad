"""Make data/robot_final: the CAD robot with the final build's actuators (dropbear-wbc docs/ACTUATORS.md section 1)
in place of the CAD motors, at their datasheet sizes, so the shells can be generated around the real hardware.

Reads out/actuators/fit.json (tools/actuator_fit.py: each motor's axis, output face and CAD parts). For every slot
whose final motor differs from the CAD's, the old motor parts (stator and rotor) are removed and one new part
``ACT_<model>_<joint>`` is added to the stator's body: a turned profile from the drawing (output spigot, front step,
housing) with its output face where the old motor's was, growing back toward the old stator side. Slots that keep their
motor (twist and wrist X8 Pro) are left as they are.

    python tools/swap_actuators.py            -> data/robot_final/ (bodies.json, joints.json, mesh/)
"""
from __future__ import annotations

import json
import re
import shutil
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "data/robot"
DST = ROOT / "data/robot_final"
FIT = ROOT / "out/actuators/fit.json"

# turned profile from the output face backwards: (diameter mm, axial length mm) segments (MyActuator drawings)
PROFILES = {
    "X8-120": [(64.0, 3.0), (96.0, 73.0)],
    "X6-60": [(53.0, 3.0), (80.0, 64.5)],
    "X10-200": [(85.0, 2.0), (107.0, 7.5), (124.0, 54.0)],
}
CAD_MODEL = {"X10_S2": "X10-S2 (CAD)", "X10_V3": "X10 1:7", "X10_": "X10 1:7", "X10Stator": "X10 1:7", "X10R": "X10 1:7", "X8_Pro": "X8 Pro"}


def cad_model(parts: list[list[str]]) -> str:
    name = parts[0][1]
    for key, model in CAD_MODEL.items():
        if key in name:
            return model
    return "?"


def turned(anchor, axis, s_out, back, profile, n=64):
    """Closed triangle mesh of stacked cylinders, world frame."""
    u = np.cross(axis, [1.0, 0.0, 0.0] if abs(axis[0]) < 0.9 else [0.0, 1.0, 0.0])
    u /= np.linalg.norm(u)
    w = np.cross(axis, u)
    ang = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring = np.outer(np.cos(ang), u) + np.outer(np.sin(ang), w)
    verts, faces = [], []
    s = s_out
    for dia, length in profile:
        r = dia / 2000.0
        a, b = s, s + back * length / 1000.0
        base = len(verts)
        ra, rb = list(anchor + a * axis + r * ring), list(anchor + b * axis + r * ring)
        # side rings, then separate copies for the two flat ends: no shared vertex across the 90-degree edge, so
        # smooth shading keeps the edge crisp instead of rounding the motor into a blob
        verts += ra + rb + ra + rb + [anchor + a * axis, anchor + b * axis]
        ea, eb = base + 2 * n, base + 3 * n
        ca, cb = base + 4 * n, base + 4 * n + 1
        for i in range(n):
            j = (i + 1) % n
            faces += [[base + i, base + j, base + n + j], [base + i, base + n + j, base + n + i],
                      [ca, ea + j, ea + i], [cb, eb + i, eb + j]]
        s = b
    return np.asarray(verts), np.asarray(faces)


def main() -> int:
    fit = json.loads(FIT.read_text(encoding="utf-8"))
    bodies = json.loads((SRC / "bodies.json").read_text(encoding="utf-8"))
    if DST.exists():
        shutil.rmtree(DST)
    (DST / "mesh").mkdir(parents=True)
    shutil.copy2(SRC / "joints.json", DST / "joints.json")
    for f in (SRC / "mesh").glob("*.npz"):
        shutil.copy2(f, DST / "mesh" / f.name)
    if (SRC / "mesh_hi").is_dir():                      # full-resolution display copies (the hands): unchanged
        shutil.copytree(SRC / "mesh_hi", DST / "mesh_hi")
    meshes: dict[str, dict] = {}

    def load(body):
        if body not in meshes:
            z = np.load(DST / "mesh" / f"{body}.npz")
            meshes[body] = {k: z[k] for k in z.files}
        return meshes[body]

    log = []
    for r in fit:
        if "error" in r:
            continue
        old = cad_model(r["own_parts"])
        new = r["final"]
        if new not in PROFILES or new == old:
            log.append(f"{r['joint']:<24} {r['slot']:<16} keeps {old}")
            continue
        own = [tuple(x) for x in r["own_parts"]]
        stator = next((b for b, p in own if re.search(r"Stator", p)), own[0][0])
        # remove the old motor parts
        for body, part in own:
            m = load(body)
            names = [str(x) for x in m["parts"]]
            pid = names.index(part)
            keep = m["part_id"] != pid
            faces, part_id = m["faces"][keep], m["part_id"][keep]
            part_id = np.where(part_id > pid, part_id - 1, part_id)
            del names[pid]
            used = np.unique(faces)
            remap = -np.ones(len(m["verts"]), dtype=np.int64)
            remap[used] = np.arange(len(used))
            m.update(verts=m["verts"][used], faces=remap[faces], part_id=part_id, parts=np.asarray(names))
        # add the new actuator to the stator body (in that body's frame)
        V, F = turned(np.asarray(r["anchor"]), np.asarray(r["axis"]), r["out_face_s"], r["back"], PROFILES[new])
        T = np.asarray(bodies[stator]["T_world"])
        V_local = (V - T[:3, 3]) @ T[:3, :3]
        m = load(stator)
        name = f"ACT_{new}_{r['joint']}"
        m["faces"] = np.vstack([m["faces"], F + len(m["verts"])])
        m["verts"] = np.vstack([m["verts"], V_local]).astype(m["verts"].dtype)
        m["part_id"] = np.concatenate([m["part_id"], np.full(len(F), len(m["parts"]), dtype=m["part_id"].dtype)])
        m["parts"] = np.asarray([str(x) for x in m["parts"]] + [name])
        log.append(f"{r['joint']:<24} {r['slot']:<16} {old} -> {new} (in {stator})")
    for body, m in meshes.items():
        np.savez_compressed(DST / "mesh" / f"{body}.npz", **m)
        bodies[body]["parts"] = [str(x) for x in m["parts"]]
        bodies[body]["n_verts"], bodies[body]["n_faces"] = int(len(m["verts"])), int(len(m["faces"]))
    (DST / "bodies.json").write_text(json.dumps(bodies, indent=1), encoding="utf-8")
    (DST / "SWAP.txt").write_text("\n".join(log) + "\n", encoding="utf-8")
    print("\n".join(log))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
