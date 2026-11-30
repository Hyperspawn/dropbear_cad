"""Meshes for the Actuator Lab's 3D robot (tools/bl_export_lab.py assembles and exports them).

The CAD robot with the re-designed hardware (data/robot_final2: about 12 M triangles, 6 M of them the official motor
models) and a panel version's shells (out/stage/<tag>: 38 x 350 k) are cut down to a web budget with quadric
decimation (fast_simplification), which keeps edges and curvature, and grouped per robot body:

  frame:<body>   printed parts          alu:<body>    aluminium and steel
  motor:<joint>  a motor's housing      flange:<joint> its output flange (on the driven body)
  hand:<body>    the hands              shell:<id>    a panel (tone A/B/C of the colourway)

Every mesh is in its body's frame (metres), so the viewer can pose bodies straight from the simulator.

    python tools/prep_lab_meshes.py [mk15]      (system Python: numpy, trimesh, fast_simplification)
        -> out/lab_glb/parts/*.npz, out/lab_glb/index.json
"""
from __future__ import annotations

import json
import re
import sys
from pathlib import Path

import fast_simplification
import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402

ROOT = C.ROOT
DATA = ROOT / "data/robot_final2"
OUT = ROOT / "out/lab_glb"
BUDGET = {"frame": 330_000, "alu": 70_000, "motor": 150_000, "flange": 20_000, "hand": 70_000, "shell": 330_000}
MIN_TRIS = 400


def simplify(v, f, target):
    if len(f) <= target or len(f) < 2 * MIN_TRIS:
        return v, f
    ratio = 1.0 - max(target, MIN_TRIS) / len(f)
    v2, f2 = fast_simplification.simplify(np.asarray(v, np.float32), np.asarray(f, np.int32), target_reduction=ratio,
                                          agg=7)
    return v2, f2


def main() -> int:  # noqa: C901
    tag = sys.argv[1] if len(sys.argv) > 1 else "mk15"
    bodies = json.loads((DATA / "bodies.json").read_text(encoding="utf-8"))
    fit = json.loads((ROOT / "out/actuators/fit.json").read_text(encoding="utf-8"))
    kept = {}
    for r in fit:
        if "error" in r:
            continue
        if re.search(r"_(roll|wrist_roll)$", r["joint"]) and r["joint"].startswith(("LH_", "RH_")):
            for b, p in r["own_parts"]:
                kept[(b, p)] = r["joint"]
    groups: dict[str, dict] = {}

    def add(key, body, cat, v, f, extra=None):
        g = groups.setdefault(key, {"body": body, "cat": cat, "v": [], "f": [], "n": 0, **(extra or {})})
        g["f"].append(np.asarray(f) + g["n"])
        g["v"].append(np.asarray(v, np.float64))
        g["n"] += len(v)

    for b in bodies:
        fz = DATA / "mesh" / f"{b}.npz"
        if not fz.exists():
            continue
        z = np.load(fz)
        hi = DATA / "mesh_hi" / f"{b}.npz"
        zh = np.load(hi) if hi.exists() else None
        for i, name in enumerate(str(x) for x in z["parts"]):
            if C.LEGACY.search(name):
                continue
            src = z
            if zh is not None and name in [str(x) for x in zh["parts"]]:
                src, i = zh, [str(x) for x in zh["parts"]].index(name)
            fi = src["faces"][src["part_id"] == i]
            if not len(fi):
                continue
            used, inv = np.unique(fi, return_inverse=True)
            v, f = src["verts"][used], inv.reshape(fi.shape)
            m = re.match(r"ACT_[^_]+_(.+?)(_flange)?$", name)
            if m:
                add(f"{'flange' if m.group(2) else 'motor'}:{m.group(1)}", b, "flange" if m.group(2) else "motor", v, f)
            elif (b, name) in kept:
                add(f"motor:{kept[(b, name)]}", b, "motor", v, f)
            elif name.startswith("aero_"):
                tone = name.rsplit("_", 1)[-1]
                add(f"hand:{b}:{tone}", b, "hand", v, f, {"tone": tone})
            else:
                cls = C.classify(name)
                cat = "alu" if cls in ("aluminium", "steel") else "frame"
                add(f"{cat}:{b}", b, cat, v, f)
    # shells: their assembled PLY is in the world at the CAD rest pose; bring each into its body's frame
    stage = ROOT / "out/stage" / tag
    man = json.loads((stage / "manifest.json").read_text(encoding="utf-8"))["parts"]
    for sid, p in man.items():
        ply = stage / "assembly" / f"{sid}.ply"
        if not ply.exists():
            continue
        tm = trimesh.load(ply, process=False)
        T = np.asarray(bodies[p["body"]]["T_world"])
        v = (np.asarray(tm.vertices) - T[:3, 3]) @ T[:3, :3]
        add(f"shell:{sid}", p["body"], "shell", v, tm.faces, {"tone": p.get("tone", "A")})
    # decimate to the budget, in proportion to each group's size within its category
    tot = {}
    for g in groups.values():
        tot[g["cat"]] = tot.get(g["cat"], 0) + sum(len(f) for f in g["f"])
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "parts").mkdir(exist_ok=True)
    for old in (OUT / "parts").glob("*.npz"):
        old.unlink()
    index = []
    n_in = n_out = 0
    for k, (key, g) in enumerate(sorted(groups.items())):
        v = np.vstack(g["v"])
        f = np.vstack(g["f"])
        tm = trimesh.Trimesh(v, f, process=True)          # weld duplicate vertices before simplifying
        n_in += len(tm.faces)
        target = int(BUDGET[g["cat"]] * len(tm.faces) / max(1, tot[g["cat"]]))
        v2, f2 = simplify(tm.vertices, tm.faces, target)
        n_out += len(f2)
        fn = f"p{k:04d}.npz"
        np.savez_compressed(OUT / "parts" / fn, v=np.asarray(v2, np.float32), f=np.asarray(f2, np.int32))
        index.append({"key": key, "body": g["body"], "cat": g["cat"], "tone": g.get("tone"), "file": fn,
                      "tris_in": int(len(tm.faces)), "tris": int(len(f2))})
    T_world = {b: bodies[b]["T_world"] for b in bodies}
    (OUT / "index.json").write_text(json.dumps({"tag": tag, "parts": index, "T_world": T_world}, indent=0),
                                    encoding="utf-8")
    print(f"{len(index)} meshes, {n_in:,} -> {n_out:,} triangles")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
