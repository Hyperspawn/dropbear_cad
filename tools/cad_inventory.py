"""What holds each motor, and what each new motor runs into: the input to the bracket redesign (tools/cad_redesign.py).

For every motor slot in out/actuators/fit.json: the parts that touch the CAD motor (within 1.2 mm of its surface),
split into the stator side (the bracket that holds the motor) and the output side (the part the motor turns), plus
the parts the new motor runs into. Per part: material class (tools/bl_build_base.py classify: printed, aluminium,
motor, steel), watertight, volume, and where along the motor axis it touches (s from the output face, + toward the
motor's back).

    python tools/cad_inventory.py      -> out/cad/inventory.json
"""
from __future__ import annotations

import json
import re
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "data/robot"
FIT = ROOT / "out/actuators/fit.json"
OUT = ROOT / "out/cad"
CLASS = {0: "printed", 1: "aluminium", 2: "motor", 3: "steel", 4: "hand", 5: "hand", 6: "hand"}


def classify(part: str) -> int:  # same rules as tools/bl_build_base.py
    p = part.lower()
    if p.startswith("aero_"):
        return 4
    if "rmd" in p or "rotor" in p or "stator" in p or "nema" in p or "mg99" in p or p.startswith("act_"):
        return 2
    if "2020" in p or "_al_" in p or "aluminum" in p or "aluminium" in p or "100m" in p:
        return 1
    if "bearing" in p and "adapter" not in p and "block" not in p:
        return 3
    if "rod" in p or "screw" in p or "shaft" in p or "ujoint" in p or "u_joint" in p:
        return 3
    return 0


def load_parts(data=DATA):
    bodies = json.loads((data / "bodies.json").read_text(encoding="utf-8"))
    parts = {}
    for b, info in bodies.items():
        f = data / "mesh" / f"{b}.npz"
        if not f.exists():
            continue
        z = np.load(f)
        T = np.asarray(info["T_world"])
        v = z["verts"] @ T[:3, :3].T + T[:3, 3]
        for i, name in enumerate(z["parts"]):
            fi = z["faces"][z["part_id"] == i]
            if len(fi):
                parts[(b, str(name))] = trimesh.Trimesh(v, fi, process=True)
    return bodies, parts


def main() -> int:
    fit = json.loads(FIT.read_text(encoding="utf-8"))
    bodies, parts = load_parts()
    out = []
    for r in fit:
        if "error" in r:
            continue
        anchor, axis = np.asarray(r["anchor"]), np.asarray(r["axis"])
        own = [tuple(x) for x in r["own_parts"]]
        motor = trimesh.util.concatenate([parts[k] for k in own if k in parts])
        pts = np.vstack([motor.vertices, motor.triangles_center])
        tree = cKDTree(pts)
        stator_body = next((b for b, p in own if re.search("Stator", p)), own[0][0])
        touch = []
        for key, m in parts.items():
            if key in own:
                continue
            c = m.bounds.mean(0)
            if np.linalg.norm(c - anchor) > 0.25:
                continue
            q = np.vstack([m.vertices, m.triangles_center])
            d, _ = tree.query(q, distance_upper_bound=0.0012)
            near = np.isfinite(d)
            if near.sum() < 3:
                continue
            s = ((q[near] - anchor) @ axis - r["out_face_s"]) * r["back"]
            touch.append({"body": key[0], "part": key[1], "class": CLASS[classify(key[1])],
                          "side": "stator" if key[0] == stator_body else "output",
                          "watertight": bool(m.is_watertight), "volume_cm3": round(abs(m.volume) * 1e6, 1),
                          "contact_pts": int(near.sum()),
                          "s_mm": [round(float(s.min()) * 1e3, 1), round(float(s.max()) * 1e3, 1)],
                          "bbox_mm": [round(float(x) * 1e3, 1) for x in m.extents]})
        hits = []
        for h in r["hits"]:
            key = (h["body"], h["part"])
            m = parts.get(key)
            hits.append({"body": h["body"], "part": h["part"], "depth_mm": h["depth_mm"],
                         "class": CLASS[classify(h["part"])], "watertight": bool(m.is_watertight) if m else None,
                         "volume_cm3": round(abs(m.volume) * 1e6, 1) if m else None})
        out.append({"joint": r["joint"], "slot": r["slot"], "final": r["final"], "stator_body": stator_body,
                    "old_mm": r["old_envelope_mm"], "new_mm": r["new_envelope_mm"], "touch": touch, "hits": hits})
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "inventory.json").write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")
    for r in out:
        print(f"\n## {r['joint']} {r['slot']} -> {r['final']}  old {r['old_mm']} new {r['new_mm']}")
        for t in sorted(r["touch"], key=lambda t: (t["side"], t["s_mm"][0])):
            print(f"   touch {t['side']:<6} {t['part'][:44]:<44} {t['class']:<9} wt={int(t['watertight'])} "
                  f"vol {t['volume_cm3']:>6} s {t['s_mm']} n={t['contact_pts']}")
        for h in r["hits"][:8]:
            print(f"   HIT   {h['part'][:44]:<44} {h['class']:<9} {h['depth_mm']} mm wt={h['watertight']} vol {h['volume_cm3']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
