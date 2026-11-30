"""Every part v2 changed, ready to make: printed parts as print-ready STLs, the 7075 parts and the re-machined
aluminium as reference STLs, plus a table of what changed in each (out/printables/v2/, copied into
dropbear_printables).

    python tools/export_printables.py      -> out/printables/v2/{printed,machined_7075,remachine_aluminium}/<subassembly>/*.stl
                                               out/printables/v2/parts.json, CHANGED_IN_v2.md

Printed parts are turned so the motor's axis is the print's build axis (layers parallel to the motor's mounting face:
"printed flat", the orientation tools/fea_parts.py scores) and put on the bed on whichever side has more flat area.
Parts with no motor face to keep flat lie on their largest flat face. Millimetres, from data/robot_final2.
"""
from __future__ import annotations

import json
import re
import shutil
import sys
from pathlib import Path

import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402

ROOT = C.ROOT
OUT = ROOT / "out/printables/v2"
SUB = {"LL": "left_leg", "RL": "right_leg", "LH": "left_arm", "RH": "right_arm", "PG": "pelvic_girdle",
       "torso": "torso", "world": "torso"}
SLOT_NAME = {"elbow": "elbow", "shoulder roll": "shoulder roll", "shoulder pitch": "shoulder pitch"}


def subassembly(body: str) -> str:
    return SUB.get(body.split("_")[0], "torso")


def contact_area(m: trimesh.Trimesh, tol: float = 0.3) -> float:
    zmin = m.bounds[0, 2]
    down = (m.face_normals[:, 2] < -0.99) & (m.triangles_center[:, 2] < zmin + tol)
    return float(m.area_faces[down].sum())


def on_bed(m: trimesh.Trimesh) -> trimesh.Trimesh:
    c = m.bounds.mean(0)
    m.apply_translation([-c[0], -c[1], -m.bounds[0, 2]])
    return m


def orient(m: trimesh.Trimesh, flat_only: bool) -> tuple[trimesh.Trimesh, str]:
    """m is in the slot frame (z = motor axis). Returns the part on the bed and how it lies."""
    cands = [("motor face down", np.eye(4)),
             ("motor face up", trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0]))]
    if not flat_only:
        for ax, nm in ((np.array([0, 1, 0]), "x"), (np.array([1, 0, 0]), "y")):
            for s in (1, -1):
                cands.append((f"on its side ({'+' if s > 0 else '-'}{nm})",
                              trimesh.transformations.rotation_matrix(s * np.pi / 2, ax)))
    best: tuple[float, str, trimesh.Trimesh] | None = None
    for label, T in cands:
        mm = m.copy()
        mm.apply_transform(T)
        a = contact_area(mm)
        if best is None or a > best[0] * 1.15:
            best = (a, label, mm)
    assert best is not None
    return on_bed(best[2]), best[1]


def main() -> int:
    red = json.loads((ROOT / "out/cad/redesign.json").read_text(encoding="utf-8"))
    slots = {s["joint"]: s for s in red["slots"]}
    fea = {}
    for f in (ROOT / "out/cad/fea").glob("*.json"):
        if f.name == "summary.json":
            continue
        d = json.loads(f.read_text(encoding="utf-8"))
        fea[(d.get("slot"), d.get("part"))] = d
    _, parts = C.load_parts(ROOT / "data/robot_final2", world=True)
    if OUT.exists():
        shutil.rmtree(OUT)
    rows = []
    for key, info in red["parts"].items():
        if info["class"] == "motor":
            continue
        body, part = key.split("/", 1)
        mesh = parts.get((body, part))
        if mesh is None:
            continue
        notes = info.get("notes", [])
        joint = notes[0].split(":")[0] if notes else ""
        slot = slots.get(joint)
        f = fea.get((joint, part))
        mat = (f or {}).get("material", "")
        kind = "machined_7075" if mat.startswith("7075") else \
            "remachine_aluminium" if info["class"] == "aluminium" else "printed"
        m = mesh.copy()
        if slot:
            R, O = np.asarray(slot["frame"]["R"]), np.asarray(slot["frame"]["O_m"])
            m = trimesh.Trimesh((np.asarray(m.vertices) - O) @ R * 1000.0, m.faces, process=True)
        else:
            m.apply_scale(1000.0)
        if kind == "printed":
            m, lie = orient(m, flat_only=bool(f))
        else:
            m, lie = on_bed(m), "motor axis = z"
        side = body.split("_")[0]
        if side in ("world", "torso"):   # parts on the torso: name them by the side of the joint they serve
            lr = "L" if ("left" in joint or joint.startswith(("LH", "LL"))) else                 "R" if ("right" in joint or joint.startswith(("RH", "RL"))) else "C"
            side = f"torso_{lr}"
        name = f"{side}__{part}.stl"
        d = OUT / kind / subassembly(body)
        d.mkdir(parents=True, exist_ok=True)
        m.export(d / name)
        pr = (f or {}).get("print") or {}
        vol = round(abs(float(m.volume)) / 1000.0, 2) if m.is_watertight else info.get("volume_cm3")
        rows.append({"part": part, "body": body, "subassembly": subassembly(body), "joint": joint,
                     "slot": (slot or {}).get("slot", ""), "kind": kind,
                     "material": mat or ("PLA, solid" if kind == "printed" else "aluminium (as v1)"),
                     "volume_cm3": vol, "v1_volume_cm3": info.get("old_volume_cm3"),
                     "mass_g": round(vol * 1.24, 1) if kind == "printed" and vol else None,
                     "lies": lie, "margin_flat": pr.get("flat_margin_bulk"), "margin_best": pr.get("best_margin_bulk"),
                     "best_from_motor_axis_deg": pr.get("best_from_motor_axis_deg"),
                     "what_changed": "; ".join(re.sub(r"^\w+: ", "", n) for n in notes),
                     "stl": (d / name).relative_to(OUT).as_posix(), "bbox_mm": [round(x, 1) for x in m.extents]})
    rows.sort(key=lambda r: (r["kind"], r["subassembly"], r["slot"], r["part"]))
    (OUT / "parts.json").write_text(json.dumps(rows, indent=1), encoding="utf-8")
    md = ["# What v2 changed, part by part", "",
          "Generated by dropbear_cad `tools/export_printables.py` from the final v2 CAD. Every other part is as in v1.", ""]
    for kind, title, intro in (
            ("printed", "Printed parts", "Print solid (100 % infill or 6+ walls), PLA or better. Each STL is already "
             "turned the way it was checked: the motor's mounting face parallel to the bed (\"printed flat\")."),
            ("machined_7075", "Machined in 7075-T6 aluminium (were printed in v1)", "Same shape as the printed v1 part, "
             "machined. The STL is the reference shape; the motor axis is z."),
            ("remachine_aluminium", "Aluminium parts to re-machine", "Existing aluminium parts that need new holes or a "
             "relief for the new motor. The STL is the finished shape; the motor axis is z.")):
        rs = [r for r in rows if r["kind"] == kind]
        if not rs:
            continue
        md += [f"## {title} ({len(rs)})", "", intro, "",
               "| Subassembly | Part | Joint | What changed | Volume v1 → v2 [cm³] | Lies on the bed | Margin flat / best |",
               "|---|---|---|---|---|---|---|"]
        for r in rs:
            mg = f"{r['margin_flat']:.1f}x / {r['margin_best']:.1f}x" if r["margin_flat"] else "-"
            md.append(f"| {r['subassembly']} | `{Path(r['stl']).name}` | {r['slot'] or r['joint']} | {r['what_changed'][:140]} "
                      f"| {r['v1_volume_cm3']} → {r['volume_cm3']} | {r['lies']} | {mg} |")
        md.append("")
    (OUT / "CHANGED_IN_v2.md").write_text("\n".join(md), encoding="utf-8")
    by = {}
    for r in rows:
        by[r["kind"]] = by.get(r["kind"], 0) + 1
    print(by, "->", OUT)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
