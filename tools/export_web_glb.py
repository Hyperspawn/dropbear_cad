"""Web model of the robot with the final actuators: one GLB for the Hyperspawn actuators page.

Reads data/robot_final (tools/swap_actuators.py) and out/actuators/fit.json. Every body's frame is simplified for the
web (fast_simplification) and kept as one mesh named after the body; every motor is its own mesh named
``motor|<model>|<joint>`` (the swapped-in ACT_* parts, plus the X8 Pro parts kept at the twist and wrist). No
materials: the page colours motors by model. World frame, Z up, metres; rest pose.

    python tools/export_web_glb.py [--out out/actuators/dropbear_final.glb] [--keep 0.12]
"""
from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

import fast_simplification
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "data/robot_final"
FIT = ROOT / "out/actuators/fit.json"
LEGACY = re.compile(r"^(flank|calf_skin|calf_cover|handle)")
EXTRUSION = re.compile(r"2020|exal|girdle_100m", re.I)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=ROOT / "out/actuators/dropbear_final.glb")
    ap.add_argument("--keep", type=float, default=0.06, help="share of each frame part's triangles kept")
    ap.add_argument("--min_faces", type=int, default=60, help="floor per frame part")
    ap.add_argument("--min_part", type=float, default=0.02, help="frame parts smaller than this (bbox diagonal, m) are left out")
    a = ap.parse_args()
    bodies = json.loads((DATA / "bodies.json").read_text(encoding="utf-8"))
    fit = json.loads(FIT.read_text(encoding="utf-8"))
    kept_motor = {}  # (body, part) -> (model, joint) for motors that stay X8 Pro
    for r in fit:
        if r.get("final") == "X8 Pro":
            for b, p in r["own_parts"]:
                kept_motor[(b, p)] = ("X8 Pro", r["joint"])
    scene = trimesh.Scene()
    tri_frame = tri_motor = 0
    for b, info in bodies.items():
        f = DATA / "mesh" / f"{b}.npz"
        if not f.exists():
            continue
        z = np.load(f)
        T = np.asarray(info["T_world"])
        V = z["verts"] @ T[:3, :3].T + T[:3, 3]
        F, pid, parts = z["faces"], z["part_id"], [str(p) for p in z["parts"]]
        frame_faces = []
        for i, p in enumerate(parts):
            fi = F[pid == i]
            if not len(fi) or LEGACY.search(p):
                continue
            m = re.match(r"ACT_(.+?)_((?:PG|LL|RL|LH|RH)_.+)$", p)
            motor = (m.group(1), m.group(2)) if m else kept_motor.get((b, p))
            if motor:  # process=False keeps the motors' separate end-cap vertices, so their edges stay crisp
                mesh = trimesh.Trimesh(V, fi, process=False)
                mesh.remove_unreferenced_vertices()
                if len(mesh.faces) > 4000:
                    vv, ff = fast_simplification.simplify(mesh.vertices.astype(np.float64), mesh.faces, 1 - 4000 / len(mesh.faces))[:2]
                    mesh = trimesh.Trimesh(vv, ff, process=True)
                scene.add_geometry(mesh, node_name=f"motor|{motor[0]}|{motor[1]}", geom_name=f"motor|{motor[0]}|{motor[1]}")
                tri_motor += len(mesh.faces)
            else:  # frame part: small hardware (screws, nuts, bearings) is left out; the rest simplified part by part
                pm = trimesh.Trimesh(V, fi, process=True)
                pm.remove_unreferenced_vertices()
                if np.linalg.norm(pm.extents) < a.min_part:
                    continue
                n = len(pm.faces)
                goal = max(a.min_faces, int(n * a.keep))
                if EXTRUSION.search(p):                   # T-slot profiles do not decimate: a 20 x 20 box reads the same
                    pm = pm.bounding_box_oriented.to_mesh()
                elif n > goal:
                    vv, ff = fast_simplification.simplify(pm.vertices.astype(np.float64), pm.faces, 1 - goal / n)[:2]
                    pm = trimesh.Trimesh(vv, ff, process=True)
                    if len(pm.faces) > 3 * goal:          # would not simplify: its hull stands in
                        pm = pm.convex_hull
                frame_faces.append(pm)
        if frame_faces:
            mesh = trimesh.util.concatenate(frame_faces)
            scene.add_geometry(mesh, node_name=f"frame|{b}", geom_name=f"frame|{b}")
            tri_frame += len(mesh.faces)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_bytes(scene.export(file_type="glb"))
    print(f"{a.out}: {a.out.stat().st_size / 1e6:.1f} MB, frame {tri_frame} tris, motors {tri_motor} tris, "
          f"{sum(1 for n in scene.graph.nodes_geometry if n.startswith('motor|'))} motors")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
