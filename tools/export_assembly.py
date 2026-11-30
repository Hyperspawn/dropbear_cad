"""The whole v2 robot as one 3D file: every part of data/robot_final2 as a named node (body/part), coloured by what it
is, millimetres, CAD rest pose. Opens in Blender, Fusion (mesh import), any glTF viewer.

    python tools/export_assembly.py                 -> out/assembly/Dropbear_v2.glb
    python tools/export_assembly.py data/robot      -> out/assembly/Dropbear_robot.glb (the v1 CAD, same way)
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402

COLOUR = {"printed": (226, 226, 222, 255), "aluminium": (168, 174, 182, 255), "steel": (120, 124, 130, 255),
          "hand": (40, 44, 52, 255), "motor": (60, 64, 72, 255)}
MOTOR_COLOUR = {"X8-120": (59, 130, 246, 255), "X10-200": (249, 115, 22, 255), "X6-60": (34, 197, 94, 255)}


def main() -> int:
    data = C.ROOT / (sys.argv[1] if len(sys.argv) > 1 else "data/robot_final2")
    name = "Dropbear_v2" if data.name == "robot_final2" else f"Dropbear_{data.name}"
    _, parts = C.load_parts(data, world=True)
    scene = trimesh.Scene()
    n_tri = 0
    for (body, part), m in sorted(parts.items()):
        m = m.copy()
        m.apply_scale(1000.0)
        cls = C.classify(part)
        col = COLOUR.get(cls, COLOUR["printed"])
        if part.startswith("ACT_"):
            col = next((c for k, c in MOTOR_COLOUR.items() if f"ACT_{k}_" in part), COLOUR["motor"])
        m.visual = trimesh.visual.ColorVisuals(m, face_colors=np.tile(col, (len(m.faces), 1)))
        scene.add_geometry(m, node_name=f"{body}/{part}", geom_name=f"{body}/{part}")
        n_tri += len(m.faces)
    out = C.ROOT / "out/assembly" / f"{name}.glb"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_bytes(scene.export(file_type="glb"))
    print(f"{out}: {len(parts)} parts, {n_tri / 1e6:.2f} M triangles, {out.stat().st_size / 2**20:.0f} MB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
