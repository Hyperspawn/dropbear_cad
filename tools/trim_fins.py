r"""Trim the thin fins a clearance cut leaves behind (e.g. the elbow's arm_cuff_bicep_bracket: the X8-120's
clearance arc runs through the part's old cooling slots and leaves three 1.5 mm plates hanging under it).

A fin is material a 1.0 mm-radius ball cannot reach (morphological opening of the part, voxelized at 0.2 mm) that
forms a piece of more than MIN_MM3: ordinary edges only lose thin slivers, far below that. Those pieces (grown one
voxel) are subtracted from the exact solid, so the rest of the part keeps its faces and holes. Works on the robot data
in place (data/robot_final2: the body's mesh) and rewrites the part's STL in out/cad/parts.

    python tools/trim_fins.py            (the parts in TARGETS; re-runnable: keeps a backup)
"""
from __future__ import annotations

import json
import shutil
import sys
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold, Mesh
from scipy import ndimage as ndi

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402

DATA = C.ROOT / "data/robot_final2"
BACKUP = C.ROOT / ".tmp/trim_fins_backup"
PITCH, R_MM, MIN_MM3 = 0.2, 1.0, 50.0
TARGETS = [("LH_RMD_X8_Pro_MIR8_MIR1__3__1", "arm_cuff_bicep_bracket_1"),
           ("RH_RMD_X8_Pro_MIR8_MIR1__3__1", "arm_cuff_bicep_bracket_1")]


def to_m(tm):
    m = Manifold(Mesh(vert_properties=np.asarray(tm.vertices, np.float32), tri_verts=np.asarray(tm.faces, np.uint32)))
    if m.status().name != "NoError" or m.is_empty():
        tm = tm.copy()
        tm.merge_vertices(digits_vertex=5)
        trimesh.repair.fill_holes(tm)
        m = Manifold(Mesh(vert_properties=np.asarray(tm.vertices, np.float32), tri_verts=np.asarray(tm.faces, np.uint32)))
    return m


def main() -> int:
    bodies = json.loads((DATA / "bodies.json").read_text(encoding="utf-8"))
    report = {}
    for body, part in TARGETS:
        f = DATA / "mesh" / f"{body}.npz"
        BACKUP.mkdir(parents=True, exist_ok=True)
        if not (BACKUP / f.name).exists():
            shutil.copy2(f, BACKUP / f.name)
        z = np.load(BACKUP / f.name)
        names = [str(x) for x in z["parts"]]
        T = np.asarray(bodies[body]["T_world"])
        meshes = {}
        for i, nm in enumerate(names):
            fi = z["faces"][z["part_id"] == i]
            used = np.unique(fi)
            remap = -np.ones(len(z["verts"]), np.int64)
            remap[used] = np.arange(len(used))
            meshes[nm] = trimesh.Trimesh(z["verts"][used].astype(np.float64), remap[fi], process=False)
        tm = meshes[part]
        w = trimesh.Trimesh((np.asarray(tm.vertices) @ T[:3, :3].T + T[:3, 3]) * 1000.0, tm.faces, process=False)
        vg = w.voxelized(PITCH).fill()
        V = vg.matrix
        r = int(round(R_MM / PITCH))
        g = np.indices((2 * r + 1,) * 3) - r
        ball = (g ** 2).sum(0) <= r * r
        diff = V & ~ndi.binary_opening(V, structure=ball)
        lab, n = ndi.label(diff)
        sizes = ndi.sum(diff, lab, range(1, n + 1)) * PITCH ** 3
        keep = [i + 1 for i, s in enumerate(sizes) if s > MIN_MM3]
        if not keep:
            report[f"{body}/{part}"] = "no fins"
            continue
        fins = ndi.binary_dilation(np.isin(lab, keep), iterations=1)
        padded = np.pad(fins, 1)
        fm = trimesh.voxel.VoxelGrid(padded, transform=vg.transform @ trimesh.transformations.translation_matrix([-1, -1, -1]))
        cut = fm.marching_cubes
        cut.apply_transform(fm.transform)
        A = to_m(w)
        B = to_m(cut)
        res = A - B
        comps = res.decompose()
        big = max(c.volume() for c in comps)
        res_k = [c for c in comps if c.volume() > 0.02 * big]
        out = res_k[0]
        for c in res_k[1:]:
            out = out + c
        me = out.to_mesh()
        nw = trimesh.Trimesh(np.asarray(me.vert_properties[:, :3], np.float64), np.asarray(me.tri_verts), process=False)
        Ti = np.linalg.inv(T)
        meshes[part] = trimesh.Trimesh((nw.vertices / 1000.0) @ Ti[:3, :3].T + Ti[:3, 3], nw.faces, process=False)
        Vs, Fs, Ps, nv = [], [], [], 0
        for i, nm in enumerate(names):
            m = meshes[nm]
            Vs.append(np.asarray(m.vertices))
            Fs.append(np.asarray(m.faces) + nv)
            Ps.append(np.full(len(m.faces), i))
            nv += len(m.vertices)
        np.savez_compressed(f, verts=np.vstack(Vs).astype(np.float32), faces=np.vstack(Fs),
                            part_id=np.concatenate(Ps).astype(np.int32), parts=np.asarray(names))
        bodies[body]["n_verts"], bodies[body]["n_faces"] = int(nv), int(sum(len(x) for x in Fs))
        stl = next(C.ROOT.glob(f"out/cad/parts/*/{body}__{part}.stl"), None)
        if stl:
            nw.export(stl)
        report[f"{body}/{part}"] = {"fins_removed_mm3": round(A.volume() - out.volume(), 1),
                                    "volume_cm3": [round(A.volume() / 1000, 2), round(out.volume() / 1000, 2)],
                                    "pieces": len(res_k), "fin_pieces": len(keep)}
        print(body, part, report[f"{body}/{part}"])
    (DATA / "bodies.json").write_text(json.dumps(bodies, indent=1), encoding="utf-8")
    (C.ROOT / "out/cad/trim_fins.json").write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
