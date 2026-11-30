"""The motors' official 3D models (MyActuator, www.myactuator.com/downloads-xseries, "2D/3D files", 2026-09-20
releases), meshed for the CAD work: data/vendor/myactuator/<model>.zip -> <model>.step -> <model>.npz.

Per solid in the STEP (gmsh / OpenCASCADE surface mesh, curvature-adapted, 0.3-2.5 mm): triangles in the motor's own
frame after alignment: z along the motor axis from the OUTPUT FACE (z = 0, the flange face the driven part bolts to)
toward the back, x/y as in the vendor file (clocking kept). Every solid is tagged "rotor" when it lies on the output
side of the housing's mounting face and inside the flange diameter (it turns with the joint), else "housing".
Also measured from the model, to check against the drawing numbers in tools/cadlib.py MOTORS: the turned section
(largest radius per 0.5 mm along z), and the holes on the output-flange face and on the housing mounting face
(their pitch-circle diameters and angles), which tools/cad_redesign.py uses so the brackets' holes line up with
the real motor's.

    python tools/vendor_motors.py          -> data/vendor/myactuator/<model>.npz + vendor_motors.json
"""
from __future__ import annotations

import json
import sys
import zipfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402

VDIR = C.ROOT / "data/vendor/myactuator"
MODELS = ("X8-120", "X6-60", "X10-200")


def extract_step(model):
    z = zipfile.ZipFile(VDIR / f"{model}.zip")
    name = next(n for n in z.namelist() if n.lower().endswith((".step", ".stp")))
    out = VDIR / f"{model}.step"
    if not out.exists():
        out.write_bytes(z.read(name))
    return out


def mesh_step(path):
    import gmsh
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.option.setNumber("Geometry.OCCImportLabels", 1)
    gmsh.model.occ.importShapes(str(path))
    gmsh.model.occ.synchronize()
    gmsh.option.setNumber("Mesh.MeshSizeMin", 0.3)
    gmsh.option.setNumber("Mesh.MeshSizeMax", 2.5)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 24)
    gmsh.option.setNumber("Mesh.Algorithm", 6)
    gmsh.model.mesh.generate(2)
    ntags, ncoord, _ = gmsh.model.mesh.getNodes()
    NODE = dict(zip(ntags.tolist(), range(len(ntags))))
    XYZ = np.asarray(ncoord, float).reshape(-1, 3)
    solids = []
    for dim, tag in gmsh.model.getEntities(3):
        name = gmsh.model.getEntityName(dim, tag) or f"solid{tag}"
        tris, nodes = [], {}
        for _, stag in gmsh.model.getBoundary([(dim, tag)], oriented=False):
            types, _, enodes = gmsh.model.mesh.getElements(2, abs(stag))
            for t, en in zip(types, enodes):
                if t == 2:
                    tris.append(np.asarray(en, np.int64).reshape(-1, 3))
        if not tris:
            continue
        T = np.vectorize(NODE.get)(np.vstack(tris))
        ids, inv = np.unique(T, return_inverse=True)
        solids.append((name, XYZ[ids], inv.reshape(T.shape)))
    gmsh.finalize()
    return solids


def section_holes(solids, plane, pcd, skip_fasteners=True):
    """Round holes cut by the plane z = plane, near the pitch circle: [(angle deg, pitch diameter, hole diameter,
    solid name)], duplicates (several solids, one hole) merged."""
    import trimesh
    raw = []
    for name, q, T in solids:
        fastener = any(t in name for t in ("M1.", "M2X", "M2.5", "M3X", "M4X", "M5X"))
        if skip_fasteners and fastener:
            continue
        m = trimesh.Trimesh(q, T, process=False)
        if not (q[:, 2].min() < plane < q[:, 2].max()):
            continue
        sec = m.section(plane_origin=[0, 0, plane], plane_normal=[0, 0, 1])
        if sec is None:
            continue
        for ent in sec.discrete:
            pts = np.asarray(ent)[:, :2]
            c = pts.mean(0)
            rad = np.linalg.norm(pts - c, axis=1)
            d, rc = 2 * rad.mean(), float(np.linalg.norm(c))
            if 1.5 < d < 8.0 and rad.std() < 0.15 and abs(rc - pcd / 2) < 2.5:
                raw.append((float(np.degrees(np.arctan2(c[1], c[0])) % 360), 2 * rc, float(d), name, c))
    raw.sort(key=lambda h: h[0])
    out = []
    for h in raw:
        if out and min(abs(h[0] - out[-1][0]), 360 - abs(h[0] - out[-1][0])) < 1.5:
            if h[2] > out[-1][2]:
                out[-1] = h
            continue
        out.append(h)
    if len(out) > 1 and min(abs(out[0][0] - out[-1][0]), 360 - abs(out[0][0] - out[-1][0])) < 1.5:
        out.pop()
    return out


def fit_circle(xy):
    A = np.c_[2 * xy[:, 0], 2 * xy[:, 1], np.ones(len(xy))]
    sol = np.linalg.lstsq(A, (xy ** 2).sum(1), rcond=None)[0]
    return sol[:2]


def main() -> int:  # noqa: C901
    info = {}
    for model in MODELS:
        step = extract_step(model)
        solids = mesh_step(step)
        V = np.vstack([s[1] for s in solids])
        # axis: vendor models are built along one coordinate axis; it is the one across which the part is round
        # (the two other bounding-box extents equal: the diameter)
        ext = V.max(0) - V.min(0)
        k = int(np.argmin([abs(ext[(i + 1) % 3] - ext[(i + 2) % 3]) / max(ext) for i in range(3)]))
        axis = np.eye(3)[k]
        c = (V.max(0) + V.min(0)) / 2
        # axis through the centre of the largest circle: centre in the plane = mean of the outermost ring points
        u = np.cross(axis, [1, 0, 0] if abs(axis[0]) < 0.9 else [0, 1, 0]); u /= np.linalg.norm(u)
        v = np.cross(axis, u)
        P = V - c
        x, y, z = P @ u, P @ v, P @ axis
        rr = np.hypot(x, y)
        ring = rr > np.percentile(rr, 97)
        # least-squares circle centre of the ring points
        A = np.c_[2 * x[ring], 2 * y[ring], np.ones(ring.sum())]
        sol = np.linalg.lstsq(A, x[ring] ** 2 + y[ring] ** 2, rcond=None)[0]
        c = c + sol[0] * u + sol[1] * v
        P = V - c
        x, y, z = P @ u, P @ v, P @ axis
        rr = np.hypot(x, y)
        # output side = the end whose section is smaller (the flange spigot)
        zlo, zhi = z.min(), z.max()
        r_lo = rr[z < zlo + 1.0].max()
        r_hi = rr[z > zhi - 1.0].max()
        if r_lo > r_hi:
            axis, v, z = -axis, -v, -z
            zlo, zhi = z.min(), z.max()
        # frame: x = u, y = v (right-handed with axis), z from the output face
        R = np.stack([u, v, axis], 1)
        if np.linalg.det(R) < 0:
            v = -v
            R = np.stack([u, v, axis], 1)
        z0 = zlo
        out_solids = []
        for name, X, T in solids:
            q = (X - c) @ R
            q[:, 2] -= z0
            out_solids.append((name, q, T))
        # centre on the housing's bolt circle (the hole centres fix the axis to a few hundredths of a mm)
        M0 = C.MOTORS[model]
        hs = section_holes(out_solids, M0["mount"]["s"] + 0.4, M0["mount"]["pcd"])
        if len(hs) >= 6:
            off = fit_circle(np.asarray([h[4] for h in hs]))
            out_solids = [(n, q - np.array([off[0], off[1], 0.0]), T) for n, q, T in out_solids]
        Q = np.vstack([s[1] for s in out_solids])
        L = float(Q[:, 2].max())
        r_all = np.hypot(Q[:, 0], Q[:, 1])
        # turned section, largest radius per 0.5 mm
        bins = np.arange(0, L + 0.5, 0.5)
        sec = [float(r_all[(Q[:, 2] >= b) & (Q[:, 2] < b + 0.5)].max()) if ((Q[:, 2] >= b) & (Q[:, 2] < b + 0.5)).any()
               else 0.0 for b in bins]
        M = C.MOTORS[model]
        spig_len = M["profile"][0][1]
        face_s = M["mount"]["s"]
        # rotor solids: entirely on the output side of the mounting face and within the spigot radius (+1 mm)
        tags = []
        for name, q, T in out_solids:   # in front of the housing face and inside the flange: turns with the joint
            rq = np.hypot(q[:, 0], q[:, 1])
            rot = q[:, 2].min() < face_s - 0.5 and rq.max() <= M["profile"][0][0] / 2 + 1.0
            tags.append("rotor" if rot else "housing")
        # the holes the brackets bolt to, from the model itself
        mh = section_holes(out_solids, face_s + 0.4, M["mount"]["pcd"], skip_fasteners=True)
        fh = section_holes(out_solids, 0.4, M["flange"]["pcd"], skip_fasteners=True)
        pins = section_holes([x for x in out_solids if any(t in x[0] for t in ("110_Default", "JBAU"))],
                             face_s - 0.3, M["mount"]["pcd"], skip_fasteners=False)
        pin_ang = [h[0] for h in pins]

        def kinds(hs, pins=()):
            if not hs:
                return {}
            ds = np.array([h[2] for h in hs])
            common = float(np.median(ds))
            res = {"bolts": [], "other": []}
            for h in hs:
                if any(min(abs(h[0] - a), 360 - abs(h[0] - a)) < 1.5 for a in pins):
                    continue
                (res["bolts"] if abs(h[2] - common) < 0.3 else res["other"]).append(
                    {"deg": round(h[0], 2), "pcd": round(h[1], 2), "d": round(h[2], 2)})
            return res
        layout = {"mount_face_z": face_s, "mount": kinds(mh, pin_ang), "pins": [round(a, 2) for a in pin_ang],
                  "flange": kinds(fh)}
        # holes: circles of points on a face plane; angle histogram of vertices on the plane at the PCD radius
        def holes_on(zp, pcd, tol=0.25):
            sel = (np.abs(Q[:, 2] - zp) < tol) & (np.abs(r_all - pcd / 2) < 3.5)
            ang = np.degrees(np.arctan2(Q[sel, 1], Q[sel, 0])) % 360
            r_ = r_all[sel]
            # hole edge points sit at the PCD radius +- hole radius; cluster by angle
            if len(ang) == 0:
                return []
            order = np.sort(ang)
            groups, cur = [], [order[0]]
            for a in order[1:]:
                if a - cur[-1] < 1.5:
                    cur.append(a)
                else:
                    groups.append(cur)
                    cur = [a]
            groups.append(cur)
            if len(groups) > 1 and (groups[0][0] + 360 - groups[-1][-1]) < 1.5:
                groups[0] = [g - 360 for g in groups[-1]] + groups[0]
                groups.pop()
            cen = [float(np.mean(g)) % 360 for g in groups if len(g) >= 6]
            return sorted(round(a, 2) for a in cen)
        np.savez_compressed(VDIR / f"{model}.npz", **{f"v{i}": s[1].astype(np.float32) for i, s in enumerate(out_solids)},
                            **{f"f{i}": s[2].astype(np.int32) for i, s in enumerate(out_solids)},
                            names=np.asarray([s[0] for s in out_solids]), tags=np.asarray(tags))
        drawing = {"diameter": max(d for d, _ in M["profile"]), "length": sum(L_ for _, L_ in M["profile"])}
        info[model] = {"solids": len(out_solids), "rotor_solids": tags.count("rotor"),
                       "triangles": int(sum(len(s[2]) for s in out_solids)),
                       "length_mm": round(L, 2), "max_diameter_mm": round(2 * float(r_all.max()), 2),
                       "drawing_mm": drawing, "section_step_mm": 0.5, "section_r_mm": [round(x, 2) for x in sec],
                       "layout": layout,
                       "names": sorted({s[0] for s in out_solids})[:40]}
        print(f"{model:<8} solids {len(out_solids):>3} (rotor {tags.count('rotor')})  L {L:.2f} mm (drawing {drawing['length']})"
              f"  D {2 * r_all.max():.2f} mm (drawing {drawing['diameter']})  mount bolts {len(layout['mount'].get('bolts', []))}"
              f" pins {len(layout['pins'])} other {len(layout['mount'].get('other', []))} | flange bolts "
              f"{len(layout['flange'].get('bolts', []))} other {len(layout['flange'].get('other', []))}",
              flush=True)
    (VDIR / "vendor_motors.json").write_text(json.dumps(info, indent=1) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
