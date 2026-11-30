"""usage: python tools/extract_usd.py [path/to/dropbear.usd] [out dir]   (needs usd-core: pip install usd-core)

Extract per-rigid-body hardware meshes (in body-local frames), rest transforms and joints from the Dropbear USD.

Output (data/robot/):
  bodies.json          body names, rest world transforms (4x4 row-major, column-vector convention), mass, part list
  joints.json          joints with body names, local frames, axis, limits, articulation flag
  mesh/<body>.npz      verts (N,3 float32, body-local metres), faces (M,3 int32), part_id (M int16), part names
"""
import sys, json, os
import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics  # type: ignore

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# the plant USD (dropbear-wbc's assets/dropbear.usd, SHA-256 45586414..., from its tools/fetch_assets.py)
SRC = sys.argv[1] if len(sys.argv) > 1 else os.path.join(_ROOT, "..", "dropbear-wbc", "assets", "dropbear.usd")
OUT = sys.argv[2] if len(sys.argv) > 2 else os.path.join(_ROOT, "data", "robot")
os.makedirs(os.path.join(OUT, "mesh"), exist_ok=True)


def gf_to_np(m):
    # USD uses row vectors: p' = p * M. Convert to column-vector convention: p' = M^T p.
    return np.array(m, dtype=np.float64).T


def triangulate(counts, indices):
    counts = np.asarray(counts, dtype=np.int64)
    indices = np.asarray(indices, dtype=np.int64)
    if np.all(counts == 3):
        return indices.reshape(-1, 3)
    tris = []
    off = 0
    for c in counts:
        for k in range(1, c - 1):
            tris.append((indices[off], indices[off + k], indices[off + k + 1]))
        off += c
    return np.array(tris, dtype=np.int64)


stage = Usd.Stage.Open(SRC)
xc = UsdGeom.XformCache()
bodies = {}
for prim in stage.Traverse():
    if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
        continue
    name = prim.GetName()
    Tb = gf_to_np(xc.GetLocalToWorldTransform(prim))
    Tb_inv = np.linalg.inv(Tb)
    vis = prim.GetChild("visuals")
    V, F, PID, parts = [], [], [], []
    voff = 0
    if vis:
        for p in Usd.PrimRange(vis, Usd.TraverseInstanceProxies()):
            if not p.IsA(UsdGeom.Mesh):
                continue
            mesh = UsdGeom.Mesh(p)
            pts = mesh.GetPointsAttr().Get()
            if not pts:
                continue
            Tm = gf_to_np(xc.GetLocalToWorldTransform(p))
            T = Tb_inv @ Tm
            v = np.asarray(pts, dtype=np.float64)
            v = v @ T[:3, :3].T + T[:3, 3]
            f = triangulate(mesh.GetFaceVertexCountsAttr().Get(), mesh.GetFaceVertexIndicesAttr().Get())
            if np.linalg.det(T[:3, :3]) < 0:
                f = f[:, ::-1]
            pname = p.GetParent().GetName()
            parts.append(pname)
            V.append(v.astype(np.float32)); F.append((f + voff).astype(np.int32))
            PID.append(np.full(len(f), len(parts) - 1, dtype=np.int16))
            voff += len(v)
    mass = prim.GetAttribute("physics:mass").Get() if prim.HasAttribute("physics:mass") else None
    com = prim.GetAttribute("physics:centerOfMass").Get() if prim.HasAttribute("physics:centerOfMass") else None
    bodies[name] = {"path": prim.GetPath().pathString, "T_world": Tb.tolist(), "mass": mass,
                    "com": list(com) if com is not None else None, "parts": parts,
                    "n_verts": int(voff), "n_faces": int(sum(len(f) for f in F))}
    if V:
        V = np.concatenate(V); F = np.concatenate(F); PID = np.concatenate(PID)
        np.savez_compressed(os.path.join(OUT, "mesh", name + ".npz"), verts=V, faces=F, part_id=PID,
                            parts=np.array(parts))
        lo, hi = V.min(0), V.max(0)
        bodies[name]["bbox_local"] = [lo.tolist(), hi.tolist()]
    print(f"{name:45s} parts={len(parts):3d} verts={voff:8d} mass={mass}")

joints = []
for prim in stage.Traverse():
    if not prim.IsA(UsdPhysics.Joint):
        continue
    j = UsdPhysics.Joint(prim)
    b0 = j.GetBody0Rel().GetTargets(); b1 = j.GetBody1Rel().GetTargets()
    d = {"name": prim.GetName(), "type": prim.GetTypeName().replace("Physics", "").replace("Joint", "").lower(),
         "body0": b0[0].name if b0 else None, "body1": b1[0].name if b1 else None,
         "exclude": bool(j.GetExcludeFromArticulationAttr().Get()),
         "pos0": list(map(float, j.GetLocalPos0Attr().Get())), "pos1": list(map(float, j.GetLocalPos1Attr().Get()))}
    q0 = j.GetLocalRot0Attr().Get(); q1 = j.GetLocalRot1Attr().Get()
    d["rot0"] = [float(q0.GetReal())] + [float(x) for x in q0.GetImaginary()]
    d["rot1"] = [float(q1.GetReal())] + [float(x) for x in q1.GetImaginary()]
    for cls in (UsdPhysics.RevoluteJoint, UsdPhysics.PrismaticJoint):
        if prim.IsA(cls):
            r = cls(prim)
            d["axis"] = r.GetAxisAttr().Get()
            lo, hi = r.GetLowerLimitAttr().Get(), r.GetUpperLimitAttr().Get()
            d["lower"] = None if lo is None or not np.isfinite(lo) else float(lo)
            d["upper"] = None if hi is None or not np.isfinite(hi) else float(hi)
    joints.append(d)

json.dump(bodies, open(os.path.join(OUT, "bodies.json"), "w"), indent=1)
json.dump(joints, open(os.path.join(OUT, "joints.json"), "w"), indent=1)
print("bodies", len(bodies), "joints", len(joints), "total faces", sum(b["n_faces"] for b in bodies.values()))
