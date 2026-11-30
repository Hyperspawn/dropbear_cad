"""Dump the structure of the Dropbear USD: rigid bodies, joints (axis, limits, bodies), mesh counts."""
import os
os.environ.setdefault("OPENBLAS_NUM_THREADS", "4")   # numpy otherwise reserves about 1.5 GB of thread buffers per process
import sys, json, collections
from pxr import Usd, UsdGeom, UsdPhysics, Gf

path = sys.argv[1]
out = sys.argv[2]
stage = Usd.Stage.Open(path)
info = {
    "upAxis": UsdGeom.GetStageUpAxis(stage),
    "metersPerUnit": UsdGeom.GetStageMetersPerUnit(stage),
    "defaultPrim": stage.GetDefaultPrim().GetPath().pathString if stage.GetDefaultPrim() else None,
}
bodies, joints = [], []
type_count = collections.Counter()
xcache = UsdGeom.XformCache()
for prim in stage.Traverse():
    type_count[prim.GetTypeName()] += 1
    if prim.HasAPI(UsdPhysics.RigidBodyAPI):
        nmesh = 0; npts = 0
        for p in Usd.PrimRange(prim):
            if p.IsA(UsdGeom.Mesh):
                nmesh += 1
                pts = UsdGeom.Mesh(p).GetPointsAttr().Get()
                npts += len(pts) if pts else 0
        m = xcache.GetLocalToWorldTransform(prim)
        t = m.ExtractTranslation()
        mass = prim.GetAttribute("physics:mass").Get() if prim.HasAttribute("physics:mass") else None
        bodies.append({"path": prim.GetPath().pathString, "meshes": nmesh, "points": npts,
                       "pos": [round(v, 4) for v in t], "mass": mass})
    if prim.IsA(UsdPhysics.Joint):
        j = UsdPhysics.Joint(prim)
        b0 = [str(t) for t in j.GetBody0Rel().GetTargets()]
        b1 = [str(t) for t in j.GetBody1Rel().GetTargets()]
        d = {"path": prim.GetPath().pathString, "type": prim.GetTypeName(), "body0": b0, "body1": b1,
             "excludeFromArticulation": j.GetExcludeFromArticulationAttr().Get(),
             "enabled": j.GetJointEnabledAttr().Get()}
        lp0 = j.GetLocalPos0Attr().Get(); lp1 = j.GetLocalPos1Attr().Get()
        lr0 = j.GetLocalRot0Attr().Get(); lr1 = j.GetLocalRot1Attr().Get()
        d["localPos0"] = [round(v, 5) for v in lp0] if lp0 is not None else None
        d["localPos1"] = [round(v, 5) for v in lp1] if lp1 is not None else None
        d["localRot0"] = [round(lr0.GetReal(), 5)] + [round(v, 5) for v in lr0.GetImaginary()] if lr0 is not None else None
        d["localRot1"] = [round(lr1.GetReal(), 5)] + [round(v, 5) for v in lr1.GetImaginary()] if lr1 is not None else None
        if prim.IsA(UsdPhysics.RevoluteJoint):
            r = UsdPhysics.RevoluteJoint(prim)
            d["axis"] = r.GetAxisAttr().Get(); d["lower"] = r.GetLowerLimitAttr().Get(); d["upper"] = r.GetUpperLimitAttr().Get()
        if prim.IsA(UsdPhysics.PrismaticJoint):
            r = UsdPhysics.PrismaticJoint(prim)
            d["axis"] = r.GetAxisAttr().Get(); d["lower"] = r.GetLowerLimitAttr().Get(); d["upper"] = r.GetUpperLimitAttr().Get()
        joints.append(d)
info["types"] = dict(type_count)
info["bodies"] = bodies
info["joints"] = joints
json.dump(info, open(out, "w"), indent=1)
print("upAxis", info["upAxis"], "mpu", info["metersPerUnit"], "default", info["defaultPrim"])
print("types", dict(type_count))
print("bodies", len(bodies), "joints", len(joints))
for b in bodies:
    print(f"  B {b['path']:70s} meshes={b['meshes']:4d} pts={b['points']:8d} pos={b['pos']} mass={b['mass']}")
for j in joints:
    print(f"  J {j['type'][7:]:10s} {j['path'].split('/')[-1]:28s} {j['body0'][0].split('/')[-1] if j['body0'] else '-':28s}-> {j['body1'][0].split('/')[-1] if j['body1'] else '-':28s} ax={j.get('axis')} lim=[{j.get('lower')},{j.get('upper')}] excl={j['excludeFromArticulation']}")
