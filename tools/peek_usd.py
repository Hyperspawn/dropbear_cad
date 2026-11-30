import os
os.environ.setdefault("OPENBLAS_NUM_THREADS", "4")   # numpy otherwise reserves about 1.5 GB of thread buffers per process
import sys
from pxr import Usd, UsdGeom, UsdPhysics
stage = Usd.Stage.Open(sys.argv[1])
root = stage.GetPrimAtPath(sys.argv[2])
maxd = int(sys.argv[3]) if len(sys.argv) > 3 else 4
n = 0
for p in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
    d = len(p.GetPath().pathString.split('/')) - len(root.GetPath().pathString.split('/'))
    if d > maxd:
        continue
    extra = ''
    if p.IsA(UsdGeom.Mesh):
        m = UsdGeom.Mesh(p)
        pts = m.GetPointsAttr().Get()
        extra = f" pts={len(pts) if pts else 0} purpose={UsdGeom.Imageable(p).ComputePurpose()}"
    apis = [a for a in p.GetAppliedSchemas()]
    print('  ' * d + p.GetName(), p.GetTypeName(), 'inst' if p.IsInstance() else '', 'proxy' if p.IsInstanceProxy() else '', apis if apis else '', extra)
    n += 1
    if n > 400:
        break
