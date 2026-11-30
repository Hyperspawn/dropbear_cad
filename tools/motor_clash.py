r"""Exact check, at the CAD rest pose, of every new motor (its official model, ACT_* parts) against every other part
of the robot: manifold booleans, overlap volume per pair. Complements tools/cad_sweep.py, which takes any pair touching
at rest as a designed contact (so a part that sits inside a motor from the start is not reported there).

    python tools/motor_clash.py [data dir]      -> out/cad/motor_overlaps.json, printed list
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402
import cad_redesign as R  # noqa: E402


def main() -> int:
    D = C.ROOT / (sys.argv[1] if len(sys.argv) > 1 else "data/robot_final2")
    bodies = json.loads((D / "bodies.json").read_text(encoding="utf-8"))
    parts = {}
    for b, info in bodies.items():
        f = D / "mesh" / f"{b}.npz"
        if not f.exists():
            continue
        z = np.load(f)
        T = np.asarray(info["T_world"])
        V = z["verts"].astype(np.float64) @ T[:3, :3].T + T[:3, 3]
        for i, n in enumerate(z["parts"]):
            n = str(n)
            if C.LEGACY.search(n):
                continue
            fi = z["faces"][z["part_id"] == i]
            if len(fi):
                parts[(b, n)] = (V * 1000.0, fi)

    def mf(k):
        V, F = parts[k]
        used = np.unique(F)
        rm = -np.ones(len(V), int)
        rm[used] = np.arange(len(used))
        return R.to_manifold(trimesh.Trimesh(V[used], rm[F], process=False))

    motors = sorted(k for k in parts if k[1].startswith("ACT_") and not k[1].endswith("_flange"))
    res = []
    for mk in motors:
        M = mf(mk)
        if M is None:
            print("not a solid:", mk)
            continue
        bb = np.asarray(M.bounding_box())
        lo, hi = bb[:3], bb[3:]
        for k, (V, F) in parts.items():
            if k == mk or k[1].startswith(mk[1] + "_"):
                continue
            vb = V[np.unique(F)]
            if (vb.max(0) < lo).any() or (vb.min(0) > hi).any():
                continue
            P = mf(k)
            if P is None:
                continue
            v = (M ^ P).volume()
            if v > 1.0:
                res.append({"motor": mk[1], "body": k[0], "part": k[1], "overlap_mm3": round(v, 1),
                            "class": C.classify(k[1])})
    res.sort(key=lambda r: -r["overlap_mm3"])
    (C.ROOT / "out/cad/motor_overlaps.json").write_text(json.dumps(res, indent=1) + "\n", encoding="utf-8")
    print(f"{len(motors)} motors; {len(res)} overlapping parts")
    for r in res:
        print(r)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
