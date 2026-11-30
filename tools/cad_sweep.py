"""Moving-parts check of the new CAD robot (data/robot_final2): pose every part with the body poses the simulator
recorded (dropbear-wbc logs/web_motions/*/rollout.npz: the walker and 16 tracked motions, hw_final, 1 kg hands) and
find parts on different bodies that pass into each other.

Pairs already touching in the CAD's rest pose are the designed contacts (bearings in seats, bolted faces, pins): they
are only reported if they press more than 1 mm deeper during a motion. Any other pair that collides is reported with
its exact overlap volume (manifold boolean of the two posed parts) at its worst frame. The arm offset of the
shoulder-pitch redesign (out/cad/redesign.json moved_bodies_mm) is applied on top of the recorded poses: it is a
translation along the shoulder axis, fixed in the torso.

    python tools/cad_sweep.py [--step 2] [--data data/robot_final2]   -> out/cad/sweep.json, SWEEP.md
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402

MOTIONS = C.MOTIONS
EXACT_FRAMES = 12


def pose_mats(pos, quat_wxyz):
    T = np.tile(np.eye(4), (len(pos), 1, 1))
    T[:, :3, :3] = Rot.from_quat(quat_wxyz[:, [1, 2, 3, 0]]).as_matrix()
    T[:, :3, 3] = pos
    return T


def main() -> int:  # noqa: C901
    ap = argparse.ArgumentParser()
    ap.add_argument("--step", type=int, default=2)
    ap.add_argument("--data", default="data/robot_final2")
    ap.add_argument("--out", default="out/cad")
    ap.add_argument("--only", default=None, help="regex on 'body/part': sweep just these parts (with each other)")
    ap.add_argument("--motions", default=None, help="comma list of motion tags (default: all)")
    args = ap.parse_args()
    data = C.ROOT / args.data
    bodies, parts = C.load_parts(data, world=False)        # body-local meshes
    # the redesign record that goes with the data (a backup folder carries its own)
    rp = data / "redesign.json" if (data / "redesign.json").exists() else C.ROOT / "out/cad/redesign.json"
    red = json.loads(rp.read_text(encoding="utf-8"))
    moved = {b: np.asarray(d) / 1000.0 for b, d in red.get("moved_bodies_mm", {}).items()}
    changed = {k.split("/", 1)[1] for k in red["parts"]}
    for side in (red.get("ankle_b_offset") or {}).get("sides", {}).values():
        changed |= {c["part"] for c in side.get("cuts", [])} | {"motor_calf_exal_mount_2"}
    T_rest = {b: np.asarray(v["T_world"]) for b, v in bodies.items()}
    rods = C.RodPlacer(T_rest, red)          # tie rods from their end points, not the simulator's free spin
    from trimesh.collision import CollisionManager

    keys = [k for k in parts if not C.LEGACY.search(k[1])]
    if args.only:
        import re as _re
        keys = [k for k in keys if _re.search(args.only, f"{k[0]}/{k[1]}")]
    cm = CollisionManager()
    for i, k in enumerate(keys):
        cm.add_object(str(i), parts[k], transform=T_rest[k[0]])
    # designed contacts: colliding at the CAD rest pose (bodies on different links only)
    _, rest_pairs = cm.in_collision_internal(return_names=True)
    mated = {tuple(sorted((int(a), int(b)))) for a, b in rest_pairs if keys[int(a)][0] != keys[int(b)][0]}
    print(f"{len(keys)} parts, {len(mated)} designed contacts between links at rest", flush=True)
    found: dict[tuple, dict] = {}
    per_motion = {}
    for f in sorted(MOTIONS.glob("*/rollout.npz")):
        if args.motions and f.parent.name not in args.motions.split(","):
            continue
        z = np.load(f, allow_pickle=True)
        names = [str(x) for x in z["body_names"]]
        P, Q = z["body_pos_w"], z["body_quat_w"]
        idx = {n: i for i, n in enumerate(names)}
        root = idx.get("world", 0)
        R_root_rest = T_rest[names[root]][:3, :3] if names[root] in T_rest else np.eye(3)
        t0 = time.time()
        n_frames, hits_here = 0, 0
        for t in range(0, len(P), args.step):
            Ts = pose_mats(P[t], Q[t])
            Rr = Ts[root][:3, :3]
            TB = {}
            for b in bodies:
                if b not in idx:
                    TB[b] = T_rest[b]      # bodies the sim merged away: left at rest (none on the motor paths)
                    continue
                T = Ts[idx[b]].copy()
                if b in moved:
                    T[:3, 3] += Rr @ (R_root_rest.T @ moved[b])
                TB[b] = T
            rods.apply(TB)
            for i, k in enumerate(keys):
                cm.set_transform(str(i), TB[k[0]])
            _, pairs = cm.in_collision_internal(return_names=True)
            n_frames += 1
            for a, b in pairs:
                a, b = int(a), int(b)
                ka, kb = keys[a], keys[b]
                if ka[0] == kb[0]:
                    continue
                pk = tuple(sorted((a, b)))
                if pk in mated:
                    continue
                rec = found.setdefault(pk, {"a": f"{ka[0]}/{ka[1]}", "b": f"{kb[0]}/{kb[1]}", "frames": 0,
                                            "motions": {}, "new_hw": ka[1] in changed or kb[1] in changed
                                            or ka[1].startswith("ACT_") or kb[1].startswith("ACT_"),
                                            "hand": ka[1].startswith("aero_") or kb[1].startswith("aero_"),
                                            "worst": None})
                rec["frames"] += 1
                rec["motions"][f.parent.name] = rec["motions"].get(f.parent.name, 0) + 1
                rec.setdefault("_poses", []).append((f.parent.name, t, TB[ka[0]], TB[kb[0]]))
                hits_here += 1
        per_motion[f.parent.name] = {"frames": n_frames, "pair_hits": hits_here, "s": round(time.time() - t0, 1)}
        print(f"{f.parent.name:<14} {n_frames:>4} frames  {hits_here:>5} pair-frames  ({time.time() - t0:.0f} s)", flush=True)
    # exact overlap volumes for every colliding pair: at up to EXACT_FRAMES frames spread over all the frames it
    # collided in (the first contact of a motion is rarely the deepest)
    from manifold3d import Manifold, Mesh

    def solid(tm, T):
        v = (np.asarray(tm.vertices) @ T[:3, :3].T + T[:3, 3]) * 1000.0
        m = Manifold(Mesh(vert_properties=v.astype(np.float32), tri_verts=np.asarray(tm.faces, np.uint32)))
        return m if m.status().name == "NoError" else None

    for pk, rec in found.items():
        best = 0.0
        ka, kb = keys[pk[0]], keys[pk[1]]
        poses = rec.pop("_poses", [])
        pick = np.unique(np.linspace(0, len(poses) - 1, min(EXACT_FRAMES, len(poses))).round().astype(int)) if poses else []
        for motion, t, Ta, Tb in (poses[i] for i in pick):
            sa, sb = solid(parts[ka], Ta), solid(parts[kb], Tb)
            if sa is None or sb is None:
                continue
            v = (sa ^ sb).volume()
            if v > best:
                best = v
                rec["worst"] = {"motion": motion, "frame": int(t), "overlap_mm3": round(v, 2)}
    out = {"parts": len(keys), "designed_contacts": len(mated), "step": args.step, "motions": per_motion,
           "pairs": sorted(found.values(), key=lambda r: (-int(r["new_hw"]), -r["frames"]))}
    od = C.ROOT / args.out
    od.mkdir(parents=True, exist_ok=True)
    (od / "sweep.json").write_text(json.dumps(out, indent=1, default=str) + "\n", encoding="utf-8")
    new = [r for r in out["pairs"] if r["new_hw"]]
    print(f"\n{len(out['pairs'])} colliding pairs, {len(new)} involve the new hardware")
    for r in out["pairs"][:40]:
        w = r["worst"] or {}
        print(f"  {'NEW ' if r['new_hw'] else 'old '}{'hand ' if r['hand'] else ''}{r['a'][-40:]:<40} x {r['b'][-40:]:<40} "
              f"{r['frames']:>4} fr  {w.get('overlap_mm3', '?')} mm3  {list(r['motions'])[:4]}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
