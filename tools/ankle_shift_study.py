r"""How far must the ankle-B X6-60 move toward its output side (with its crank) to clear the 290 mm tie rod?

The 290 mm rod (driven by ankle motor A's crank) runs down past the back of ankle motor B. With the X6-60 (16 mm
longer than the X8 Pro it replaces) the rod reaches up to 7.7 mm into motor B's back in big ankle moves. This study
poses the rod with the simulator's recorded body poses (dropbear-wbc logs/web_motions, 17 motions) and, for motor B
shifted by 0..14 mm toward its output face, finds the smallest gap between the rod and the motor's turned profile
over every frame (negative = overlap). It also reports the price of the shift on the other rod: crank B moves out
with the motor, so the 210 mm rod's top end moves sideways by the same amount; with its ends unchanged otherwise the
rod tilts, and the linkage's rod-length relation changes by about shift^2 / (2 * 210 mm).

    python tools/ankle_shift_study.py        -> out/cad/ankle_shift.json, printed table
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402

MOTIONS = C.MOTIONS
SHIFTS_MM = [0, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22]
STEP = 2


def outline(motor_mesh_slot: np.ndarray):
    """The motor's real outline in the (z, r) half plane, from its official 3D model posed in the slot frame
    (z along the axis): the largest radius per 0.25 mm of z, plus its front and back faces. Returns (KD tree of
    outline points [m], z bins, R per bin)."""
    from scipy.spatial import cKDTree

    z = motor_mesh_slot[:, 2]
    r = np.hypot(motor_mesh_slot[:, 0], motor_mesh_slot[:, 1])
    edges = np.arange(z.min(), z.max() + 2.5e-4, 2.5e-4)
    idx = np.clip(np.digitize(z, edges) - 1, 0, len(edges) - 2)
    R = np.zeros(len(edges) - 1)
    np.maximum.at(R, idx, r)
    R = np.maximum.accumulate(R) * 0 + R                                   # keep as is (empty bins stay 0)
    for i in range(1, len(R)):                                            # fill empty bins from the left
        if R[i] == 0:
            R[i] = R[i - 1]
    zc = (edges[:-1] + edges[1:]) / 2
    pts = [np.c_[zc, R]]
    for zz, rr in ((zc[0], R[0]), (zc[-1], R[-1])):                        # end faces
        rs = np.arange(0, rr, 2.5e-4)
        pts.append(np.c_[np.full_like(rs, zz), rs])
    P = np.vstack(pts)
    return cKDTree(P), edges, R


def signed_gap(tree, edges, R, z, r):
    """Distance [m] from points (z, r) to the outline; negative inside the motor."""
    d, _ = tree.query(np.c_[z, r])
    i = np.digitize(z, edges) - 1
    ok = (i >= 0) & (i < len(R))
    inside = np.zeros(len(z), bool)
    inside[ok] = r[ok] < R[i[ok]]
    return np.where(inside, -d, d)


def main() -> int:
    # the geometry before the ankle-B move (tools/ankle_b_offset.py keeps it in data/robot_final2_pre_ankle_b)
    base = C.ROOT / "data/robot_final2_pre_ankle_b"
    if not base.exists():
        base = C.ROOT / "data/robot_final2"
    rp = base / "redesign.json" if (base / "redesign.json").exists() else C.ROOT / "out/cad/redesign.json"
    red_all = json.loads(rp.read_text(encoding="utf-8"))
    red = {s["joint"]: s for s in red_all["slots"]}
    bodies, parts = C.load_parts(base, world=False)
    placer = C.RodPlacer({b: np.asarray(v["T_world"]) for b, v in bodies.items()}, red_all)
    out = {"shifts_mm": SHIFTS_MM, "sides": {}}
    for side, rod_part in (("LL", "leftleg_290mm_tie_rod_v1_1"), ("RL", "rightleg_290mm_tie_rod_v1_1")):
        jn = f"{side}_Revolute81"
        slot = red[jn]
        calf = slot["stator_body"]
        rod_body = f"{side}_290mm_tie_rod_v1_1"
        V = np.asarray(parts[(rod_body, rod_part)].vertices)
        V = V[:: max(1, len(V) // 4000)]
        Tc_rest = np.asarray(bodies[calf]["T_world"])
        O = np.asarray(slot["frame"]["O_m"])
        R = np.asarray(slot["frame"]["R"])
        Ol = (np.linalg.inv(Tc_rest) @ np.append(O, 1))[:3]          # slot frame in the calf's body frame
        Rl = Tc_rest[:3, :3].T @ R
        M = np.asarray(parts[(calf, f"ACT_X6-60_{jn}")].vertices)            # the official model, calf frame
        tree, edges, Rz = outline((M - Ol) @ Rl)
        best: dict[int, tuple[float, str | None]] = {d: (np.inf, None) for d in SHIFTS_MM}   # min gap [mm], where
        per_motion = {}
        for f in sorted(MOTIONS.glob("*/rollout.npz")):
            z = np.load(f, allow_pickle=True)
            names = [str(x) for x in z["body_names"]]
            ic, ir = names.index(calf), names.index(rod_body)
            P, Q = z["body_pos_w"], z["body_quat_w"]
            rr_ = next(r for r in placer.rods if r["rod"] == rod_body)
            need = {calf, rod_body, rr_["tp"], rr_["bp"]}
            ii = {b: names.index(b) for b in need}
            gaps = {d: np.inf for d in SHIFTS_MM}
            worst_t = {d: -1 for d in SHIFTS_MM}
            for t in range(0, len(P), STEP):
                TB = {}
                for b, i in ii.items():
                    M4 = np.eye(4)
                    M4[:3, :3] = Rot.from_quat(Q[t, i][[1, 2, 3, 0]]).as_matrix()
                    M4[:3, 3] = P[t, i]
                    TB[b] = M4
                placer.apply(TB)                                          # the rod from its end points
                Rc = TB[calf][:3, :3]
                W = V @ TB[rod_body][:3, :3].T + TB[rod_body][:3, 3]     # rod points, world
                Lc = (W - P[t, ic]) @ Rc                                  # calf body frame
                q = (Lc - Ol) @ Rl                                        # slot frame: z along the motor axis
                near = np.abs(q[:, 2]) < 0.12
                if not near.any():
                    continue
                qq = q[near]
                rr = np.hypot(qq[:, 0], qq[:, 1])
                for d in SHIFTS_MM:
                    # the motor moves d toward its output face (-z), so the rod sits d further toward its back
                    g = float(signed_gap(tree, edges, Rz, qq[:, 2] + d / 1000.0, rr).min() * 1000)
                    if g < gaps[d]:
                        gaps[d] = g
                        worst_t[d] = t
                    if g < best[d][0]:
                        best[d] = (g, f"{f.parent.name}:{t}")
            per_motion[f.parent.name] = {d: round(float(gaps[d]), 2) for d in SHIFTS_MM}
            per_motion[f.parent.name]["worst_frame"] = {d: int(worst_t[d]) for d in SHIFTS_MM}
        out["sides"][side] = {
            "min_gap_mm": {d: round(float(best[d][0]), 2) for d in SHIFTS_MM},
            "where": {d: best[d][1] for d in SHIFTS_MM},
            "per_motion": per_motion,
            "rod_210_length_effect_mm": {d: round(d * d / (2 * 210.0), 3) for d in SHIFTS_MM},
            "rod_210_tilt_deg": {d: round(float(np.degrees(np.arctan(d / 210.0))), 2) for d in SHIFTS_MM},
        }
        print(side, "min gap rod-290 to X6-60 (mm) by shift:",
              {d: round(float(best[d][0]), 1) for d in SHIFTS_MM})
    (C.ROOT / "out/cad/ankle_shift.json").write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
