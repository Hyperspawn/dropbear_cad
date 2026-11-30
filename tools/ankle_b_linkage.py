r"""Does moving ankle motor B 10 mm outboard (tools/ankle_b_offset.py) change the ankle the simulator trained on, and
what must the 210 mm rod's top joint take?

The simulator's plant keeps the old geometry. On the robot the crank pin sits 10 mm further out along the motor axis
and the 210 mm rod was lengthened by 0.01-0.02 mm so the linkage is the same AT REST. In other poses the two differ a
little. For every recorded frame (dropbear-wbc logs/web_motions, 17 motions) this takes the crank and the foot where
the simulator had them and measures:

  rod-length mismatch   |pin - ball| in the moved geometry minus its rest length, less the same in the old geometry
                        (the simulator's own loop error cancels): how far the moved linkage disagrees with the
                        simulated one at the simulator's motor angle
  motor angle error     that mismatch divided by d|pin - ball| / d(crank angle): the motor angle that puts the foot
                        where the simulator put it
  top-joint swing       the angle between the rod and the plane square to the crank pin, minus its rest value: what
                        a pin eye at the rod's top must tolerate (a rod-end bearing takes it in its misalignment)

The 290 mm rod (unchanged, the same pin-and-ball linkage today) is measured too, as the reference.

    python tools/ankle_b_linkage.py        -> out/cad/ankle_b_linkage.json, printed table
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
STEP = 2


def main() -> int:
    red = json.loads((C.ROOT / "out/cad/redesign.json").read_text(encoding="utf-8"))
    fr = json.loads(C.FRAMES_JSON.read_text(encoding="utf-8"))["joints"]
    bodies = json.loads((C.ROOT / "data/robot_final2/bodies.json").read_text(encoding="utf-8"))
    T_rest = {b: np.asarray(v["T_world"]) for b, v in bodies.items()}
    out = {"motions": [], "rods": {}}
    files = sorted(MOTIONS.glob("*/rollout.npz"))
    out["motions"] = [f.parent.name for f in files]
    for side in ("LL", "RL"):
        slot = next(s for s in red["slots"] if s["joint"] == f"{side}_Revolute81")
        d_b = -np.asarray(slot["frame"]["R"])[:, 2] * slot.get("ankle_b_offset_mm", 0.0) / 1000.0
        for rod, (jt, jb, jm, off) in {f"{side}_210mm_tie_rod_v1_1": (f"{side}_Revolute111", f"{side}_Revolute115",
                                                                      f"{side}_Revolute81", d_b),
                                       f"{side}_290mm_tie_rod_v1_1": (f"{side}_Revolute112", f"{side}_Revolute117",
                                                                      f"{side}_Revolute67", np.zeros(3))}.items():
            tp, bp = fr[jt]["body0"], fr[jb]["body1"]
            Tt, Tb = T_rest[tp], T_rest[bp]
            inv_t, inv_b = np.linalg.inv(Tt), np.linalg.inv(Tb)
            top0 = np.asarray(fr[jt]["anchor0_w"])
            bot0 = np.asarray(fr[jb]["anchor0_w"])
            lt_old = (inv_t @ np.append(top0, 1))[:3]
            lt_new = (inv_t @ np.append(top0 + off, 1))[:3]
            lb = (inv_b @ np.append(bot0, 1))[:3]
            la = Tt[:3, :3].T @ np.asarray(fr[jt]["axis0_w"], float)               # pin axis, crank frame
            lo = (inv_t @ np.append(np.asarray(fr[jm]["anchor0_w"]), 1))[:3]         # a point on the motor axis
            L_old, L_new = np.linalg.norm(top0 - bot0), np.linalg.norm(top0 + off - bot0)
            a0 = np.asarray(fr[jt]["axis0_w"], float)
            beta0_old = np.degrees(np.arcsin(((top0 - bot0) / L_old) @ a0))
            beta0_new = np.degrees(np.arcsin(((top0 + off - bot0) / L_new) @ a0))
            res = {"rest": {"length_mm": [round(float(L_old) * 1000, 2), round(float(L_new) * 1000, 2)],
                            "rod_vs_pin_plane_deg": [round(float(beta0_old), 2), round(float(beta0_new), 2)]},
                   "per_motion": {}}
            agg = {"mismatch_mm": [], "motor_deg": [], "swing_old": [], "swing_new": []}
            for f in files:
                z = np.load(f, allow_pickle=True)
                names = [str(x) for x in z["body_names"]]
                it, ib = names.index(tp), names.index(bp)
                P, Q = z["body_pos_w"][::STEP], z["body_quat_w"][::STEP]
                Rt = Rot.from_quat(Q[:, it][:, [1, 2, 3, 0]]).as_matrix()
                Rb = Rot.from_quat(Q[:, ib][:, [1, 2, 3, 0]]).as_matrix()
                pt_o = np.einsum("nij,j->ni", Rt, lt_old) + P[:, it]
                pt_n = np.einsum("nij,j->ni", Rt, lt_new) + P[:, it]
                pb = np.einsum("nij,j->ni", Rb, lb) + P[:, ib]
                ax = np.einsum("nij,j->ni", Rt, la)
                org = np.einsum("nij,j->ni", Rt, lo) + P[:, it]
                vo, vn = pt_o - pb, pt_n - pb
                lo_, ln_ = np.linalg.norm(vo, axis=1), np.linalg.norm(vn, axis=1)
                mism = (ln_ - L_new) - (lo_ - L_old)                                    # m
                # d|pin - ball| / d(theta) = u . (axis x (pin - axis point))
                dl = np.einsum("ni,ni->n", vn / ln_[:, None], np.cross(ax, pt_n - org))   # m / rad
                mdeg = np.degrees(mism / np.where(np.abs(dl) < 1e-4, np.nan, dl))
                so = np.degrees(np.arcsin(np.einsum("ni,ni->n", vo / lo_[:, None], ax))) - beta0_old
                sn = np.degrees(np.arcsin(np.einsum("ni,ni->n", vn / ln_[:, None], ax))) - beta0_new
                res["per_motion"][f.parent.name] = {
                    "mismatch_mm_max": round(float(np.nanmax(np.abs(mism)) * 1000), 3),
                    "motor_deg_max": round(float(np.nanmax(np.abs(mdeg))), 3),
                    "swing_deg": [round(float(sn.min()), 2), round(float(sn.max()), 2)]}
                agg["mismatch_mm"].append(np.abs(mism) * 1000)
                agg["motor_deg"].append(np.abs(mdeg))
                agg["swing_old"].append(so)
                agg["swing_new"].append(sn)
            mm = np.concatenate(agg["mismatch_mm"])
            md = np.concatenate(agg["motor_deg"])
            so, sn = np.concatenate(agg["swing_old"]), np.concatenate(agg["swing_new"])
            res["all"] = {"frames": int(len(mm)),
                          "mismatch_mm": {"p99": round(float(np.nanpercentile(mm, 99)), 3), "max": round(float(np.nanmax(mm)), 3)},
                          "motor_deg": {"p99": round(float(np.nanpercentile(md, 99)), 3), "max": round(float(np.nanmax(md)), 3)},
                          "swing_deg_old": [round(float(so.min()), 2), round(float(so.max()), 2)],
                          "swing_deg_new": [round(float(sn.min()), 2), round(float(sn.max()), 2)],
                          "swing_deg_new_p1_p99": [round(float(np.percentile(sn, 1)), 2), round(float(np.percentile(sn, 99)), 2)],
                          # what a pin eye bored square to the rod sees: the rod's angle to the pin's plane, absolute
                          "rod_vs_pin_plane_deg_old": [round(float(beta0_old + so.min()), 2), round(float(beta0_old + so.max()), 2)],
                          "rod_vs_pin_plane_deg_new": [round(float(beta0_new + sn.min()), 2), round(float(beta0_new + sn.max()), 2)],
                          "worst_misalignment_deg": [round(float(np.abs(beta0_old + so).max()), 2),
                                                     round(float(np.abs(beta0_new + sn).max()), 2)]}
            out["rods"][rod] = res
            a = res["all"]
            print(f"{rod:<24} rest {res['rest']['length_mm']} mm, rod vs pin plane {res['rest']['rod_vs_pin_plane_deg']} deg | "
                  f"mismatch p99 {a['mismatch_mm']['p99']} max {a['mismatch_mm']['max']} mm | motor p99 {a['motor_deg']['p99']} "
                  f"max {a['motor_deg']['max']} deg | rod vs pin plane old {a['rod_vs_pin_plane_deg_old']} new "
                  f"{a['rod_vs_pin_plane_deg_new']} deg (worst {a['worst_misalignment_deg']})")
    (C.ROOT / "out/cad/ankle_b_linkage.json").write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
