r"""Why the plant's right elbow binds (asks ~1.8x the left elbow's torque in the recorded motions).

The forearm (body `*_6mm_bearing__4__1`) hangs from the X8 Pro's housing by a forked rear hanger: two plates
(`*_elbow_rear_hanger__1__1` on Revolute41 / 125, `*_elbow_rear_hanger_1` on Revolute42 / 127). Their pivots on the
housing coincide (0.09 mm apart in the elbow's plane), so their pins in the forearm should be coaxial too; then the two
plates move as one link. In the USD they are not: the pins are 1.46 mm apart (left) and 3.06 mm (right). A four-bar with
two hangers that disagree only closes at the pose it was exported in; everywhere else the plates fight each other and the
elbow motor works against PhysX's loop constraints.

The CAD itself is right: both plates' bearing bores and the forearm's two 6 mm bearings (on `elbow_bridge_rear_1`) are
coaxial, the same on both sides. The USD's closure joints are not on them: every other elbow-loop joint sits on its
bearing's centre (0.00 mm), Revolute125 / 127 sit 2.3-4.7 mm off it (and Revolute123 0.6-0.8 mm). The fix is in the
plant: put both closures' anchors (local_pos0 on the plate, local_pos1 on the forearm) on that bearing axis.

Two measurements (all joint axes are along y, so the linkage is planar in x-z):
  kinematic   drive the linkage through +-40 deg of the elbow link (Revolute123) with plate A only, and read how far
              plate B's pin would have to stretch
  recorded    the gap PhysX leaves open at each closure (Revolute125, 127) in the 17 recorded motions

    python tools/elbow_fork_check.py        -> out/cad/elbow_fork.json, printed summary
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import brentq
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402

MOTIONS = C.MOTIONS


def rot2(v, t):
    c, s = np.cos(t), np.sin(t)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


def main() -> int:
    J = json.loads(C.FRAMES_JSON.read_text(encoding="utf-8"))["joints"]
    T = {b: np.asarray(v["T_world"]) for b, v in json.loads((C.DATA / "bodies.json").read_text(encoding="utf-8")).items()}
    _, parts = C.load_parts(C.DATA, world=True)
    out = {"sides": {}}
    for s in ("LH", "RH"):
        # every elbow-loop joint against the centre of the nearest small bearing in the CAD (in the elbow's plane)
        bear = [(p, (m.bounds[0] + m.bounds[1]) / 2) for (b, p), m in parts.items()
                if b.startswith(s) and "bearing" in p.lower() and (m.bounds[1] - m.bounds[0]).max() < 0.03]
        off = {}
        for n in ("Revolute32", "Revolute33", "Revolute123", "Revolute41", "Revolute42", "Revolute125", "Revolute127",
                  "Revolute44"):
            a = np.asarray(J[f"{s}_{n}"]["anchor0_w"])
            p_, c = min(bear, key=lambda pc: np.linalg.norm((pc[1] - a)[[0, 2]]))
            off[n] = {"bearing": p_, "offset_mm": round(float(np.linalg.norm((c - a)[[0, 2]]) * 1000), 2),
                      "bearing_centre_w": [round(float(x), 5) for x in c]}
        def p2(n):
            a = np.asarray(J[f"{s}_{n}"]["anchor0_w"])
            return np.array([a[0], a[2]])
        P123, P44, P41, P42, P125, P127 = (p2(n) for n in ("Revolute123", "Revolute44", "Revolute41", "Revolute42",
                                                           "Revolute125", "Revolute127"))
        LA, LB = np.linalg.norm(P125 - P41), np.linalg.norm(P127 - P42)
        kin = []
        for th in np.radians(np.arange(-40, 41, 5)):
            if abs(th) < 1e-9:
                kin.append([0.0, 0.0])
                continue
            q44 = P123 + rot2(P44 - P123, th)
            f = lambda phi: np.linalg.norm(q44 + rot2(P125 - P44, phi) - P41) - LA  # noqa: E731
            phis = np.linspace(-np.pi / 2, np.pi / 2, 721)
            v = [f(p) for p in phis]
            roots = [brentq(f, phis[i], phis[i + 1]) for i in range(len(phis) - 1) if v[i] * v[i + 1] < 0]
            phi = min(roots, key=abs)
            q127 = q44 + rot2(P127 - P44, phi)
            kin.append([round(float(np.degrees(th)), 1), round(float((np.linalg.norm(q127 - P42) - LB) * 1000), 3)])
        gaps = {"125": [], "127": []}
        q123 = []
        for f in sorted(MOTIONS.glob("*/rollout.npz")):
            z = np.load(f, allow_pickle=True)
            bn = [str(x) for x in z["body_names"]]
            jn = [str(x) for x in z["joint_names"]]
            P, Q = z["body_pos_w"], z["body_quat_w"]
            for n in gaps:
                j = J[f"{s}_Revolute{n}"]
                a = np.append(j["anchor0_w"], 1)
                w = []
                for b in (j["body0"], j["body1"]):
                    i = bn.index(b)
                    loc = (np.linalg.inv(T[b]) @ a)[:3]
                    R = Rot.from_quat(Q[:, i][:, [1, 2, 3, 0]]).as_matrix()
                    w.append(np.einsum("nij,j->ni", R, loc) + P[:, i])
                gaps[n].append(np.linalg.norm(w[0] - w[1], axis=1) * 1000)
            q123.append(np.degrees(z["joint_pos"][:, jn.index(f"{s}_Revolute123")]))
        g = {n: np.concatenate(v) for n, v in gaps.items()}
        q = np.concatenate(q123)
        out["sides"][s] = {
            "pin_offset_in_forearm_mm": round(float(np.linalg.norm(P127 - P125) * 1000), 2),
            "pivot_offset_on_housing_mm": round(float(np.linalg.norm(P42 - P41) * 1000), 2),
            "plate_lengths_mm": [round(float(LA * 1000), 2), round(float(LB * 1000), 2)],
            "plate_B_stretch_mm_by_link_angle": kin,
            "recorded_gap_mm": {n: {"p95": round(float(np.percentile(v, 95)), 2), "max": round(float(v.max()), 2)}
                                for n, v in g.items()},
            "Revolute123_range_deg": [round(float(q.min()), 1), round(float(q.max()), 1)],
            "anchor_vs_bearing": off,
        }
        o = out["sides"][s]
        print(f"{s}: pins {o['pin_offset_in_forearm_mm']} mm apart (pivots {o['pivot_offset_on_housing_mm']} mm); "
              f"plate B stretch at +30 / +40 deg {dict((a, b) for a, b in kin)[30.0]} / {dict((a, b) for a, b in kin)[40.0]} mm; "
              f"recorded gap p95 125 {o['recorded_gap_mm']['125']['p95']} / 127 {o['recorded_gap_mm']['127']['p95']} mm; "
              f"link range {o['Revolute123_range_deg']} deg; anchors off their bearing: "
              f"{ {n: v['offset_mm'] for n, v in off.items() if v['offset_mm'] > 0.1} } mm")
    (C.ROOT / "out/cad/elbow_fork.json").write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
