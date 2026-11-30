"""Are the skateboard bearings strong enough? Every 8 x 22 mm ball bearing (608, the BOM's "8x22 mm", 12 in the
pelvis and 36 in the legs) in the CAD, matched to the joint it carries, against the force that joint transmitted in
the 17 recorded motions (dropbear-wbc logs/web_motions: hw_final, 1 kg hands).

A bearing belongs to the joint whose anchor lies on its bore axis within 25 mm (the 6 mm arm bearings likewise).
The force is the PhysX incoming joint force of the joint's child link (child frame, z = the joint axis): radial =
the force across the axis, axial = along it, shared equally by the joint's bearings. Joints closing a linkage loop
are outside the articulation and have no measured force: they are listed, not rated.

Ratings (608-2RS, typical catalogue): dynamic C = 3.45 kN, static C0 = 1.37 kN; axial load kept under 0.5 C0.
Peak radial load per bearing over C0 above 1 means the races dent (brinelling) at that peak.

    python tools/bearing_check.py      -> out/cad/bearings.json, printed table
"""
from __future__ import annotations

import json
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402

FRAMES = C.FRAMES_JSON
MOTIONS = C.MOTIONS
RATING = {"608": {"C": 3450.0, "C0": 1370.0}, "6mm": {"C": 2600.0, "C0": 1050.0}}   # 626-2RS assumed for the 6 mm bores


def main() -> int:  # noqa: C901
    frames = json.loads(FRAMES.read_text(encoding="utf-8"))["joints"]
    red = json.loads((C.ROOT / "out/cad/redesign.json").read_text(encoding="utf-8"))
    moved = {b: np.asarray(v) / 1000.0 for b, v in red.get("moved_bodies_mm", {}).items()}
    bodies, parts = C.load_parts(C.ROOT / "data/robot_final2")
    bear = []
    for (b, p), m in parts.items():
        kind = "608" if re.search(r"skateboard_bearing", p) else "6mm" if re.search(r"6mm_bearing", p) else None
        if not kind:
            continue
        v = np.asarray(m.vertices)
        c = v.mean(0)
        w, E = np.linalg.eigh(np.cov((v - c).T))
        k = int(np.argmax([abs(w[i] - np.mean(np.delete(w, i))) for i in range(3)]))
        bear.append((b, p, kind, c, E[:, k]))
    # joints with their anchors (the arm offset applied)
    J = []
    for n, j in frames.items():
        a = np.asarray(j["anchor0_w"]) + moved.get(j.get("body0"), 0.0)
        ax = np.asarray(j.get("axis0_w") or [0, 0, 1.0], float)
        J.append((n, a, ax / (np.linalg.norm(ax) or 1), j))
    per_joint: dict[str, dict] = {}
    unmatched = []
    for b, p, kind, c, ax in bear:
        best = None
        for n, a, jax, j in J:
            if b not in (j.get("body0"), j.get("body1")):
                continue
            d = a - c
            off = np.linalg.norm(d - (d @ ax) * ax)          # distance from the bearing's axis
            if off < 6e-3 and abs(d @ ax) < 0.06 and abs(abs(ax @ jax) - 1) < 0.05:
                if best is None or abs(d @ ax) < best[0]:
                    best = (abs(d @ ax), n)
        if best:
            per_joint.setdefault(best[1], {"bearings": [], "kind": kind})["bearings"].append(f"{b}/{p}")
        else:
            unmatched.append(f"{b}/{p}")
    # peak joint forces over the motions
    peak: dict[str, dict] = {}
    for f in sorted(MOTIONS.glob("*/telemetry.npz")):
        z = np.load(f, allow_pickle=True)
        names = [str(x) for x in z["link_names"]]
        w = z["link_wrench"]
        for jn in per_joint:
            child = frames[jn]["body1"]
            if child not in names:
                continue
            Fv = w[:, names.index(child), :3]
            fr, fa = np.linalg.norm(Fv[:, :2], axis=1), np.abs(Fv[:, 2])
            cur = peak.setdefault(jn, {"F_rad": 0.0, "F_ax": 0.0, "motion_rad": "", "p95_rad": 0.0})
            if fr.max() > cur["F_rad"]:
                cur["F_rad"], cur["motion_rad"] = float(fr.max()), f.parent.name
            cur["F_ax"] = max(cur["F_ax"], float(fa.max()))
            cur["p95_rad"] = max(cur["p95_rad"], float(np.percentile(fr, 95)))
    rows = []
    for jn, d in sorted(per_joint.items()):
        n = len(d["bearings"])
        rt = RATING[d["kind"]]
        j = frames[jn]
        pk = peak.get(jn)
        row = {"joint": jn, "kind": d["kind"], "bearings": n, "excluded": bool(j.get("excluded")),
               "parts": d["bearings"]}
        if pk and not j.get("excluded"):
            per = pk["F_rad"] / n
            row.update(F_rad_peak_N=round(pk["F_rad"], 1), F_ax_peak_N=round(pk["F_ax"], 1),
                       F_rad_p95_N=round(pk["p95_rad"], 1), worst_motion=pk["motion_rad"],
                       per_bearing_N=round(per, 1), static_ratio=round(per / rt["C0"], 2),
                       axial_ratio=round(pk["F_ax"] / n / (0.5 * rt["C0"]), 2),
                       verdict="over" if per > rt["C0"] else "tight" if per > 0.6 * rt["C0"] else "ok")
        else:
            row.update(verdict="loop joint: not measured")
        rows.append(row)
    out = {"ratings": RATING, "joints": rows, "unmatched": unmatched,
           "note": "PhysX incoming joint force of the child link, shared equally by the joint's bearings"}
    (C.ROOT / "out/cad/bearings.json").write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")
    for r in rows:
        if "per_bearing_N" in r:
            print(f"{r['joint']:<28} {r['kind']:<4} x{r['bearings']}  peak {r['F_rad_peak_N']:>7.0f} N radial "
                  f"({r['worst_motion']}), p95 {r['F_rad_p95_N']:>6.0f}, axial {r['F_ax_peak_N']:>6.0f}  "
                  f"per bearing {r['per_bearing_N']:>6.0f} N = {r['static_ratio']:.2f} C0  {r['verdict']}")
        else:
            print(f"{r['joint']:<28} {r['kind']:<4} x{r['bearings']}  {r['verdict']}")
    print("unmatched bearings:", len(unmatched), unmatched[:6])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
