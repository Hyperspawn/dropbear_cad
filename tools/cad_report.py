"""out/cad/REPORT.md: the final-hardware CAD in one page, written from the data (tools/cad_redesign.py's
out/cad/redesign.json, tools/fea_parts.py's out/cad/fea/*.json, tools/cad_sweep.py's out/cad/sweep.json,
tools/fit_catalog.py's out/cad/fit_catalog.json).

    python tools/cad_report.py
"""
from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CAD = ROOT / "out/cad"


def main() -> int:
    red = json.loads((CAD / "redesign.json").read_text(encoding="utf-8"))
    fea = [json.loads(f.read_text(encoding="utf-8")) for f in sorted((CAD / "fea").glob("*__*.json"))]
    sweep = json.loads((CAD / "sweep.json").read_text(encoding="utf-8")) if (CAD / "sweep.json").exists() else None
    L = ["# Final hardware in the CAD: motor mounts, strength, moving parts", "",
         "Written by `tools/cad_report.py` from the data; method and decisions: `docs/CAD_FINAL_HARDWARE.md`.", ""]
    L += ["## Motor slots", "", "| Joint | Motor | Output face [mm] | Mount (bracket, bolts) | Driven part | Cut for clearance | Re-machined aluminium |",
          "|---|---|---|---|---|---|---|"]
    for s in sorted(red["slots"], key=lambda s: s["joint"]):
        mp, op = s.get("mount_part") or {}, s.get("output_part") or {}
        L.append(f"| {s['joint']} ({s['slot']}) | {s['motor']} | {s['output_face_mm']:+.1f} | "
                 f"{mp.get('part', '-')}{' (sleeve)' if mp.get('sleeve') else ''}: {mp.get('bolts', '')} | "
                 f"{op.get('part', '-')} ({op.get('class', '')}) | "
                 f"{', '.join(c['part'] for c in s['cut']) or '-'} | {', '.join(sorted({r['part'] for r in s['remachine']})) or '-'} |")
    moved = red.get("moved_bodies_mm", {})
    if moved:
        v = next(iter(moved.values()))
        L += ["", f"The shoulder-pitch X10-200 sits further out than the CAD motor; {len(moved)} arm bodies move with it "
                  f"(left arm {v} mm, a translation along the shoulder axis)."]
    if red.get("voxel_remeshed"):
        L += ["", "Parts rebuilt from 0.35 mm voxels (not closed solids in the CAD export): " + ", ".join(red["voxel_remeshed"])]
    L += ["", "## Parts under load (finite elements; solid PLA allowable 25 MPa, 7075-T6 335 MPa = yield / 1.5)", "",
          "Bulk = the stress 99.5 % of the part's volume stays under; peak = the highest element away from the "
          "supports and the loaded face. Margin = allowable / bulk.", "",
          "| Joint | Part | Material | Role | Loads (motion) | Motion bulk / peak [MPa] | Margin | Stall bulk / peak [MPa] | Margin | Over allowable [cm3] | Verdict | Printed flat / best (from the motor axis) |",
          "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in fea:
        if "error" in r:
            L.append(f"| {r['slot']} | {r['part']} | | {r['role']} | error: {r['error']} | | | | | | | |")
            continue
        ld = r["loads"]
        pr = r.get("print")
        ptxt = (f"{pr['flat_margin_bulk']:.1f}x / {pr['best_margin_bulk']:.1f}x ({pr['best_from_motor_axis_deg']:.0f} deg)"
                if pr else "-")
        L.append(f"| {r['slot']} | {r['part']} | {r.get('material', 'PLA')} | {r['role']} | {ld['M_ax_Nm']:.0f} N m, {ld['F_rad_N']:.0f} N radial, "
                 f"{ld['M_bend_Nm']:.0f} N m bending | {r['motion']['vm_vol995_MPa']:.1f} / {r['motion']['vm_MPa']:.1f} | "
                 f"{r['motion']['safety_factor_bulk']:.1f}x | {r['stall']['vm_vol995_MPa']:.1f} / {r['stall']['vm_MPa']:.1f} | "
                 f"{r['stall']['safety_factor_bulk']:.1f}x | {r['motion']['over_allow_cm3']:.2f} | {r['verdict']} | {ptxt} |")
    L += ["", "Peak = the highest element at least 2 mm from the supports and the load spider (no slivers): a rigid "
              "support puts an artificial spike in the next elements. Printed flat / best: the margin with the real "
              "stress directions when printed that way (across layers 25 MPa tension, 20 MPa shear; within a layer "
              "50 MPa); the bulk and verdict columns assume every layer crosses the load."]
    if sweep:
        still = {tuple(sorted((p["a"], p["b"]))) for p in sweep["pairs"] if "stand" in p["motions"]}
        new = [p for p in sweep["pairs"] if p["new_hw"]]
        big = [p for p in new if (p["worst"] or {}).get("overlap_mm3", 0) > 5]
        frames = sum(m["frames"] for m in sweep["motions"].values())
        L += ["", "## Moving parts (recorded motions)", "",
              f"{len(sweep['motions'])} motions, {frames} frames (every {sweep['step']}nd policy step), {sweep['parts']} parts. "
              f"Pairs on different bodies that overlap: {len(sweep['pairs'])}; with new or changed hardware: {len(new)}; "
              f"of those overlapping more than 5 mm3: {len(big)} ({sum(1 for p in big if tuple(sorted((p['a'], p['b']))) in still)} "
              f"already when standing: the simulator's joints sit slightly off the CAD).", "",
              "| Part | Part | New hardware | Frames | Worst overlap [mm3] | In | Also standing |", "|---|---|---|---|---|---|---|"]
        for p in sorted(sweep["pairs"], key=lambda p: (-int(p["new_hw"]), -p["frames"]))[:40]:
            w = p["worst"] or {}
            L.append(f"| {p['a']} | {p['b']} | {'yes' if p['new_hw'] else 'no'} | {p['frames']} | {w.get('overlap_mm3', 0) or 0:.0f} | "
                     f"{w.get('motion', '')} | {'yes' if tuple(sorted((p['a'], p['b']))) in still else 'no'} |")
        L += ["", "On the final design (ankle motor B moved out, the elbow cuff's fins trimmed). The ankle tie rods are "
                  "placed from their end points (`cadlib.RodPlacer`; in the simulator's recordings they spin freely about "
                  "their length), and each pair's overlap is measured at up to 12 frames spread over its contacts. What "
                  "remains: the bearing seats and the rods' ball ends (designed joints, also standing), and 1-2 frames of "
                  "the walking policy putting one foot through the other (the simulator has no foot-to-foot contact): "
                  "a policy matter, not the CAD."]
    ab = CAD / "ankle_b_offset.json"
    st = CAD / "ankle_shift.json"
    if ab.exists():
        o = json.loads(ab.read_text(encoding="utf-8"))
        L += ["", f"## Ankle motor B moved {o['delta_mm']:.0f} mm outboard (`tools/ankle_b_offset.py`)", "",
              "The ankle-B X6-60's back ran into the 290 mm tie rod while walking. Motor, 7075 crank, the sensor arm on "
              "its axis and the 210 mm rod's top move out along the motor axis; the printed plate is swept into a "
              "standoff. Tie rods are placed from their end points (`cadlib.RodPlacer`: the simulator spins them).", ""]
        if st.exists():
            s_ = json.loads(st.read_text(encoding="utf-8"))
            ks = [k for k in s_["shifts_mm"]]
            L += ["| Side | " + " | ".join(f"{k} mm" for k in ks) + " |", "|---" * (len(ks) + 1) + "|"]
            for side, d in s_["sides"].items():
                L.append(f"| {side} gap to the rod [mm] | " + " | ".join(f"{d['min_gap_mm'][str(k)]:.1f}" for k in ks) + " |")
            L += ["", "(smallest gap over 17 motions, the motor's real outline; negative = overlap)", ""]
        for side, d in o["sides"].items():
            L += [f"- {side}: " + "; ".join(d["log"]) + "; cut: " +
                  (", ".join(f"{c['part']} {c['removed_mm3']:.0f} mm3" for c in d["cuts"]) or "none") +
                  "; aluminium conflicts: " + (", ".join(c["part"] for c in d["conflicts"]) or "none")]
    for tag, title in (("ankle_before", "before the move"), ("ankle_after", "after the move")):
        af = CAD / tag / "sweep.json"
        if not af.exists():
            continue
        a = json.loads(af.read_text(encoding="utf-8"))
        same = [p for p in a["pairs"] if p["a"][:3] == p["b"][:3]]
        L += ["", f"### Ankle parts {title} ({len(a['motions'])} motions, worst of up to 12 frames per pair)", "",
              "| Part | Part | Frames | Worst overlap [mm3] | In |", "|---|---|---|---|---|"]
        for p in sorted(same, key=lambda p: -p["frames"]):
            w = p["worst"] or {}
            L.append(f"| {p['a']} | {p['b']} | {p['frames']} | {w.get('overlap_mm3', 0) or 0:.0f} | {w.get('motion', '')} |")
    if (CAD / "ankle_after").exists():
        L += ["", "Basis-to-bearing and rod-to-heel pairs are the bearing seats and the rods' ball ends (designed joints)."]
    lk = CAD / "ankle_b_linkage.json"
    if lk.exists():
        k = json.loads(lk.read_text(encoding="utf-8"))
        L += ["", "### The moved ankle against the simulated one (`tools/ankle_b_linkage.py`)", "",
              "Crank and foot where the simulator had them, every 2nd frame of the 17 motions. Mismatch = the moved "
              "rod's change of end-to-end length less the old one's; motor error = the motor angle that takes it up. "
              "Rod vs pin plane = the angle between the rod and the plane square to its crank pin (what the rod's top "
              "joint sees).", "",
              "| Rod | Rest length old / new [mm] | Mismatch p99 / max [mm] | Motor error p99 / max [deg] | "
              "Rod vs pin plane, old [deg] | New [deg] |", "|---|---|---|---|---|---|"]
        for rod, r in k["rods"].items():
            a = r["all"]
            L.append(f"| {rod} | {r['rest']['length_mm'][0]:.2f} / {r['rest']['length_mm'][1]:.2f} | "
                     f"{a['mismatch_mm']['p99']:.2f} / {a['mismatch_mm']['max']:.2f} | {a['motor_deg']['p99']:.2f} / "
                     f"{a['motor_deg']['max']:.2f} | {a['rod_vs_pin_plane_deg_old'][0]:+.1f} to "
                     f"{a['rod_vs_pin_plane_deg_old'][1]:+.1f} | {a['rod_vs_pin_plane_deg_new'][0]:+.1f} to "
                     f"{a['rod_vs_pin_plane_deg_new'][1]:+.1f} |")
        L += ["", "The 290 mm rods are unchanged (zero mismatch): their swing is what every rod-top joint already takes."]
    ef = CAD / "elbow_fork.json"
    if ef.exists():
        e = json.loads(ef.read_text(encoding="utf-8"))
        L += ["", "## Why the plant's right elbow binds (`tools/elbow_fork_check.py`)", "",
              "The forearm hangs on a forked rear hanger: two plates on one pivot, one pin into the forearm's two 6 mm "
              "bearings. The CAD's fork is coaxial; the USD's two closure joints are not.", "",
              "| Side | Closure pins apart [mm] | Revolute125 / 127 off the bearing axis [mm] | Plate B stretch at 30 deg "
              "[mm] | Recorded closure gap p95, 125 / 127 [mm] | Elbow link range [deg] |", "|---|---|---|---|---|---|"]
        for s_, d in e["sides"].items():
            st = dict((a, b) for a, b in d["plate_B_stretch_mm_by_link_angle"])
            L.append(f"| {s_} | {d['pin_offset_in_forearm_mm']:.2f} | {d['anchor_vs_bearing']['Revolute125']['offset_mm']:.2f}"
                     f" / {d['anchor_vs_bearing']['Revolute127']['offset_mm']:.2f} | {st[30.0]:+.2f} | "
                     f"{d['recorded_gap_mm']['125']['p95']:.2f} / {d['recorded_gap_mm']['127']['p95']:.2f} | "
                     f"{d['Revolute123_range_deg'][0]:.0f} to {d['Revolute123_range_deg'][1]:.0f} |")
        L += ["", "Fix in the plant: both closures' anchors on the forearm bearings' axis (the real elbows should not bind)."]
    bj = CAD / "bearings.json"
    if bj.exists():
        bd = json.loads(bj.read_text(encoding="utf-8"))
        L += ["", "## Bearings (`tools/bearing_check.py`; 608: C0 1.37 kN, C 3.45 kN)", "",
              "| Joint | Bearing | Count in the CAD | Peak radial [N] | 95th pct [N] | Peak axial [N] | Per bearing / C0 | Verdict |",
              "|---|---|---|---|---|---|---|---|"]
        for r in bd["joints"]:
            if "per_bearing_N" in r and r["F_rad_peak_N"] > 1:
                L.append(f"| {r['joint']} | {r['kind']} | {r['bearings']} | {r['F_rad_peak_N']:.0f} ({r['worst_motion']}) | "
                         f"{r['F_rad_p95_N']:.0f} | {r['F_ax_peak_N']:.0f} | {r['static_ratio']:.2f} | {r['verdict']} |")
        L += ["", "Loop joints of the linkages carry no measured force and are not listed. Revolute29 and 119 are the "
                  "knee four-bar's pivots, Revolute88 the foot's: two 608s per pivot (or a 6001 / 6201) keep their peaks "
                  "under the static rating."]
    (CAD / "REPORT.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    print("wrote", CAD / "REPORT.md")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
