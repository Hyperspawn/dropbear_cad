"""The Actuator Lab's hardware section (public/actuators/lab/hardware.json + renders/) from the CAD work:
out/cad/redesign.json (what changed per motor slot), out/cad/fea/*.json (the printed parts' finite-element checks),
out/cad/sweep.json (moving parts through the recorded motions) and the renders.

    python tools/export_lab_hardware.py      (system Python: numpy, Pillow)
"""
from __future__ import annotations

import json
import re
from pathlib import Path

from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
import sys  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from paths import WEB as _WEB  # noqa: E402

WEB = _WEB / "public/actuators/lab"
GROUPS = [  # group, label, left-side slots, count on the robot
    ("hip_roll", "Hip roll", ["PG_left_leg_pitch"], 2),
    ("hip_yaw", "Hip yaw", ["PG_left_leg_roll"], 2),
    ("hip_pitch", "Hip pitch", ["LL_hip_joint"], 2),
    ("knee", "Knee", ["LL_knee_actuator_joint"], 2),
    ("ankle", "Ankle", ["LL_Revolute67", "LL_Revolute81"], 4),
    ("shoulder_pitch", "Shoulder pitch", ["LH_yaw"], 2),
    ("shoulder_roll", "Shoulder roll", ["LH_pitch"], 2),
    ("elbow", "Elbow", ["LH_elbow_joint"], 2),
]
RENDERS = [  # source, caption
    ("out/renders/mk16/hero.jpg", "Mk.16 panels on the final hardware"),
    ("out/renders/cad_closeups/shoulder.jpg", "Shoulder: X10-200 (orange) bolted by its back face; X8-120 (blue) in a new sleeve mount (amber)"),
    ("out/renders/cad_closeups/hip.jpg", "Hip: three X8-120s in re-made brackets (amber); re-machined aluminium in gold"),
    ("out/renders/cad_closeups/ankle.jpg", "Ankle: two X6-60s (green); the lower one sits 10 mm out on a printed standoff, clear of the long tie rod"),
    ("out/renders/cad_closeups/elbow.jpg", "Elbow: X8-120 on the elbow hanger; the X8 Pro twist above is kept"),
    ("out/renders/cad_closeups/knee.jpg", "Knee: X10-200 on the hip motor bracket's new ring"),
]
ALLOW = 25.0


def readable(part: str) -> str:
    s = re.sub(r"(_MIR\d*|_\d+|__\d+__\d+|__\d+_)+$", "", part)
    s = re.sub(r"_MIR\d*", "", s)
    s = s.replace("exal", "extrusion").replace("_", " ").replace("  ", " ").strip()
    return s[:1].upper() + s[1:]


def print_advice(r):
    """(advice text, verdict when printed as advised) for a printed part's result, from its print-orientation check
    (tools/fea_parts.py print_orientation): flat (layers parallel to the motor's face) unless another direction is
    clearly better."""
    pr = (r or {}).get("print")
    if not pr:
        return None, (r or {}).get("verdict", "not checked")
    flat_b, best_b = pr["flat_margin_bulk"], pr["best_margin_bulk"]
    if flat_b >= 0.9 * best_b:
        how, m, mp = "Print it flat (layers parallel to the motor's face)", flat_b, pr["flat_margin_peak"]
    else:
        how, m, mp = (f"Print it with the build axis {pr['best_from_motor_axis_deg']:.0f} degrees from the motor axis",
                      best_b, pr["best_margin_peak"])
    v = "ok" if m >= 2.0 and mp >= 1.5 else "hot spot" if m >= 2.0 else "weak" if m >= 1.0 else "fails"
    txt = (f"{how}: {m:.1f}x margin with the real stress directions (worst orientation {pr['worst_margin_bulk']:.1f}x). "
           f"The table's margins assume every layer crosses the load.")
    return txt, v


def main() -> int:
    red = json.loads((ROOT / "out/cad/redesign.json").read_text(encoding="utf-8"))
    slots = {s["joint"]: s for s in red["slots"]}
    fea = {}
    for f in (ROOT / "out/cad/fea").glob("*.json"):
        if f.name == "summary.json":
            continue
        r = json.loads(f.read_text(encoding="utf-8"))
        if "error" not in r:
            fea[(r["slot"], r["role"])] = r
    joints, n_printed, n_remach = [], 0, 0
    for gid, label, js, count in GROUPS:
        parts, remach, change = [], [], []
        motor = slots[js[0]]["motor"]
        for j in js:
            s = slots[j]
            mp, op = s.get("mount_part"), s.get("output_part")
            if mp and mp["class"] == "printed":
                r = fea.get((j, "mount"))
                adv, v_print = print_advice(r)
                off = s.get("ankle_b_offset_mm")
                parts.append(dict(part=readable(mp["part"]), role="mount",
                                  what=f"Mount ring ({mp['bolts']})" + (", reaching the old bracket through a 3 mm sleeve" if mp["sleeve"] else "")
                                  + (f"; moved {off:.0f} mm out with the motor on a printed standoff, clear of the 290 mm tie rod" if off else ""),
                                  motion_sf=r["motion"]["safety_factor_bulk"] if r else None,
                                  stall_sf=r["stall"]["safety_factor_bulk"] if r else None,
                                  motion_mpa=r["motion"]["vm_vol995_MPa"] if r else None,
                                  stall_mpa=r["stall"]["vm_vol995_MPa"] if r else None,
                                  verdict=v_print if r else "not checked", print=adv,
                                  mass_g=round(r["volume_cm3"] * 1.24) if r else None))
            if op and (op["class"] == "printed" or op.get("material")):
                r = fea.get((j, "output"))
                metal = op.get("material")
                adv, v_print = (None, r["verdict"] if r else "not checked") if metal else print_advice(r)
                parts.append(dict(part=readable(op["part"]) + (f" (machined {metal})" if metal else ""), role="output",
                                  what=((f"New crank machined from {metal} aluminium in the printed one's shape (the printed "
                                         f"one breaks under this motor's torque); the flange bolts straight to it "
                                         f"({op['bolts']})" + (f"; it moved {s['ankle_b_offset_mm']:.0f} mm out with its motor"
                                                               if s.get("ankle_b_offset_mm") else "")) if "Revolute" in j else
                                        (f"Hub machined from {metal} aluminium in the printed design's shape: it carries the whole "
                                         f"leg and PLA bolt holes bear too hard ({op['bolts']})")) if metal
                                  else f"Hub pad for the new output flange ({op['bolts']})",
                                  motion_sf=r["motion"]["safety_factor_bulk"] if r else None,
                                  stall_sf=r["stall"]["safety_factor_bulk"] if r else None,
                                  motion_mpa=r["motion"]["vm_vol995_MPa"] if r else None,
                                  stall_mpa=r["stall"]["vm_vol995_MPa"] if r else None,
                                  verdict=v_print if r else "not checked", print=adv,
                                  mass_g=(round(r["volume_cm3"] * (2.81 if metal else 1.24)) if r else None)))
            for m in s.get("remachine", []):
                txt = f"{readable(m['part'])}: {m['what']}"
                if txt not in remach:
                    remach.append(txt)
            cut = [readable(c["part"]) for c in s.get("cut", [])]
            if cut:
                change.append("cleared " + ", ".join(sorted(set(cut))[:3]).lower())
        mp = slots[js[0]].get("mount_part") or {}
        head = (f"New mount ring on the {readable(mp.get('part', '')).lower()}" if mp.get("class") == "printed"
                else f"{readable(mp.get('part', '')).capitalize()} re-machined for the new bolt circle")
        joints.append(dict(group=gid, label=label, motor=motor, count=count,
                           change=head + ("; " + "; ".join(sorted(set(change))) if change else ""),
                           parts=parts, remachine=remach))
        n_printed += len(parts) * (count // len(js))
        n_remach += len(remach) * (count // len(js))
    # moving parts
    sweep = None
    sp = ROOT / "out/cad/sweep.json"
    if sp.exists():
        sw = json.loads(sp.read_text(encoding="utf-8"))
        motions = len(sw["motions"])
        frames = sum(m["frames"] for m in sw["motions"].values())
        new = [p for p in sw["pairs"] if p["new_hw"] and (p["worst"] or {}).get("overlap_mm3", 0) > 5.0]
        worst = sorted(new, key=lambda p: -(p["worst"] or {}).get("overlap_mm3", 0))[:6]
        sweep = dict(motions=motions, frames=frames, new_hw_pairs=len(new),
                     worst=[dict(a=readable(p["a"].split("/", 1)[1]), b=readable(p["b"].split("/", 1)[1]),
                                 overlap_mm3=p["worst"]["overlap_mm3"], motion=p["worst"]["motion"]) for p in worst],
                     note=(f"Every part was posed with the simulator's body poses through all {motions} recorded motions "
                           f"({frames:,} frames; the ankle tie rods placed from their end points) and checked for parts "
                           f"passing into each other. The one new contact was at the ankle: the X6-60 driving ankle B is "
                           f"16 mm longer than the X8 Pro it replaces, and the 290 mm tie rod ran up to 5.7 mm into its back "
                           f"while walking. Fixed in the CAD: that motor, its crank and the top of the 210 mm rod moved "
                           f"10 mm outboard on a printed standoff (the 210 mm rod turns 2.7 degrees and keeps its length; "
                           f"the ankle then differs from the simulated one by at most 0.6 degrees of motor angle). It now "
                           f"clears the rod by 3.6 mm or more, with no new contact."))
    # renders
    (WEB / "renders").mkdir(parents=True, exist_ok=True)
    rends = []
    for src, cap in RENDERS:
        f = ROOT / src
        if not f.exists():
            continue
        im = Image.open(f).convert("RGB")
        w = 1400
        im = im.resize((w, int(im.height * w / im.width)))
        name = Path(src).parent.name + "_" + Path(src).stem + ".webp"
        im.save(WEB / "renders" / name, quality=82)
        rends.append(dict(src=f"/actuators/lab/renders/{name}", caption=cap))
    out = dict(
        summary=dict(printed_changed=n_printed, remachined=n_remach,
                     motors_from="MyActuator's 2D/3D files, 2026-09-20 releases",
                     arm_offset_mm=abs(next(iter(red.get("moved_bodies_mm", {}).values()), [0, 0, 0])[1]) or None),
        joints=joints, sweep=sweep, renders=rends,
        material="solid printed PLA (allowable 25 MPa, the strength across layers; about half the in-plane strength)",
        notes=[
            "Margins are the allowable over the stress 99.5 % of the part stays under, in the hardest load each part "
            "saw in any recorded motion and with its motor stalled at peak torque.",
            "Three kinds of part cannot stay printed and become machined 7075 aluminium in the same shape: the ankle "
            "cranks (with the X6-60's torque they bend far past PLA's strength, 102 to 129 MPa) and the hip-roll and "
            "hip-pitch hubs (they carry the whole leg; their bolt holes bear 23 to 29 MPa in PLA). They are checked "
            "against 7075 (yield / 1.5).",
            "Every printed part was also checked for print direction, with the real stress directions: across the "
            "layers PLA holds about 25 MPa in tension and 20 MPa in shear between layers, within a layer about 50 MPa. "
            "Printed as advised, every printed part has at least 3x, and at least 3.5x even printed the worst way. The "
            "weakest had been the hip-pitch motor's mount (1.2x on the conservative screen): its new ring had been cut "
            "back for the hip-yaw hub swinging twice the joint's real range. With the ring restored for the leg's real "
            "travel (measured in the CAD) it has 2.3x on that screen and 4.2x printed the worst way, for 7 g.",
            "Skateboard bearings (608): three leg pivots go past one bearing's static rating at their peaks, the knee "
            "linkage's two pivots and the foot pivot (2.1 to 2.4 kN in a lunge against 1.37 kN; about 0.45x at the "
            "95th percentile). The foot pivot has room for a second bearing (its boss 7 mm longer); the knee linkage's "
            "pin has 6 mm between its two bearings, so it needs a stronger bearing of the same size or a bigger pin. "
            "Every other bearing stays under 0.15x.",
            "The aluminium plates listed are re-machined for the new bolt circles and bores, not replaced.",
            "The table shows the left side; the right side was run too. Its elbow parts come out lower (the hub 1.7x "
            "across layers, 3.6x printed flat) because the simulator's right elbow binds and asks 1.8x the left's "
            "torque (two of its loop joints sit 2-5 mm off the pin they share in the CAD; the real elbow should not "
            "bind); its legs are at or above the left's margins.",
            "Bolt circles and pin positions come from the motors' official 3D models; check one motor on the bench "
            "before printing a set.",
        ])
    (WEB / "hardware.json").write_text(json.dumps(out, indent=1), encoding="utf-8")
    print("wrote", WEB / "hardware.json", len(joints), "joints", len(rends), "renders")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
