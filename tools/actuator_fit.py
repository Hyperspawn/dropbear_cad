"""Actuator fit check: put the final build's motors (dropbear-wbc docs/ACTUATORS.md section 1) into the CAD robot and
measure what each new motor body would run into.

For every motor joint the CAD motor parts are found by name (RMD*/Stator/Rotor parts whose centre lies on the joint
axis). Each new motor is a solid cylinder of its datasheet diameter x length on the same axis, with its output face
where the old motor's output face is (so the driven part stays put) and its body growing back toward the old stator
side. A part "collides" where its vertices or triangle centres fall inside the new cylinder but outside the old motor's
envelope (0.5 mm tolerance), so only NEW interference is reported. Rest pose only; the joint ranges are not swept.

Writes out/actuators/fit.json (per motor: old and new envelope, the parts hit and how deep) and
out/actuators/new_motors.npz (one cylinder mesh per motor, world frame) for rendering.

    python tools/actuator_fit.py
"""
from __future__ import annotations

import json
import re
from pathlib import Path

import numpy as np

from paths import FRAMES_JSON  # noqa: E402  (tools/ is on sys.path when run as a script)

ROOT = Path(__file__).resolve().parents[1]
BODIES = ROOT / "data/robot/bodies.json"
MESH = ROOT / "data/robot/mesh"
FRAMES = FRAMES_JSON

OUT = ROOT / "out/actuators"

# datasheet housing diameter x overall length [mm] (hyperspawn-web data/actuators/datasheets/myactuator/*.json)
MOTORS = {
    "X8-120": (96.0, 76.0), "X10-200": (124.0, 63.5), "X6-60": (80.0, 67.5), "X8-150": (96.0, 71.0),
    "X8 Pro": (98.0, 51.0), "X10 1:7": (122.0, 53.0), "X10-S2 (CAD)": (122.0, 74.0), "CEM-60": (100.0, 56.0),
}
CANDIDATES = ("X8 Pro", "X10 1:7", "CEM-60", "X6-60", "X8-150", "X8-120", "X10-200")
"""Every motor tried in every slot (the fit table in fit.json); the final pick is SLOTS' second field."""
SLOTS = {  # joint suffix -> (readable name, final motor, motor on the robot today)
    "leg_pitch": ("hip roll", "X8-120", None),
    "leg_roll": ("hip yaw", "X8-120", "X10 1:7"),
    "hip_joint": ("hip pitch", "X8-120", "CEM-60"),
    "knee_actuator_joint": ("knee", "X10-200", "CEM-60"),
    "Revolute67": ("ankle A", "X6-60", "X8 Pro"),
    "Revolute81": ("ankle B", "X6-60", "X8 Pro"),
    "yaw": ("shoulder pitch", "X10-200", "X10 1:7"),
    "pitch": ("shoulder roll", "X8-120", "X8 Pro"),
    "roll": ("upper-arm twist", "X8 Pro", "X8 Pro"),
    "elbow_joint": ("elbow", "X10-200", "X8 Pro"),
    "wrist_roll": ("wrist roll", "X8 Pro", "X8 Pro"),
}
MOTOR_JOINTS = (
    [f"PG_{s}_leg_{j}" for s in ("left", "right") for j in ("pitch", "roll")]
    + [f"{p}_{j}" for p in ("LL", "RL") for j in ("hip_joint", "knee_actuator_joint", "Revolute67", "Revolute81")]
    + [f"{p}_{j}" for p in ("LH", "RH") for j in ("yaw", "pitch", "roll", "elbow_joint", "wrist_roll")]
)
MOTOR_PART = re.compile(r"RMD|Stator|Rotor|Rotot", re.I)
TOL = 0.0005


def load_world():
    """Every (body, part) -> world-frame vertices and triangle centres."""
    bodies = json.loads(BODIES.read_text(encoding="utf-8"))
    parts = {}
    for b, info in bodies.items():
        f = MESH / f"{b}.npz"
        if not f.exists():
            continue
        z = np.load(f)
        T = np.asarray(info["T_world"])
        v = z["verts"] @ T[:3, :3].T + T[:3, 3]
        faces, pid = z["faces"], z["part_id"]
        for i, name in enumerate(z["parts"]):
            fi = faces[pid == i]
            if not len(fi):
                continue
            idx = np.unique(fi)
            parts[(b, str(name))] = (v[idx], v[fi].mean(axis=1))
    return parts


def axial_radial(p, anchor, axis):
    d = p - anchor
    s = d @ axis
    r = np.linalg.norm(d - np.outer(s, axis), axis=1)
    return s, r


def cylinder_mesh(anchor, axis, s0, s1, radius, n=48):
    u = np.cross(axis, [1.0, 0.0, 0.0] if abs(axis[0]) < 0.9 else [0.0, 1.0, 0.0])
    u /= np.linalg.norm(u)
    w = np.cross(axis, u)
    ang = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring = np.outer(np.cos(ang), u) + np.outer(np.sin(ang), w)
    a = anchor + s0 * axis + radius * ring
    b = anchor + s1 * axis + radius * ring
    verts = np.vstack([a, b, [anchor + s0 * axis], [anchor + s1 * axis]])
    faces = []
    for i in range(n):
        j = (i + 1) % n
        faces += [[i, j, n + j], [i, n + j, n + i], [2 * n, j, i], [2 * n + 1, n + i, n + j]]
    return verts, np.asarray(faces)


def main() -> int:
    frames = json.loads(FRAMES.read_text(encoding="utf-8"))["joints"]
    parts = load_world()
    motor_parts = {k: v for k, v in parts.items() if MOTOR_PART.search(k[1])}
    report, meshes, claimed = [], {}, set()
    for jn in MOTOR_JOINTS:
        j = frames[jn]
        anchor, axis = np.asarray(j["anchor0_w"]), np.asarray(j["axis0_w"], dtype=float)
        axis /= np.linalg.norm(axis)
        suffix = next(k for k in sorted(SLOTS, key=len, reverse=True) if jn.endswith("_" + k))
        label, new, today = SLOTS[suffix]
        # the old motor: motor parts centred on this axis and near the anchor
        own = []
        for key, (vv, _) in motor_parts.items():
            if key in claimed:
                continue
            s, r = axial_radial(vv.mean(0, keepdims=True), anchor, axis)
            if r[0] < 0.02 and abs(s[0]) < 0.09:
                own.append(key)
        if not own:
            report.append({"joint": jn, "slot": label, "error": "no CAD motor part on this axis"})
            continue
        claimed.update(own)
        ov = np.vstack([motor_parts[k][0] for k in own])
        s, r = axial_radial(ov, anchor, axis)
        s0_old, s1_old, r_old = float(s.min()), float(s.max()), float(np.percentile(r, 99.5))
        # output face: the end nearer the rotor part (name says Rotor/Rotot), else the end nearer body1
        rot = [k for k in own if re.search(r"Rotor|Rotot", k[1])]
        if rot:
            sr = axial_radial(np.vstack([motor_parts[k][0] for k in rot]), anchor, axis)[0].mean()
        else:  # single-part motor: output toward the joint's child body
            b1 = j["body1"]
            T1 = np.asarray(json.loads(BODIES.read_text(encoding="utf-8"))[b1]["T_world"])
            sr = axial_radial(T1[:3, 3][None], anchor, axis)[0][0]
        out_end = s1_old if abs(sr - s1_old) < abs(sr - s0_old) else s0_old
        back = -1.0 if out_end == s1_old else 1.0
        near = []  # other parts' points in axial/radial coordinates, once per joint
        for key, (vv, cc) in parts.items():
            if key in own:
                continue
            ps, pr = axial_radial(np.vstack([vv, cc]), anchor, axis)
            keep = (pr < 0.07) & (ps > s0_old - 0.12) & (ps < s1_old + 0.12)
            if keep.any():
                near.append((key, ps[keep], pr[keep]))

        def fit(model):
            dia_, len_ = MOTORS[model]
            R_, L_ = dia_ / 2000.0, len_ / 1000.0
            a, b = sorted([out_end, out_end + back * L_])
            out_ = []
            for key, ps, pr in near:
                inside_new = (ps > a + TOL) & (ps < b - TOL) & (pr < R_ - TOL)
                inside_old = (ps > s0_old - TOL) & (ps < s1_old + TOL) & (pr < r_old + TOL)
                m = inside_new & ~inside_old
                if m.any():
                    depth = np.minimum.reduce([R_ - pr[m], ps[m] - a, b - ps[m]])
                    out_.append({"body": key[0], "part": key[1], "points": int(m.sum()),
                                 "depth_mm": round(float(depth.max()) * 1000, 1)})
            out_.sort(key=lambda h: -h["depth_mm"])
            return out_, a, b, R_

        hits, s0_new, s1_new, R = fit(new)
        dia, length = MOTORS[new]
        L = length / 1000.0
        meshes[jn] = cylinder_mesh(anchor, axis, s0_new, s1_new, R)
        table = {}
        for cand in CANDIDATES:
            h_, *_ = fit(cand)
            table[cand] = {"worst_depth_mm": h_[0]["depth_mm"] if h_ else 0.0,
                           "hits": [f"{x['part']} {x['depth_mm']}" for x in h_[:3]]}
        report.append({
            "joint": jn, "slot": label, "final": new, "today": today, "cad_parts": [k[1] for k in own],
            "old_envelope_mm": {"dia": round(2000 * r_old, 1), "len": round(1000 * (s1_old - s0_old), 1)},
            "new_envelope_mm": {"dia": dia, "len": length},
            "grows_mm": {"radius": round(1000 * (R - r_old), 1), "length": round(1000 * (L - (s1_old - s0_old)), 1)},
            "hits": hits[:12], "worst_depth_mm": hits[0]["depth_mm"] if hits else 0.0, "candidates": table,
            # geometry for tools/swap_actuators.py: the motor axis, its output face and which way the body grows
            "anchor": anchor.tolist(), "axis": axis.tolist(), "out_face_s": out_end, "back": back,
            "own_parts": [list(k) for k in own],
        })
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "fit.json").write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8")
    np.savez_compressed(OUT / "new_motors.npz", **{f"{k}__v": v[0] for k, v in meshes.items()},
                        **{f"{k}__f": v[1] for k, v in meshes.items()})
    for r in report:
        if "error" in r:
            print(f"{r['joint']:<26} {r['error']}")
            continue
        h = ", ".join(f"{x['part']} {x['depth_mm']} mm" for x in r["hits"][:3]) or "clear"
        print(f"{r['joint']:<26} {r['slot']:<16} {r['final']:<8} old {r['old_envelope_mm']['dia']:>5.0f}x"
              f"{r['old_envelope_mm']['len']:<5.0f} -> {r['new_envelope_mm']['dia']:.0f}x{r['new_envelope_mm']['len']:<5.1f}"
              f" worst {r['worst_depth_mm']:>5.1f} mm | {h}")
        print("      " + "  ".join(f"{c} {v['worst_depth_mm']:.1f}" for c, v in r["candidates"].items()))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
