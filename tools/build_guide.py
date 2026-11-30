"""The build guide skeleton, generated from the CAD: every link of the robot as a step, in assembly order from the torso
outward, with where it sits on the robot, a numbered close-up of its parts, every part with its material, volume, mass
and whether v2 changed it, and the joint (and motor) that attaches it. Written for dropbear_docs.

    python tools/build_guide.py            -> out/guide/BUILD_GUIDE.md + out/guide/img/*.jpg
"""
from __future__ import annotations

import collections
import json
import sys
from pathlib import Path

import numpy as np
import pyvista as pv
import trimesh
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402

DATA = C.ROOT / "data/robot_final2"
OUT = C.ROOT / "out/guide"
IMG = OUT / "img"
SUBS = [("torso", "Torso", ("world", "torso")), ("head", "Head and neck", ("head",)),
        ("pelvis", "Pelvis and hips", ("PG",)), ("left_leg", "Left leg", ("LL",)), ("right_leg", "Right leg", ("RL",)),
        ("left_arm", "Left arm", ("LH",)), ("right_arm", "Right arm", ("RH",))]
DENSITY = {"printed": 1.24, "aluminium": 2.70, "steel": 7.85}
V2_MOTOR = {"PG_left_leg_pitch": "X8-120", "PG_right_leg_pitch": "X8-120", "PG_left_leg_roll": "X8-120",
            "PG_right_leg_roll": "X8-120", "LL_hip_joint": "X8-120", "RL_hip_joint": "X8-120",
            "LL_knee_actuator_joint": "X10-200", "RL_knee_actuator_joint": "X10-200", "LL_Revolute67": "X6-60",
            "RL_Revolute67": "X6-60", "LL_Revolute81": "X6-60", "RL_Revolute81": "X6-60", "LH_yaw": "X10-200",
            "RH_yaw": "X10-200", "LH_pitch": "X8-120", "RH_pitch": "X8-120", "LH_roll": "X8 Pro", "RH_roll": "X8 Pro",
            "LH_elbow_joint": "X8-120", "RH_elbow_joint": "X8-120", "LH_wrist_roll": "X8 Pro", "RH_wrist_roll": "X8 Pro"}
SLOT = {"PG_left_leg_pitch": "hip roll", "PG_right_leg_pitch": "hip roll", "PG_left_leg_roll": "hip yaw",
        "PG_right_leg_roll": "hip yaw", "LL_hip_joint": "hip pitch", "RL_hip_joint": "hip pitch",
        "LL_knee_actuator_joint": "knee", "RL_knee_actuator_joint": "knee", "LL_Revolute67": "ankle A",
        "RL_Revolute67": "ankle A", "LL_Revolute81": "ankle B", "RL_Revolute81": "ankle B", "LH_yaw": "shoulder pitch",
        "RH_yaw": "shoulder pitch", "LH_pitch": "shoulder roll", "RH_pitch": "shoulder roll",
        "LH_roll": "upper-arm twist", "RH_roll": "upper-arm twist", "LH_elbow_joint": "elbow",
        "RH_elbow_joint": "elbow", "LH_wrist_roll": "wrist roll", "RH_wrist_roll": "wrist roll"}
PALETTE = ["#f2c58a", "#7cb7ff", "#9be38a", "#ff9e7a", "#c9a7ff", "#ffe07a", "#7ae0d8", "#ff8fc8", "#b8c0cc", "#d9b45a"]
pv.global_theme.allow_empty_mesh = True


def sub_of(body: str) -> str:
    for key, _, pre in SUBS:
        if body.split("_")[0] in pre:
            return key
    return "torso"


def order(bodies, joints):
    tree = [j for j in joints if not j.get("exclude")]
    kids = collections.defaultdict(list)
    parent = {}
    for j in tree:
        kids[j["body0"]].append(j)
        parent[j["body1"]] = j
    seq, seen = ["world"], {"world"}
    for b in seq:
        for j in kids[b]:
            if j["body1"] not in seen:
                seen.add(j["body1"])
                seq.append(j["body1"])
    loops = collections.defaultdict(list)
    for j in joints:
        if j.get("exclude"):
            loops[j["body0"]].append(j)
            loops[j["body1"]].append(j)
    for b in bodies:                                    # bodies held only by loop joints (tie rods, their bearings)
        if b not in seen:
            nb = next((j["body0"] if j["body1"] == b else j["body1"] for j in loops[b]), None)
            seq.insert(seq.index(nb) + 1 if nb in seen else len(seq), b)
            seen.add(b)
    return seq, parent, loops


def main() -> int:
    bodies = json.loads((DATA / "bodies.json").read_text(encoding="utf-8"))
    joints = json.loads((DATA / "joints.json").read_text(encoding="utf-8"))
    red = json.loads((C.ROOT / "out/cad/redesign.json").read_text(encoding="utf-8"))
    pj = C.ROOT / "out/printables/v2/parts.json"
    stl = {f"{r['body']}/{r['part']}": r["stl"] for r in json.loads(pj.read_text(encoding="utf-8"))} if pj.is_file() else {}
    _, parts = C.load_parts(DATA, world=True)
    by_body = collections.defaultdict(list)
    for (b, p), m in parts.items():
        by_body[b].append((p, m))
    seq, parent, loops = order(bodies, joints)
    IMG.mkdir(parents=True, exist_ok=True)

    # whole-robot context plotter: one decimated mesh per body
    ctx = pv.Plotter(off_screen=True, window_size=(520, 900))
    ctx.set_background("#15171b")
    actors = {}
    allb = []
    for b, ps in by_body.items():
        m = trimesh.util.concatenate([x for _, x in ps])
        if len(m.faces) > 4000:
            try:
                m = m.simplify_quadric_decimation(face_count=max(1500, len(m.faces) // 12))
            except Exception:
                pass
        pm = pv.wrap(m)
        actors[b] = ctx.add_mesh(pm, color="#5b616b", smooth_shading=False)
        allb.append(np.asarray(m.bounds))
    bb = np.array(allb)
    lo, hi = bb[:, 0].min(0), bb[:, 1].max(0)
    c = (lo + hi) / 2
    ctx.camera_position = [tuple(c + np.array([2.6, -1.9, 0.6])), tuple(c), (0, 0, 1)]
    ctx.reset_camera()
    ctx.camera.zoom(1.45)

    md = ["# Dropbear v2: the build guide", "",
          "Generated from the final v2 CAD by dropbear_cad `tools/build_guide.py`. Every link of the robot is a step, in "
          "assembly order from the torso outward. Each step shows where the link sits on the robot, a numbered close-up "
          "of its parts and the joint that attaches it. Parts that v2 changed link to their print-ready STL in "
          "[dropbear_printables](https://github.com/Hyperspawn/dropbear_printables/tree/main/v2).", "",
          "**This is the skeleton.** Fasteners, photos and tips go into each step's *To fill* lines as the robot is built.",
          "Masses are estimates from each part's volume (PLA 1.24, aluminium 2.70, steel 7.85 g/cm³).", ""]
    toc = ["## Contents", ""]
    body_md = []
    n = 0
    for key, title, _ in SUBS:
        steps = [b for b in seq if sub_of(b) == key and b in by_body]
        if not steps:
            continue
        toc.append(f"- [{title}](#{key.replace('_', '-')}) ({len(steps)} steps)")
        body_md += [f'<a id="{key.replace("_", "-")}"></a>', "", f"## {title}", ""]
        for b in steps:
            n += 1
            ps = sorted(by_body[b], key=lambda x: -x[1].area)
            # context
            for bb_, a in actors.items():
                a.prop.color = "#f59e0b" if bb_ == b else "#4a4f58"
                a.prop.opacity = 1.0 if bb_ == b else 0.35
            ctx.render()
            Image.fromarray(ctx.screenshot(return_img=True)).save(IMG / f"{n:03d}_where.jpg", quality=82)
            # close-up with numbered parts
            pl = pv.Plotter(off_screen=True, window_size=(760, 900))
            pl.set_background("#15171b")
            pts, labels = [], []
            for i, (p, m) in enumerate(ps):
                pl.add_mesh(pv.wrap(m), color=PALETTE[i % len(PALETTE)], smooth_shading=False)
                pts.append(m.bounds.mean(0))
                labels.append(str(i + 1))
            if len(ps) <= 40:
                pl.add_point_labels(np.array(pts), labels, font_size=14, point_size=1, text_color="white",
                                    shape_color="#000000", shape_opacity=0.55, always_visible=True)
            b3 = np.array([m.bounds for _, m in ps])
            l2, h2 = b3[:, 0].min(0), b3[:, 1].max(0)
            c2, r2 = (l2 + h2) / 2, float(np.linalg.norm(h2 - l2)) / 2
            pl.camera_position = [tuple(c2 + np.array([1.0, -1.2, 0.7]) * r2 * 2.6), tuple(c2), (0, 0, 1)]
            Image.fromarray(pl.screenshot(return_img=True)).save(IMG / f"{n:03d}_parts.jpg", quality=82)
            pl.close()
            j = parent.get(b)
            if j:
                mot = V2_MOTOR.get(j["name"])
                drive = (f"driven by the **{mot}** ({SLOT[j['name']]})" if mot else "passive")
                rng = (f", axis {j['axis']}, {j['lower']:.0f}..{j['upper']:.0f} deg"
                       if "axis" in j and j.get("lower") is not None else "")
                att = f"Attaches to `{j['body0']}` through joint `{j['name']}` ({j['type']}{rng}), {drive}."
            elif b == "world":
                att = "The root: the torso frame everything else hangs on."
            else:
                att = "Held by loop joints only (a linkage member: tie rod or its bearing)."
            lp = [f"`{x['name']}` (to `{o}`)" for x in loops.get(b, [])
                  if (o := (x["body1"] if x["body0"] == b else x["body0"])) is not None]
            body_md += [f"### Step {n}: `{b}`", "",
                        f'<img src="img/{n:03d}_where.jpg" width="30%" alt="where {b} sits"> '
                        f'<img src="img/{n:03d}_parts.jpg" width="44%" alt="the parts of {b}">', "", att]
            if lp:
                body_md.append("Closes the linkage loops " + ", ".join(lp) + ".")
            body_md += ["", "| # | Part | Kind | Volume [cm³] | Mass [g] | v2 |", "|---|---|---|---|---|---|"]
            for i, (p, m) in enumerate(ps):
                cls = C.classify(p)
                kind = "motor" if p.startswith("ACT_") or cls == "motor" else cls
                vol = abs(float(m.volume)) * 1e6 if m.is_watertight else None
                mass = f"{vol * DENSITY[kind]:.0f}" if vol and kind in DENSITY else "-"
                k = f"{b}/{p}"
                v2 = ""
                if k in red["parts"]:
                    v2 = "new motor" if p.startswith("ACT_") else (
                        f"changed: [STL](https://github.com/Hyperspawn/dropbear_printables/blob/main/v2/{stl[k]})"
                        if k in stl else "changed")
                body_md.append(f"| {i + 1} | `{p}` | {kind} | {vol:.1f} | {mass} | {v2} |" if vol else
                               f"| {i + 1} | `{p}` | {kind} | - | {mass} | {v2} |")
            body_md += ["", "*To fill:* fasteners · order of the parts · photos · tips", ""]
        print(f"{title}: {len(steps)} steps")
    ctx.close()
    (OUT / "BUILD_GUIDE.md").write_text("\n".join(md + toc + [""] + body_md), encoding="utf-8")
    print(n, "steps ->", OUT / "BUILD_GUIDE.md")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
