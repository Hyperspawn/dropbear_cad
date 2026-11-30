"""Every motor in the Hyperspawn actuator catalogue, test-fitted into every motor slot of the CAD robot, for the
Actuator Lab's "will it fit" answer (any motor, any joint).

Each motor is its turned envelope (the drawing's profile for the X6-60 / X8-120 / X10-200; a 3 mm output spigot at
two thirds of the housing diameter plus the housing cylinder for the others), on the slot's axis with its output face
on the driven part's mating face (out/cad/redesign.json; the CAD motor's own face for the slots that keep theirs).
The CAD motor comes out. Whatever else it runs into decides the answer:

  fits            nothing new within the motor (0.5 mm; 1 mm for metal parts: a datasheet cylinder is a rough shape).
                  Space today's CAD motor takes up counts as free: only interference beyond it is reported
  brackets        only printed parts: re-design them (tools/cad_redesign.py did this for the final build)
  blocked         aluminium, steel, another motor or a bearing: the layout has to change

    python tools/fit_catalog.py      -> out/cad/fit_catalog.json (copied to the website's lab data)
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402

from paths import WEB  # noqa: E402
DETAILED = {"myactuator-x8-120": "X8-120", "myactuator-x6-60": "X6-60", "myactuator-x10-200": "X10-200"}


def profile_of(m):
    if m["id"] in DETAILED:
        return C.MOTORS[DETAILED[m["id"]]]["profile"]
    g = m.get("geometry") or {}
    D, L = g.get("diameterMm"), g.get("lengthMm")
    if not D or not L:
        return None
    return [(round(D * 0.66, 1), 3.0), (D, max(L - 3.0, 1.0))]


def sr(points, slot):
    axis = np.asarray(slot["axis"], float)
    d = np.asarray(points) - np.asarray(slot["anchor"])
    s = (d @ axis - slot["out_face_s"]) * slot["back"] * 1000.0
    r = np.linalg.norm(d - np.outer(d @ axis, axis), axis=1) * 1000.0
    return s, r


def old_shadow(old_pts, slot):
    """The CAD motor's own section: its largest radius in each 1 mm slice along the axis."""
    s, r = sr(old_pts, slot)
    lo = np.floor(s.min())
    rmax = np.full(int(np.ceil(s.max() - lo)) + 2, -1.0)
    np.maximum.at(rmax, (s - lo).astype(int), r)
    return lo, rmax


def inside_old(s, r, shadow, tol=0.5):
    lo, rmax = shadow
    i = np.clip((s - lo).astype(int), 0, len(rmax) - 1)
    ok = (s >= lo - tol) & (s <= lo + len(rmax) - 1 + tol)
    return ok & (r <= rmax[i] + tol)


def depth_in(points, slot, face, profile, shadow=None):
    s, r = sr(points, slot)
    keep_old = inside_old(s, r, shadow) if shadow is not None else np.zeros(len(s), bool)
    s = s - face
    if isinstance(profile, tuple):           # a motor's exact section from the CAD: (first slice, radius per mm)
        lo, rmax = profile
        i = np.clip((s - lo).astype(int), 0, len(rmax) - 1)
        inside = (s > lo) & (s < lo + len(rmax) - 1) & (r < rmax[i])
        dep = np.where(inside, np.minimum(rmax[i] - r, np.minimum(s - lo, lo + len(rmax) - 1 - s)), -1.0)
        return np.where(keep_old, -1.0, dep)
    dep = np.full(len(points), -1.0)
    s0 = 0.0
    for dia, L in profile:
        s1 = s0 + L
        R = dia / 2.0
        inside = (s > s0) & (s < s1) & (r < R)
        dep = np.where(inside, np.maximum(dep, np.minimum.reduce([R - r, s - s0, s1 - s])), dep)
        s0 = s1
    return np.where(keep_old, -1.0, dep)      # only new interference counts: inside today's motor is free space


def main() -> int:
    cat = json.loads((WEB / "public/actuators/catalog.json").read_text(encoding="utf-8"))["actuators"]
    lab = json.loads((WEB / "public/actuators/lab/lab.json").read_text(encoding="utf-8"))
    motors = [m for m in cat] + list(lab["legacy"].values())
    red = {s["joint"]: s for s in json.loads((C.ROOT / "out/cad/redesign.json").read_text(encoding="utf-8"))["slots"]}
    _, parts = C.load_parts(C.DATA)
    pts = {}
    for k, m in parts.items():
        if C.LEGACY.search(k[1]):
            continue
        n = int(np.clip(m.area * 1e6 * 0.15, 200, 6000)) if m.area > 0 else 0
        pts[k] = (np.vstack([m.vertices, m.sample(n)]) if n else np.asarray(m.vertices), C.classify(k[1]))
    out = {"method": __doc__.split("\n\n")[1].replace("\n", " "), "slots": {}}
    # the motors on the robot today, with their exact shape from the CAD (their datasheet cylinders are too rough)
    slots_by = {sl["joint"]: sl for sl in C.slots()}
    cad_shape = {}
    for mid, jn in (("legacy-x8-pro", "LH_roll"), ("legacy-x10-17", "PG_left_leg_roll"), ("legacy-x10-s2", "PG_left_leg_pitch")):
        sl = slots_by[jn]
        op = np.vstack([pts[tuple(k)][0] for k in sl["own_parts"] if tuple(k) in pts])
        cad_shape[mid] = old_shadow(op, sl)
    for slot in C.slots():
        jn = slot["joint"]
        face = red[jn]["output_face_mm"] if jn in red else 0.0
        if jn in red and red[jn]["motor"] == "X10-200" and jn.endswith("_yaw"):
            face = 3.4      # shoulder pitch: the arm's mating face in the unchanged CAD (cad_redesign.py log), no arm move
        own = {tuple(x) for x in slot["own_parts"]}
        anchor = np.asarray(slot["anchor"])
        near = [(k, p, c) for k, (p, c) in pts.items() if k not in own and np.linalg.norm(p.mean(0) - anchor) < 0.3]
        # parts that held / touched the CAD motor: an aluminium plate among them can be re-machined like a bracket
        from scipy.spatial import cKDTree
        old_pts = np.vstack([pts[k][0] for k in own if k in pts])
        tree = cKDTree(old_pts)
        shadow = old_shadow(old_pts, slot)
        touch = {k for k, p, c in near if np.isfinite(tree.query(p, distance_upper_bound=0.0012)[0]).sum() >= 3}
        if jn not in red:   # the slots that keep their motor: output face on the measured mating plane
            axis = np.asarray(slot["axis"], float)
            zs = []
            for k, p, c in near:
                if k in touch and c in ("aluminium", "printed", "hand"):
                    d, _ = tree.query(p, distance_upper_bound=0.0012)
                    q = p[np.isfinite(d)] - anchor
                    s_ = (q @ axis - slot["out_face_s"]) * slot["back"] * 1000.0
                    r_ = np.linalg.norm(q - np.outer(q @ axis, axis), axis=1) * 1000.0
                    zs += list(s_[(r_ < 40) & (s_ < 8)])
            if zs:
                h, e = np.histogram(zs, bins=np.arange(min(zs) - 0.25, max(zs) + 0.5, 0.25))
                face = float(np.round(e[np.argmax(h)] + 0.125, 2))
        res = {}
        for m in motors:
            prof = cad_shape.get(m["id"]) or profile_of(m)
            if prof is None:
                continue
            f_m = 0.0 if m["id"] in cad_shape else face     # a CAD motor sits on its own output face
            hits = []
            for k, p, c in near:
                dep = depth_in(p, slot, f_m, prof, shadow)
                if (dep > (1.0 if c in ("steel", "motor", "aluminium") else 0.5)).any():   # 1 mm: datasheet-cylinder tolerance
                    hits.append((k[1], c, round(float(dep.max()), 1), k))
            hits.sort(key=lambda h: -h[2])
            hard = [h for h in hits if h[1] in ("steel", "motor") or (h[1] == "aluminium" and h[3] not in touch)]
            soft = [h for h in hits if h[1] == "printed" or (h[1] == "aluminium" and h[3] in touch)]
            verdict = "blocked" if hard else "brackets" if soft else "fits"
            res[m["id"]] = {"verdict": verdict, "printed_mm": soft[0][2] if soft else 0.0,
                            "hard_mm": hard[0][2] if hard else 0.0,
                            "hits": [f"{h[0]} ({'aluminium, re-machine' if h[1] == 'aluminium' and h[3] in touch else h[1]}, "
                                     f"{h[2]} mm)" for h in (hard + soft)[:4]]}
        if jn in red:   # the final motor here was fitted for real: brackets re-made (and the arm moved, at the shoulder)
            mid = {"X8-120": "myactuator-x8-120", "X6-60": "myactuator-x6-60", "X10-200": "myactuator-x10-200"}[red[jn]["motor"]]
            note = "its brackets were re-made around it in the CAD"
            if jn.endswith("_yaw"):
                note += "; the arm sits 15.7 mm further out to clear the neck motors"
            if red[jn].get("ankle_b_offset_mm"):
                note += f"; it sits {red[jn]['ankle_b_offset_mm']:.0f} mm further out (a printed standoff) to clear the 290 mm tie rod"
            res[mid] = {"verdict": "designed", "printed_mm": res.get(mid, {}).get("printed_mm", 0.0),
                        "hard_mm": res.get(mid, {}).get("hard_mm", 0.0), "hits": [note]}
        out["slots"][jn] = {"slot": slot["slot"], "face_mm": face, "motors": res}
        n = {v: sum(1 for r in res.values() if r["verdict"] == v) for v in ("fits", "brackets", "blocked")}
        print(f"{jn:<24} {slot['slot']:<16} fits {n['fits']:>2}  brackets {n['brackets']:>2}  blocked {n['blocked']:>2}", flush=True)
    (C.ROOT / "out/cad").mkdir(parents=True, exist_ok=True)
    (C.ROOT / "out/cad/fit_catalog.json").write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
