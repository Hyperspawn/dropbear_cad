r"""Is there room for a second 608 next to the overloaded skateboard bearings? (tools/bearing_check.py found the knee
four-bar pivots Revolute29 / Revolute119 and the foot pivot Revolute88 past one 608's static rating at their peaks.)

For each bearing of those joints (CAD rest pose): its axis and faces (principal axes of the bearing mesh), then along
the axis on both faces: how far the part it sits in (the housing: the part touching its outer ring) still surrounds a
22 mm bore (material at radius 11.5-16 mm), and how far the space stays free of every other part within 12 mm of the
axis. A second 608 (7 mm wide) fits beside the first if the free space on one side is at least 7 mm; the housing then
needs extending to cover it (or is already long enough), and the pin through both needs 7 mm more length.

    python tools/bearing_room.py        -> out/cad/bearing_room.json
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402

JOINTS = ("Revolute29", "Revolute119", "Revolute88")


def axial_profile(pts, c, ax, r_lo, r_hi, s_max=40.0, step=0.5):
    """Occupied axial positions [mm] of points in the radial band [r_lo, r_hi] around the axis through c."""
    d = (pts - c) * 1000.0
    s = d @ ax
    r = np.linalg.norm(d - np.outer(s, ax), axis=1)
    sel = (r >= r_lo) & (r <= r_hi) & (np.abs(s) <= s_max)
    bins = np.arange(-s_max, s_max + step, step)
    occ = np.zeros(len(bins) - 1, bool)
    idx = np.clip(np.digitize(s[sel], bins) - 1, 0, len(occ) - 1)
    occ[idx] = True
    return bins, occ


def run_from(occ, bins, start, direction):
    """Length [mm] of the run of occupied (or free) bins from position start outward in direction (+1 / -1)."""
    centres = (bins[:-1] + bins[1:]) / 2
    order = np.argsort(centres * direction)
    vals = [(c, o) for c, o in zip(centres[order], occ[order]) if (c - start) * direction >= 0]
    if not vals:
        return 0.0, 0.0
    first = vals[0][1]
    n = 0
    for _c, o in vals:
        if o != first:
            break
        n += 1
    return n * (bins[1] - bins[0]), float(first)


def main() -> int:  # noqa: C901
    bj = json.loads((C.ROOT / "out/cad/bearings.json").read_text(encoding="utf-8"))
    bodies, parts = C.load_parts(C.ROOT / "data/robot_final2", world=True)
    # surface samples of every part near the legs (world, m)
    rows = []
    for r in bj["joints"]:
        if not any(r["joint"].endswith(j) for j in JOINTS):
            continue
        for key in r["parts"]:
            b, p = key.split("/", 1)
            bm = parts[(b, p)]
            v = np.asarray(bm.vertices)
            c = v.mean(0)
            w, E = np.linalg.eigh(np.cov((v - c).T))
            k = int(np.argmax([abs(w[i] - np.mean(np.delete(w, i))) for i in range(3)]))
            ax = E[:, k]
            s = (v - c) @ ax * 1000
            width = float(s.max() - s.min())
            # neighbours within 40 mm
            near = {}
            for kk, m in parts.items():
                if kk == (b, p):
                    continue
                lo, hi = m.bounds
                if np.any(lo > c + 0.045) or np.any(hi < c - 0.045):
                    continue
                pts = np.vstack([m.sample(6000), m.vertices]) if len(m.vertices) < 200000 else m.sample(20000)
                near[kk] = pts
            # the housing: the part with most points on the bearing's outer cylinder (r 10.5-12)
            best, best_n = None, 0
            for kk, pts in near.items():
                d = (pts - c) * 1000
                ss = d @ ax
                rr = np.linalg.norm(d - np.outer(ss, ax), axis=1)
                n = int(((rr > 10.5) & (rr < 12.5) & (np.abs(ss) < width / 2 + 0.5)).sum())
                if n > best_n:
                    best, best_n = kk, n
            out = {"joint": r["joint"], "bearing": key, "width_mm": round(width, 1), "housing": "/".join(best) if best else None}
            allpts = np.vstack(list(near.values()))
            for side, dirn in (("+", 1.0), ("-", -1.0)):
                face = dirn * width / 2
                if best:
                    bins, occ = axial_profile(near[best], c, ax, 11.5, 16.0)
                    L, f = run_from(occ, bins, face, dirn)
                    out[f"housing_beyond_{side}_mm"] = round(L if f else 0.0, 1)
                bins, occ = axial_profile(allpts, c, ax, 0.0, 12.0)
                # skip the pin / shaft (r < 4.5 mm) and the bearing's own housing ring: free = nothing at r 4.5-12
                bins2, occ2 = axial_profile(np.vstack([q for kk, q in near.items() if kk != best]), c, ax, 4.5, 12.0)
                L2, f2 = run_from(occ2, bins2, face, dirn)
                out[f"free_beyond_{side}_mm"] = round(L2 if not f2 else 0.0, 1)
            out["second_608_fits"] = bool(max(out["free_beyond_+_mm"], out["free_beyond_-_mm"]) >= 7.0)
            rows.append(out)
            print(json.dumps(out))
    (C.ROOT / "out/cad/bearing_room.json").write_text(json.dumps(rows, indent=1) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
