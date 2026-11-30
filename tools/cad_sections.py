"""Half-section views of every motor slot: each nearby part's shadow in (s along the motor axis, r from the axis),
with the CAD motor and the new motor's turned profile drawn over it. What a section view in Fusion shows, for
deciding mounts and clearances (tools/cad_redesign.py).

    python tools/cad_sections.py [joint ...]     -> out/cad/sections/<joint>.png
"""
from __future__ import annotations

import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, __file__.rsplit("\\", 1)[0] if "\\" in __file__ else ".")
import cadlib as C  # noqa: E402

OUT = C.ROOT / "out/cad/sections"
COL = {"printed": "#d97b29", "aluminium": "#7c8a99", "motor": "#3b4252", "steel": "#2e7d6b", "hand": "#b48ead"}


def section(parts, slot, ax, shift=0.0, model=None, span=(-0.03, 0.11), rmax=0.085):
    anchor, axis = np.asarray(slot["anchor"]), np.asarray(slot["axis"])
    own = {tuple(x) for x in slot["own_parts"]}
    labels = []
    for key, m in parts.items():
        if C.LEGACY.search(key[1]) or np.linalg.norm(m.bounds.mean(0) - anchor) > 0.3:
            continue
        q = m.sample(4000) if m.area > 0 else m.vertices
        d = q - anchor
        s = (d @ axis - slot["out_face_s"]) * slot["back"]
        r = np.linalg.norm(d - np.outer(d @ axis, axis), axis=1)
        keep = (s > span[0]) & (s < span[1]) & (r < rmax)
        if keep.sum() < 20:
            continue
        cls = "motor" if key in own else C.classify(key[1])
        ax.scatter(s[keep] * 1e3, r[keep] * 1e3, s=0.4, c=("#9aa5b1" if key in own else COL[cls]),
                   alpha=0.5 if key in own else 0.8, linewidths=0)
        if key not in own and keep.sum() > 150:
            i = np.argmin(np.abs(r[keep] - np.median(r[keep])))
            labels.append((s[keep][i] * 1e3, r[keep][i] * 1e3, key[1][:26]))
    for x, y, t in labels[:14]:
        ax.annotate(t, (x, y), fontsize=5, color="#222")
    model = model or slot["final"]
    if model in C.MOTORS:
        s0 = shift * 1e3
        xs, ys = [s0], [0.0]
        for dia, L in C.MOTORS[model]["profile"]:
            xs += [s0, s0 + L]
            ys += [dia / 2, dia / 2]
            s0 += L
        xs.append(s0)
        ys.append(0.0)
        ax.plot(xs, ys, "-", color="#1d4ed8", lw=1.4, label=f"{model} (new)")
        mt = C.MOTORS[model]["mount"]
        ax.plot([shift * 1e3 + mt["s"]] * 2, [mt["pcd"] / 2 - 2, mt["pcd"] / 2 + 2], "-", color="#dc2626", lw=2,
                label=f"mount face, PCD {mt['pcd']:.0f}")
    ax.axvline(0, color="#999", lw=0.5)
    ax.set_xlim(span[0] * 1e3, span[1] * 1e3)
    ax.set_ylim(0, rmax * 1e3)
    ax.set_aspect("equal")
    ax.set_xlabel("s along the axis from the old output face [mm] (+ = toward the motor's back)", fontsize=7)
    ax.set_ylabel("r from the axis [mm]", fontsize=7)
    ax.tick_params(labelsize=6)
    ax.set_title(f"{slot['joint']}  {slot['slot']}: CAD motor (grey) -> {model}"
                 + (f", shifted {shift * 1e3:+.1f} mm" if shift else ""), fontsize=8)
    ax.legend(fontsize=6, loc="upper right")


def main() -> int:
    want = set(sys.argv[1:])
    _, parts = C.load_parts()
    OUT.mkdir(parents=True, exist_ok=True)
    for slot in C.slots():
        if want and slot["joint"] not in want:
            continue
        if slot["joint"].startswith(("R", "PG_right")) and not want:
            continue  # the right side mirrors the left
        fig, ax = plt.subplots(figsize=(10, 6.2), dpi=160)
        section(parts, slot, ax)
        fig.tight_layout()
        fig.savefig(OUT / f"{slot['joint']}.png")
        plt.close(fig)
        print("wrote", slot["joint"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
