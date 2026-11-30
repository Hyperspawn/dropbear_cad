r"""Charts for the picture review board (tools/review_board.py renders the 3D views): torque against speed per joint
from the 17 recorded motions against the final and today's motors, torque use, strength margins, bearings, the ankle-B
gap study and linkage, and the elbow closure anchors.

    python tools/review_plots.py        -> out/review/<slug>.png
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402
from review_board import JOINTS, MOT, NEWM, OLDM  # noqa: E402

ROOT = C.ROOT
OUT = ROOT / "out/review"
WBC = C.WBC
BG, AX, FG, MUTED, GRID = "#0d0e11", "#15171b", "#e4e7ec", "#9aa1ad", "#2a2e35"
LEFT, RIGHT = "#5b9bff", "#ff9a4a"
OK, WARN, BAD = "#36bd6b", "#f2a33a", "#e8483e"
plt.rcParams.update({"figure.facecolor": BG, "axes.facecolor": AX, "axes.edgecolor": GRID, "axes.labelcolor": FG,
                     "xtick.color": MUTED, "ytick.color": MUTED, "text.color": FG, "grid.color": GRID,
                     "font.family": "Segoe UI", "font.size": 12, "axes.titlesize": 14, "axes.titleweight": "bold",
                     "legend.facecolor": AX, "legend.edgecolor": GRID, "savefig.facecolor": BG})
TODAY_COL = "#c9ccd3"


def hexc(c):
    return "#%02x%02x%02x" % tuple(int(255 * x) for x in c)


def save(fig, slug, title, sub=""):
    fig.suptitle(title, x=0.012, y=0.995, ha="left", va="top", fontsize=20, fontweight="bold")
    if sub:
        import textwrap
        fig.text(0.012, 0.952, textwrap.fill(sub, int(fig.get_figwidth() * 13.5)), ha="left", va="top", fontsize=12.5,
                 color=MUTED, linespacing=1.4)
    OUT.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT / f"{slug}.png", dpi=110)
    plt.close(fig)
    from PIL import Image
    Image.open(OUT / f"{slug}.png").convert("RGB").save(OUT / f"{slug}.jpg", quality=88)
    print("WROTE", slug, flush=True)


def envelope(m, w):
    rated, peak, w_r, w0 = MOT[m][:4]
    line = rated * (w0 - w) / (w0 - w_r)
    return np.clip(np.minimum(peak, line), 0, None)


def telemetry():
    out = {}
    for f in sorted((WBC / "logs/web_motions").glob("*/telemetry.npz")):
        z = np.load(f, allow_pickle=True)
        names = [str(x) for x in z["motor_names"]]
        out[f.parent.name] = {n: (np.abs(z["tau"][:, i]), np.abs(z["qd"][:, i]) * 60 / (2 * np.pi)) for i, n in enumerate(names)}
    return out


def p_envelopes():
    fig, ax = plt.subplots(figsize=(13, 7.4))
    fig.subplots_adjust(left=0.07, right=0.80, top=0.86, bottom=0.09)
    w = np.linspace(0, 200, 400)
    styles = [("X8-120", NEWM["X8-120"], "-"), ("X10-200", NEWM["X10-200"], "-"), ("X6-60", NEWM["X6-60"], "-"),
              ("X8 Pro", NEWM["X8 Pro"], "--"), ("X10 1:7", OLDM["X10 1:7"], "--"), ("CEM-60", (0.85, 0.85, 0.88), "--"),
              ("X10-S2", OLDM["X10-S2"], ":")]
    for m, col, ls in styles:
        e = envelope(m, w)
        ax.plot(w, e, ls, color=hexc(col), lw=2.4)
        rated, peak, w_r, w0, kg, dia, L = MOT[m]
        ax.plot([w_r], [rated], "o", color=hexc(col), ms=7, mec=BG, mew=1.5)
        ax.annotate(f"{m}", (w[np.argmax(e < 0.5)] if (e < 0.5).any() else 200, 2), color=hexc(col), fontsize=11, ha="center")
        ax.text(1.02, 0.0 + 0.135 * styles.index((m, col, ls)), f"{m}\n{rated:g} / {peak:g} N m, {kg:.2f} kg, {dia:g} x {L:g} mm",
                transform=ax.transAxes, color=hexc(col), fontsize=11, va="bottom")
    ax.set_xlabel("output speed [rpm]")
    ax.set_ylabel("torque at the output [N m]")
    ax.set_xlim(0, 200)
    ax.set_ylim(0, 180)
    ax.grid(True, lw=0.6)
    save(fig, "motor_envelopes", "What each motor can give: torque against speed",
         "Solid = final build, dashed = on the robot today, dotted = the original CAD's X10-S2. Dot = rated point (heat "
         "limit over minutes); flat top = peak torque; the line falls to zero at no-load speed.")


def p_joint_ts(tel, which, slug, title):
    rows = [j for j in JOINTS if (j[0].startswith(("LL", "PG")) if which == "legs" else j[0].startswith("LH"))]
    n = len(rows)
    cols = 3
    fig, axs = plt.subplots((n + cols - 1) // cols, cols, figsize=(16, 4.6 * ((n + cols - 1) // cols) + 1.0))
    fig.subplots_adjust(left=0.05, right=0.985, top=0.885 if n > 3 else 0.80, bottom=0.07, hspace=0.42, wspace=0.18)
    axs = np.atleast_1d(axs).ravel()
    for ax, (j, nm, fin, today, cad) in zip(axs, rows):
        T, W = [], []
        hard = (None, 0.0)
        for mo, d in tel.items():
            if j not in d:
                continue
            t, w = d[j]
            T.append(t)
            W.append(w)
            rms = np.sqrt(np.mean(t ** 2))
            if rms > hard[1]:
                hard = (mo, rms)
        T, W = np.concatenate(T), np.concatenate(W)
        wmax = max(np.percentile(W, 99.9) * 1.2, 30)
        tmax = max(MOT[fin][1], np.percentile(T, 99.9)) * 1.1
        ax.scatter(W, T, s=3, color=hexc(NEWM[fin]), alpha=0.18, lw=0)
        ww = np.linspace(0, wmax, 300)
        ax.plot(ww, envelope(fin, ww), "-", color=hexc(NEWM[fin]), lw=2.4, label=f"final: {fin}")
        ax.axhline(MOT[fin][0], color=hexc(NEWM[fin]), lw=1, ls=(0, (2, 3)))
        tm = today if today in MOT else None
        if tm and tm != fin:
            ax.plot(ww, envelope(tm, ww), "--", color=TODAY_COL, lw=2, label=f"today: {tm}")
            over = float(np.mean(T > envelope(tm, W))) * 100
        else:
            over = None
        rms_all = np.sqrt(np.mean(T ** 2))
        p95 = np.percentile(T, 95)
        ax.set_xlim(0, wmax)
        ax.set_ylim(0, tmax)
        ax.set_title(f"{nm}: {fin}" + (f"  (today {today})" if today != fin else "  (kept)"), loc="left")
        txt = [f"RMS {rms_all:.1f} N m = {rms_all / MOT[fin][0]:.2f}x rated",
               f"95th pct {p95:.0f} N m = {p95 / MOT[fin][1]:.2f}x peak",
               f"hardest: {hard[0]} ({hard[1] / MOT[fin][0]:.2f}x rated RMS)"]
        if over is not None:
            txt.append(f"beyond today's {tm}: {over:.1f} % of samples")
        ax.text(0.98, 0.97, "\n".join(txt), transform=ax.transAxes, ha="right", va="top", fontsize=10.5, color=FG,
                bbox=dict(boxstyle="round,pad=0.4", fc=BG, ec=GRID, alpha=0.9))
        ax.legend(loc="lower left", fontsize=10)
        ax.grid(True, lw=0.5)
        ax.set_xlabel("speed [rpm]", fontsize=10.5)
        ax.set_ylabel("|torque| [N m]", fontsize=10.5)
    for ax in axs[n:]:
        ax.axis("off")
    save(fig, slug, title,
         "Every simulator step of the 17 recorded motions (final motors, 1 kg hands; left side). Dots = what the motor "
         "gave; lines = what it can give. Dotted = rated torque. Points past today's line are where today's motor falls short.")


def p_use_ratio():
    # docs/ACTUATORS.md 2.2: lib_v4_safe on 138 clips, average torque / rated, typical clip / hardest clip
    rows = [("Hip roll", "X8-120", (0.41, 0.79), "X8-120", (0.42, 0.86)),
            ("Hip yaw", "X10 1:7", (0.52, 0.92), "X8-120", (0.19, 0.36)),
            ("Hip pitch", "X8-120", (0.34, 0.93), "X8-120", (0.38, 1.12)),
            ("Knee", "X10-200", (0.54, 0.79), "X10-200", (0.67, 1.07)),
            ("Ankle", "X8 Pro", (1.43, 1.84), "X6-60", (0.77, 1.23)),
            ("Shoulder pitch", "X10 1:7", (0.19, 0.48), "X10-200", (0.07, 0.20)),
            ("Shoulder roll", "X8 Pro", (0.43, 1.05), "X8-120", (0.14, 0.38)),
            ("Upper-arm twist", "X8 Pro", (0.08, 0.24), "X8 Pro", (0.10, 0.43)),
            ("Elbow", "X8 Pro", (0.58, 1.87), "X8-120", (0.20, 0.64)),
            ("Wrist roll", "X8 Pro", (0.06, 0.13), "X8 Pro", (0.06, 0.11))]
    fig, ax = plt.subplots(figsize=(14, 8))
    fig.subplots_adjust(left=0.17, right=0.97, top=0.85, bottom=0.08)
    y = np.arange(len(rows))[::-1]
    for yi, (nm, mb, (bt, bh), mf, (ft, fh)) in zip(y, rows):
        ax.plot([bt, bh], [yi + 0.17] * 2, color=TODAY_COL, lw=7, alpha=0.35, solid_capstyle="round")
        ax.plot([bt], [yi + 0.17], "o", color=TODAY_COL, ms=9)
        ax.plot([bh], [yi + 0.17], "D", color=TODAY_COL, ms=8)
        c = hexc(NEWM[mf])
        ax.plot([ft, fh], [yi - 0.17] * 2, color=c, lw=7, alpha=0.45, solid_capstyle="round")
        ax.plot([ft], [yi - 0.17], "o", color=c, ms=9)
        ax.plot([fh], [yi - 0.17], "D", color=c, ms=8)
        ax.text(max(bh, fh) + 0.04, yi, f"{mb} -> {mf}" if mb != mf else f"{mf} (same)", va="center", fontsize=10.5, color=MUTED)
    ax.axvspan(0, 0.6, color=OK, alpha=0.06)
    ax.axvline(0.6, color=OK, lw=1.2, ls="--")
    ax.axvline(1.0, color=BAD, lw=1.2, ls="--")
    ax.text(0.6, len(rows) - 0.4, " 0.6x: margin rule, typical", color=OK, fontsize=10)
    ax.text(1.0, len(rows) - 0.4, " 1.0x rated (heat over minutes)", color=BAD, fontsize=10)
    ax.set_yticks(y)
    ax.set_yticklabels([r[0] for r in rows], fontsize=12.5)
    ax.set_xlim(0, 2.25)
    ax.set_xlabel("average torque / rated torque   (circle = typical clip, diamond = hardest clip)")
    ax.grid(True, axis="x", lw=0.5)
    ax.plot([], [], color=TODAY_COL, lw=7, alpha=0.5, label="Build B today's motors, no hands")
    ax.plot([], [], color=hexc(NEWM["X8-120"]), lw=7, alpha=0.6, label="final motors, 1 kg hands")
    ax.legend(loc="lower right")
    save(fig, "torque_use", "How hard each motor works: 138 dance / motion clips",
         "docs/ACTUATORS.md 2.2 (the 'safe' library tracker replayed unchanged). Elbow final = X8-120 scaled from the X10-200 run.")


def p_fea_margins():
    from review_board import fea_rows
    rows = fea_rows()
    key = lambda r: (r["slot"].replace("RL_", "LL_").replace("RH_", "LH_").replace("right_leg", "left_leg"), r["role"])  # noqa: E731
    groups = {}
    for r in rows:
        groups.setdefault(key(r), []).append(r)
    order = sorted(groups.items(), key=lambda kv: -min(min(r["motion"]["safety_factor_bulk"], r["stall"]["safety_factor_bulk"]) for r in kv[1]))
    fig, ax = plt.subplots(figsize=(15, 9.6))
    fig.subplots_adjust(left=0.36, right=0.97, top=0.88, bottom=0.07)
    for i, ((slot, role), rs) in enumerate(order):
        for r in rs:
            side = "L" if r["slot"].startswith(("LL", "LH", "PG_left")) else "R"
            dy = 0.18 if side == "L" else -0.18
            mo, st = r["motion"]["safety_factor_bulk"], r["stall"]["safety_factor_bulk"]
            mm = min(mo, st)
            col = OK if mm >= 2 else WARN if mm >= 1.5 else BAD
            ax.barh(i + dy, mm, height=0.32, color=col, alpha=0.85)
            ax.plot([mo], [i + dy], "|", color=FG, ms=12, mew=2)
            pr = r.get("print") or {}
            if pr and "PLA" in r["material"]:
                ax.plot([pr["flat_margin_bulk"]], [i + dy], "o", color="#b7a6ff", ms=6)
            ax.text(min(mm, 15.2) + 0.15, i + dy, f"{side} {mm:.1f}x", va="center", fontsize=9.5, color=MUTED)
    ax.set_yticks(range(len(order)))
    lab = []
    for (slot, role), rs in order:
        r = rs[0]
        lab.append(f"{r['slot_name']} {role}: {r['part'][:34]}  [{'7075' if '7075' in r['material'] else 'PLA'}]")
    ax.set_yticklabels(lab, fontsize=10.5)
    ax.axvline(1, color=BAD, lw=1.2, ls="--")
    ax.axvline(2, color=OK, lw=1.0, ls=":")
    ax.set_xlim(0, 16)
    ax.set_xlabel("margin = allowable / bulk stress (PLA 25 MPa solid, 7075-T6 335 MPa)")
    ax.grid(True, axis="x", lw=0.5)
    ax.plot([], [], "|", color=FG, ms=12, mew=2, label="motion case")
    ax.plot([], [], "o", color="#b7a6ff", label="PLA printed flat (real stress directions)")
    ax.barh([], [], color=OK, label="bar = worst of motion / motor stall")
    ax.legend(loc="upper right", fontsize=10.5)
    save(fig, "fea_margins", "Strength margin of every part in a motor's load path",
         "Finite elements (fTetWild + skfem), loads from the recorded motions and the motor's stall torque. L / R per part.")


def p_bearings():
    b = json.loads((ROOT / "out/cad/bearings.json").read_text(encoding="utf-8"))
    rows = [e for e in b["joints"] if not e["excluded"] and e.get("F_rad_peak_N")]
    rows.sort(key=lambda e: (e["joint"][3:], e["joint"][:2]))
    fig, ax = plt.subplots(figsize=(14, 8.5))
    fig.subplots_adjust(left=0.2, right=0.97, top=0.87, bottom=0.08)
    for i, e in enumerate(rows):
        C0 = b["ratings"][e["kind"]]["C0"]
        pk = e["F_rad_peak_N"] / e["bearings"] / C0
        p95 = e["F_rad_p95_N"] / e["bearings"] / C0
        col = OK if pk < 0.5 else WARN if pk < 1.0 else BAD
        ax.barh(i, pk, color=col, alpha=0.85, height=0.62)
        ax.plot([p95], [i], "o", color=FG, ms=6)
        ax.text(pk + 0.02, i, f"{e['F_rad_peak_N']:.0f} N ({e['worst_motion']})", va="center", fontsize=9.5, color=MUTED)
    ax.set_yticks(range(len(rows)))
    ax.set_yticklabels([f"{e['joint']}  {e['bearings']} x {e['kind']}" for e in rows], fontsize=10)
    ax.axvline(1.0, color=BAD, lw=1.2, ls="--")
    ax.set_xlabel("peak radial load per bearing / static rating C0   (dot = 95th percentile)")
    ax.set_xlim(0, 2.1)
    ax.grid(True, axis="x", lw=0.5)
    save(fig, "bearing_loads", "Bearing loads in the 17 recorded motions",
         "608: C0 1.37 kN, C 3.45 kN. Revolute29 / 119 = the knee four-bar's pivots, Revolute88 = the foot pivot. "
         "Fix: two 608s per pivot, or a 6001 / 6201.")


def p_ankle_gap():
    sh = json.loads((ROOT / "out/cad/ankle_shift.json").read_text(encoding="utf-8"))
    fig, ax = plt.subplots(figsize=(12, 6.6))
    fig.subplots_adjust(left=0.08, right=0.97, top=0.84, bottom=0.11)
    for side, col, nm in (("LL", LEFT, "left"), ("RL", RIGHT, "right")):
        d = sh["sides"][side]["min_gap_mm"]
        x = [int(k) for k in d]
        ax.plot(x, [d[k] for k in d], "o-", color=col, lw=2.4, label=f"{nm} leg (worst: {sh['sides'][side]['where']['0']})")
        ax.annotate(f"{d['10']:+.1f} mm", (10, d["10"]), xytext=(14, -18), textcoords="offset points", color=col, fontsize=12,
                    fontweight="bold")
    ax.axhline(0, color=BAD, lw=1.3)
    ax.axhspan(-8, 0, color=BAD, alpha=0.08)
    ax.axvline(10, color=FG, lw=1.2, ls="--")
    ax.text(10.3, 17.5, "chosen: 10 mm", color=FG, fontsize=12)
    ax.set_xlabel("ankle motor B moved outboard along its axis [mm]")
    ax.set_ylabel("closest approach of the motor to the 290 mm rod [mm]")
    ax.set_ylim(-7, 20)
    ax.grid(True, lw=0.5)
    ax.legend(loc="upper left")
    save(fig, "ankle_gap", "Why ankle motor B moved 10 mm out",
         "Smallest gap between the X6-60's real outline and the 290 mm tie rod over all 17 motions (negative = they collide). "
         "10 mm gives 6.8 / 4.3 mm; more widens the standoff for nothing.")


def p_ankle_linkage():
    a = json.loads((ROOT / "out/cad/ankle_b_linkage.json").read_text(encoding="utf-8"))
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16, 7.2), gridspec_kw={"width_ratios": [1.5, 1]})
    fig.subplots_adjust(left=0.06, right=0.98, top=0.84, bottom=0.2, wspace=0.28)
    mos = a["motions"]
    x = np.arange(len(mos))
    for k, (side, col) in enumerate((("LL", LEFT), ("RL", RIGHT))):
        r = a["rods"][f"{side}_210mm_tie_rod_v1_1"]["per_motion"]
        ax1.bar(x + (k - 0.5) * 0.38, [r[m]["motor_deg_max"] for m in mos], width=0.38, color=col,
                label={"LL": "left", "RL": "right"}[side])
    ax1.set_xticks(x)
    ax1.set_xticklabels(mos, rotation=55, ha="right", fontsize=10)
    ax1.set_ylabel("motor B angle error, worst frame [deg]")
    ax1.set_title("Moved ankle vs the simulated one, per motion", loc="left")
    ax1.grid(True, axis="y", lw=0.5)
    ax1.legend()
    rods = [("LL_210mm_tie_rod_v1_1", "left 210 (moved)"), ("LL_290mm_tie_rod_v1_1", "left 290"),
            ("RL_210mm_tie_rod_v1_1", "right 210 (moved)"), ("RL_290mm_tie_rod_v1_1", "right 290")]
    for i, (rk, nm) in enumerate(rods):
        r = a["rods"][rk]["all"]
        o, n = r["rod_vs_pin_plane_deg_old"], r["rod_vs_pin_plane_deg_new"]
        ax2.plot(o, [i + 0.15] * 2, color=TODAY_COL, lw=8, solid_capstyle="round", alpha=0.6)
        ax2.plot(n, [i - 0.15] * 2, color=hexc(NEWM["X6-60"]), lw=8, solid_capstyle="round")
    ax2.set_yticks(range(len(rods)))
    ax2.set_yticklabels([n for _, n in rods])
    ax2.axvline(0, color=MUTED, lw=1)
    ax2.set_xlabel("rod's angle out of its crank pin's plane [deg]")
    ax2.set_title("What each rod's top joint must swing", loc="left")
    ax2.plot([], [], color=TODAY_COL, lw=8, alpha=0.6, label="before the move")
    ax2.plot([], [], color=hexc(NEWM["X6-60"]), lw=8, label="after")
    ax2.legend(loc="lower right")
    ax2.grid(True, axis="x", lw=0.5)
    save(fig, "ankle_linkage", "Does moving motor B change the ankle the simulator trained on?",
         "Left: the motor angle that puts the foot where the simulator had it (max 0.34 deg left, 0.58 deg right). Right: rod-top "
         "misalignment: the 290 rods (unchanged) already swing ~3 deg, so rod-end bearings at all four tops cover it.")


def p_elbow():
    ej = json.loads((ROOT / "out/cad/elbow_fork.json").read_text(encoding="utf-8"))
    J = json.loads(C.FRAMES_JSON.read_text(encoding="utf-8"))["joints"]
    fig, axs = plt.subplots(1, 3, figsize=(17, 7), gridspec_kw={"width_ratios": [1, 1, 1.1]})
    fig.subplots_adjust(left=0.05, right=0.98, top=0.82, bottom=0.11, wspace=0.28)
    for ax, s in zip(axs[:2], ("LH", "RH")):
        o = ej["sides"][s]
        bc = np.asarray(o["anchor_vs_bearing"]["Revolute125"]["bearing_centre_w"])
        def p(n):
            a = np.asarray(J[f"{s}_{n}"]["anchor0_w"])
            return (a[[0, 2]] - bc[[0, 2]]) * 1000
        for n, col, lab in (("Revolute125", BAD, "125 (plate A closure)"), ("Revolute127", WARN, "127 (plate B closure)"),
                            ("Revolute123", "#b7a6ff", "123"), ("Revolute44", "#7fd1ff", "44")):
            q = p(n)
            if np.linalg.norm(q) < 8:
                ax.plot(*q, "o", color=col, ms=11, mec=BG, mew=1.5, label=f"{lab}: {np.linalg.norm(q):.2f} mm off")
                ax.annotate("", xy=q, xytext=(0, 0), arrowprops=dict(arrowstyle="->", color=col, lw=1.6))
        ax.plot(0, 0, "P", color=OK, ms=16, mec=BG, label="the forearm's 6 mm bearings (CAD)")
        circ = plt.Circle((0, 0), 3.0, fill=False, ec=OK, ls=":", lw=1)
        ax.add_patch(circ)
        ax.set_xlim(-7, 7)
        ax.set_ylim(-7, 7)
        ax.set_aspect("equal")
        ax.grid(True, lw=0.5)
        ax.set_xlabel("x from the bearing axis [mm]")
        ax.set_ylabel("z [mm]")
        ax.set_title(f"{'Left' if s == 'LH' else 'Right'} elbow: pins {o['pin_offset_in_forearm_mm']:.2f} mm apart", loc="left")
        ax.legend(loc="lower left", fontsize=9.5)
    ax = axs[2]
    for s, col in (("LH", LEFT), ("RH", RIGHT)):
        k = np.asarray(ej["sides"][s]["plate_B_stretch_mm_by_link_angle"])
        ax.plot(k[:, 0], k[:, 1], "o-", color=col, lw=2.2, ms=4,
                label=f"{'left' if s == 'LH' else 'right'}: closure gap p95 {ej['sides'][s]['recorded_gap_mm']['125']['p95']} / "
                      f"{ej['sides'][s]['recorded_gap_mm']['127']['p95']} mm")
    ax.axhline(0, color=MUTED, lw=1)
    ax.set_xlabel("elbow link angle from the export pose [deg]")
    ax.set_ylabel("how far plate B's pin must stretch [mm]")
    ax.set_title("The two plates fight once the elbow moves", loc="left")
    ax.grid(True, lw=0.5)
    ax.legend(loc="upper left", fontsize=10)
    save(fig, "elbow_fork", "Why the simulated right elbow binds: two loop-joint anchors off the pin",
         "In your CAD both hanger plates and the forearm's two bearings share one axis. In the plant USD, joints 125 / 127 sit "
         "2.3-4.7 mm off it, so the loop only closes at the export pose. The real elbow should not bind.")


def main() -> int:
    tel = telemetry()
    p_envelopes()
    p_joint_ts(tel, "legs", "torque_speed_legs", "Legs: torque and speed in use vs what the motors give")
    p_joint_ts(tel, "arms", "torque_speed_arms", "Arms: torque and speed in use vs what the motors give")
    p_use_ratio()
    p_fea_margins()
    p_bearings()
    p_ankle_gap()
    p_ankle_linkage()
    p_elbow()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
