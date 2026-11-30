r"""Picture review board for the final-hardware CAD work: motor maps, old vs new fit per joint, stress maps, the
printed-part verdict map, bearings and the ankle before / after, all from the real CAD meshes and results, so the
designer can check every step and point at a numbered picture.

    python tools/review_board.py [group ...]      -> out/review/<slug>.png

Groups: motors, fit, verdict, fea, bearings, ankle, lineup (default: all). Off-screen VTK (pyvista), one view at a
time: light on the machine. Charts: tools/review_plots.py. Page: tools/review_page.py.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import pyvista as pv
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402

ROOT = C.ROOT
OUT = ROOT / "out/review"
OLD, NEW, PRE = ROOT / "data/robot", ROOT / "data/robot_final2", ROOT / "data/robot_final2_pre_ankle_b"
WBC = C.WBC
pv.global_theme.allow_empty_mesh = True

# ------------------------------------------------------------------ palette (linear-ish sRGB 0..1)
GREY = (0.47, 0.49, 0.52)          # printed, unchanged
ALU = (0.74, 0.76, 0.79)           # aluminium extrusions / plates, unchanged
STEEL = (0.60, 0.63, 0.67)
DARK = (0.17, 0.18, 0.20)          # motors in context, hands
CHANGED = (0.96, 0.62, 0.22)       # re-designed printed part
REMACH = (0.86, 0.71, 0.30)        # re-machined aluminium
NEWM = {"X8-120": (0.22, 0.48, 0.96), "X10-200": (0.94, 0.36, 0.20), "X6-60": (0.14, 0.72, 0.46),
        "X8 Pro": (0.56, 0.46, 0.96)}
OLDM = {"X10-S2": (0.80, 0.42, 0.56), "X10 1:7": (0.22, 0.66, 0.72), "X8 Pro": (0.56, 0.46, 0.96)}

# joint (left side), name, final motor, on the robot today, in the original CAD
JOINTS = [("PG_left_leg_pitch", "Hip roll", "X8-120", "not installed", "X10-S2"),
          ("PG_left_leg_roll", "Hip yaw", "X8-120", "X10 1:7", "X10 1:7"),
          ("LL_hip_joint", "Hip pitch", "X8-120", "CEM-60", "X10-S2"),
          ("LL_knee_actuator_joint", "Knee", "X10-200", "CEM-60", "X10-S2"),
          ("LL_Revolute67", "Ankle A", "X6-60", "X8 Pro", "X8 Pro"),
          ("LL_Revolute81", "Ankle B", "X6-60", "X8 Pro", "X8 Pro"),
          ("LH_yaw", "Shoulder pitch", "X10-200", "X10 1:7", "X10 1:7"),
          ("LH_pitch", "Shoulder roll", "X8-120", "X8 Pro", "X8 Pro"),
          ("LH_roll", "Upper-arm twist", "X8 Pro", "X8 Pro", "X8 Pro"),
          ("LH_elbow_joint", "Elbow", "X8-120", "X8 Pro", "X8 Pro"),
          ("LH_wrist_roll", "Wrist roll", "X8 Pro", "X8 Pro", "X8 Pro")]
MOT = {  # rated / peak N m, rated / no-load rpm, kg, dia x len mm
    "X8-120": (43, 120, 127, 158, 1.40, 96, 76), "X10-200": (60, 170, 74, 80, 1.64, 124, 63.5),
    "X6-60": (20, 60, 153, 176, 0.82, 80, 67.5), "X10 1:7": (15, 40, 165, 186, 1.15, 122, 53),
    "X8 Pro": (10, 25, 110, 160, 0.71, 98, 51), "CEM-60": (60, 75, 60, 80, 0.93, 100, 56),
    "X10-S2": (50, 100, 50, 54, 1.70, 122, 74)}


def font(size, bold=False):
    for f in (("segoeuib.ttf" if bold else "segoeui.ttf"), "arial.ttf",
              ("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf")):
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            continue
    return ImageFont.load_default()


def old_family(part):
    p = part.lower()
    if "x10_s2" in p:
        return "X10-S2"
    if "x8_pro" in p:
        return "X8 Pro"
    if "rmd_x10" in p:
        return "X10 1:7"
    return None


# ------------------------------------------------------------------ meshes
def load_robot(data: Path, bodies_only=None):
    bodies = json.loads((data / "bodies.json").read_text(encoding="utf-8"))
    rob = []
    for b, info in bodies.items():
        if bodies_only is not None and b not in bodies_only:
            continue
        f = data / "mesh" / f"{b}.npz"
        if not f.exists():
            continue
        z = np.load(f)
        rob.append(dict(body=b, T=np.asarray(info["T_world"]), v=z["verts"].astype(np.float32),
                        f=z["faces"].astype(np.int64), pid=z["part_id"].astype(np.int64),
                        parts=[str(p) for p in z["parts"]]))
    return rob


def build(rob, color_fn, center=None, radius=None, TB=None):
    """One PolyData (cell 'rgb') of every part color_fn colours (None = left out), optionally cropped to a sphere:
    whole parts whose centre lies inside it (no sliced edges), trimmed only far out (2.4 x radius)."""
    pts, fcs, rgb, off = [], [], [], 0
    for e in rob:
        cols = [color_fn(e["body"], p) for p in e["parts"]]
        ok = np.array([c is not None for c in cols])
        if not ok.any():
            continue
        T = (TB or {}).get(e["body"], e["T"])
        V = e["v"] @ T[:3, :3].T.astype(np.float32) + T[:3, 3].astype(np.float32)
        keep = ok[e["pid"]]
        F = e["f"]
        if center is not None:
            d = np.linalg.norm(V[F[:, 0]] - center, axis=1)
            n = np.bincount(e["pid"], minlength=len(cols)).astype(float)
            cen = np.stack([np.bincount(e["pid"], V[F[:, 0], k], minlength=len(cols)) for k in range(3)], 1) / np.maximum(n, 1)[:, None]
            near = np.linalg.norm(cen - center, axis=1) < radius
            keep &= near[e["pid"]] & (d < radius * 2.4)
        if not keep.any():
            continue
        Fk = F[keep]
        used, inv = np.unique(Fk, return_inverse=True)
        carr = np.array([c if c is not None else (0, 0, 0) for c in cols], dtype=np.float32)
        pts.append(V[used])
        fcs.append(inv.reshape(-1, 3) + off)
        rgb.append((carr[e["pid"][keep]] * 255).astype(np.uint8))
        off += len(used)
    if not pts:
        return None
    m = pv.PolyData.from_regular_faces(np.vstack(pts), np.vstack(fcs))
    m.cell_data["rgb"] = np.vstack(rgb)
    return m


def parts_mesh(rob, keys, TB=None):
    """PolyData of the given (body, part) keys, world frame."""
    want = {}
    for b, p in keys:
        want.setdefault(b, set()).add(p)
    return build([e for e in rob if e["body"] in want], lambda b, p: (1, 1, 1) if p in want.get(b, ()) else None, TB=TB)


# ------------------------------------------------------------------ colouring
RED = json.loads((ROOT / "out/cad/redesign.json").read_text(encoding="utf-8"))
SLOT = {s["joint"]: s for s in RED["slots"]}
CHANGED_KEYS = {tuple(k.split("/", 1)) for k in RED["parts"] if "/ACT_" not in k}
METAL = {(s.get("output_part") or {}).get("part") for s in RED["slots"] if (s.get("output_part") or {}).get("material")}
for s in RED["slots"]:
    for r in s.get("remachine") or []:
        METAL.add(r["part"] if isinstance(r, dict) else r)


def base_color(part):
    c = C.classify(part)
    return {"printed": GREY, "aluminium": ALU, "steel": STEEL, "motor": DARK, "hand": DARK}[c]


def color_new(highlight=True):
    def f(body, part):
        if C.LEGACY.search(part):
            return None
        if part.startswith("ACT_"):
            return NEWM[part.split("_")[1]]
        if "rmd" in part.lower():
            return NEWM["X8 Pro"]
        if highlight and (body, part) in CHANGED_KEYS:
            cls = C.classify(part)
            return REMACH if (part in METAL or cls == "aluminium") else CHANGED
        return base_color(part)
    return f


def color_old(body, part):
    if C.LEGACY.search(part):
        return None
    fam = old_family(part)
    if fam:
        return OLDM[fam]
    return base_color(part)


# ------------------------------------------------------------------ rendering
def slot_centre(j):
    s = SLOT.get(j)
    if s:
        R, O = np.asarray(s["frame"]["R"]), np.asarray(s["frame"]["O_m"])
        L = MOT[s["motor"]][6]
        return O + R @ np.array([0.0, 0.0, (s["output_face_mm"] + L / 2) / 1000.0]), R[:, 2]
    fit = {e["joint"]: e for e in json.loads((ROOT / "out/actuators/fit.json").read_text(encoding="utf-8"))}[j]
    a, ax = np.asarray(fit["anchor"]), np.asarray(fit["axis"])
    return a + ax * fit["back"] * 0.026, ax


def shoot(meshes, cam, target, size=(1600, 1100), lens=50.0, up=(0, 0, 1), ghosts=(), points=(), ssao=True):
    """meshes: PolyData with cell 'rgb'; ghosts: (PolyData, colour, opacity); points: (xyz array, colour, size).
    Returns (PIL image, project(world points) -> pixel coords)."""
    pl = pv.Plotter(off_screen=True, window_size=list(size), lighting="three lights")
    pl.set_background("#0d0e11", top="#1e2127")
    for m in meshes:
        if m is not None and m.n_cells:
            pl.add_mesh(m, scalars="rgb", rgb=True, smooth_shading=True, split_sharp_edges=True, feature_angle=34,
                        specular=0.35, specular_power=28, ambient=0.16, diffuse=0.88, show_scalar_bar=False)
    for g, col, op in ghosts:
        if g is not None and g.n_cells:
            pl.add_mesh(g, color=col, opacity=op, smooth_shading=True, specular=0.6, ambient=0.4)
    for P, col, sz in points:
        if len(P):
            pl.add_points(np.asarray(P), color=col, point_size=sz, render_points_as_spheres=True)
    if ghosts:
        pl.enable_depth_peeling(8)
    elif ssao:
        try:
            pl.enable_ssao(radius=0.012, bias=0.0006, kernel_size=96, blur=True)
        except Exception:  # noqa: BLE001
            pass
    pl.camera_position = [tuple(cam), tuple(target), up]
    pl.camera.view_angle = float(np.degrees(2 * np.arctan(36.0 * size[1] / size[0] / 2 / lens)))
    pl.camera.clipping_range = (0.01, 20.0)
    pl.enable_anti_aliasing("ssaa")
    img = pl.screenshot(return_img=True)
    im = Image.fromarray(img)
    pl.close()
    return im, project_with(cam, target, (im.width, im.height), lens, up)


def project_with(cam, target, size, lens, up=(0, 0, 1)):
    """Projection for a camera without rendering (pinhole, same as shoot)."""
    cam, target, up = np.asarray(cam, float), np.asarray(target, float), np.asarray(up, float)
    f = target - cam
    f /= np.linalg.norm(f)
    r = np.cross(f, up)
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    W, H = size
    fy = (H / 2) / np.tan(np.arctan(36.0 * H / W / 2 / lens))

    def project(P):
        out = []
        for p in np.atleast_2d(P):
            d = np.asarray(p) - cam
            z = d @ f
            out.append((W / 2 + fy * (d @ r) / z, H / 2 - fy * (d @ u) / z))
        return out
    return project


def wrap(text, f, width):
    out, cur = [], ""
    for w in text.split(" "):
        t = (cur + " " + w).strip()
        if f.getlength(t) > width and cur:
            out.append(cur)
            cur = w
        else:
            cur = t
    return out + ([cur] if cur else [])


def header(im, title, lines=(), h=None, key=()):
    """A title band above the picture; key = [(colour, text)] drawn as a row of swatches under the text."""
    W = im.width
    key = list(key) or list(im.info.get("key", []))
    lines = [w for ln in lines if ln for w in wrap(ln, font(24), W - 70)]
    fk = font(21)
    rows, x, cur = [], 34, []
    for col, txt in key:
        wdt = 34 + fk.getlength(txt) + 28
        if cur and x + wdt > W - 30:
            rows.append(cur)
            cur, x = [], 34
        cur.append((x, col, txt))
        x += wdt
    if cur:
        rows.append(cur)
    h = h or (78 + 34 * len(lines) + 34 * len(rows) + (8 if rows else 0))
    out = Image.new("RGB", (W, im.height + h), (13, 14, 17))
    out.paste(im, (0, h))
    d = ImageDraw.Draw(out)
    d.text((32, 18), title, font=font(38, True), fill=(236, 238, 242))
    for i, ln in enumerate(lines):
        d.text((34, 72 + 34 * i), ln, font=font(24), fill=(170, 176, 186))
    y0 = 78 + 34 * len(lines) + 4
    for r, row in enumerate(rows):
        for x, col, txt in row:
            c255 = tuple(int(255 * c) for c in col)
            d.rounded_rectangle([x, y0 + 34 * r + 3, x + 22, y0 + 34 * r + 23], 4, fill=c255)
            d.text((x + 32, y0 + 34 * r), txt, font=fk, fill=(210, 214, 222))
    return out


def callouts(im, items, margin=26, box_w=330, top=20, force=None):
    """items: (pixel xy, [line, ...], colour). Labels stacked in the left / right margin columns (or all in one:
    force="L" / "R"), leader lines in."""
    d = ImageDraw.Draw(im)
    f1, f2 = font(23, True), font(19)
    W, H = im.size
    for side in ("L", "R"):
        group = sorted([it for it in items if (force or ("L" if it[0][0] < W / 2 else "R")) == side],
                       key=lambda it: it[0][1])
        y_next = top
        for (x, y), lines, col in group:
            hgt = 30 + 24 * (len(lines) - 1)
            ly = max(y_next, min(y - hgt / 2, H - hgt - 10))
            bx = margin if side == "L" else W - margin - box_w
            c255 = tuple(int(255 * c) for c in col)
            d.rounded_rectangle([bx, ly, bx + box_w, ly + hgt + 10], 8, fill=(18, 20, 24), outline=c255, width=2)
            d.text((bx + 12, ly + 5), lines[0], font=f1, fill=(240, 242, 245))
            for i, ln in enumerate(lines[1:]):
                d.text((bx + 12, ly + 33 + 24 * i), ln, font=f2, fill=(178, 184, 194))
            ax = bx + box_w if side == "L" else bx
            d.line([(ax, ly + (hgt + 10) / 2), (x, y)], fill=c255, width=2)
            d.ellipse([x - 6, y - 6, x + 6, y + 6], fill=c255, outline=(255, 255, 255), width=2)
            y_next = ly + hgt + 22
    return im


def legend(im, entries, x=30, y=None, row=30, inline=False):
    """Colour key: by default handed to header() (drawn in the title band, never over the picture)."""
    if not inline:
        im.info["key"] = list(im.info.get("key", [])) + list(entries)
        return im
    d = ImageDraw.Draw(im)
    f = font(21)
    y = y if y is not None else im.height - row * len(entries) - 24
    for i, (col, txt) in enumerate(entries):
        c255 = tuple(int(255 * c) for c in col)
        d.rounded_rectangle([x, y + i * row + 4, x + 22, y + i * row + 24], 4, fill=c255)
        d.text((x + 34, y + i * row), txt, font=f, fill=(210, 214, 222))
    return im


def save(im, slug):
    OUT.mkdir(parents=True, exist_ok=True)
    p = OUT / f"{slug}.png"
    im.save(p)
    im.convert("RGB").save(OUT / f"{slug}.jpg", quality=88)
    print("WROTE", slug, im.size, flush=True)


# ------------------------------------------------------------------ groups
def bbox(rob):
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for e in rob:
        V = e["v"][:: max(1, len(e["v"]) // 2000)] @ e["T"][:3, :3].T + e["T"][:3, 3]
        lo, hi = np.minimum(lo, V.min(0)), np.maximum(hi, V.max(0))
    return lo, hi


def full_view(c, off, dist=2.3, shift=0.30):
    """Camera for a whole-robot view: from direction off at dist, the robot pushed left to leave a label column."""
    f = -np.asarray(off, float) / np.linalg.norm(off)
    r = np.cross(f, [0, 0, 1])
    r /= np.linalg.norm(r)
    tgt = c + r * shift
    return tgt - f * dist, tgt


def g_motors(new, old):
    lo, hi = bbox(new)
    c = (lo + hi) / 2
    size, lens = (1700, 2000), 50
    views = {"front": np.array([2.9, 1.9, 0.55]), "back": np.array([-2.9, 1.9, 0.55])}
    M_new, M_old = build(new, color_new(False)), build(old, color_old)
    for name, off in views.items():
        for which, mesh in (("new", M_new), ("old", M_old)):
            if which == "old" and name == "back":
                continue
            cam, tgt = full_view(c, off)
            im, proj = shoot([mesh], cam, tgt, size=size, lens=lens, ssao=False)
            items = []
            for j, nm, fin, today, cad in JOINTS:
                for side_j in (j,):
                    pos, _ = slot_centre(side_j)
                    (px, py), = proj([pos])
                    if which == "new":
                        lines = [f"{nm}: {fin}", f"today {today}" + ("" if fin != today else " (kept)")]
                        col = NEWM[fin]
                    else:
                        lines = [f"{nm}: {cad}", "in the original CAD"]
                        col = OLDM[cad]
                    items.append(((px, py), lines, col))
                    break
            im = callouts(im, items, box_w=300, top=30, force="R")
            if which == "new":
                ttl = f"Which motor is where: final build ({'front' if name == 'front' else 'back'})"
                sub = ["Left side labelled; the right side mirrors it. Colour = motor type. 'today' = what is on the robot now."]
                leg = [(NEWM["X8-120"], "X8-120  43 / 120 N m, 1.40 kg (10 of them)"),
                       (NEWM["X10-200"], "X10-200  60 / 170 N m, 1.64 kg (4)"),
                       (NEWM["X6-60"], "X6-60  20 / 60 N m, 0.82 kg (4)"),
                       (NEWM["X8 Pro"], "X8 Pro  10 / 25 N m, kept (twist, wrist)")]
            else:
                ttl = "What the original CAD had (your assembly, before the swap)"
                sub = ["Same view. X10-S2 1:35 is no longer sold, so the robot carries CEM-60s there today."]
                leg = [(OLDM["X10-S2"], "X10-S2 1:35  50 / 100 N m, 1.70 kg, 122 x 74 mm"),
                       (OLDM["X10 1:7"], "X10 1:7  15 / 40 N m, 1.15 kg, 122 x 53 mm"),
                       (OLDM["X8 Pro"], "X8 Pro 1:9  10 / 25 N m, 0.71 kg, 98 x 51 mm")]
            im = legend(im, leg)
            save(header(im, ttl, sub), f"motors_{which}_{name}")


# per joint: view direction (world, from the motor centre toward the camera), distance, crop radius
FIT_VIEWS = {"PG_left_leg_pitch": ((-0.75, 0.55, -0.05), 0.55, 0.24),
             "PG_left_leg_roll": ((0.55, 0.70, -0.30), 0.55, 0.24),
             "LL_hip_joint": ((0.30, 0.92, 0.12), 0.55, 0.24),
             "LL_knee_actuator_joint": ((0.35, 0.92, 0.10), 0.55, 0.24),
             "LL_Revolute67": ((0.55, 0.80, 0.15), 0.60, 0.26),
             "LH_yaw": ((0.35, 0.88, 0.32), 0.58, 0.25),
             "LH_pitch": ((0.80, 0.55, 0.20), 0.55, 0.24),
             "LH_elbow_joint": ((0.45, 0.85, 0.12), 0.55, 0.24)}


def fea_rows():
    """The per-part results (re-scored by fea_parts.py --repeak); fea/summary.json predates that and is stale."""
    rows = [json.loads(f.read_text(encoding="utf-8")) for f in sorted((ROOT / "out/cad/fea").glob("*__*.json"))]
    return [r for r in rows if "error" not in r]


def g_fit(new, old):
    fit = {e["joint"]: e for e in json.loads((ROOT / "out/actuators/fit.json").read_text(encoding="utf-8"))}
    fea = fea_rows()
    size = (1150, 950)
    for j, (dirv, dist, crop) in FIT_VIEWS.items():
        jn = [x for x in JOINTS if x[0] == j][0]
        s = SLOT[j]
        tgt, _ = slot_centre(j)
        if j == "LL_Revolute67":
            tgt = (slot_centre("LL_Revolute67")[0] + slot_centre("LL_Revolute81")[0]) / 2
        dv = np.asarray(dirv, float)
        cam = tgt + dv / np.linalg.norm(dv) * dist
        old_keys = []
        for jj in ([j, "LL_Revolute81"] if j == "LL_Revolute67" else [j]):
            for b, p in fit[jj]["own_parts"]:
                old_keys.append((b, p))
        ghost = parts_mesh(old, old_keys)
        nohand = lambda fn: (lambda b, p: None if p.lower().startswith("aero_") else fn(b, p))  # noqa: E731
        m_old = build(old, nohand(color_old), center=tgt, radius=crop)
        m_new = build(new, nohand(color_new(True)), center=tgt, radius=crop)
        im_old, proj = shoot([m_old], cam, tgt, size=size)
        im_new, _ = shoot([m_new], cam, tgt, size=size, ghosts=[(ghost, (1.0, 1.0, 1.0), 0.30)])
        # every motor in view, named (both panels share the camera)
        tags_old, tags_new = [], []
        for jj, nm2, fin2, today2, cad2 in JOINTS:
            for js in {jj, jj.replace("LL_", "RL_").replace("LH_", "RH_").replace("_left_", "_right_")}:
                try:
                    pos, _ = slot_centre(js)
                except KeyError:
                    continue
                if np.linalg.norm(pos - tgt) > crop * 0.95:
                    continue
                (px, py), = proj([pos])
                if not (40 < px < size[0] - 40 and 90 < py < size[1] - 40):
                    continue
                sd = "R " if js[:2] in ("RL", "RH") or "_right_" in js else ""
                tags_old.append(((px, py), [f"{sd}{nm2}: {cad2}"], OLDM[cad2]))
                tags_new.append(((px, py), [f"{sd}{nm2}: {fin2}"], NEWM[fin2]))
        im_old = callouts(im_old, tags_old, box_w=270, top=80)
        im_new = callouts(im_new, tags_new, box_w=270, top=80)
        d1, d2 = ImageDraw.Draw(im_old), ImageDraw.Draw(im_new)
        d1.text((24, 18), f"BEFORE  original CAD: {jn[4]}", font=font(28, True), fill=(236, 238, 242))
        d2.text((24, 18), f"AFTER  {s['motor']} (white ghost = the old motor)", font=font(28, True), fill=(236, 238, 242))
        both = Image.new("RGB", (size[0] * 2 + 6, size[1]), (40, 42, 48))
        both.paste(im_old, (0, 0))
        both.paste(im_new, (size[0] + 6, 0))
        oe, ne = fit[j]["old_envelope_mm"], MOT[s["motor"]]
        mp, op = s.get("mount_part") or {}, s.get("output_part") or {}
        cut = ", ".join(c["part"] for c in s.get("cut") or [])
        rem = ", ".join((r["part"] if isinstance(r, dict) else r) for r in s.get("remachine") or [])
        rows = [r for r in fea if r["slot"] == j]
        fe = "; ".join(f"{r['part']} ({'7075' if '7075' in r['material'] else 'PLA'}) {min(r['motion']['safety_factor_bulk'], r['stall']['safety_factor_bulk']):.1f}x"
                       for r in rows)
        lines = [f"Old envelope {oe['dia']:.0f} x {oe['len']:.0f} mm  ->  {s['motor']} {ne[5]:.0f} x {ne[6]:.1f} mm, {ne[4]:.2f} kg, "
                 f"{ne[0]} / {ne[1]} N m.  Output face {s['output_face_mm']:+.1f} mm from the old one.  Robot today: {jn[3]}.",
                 f"Mount: {mp.get('part', '-')}: {mp.get('bolts', '-')}",
                 f"Driven: {op.get('part', '-')}" + (f": {op['bolts']}" if op.get("bolts") else "") + (f"  ({op['material']})" if op.get("material") else ""),
                 f"Cut for clearance: {cut or 'nothing'}" + (f".  Re-machined: {rem}" if rem else ""),
                 f"Strength (worst of motion / stall, solid PLA 25 MPa, 7075 335 MPa): {fe or 'no new load path'}"]
        out = header(both, f"{jn[1]}: {jn[4]} -> {s['motor']}", lines,
                     key=[(CHANGED, "re-designed printed part"), (REMACH, "re-machined aluminium"),
                          (NEWM[s["motor"]], f"new motor ({s['motor']})"), (OLDM[jn[4]], f"old CAD motor ({jn[4]})"),
                          ((1.0, 1.0, 1.0), "white ghost = the old motor's place")])
        save(out, f"fit_{jn[1].lower().replace(' ', '_').replace('-', '_')}")


def margin(r):
    return min(r["motion"]["safety_factor_bulk"], r["stall"]["safety_factor_bulk"])


def mcol(m, metal=False):
    if m >= 3:
        return (0.20, 0.74, 0.42)
    if m >= 2:
        return (0.70, 0.80, 0.25)
    if m >= 1.5:
        return (0.96, 0.66, 0.20)
    return (0.92, 0.26, 0.24)


def g_verdict(new):
    fea = fea_rows()
    mk = {}
    for r in fea:
        mk[(r["body"], r["part"])] = (margin(r), "7075" in r["material"])

    def col(body, part):
        if C.LEGACY.search(part):
            return None
        if (body, part) in mk:
            return mcol(mk[(body, part)][0])
        if part.startswith("ACT_") or "rmd" in part.lower():
            return (0.22, 0.23, 0.26)
        c = C.classify(part)
        if c == "printed":
            return (0.55, 0.57, 0.60) if (body, part) not in CHANGED_KEYS else (0.62, 0.60, 0.70)
        return (0.32, 0.34, 0.37)
    M = build(new, col)
    lo, hi = bbox(new)
    c = (lo + hi) / 2
    for name, off in {"front": np.array([2.9, 1.9, 0.55]), "back": np.array([-2.9, 1.9, 0.55])}.items():
        cam, tgt = full_view(c, off)
        im, proj = shoot([M], cam, tgt, size=(1700, 2000), ssao=False)
        items = []
        seen = set()
        for r in sorted(fea, key=margin):
            if not r["slot"].startswith(("LL", "LH", "PG_left")) or (r["part"] in seen):
                continue
            z = np.load(ROOT / "out/cad/fea" / f"{r['slot']}__{r['role']}__{r['part']}.npz")
            ctr = np.asarray(z["O"]) + np.asarray(z["R"]) @ (z["v"].mean(0) / 1000.0)
            seen.add(r["part"])
            (px, py), = proj([ctr])
            mat = "7075" if "7075" in r["material"] else "PLA"
            items.append(((px, py), [f"{r['slot_name']} {r['role']}: {margin(r):.1f}x", f"{r['part'][:30]} ({mat})"],
                          mcol(margin(r))))
        im = callouts(im, items[:12], box_w=330, top=30, force="R")
        im = legend(im, [((0.20, 0.74, 0.42), "3x or more (allowable / bulk stress)"), ((0.70, 0.80, 0.25), "2-3x"),
                         ((0.96, 0.66, 0.20), "1.5-2x"), ((0.92, 0.26, 0.24), "under 1.5x"),
                         ((0.62, 0.60, 0.70), "changed printed part, no new load path (not analysed)"),
                         ((0.55, 0.57, 0.60), "printed, unchanged")])
        save(header(im, f"Where the printed and machined parts stand ({name})",
                    ["Every part in a motor's load path, coloured by its worst margin (motion or motor stall). Left side labelled."]),
             f"verdict_{name}")


def g_fea():
    fea = fea_rows()
    groups = {}
    for r in fea:
        key = (r["slot"].replace("RL_", "LL_").replace("RH_", "LH_").replace("right_leg", "left_leg"), r["role"])
        groups.setdefault(key, []).append(r)
    for (slot, role), rows in groups.items():
        rows = sorted(rows, key=lambda r: r["slot"])
        tiles = []
        for r in rows:
            z = np.load(ROOT / "out/cad/fea" / f"{r['slot']}__{r['role']}__{r['part']}.npz")
            v, t = z["v"].astype(float), z["t"]
            allow = r["allowable_MPa"]
            g = pv.UnstructuredGrid({pv.CellType.TETRA: t}, v)
            g.cell_data["ratio"] = z["vm_motion"] / allow
            surf = g.extract_surface()
            ctr = v.mean(0)          # the slot frame, mm: z = the motor axis
            ext = np.ptp(v, 0).max()
            for k, dv in enumerate((np.array([0.45, 0.30, 0.90]), np.array([0.0, 0.5, -0.9]))):
                pl = pv.Plotter(off_screen=True, window_size=[760, 640], lighting="three lights")
                pl.set_background("#0d0e11", top="#1e2127")
                pl.add_mesh(surf, scalars="ratio", cmap="viridis", clim=[0, 1], above_color=(0.95, 0.20, 0.22),
                            smooth_shading=False, show_scalar_bar=False, ambient=0.25)
                pl.add_points(v[z["fixed"]][:: 6], color=(0.35, 0.85, 1.0), point_size=4, render_points_as_spheres=True)
                pl.add_points(v[z["load"]][:: 4], color=(1.0, 0.35, 0.85), point_size=4, render_points_as_spheres=True)
                cam = ctr + dv / np.linalg.norm(dv) * ext * 2.4
                pl.camera_position = [tuple(cam), tuple(ctr), (0.0, 1.0, 0.0)]
                pl.camera.view_angle = 30
                pl.enable_anti_aliasing("ssaa")
                img = Image.fromarray(pl.screenshot(return_img=True))
                pl.close()
                d = ImageDraw.Draw(img)
                if k == 0:
                    side = r["slot"][:2] if r["slot"][:2] in ("LL", "RL", "LH", "RH") else ("left" if "left" in r["slot"] else "right")
                    side = {"LL": "left", "RL": "right", "LH": "left", "RH": "right"}.get(side, side)
                    d.text((18, 14), f"{side}: {margin(r):.1f}x", font=font(30, True), fill=(240, 242, 245))
                    d.text((18, 52), f"bulk {r['motion']['vm_vol995_MPa']:.1f} / stall {r['stall']['vm_vol995_MPa']:.1f} MPa",
                           font=font(20), fill=(180, 186, 196))
                    pr = r.get("print") or {}
                    if pr:
                        d.text((18, 78), f"printed flat {pr['flat_margin_bulk']:.1f}x, best {pr['best_margin_bulk']:.1f}x",
                               font=font(20), fill=(180, 186, 196))
                tiles.append(img)
        W = 760 * 2
        sheet = Image.new("RGB", (W, 640 * len(rows) + 70), (13, 14, 17))
        for i, im in enumerate(tiles):
            sheet.paste(im, ((i % 2) * 760, (i // 2) * 640))
        # colour bar
        d = ImageDraw.Draw(sheet)
        import matplotlib
        cm = matplotlib.colormaps["viridis"]
        y0 = 640 * len(rows) + 18
        for x in range(500):
            c = tuple(int(255 * q) for q in cm(x / 499)[:3])
            d.line([(40 + x, y0), (40 + x, y0 + 22)], fill=c)
        d.rectangle([548, y0, 600, y0 + 22], fill=(242, 51, 56))
        allow = rows[0]["allowable_MPa"]
        d.text((40, y0 + 26), "0", font=font(18), fill=(190, 194, 200))
        d.text((470, y0 + 26), f"{allow:.0f} MPa", font=font(18), fill=(190, 194, 200))
        d.text((548, y0 + 26), "over", font=font(18), fill=(190, 194, 200))
        d.text((640, y0 - 2), "von Mises / allowable (motion case)   cyan = held   pink = loaded", font=font(20),
               fill=(190, 194, 200))
        r0 = rows[0]
        ld = r0["loads"]
        mat = "machined 7075-T6" if "7075" in r0["material"] else "PLA, solid print"
        title = f"{r0['slot_name'].capitalize()} {r0['role']}: {r0['part']}"
        lines = [f"{mat}, {r0['volume_cm3']:.1f} cm3; held at {r0['held_at']}; loads (left) {ld['M_ax_Nm']:.0f} N m torque, "
                 f"{ld['F_rad_N']:.0f} N radial, {ld['M_bend_Nm']:.0f} N m bending (from {ld.get('torque_from', '-')})",
                 f"Verdict: {', '.join(sorted({r['verdict'] for r in rows}))}.  Margin = allowable / the stress 99.5 % of the volume stays under."]
        save(header(sheet, title, lines), f"fea_{slot.lower()}_{role}")


def g_bearings(new):
    b = json.loads((ROOT / "out/cad/bearings.json").read_text(encoding="utf-8"))
    fr = json.loads(C.FRAMES_JSON.read_text(encoding="utf-8"))["joints"]
    A = np.array([fr[e["joint"]]["anchor0_w"] for e in b["joints"] if e["joint"].startswith("LL_") and e["joint"] in fr])
    c = (A.min(0) + A.max(0)) / 2
    M = build(new, lambda body, p: None if C.LEGACY.search(p) else (0.42, 0.44, 0.47) if "bearing" not in p.lower()
              else (0.80, 0.82, 0.86), center=c, radius=np.ptp(A, 0).max() / 2 + 0.18)
    pts, items = [], []
    cam = c + np.array([1.1, 1.5, 0.12]) * max(1.0, np.ptp(A, 0).max() / 0.8)
    VC = {"ok": (0.20, 0.74, 0.42), "tight": (0.96, 0.66, 0.20), "over": (0.92, 0.26, 0.24)}
    b["joints"] = [e for e in b["joints"] if e["verdict"] in VC]          # loop joints carry no measured force
    for e in b["joints"]:
        if not e["joint"].startswith("LL_") or e["joint"] not in fr:
            continue
        a = np.asarray(fr[e["joint"]]["anchor0_w"])
        col = VC[e["verdict"]]
        pts.append((a, col))
    im, proj = shoot([M], cam, c, size=(1400, 1500), lens=55, ssao=False,
                     points=[(np.array([p for p, cc in pts if cc == col]), col, 26) for col in {cc for _, cc in pts}])
    for e in b["joints"]:
        if not e["joint"].startswith("LL_") or e["joint"] not in fr or e["verdict"] == "ok" and e["F_rad_peak_N"] < 150:
            continue
        a = np.asarray(fr[e["joint"]]["anchor0_w"])
        col = {"ok": (0.20, 0.74, 0.42), "tight": (0.96, 0.66, 0.20), "over": (0.92, 0.26, 0.24)}[e["verdict"]]
        (px, py), = proj([a])
        items.append(((px, py), [f"{e['joint'][3:]}: {e['F_rad_peak_N']:.0f} N peak", f"{e['static_ratio']:.2f}x of C0 per bearing, {e['worst_motion']}"], col))
    im = callouts(im, items, box_w=360)
    im = legend(im, [((0.20, 0.74, 0.42), "ok (under 0.5x static rating)"), ((0.96, 0.66, 0.20), "tight"),
                     ((0.92, 0.26, 0.24), "over one 608's 1.37 kN static rating")])
    save(header(im, "Skateboard bearings in the left leg (608, 8 x 22 x 7 mm)",
                ["Dots = bearing joints coloured by the peak radial load per bearing in the 17 recorded motions."]),
         "bearings_leg")


def pose_frame(rollout, t):
    z = np.load(rollout, allow_pickle=True)
    names = [str(x) for x in z["body_names"]]
    P, Q = z["body_pos_w"][t], z["body_quat_w"][t]
    TB = {}
    for i, n in enumerate(names):
        M = np.eye(4)
        M[:3, :3] = Rot.from_quat(Q[i][[1, 2, 3, 0]]).as_matrix()
        M[:3, 3] = P[i]
        TB[n] = M
    return TB


def g_ankle():
    sh = json.loads((ROOT / "out/cad/ankle_shift.json").read_text(encoding="utf-8"))
    size = (1100, 1000)
    for side in ("LL", "RL"):
        mo, t = sh["sides"][side]["where"]["0"].split(":")
        TB0 = pose_frame(WBC / "logs/web_motions" / mo / "rollout.npz", int(t))
        tiles = []
        for tag, data in (("before", PRE), ("after", NEW)):
            rob = load_robot(data)
            Trest = {e["body"]: e["T"] for e in rob}
            redj = json.loads((ROOT / "out/cad/redesign.json").read_text(encoding="utf-8")) if tag == "after" else None
            TB = {k: v.copy() for k, v in TB0.items()}
            TB = C.RodPlacer(Trest, redj).apply(TB)
            TBb = {b: TB[b] for b in Trest if b in TB}
            s = SLOT[f"{side}_Revolute81"]
            R, O = np.asarray(s["frame"]["R"]), np.asarray(s["frame"]["O_m"])
            stator = [e["body"] for e in rob if any(p.startswith(f"ACT_X6-60_{side}_Revolute81") for p in e["parts"])][0]
            off = s.get("ankle_b_offset_mm", 0.0) if tag == "after" else 0.0
            ctr_rest = slot_centre(f"{side}_Revolute81")[0] - R[:, 2] * off / 1000.0
            Mb = TBb[stator] @ np.linalg.inv(Trest[stator])
            tgt = (Mb @ np.append(ctr_rest, 1))[:3]

            def col(body, part, side=side):
                if C.LEGACY.search(part):
                    return None
                if part.startswith(f"ACT_X6-60_{side}_Revolute81"):
                    return NEWM["X6-60"]
                if "290mm_tie_rod" in part:
                    return (0.95, 0.30, 0.30)
                if "210mm_tie_rod" in part:
                    return (0.95, 0.75, 0.30)
                if part.startswith("ACT_"):
                    return (0.25, 0.42, 0.36)
                return base_color(part)
            m = build(rob, col, center=tgt, radius=0.16, TB=TBb)
            # from the front, square to the motor axis: the gap between the motor's back face and the 290 mm rod
            # (along the motor axis) lies across the picture
            cam = tgt + Mb[:3, :3] @ np.array([0.32, -0.06 if side == "LL" else 0.06, 0.03])
            im, _ = shoot([m], cam, tgt, size=size, lens=50)
            gap = sh["sides"][side]["min_gap_mm"]["0" if tag == "before" else "10"]
            d = ImageDraw.Draw(im)
            d.text((24, 18), f"{tag.upper()}: {'motor B in the CAD place' if tag == 'before' else 'motor B 10 mm outboard'}",
                   font=font(28, True), fill=(236, 238, 242))
            d.text((24, 58), f"closest approach to the 290 mm rod: {gap:+.1f} mm {'(overlap)' if gap < 0 else 'clear'}",
                   font=font(22), fill=(255, 140, 140) if gap < 0 else (150, 230, 170))
            tiles.append(im)
            del rob
        both = Image.new("RGB", (size[0] * 2 + 6, size[1]), (40, 42, 48))
        both.paste(tiles[0], (0, 0))
        both.paste(tiles[1], (size[0] + 6, 0))
        both = legend(both, [(NEWM["X6-60"], "ankle motor B (X6-60)"), ((0.95, 0.30, 0.30), "290 mm tie rod (to motor A's crank)"),
                             ((0.95, 0.75, 0.30), "210 mm tie rod (motor B's crank)")], x=size[0] * 2 - 420, y=size[1] - 110)
        nm = {"LL": "left", "RL": "right"}[side]
        save(header(both, f"Ankle motor B vs the 290 mm tie rod, {nm} leg, the worst moment ({mo}, frame {t})",
                    [f"Posed exactly as the simulator had the leg at that frame; rods placed from their end points."]),
             f"ankle_pose_{nm}")


def g_lineup(old):
    """The motors side by side, to scale: the official models (new) and the CAD's own (old), axis vertical."""
    tiles = []
    entries = []
    for name in ("X8-120", "X10-200", "X6-60"):
        z = np.load(ROOT / f"data/vendor/myactuator/{name}.npz")
        n = len([k for k in z.files if k.startswith("v")])
        pts, fcs, off = [], [], 0
        for i in range(n):
            pts.append(z[f"v{i}"])
            fcs.append(z[f"f{i}"] + off)
            off += len(z[f"v{i}"])
        m = pv.PolyData.from_regular_faces(np.vstack(pts) / 1000.0 if np.ptp(np.vstack(pts)) > 5 else np.vstack(pts),
                                           np.vstack(fcs))
        entries.append((f"{name} (new)", m, NEWM[name], sum(len(f) for f in fcs)))
    fit = {e["joint"]: e for e in json.loads((ROOT / "out/actuators/fit.json").read_text(encoding="utf-8"))}
    for jn, nm in (("PG_left_leg_pitch", "X10-S2 (old CAD)"), ("PG_left_leg_roll", "X10 1:7 (old CAD)"),
                   ("LH_pitch", "X8 Pro (old CAD)")):
        e = fit[jn]
        m = parts_mesh(old, [tuple(x) for x in e["own_parts"]])
        a, ax = np.asarray(e["anchor"]), np.asarray(e["axis"]) * e["back"]
        u, w, axn = C.frame(a, ax)
        P = (np.asarray(m.points) - a) @ np.stack([u, w, axn], 1)
        m.points = P
        entries.append((nm, m, OLDM[nm.split(" (")[0]], m.n_cells))
    # line them up along x, each on its own axis (z up), sorted by size
    row = []
    x = 0.0
    for nm, m, col, ntri in entries:
        b = np.asarray(m.bounds).reshape(3, 2)
        # vendor models: put the longest-symmetric axis vertical: the axis with the smallest spread of radii
        P = np.asarray(m.points)
        best = None
        for k in range(3):
            o = [i for i in range(3) if i != k]
            spread = np.ptp(P[:, o[0]]) - np.ptp(P[:, o[1]])
            if best is None or abs(spread) < best[0]:
                best = (abs(spread), k)
        k = best[1]
        if k != 2:
            perm = [i for i in range(3) if i != k] + [k]
            P = P[:, perm]
        P = P - np.array([(P[:, 0].max() + P[:, 0].min()) / 2, (P[:, 1].max() + P[:, 1].min()) / 2, P[:, 2].min()])
        dia = max(np.ptp(P[:, 0]), np.ptp(P[:, 1]))
        P[:, 0] += x + dia / 2
        x += dia + 0.04
        mm = m.copy()
        mm.points = P
        mm.cell_data["rgb"] = np.tile((np.array(col) * 255).astype(np.uint8), (mm.n_cells, 1))
        row.append((nm, mm, dia, np.ptp(P[:, 2]), ntri))
    x -= 0.04
    tgt = np.array([x / 2, 0.0, 0.02])
    size = (2400, 820)
    dist = x * 1.12 / (2 * np.tan(np.arctan(18.0 / 70)))
    cam = tgt + np.array([0.0, -0.90, 0.40]) / np.linalg.norm([0.0, -0.90, 0.40]) * dist
    im, proj = shoot([r[1] for r in row], cam, tgt, size=size, lens=70, ssao=True)
    d = ImageDraw.Draw(im)
    for nm, mm, dia, L, ntri in row:
        b = np.asarray(mm.bounds).reshape(3, 2)
        (px, py), = proj([[(b[0, 0] + b[0, 1]) / 2, b[1, 0], 0.0]])
        d.text((px - 110, py + 10), nm, font=font(26, True), fill=(236, 238, 242))
        d.text((px - 110, py + 44), f"{dia * 1000:.0f} x {L * 1000:.1f} mm, {ntri / 1000:.0f}k triangles", font=font(20),
               fill=(170, 176, 186))
    save(header(im, "The motors to scale: official models of the new ones, your CAD's models of the old ones",
                ["Axis vertical. New: MyActuator's STEP files, every solid kept. Old: the motor parts in your assembly."]),
         "motor_lineup")


def main() -> int:
    want = set(sys.argv[1:]) or {"motors", "fit", "verdict", "fea", "bearings", "ankle", "lineup"}
    new = load_robot(NEW) if want & {"motors", "fit", "verdict", "bearings"} else None
    old = load_robot(OLD) if want & {"motors", "fit", "lineup"} else None
    if "lineup" in want:
        g_lineup(old)
    if "motors" in want:
        g_motors(new, old)
    if "fit" in want:
        g_fit(new, old)
    if "verdict" in want:
        g_verdict(new)
    if "bearings" in want:
        g_bearings(new)
    if "fea" in want:
        g_fea()
    if "ankle" in want:
        g_ankle()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
