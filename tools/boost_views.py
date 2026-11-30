r"""Pictures for the mount-strengthening work (tools/mount_boost.py): where and why a part is overstressed (a cut
through its hottest sector, the motor ghosted in), and the variants side by side (added material, stress, margins).

    python tools/boost_views.py why LL_hip_joint mount       -> out/review/why_<joint>_<role>.png
    python tools/boost_views.py variants LL_hip_joint        -> out/review/boost_<joint>.png
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import pyvista as pv
import trimesh
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cad_redesign as R  # noqa: E402
from review_board import font, header, save  # noqa: E402

ROOT = R.C.ROOT
pv.global_theme.allow_empty_mesh = True
BG, TOP = "#0d0e11", "#1e2127"


def grid(npz, field="vm_motion"):
    z = np.load(npz)
    g = pv.UnstructuredGrid({pv.CellType.TETRA: z["t"]}, z["v"].astype(float))
    g.cell_data["s"] = z[field]
    return g, z


def hot_theta(z, field="vm_motion"):
    c = z["v"][z["t"]].mean(1)
    vm = z[field]
    hot = vm > np.percentile(vm, 99.5)
    th = np.arctan2(c[hot, 1], c[hot, 0])
    return float(np.arctan2(np.sin(th).mean(), np.cos(th).mean())), float(np.median(np.hypot(c[hot, 0], c[hot, 1])))


def motor_ghost(model, shift):
    v = R.vendor(model)
    H = v["housing"].copy()
    H.apply_translation([0, 0, shift])
    return pv.wrap(H)


def plot(meshes, cam, tgt, up, size, ghost=None, clim=(0, 25)):
    pl = pv.Plotter(off_screen=True, window_size=list(size), lighting="three lights")
    pl.set_background(BG, top=TOP)
    for m, kw in meshes:
        pl.add_mesh(m, **kw)
    if ghost is not None:
        pl.add_mesh(ghost, color=(0.85, 0.88, 0.95), opacity=0.18, smooth_shading=True)
        pl.enable_depth_peeling(8)
    pl.camera_position = [tuple(cam), tuple(tgt), tuple(up)]
    pl.camera.view_angle = 30
    pl.enable_anti_aliasing("ssaa")
    img = Image.fromarray(pl.screenshot(return_img=True))
    pl.close()
    return img


def colour_bar(d, x, y, allow, w=420):
    import matplotlib
    cm = matplotlib.colormaps["viridis"]
    for i in range(w):
        c = tuple(int(255 * q) for q in cm(i / (w - 1))[:3])
        d.line([(x + i, y), (x + i, y + 18)], fill=c)
    d.rectangle([x + w + 6, y, x + w + 46, y + 18], fill=(242, 51, 56))
    d.text((x, y + 22), "0", font=font(17), fill=(190, 194, 200))
    d.text((x + w - 70, y + 22), f"{allow:.0f} MPa", font=font(17), fill=(190, 194, 200))
    d.text((x + w + 6, y + 22), "over", font=font(17), fill=(190, 194, 200))


def why(jn, role):
    red = json.loads((ROOT / "out/cad/redesign.json").read_text(encoding="utf-8"))
    s = next(x for x in red["slots"] if x["joint"] == jn)
    part = s["mount_part" if role == "mount" else "output_part"]["part"]
    stem = ROOT / "out/cad/fea" / f"{jn}__{role}__{part}.npz"
    r = json.loads(stem.with_suffix(".json").read_text(encoding="utf-8"))
    field = "vm_motion" if r["motion"]["safety_factor_bulk"] <= r["stall"]["safety_factor_bulk"] else "vm_stall"
    g, z = grid(stem, field)
    allow = r["allowable_MPa"]
    th, rh = hot_theta(z, field)
    surf = g.extract_surface()
    ghost = motor_ghost(s["motor"], s["output_face_mm"])
    ctr = z["v"].mean(0)
    ext = float(np.ptp(z["v"], 0).max())
    kw = dict(scalars="s", cmap="viridis", clim=[0, allow], above_color=(0.95, 0.2, 0.22), show_scalar_bar=False,
              ambient=0.25)
    size = (1000, 860)
    # A: whole part, the hot sector toward the camera, motor ghosted
    dirv = np.array([np.cos(th) * 0.8, np.sin(th) * 0.8, -0.75])
    imA = plot([(surf, kw)], ctr + dirv / np.linalg.norm(dirv) * ext * 1.9, ctr, (0, 0, 1), size, ghost=ghost)
    # B: cut through the hot sector (plane holding the motor axis), looking square at the cut
    n = np.array([-np.sin(th), np.cos(th), 0.0])
    cut = g.clip(normal=n, origin=(0, 0, 0), invert=False)
    hp = np.array([np.cos(th) * rh, np.sin(th) * rh, ctr[2]])
    camB = hp - n * 95 + np.array([0, 0, 10])
    gh_cut = ghost.clip(normal=n, origin=(0, 0, 0), invert=False)
    pl = pv.Plotter(off_screen=True, window_size=list(size), lighting="three lights")
    pl.set_background(BG, top=TOP)
    pl.add_mesh(cut, **kw)
    pl.add_mesh(gh_cut, color=(0.80, 0.84, 0.92), opacity=0.35, smooth_shading=True)
    pl.enable_depth_peeling(8)
    pl.camera_position = [tuple(camB), tuple(hp), (0, 0, 1)]
    pl.camera.view_angle = 30
    pl.enable_anti_aliasing("ssaa")
    imB = Image.fromarray(pl.screenshot(return_img=True))
    pl.close()
    d = ImageDraw.Draw(imA)
    d.text((18, 14), "the part, hottest sector toward you", font=font(26, True), fill=(236, 238, 242))
    d.text((18, 50), "pale ghost = the motor", font=font(19), fill=(170, 176, 186))
    d = ImageDraw.Draw(imB)
    d.text((18, 14), f"cut through the hottest sector ({np.degrees(th):.0f} deg)", font=font(26, True), fill=(236, 238, 242))
    d.text((18, 50), "motor housing above, ring below; holes = the M3 bolts and their head pockets" if role == "mount" else
           "motor (flange) above, hub pad below; the rings = the 12 M4 flange-bolt holes", font=font(19),
           fill=(170, 176, 186))
    both = Image.new("RGB", (size[0] * 2 + 6, size[1] + 60), (13, 14, 17))
    both.paste(imA, (0, 0))
    both.paste(imB, (size[0] + 6, 0))
    colour_bar(ImageDraw.Draw(both), 30, size[1] + 14, allow)
    case = "motion" if field == "vm_motion" else "motor stall"
    pr = r.get("print") or {}
    lines = [f"{'PLA' if 'PLA' in r['material'] else r['material']}; colour = von Mises, {case} case "
             f"(the governing one); bulk {r[case.split()[-1] if case != 'motion' else 'motion']['vm_vol995_MPa']:.1f} MPa = "
             f"{min(r['motion']['safety_factor_bulk'], r['stall']['safety_factor_bulk']):.2f}x on the conservative screen.",
             (f"With the real stress directions: {pr['worst_margin_bulk']:.1f}x in the worst print direction, "
              f"{pr['flat_margin_bulk']:.1f}x printed flat, {pr['best_margin_bulk']:.1f}x best." if pr else "")]
    out = header(both, f"Why it's the weakest: {r['slot_name']} {role} ({part}, {jn[:2]})", lines)
    save(out, f"why_{jn.lower()}_{role}")


def variants(jn):
    st = json.loads((ROOT / "out/cad/boost" / jn / "study.json").read_text(encoding="utf-8"))
    base_stl = ROOT / "out/cad/boost" / jn / "base" / "part_slot_mm.stl"
    base = trimesh.load(base_stl)
    base_m = R.to_manifold(base)
    from scipy.spatial import cKDTree
    tiles = []
    size = (720, 600)
    # one camera for every variant: the base part's hottest sector toward it
    ctr = np.asarray(base.vertices).mean(0)
    ext = float(np.ptp(base.vertices, 0).max())
    th, _rh = hot_theta(grid(next((ROOT / "out/cad/boost" / jn / "base").glob("*.npz")), "vm_motion")[1])
    dirv = np.array([np.cos(th) * 0.8, np.sin(th) * 0.8, -0.75])
    cam = ctr + dirv / np.linalg.norm(dirv) * ext * 1.9
    tree = cKDTree(np.vstack([base.vertices, base.sample(400000)]))
    rows = sorted(st["rows"], key=lambda r: r["added_cm3"])
    for row in rows:
        v = row["variant"]
        vd = ROOT / "out/cad/boost" / jn / v
        new = trimesh.load(vd / "part_slot_mm.stl")
        npz = next(vd.glob("*.npz"))
        g, z = grid(npz, "vm_motion")
        # surfaces more than 0.4 mm from the original part = new material (the re-made ring's facets differ by ~0.02 mm)
        dist, _ = tree.query(new.triangles_center)
        cols = np.where((dist > 0.4)[:, None], np.array([[245, 158, 56]]), np.array([[140, 145, 153]])).astype(np.uint8)
        pm = pv.wrap(new)
        pm.cell_data["rgb"] = cols
        geo = [(pm, dict(scalars="rgb", rgb=True, smooth_shading=False, specular=0.3, show_scalar_bar=False))]
        imG = plot(geo, cam, ctr, (0, 0, 1), size)
        jr = json.loads(next(vd.glob("*.json")).read_text(encoding="utf-8"))
        allow = jr["allowable_MPa"]
        imS = plot([(g.extract_surface(), dict(scalars="s", cmap="viridis", clim=[0, allow], above_color=(0.95, 0.2, 0.22),
                                               show_scalar_bar=False, ambient=0.25))], cam, ctr, (0, 0, 1), size)
        info = Image.new("RGB", (560, size[1]), (16, 18, 22))
        d = ImageDraw.Draw(info)
        d.text((24, 24), v, font=font(34, True), fill=(236, 238, 242))
        p = row["params"]
        desc = [f"web under bolt heads {p['web']:.0f} mm", f"ring +{p['grow']:.0f} mm outward", f"ring +{p['back']:.0f} mm deeper"]
        for i, t in enumerate(desc):
            d.text((26, 80 + 30 * i), t, font=font(21), fill=(170, 176, 186))
        y = 190
        for lab, val, good in (("added", f"{row['added_cm3']:+.1f} cm3 ({row['added_g_pla']:+.0f} g)", None),
                               ("screen", f"{row['screen_margin']:.2f}x", row["screen_margin"] >= 2),
                               ("worst print dir", f"{row['worst_dir_margin']:.2f}x", row["worst_dir_margin"] >= 3),
                               ("printed flat", f"{row['flat_margin']:.2f}x", row["flat_margin"] >= 3)):
            d.text((26, y), lab, font=font(22), fill=(170, 176, 186))
            col = (236, 238, 242) if good is None else ((110, 220, 150) if good else (245, 170, 80))
            d.text((250, y - 4), val, font=font(30, True), fill=col)
            y += 56
        row_im = Image.new("RGB", (size[0] * 2 + 560 + 12, size[1]), (40, 42, 48))
        row_im.paste(imG, (0, 0))
        row_im.paste(imS, (size[0] + 6, 0))
        row_im.paste(info, (size[0] * 2 + 12, 0))
        tiles.append(row_im)
    W = tiles[0].width
    sheet = Image.new("RGB", (W, sum(t.height + 6 for t in tiles) + 60), (13, 14, 17))
    y = 0
    for t in tiles:
        sheet.paste(t, (0, y))
        y += t.height + 6
    colour_bar(ImageDraw.Draw(sheet), 30, y + 12, 25.0)
    out = header(sheet, f"Strengthening the {jn[:2]} hip-pitch mount: variants",
                 ["Left: the part, added material in amber. Middle: stress (motion case). Right: margins. Screen = von "
                  "Mises against PLA's weakest strength (conservative); worst print dir = real stress directions, worst way to print it.",
                  "lim = the ring cleared only for where the hip-yaw hub can really go: the leg's physical stops (-50 / +46 deg, "
                  "measured in the CAD) + 2 deg, or the simulator's limits + 5 deg, whichever is wider. The generator had "
                  "cleared +-80 deg. (lim+grow / +back rows used the simulator's limits only: -35..+55 deg in the slot.)"])
    save(out, f"boost_{jn.lower()}")


if __name__ == "__main__":
    if sys.argv[1] == "why":
        why(sys.argv[2], sys.argv[3])
    else:
        variants(sys.argv[2])
