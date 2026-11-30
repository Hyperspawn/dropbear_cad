"""One picture of every v2 part as it lies on the print bed (out/printables/v2/*.stl), labelled, for the printables
README.     python tools/printables_sheet.py    -> out/printables/v2/sheet_<kind>.jpg
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import pyvista as pv
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cadlib as C  # noqa: E402
from review_board import font  # noqa: E402

V2 = C.ROOT / "out/printables/v2"
COL = {"printed": "#f2c58a", "machined_7075": "#d9b45a", "remachine_aluminium": "#b9c2cc"}
pv.global_theme.allow_empty_mesh = True


def tile(stl: Path, colour: str, px: int = 360) -> Image.Image:
    m = pv.read(str(stl))
    pl = pv.Plotter(off_screen=True, window_size=(px, px))
    pl.set_background("#15171b")
    pl.add_mesh(m, color=colour, smooth_shading=False, specular=0.25)
    b = np.array(m.bounds).reshape(3, 2)
    c, r = b.mean(1), float(np.linalg.norm(b[:, 1] - b[:, 0])) / 2
    pl.camera_position = [tuple(c + np.array([1.0, -1.25, 0.95]) * r * 2.4), tuple(c), (0, 0, 1)]
    plane = pv.Plane(center=(c[0], c[1], b[2, 0] - 0.2), i_size=r * 2.6, j_size=r * 2.6)
    pl.add_mesh(plane, color="#22262d")
    img = Image.fromarray(pl.screenshot(return_img=True))
    pl.close()
    return img


def main() -> int:
    rows = json.loads((V2 / "parts.json").read_text(encoding="utf-8"))
    for kind in ("printed", "machined_7075", "remachine_aluminium"):
        rs = [r for r in rows if r["kind"] == kind]
        if not rs:
            continue
        n, cols, px = len(rs), 8, 360
        nrow = math.ceil(n / cols)
        sheet = Image.new("RGB", (cols * px, nrow * (px + 46) + 70), (13, 14, 17))
        d = ImageDraw.Draw(sheet)
        title = {"printed": f"Dropbear v2: the {n} printed parts that changed, as they lie on the bed",
                 "machined_7075": f"Dropbear v2: {n} parts now machined in 7075 aluminium",
                 "remachine_aluminium": f"Dropbear v2: {n} aluminium parts to re-machine"}[kind]
        d.text((20, 18), title, fill=(228, 231, 236), font=font(30, True))
        for i, r in enumerate(rs):
            x, y = (i % cols) * px, 70 + (i // cols) * (px + 46)
            sheet.paste(tile(V2 / r["stl"], COL[kind], px), (x, y))
            d.text((x + 8, y + px + 4), Path(r["stl"]).stem[:34], fill=(228, 231, 236), font=font(15, True))
            sub = f"{r['slot'] or r['joint']} · {r['volume_cm3']} cm3" + (f" · {r['margin_flat']:.1f}x flat" if r["margin_flat"] else "")
            d.text((x + 8, y + px + 24), sub[:44], fill=(154, 161, 173), font=font(13))
        out = V2 / f"sheet_{kind}.jpg"
        sheet.save(out, quality=86)
        print(out, sheet.size)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
