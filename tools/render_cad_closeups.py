"""Close-up stills of the re-designed motor mounts (tools/bl_closeups.py), one per joint, aimed from out/cad/redesign.json.

    python tools/render_cad_closeups.py      -> out/renders/cad_closeups/*.png, *.jpg
"""
from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
from paths import BLENDER as BL  # noqa: E402
OUT = ROOT / "out/renders/cad_closeups"
L = {"X8-120": 76.0, "X6-60": 67.5, "X10-200": 63.5}
VIEWS = [  # name, the joints to centre on, camera offset from that centre (world m: +x front, +y the robot's left)
    ("shoulder", ["LH_yaw", "LH_pitch"], (0.30, 0.42, 0.18), 50),
    ("elbow", ["LH_elbow_joint"], (0.34, 0.30, 0.06), 50),
    ("hip", ["PG_left_leg_pitch", "PG_left_leg_roll", "LL_hip_joint"], (0.42, 0.42, 0.10), 45),
    ("knee", ["LL_knee_actuator_joint"], (0.40, 0.34, 0.04), 50),
    ("ankle", ["LL_Revolute67", "LL_Revolute81"], (0.34, 0.34, 0.08), 50),
    ("hip_back", ["PG_left_leg_pitch", "LL_hip_joint"], (-0.42, 0.40, 0.12), 45),
]


def main() -> int:
    red = {s["joint"]: s for s in json.loads((ROOT / "out/cad/redesign.json").read_text(encoding="utf-8"))["slots"]}
    views = []
    for name, joints, off, lens in VIEWS:
        cs = []
        for j in joints:
            fr = red[j]["frame"]
            R, O = np.asarray(fr["R"]), np.asarray(fr["O_m"])
            z = (red[j]["output_face_mm"] + L[red[j]["motor"]] / 2) / 1000.0
            cs.append(O + R @ np.array([0.0, 0.0, z]))
        c = np.mean(cs, 0)
        views.append({"name": name, "target": c.tolist(), "cam": (c + np.asarray(off)).tolist(), "lens": lens})
    OUT.mkdir(parents=True, exist_ok=True)
    vj = OUT / "_views.json"
    vj.write_text(json.dumps(views, indent=1), encoding="utf-8")
    want = set(sys.argv[1:])
    if want:
        vj.write_text(json.dumps([v for v in views if v["name"] in want], indent=1), encoding="utf-8")
    r = subprocess.run([BL, "-b", str(ROOT / "out/scene/robot_final2_review.blend"), "--python",
                        str(ROOT / "tools/bl_closeups.py"), "--", str(vj), str(OUT)], capture_output=True, text=True)
    print("\n".join(line for line in r.stdout.splitlines() if line.startswith("CLOSEUP")))
    if r.returncode:
        print(r.stderr[-1500:])
    from PIL import Image
    for png in OUT.glob("*.png"):
        Image.open(png).convert("RGB").save(png.with_suffix(".jpg"), quality=92)
    return r.returncode


if __name__ == "__main__":
    raise SystemExit(main())
