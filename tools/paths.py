"""Where the CAD tools find their inputs. Everything lives inside this repository unless an environment variable
points elsewhere, so a fresh clone + `python tools/fetch_data.py` runs every tool.

    DROPBEAR_WBC   a dropbear-wbc checkout, for the joint frames and the recorded motion rollouts.
                   Default: data/wbc (fetched by tools/fetch_data.py), else a sibling ../dropbear-wbc checkout.
    DROPBEAR_WEB   a hyperspawn-web-v1 checkout. Only tools/fit_catalog.py (reads the actuator catalogue) and
                   tools/export_lab_hardware.py (writes the Actuator Lab's hardware section) need it.
                   Default: a sibling ../hyperspawn-web-v1 checkout.
    BLENDER        the Blender executable (5.x) for the tools/bl_*.py scripts. Default: `blender` on PATH.
"""
from __future__ import annotations

import os
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _wbc() -> Path:
    if os.environ.get("DROPBEAR_WBC"):
        return Path(os.environ["DROPBEAR_WBC"])
    for cand in (ROOT / "data/wbc", ROOT.parent / "dropbear-wbc"):
        if (cand / "logs/web_motions").is_dir():
            return cand
    return ROOT / "data/wbc"


WBC = _wbc()
FRAMES_JSON = WBC / "logs/calibrate_settle/usd_joint_frames.json"   # joint frames of the plant USD, rest pose
MOTIONS = WBC / "logs/web_motions"                                    # 17 recorded rollouts (rollout.npz, telemetry.npz)
DATASHEETS = ROOT / "data/datasheets/myactuator"                      # MyActuator drawings + curves, as JSON
WEB = Path(os.environ.get("DROPBEAR_WEB", ROOT.parent / "hyperspawn-web-v1"))
BLENDER = os.environ.get("BLENDER") or shutil.which("blender") or "blender"
