"""Fast checks that run without the fetched data: the motor table agrees with the datasheets, part classes, paths."""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import cadlib as C  # noqa: E402


def test_motor_table_matches_datasheets():
    for model, m in C.MOTORS.items():
        sheet = C.WEB / m["sheet"]
        assert sheet.is_file(), sheet
        json.loads(sheet.read_text(encoding="utf-8"))
        dia = max(d for d, _ in m["profile"])
        length = sum(L for _, L in m["profile"])
        # outlines from the drawings: X8-120 96 x 76, X6-60 80 x 67.5, X10-200 124 x 63.5
        assert {"X8-120": (96.0, 76.0), "X6-60": (80.0, 67.5), "X10-200": (124.0, 63.5)}[model] == (dia, length)


def test_classify():
    assert C.classify("LL_RMD_X10_S2_MIR4__3_Stator_1") == "motor"
    assert C.classify("rightarm_2020_100mm__9__1") == "aluminium"
    assert C.classify("skateboard_bearing_left_2") == "steel"
    assert C.classify("aero_finger_navy") == "hand"
    assert C.classify("hip_motor_bracket_v5_right_MIR_1") == "printed"


def test_manifest_lists_every_fetched_folder():
    m = json.loads((ROOT / "data_manifest.json").read_text(encoding="utf-8"))
    dsts = {f["dst"].split("/")[1] for f in m["files"] if f["dst"].startswith("data/")}
    assert {"robot", "robot_final", "robot_final2", "hand", "vendor", "wbc"} <= dsts
    assert all(len(f["sha256"]) == 64 for f in m["files"])


def test_results_present():
    red = json.loads((ROOT / "out/cad/redesign.json").read_text(encoding="utf-8"))
    assert len(red["slots"]) == 18
    assert (ROOT / "out/cad/REPORT.md").is_file()
