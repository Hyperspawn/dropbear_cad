"""Maintainer tool: hash the large files into data_manifest.json (committed) and upload them to the Hugging Face
dataset, in one commit. Users fetch them with tools/fetch_data.py.

    python tools/publish_data.py --manifest-only      hash + write data_manifest.json
    python tools/publish_data.py                      + upload (needs `huggingface-cli login` with write access)
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HF_REPO = "Hyperspawn/dropbear-cad-data"
GROUPS = {
    "robot": "the CAD robot as extracted meshes: original (data/robot), final motors swapped in (data/robot_final), "
             "final brackets (data/robot_final2), the real hand (data/hand)",
    "motions": "17 recorded simulator rollouts and their torque telemetry (data/wbc/logs/web_motions) + the plant's "
               "joint frames (data/wbc/logs/calibrate_settle)",
    "vendor": "the motors' official 3D models: STEP archives from MyActuator + the meshed copies tools/vendor_motors.py makes",
    "fea": "finite-element stress fields of every changed printed part (out/cad/fea/*.npz)",
    "web": "the web model of the robot with the final motors (out/actuators)",
    "scene": "the Blender review scene of the final hardware (out/scene/robot_final2_review.blend, Blender 5.1)",
}
DEFAULT = ["robot", "motions", "vendor"]
GLOBS = {
    "robot": ["data/robot/**/*", "data/robot_final/**/*", "data/robot_final2/**/*", "data/hand/**/*"],
    "motions": ["data/wbc/**/*"],
    "vendor": ["data/vendor/myactuator/*.npz", "data/vendor/myactuator/vendor_motors.json"],
    "fea": ["out/cad/fea/*.npz"],
    "web": ["out/actuators/new_motors.npz", "out/actuators/dropbear_final.glb"],
    "scene": ["out/scene/robot_final2_review.blend"],
}
# the manufacturer's own downloads (www.myactuator.com/downloads-xseries, "2D/3D files", 2026-09-20 releases)
MYA = "https://www.myactuator.com/_files/archives/"
URLS = {
    "data/vendor/myactuator/X8-120.zip": MYA + "cab28a_2f52d96407934978a1b0e6c98b33a928.zip?dn=X8-120%20Motor%20Parameter%20260920.zip",
    "data/vendor/myactuator/X6-60.zip": MYA + "cab28a_4231acdf891b41f3a56bb690f4c1d312.zip?dn=RMD-X6-P20-60%20260920.zip",
    "data/vendor/myactuator/X10-200.zip": MYA + "cab28a_42e41abf73914f2dac51dcf8decf200b.zip?dn=RMD-X10-P20-200-E%20V4.1%20260920.zip",
}


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        while b := fh.read(1 << 22):
            h.update(b)
    return h.hexdigest()


def entries() -> list[dict]:
    out = []
    for g, pats in GLOBS.items():
        for pat in pats:
            for p in sorted(ROOT.glob(pat)):
                if p.is_file() and not p.name.endswith((".part", ".blend1")):
                    rel = p.relative_to(ROOT).as_posix()
                    out.append({"group": g, "hf": rel, "dst": rel, "src": p})
    for dst, url in URLS.items():
        out.append({"group": "vendor", "url": url, "dst": dst, "src": ROOT / dst})
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=(__doc__ or "").split("\n")[0])
    ap.add_argument("--manifest-only", action="store_true")
    a = ap.parse_args()
    items = entries()
    for e in items:
        e["bytes"] = e["src"].stat().st_size
        e["sha256"] = sha256(e["src"])
    files = [{k: e[k] for k in ("group", "hf", "url", "dst", "bytes", "sha256") if k in e} for e in items]
    man = {"schema": "dropbear-data-v1", "hf_repo": HF_REPO, "hf_repo_type": "dataset",
           "default_groups": DEFAULT, "groups": GROUPS, "files": files}
    (ROOT / "data_manifest.json").write_text(json.dumps(man, indent=1) + "\n", encoding="utf-8")
    by: dict[str, list[int]] = {}
    for e in items:
        by.setdefault(e["group"], [0, 0])
        by[e["group"]][0] += 1
        by[e["group"]][1] += e["bytes"]
    print({g: f"{n} files, {b / 2**20:.1f} MB" for g, (n, b) in by.items()})
    if a.manifest_only:
        return 0
    from huggingface_hub import CommitOperationAdd, HfApi

    api = HfApi()
    api.create_repo(HF_REPO, repo_type="dataset", exist_ok=True)
    ops = [CommitOperationAdd(path_in_repo=e["hf"], path_or_fileobj=str(e["src"])) for e in items if "hf" in e]
    ops.append(CommitOperationAdd(path_in_repo="README.md", path_or_fileobj=str(ROOT / "docs/HF_DATASET_CARD.md")))
    ops.append(CommitOperationAdd(path_in_repo="data_manifest.json", path_or_fileobj=str(ROOT / "data_manifest.json")))
    api.create_commit(HF_REPO, repo_type="dataset", operations=ops, commit_message="dropbear_cad data")
    print(f"uploaded {len(ops)} files to https://huggingface.co/datasets/{HF_REPO}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
