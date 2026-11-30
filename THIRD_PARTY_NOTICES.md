# Third-party content

| What | Where | Source | Notes |
|---|---|---|---|
| MyActuator X8-120, X6-60, X10-200 V4.1 3D models (STEP) | downloaded to `data/vendor/myactuator/*.zip` by `tools/fetch_data.py` | www.myactuator.com, downloads, "2D/3D files" (2026-09-20 releases) | fetched from the manufacturer, not stored in this repository; the meshed copies (`*.npz`) in the dataset are derived from them for fit checks |
| MyActuator datasheet values | `data/datasheets/myactuator/*.json` | MyActuator's public datasheets and drawings | transcribed values (dimensions, torque, speed, curves) |
| The robot's CAD | `data/robot*/` (fetched) | Dropbear, by Hyperspawn | CC BY-NC-SA 4.0, like the rest of this repository's assets |

Python packages are installed separately (`requirements.txt`) under their own licences.
