<p align="center"><img src="docs/images/closeups/_sheet.jpg" alt="Close-ups of the re-made motor mounts: motors coloured by type, re-made printed parts amber, re-machined aluminium gold" width="100%"></p>

# dropbear_cad

The engineering pipeline behind Dropbear v2: fit any actuator, re-make its brackets, check strength and motion.

[Dropbear](https://github.com/Hyperspawn/Dropbear) › [Hardware](https://github.com/Hyperspawn/dropbear_hardware) › **dropbear_cad**

[![code: PolyForm Noncommercial](https://img.shields.io/badge/code-PolyForm%20Noncommercial%201.0-1f6feb)](LICENSE) [![assets: CC BY-NC-SA 4.0](https://img.shields.io/badge/assets-CC%20BY--NC--SA%204.0-8250df)](LICENSE-ASSETS)

Dropbear v2 replaces the motors in every leg and most of each arm with MyActuator X-series actuators: 10 X8-120,
4 X10-200, 4 X6-60, with the X8 Pro kept at the upper-arm twist and the wrist. This repository is the pipeline that
put them into the robot's CAD, and the record of what it found. It does five things:

1. it puts the manufacturer's own 3D model of each motor on the joint axis;
2. it re-makes every bracket the motor touches as an exact solid;
3. it checks each changed printed part with finite elements, under the hardest load from 17 recorded motions;
4. it runs all 630 parts of the robot through those motions, looking for collisions;
5. it writes the numbers and the pictures you see below.

Every number here is reproducible from a fresh clone: `python tools/fetch_data.py`, then the tool named next to it.

## Results at a glance

<table>
<tr>
<td width="50%"><img src="docs/images/review/motors_new_front.jpg" alt="Which motor is where on the final build"><br><b>Which motor is where.</b> Colour = motor type; "today" = what the robot has now.</td>
<td width="50%"><img src="docs/images/review/motors_old_front.jpg" alt="The motors in the CAD before the change"><br><b>Before.</b> The same view with the motors the CAD had.</td>
</tr>
<tr>
<td><img src="docs/images/review/fit_knee.jpg" alt="X10-200 fitted at the knee"><br><b>Fit.</b> The X10-200 at the knee, in its re-made mount ring (bolt circle, counterbores, locating pins).</td>
<td><img src="docs/images/review/fea_ll_hip_joint_mount.jpg" alt="Stress map of the hip-pitch mount"><br><b>Strength.</b> The hip-pitch mount, the weakest printed part until its ring was restored: 1.2x to 2.3x on the conservative screen.</td>
</tr>
<tr>
<td><img src="docs/images/review/fea_margins.jpg" alt="Safety margin of every changed part"><br><b>Every changed part's margin</b>, on the conservative screen and in its best print direction.</td>
<td><img src="docs/images/review/ankle_gap.jpg" alt="Gap between ankle motor B and the tie rod over 17 motions"><br><b>Moving parts.</b> The X6-60 at ankle B hit the 290 mm tie rod while walking; moved 10 mm outboard, it keeps 3.6 mm or more through all 17 motions.</td>
</tr>
<tr>
<td><img src="docs/images/review/pins_ankle_b.jpg" alt="Locating pin holes in the ankle-B standoff"><br><b>Details.</b> The motors' 5 mm locating pins found inside 7 parts; holes drilled, or the pin left out where a moving part sweeps through it.</td>
<td><img src="docs/images/review/torque_speed_legs.jpg" alt="Leg joint demand against the motor torque-speed envelopes"><br><b>Why these motors.</b> Every leg joint's recorded torque and speed against the new motors' envelopes.</td>
</tr>
</table>

All 44 review figures are in [`docs/images/review/`](docs/images/review), and the rendered close-ups are in
[`docs/images/closeups/`](docs/images/closeups). The full write-up is
[docs/CAD_FINAL_HARDWARE.md](docs/CAD_FINAL_HARDWARE.md), the method and the decisions. The number tables are in
[out/cad/REPORT.md](out/cad/REPORT.md), generated from the data.

## What changed, joint by joint

| Joint | Motor (was) | Mount | Weakest changed printed part (conservative / printed flat) |
|---|---|---|---|
| Hip yaw | X8-120 (X10 1:7) | existing aluminium plates, re-machined | no printed mount (a strap trimmed for clearance) |
| Hip roll | X8-120 (not installed) | printed rear bracket + ring | 2.8x / 6.6x |
| Hip pitch | X8-120 (CEM-60) | printed hip bracket + restored ring; hub now 7075 | 2.3x / 4.8x |
| Knee | X10-200 (CEM-60) | printed hip bracket + 16 x M4 ring | 2.9x / 5.5x |
| Ankle A | X6-60 (X8 Pro) | printed calf mount; crank now 7075 | 4.9x / 9.8x |
| Ankle B | X6-60 (X8 Pro) | printed calf mount with a 10 mm standoff; crank now 7075 | 4.5x / 10x |
| Shoulder pitch | X10-200 (X10 1:7) | bolts through its back face; arm moves out 15.7 mm | 13x / 11x |
| Shoulder roll | X8-120 (X8 Pro) | printed sleeve + ring | 11x / 13x |
| Elbow | X8-120 (X8 Pro) | printed hanger + ring, printed hub pad | 2.8x / 3.9x |

The margins compare against PLA's strength across layers (25 MPa). The left side is shown because the lunge loads it
harder; the right side is in REPORT.md. Moving parts: 17 motions, 3,074 frames, 630 parts. 27 overlapping pairs, none
of them with new or changed hardware.

## Quick start

```bash
git clone https://github.com/Hyperspawn/dropbear_cad && cd dropbear_cad
pip install -r requirements.txt
python tools/fetch_data.py                  # robot meshes, 17 motion rollouts, motor models (~420 MB, SHA-256 checked)
python tools/cad_report.py                  # rewrite out/cad/REPORT.md from the data
python tools/motor_clash.py                 # every motor against every part, exact booleans
python tools/fea_parts.py LL_hip_joint      # finite elements for one joint (a few minutes)
python tools/review_board.py                # the review figures, out/review/
```

`python tools/fetch_data.py --groups all` also fetches the stress fields, the web model and the Blender review scene
(another ~360 MB). Paths are configurable through `DROPBEAR_WBC`, `DROPBEAR_WEB` and `BLENDER` (see
[tools/paths.py](tools/paths.py)).

## The pipeline

| Stage | Tool | What it does |
|---|---|---|
| Robot | `extract_usd.py` | per-body meshes, frames and joints from the plant USD (`data/robot/`) |
| Motors | `vendor_motors.py` | meshes the official STEP models, reads bolt circles and pins off them (matches the drawings to 0.02 mm) |
| | `actuator_fit.py`, `fit_catalog.py` | first fit check; every catalogue motor test-fitted into every slot |
| | `cad_inventory.py`, `swap_actuators.py` | what holds each motor; the robot with the new motors (`data/robot_final/`) |
| Brackets | `cad_redesign.py` | mount rings, sleeves, hub pads, clearance cuts, re-machining list (`data/robot_final2/`, `out/cad/redesign.json`) |
| | `trim_fins.py`, `ankle_b_offset.py`, `mount_boost.py`, `pin_clear.py` | the fixes the checks asked for: thin fins, the ankle-B standoff, the hip-pitch ring, locating pins |
| | `ankle_shift_study.py`, `ankle_b_linkage.py` | why 10 mm at ankle B, and what the move does to the linkage |
| Strength | `fea_parts.py`, `fea_all.sh` | fTetWild + quadratic tetrahedra (scikit-fem), motion and stall loads, print-direction margins |
| Motion | `cad_sweep.py`, `motor_clash.py` | 630 parts through 17 motions (FCL); exact overlap of every motor with every part |
| | `bearing_check.py`, `bearing_room.py`, `elbow_fork_check.py` | bearing loads against ratings; room for a second bearing; why the plant's right elbow binds |
| Pictures | `review_board.py`, `review_plots.py`, `review_page.py`, `boost_views.py`, `pin_views.py`, `cad_sections.py` | the review figures and the numbered review page |
| | `render_cad_closeups.py` + `bl_closeups.py` | Cycles close-ups of every re-made mount (Blender 5.1) |
| Report | `cad_report.py` | `out/cad/REPORT.md`, from the data |
| Exports | `export_web_glb.py`, `prep_lab_meshes.py` + `bl_export_lab.py`, `export_lab_hardware.py` | the web model and the Actuator Lab's hardware section |
| | `fit_hand.py` + `bl_export_hand.py` | the real hand in place of the CAD's servo bank |

The shared code is in [tools/cadlib.py](tools/cadlib.py): the motor table from the drawings, part classes, the tie-rod
placer and pose loading. The full re-run order is at the end of
[docs/CAD_FINAL_HARDWARE.md](docs/CAD_FINAL_HARDWARE.md#reproduce).

## Layout

```
tools/                  the pipeline (above); paths.py says where inputs live
data/datasheets/        MyActuator drawings and curves, as JSON (committed)
data/robot*/, data/hand/, data/vendor/, data/wbc/    fetched by tools/fetch_data.py (data_manifest.json)
out/cad/                results: REPORT.md, redesign.json, sweep.json, pins.json, fea/*.json, sections/
out/actuators/          fit.json (first fit check)
docs/                   CAD_FINAL_HARDWARE.md, review figures, close-ups
```

The large files live in the Hugging Face dataset
[Hyperspawn/dropbear-cad-data](https://huggingface.co/datasets/Hyperspawn/dropbear-cad-data). The motor STEP archives
are downloaded from the manufacturer's site.

## What this does not prove

- The finite-element models are linear-elastic and solid. Print anisotropy enters only as typical strengths across
  and within layers of solid PLA; it was not measured on a printer. Print these parts solid, in the advised direction.
- Bolts, threads and pin fits are modelled as holes, not as preload.
- The motions are simulator rollouts on a motor twin, not measurements on the robot. The ankle-B move and the 15.7 mm
  shoulder offset are in the CAD and the replays; the simulator's plant still has the old geometry.
- Check one of each motor against its 3D model on the bench (hole clocking, pin height) before printing a set.

## How it fits

Part of **Hardware** (CAD, printed parts, BOM, electronics and firmware). Hub: [dropbear_hardware](https://github.com/Hyperspawn/dropbear_hardware). Neighbours: [dropbear_hardware](https://github.com/Hyperspawn/dropbear_hardware), [dropbear_carapace](https://github.com/Hyperspawn/dropbear_carapace), [dropbear_printables](https://github.com/Hyperspawn/dropbear_printables), [dropbear_bom](https://github.com/Hyperspawn/dropbear_bom), [dropbear_electronics](https://github.com/Hyperspawn/dropbear_electronics), [dropbear_firmware](https://github.com/Hyperspawn/dropbear_firmware), [Dropbear-Neck-Assembly](https://github.com/Hyperspawn/Dropbear-Neck-Assembly), [dropbear-feet](https://github.com/Hyperspawn/dropbear-feet).
The whole ecosystem: [Dropbear](https://github.com/Hyperspawn/Dropbear) (start there) · docs: [dropbear_docs](https://github.com/Hyperspawn/dropbear_docs).

## Credits

Dropbear's CAD assembly: Hyperspawn. Motor 3D models and datasheets: MyActuator (the STEP archives are downloaded from the manufacturer by `tools/fetch_data.py`). Built on manifold3d (booleans), fTetWild and scikit-fem (finite elements), gmsh / OpenCASCADE (STEP meshing), python-fcl and trimesh (collisions), pyvista and Blender (pictures).

## Licence

Code: [PolyForm Noncommercial 1.0.0](LICENSE). Everything else (CAD, models, docs, images, video, data, weights): [CC BY-NC-SA 4.0](LICENSE-ASSETS). Noncommercial use, sharing and remixing are welcome; commercial use needs a license from [Hyperspawn](https://hyperspawn.co) (priyanshu@hyperspawn.co). "Dropbear" and "Hyperspawn" are trademarks: see [TRADEMARKS.md](TRADEMARKS.md). Third-party parts keep their own licences ([THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)).
