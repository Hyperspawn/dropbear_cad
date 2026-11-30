---
license: cc-by-nc-sa-4.0
tags:
  - robotics
  - humanoid
  - cad
  - finite-element-analysis
  - hardware
pretty_name: Dropbear CAD data
---

# Dropbear CAD data

The large files behind [**Hyperspawn/dropbear_cad**](https://github.com/Hyperspawn/dropbear_cad). That repository is
the pipeline that put Dropbear v2's MyActuator motors into the robot's CAD: official motor models on every joint axis,
re-made brackets, finite-element checks of every changed printed part, and the whole robot swept through 17 recorded
motions. Fetch these files with the repository's `python tools/fetch_data.py`, which checks each one's SHA-256 against
`data_manifest.json`.

| folder | contents |
|---|---|
| `data/robot/` | the CAD robot as extracted from the plant USD: per-body meshes (body-local, metres), frames, joints |
| `data/robot_final/` | the same with the final motors swapped in |
| `data/robot_final2/` | the final design: re-made mount rings, hub pads, clearance cuts, the ankle-B standoff, pin holes |
| `data/hand/` | the hand that replaces the CAD's servo bank |
| `data/wbc/logs/web_motions/` | 17 simulator rollouts (body poses, joint torques) of Dropbear performing walk, lunge, squat, jumps, kicks, dances |
| `data/vendor/myactuator/*.npz` | meshes of MyActuator's official motor models (the STEP archives are fetched from the manufacturer) |
| `out/cad/fea/*.npz` | finite-element stress fields of every changed printed or machined part |
| `out/actuators/` | the web model of the robot with the final motors |
| `out/scene/robot_final2_review.blend` | the Blender 5.1 review scene: motors by type, re-made printed parts amber, re-machined aluminium gold |

The motions are simulator results on a motor twin (Isaac Lab 2.2), not measurements on the real robot.

Licence: CC BY-NC-SA 4.0, noncommercial use only. Sharing and remixing are welcome, with credit and under the same
terms. For commercial use, contact [Hyperspawn](https://hyperspawn.co) (priyanshu@hyperspawn.co). "Dropbear" and
"Hyperspawn" are trademarks.
