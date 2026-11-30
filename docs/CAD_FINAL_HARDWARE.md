# The final actuators in the CAD (2026-11-29)

The final build (dropbear-wbc `docs/ACTUATORS.md` section 1) put into the CAD robot properly: the manufacturer's own
3D models of the motors, every bracket they touch re-made as a solid, the printed parts checked with finite elements,
and the moving robot checked for collisions through recorded motions. The numbers are in `out/cad/REPORT.md`
(`tools/cad_report.py`, written from the data); this page is the method and the decisions.

## What was done, in order

1. **Official motor models.** MyActuator's "2D/3D files" for the X8-120, X6-60 and X10-200 V4.1
   (www.myactuator.com/downloads-xseries, the 2026-09-20 releases; `data/vendor/myactuator/*.zip`). `tools/vendor_motors.py`
   meshes the STEP files (gmsh / OpenCASCADE), puts each on its axis with z from the output face, and reads off the
   bolt holes and locating pins by slicing the model. Their outlines match the drawings to 0.02 mm (X8-120 Ø96 x 76,
   X6-60 Ø80 x 67.5, X10-200 Ø124 x 63.5). The drawings had left two hole clockings open; the models settle them
   (the X6-60 output bolts start at 0 deg, the X10-200 housing bolts too).
2. **Where each motor goes** (`tools/cad_redesign.py`). The CAD motor comes out; the new one goes on the same axis with
   its output face on the face of the part it drives (measured: where that part touched the old motor), so no link
   moves. Two exceptions came out of the fit check:
   - **Elbow: X8-120, not X10-200.** The X10-200's Ø124 housing runs 9.5 mm into the arm-twist motor and a steel
     linkage bearing in the upper arm; no bracket change fixes that. The X8-120 only meets printed brackets.
   - **Shoulder pitch: the arm moves out 15.7 mm.** The X10-200 is 13 mm longer than the CAD's X10 1:7 and its back
     would run into the neck's stepper motors. Its back now sits where the old motor's did (1 mm further in), and the
     whole arm (10 bodies) moves out along the shoulder axis with its output face.
3. **Brackets, as solids** (manifold3d, exact booleans, mm):
   - every printed part that is not bolted to the motor and runs into it loses the motor's volume plus 0.8 mm;
     aluminium plates that held the old motor are re-machined the same way (bore, new bolt circle) and listed;
   - the bracket that held the motor gets a **mount ring** on the motor's mounting face with the real bolt circle
     (clearance holes, counterbores, pin holes), fused into it; where the old bracket held the motor by its back
     (shoulder roll), a 3 mm sleeve reaches it; the shoulder-pitch X10-200 bolts through its back face;
   - the ring is cut by the volume the driven parts sweep over their joint range plus 1 mm (convex hull of each
     piece, swept continuously), so nothing that turns can touch it;
   - the driven part gets a 5 mm **hub pad** on the new flange with its bolt circle and dowels; aluminium driven parts
     only get the new holes (re-machine).
4. **Strength** (`tools/fea_parts.py`): every changed printed part in a motor's load path, meshed with fTetWild,
   quadratic tetrahedra (scikit-fem), solid PLA (E 3.5 GPa), allowable 25 MPa (strength across layers). Held where it
   touches the rest of its link; loaded through the motor face as a rigid spider with the hardest joint force, bending
   moment and torque from the 17 recorded motions (and, separately, with the motor stalled at its peak torque). Cranks
   that drive a linkage are loaded by the torque and held at their rod-end pin (PhysX reports linkage forces on the
   loop joint, not the crank's).
5. **Moving parts** (`tools/cad_sweep.py`): all 630 parts posed with the simulator's recorded body poses through the
   17 motions (FCL collision checks), the overlapping pairs measured exactly.
6. **Panels:** Mk.15 is the APEX design regenerated on this hardware (`data/robot_final2`): 38 shells, 2323 g,
   126 mounts; clearance audit 0.5 mm at rest, 0.8 mm moving, 0.1 mm between shells (in
   [dropbear_carapace](https://github.com/Hyperspawn/dropbear_carapace): VERSIONS.md, `versions/mk15/`).
7. **Bearings** (`tools/bearing_check.py`): each skateboard bearing in the CAD matched to its joint and loaded with
   that joint's force from the motions (findings below).

## Findings (both sides run; the table gives the left, which the lunge loads harder)

Bulk stress = what 99.5 % of the part's volume stays under, in the hardest load each part saw in any of the 17
motions; margin = allowable / bulk (PLA 25 MPa across layers; 7075-T6 335 MPa = yield / 1.5). The peak is read at
least 2 mm from the supports and the load spider (a rigid support puts an artificial spike in the next elements; one
sliver element had reported 4e7 MPa) and is compared with 7075's fatigue limit (160 MPa). "Printed flat" is the margin
with the real stress directions when the part is printed with its layers parallel to the motor's face (across layers
25 MPa tension and 20 MPa shear, within a layer 50 MPa). The "conservative" margin is a screen: von Mises, compression
included, against PLA's weakest strength (25 MPa across layers) in every direction. It is not the margin of any real
print direction; with the real stress directions even the worst print direction does better (`out/cad/REPORT.md`).
Every number is in `out/cad/REPORT.md`.

| Part | Material | Bulk stress, motions | Margin, conservative | Printed flat (best) | Peak | Verdict |
|---|---|---|---|---|---|---|
| Shoulder-pitch mount (rear plate on the shoulder bracket) | PLA | 1.9 MPa | 13x | 11x | 2.1 MPa | strong |
| Shoulder-roll mount (sleeve + ring) | PLA | 2.3 MPa | 11x | 13x | 1.6 MPa | strong |
| Elbow mount (elbow hanger + ring) | PLA | 7.5 MPa | 3.4x | 6.7x | 5.9 MPa | strong |
| Elbow hub (bicep motor mate + pad) | PLA | 8.9 MPa | 2.8x | 3.9x (4.2x) | 5.1 MPa | strong |
| Hip-roll mount | PLA | 9.1 MPa | 2.8x | 6.6x (7.9x, layers along the motor axis) | 17.6 MPa | strong |
| **Hip-pitch mount** (hip motor bracket + ring, restored 2026-11-30) | PLA | 10.7 MPa | **2.3x** (was 1.2x) | **4.8x** (5.9x) | 11.5 MPa | strong |
| Knee mount (hip motor bracket + ring) | PLA | 8.7 MPa | 2.9x | 5.5x (7.2x) | 10.3 MPa | strong |
| Ankle-A mount | PLA | 5.1 MPa | 4.9x | 9.8x | 6.1 MPa | strong |
| Ankle-B mount (the 10 mm standoff, pin holes restored) | PLA | 5.5 MPa | 4.5x | 10x | 4.5 MPa | strong |
| **Hip-roll and hip-pitch hubs** | **7075 (was PLA)** | 23.7-30.3 MPa | 11-14x | - | 20-25 MPa | strong |
| **Ankle cranks** | **7075 (was PLA)** | 93-133 MPa | 2.5-3.6x | - | 92-136 MPa (< 160 fatigue) | strong |

- **Right side:** the legs are at or above the left's margins (the lunge leads with the left leg). The right elbow
  parts are lower (mount 2.3x, hub 1.7x across layers; 6.0x and 3.6x printed flat) because the simulator's right
  elbow binds and asks 1.8x the left's torque: a plant fault, not a design difference. Its cause
  (`tools/elbow_fork_check.py`): the USD's two joints that pin the forked rear hanger's plates to the forearm sit
  2.3-4.7 mm off the pin they share in the CAD, 3.06 mm apart on the right (1.46 mm on the left), so the plates fight
  as the elbow moves. The CAD's fork is coaxial on both sides: the real elbows should not bind.
- **Three parts cannot stay printed**, so the CAD makes them machined 7075 aluminium in the same shape:
  - the ankle cranks (`calf_motor_driver_ext`): up to 49 N m from the X6-60 over a 40 mm arm, 25 mm out from the
    flange, bends them to 102-129 MPa in PLA (4.7-6.8 cm3 over the allowable). The X8 Pro's 25 N m already loaded the
    printed cranks on the robot today past PLA by the same model;
  - the hip-pitch and hip-roll hubs (`yaw_waist_adapter_motor_exal`): they carry the whole leg (1.6 kN, 146 N m bending
    in a lunge) and their PLA bolt holes bear 23-29 MPa.
- **Crank B needs no fillet.** The "192 MPa corner" an earlier pass reported sat next to the rod-end pin, which the
  model holds rigid: 2 mm away from it the peak is 118-136 MPa (two meshings of the same part: the finite-element
  mesh moves a peak by about 15 %, the bulk by about 3 %), under 7075's fatigue limit.
- **The hip-pitch mount's ring is restored** (`tools/mount_boost.py`, 2026-11-30). It was the weakest printed part:
  1.2x on the conservative screen (2.3x in its worst print direction, 3.0x flat), because in one sector its new ring
  was only a ~3 mm ledge off the old plate and the stress piled up at the step. The generator had cut the ring back for
  the hip-yaw hub swinging +-80 deg about the CAD pose (twice the joint's range, direction unknown). The joint's real
  travel, measured in the CAD by turning the thigh and everything below it against the pelvis side (designed contacts
  left out): -50 deg (the knee-bend bracket: the simulator's limit) to +46 deg (the leg-pitch elastic's bracket; the
  simulator stops at +30). The turning direction is read off a recorded motion. Cleared for -55..+48 deg (the wider of
  the simulator's limits + 5 deg and the stops + 2 deg), the ring gets 5.8-5.9 cm3 (7 g) back in two sectors: left 2.3x / right 2.7x on the
  conservative screen, 4.2x / 5.1x in the worst print direction, 4.8x / 5.8x printed flat. More depth or width was
  tried and buys little (up to 2.7x for 32 g: `out/review/boost_ll_hip_joint.png`). Finer finite-element mesh
  (1.4 mm) for this part: the default 2.25 mm put one element through the ledge and scattered results by 20 %.
- **Locating pins** (`tools/pin_clear.py`, `tools/motor_clash.py`, 2026-11-30, from the designer's review note). Each
  new motor's official model has two 5 mm locating pins standing ~3 mm proud of its housing face. The generator drilled
  pin holes only in the mount ring, and the ankle-B standoff's sweep filled its blind pin holes, so an exact check of
  every motor against every part (manifold booleans at the CAD pose) found pins inside 7 parts. Stationary printed
  parts got pin holes (5.15 mm, 3.5 mm deep): both ankle-B standoffs (both pins), both elbow `power_mount_arm_1`, the
  hip-yaw `hard_limit_MIR_1` (left) and `hip_roll_front_bracket_strap_motor_1` (right). The pins were also checked
  against every part that turns with the joint over its range: on both hip-pitch X8-120s one pin meets the hip-yaw
  motor's cap (right: 292.5 deg, even at rest; left: 112.5 deg, from q = -30 deg in a squat), so that pin is left out
  (removed from the motor model; `pins_omitted_deg` in `out/cad/redesign.json`); each keeps one pin in its ring, its
  spigot and 10 bolts. Re-check: every motor clear of every part, except the right hand's fingers against the right
  hip-pitch motor in the arms-straight-down CAD pose (0.6 cm3; the old X10-S2 there had 1.45 cm3).
- **The elbow hub reads 1.3-1.4x on the conservative screen at motor stall** (120 N m into the joint): bolt-hole
  bearing around its 12 M4 flange bolts, i.e. compression. With the real stress directions it is 3.8x (left) / 3.5x
  (right) even printed the worst way: kept as designed.
- **Every printed part has at least 3x printed as advised** (`out/cad/REPORT.md`, last column; the web page gives each
  part's advice). Most are best flat; the hip-roll mount and the knee mount are a little better with the layers along
  the motor axis, but fine flat too.
- Hip yaw: the X8-120 bolts to the existing aluminium plates, re-machined (bore, bolt circle); no printed change.
- **Moving parts:** across all 17 motions the new hardware's only new contact was at the ankles, and it is now fixed
  in the CAD (`tools/ankle_b_offset.py`, 2026-11-30):
  - **the ankle-B X6-60 hit the 290 mm tie rod while walking.** It is 16 mm longer than the X8 Pro, and the rod (2.5 mm
    behind its back at the CAD's rest pose) passes up to 2.9 mm (left) / 5.7 mm (right) into it as the ankle flexes:
    414 / 613 mm3 at the worst frames, in the walk, kick and jumps. An earlier pass reported "up to 7.7 mm in jumping
    jacks, about 1 mm in big moves": it measured each pair only at its first frame of contact, and it posed the rods
    with the simulator's rotations, in which a rod spins freely about its length (the linkage's top pin is outside the
    articulation). Both are fixed (`cad_sweep.py` checks 12 frames spread over each pair's contacts;
    `cadlib.RodPlacer` places every tie rod from its two end points, its eye on the crank's pin). Today's X8 Pro keeps
    4-5 mm from the rod in the same poses, so the robot as built is fine;
  - no catalogue motor short enough has the ankle's torque and speed (the fastest shorter one, CubeMars AK10-9 at
    61.7 mm, still needs ~15 mm), and seating the motor deeper makes it worse;
  - **the fix: ankle motor B, its 7075 crank and the outboard sensor arm move 10 mm outboard along the motor axis.**
    The printed plate (`motor_calf_exal_mount_2`) is swept from its rails to the motor's new place, so a solid standoff
    bridges the gap (39 -> 49 cm3, +12 g; the bolt seat on the housing face is unchanged, the 10 M3 bolts are the same
    length); `calf_lower_bracket_1` gives up 1.5 cm3 where the motor and the crank now pass (one piece, 33 cm3 left).
    The 210 mm rod's top end moves out 10 mm with the crank: the rod turns 2.7 deg about its bottom ball and keeps
    its length (to 0.02 mm);
  - **what that does to the linkage** (`tools/ankle_b_linkage.py`, every frame of the 17 motions, the crank and the
    foot where the simulator had them): the moved ankle differs from the simulated one by at most 0.22 mm (left) /
    0.29 mm (right) of rod length, which is 0.34 deg / 0.58 deg of motor B's angle (99 % of frames: 0.34 / 0.53 deg).
    The rod's top joint: in the original CAD the 210 mm rod already stood 1.2-1.3 deg off square to its crank pin and
    swung to 2.1 / 2.3 deg in motion; after the move it stands 1.4-1.5 deg off the other way and reaches 2.7 / 3.1 deg.
    The unchanged 290 mm rods reach 1.8 / 3.0 deg today. So the move adds 0.6-0.8 deg and asks nothing of the joint
    the 290 mm rod's does not already need: rod-end bearings at the four rod tops take all of it; pin eyes need the
    same play they need today;
  - result: 6.9 mm (left) / 3.6 mm (right) between the motor and the rod at the worst frame of 17 motions, and the
    ankle sweep finds no other new contact (`out/cad/ankle_after/sweep.json`; before: `out/cad/ankle_before/`);
  - the crank-to-rod and rod-to-heel contacts the sweep lists are the rod-end joints themselves (they touch by design);
  - **the whole robot on the final design** (630 parts, 17 motions, 3,074 frames): 27 overlapping pairs, none with new
    or changed hardware. What remains is the bearing seats and the rods' ball ends (designed joints) and 1-2 frames of
    the walking policy putting one foot through the other (the simulator has no foot-to-foot contact).
- **Bearings** (`tools/bearing_check.py`): the CAD has 30 of the BOM's 48 skateboard bearings (608, 8 x 22 mm) and
  18 small 6 mm ones in the arms; each was matched to its joint and loaded with the joint's peak force from the
  motions. Three leg pivots go past a single 608's static rating (1.37 kN) at peak: on the left, the knee four-bar's
  two pivots (Revolute29, Revolute119: 2.1 kN = 1.54x) and the foot pivot (Revolute88: 2.4 kN = 1.78x), all in the
  lunge (it leads with the left leg); on the right, the foot pivot (1.6 kN = 1.19x) and the knee pivots at 0.94x, in
  brisk walking. Their 95th percentile is about 0.4-0.45x the rating, so it is lunges and hard steps that would dent
  the races, not normal use. Two 608s per pivot (the BOM's 48 against the CAD's 30 suggests some joints already have
  two) or a 6001 / 6201 (2.4-3.0 kN static) fix it. Every other bearing stays under 0.15x. The loop joints of the
  linkages have no measured force. Printed bearing seats under constant load creep and loosen: give these three
  pivots metal sleeves or PETG / PA-CF seats.
- **Room for a second 608** (`tools/bearing_room.py`): at the foot pivot (Revolute88) there is 33 mm free beside the
  bearing: a second 608 fits once its boss in `basis_left_1` is 7 mm longer. At the knee four-bar's pin (Revolute29 /
  Revolute119) the pin carries one bearing in each link with only 5.5-6 mm between them: no room for a second; a
  stronger bearing in the same 8 x 22 x 7 envelope (check the static rating on the datasheet) or a bigger pin and
  bearing.
- The elbow's arm-cuff bracket kept three 1.5 mm fins (its old cooling slots, cut through by the motor's clearance
  arc): trimmed (`tools/trim_fins.py`, 1.2 cm3 each side; the part stays one piece).
- Pairs that touch only because the simulator's joints sit slightly off the CAD (they touch standing still too) are
  separated in REPORT.md.

## Outputs

- `data/robot_final2/`: the robot with the new hardware, in the generator's format (CARAPACE_ROBOT_DATA).
- `out/cad/parts/<joint>/*.stl` (written by the tools, not in git): every new or changed part, mm, ready for a slicer;
  the final printable set is published in [dropbear_printables](https://github.com/Hyperspawn/dropbear_printables).
- `out/cad/redesign.json`, `fea/`, `sweep.json`, `fit_catalog.json`, `REPORT.md`.
- `out/renders/cad_closeups/` (copies in `docs/images/closeups/`): shoulder, elbow, hip (front and back), knee, ankle; motors by type, re-made printed
  parts amber, re-machined aluminium gold.

## What this does not prove

- The models are linear-elastic and solid. Printed anisotropy is taken into account only as strengths across and within
  layers (typical values for solid PLA, not measured on your printer); infill and layer lines are not modelled. Print
  these parts solid (100 % infill or 6+ walls) in the advised direction.
- Bolts, threads and pin fits are modelled as holes, not as preload or bearing stress in the threads.
- The ankle-B move is only in the CAD and the replays: the simulator's plant (the plant USD) still has motor B where it was.
  The trained ankle and the moved one differ by at most 0.58 deg of motor B's angle (0.29 mm of rod length,
  `out/cad/ankle_b_linkage.json`). To make the plant match: on each side move `Revolute111`'s anchor on the crank
  (`local_pos0`) 10 mm along its pin axis, outboard, and the 210 mm rod body with it, re-aiming the rod's
  `Revolute115` anchor (`local_pos0` on the rod) at the same ball.
- Tie rods are placed from their end points with their eye on the crank's pin axis: right for a rod-end bearing or a
  pin; the simulator itself leaves them free to spin.
- The simulator's plant (the plant USD) still has the old shoulder geometry; the 15.7 mm arm offset is in the CAD and the
  replays, not in the dynamics.
- Check one of each motor against its 3D model on the bench (hole clocking, pin height) before printing a set.

## Reproduce

```
python tools/fetch_data.py         (the robot, the motions and the motor models, SHA-256 checked)
python tools/vendor_motors.py
python tools/cad_redesign.py
python tools/trim_fins.py            (after the redesign: the elbow cuff's fins)
python tools/ankle_b_offset.py       (after the redesign: ankle motor B 10 mm out; keeps a backup)
python tools/mount_boost.py apply lim LL_hip_joint RL_hip_joint   (the hip-pitch ring; backup kept)
python tools/mount_boost.py study LL_hip_joint base lim lim+back6 lim+grow6+back6 ...   (the variants)
python tools/pin_clear.py            (locating-pin holes, or the pin left out; backup kept)
python tools/motor_clash.py          (exact check: every motor against every part at the CAD pose)
python tools/ankle_shift_study.py    (why 10 mm)
python tools/ankle_b_linkage.py      (the moved ankle vs the simulated one; rod-top joint angles)
python tools/elbow_fork_check.py     (why the plant's right elbow binds)
bash tools/fea_all.sh                               (every joint, one process each; or fea_parts.py <joint>)
python tools/fea_parts.py --repeak   (re-score saved results, no new solve)
python tools/bearing_room.py
python tools/cad_sweep.py
python tools/bearing_check.py
python tools/fit_catalog.py
python tools/cad_report.py
```
