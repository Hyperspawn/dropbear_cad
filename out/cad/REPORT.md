# Final hardware in the CAD: motor mounts, strength, moving parts

Written by `tools/cad_report.py` from the data; method and decisions: `docs/CAD_FINAL_HARDWARE.md`.

## Motor slots

| Joint | Motor | Output face [mm] | Mount (bracket, bolts) | Driven part | Cut for clearance | Re-machined aluminium |
|---|---|---|---|---|---|---|
| LH_elbow_joint (elbow) | X8-120 | +2.5 | elbow_hangar1_1: 10 x M3 on PCD 88.0 into the housing face (4 mm under the head), 2 locating pins 5.0 mm | bicep_motor_mate_1 (printed) | arm_cuff_bicep_bracket_1, elbow_hangar_1 | - |
| LH_pitch (shoulder roll) | X8-120 | +2.4 | shoulder_motor_bicep_rotor_bracket_1 (sleeve): 10 x M3 on PCD 88.0 into the housing face (4 mm under the head), 2 locating pins 5.0 mm | shoulder_ex_al_interface__2__1 (aluminium) | shoulder_motor_bicep_rotor_bracket_1 | shoulder_ex_al_interface__2__1 |
| LH_yaw (shoulder pitch) | X10-200 | -12.2 | rear_right_shoulder_MIR_1: 8 x M4 on PCD 115.6 into the back face (positions from the official model) | shoulder_roll_al_mot_MIR1__2__1 (aluminium) | right_shoulder_motor_adapter_MIR_1, rear_right_shoulder_MIR_1, shoulder_motor_bicep_rotor_bracket_1 | shoulder_roll_al_mot_MIR1__2__1 |
| LL_Revolute67 (ankle A) | X6-60 | +2.5 | motor_calf_exal_mount_4: 10 x M3 on PCD 72.5 into the housing face (4 mm under the head), 2 locating pins 5.0 mm | calf_motor_driver_ext_1 (aluminium) | bearing_sensor_adapter_1, bearing_sensor_adapter_arm_1, motor_calf_exal_mount_3, calf_motor_driver_ext_1 | calf_motor_driver_ext_1 |
| LL_Revolute81 (ankle B) | X6-60 | +2.6 | motor_calf_exal_mount_2: 10 x M3 on PCD 72.5 into the housing face (4 mm under the head), 2 locating pins 5.0 mm | calf_motor_driver_ext_2 (aluminium) | motor_calf_exal_mount_1, calf_lower_bracket_left_1, bearing_sensor_adapter_2, bearing_sensor_adapter_arm_2 | calf_motor_driver_ext_2 |
| LL_hip_joint (hip pitch) | X8-120 | +0.1 | hip_motor_bracket_v5_right_MIR_1: 10 x M3 on PCD 88.0 into the housing face (4 mm under the head), 2 locating pins 5.0 mm | yaw_waist_adapter_motor_exal_MIR1__4__1 (aluminium) | motor_yaw_cap__1__1, knee_bend_motor_bracket_hip__1__1, hip_motor_bracket_v5_right_MIR__1__1 | yaw_waist_adapter_motor_exal_MIR1__4__1 |
| LL_knee_actuator_joint (knee) | X10-200 | -1.0 | hip_motor_bracket_v5_right_MIR__1__1: 16 x M4 on PCD 116.5 into the housing face (4 mm under the head) | hip_ex_al_base_MIR_1 (aluminium) | hip_motor_bracket_v5_right_MIR_1, thigh_outer_encoder_mount__1__1, limit_bracket_knee_1, hip_motor_bracket_v5_right_MIR__1__1, leg_pitch_elastic__3__1, leg_pitch_elastic_1 | hip_ex_al_base_MIR_1 |
| PG_left_leg_pitch (hip roll) | X8-120 | +0.1 | butt_center_rear_bracket_1: 10 x M3 on PCD 88.0 into the housing face (4 mm under the head), 2 locating pins 5.0 mm | yaw_waist_adapter_motor_exal_MIR1__2__1 (aluminium) | butt_mag__1__1, hip_motor_bracket_v5_right_MIR_MIR2_1, bearing_torso_rocker_mount_rear_1 | yaw_waist_adapter_motor_exal_MIR1__2__1 |
| PG_left_leg_roll (hip yaw) | X8-120 | -0.1 | hip_roll_al_bracket_MIR__1__1: 10 x M3 on PCD 88.0 into the housing face (4 mm under the head), 2 locating pins 5.0 mm | hip_roll_al_mot_MIR2_1 (aluminium) | hip_roll_front_bracket_strap_motor__1__1 | hip_roll_al_bracket_1, hip_roll_al_bracket_MIR__1__1, hip_roll_al_mot_MIR2_1, hip_roll_al_mot_MIR2__3__1, pelvicgirdle_2020_100mm__1___1__1 |
| PG_right_leg_pitch (hip roll) | X8-120 | -0.1 | butt_center_rear_bracket_1: 10 x M3 on PCD 88.0 into the housing face (4 mm under the head), 2 locating pins 5.0 mm | yaw_waist_adapter_motor_exal_MIR1__1___1__1 (aluminium) | butt_mag_1, bearing_torso_rocker_mount_rear_MIR_1, hip_motor_bracket_v5_right_MIR_MIR2_1, yaw_waist_adapter_motor_exal_MIR1__1___1__1 | yaw_waist_adapter_motor_exal_MIR1__1___1__1 |
| PG_right_leg_roll (hip yaw) | X8-120 | +0.1 | hip_roll_al_bracket__1__1: 10 x M3 on PCD 88.0 into the housing face (4 mm under the head), 2 locating pins 5.0 mm | hip_roll_al_mot_MIR2__2__1 (aluminium) | hip_roll_front_bracket_strap_motor__2__1 | hip_roll_al_bracket_MIR_1, hip_roll_al_bracket__1__1, hip_roll_al_mot_MIR2__2__1 |
| RH_elbow_joint (elbow) | X8-120 | +2.5 | elbow_hangar1_1: 10 x M3 on PCD 88.0 into the housing face (4 mm under the head), 2 locating pins 5.0 mm | bicep_motor_mate_1 (printed) | arm_cuff_bicep_bracket_1, elbow_hangar_1 | - |
| RH_pitch (shoulder roll) | X8-120 | +2.5 | shoulder_motor_bicep_rotor_bracket_1 (sleeve): 10 x M3 on PCD 88.0 into the housing face (4 mm under the head), 2 locating pins 5.0 mm | shoulder_ex_al_interface__2__1 (aluminium) | shoulder_motor_bicep_rotor_bracket_1 | shoulder_ex_al_interface__2__1 |
| RH_yaw (shoulder pitch) | X10-200 | -12.4 | right_shoulder_motor_adapter_1: 8 x M4 on PCD 115.6 into the back face (positions from the official model) | shoulder_roll_al_mot_MIR1__2__1 (aluminium) | rear_right_shoulder_1, right_shoulder_motor_adapter_1, shoulder_motor_bicep_rotor_bracket_1 | rightarm_2020_100mm__9__1, shoulder_roll_al_mot_MIR1__1__1, shoulder_roll_al_mot_MIR1__2__1 |
| RL_Revolute67 (ankle A) | X6-60 | +2.5 | motor_calf_exal_mount_4: 10 x M3 on PCD 72.5 into the housing face (4 mm under the head), 2 locating pins 5.0 mm | calf_motor_driver_ext_1 (aluminium) | bearing_sensor_adapter_1, bearing_sensor_adapter_arm_1, motor_calf_exal_mount_3, calf_motor_driver_ext_1 | calf_motor_driver_ext_1 |
| RL_Revolute81 (ankle B) | X6-60 | +2.6 | motor_calf_exal_mount_2: 10 x M3 on PCD 72.5 into the housing face (4 mm under the head), 2 locating pins 5.0 mm | calf_motor_driver_ext_2 (aluminium) | motor_calf_exal_mount_1, calf_lower_bracket_left_1, bearing_sensor_adapter_2, bearing_sensor_adapter_arm_2 | calf_motor_driver_ext_2 |
| RL_hip_joint (hip pitch) | X8-120 | +0.1 | hip_motor_bracket_v5_right_MIR_1: 10 x M3 on PCD 88.0 into the housing face (4 mm under the head), 2 locating pins 5.0 mm | yaw_waist_adapter_motor_exal_MIR1__3__1 (aluminium) | motor_yaw_cap_1, knee_bend_motor_bracket_hip__1__1, hip_motor_bracket_v5_right_MIR__1__1 | yaw_waist_adapter_motor_exal_MIR1__3__1 |
| RL_knee_actuator_joint (knee) | X10-200 | -0.9 | hip_motor_bracket_v5_right_MIR__1__1: 16 x M4 on PCD 116.5 into the housing face (4 mm under the head) | hip_ex_al_base_MIR_1 (aluminium) | hip_motor_bracket_v5_right_MIR_1, thigh_outer_encoder_mount__1__1, limit_bracket_knee_1, hip_motor_bracket_v5_right_MIR__1__1, leg_pitch_elastic__3__1, leg_pitch_elastic_1 | hip_ex_al_base_MIR_1 |

The shoulder-pitch X10-200 sits further out than the CAD motor; 20 arm bodies move with it (left arm [-0.0, 15.74, 0.0] mm, a translation along the shoulder axis).

## Parts under load (finite elements; solid PLA allowable 25 MPa, 7075-T6 335 MPa = yield / 1.5)

Bulk = the stress 99.5 % of the part's volume stays under; peak = the highest element away from the supports and the loaded face. Margin = allowable / bulk.

| Joint | Part | Material | Role | Loads (motion) | Motion bulk / peak [MPa] | Margin | Stall bulk / peak [MPa] | Margin | Over allowable [cm3] | Verdict | Printed flat / best (from the motor axis) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| LH_elbow_joint | elbow_hangar1_1 | PLA (solid print) | mount | 56 N m, 932 N radial, 7 N m bending | 7.5 / 5.9 | 3.4x | 10.9 / 7.4 | 2.3x | 0.00 | ok | 6.7x / 6.7x (0 deg) |
| LH_elbow_joint | bicep_motor_mate_1 | PLA (solid print) | output | 56 N m, 932 N radial, 7 N m bending | 8.9 / 5.1 | 2.8x | 17.7 / 9.2 | 1.4x | 0.00 | ok | 3.9x / 4.2x (45 deg) |
| LH_pitch | shoulder_motor_bicep_rotor_bracket_1 | PLA (solid print) | mount | 32 N m, 294 N radial, 32 N m bending | 2.3 / 1.6 | 10.9x | 5.2 / 3.0 | 4.8x | 0.00 | ok | 13.4x / 13.4x (0 deg) |
| LH_yaw | rear_right_shoulder_MIR_1 | PLA (solid print) | mount | 29 N m, 308 N radial, 37 N m bending | 1.9 / 2.1 | 13.4x | 7.0 / 5.8 | 3.6x | 0.00 | ok | 11.0x / 11.1x (45 deg) |
| LL_hip_joint | hip_motor_bracket_v5_right_MIR_1 | PLA (solid print) | mount | 153 N m, 1580 N radial, 146 N m bending | 10.7 / 11.5 | 2.3x | 9.9 / 10.7 | 2.5x | 0.01 | ok | 4.8x / 5.9x (55 deg) |
| LL_hip_joint | yaw_waist_adapter_motor_exal_MIR1__4__1 | 7075-T6 | output | 153 N m, 1580 N radial, 146 N m bending | 30.3 / 25.1 | 11.1x | 28.3 / 24.2 | 11.8x | 0.00 | ok | - |
| LL_knee_actuator_joint | hip_motor_bracket_v5_right_MIR__1__1 | PLA (solid print) | mount | 170 N m, 1900 N radial, 213 N m bending | 8.7 / 10.3 | 2.9x | 8.7 / 10.3 | 2.9x | 0.00 | ok | 5.5x / 7.2x (90 deg) |
| LL_Revolute67 | motor_calf_exal_mount_4 | PLA (solid print) | mount | 49 N m, 1220 N radial, 33 N m bending | 5.1 / 6.1 | 4.9x | 5.4 / 6.0 | 4.6x | 0.00 | ok | 9.8x / 10.6x (90 deg) |
| LL_Revolute67 | calf_motor_driver_ext_1 | 7075-T6 | output | 49 N m, 1220 N radial, 33 N m bending | 103.0 / 129.8 | 3.3x | 125.8 / 157.1 | 2.7x | 0.00 | ok | - |
| LL_Revolute81 | motor_calf_exal_mount_2 | PLA (solid print) | mount | 60 N m, 1504 N radial, 41 N m bending | 5.5 / 4.5 | 4.5x | 5.5 / 4.5 | 4.5x | 0.00 | ok | 10.1x / 11.5x (90 deg) |
| LL_Revolute81 | calf_motor_driver_ext_2 | 7075-T6 | output | 60 N m, 1504 N radial, 41 N m bending | 132.6 / 112.7 | 2.5x | 132.6 / 112.7 | 2.5x | 0.00 | ok | - |
| PG_left_leg_pitch | butt_center_rear_bracket_1 | PLA (solid print) | mount | 94 N m, 349 N radial, 135 N m bending | 9.1 / 17.6 | 2.8x | 9.4 / 17.7 | 2.6x | 0.03 | hot spot | 6.6x / 7.9x (90 deg) |
| PG_left_leg_pitch | yaw_waist_adapter_motor_exal_MIR1__2__1 | 7075-T6 | output | 94 N m, 349 N radial, 135 N m bending | 23.7 / 20.0 | 14.2x | 25.1 / 20.8 | 13.3x | 0.00 | ok | - |
| PG_right_leg_pitch | butt_center_rear_bracket_1 | PLA (solid print) | mount | 93 N m, 381 N radial, 115 N m bending | 6.7 / 9.7 | 3.7x | 7.0 / 9.7 | 3.6x | 0.02 | ok | 8.6x / 9.3x (45 deg) |
| PG_right_leg_pitch | yaw_waist_adapter_motor_exal_MIR1__1___1__1 | 7075-T6 | output | 93 N m, 381 N radial, 115 N m bending | 19.8 / 16.3 | 16.9x | 21.8 / 17.2 | 15.4x | 0.00 | ok | - |
| RH_elbow_joint | elbow_hangar1_1 | PLA (solid print) | mount | 90 N m, 1505 N radial, 12 N m bending | 11.0 / 7.4 | 2.3x | 12.1 / 7.8 | 2.1x | 0.01 | ok | 6.0x / 6.0x (0 deg) |
| RH_elbow_joint | bicep_motor_mate_1 | PLA (solid print) | output | 90 N m, 1505 N radial, 12 N m bending | 14.8 / 8.5 | 1.7x | 18.9 / 10.4 | 1.3x | 0.01 | ok | 3.6x / 3.8x (55 deg) |
| RH_pitch | shoulder_motor_bicep_rotor_bracket_1 | PLA (solid print) | mount | 39 N m, 223 N radial, 36 N m bending | 2.5 / 2.4 | 9.8x | 4.8 / 3.7 | 5.2x | 0.00 | ok | 13.1x / 13.8x (90 deg) |
| RH_yaw | right_shoulder_motor_adapter_1 | PLA (solid print) | mount | 41 N m, 1524 N radial, 76 N m bending | 4.5 / 5.0 | 5.5x | 7.2 / 8.2 | 3.5x | 0.00 | ok | 10.4x / 10.4x (0 deg) |
| RL_hip_joint | hip_motor_bracket_v5_right_MIR_1 | PLA (solid print) | mount | 138 N m, 1020 N radial, 111 N m bending | 9.4 / 7.1 | 2.7x | 8.8 / 6.7 | 2.8x | 0.00 | ok | 5.8x / 6.8x (45 deg) |
| RL_hip_joint | yaw_waist_adapter_motor_exal_MIR1__3__1 | 7075-T6 | output | 138 N m, 1020 N radial, 111 N m bending | 24.2 / 20.3 | 13.9x | 23.1 / 19.7 | 14.5x | 0.00 | ok | - |
| RL_knee_actuator_joint | hip_motor_bracket_v5_right_MIR__1__1 | PLA (solid print) | mount | 170 N m, 1135 N radial, 121 N m bending | 6.3 / 5.6 | 4.0x | 6.3 / 5.6 | 4.0x | 0.00 | ok | 8.4x / 9.9x (90 deg) |
| RL_Revolute67 | motor_calf_exal_mount_4 | PLA (solid print) | mount | 43 N m, 1080 N radial, 29 N m bending | 4.7 / 4.6 | 5.3x | 5.3 / 4.7 | 4.7x | 0.00 | ok | 10.6x / 11.6x (90 deg) |
| RL_Revolute67 | calf_motor_driver_ext_1 | 7075-T6 | output | 43 N m, 1080 N radial, 29 N m bending | 92.7 / 91.9 | 3.6x | 127.8 / 130.3 | 2.6x | 0.00 | ok | - |
| RL_Revolute81 | motor_calf_exal_mount_2 | PLA (solid print) | mount | 60 N m, 1504 N radial, 41 N m bending | 5.3 / 4.1 | 4.7x | 5.3 / 4.1 | 4.7x | 0.00 | ok | 10.3x / 11.8x (90 deg) |
| RL_Revolute81 | calf_motor_driver_ext_2 | 7075-T6 | output | 60 N m, 1504 N radial, 41 N m bending | 124.4 / 117.9 | 2.7x | 124.4 / 117.9 | 2.7x | 0.00 | ok | - |

Peak = the highest element at least 2 mm from the supports and the load spider (no slivers): a rigid support puts an artificial spike in the next elements. Printed flat / best: the margin with the real stress directions when printed that way (across layers 25 MPa tension, 20 MPa shear; within a layer 50 MPa); the bulk and verdict columns assume every layer crosses the load.

## Moving parts (recorded motions)

17 motions, 3074 frames (every 2nd policy step), 630 parts. Pairs on different bodies that overlap: 27; with new or changed hardware: 0; of those overlapping more than 5 mm3: 0 (0 already when standing: the simulator's joints sit slightly off the CAD).

| Part | Part | New hardware | Frames | Worst overlap [mm3] | In | Also standing |
|---|---|---|---|---|---|---|
| RL_290mm_tie_rod_v1_1/rightleg_290mm_tie_rod_v1_1 | RL_skateboard_bearing_left_2/heel_top_MIRleft_1 | no | 1370 | 20 | side_jump | yes |
| LL_basis_left_1/basis_left_1 | LL_skateboard_bearing_left_2/skateboard_bearing_left_2 | no | 1292 | 7 | walker | yes |
| RL_skateboard_bearing__20__1/skateboard_bearing__19__1 | RL_double_bracket_10deg_MIR_MIR_MIR_1/double_bracket_10deg_MIR_MIR_MIR_1 | no | 520 | 6 | walk | no |
| RL_double_bracket_10deg_MIR_MIR_MIR_1/double_bracket_10deg_MIR_MIR_MIR_1 | RL_skateboard_bearing__16__1/skateboard_bearing__18__1 | no | 501 | 11 | walker | no |
| LL_210mm_tie_rod_v1_1/leftleg_210mm_tie_rod_v1_1 | LL_skateboard_bearing_left_2/heel_topleft_1 | no | 493 | 66 | walker | yes |
| LL_290mm_tie_rod_v1_1/leftleg_290mm_tie_rod_v1_1 | LL_skateboard_bearing_left_2/heel_top_MIRleft_1 | no | 483 | 15 | walk_brisk | yes |
| RL_double_bracket_10deg_MIR_MIR_MIR_1/double_bracket_10deg_MIR_MIR_MIR_1 | RL_skateboard_bearing__14__1/skateboard_bearing__17__1 | no | 379 | 31 | dance_step | no |
| RL_double_bracket_10deg_MIR_MIR_MIR_1/double_bracket_10deg_MIR_MIR_MIR_1 | RL_skateboard_bearing__13__1/skateboard_bearing__12__1 | no | 369 | 20 | dance_step | no |
| LL_skateboard_bearing__20__1/skateboard_bearing__19__1 | LL_double_bracket_10deg_MIR_MIR_MIR_1/double_bracket_10deg_MIR_MIR_MIR_1 | no | 245 | 7 | walker | yes |
| LL_double_bracket_10deg_MIR_MIR_MIR_1/double_bracket_10deg_MIR_MIR_MIR_1 | LL_skateboard_bearing__16__1/skateboard_bearing__18__1 | no | 236 | 6 | walker | yes |
| LL_double_bracket_10deg_MIR_MIR_MIR_1/double_bracket_10deg_MIR_MIR_MIR_1 | LL_skateboard_bearing__14__1/skateboard_bearing__17__1 | no | 130 | 51 | jumping_jacks | no |
| LL_double_bracket_10deg_MIR_MIR_MIR_1/double_bracket_10deg_MIR_MIR_MIR_1 | LL_skateboard_bearing__13__1/skateboard_bearing__12__1 | no | 122 | 52 | jumping_jacks | no |
| RL_RMD_X10_S2_MIR4Rotor_1/bearingstrap__1__1 | RL_skateboard_bearing__14__1/skateboard_bearing__14__1 | no | 32 | 4 | celebrate | no |
| RL_RMD_X10_S2_MIR4Rotor_1/bearingstrap__1__1 | RL_skateboard_bearing__13__1/skateboard_bearing__13__1 | no | 32 | 4 | jump | no |
| RL_bearingstrap_1/double_bracket_1 | RL_skateboard_bearing__20__1/skateboard_bearing__20__1 | no | 3 | 0 | celebrate | no |
| LL_skateboard_bearing_left_2/toes_1 | RL_basis_left_1/basis_left_1 | no | 2 | 5585 | walker | no |
| LL_skateboard_bearing_left_2/foot_top_1 | RL_basis_left_1/basis_left_1 | no | 2 | 62 | walker | no |
| LL_skateboard_bearing_left_2/toes_1 | RL_skateboard_bearing_left_2/rightleg_2020_150mm__6__2 | no | 2 | 3492 | walker | no |
| LL_skateboard_bearing_left_2/toes_1 | RL_skateboard_bearing_left_2/tie_rod_ankle_brackket_left_1 | no | 2 | 5880 | walker | no |
| LL_skateboard_bearing_left_2/toes_1 | RL_skateboard_bearing_left_2/heel_bracket_left_1 | no | 2 | 4912 | walker | no |
| RL_bearingstrap_1/double_bracket_1 | RL_skateboard_bearing__16__1/skateboard_bearing__16__1 | no | 1 | 0 | celebrate | no |
| LL_skateboard_bearing_left_2/toes_1 | RL_skateboard_bearing_left_2/skateboard_bearing_left_2 | no | 1 | 44 | walker | no |
| LL_skateboard_bearing_left_2/foot_top_1 | RL_skateboard_bearing_left_2/heel_bracket_left_1 | no | 1 | 332 | walker | no |
| LL_skateboard_bearing_left_2/foot_top_1 | RL_skateboard_bearing_left_2/rightleg_2020_150mm__6__2 | no | 1 | 1106 | walker | no |
| LL_skateboard_bearing_left_2/toes_rotor_1 | RL_skateboard_bearing_left_2/rightleg_2020_150mm__6__2 | no | 1 | 9718 | walker | no |
| LL_skateboard_bearing_left_2/foot_top_1 | RL_skateboard_bearing_left_2/tie_rod_ankle_brackket_left_1 | no | 1 | 542 | walker | no |
| LL_skateboard_bearing_left_2/tie_rod_ankle_brackket_left_1 | RL_290mm_tie_rod_v1_1/rightleg_290mm_tie_rod_v1_1 | no | 1 | 89 | walker | no |

On the final design (ankle motor B moved out, the elbow cuff's fins trimmed). The ankle tie rods are placed from their end points (`cadlib.RodPlacer`; in the simulator's recordings they spin freely about their length), and each pair's overlap is measured at up to 12 frames spread over its contacts. What remains: the bearing seats and the rods' ball ends (designed joints, also standing), and 1-2 frames of the walking policy putting one foot through the other (the simulator has no foot-to-foot contact): a policy matter, not the CAD.

## Ankle motor B moved 10 mm outboard (`tools/ankle_b_offset.py`)

The ankle-B X6-60's back ran into the 290 mm tie rod while walking. Motor, 7075 crank, the sensor arm on its axis and the 210 mm rod's top move out along the motor axis; the printed plate is swept into a standoff. Tie rods are placed from their end points (`cadlib.RodPlacer`: the simulator spins them).

| Side | 0 mm | 4 mm | 6 mm | 8 mm | 10 mm | 12 mm | 14 mm | 16 mm | 18 mm | 20 mm | 22 mm |
|---|---|---|---|---|---|---|---|---|---|---|---|
| LL gap to the rod [mm] | -2.9 | 0.8 | 2.8 | 4.8 | 6.8 | 8.8 | 10.8 | 12.8 | 14.8 | 16.8 | 18.8 |
| RL gap to the rod [mm] | -5.7 | -1.7 | 0.3 | 2.3 | 4.3 | 6.3 | 8.3 | 10.3 | 12.3 | 14.3 | 16.3 |

(smallest gap over 17 motions, the motor's real outline; negative = overlap)

- LL: motor_calf_exal_mount_2: swept 10 mm outboard into a standoff; 39.0 -> 48.6 cm3 (+12 g PLA), 1 piece(s); LL_210mm_tie_rod_v1_1: top end 10 mm outboard; the rod tilts 2.7 deg about its bottom ball and is 0.02 mm longer (centre to centre 211.0 -> 211.0 mm); cut: calf_lower_bracket_1 1549 mm3; aluminium conflicts: none
- RL: motor_calf_exal_mount_2: swept 10 mm outboard into a standoff; 39.0 -> 48.6 cm3 (+12 g PLA), 1 piece(s); RL_210mm_tie_rod_v1_1: top end 10 mm outboard; the rod tilts 2.7 deg about its bottom ball and is 0.01 mm longer (centre to centre 209.2 -> 209.2 mm); cut: calf_lower_bracket_1 1549 mm3; aluminium conflicts: none

### Ankle parts before the move (17 motions, worst of up to 12 frames per pair)

| Part | Part | Frames | Worst overlap [mm3] | In |
|---|---|---|---|---|
| RL_basis_left_1/basis_left_1 | RL_skateboard_bearing_left_2/skateboard_bearing_left_2 | 1564 | 9 | walker |
| RL_290mm_tie_rod_v1_1/rightleg_290mm_tie_rod_v1_1 | RL_skateboard_bearing_left_2/heel_top_MIRleft_1 | 1082 | 42 | kick |
| LL_basis_left_1/basis_left_1 | LL_skateboard_bearing_left_2/skateboard_bearing_left_2 | 987 | 5 | walker |
| RL_210mm_tie_rod_v1_1/rightleg_210mm_tie_rod_v1_1 | RL_skateboard_bearing_left_2/heel_topleft_1 | 818 | 248 | walker |
| LL_210mm_tie_rod_v1_1/leftleg_210mm_tie_rod_v1_1 | LL_skateboard_bearing_left_2/heel_topleft_1 | 754 | 122 | walker |
| LL_290mm_tie_rod_v1_1/leftleg_290mm_tie_rod_v1_1 | LL_skateboard_bearing_left_2/heel_top_MIRleft_1 | 703 | 44 | walker |
| LL_double_bracket_10deg_MIR_MIR_MIR_1/ACT_X6-60_LL_Revolute81 | LL_290mm_tie_rod_v1_1/leftleg_290mm_tie_rod_v1_1 | 105 | 414 | walker |
| RL_double_bracket_10deg_MIR_MIR_MIR_1/ACT_X6-60_RL_Revolute81 | RL_290mm_tie_rod_v1_1/rightleg_290mm_tie_rod_v1_1 | 14 | 112 | kick |

### Ankle parts after the move (17 motions, worst of up to 12 frames per pair)

| Part | Part | Frames | Worst overlap [mm3] | In |
|---|---|---|---|---|
| RL_basis_left_1/basis_left_1 | RL_skateboard_bearing_left_2/skateboard_bearing_left_2 | 1759 | 9 | walker |
| LL_basis_left_1/basis_left_1 | LL_skateboard_bearing_left_2/skateboard_bearing_left_2 | 1412 | 8 | walker |
| RL_210mm_tie_rod_v1_1/rightleg_210mm_tie_rod_v1_1 | RL_skateboard_bearing_left_2/heel_topleft_1 | 854 | 201 | walker |
| RL_290mm_tie_rod_v1_1/rightleg_290mm_tie_rod_v1_1 | RL_skateboard_bearing_left_2/heel_top_MIRleft_1 | 757 | 19 | squat |
| LL_290mm_tie_rod_v1_1/leftleg_290mm_tie_rod_v1_1 | LL_skateboard_bearing_left_2/heel_top_MIRleft_1 | 733 | 52 | squat |
| LL_210mm_tie_rod_v1_1/leftleg_210mm_tie_rod_v1_1 | LL_skateboard_bearing_left_2/heel_topleft_1 | 627 | 114 | walker |

Basis-to-bearing and rod-to-heel pairs are the bearing seats and the rods' ball ends (designed joints).

### The moved ankle against the simulated one (`tools/ankle_b_linkage.py`)

Crank and foot where the simulator had them, every 2nd frame of the 17 motions. Mismatch = the moved rod's change of end-to-end length less the old one's; motor error = the motor angle that takes it up. Rod vs pin plane = the angle between the rod and the plane square to its crank pin (what the rod's top joint sees).

| Rod | Rest length old / new [mm] | Mismatch p99 / max [mm] | Motor error p99 / max [deg] | Rod vs pin plane, old [deg] | New [deg] |
|---|---|---|---|---|---|
| LL_210mm_tie_rod_v1_1 | 210.99 / 211.01 | 0.17 / 0.21 | 0.34 / 0.34 | +0.0 to +2.1 | -2.7 to -0.6 |
| LL_290mm_tie_rod_v1_1 | 290.27 / 290.27 | 0.00 / 0.00 | 0.00 / 0.00 | -1.5 to +1.8 | -1.5 to +1.8 |
| RL_210mm_tie_rod_v1_1 | 209.20 / 209.21 | 0.21 / 0.29 | 0.53 / 0.58 | -2.3 to +0.4 | +0.4 to +3.1 |
| RL_290mm_tie_rod_v1_1 | 289.73 / 289.73 | 0.00 / 0.00 | 0.00 / 0.00 | -3.0 to +1.6 | -3.0 to +1.6 |

The 290 mm rods are unchanged (zero mismatch): their swing is what every rod-top joint already takes.

## Why the plant's right elbow binds (`tools/elbow_fork_check.py`)

The forearm hangs on a forked rear hanger: two plates on one pivot, one pin into the forearm's two 6 mm bearings. The CAD's fork is coaxial; the USD's two closure joints are not.

| Side | Closure pins apart [mm] | Revolute125 / 127 off the bearing axis [mm] | Plate B stretch at 30 deg [mm] | Recorded closure gap p95, 125 / 127 [mm] | Elbow link range [deg] |
|---|---|---|---|---|---|
| LH | 1.46 | 3.49 / 4.74 | -0.37 | 0.42 / 0.27 | -0 to 67 |
| RH | 3.06 | 3.28 / 2.33 | +0.78 | 0.76 / 0.51 | -2 to 50 |

Fix in the plant: both closures' anchors on the forearm bearings' axis (the real elbows should not bind).

## Bearings (`tools/bearing_check.py`; 608: C0 1.37 kN, C 3.45 kN)

| Joint | Bearing | Count in the CAD | Peak radial [N] | 95th pct [N] | Peak axial [N] | Per bearing / C0 | Verdict |
|---|---|---|---|---|---|---|---|
| LH_Revolute123 | 6mm | 2 | 101 (jumping_jacks) | 71 | 55 | 0.05 | ok |
| LH_Revolute44 | 6mm | 1 | 118 (jumping_jacks) | 86 | 54 | 0.11 | ok |
| LL_Revolute119 | 608 | 1 | 2108 (lunge) | 575 | 388 | 1.54 | over |
| LL_Revolute28 | 608 | 1 | 38 (lunge) | 3 | 9 | 0.03 | ok |
| LL_Revolute29 | 608 | 1 | 2103 (lunge) | 572 | 379 | 1.54 | over |
| LL_Revolute33 | 608 | 1 | 176 (lunge) | 15 | 44 | 0.13 | ok |
| LL_Revolute37 | 608 | 1 | 59 (lunge) | 7 | 18 | 0.04 | ok |
| LL_Revolute47 | 608 | 1 | 82 (lunge) | 7 | 18 | 0.06 | ok |
| LL_Revolute49 | 608 | 1 | 21 (lunge) | 2 | 5 | 0.02 | ok |
| LL_Revolute88 | 608 | 1 | 2440 (lunge) | 610 | 1001 | 1.78 | over |
| RH_Revolute123 | 6mm | 2 | 105 (cheer) | 61 | 65 | 0.05 | ok |
| RH_Revolute44 | 6mm | 1 | 105 (cheer) | 81 | 64 | 0.10 | ok |
| RL_Revolute119 | 608 | 1 | 1292 (walker) | 557 | 256 | 0.94 | tight |
| RL_Revolute28 | 608 | 1 | 30 (walker) | 3 | 9 | 0.02 | ok |
| RL_Revolute29 | 608 | 1 | 1289 (walker) | 556 | 257 | 0.94 | tight |
| RL_Revolute33 | 608 | 1 | 139 (walker) | 17 | 59 | 0.10 | ok |
| RL_Revolute37 | 608 | 1 | 40 (walker) | 7 | 24 | 0.03 | ok |
| RL_Revolute47 | 608 | 1 | 62 (walker) | 7 | 24 | 0.05 | ok |
| RL_Revolute49 | 608 | 1 | 16 (walker) | 2 | 6 | 0.01 | ok |
| RL_Revolute88 | 608 | 1 | 1626 (walker) | 600 | 292 | 1.19 | over |

Loop joints of the linkages carry no measured force and are not listed. Revolute29 and 119 are the knee four-bar's pivots, Revolute88 the foot's: two 608s per pivot (or a 6001 / 6201) keep their peaks under the static rating.
