# lab3_arm_description

Robot description of the **Lab 3: autonomous pick-and-place (FK/IK)** arm, generated from the SOLIDWORKS assembly
`CAD/lab3_arm/lab3_arm.SLDASM`. Each link is a simple box/cylinder solid; meshes, joint origins and
inertials all come from the CAD, so the URDF and the CAD are the same robot.

| Dimension (assignment Section 1) | mm |
|---|---|
| Base height (working plane to joint1) | 71 |
| L1 (joint1 to joint2) | 100 |
| L2 (joint2 to joint3) | 128 |
| L3 (joint3 to joint4) | 70 |
| End effector (joint4 to fingertip, frame `ee_tip`) | 110 |

## Joints

Chain: `world -> base_link -> joint1 -> L1 -> joint2 -> L2 -> joint3 -> L3 -> joint4 -> end_effector -> fingers`

| Joint | Type | Parent -> child | Axis | Limits |
|---|---|---|---|---|
| joint1 | revolute | base_link -> L1 | z (base yaw) | -90 .. +90 deg |
| joint2 | revolute | L1 -> L2 | y (shoulder) | -90 .. +90 deg |
| joint3 | revolute | L2 -> L3 | y (elbow) | -90 .. +90 deg |
| joint4 | revolute | L3 -> end_effector | y (wrist) | -90 .. +90 deg |
| gripper_joint | prismatic | end_effector -> gripper_right | -y | 0 .. 0.015 m (each finger) |
| gripper_joint_mimic | prismatic (mimic) | end_effector -> gripper_left | +y | copies gripper_joint |

- **All joints 0 = the arm points straight up** (fingertip at z = 0.479 m). That is the middle of each
  servo's travel, so `servo_deg = 90 + degrees(q)` (clamp to 0..180) maps every arm joint directly.
- A **positive** joint2..joint4 angle tilts the arm **forward** (+x); a positive joint1 turns it counter-clockwise
  seen from above.
- `gripper_joint` is the opening of each finger in metres (0 = closed, 2 mm gap). Map 0..0.015 m to your gripper
  servo's closed..open angles in the hardware bridge.
- Masses/inertias are the plastic parts only (ABS, 1020 kg/m^3); add the servo masses if you weigh the real arm.

## View it in RViz2

```bash
cd ~/ros2_ws && colcon build --packages-select lab3_arm_description && source install/setup.bash
ros2 launch lab3_arm_description display.launch.py      # sliders for every joint, fixed frame base_link
```

Dependencies: `xacro robot_state_publisher joint_state_publisher_gui rviz2` (ROS 2 Humble or Jazzy).

## The CAD assembly (SOLIDWORKS 2025)

- `base` is fixed. Every revolute joint has exactly three mates: **concentric** (the child's joint cylinder on the
  parent's joint axis), **coincident** (front planes, so the arm stays in one plane) and an **angle limit** of
  +-90 deg. Each finger has two **coincident** mates (sits on the palm, centred), the fingers are kept mirrored by a
  **symmetric** mate, and a **distance limit** sets the 15 mm stroke.
- Checked: no interference, no mate errors, each joint reaches +-85 deg and is stopped before 120 deg, and a posed
  assembly (j1=30, j2=-40, j3=60, j4=-25 deg, gripper 8 mm) matches this URDF's forward kinematics to 0.000 mm.

![home](urdf_home.png) ![posed](urdf_posed.png)
