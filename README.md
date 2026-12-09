# Lab 3: autonomous pick-and-place with an action server and kinematics (ROS 2)

An action server, `/pick_and_place`, takes a pick pose and a drop pose and drives the arm through the whole cycle on
its own — move to the object, grip, move it, release — using our own forward and inverse kinematics. Commands go out
on `/arm_controller/joint_trajectory`, the same topic as in Lab 2, so the Gazebo simulation and the serial hardware
bridge work unchanged.

Tested on **Ubuntu 22.04 + ROS 2 Humble (Gazebo Fortress)**; written to run unchanged on
**Ubuntu 24.04 + ROS 2 Jazzy (Gazebo Harmonic)**.

## Packages (`src/`)

| Package | What it is |
|---|---|
| `lab3_arm_interfaces` | `action/PickAndPlace.action` (goal: `pick_pose`, `drop_pose`; feedback: `distance`, `status`; result: `success`) |
| `lab3_pick_place` | `kinematics.py` (FK with DH matrices, analytical IK) and `pick_and_place_server.py` |
| `lab3_arm_description` | URDF (`urdf/lab3_arm.urdf.xacro`), meshes, RViz2 view with joint sliders |
| `lab3_arm_bringup` | Gazebo world, ros2_control setup (`arm_controller`), launch files |
| `lab3_arm_control` | From Lab 2: `hardware_bridge` (serial), `trajectory_publisher`, `slider_gui` |

Arm dimensions (assignment Section 1): base 71, L1 100, L2 128, L3 70, end effector 110 mm.
The DH parameters and the IK derivation are in **[docs/kinematics.md](docs/kinematics.md)**.

## Install, build
Replace `humble` with `jazzy` on Ubuntu 24.04.
```bash
sudo apt install ros-humble-ros-gz ros-humble-gz-ros2-control ros-humble-ros2-controllers ros-humble-xacro \
  ros-humble-robot-state-publisher ros-humble-joint-state-publisher-gui ros-humble-rviz2 \
  python3-numpy python3-serial python3-tk
cd lab3_ws                      # this folder (the ROS 2 workspace)
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Run

Terminal 1: Gazebo + RViz2 + action server + hardware bridge (dry run without `port:=`):
```bash
ros2 launch lab3_arm_bringup pick_and_place.launch.py            # add port:=/dev/ttyUSB0 for the real servos
```

Terminal 2: send a goal (positions in metres, in the `base_link` frame; orientation is not used):
```bash
ros2 action send_goal /pick_and_place lab3_arm_interfaces/action/PickAndPlace \
  "{pick_pose: {position: {x: 0.1, y: 0.0, z: 0.2},
                orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}},
    drop_pose: {position: {x: 0.2, y: 0.1, z: 0.05},
                orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}" \
  --feedback
```

What you should see (measured on this goal):

| status | phase | distance feedback |
|---|---|---|
| 0 | moving to object | 296 mm → 2 mm |
| 1 | gripping | 0 |
| 2 | moving the object | 206 mm → 4 mm |
| 3 | dropping | 0 |

then `Result: success: true`, and the fingertip (TF `base_link → ee_tip`) at (0.200, 0.100, 0.050).

## How the server works

1. **Check** both poses with IK first. If either is out of reach the goal is aborted with `success: false` and the
   arm does not move.
2. **Status 0:** publish the pick joint angles (gripper open) to `/arm_controller/joint_trajectory`; every 0.1 s
   compute the fingertip with FK on `/joint_states` and publish the distance to the pick pose; continue when it is
   within `tolerance_mm` (5 mm).
3. **Status 1:** close the gripper; wait until `gripper_joint` reports closed.
4. **Status 2:** publish the drop joint angles; feedback and arrival as in status 0.
5. **Status 3:** open the gripper; wait until open. Then `success: true`.

A cancel stops the arm where it is and ends the goal as canceled; a phase that takes longer than its move time +
`timeout` (10 s) aborts. Only one goal runs at a time.

Parameters (`--ros-args -p name:=value`): `move_time` (2.0 s), `gripper_time` (1.0 s), `gripper_open` (0.015 m),
`gripper_closed` (0.0 m), `tolerance_mm` (5.0), `timeout` (10.0 s), `feedback_rate` (10 Hz).

**IK choice:** the arm has 4 joints for a 3-D position, so the gripper pitch is free. The solver keeps the gripper
pointing straight down whenever the target allows it, and tilts it as little as needed otherwise.

## Tests
```bash
colcon test --packages-select lab3_pick_place lab3_arm_control && colcon test-result --verbose
```
FK (DH product vs. closed-form geometry), IK(FK(q)) = q, unreachable targets, link lengths = URDF, servo mapping.

## Hardware bridge

Unchanged from Lab 2: one ASCII line per command over USB serial (115200 baud),
`J,<joint1>,<joint2>,<joint3>,<joint4>,<gripper>\n` in whole servo degrees 0..180 (`servo = 90 + degrees(q)`).
Each pick-and-place sends four frames (move, grip, move, release).

## Status (assignment checklist)

- [x] `PickAndPlace.action` with the goal / result / feedback fields of the assignment
- [x] `pick_and_place_server.py` builds and runs
- [x] FK implemented (DH matrices $T_{01}T_{12}T_{23}T_{34}T_{4E}$)
- [x] IK implemented (analytical, geometric decomposition)
- [x] State machine cycles 0 → 1 → 2 → 3
- [x] Feedback at each phase with status and distance in mm
- [x] `success = true` when the sequence completes
- [x] CLI goal → arm moves in Gazebo (serial bridge tested in dry run) — Demo video: [`Lab2&3.mp4`](Lab2%263.mp4)
- [x] (Bonus) DH parameters and IK derivation: [docs/kinematics.md](docs/kinematics.md)
- [ ] (Bonus) MoveIt 2
