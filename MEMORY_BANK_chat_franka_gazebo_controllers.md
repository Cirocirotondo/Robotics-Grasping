# Memory Bank - Chat History (Franka ROS2 / Gazebo / Controllers)

## Context

- Workspace: `/home/simone/franka_ros2`
- Goal evolution:
  - start Gazebo simulation for Franka FR3
  - command basic robot motion from terminal
  - understand controller_manager / MoveIt roles
  - explore EE-target control path without relying on custom broken packages

## Initial constraints and exploration

- User asked to ignore:
  - `franka_gazebo_moveit_integration`
  - `my_franka_gazebo_moveit`
- A new package was introduced by user:
  - `controllo_con_cubetto`
- Main launch under discussion:
  - `controllo_con_cubetto/launch/fr3_gazebo_with_controller.launch.py`

## What was discovered

- `my_own_controller.py` publishes to:
  - `/forward_position_controller/commands` (`std_msgs/msg/Float64MultiArray`)
- But `forward_position_controller` was not actually available/declared in loaded controller config.
- `ros2 control list_controllers` initially showed only:
  - `joint_state_broadcaster ... active`
- `ros2 control list_controller_types` showed availability of:
  - `joint_trajectory_controller/JointTrajectoryController`
  - many `franka_example_controllers/*` demo controllers

## Fixes applied (working joint motion path)

### 1) Launch change to use a valid controller

- File changed:
  - `controllo_con_cubetto/launch/fr3_gazebo_with_controller.launch.py`
- Change:
  - spawner target changed from `forward_position_controller` to `joint_trajectory_controller`

### 2) Add `joint_trajectory_controller` config

- File changed:
  - `franka_gazebo_bringup/config/franka_gazebo_controllers.yaml`
- Added:
  - controller type under `controller_manager`:
    - `joint_trajectory_controller: joint_trajectory_controller/JointTrajectoryController`
  - parameters block:
    - joints: `fr3_joint1 ... fr3_joint7`
    - `command_interfaces: [position]`
    - `state_interfaces: [position, velocity]`

- Outcome:
  - user confirmed this path works ("yes! now everything works")

## Additional understanding captured in chat

- `controller_manager`:
  - runtime that loads/activates controller plugins
  - not implemented in this repo; provided by ROS2 control packages
- `spawner`:
  - CLI/node that asks `controller_manager` to load/configure/activate controllers
- `my_own_controller.py`:
  - not creating controllers
  - only publishing commands to an already active controller topic

## MoveIt clarifications from chat

- MoveIt outputs planned trajectories mostly in joint space:
  - `trajectory_msgs/msg/JointTrajectory` (often inside `moveit_msgs/msg/RobotTrajectory`)
- Execution path is typically via action server:
  - `/joint_trajectory_controller/follow_joint_trajectory`
  - action type `control_msgs/action/FollowJointTrajectory`
- MoveIt does not primarily "publish command trajectory on a topic"; it usually sends action goals.

## EE IK demo-controller work done

Target controller:
- `joint_impedance_with_ik_example_controller`

### API extension implemented

Files changed:
- `franka_example_controllers/include/franka_example_controllers/fr3/joint_impedance_with_ik_example_controller.hpp`
- `franka_example_controllers/src/fr3/joint_impedance_with_ik_example_controller.cpp`

Changes introduced:
- Added subscription API:
  - `~/target_pose` (`geometry_msgs/msg/PoseStamped`)
- Added internal storage/mutex for external EE target pose
- Update logic now:
  - if external target was received, use it for IK request
  - otherwise fallback to original internal demo trajectory

### Build fix applied

- Compile error on ROS2 Humble:
  - `LifecycleNode` had no `get_fully_qualified_name()`
- Fixed by replacing log call with `get_node()->get_name()`

## IK controller activation status and blocker

Attempts to spawn:
- `ros2 run controller_manager spawner joint_impedance_with_ik_example_controller --controller-manager /controller_manager`

Observed:
- controller loads, then fails in configure

Likely reason discussed:
- `on_configure()` requires services:
  - `compute_ik` (from MoveIt `move_group`)
  - `service_server/set_full_collision_behavior`
- In Gazebo-only setups one or both can be missing, causing configure failure.

## Further config changes done for IK path

### 3) Added IK controller to Gazebo controller YAML

- File changed:
  - `franka_gazebo_bringup/config/franka_gazebo_controllers.yaml`
- Added:
  - type entry under `controller_manager`:
    - `joint_impedance_with_ik_example_controller: franka_example_controllers/JointImpedanceWithIKExampleController`
  - gains block (`k_gains`, `d_gains`)

### 4) Enabled effort interfaces in Gazebo robot description mapping

- File changed:
  - `controllo_con_cubetto/launch/fr3_gazebo_with_controller.launch.py`
- Added xacro mapping:
  - `"gazebo_effort": "true"`

Reason:
- `joint_impedance_with_ik_example_controller` writes effort commands, so effort interfaces must exist.

## Current known-good and known-open items

Known-good:
- Gazebo + RViz launch works
- `joint_trajectory_controller` path works for terminal joint commands

Open:
- `joint_impedance_with_ik_example_controller` still failing configure in current runtime due to missing required services unless full dependencies (`move_group`, possibly franka service server) are available.
- Potential next improvement (not yet applied):
  - make collision service optional in controller `on_configure()` for pure simulation mode

## Command snippets frequently used in this chat

```bash
ros2 control list_controllers
ros2 control list_controller_types
ros2 run controller_manager spawner joint_trajectory_controller --controller-manager /controller_manager
ros2 action send_goal /joint_trajectory_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory "<goal>"
ros2 run controller_manager spawner joint_impedance_with_ik_example_controller --controller-manager /controller_manager
```

