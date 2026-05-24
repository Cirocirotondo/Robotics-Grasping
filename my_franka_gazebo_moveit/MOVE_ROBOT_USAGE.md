# Move Robot Node - User Guide

## Overview

The `move_robot` node is a ROS2 node that allows you to plan and execute trajectories using MoveIt to move the Franka robot end-effector by specified offsets, and then return to the original position.

## Features

- **Automatic Pose Tracking**: Gets the current end-effector pose using TF
- **Relative Motion**: Moves the end-effector by specified offsets (x, y, z)
- **Trajectory Planning**: Uses MoveIt to plan collision-free paths
- **Trajectory Storage**: Stores planned trajectories for later replay without replanning
- **Automatic Execution**: Plans, stores, and executes trajectories seamlessly

## Prerequisites

1. **Launch the Gazebo+MoveIt setup**:
   ```bash
   cd /ros2_ws
   source install/setup.bash
   ros2 launch my_franka_gazebo_moveit gazebo_moveit.launch.py
   ```

   This will open:
   - Gazebo with the Franka robot
   - RViz with MoveIt interface
   - MoveIt services
   - Robot controllers

2. **Wait for everything to be ready** (about 5-10 seconds after launch)

## Running the Node

In a new terminal, run the move_robot node:

```bash
cd /ros2_ws
source install/setup.bash
ros2 run my_franka_gazebo_moveit move_robot
```

### What the Node Does

1. **Waits for TF to be available** (2 seconds)
2. **Gets current pose** of the end-effector using TF transforms
3. **Computes IK** for current pose
4. **Computes target pose** by adding offsets:
   - X offset: +2.5 cm (0.025 m)
   - Y offset: +1 cm (0.01 m)
   - Z offset: +1 cm (0.01 m)
5. **Computes IK** for target pose
6. **Plans trajectory** from current to target
7. **Plans trajectory** from target back to current
8. **Stores both trajectories** in memory
9. **Waits 3 seconds** for user verification
10. **Executes forward trajectory** (move to offset position)
11. **Waits 2 seconds** between trajectories
12. **Executes backward trajectory** (return to start)

## Output

The node will log information at each step:

```
[INFO] [move_robot_node]: MoveRobotNode initialized
[INFO] [move_robot_node]: Planning trajectories...
[INFO] [move_robot_node]: Current EE pose: x=0.3065, y=-0.0000, z=0.4864
[INFO] [move_robot_node]: Target EE pose: x=0.3315, y=0.0100, z=0.4964
[INFO] [move_robot_node]: Computing IK for current pose...
[INFO] [move_robot_node]: Computing IK for target pose...
[INFO] [move_robot_node]: Planning trajectory to target...
[INFO] [move_robot_node]: Trajectory planned successfully
[INFO] [move_robot_node]: Planning trajectory back to start...
[INFO] [move_robot_node]: Trajectory planned and stored successfully
[INFO] [move_robot_node]: Trajectories planned. Starting execution in 3 seconds...
[INFO] [move_robot_node]: Executing stored trajectories...
[INFO] [move_robot_node]: Executing forward trajectory...
[INFO] [move_robot_node]: Trajectory executed successfully
[INFO] [move_robot_node]: Executing backward trajectory...
[INFO] [move_robot_node]: Trajectory executed successfully
[INFO] [move_robot_node]: Done!
```

## Viewing in RViz

While the node is running, you can see in RViz:
- **Planned trajectories** as paths (before execution)
- **Robot moving** in the simulation as trajectories are executed
- **Planning scene** with collision objects
- **Goal position** markers

## Customizing Offsets

To use different offsets, modify the call in the `main()` function in `/ros2_ws/src/my_franka_gazebo_moveit/my_franka_gazebo_moveit/move_robot.py`:

```python
# Default: x=0.025m (2.5cm), y=0.01m (1cm), z=0.01m (1cm)
node.plan_and_store_trajectories(offset_x=0.025, offset_y=0.01, offset_z=0.01)

# Example: move 5cm in x only
node.plan_and_store_trajectories(offset_x=0.05, offset_y=0.0, offset_z=0.0)

# Example: move 2cm in x, y, z
node.plan_and_store_trajectories(offset_x=0.02, offset_y=0.02, offset_z=0.02)
```

Then rebuild:
```bash
cd /ros2_ws
colcon build --packages-select my_franka_gazebo_moveit
```

## Troubleshooting

### IK Computation Fails
- **Issue**: "Failed to compute IK for target pose"
- **Solution**: The target pose might be outside the robot's reach. Try smaller offsets or ensure the current pose is valid.

### Planning Fails
- **Issue**: "Planning failed with error code"
- **Solution**: Check that the target position is collision-free and reachable. Try simpler trajectories.

### No MoveIt Services
- **Issue**: "Planning service not available" or "IK service not available"
- **Solution**: Ensure the Gazebo+MoveIt launch is running and fully initialized before starting the node.

### TF Not Available
- **Issue**: "Failed to get EE pose"
- **Solution**: Wait longer after launching (TF might need 5-10 seconds to initialize) or restart the launch.

## Node Architecture

```
move_robot (ROS2 Node)
├── TF Listener (gets current EE pose)
├── IK Service Client (computes inverse kinematics)
├── Planning Service Client (plans trajectories)
├── Trajectory Storage (stores forward and backward paths)
└── Controller Action Client (executes trajectories)
```

## Key Services Used

1. **`/compute_ik`** - Computes inverse kinematics for end-effector poses
2. **`/move_group/plan_kinematic_path`** - Plans collision-free trajectories
3. **`/fr3_arm_controller/follow_joint_trajectory`** - Executes trajectories

## Files

- **Main node**: `/ros2_ws/src/my_franka_gazebo_moveit/my_franka_gazebo_moveit/move_robot.py`
- **Package config**: `/ros2_ws/src/my_franka_gazebo_moveit/package.xml`
- **Setup file**: `/ros2_ws/src/my_franka_gazebo_moveit/setup.py`

## Next Steps

You can extend this node to:
- Add ROS services to plan arbitrary poses
- Store multiple trajectories with custom names
- Replay trajectories from command line arguments
- Add safety constraints and collision checking
- Integrate with object detection for autonomous pick-and-place
