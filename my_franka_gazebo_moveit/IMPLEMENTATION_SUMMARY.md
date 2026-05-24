# Move Robot Node - Implementation Summary

## What Was Created

I've created a complete ROS2 node that plans and executes MoveIt trajectories for the Franka robot.

## Package Structure

```
my_franka_gazebo_moveit/
├── my_franka_gazebo_moveit/
│   ├── __init__.py
│   └── move_robot.py          ← New: Main node implementation
├── launch/
│   └── gazebo_moveit.launch.py (Integrated Gazebo + MoveIt launcher)
├── package.xml                 (Updated with dependencies)
├── setup.py                    (Updated with executable entry)
├── setup.cfg
├── MOVE_ROBOT_USAGE.md         ← New: Detailed usage guide
└── QUICKSTART.sh               ← New: Quick start script
```

## Node Features

The `move_robot` node provides:

1. **Automatic Initialization**
   - Waits for TF to be available
   - Connects to MoveIt services
   - Ready within 2-3 seconds

2. **Pose Tracking**
   - Gets current end-effector pose from TF
   - Displays pose information
   - Handles transformation between frames

3. **Inverse Kinematics**
   - Computes IK for current pose
   - Computes IK for target pose (with offsets)
   - 10 attempts per IK request for robustness

4. **Trajectory Planning**
   - Plans collision-free forward trajectory (current → target)
   - Plans collision-free backward trajectory (target → current)
   - Uses OMPL RRTConnect planner
   - 10 attempts per plan

5. **Trajectory Storage**
   - Stores forward trajectory in memory
   - Stores backward trajectory in memory
   - Can be replayed without replanning

6. **Automatic Execution**
   - Executes forward trajectory
   - Waits 2 seconds between trajectories
   - Executes backward trajectory
   - Reports success/failure

## How to Use

### Step 1: Launch Gazebo + MoveIt
```bash
cd /ros2_ws
source install/setup.bash
ros2 launch my_franka_gazebo_moveit gazebo_moveit.launch.py
```

Wait 5-10 seconds for everything to initialize. You should see:
- Gazebo window opening with the Franka robot
- RViz window with MoveIt interface
- Console output showing "You can start planning now!"

### Step 2: Run the Move Robot Node (New Terminal)
```bash
cd /ros2_ws
source install/setup.bash
ros2 run my_franka_gazebo_moveit move_robot
```

### What Happens

The node will automatically:
1. Get current end-effector position (e.g., x=0.3065, y=0.0, z=0.4864)
2. Calculate target position with offsets:
   - X: +2.5 cm (0.025 m)
   - Y: +1.0 cm (0.010 m)
   - Z: +1.0 cm (0.010 m)
3. Compute inverse kinematics for both positions
4. Plan trajectories for both paths
5. Execute forward trajectory (3 seconds delay for verification)
6. Wait 2 seconds
7. Execute backward trajectory
8. Finish with "Done!"

## Expected Output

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
[INFO] [move_robot_node]: Executing forward trajectory...
[INFO] [move_robot_node]: Trajectory executed successfully
[INFO] [move_robot_node]: Executing backward trajectory...
[INFO] [move_robot_node]: Trajectory executed successfully
[INFO] [move_robot_node]: Done!
```

## Key Components in the Code

### 1. TF Listener
```python
self.tf_buffer = Buffer()
self.tf_listener = TransformListener(self.tf_buffer, self)
```
Gets the current end-effector position from ROS Transform Framework.

### 2. IK Computation
```python
def compute_ik(self, pose):
    # Calls MoveIt's IK service to get joint positions for a given end-effector pose
    # Returns 7 joint angles for the Franka arm
```

### 3. Trajectory Planning
```python
def plan_trajectory(self, start_joints, goal_joints):
    # Calls MoveIt's planning service
    # Uses OMPL RRTConnect planner
    # Returns a full trajectory with all intermediate points
```

### 4. Trajectory Execution
```python
def execute_trajectory(self, trajectory):
    # Sends trajectory to the robot controller
    # Waits for execution to complete
    # Returns success/failure status
```

### 5. Main Workflow
```python
def main():
    # 1. Create node
    # 2. Wait for TF
    # 3. Plan and store trajectories
    # 4. Execute trajectories
```

## Customization

### Change Offsets

Edit `/ros2_ws/src/my_franka_gazebo_moveit/my_franka_gazebo_moveit/move_robot.py`:

```python
# Find this line in main():
node.plan_and_store_trajectories(offset_x=0.025, offset_y=0.01, offset_z=0.01)

# Change the values:
# Example 1: Move 5cm only in X direction
node.plan_and_store_trajectories(offset_x=0.05, offset_y=0.0, offset_z=0.0)

# Example 2: Move 2cm in all directions
node.plan_and_store_trajectories(offset_x=0.02, offset_y=0.02, offset_z=0.02)

# Example 3: Move backward (negative offsets)
node.plan_and_store_trajectories(offset_x=-0.025, offset_y=-0.01, offset_z=-0.01)
```

Then rebuild:
```bash
cd /ros2_ws
colcon build --packages-select my_franka_gazebo_moveit
```

### Extend with ROS Services

You can add ROS services to make the node more flexible:

```python
# Add to MoveRobotNode __init__:
self.plan_service = self.create_service(
    YourServiceType,
    'plan_trajectory',
    self.plan_trajectory_callback
)
```

## Troubleshooting

| Issue | Solution |
|-------|----------|
| "Planning service not available" | Wait longer after launching or check if MoveIt is running |
| "Failed to compute IK" | Target pose is out of reach; try smaller offsets |
| "Trajectory executed but robot didn't move" | Check if controllers are loaded (see ROS2 control output) |
| "TF not available" | Wait 5-10 seconds after launch |
| "No error but nothing happens" | Check RViz to see if trajectory was planned |

## Architecture

```
User Terminal
    ↓
move_robot (ROS2 Node)
    ├→ TF Listener ← [Transform Broadcaster]
    ├→ IK Service Client ← [MoveIt /compute_ik]
    ├→ Planning Client ← [MoveIt /move_group/plan_kinematic_path]
    └→ Controller Client ← [fr3_arm_controller/follow_joint_trajectory]
         ↓
    Robot (in Gazebo)
```

## Services Used

1. **`/compute_ik`** - Computes inverse kinematics
2. **`/move_group/plan_kinematic_path`** - Plans trajectories
3. **`/fr3_arm_controller/follow_joint_trajectory`** - Executes trajectories

## Next Steps

You can enhance this node:

1. **Add ROS Services**
   - Service to plan to arbitrary poses
   - Service to execute arbitrary trajectories

2. **Add Parameters**
   - Use ROS parameters for offsets
   - Make planner configurable

3. **Add Feedback**
   - Publish trajectory execution feedback
   - Publish real-time end-effector position

4. **Multi-trajectory Support**
   - Store named trajectories
   - Execute sequences of trajectories

5. **Safety Features**
   - Add joint limit checking
   - Add collision detection
   - Emergency stop handling

## Files Modified

- Created: `/ros2_ws/src/my_franka_gazebo_moveit/my_franka_gazebo_moveit/move_robot.py` (Main node)
- Updated: `/ros2_ws/src/my_franka_gazebo_moveit/package.xml` (Added dependencies)
- Updated: `/ros2_ws/src/my_franka_gazebo_moveit/setup.py` (Added executable)
- Created: `/ros2_ws/src/my_franka_gazebo_moveit/MOVE_ROBOT_USAGE.md` (Usage guide)
- Created: `/ros2_ws/src/my_franka_gazebo_moveit/QUICKSTART.sh` (Quick start)

## Testing Checklist

- [ ] Launch Gazebo+MoveIt successfully
- [ ] See "You can start planning now!" message
- [ ] Run move_robot node
- [ ] See "Computing IK..." messages
- [ ] See "Planning trajectory..." messages
- [ ] See "Trajectories planned and stored successfully"
- [ ] Watch robot move in Gazebo
- [ ] See final "Done!" message
- [ ] No errors in console

Enjoy moving the robot!
