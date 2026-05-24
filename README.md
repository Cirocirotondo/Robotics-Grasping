# ROBOTICS GRASPING
## Prof. Salvatore D'Avella
## Cirelli Simone - Quinzii Sveva - Rossi Emanuele



# Installation:
- clone the package https://github.com/frankarobotics/franka_ros2/blob/humble
- launch the docker (I suggest using VScode. Alternatively, to open it in the classical mode, do `docker compose up -d` and then `docker exec -it franka_ros2_humble /bin/bash` )
- Inside the docker, install pymoveit2 `sudo apt install ros-humble-pymoveit2`
- Inside the /src folder add the package my_franka_gazebo_moveit


# Launch the project
- Open the project folder in docker (use VSCode extension if you want to make it easy)
- BUILD:
```colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release```


# Project 1
- Terminal 1:
```bash 
source install/setup.bash
ros2 launch controllo_con_cubetto fr3_gazebo_with_controller_moveit_camera.launch.py
```
- Terminal 2:
```bash 
source install/setup.bash
ros2 run controllo_con_cubetto blue_cube_visual_servo
```
(Nota: versione alternativa con controllo in velocità - non moveit: controllo_con_cubetto > blue_cube_velocity_servo)

## Project assignment:
"Implement a ROS2 jazzy node in python or in C++ that realizes a sequence of cartesian movements in the range +- 2.5 cm along 
the x, y, and, z axis of thee end-effector separately for the Franka 6DOF robot. Once planned the sequence, the node store the 
trajectories to be played again without planning. Generate N sequences, with N = 5, of trajectories (along the 3 axes) and play
the pool of trajectories randomly each time the node startups. You can 
test it in simulation with Gazebo."


## Video Demo:
 
[Click here to see the video](https://youtu.be/iOPpkNAAL6c)

# Project 2
- Terminal 1:
```bash 
source install/setup.bash
ros2 launch my_franka_gazebo_moveit fr3_gazebo_with_controller_moveit.launch.py load_gripper:=true
```
- Terminal 2:
```bash 
source install/setup.bash
ros2 run my_franka_gazebo_moveit move_robot_interactive
```
and then follow the instructions (send the commands plan/load/save/execute/quit)

## Project assignment:
"Implement a ROS jazzy node in python or in C++ that realizes a visual servoing control action according to the work in [1] – either 
Image-Based or Position-Based – for the Franka 6DOF robot. You can test it in simulation with Gazebo."


## Video Demo:
 
[Click here to see the video](https://youtu.be/-7eDEsnil2A)



# Further info:
- The launch file launches, above other stuff, the controller 'joint_trajectory_controller', which allows to send desired trajectories to the joints.
- If you want to just check that the joints move, you can send commands like this:
```bash
ros2 action send_goal /joint_trajectory_controller/follow_joint_trajectory \
control_msgs/action/FollowJointTrajectory \
"{
  trajectory: {
    joint_names: [fr3_joint1, fr3_joint2, fr3_joint3, fr3_joint4, fr3_joint5, fr3_joint6, fr3_joint7],
    points: [
      {positions: [0.0, -0.3, 0.0, -2.0, 0.0, 1.7, 0.7], time_from_start: {sec: 3}}
    ]
  }
}"
```

# NOTA:
moveitpy è disponibile solo per ROS2 jazzy, almeno nella versione binaria.
Noi però abbiamo dovuto usare ROS2 humble, dal momento che è quello per cui è stato fornito il supporto per il braccio franka.
Tuttavia, per usare Moveit con ROS2 Humble, bisogna usare il pacchetto fornito dalla community, ossia pymoveit2:

Per vedere quali pacchetti puoi installare con apt: `apt-cache search ros-humble | grep -i moveit | grep -i py`
Installa pymoveit2: `sudo apt install ros-humble-pymoveit2`

Nota che non potrai utilizzare le sintassi standard viste in moveit: ad esempio, `from moveit.planning import MoveItPy` diventerà `from pymoveit2 import MoveIt2`
