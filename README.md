open the project folder in docker (use VSCode extension if you want to make it easy)

# BUILD:
```colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release```

```source install/setup.bash```

# PACKAGES
- RVIZ + Moveit: franka_fr3_moveit_config
- RVIZ + Gazebo: franka_gazebo_bringup
- RVIZ + Gazebo + Moveit: my_franka_gazebo_moveit

# How to use my_franka_gazebo_moveit
1. Build and Source:
```bash
cd /ros2_ws
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

2. Run the Launch:
```ros2 launch my_franka_gazebo_moveit gazebo_moveit.launch.py```

# How to use franka_gazebo_bringup
`ros2 launch franka_gazebo_bringup gazebo_franka_arm_example_controller.launch.py `


# How to use controllo_con_cubetto
```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch controllo_con_cubetto fr3_gazebo_with_controller.launch.py
```
This launch file launches, above other stuff, the controller 'joint_trajectory_controller', which allows to send desired trajectories to the joints.
Now, if you want to move the joints, you can send commands like this:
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

Now, if you want you can start moveit using the simple launcher from the package franka_fr3_moveit_config:
```ros2 launch franka_fr3_moveit_config move_group.launch.py   use_fake_hardware:=true   robot_ip:=dont-care   load_gripper:=false```

You will see that this will create a service (ros2 service list) named \compute_ik



# To launch everything together (Gazebo + Moveit): 
Use controllo_con_cubetto/launch/fr3_gazebo_with_controller_moveit.launch.py:

```ros2 launch controllo_con_cubetto fr3_gazebo_with_controller_moveit.launch.py```

oppure, se vuoi il gripper:
```ros2 launch controllo_con_cubetto fr3_gazebo_with_controller_moveit.launch.py load_gripper:=true```


# NOTA:
moveitpy è disponibile solo per ROS2 jazzy, almeno nella versione binaria.
Noi però dobbiamo usare ROS2 humble, dal momento che è quello per cui è stato dato il supporto per il braccio franka.
Dunque, se si vuole usare moveit bisogna usare il pacchetto fornito dalla community, ossia pymoveit2:

Per vedere quali pacchetti puoi installare con apt: `apt-cache search ros-humble | grep -i moveit | grep -i py`
Installa pymoveit2: `sudo apt install ros-humble-pymoveit2`

Nota che non potrai utilizzare le sintassi standard viste in moveit: ad esempio, `from moveit.planning import MoveItPy` diventerà `from pymoveit2 import MoveIt2`




-----------
I'm trying to launch also a controller to take the current position and then move the robot by giving the desired EE position and then inverse the kinematics.

However, there are two main problems:
1. I can't make python executables! No clue why... this is why I have also created the same, but in cpp.
2. probably, there is still something missing in how i set up moveit. Most of the stuff works, but:
  1. i cannot send the command via rviz
  2. if I launch the script (ros2 run controllo_con_cubetto_cpp moveit_cartesian_step -- --dx 0.05 --dy 0.0 --dz 0.0), I get the following error:
  ```bash
[ERROR] [1777654906.358468584] [moveit_cartesian_step]: Could not find parameter robot_description_semantic and did not receive robot_description_semantic via std_msgs::msg::String subscription within 10.000000 seconds.
Error:   Could not parse the SRDF XML File. Error=XML_ERROR_EMPTY_DOCUMENT ErrorID=13 (0xd) Line number=0
         at line 732 in ./src/model.cpp
[ERROR] [1777654906.392571819] [moveit_rdf_loader.rdf_loader]: Unable to parse SRDF
[FATAL] [1777654906.393127265] [move_group_interface]: Unable to construct robot model. Please make sure all needed information is on the parameter server.
terminate called after throwing an instance of 'std::runtime_error'
  what():  Unable to construct robot model. Please make sure all needed information is on the parameter server.
[ros2run]: Aborted
user@simone-Predator-PHN16-72:/ros2
  ```




## Checklist moveit

Ti lascio una checklist rapida e concreta per vedere se movit è up and running.

### 1) Nodi principali attivi
ros2 node list | grep -E "move_group|controller_manager|robot_state_publisher|rviz"
Attesi:

/move_group
/controller_manager
/robot_state_publisher
/rviz2... (se RViz avviato)

### 2) Controller ROS2 attivi
ros2 control list_controllers
Attesi almeno:

joint_state_broadcaster ... active
joint_trajectory_controller ... active

### 3) MoveIt services disponibili
ros2 service list | grep -E "compute_ik|plan_kinematic_path|execute_trajectory|get_planning_scene"
Attesi:

/compute_ik
/plan_kinematic_path
/execute_trajectory
/get_planning_scene
### 4) Action server di esecuzione
ros2 action list | grep follow_joint_trajectory
Atteso:

/joint_trajectory_controller/follow_joint_trajectory
### 5) Topic stato giunti
ros2 topic hz /joint_states
ros2 topic echo -n 1 /joint_states
Atteso:

frequenza > 0
messaggio valido con name/position
### 6) Test funzionale end-to-end (il più importante)
In RViz (MotionPlanning):

scegli gruppo fr3_arm
imposta un target semplice
Plan poi Execute
Se questo funziona, la pipeline completa (Gazebo + controllers + MoveIt + execution) è OK ✅

