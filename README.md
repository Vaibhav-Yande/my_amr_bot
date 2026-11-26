# Autonomous Mobile Robot (AMR) - ROS 2 Jazzy & Gazebo Harmonic

A differential-drive Autonomous Mobile Robot (AMR) simulation built in ROS 2 Jazzy Jalisco and Gazebo Harmonic on Ubuntu 24.04. Features custom URDF/Xacro modeling, 2D GPU LiDAR, SLAM mapping (slam_toolbox), and multi-room autonomous navigation (Nav2) inside a 5-room house environment.

## Demo Video
## Demo Video
[Watch the full ROS 2 Jazzy AMR & Nav2 Demo Video on LinkedIn](PASTE_YOUR_LINKEDIN_POST_URL_HERE)

## Quick Start
1. Launch Gazebo simulation:
   ros2 launch my_amr_bot sim.launch.py

2. Launch Nav2 with the saved house map (Terminal 2):
   ros2 launch nav2_bringup bringup_launch.py use_sim_time:=True map:=$HOME/amr_ws/src/my_amr_bot/maps/house_map.yaml params_file:=$HOME/amr_ws/src/my_amr_bot/config/nav2_params.yaml

3. Launch RViz2 (Terminal 3):
   ros2 launch nav2_bringup rviz_launch.py use_sim_time:=True
