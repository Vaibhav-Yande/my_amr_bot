# Autonomous Mobile Robot (AMR) -- SLAM Mapping & Nav2 Navigation (ROS 2 Jazzy)

End-to-end simulation and autonomous navigation stack for a differential-drive Autonomous Mobile Robot (AMR) operating in a 5-room indoor Gazebo Harmonic house environment using **ROS 2 Jazzy**, **SLAM Toolbox**, and **Nav2**.

---

## Demo Videos
* **Part 1 -- Autonomous Frontier Exploration (SLAM Auto-Mapping):** *[(Add your LinkedIn Video 1 link here)](https://lnkd.in/p/daRsxRhR)*
* **Part 2 -- Multi-Room Path Planning & Dynamic Obstacle Avoidance:** *(Add your LinkedIn Video 2 link here)*

---

## Key Features
1. **Autonomous Frontier-Based Exploration (`scripts/auto_explore.py`)**
   * Custom Python ROS 2 node using `OccupancyGrid` z frontier detection, wall-clearance filtering, and automatic stall recovery (`40 s` progress timeout) to explore unknown rooms without manual teleoperation.
2. **Anti-Drift 2D LiDAR SLAM (`config/slam_params.yaml`)**
   * Tuned `slam_toolbox` (asynchronous online mode) with high-frequency map updates (`0.3 s`) and tight scan-matching thresholds (`0.08 m` / `0.08 rad`) to generate a clean `336 x 296` (`0.05 m/pix`) occupancy grid (`maps/house_map.pgm`).
3. **Autonomous Navigation & Dynamic Obstacle Avoidance (`config/nav2_params.yaml`)**
   * Full Nav2 stack with AMCL localization, global path planning, and real-time local costmap replanning around newly spawned obstacles at zero-slip cruising speed (`0.32 m/s`).

---

## Repository Structure
```text
mq_amr_bot/
├── config/
│   ├── nav2_params.yaml      # Nav2 controller, planner, costmap, and AMCL parameters
│   └── slam_params.yaml      # Anti-drift slam_toolbox configuration
├── launch/
│   └── sim.launch.py         # Gazebo Harmonic simulation & robot state publisher launch
├── maps/
│   ├── house_map.pgm         # Saved 336x296 occupancy grid floorplan
⸂   └── house_map.yaml        # Map resolution & origin metadata
├── scripts/
│   └── auto_explore.py       # Autonomous frontier exploration node
├── urdf/                     # Differential-drive AMR description & sensors
└── worlds/                   # 5-room Gazebo indoor house environment
```

---

## Quick Start

### 1. Build the Workspace
```bash
cd ~/amr_ws
colcon build --packages-select my_amr_bot
source install/setup.bash
```

### 2. Run Autonomous SLAM Mapping
```bash
# Terminal 1: Launch Gazebo simulation
ros2 launch my_amr_bot sim.launch.py

# Terminal 2: Launch SLAM Toolbox
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true slam_params_file:=$HOME/amr_ws/src/my_amr_bot/config/slam_params.yaml

# Terminal 3: Launch Nav2 planner
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=True params_file:=$HOME/amr_ws/src/my_amr_bot/config/nav2_params.yaml

# Terminal 4: Launch RViz2 & Frontier Explorer
ros2 launch nav2_bringup rviz_launch.py use_sim_time:=True &
python3 ~/amr_ws/src/my_amr_bot/scripts/auto_explore.py --ros-args -p use_sim_time=true
```

### 3. Run Saved-Map Navigation & Collision Avoidance
```bash
# Terminal 1: Launch Gazebo simulation
ros2 launch my_amr_bot sim.launch.py

# Terminal 2: Launch Nav2 + AMCL with saved map
ros2 launch nav2_bringup bringup_launch.py use_sim_time:=True map:=$HOME/amr_ws/src/my_amr_bot/maps/house_map.yaml params_file:=$HOME/amr_ws/src/my_amr_bot/config/nav2_params.yaml

# Terminal 3: Launch RViz2
ros2 launch nav2_bringup rviz_launch.py use_sim_time:=True
```
