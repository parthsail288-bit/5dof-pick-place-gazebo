# 5-DOF Robotic Arm Pick-and-Place & Vision HUD

Autonomous 5-DOF robotic arm (`sw_robot_arm`) pick-and-place simulation in **Gazebo Sim** with **ROS 2 Jazzy**, `ros2_control`, and an **OpenCV AI Vision & Telemetry HUD** (`auto_pick_and_place.py`).

## Quick Start

1. **Build & Source:**
   ```bash
   cd ~/sw_arm_ws
   colcon build --symlink-install
   source install/setup.bash
   ```
2. **Launch Simulation:**
   ```bash
   ros2 launch sw_arm_moveit_config demo.launch.py
   ```
3. **Run Pick-and-Place & Vision HUD:**
   ```bash
   python3 ~/sw_arm_ws/auto_pick_and_place.py
   ```
