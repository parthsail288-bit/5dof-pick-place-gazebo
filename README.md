# 5-DOF Robotic Arm Autonomous Pick-and-Place & AI Vision HUD

> **End-to-End Robotics Simulation, Kinematic Calibration, Physics Grasp Solving, and Real-Time Computer Vision Telemetry in ROS 2 Jazzy & Gazebo Sim**

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?style=flat&logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/) [![Gazebo Sim](https://img.shields.io/badge/Simulator-Gazebo_Harmonic-FF6F00?style=flat)](https://gazebosim.org/) [![Python 3.12](https://img.shields.io/badge/Python-3.12-3776AB?style=flat&logo=python&logoColor=white)](https://www.python.org/) [![OpenCV](https://img.shields.io/badge/Vision-OpenCV_HSV_%26_HUD-5C3EE8?style=flat&logo=opencv&logoColor=white)](https://opencv.org/) [![Release](https://img.shields.io/badge/Release-v1.0--working-brightgreen?style=flat)](https://github.com/parthsail288-bit/5dof-pick-place-gazebo/releases)

---
## 1. Project Overview

Complete digital twin and autonomous manipulation pipeline for a **5-DOF articulated robotic arm (`sw_robot_arm`)** equipped with an **8-joint 4-bar parallel-linkage gripper** inside a custom living-room Gazebo world (`pick_place_world.sdf`).

* **Minimum-Jerk, Cosine Trajectory Execution:** Smooth profiling across all 5 arm revolute joints (`FollowJointTrajectory`).
* **Coupled 8-Joint Parallel Gripper:** Synchronized fingertip motion from `+0.5500 rad` (open) to `-0.2094 rad` (closed).
* **Deterministic Gazebo Grasping:** Via `gz::sim::systems::DetachableJoint` (`/gripper/attach_object`, `/gripper/detach_object`).
* **Synchronized 1080×540 OpenCV Cyber-HUD:** Live forward kinematics, HSV segmentation, TCP error in millimeters, joint gauges, and FPS/latency profiling.

---

## 2. Technology Stack & Codebase Breakdown


| Layer | Technology / Library | Role in Project |
| :--- | :--- | :--- |
| **Middleware & IPC** | **ROS 2 Jazzy** (`erlpy`, `control_msgs`, `trajectory_msgs`, `sensor_msgs`) | Asynchronous trajectory action clients, `/joint_states` feedback, and grasp topics. |
| **Physics Simulator** | **Gazebo Sim** (`gz-sim-physics-system`, `gz-sim-detachable-joint-system`) | 2 ms rigid-body dynamics, surface friction, and dynamic parent-child joint locking. |
| **Robot Modeling** | **URDF / Xacro & SDF 1.8** | 5-DOF kinematic chain, inertia tensors, collisions, and architectural room scene. |
| **Motion & Control** | **MoveIt 2 & `ros2_control`** | `JointTrajectoryController` for `/arm_controller` and `/gripper_controller`. |
| **Control & HUD** | **Python 3** (`numpy`, `math`, `threading`, `subprocess`, `struct`) | Multi-threaded state machine, FK solver, Gazebo CLI bridge, and procedural STL generator. |
| **Computer Vision** | **OpenCV (`cv2`) ** | BGR-to-HSV thresholding, external contours, bounding boxes, and 60 FPS HUD rendering. |

```text
Python (Control, Vision HUD, Procedural STL & World Builders)  ████████████████████░░  ~64%
XML / Xacro / SDF (Robot Kinematics, Gazebo Plugins & World)   ██████████▐▐▐▐▐▐▐▐▐▐▐▐  ~28%
YAML / CMake (ros2_control, Joint Limits, MoveIt2 Configs)     ███░░░░░░░░░░░░░░░░░░░   ~8%
```

---

## 3. System Architecture & Data Flow

```mermaid
flowchart LR
    subgraph GZ["Gazebo Sim (2ms Physics Loop)"]
        WORLD["pick_place_world.sdf\n(Table, Green Box, Brown Basket)"]
        PLUGIN["DetachableJoint Plugin\n(/gripper/attach_object\n/gripper/detach_object)"]
        ROBOT["sw_robot_arm\n(5-DOF Arm + 8-Joint Gripper)"]
        WORLD <--> ROBOT
        PLUGIN <--> ROBOT
    end

    subgraph ROS["ROS 2 Jazzy & ros2_control"]
        JS["/joint_states\n(sensor_msgs/JointState)"]
        ARM_ACT["/arm_controller/\nfollow_joint_trajectory"]
        GRIP_ACT["/gripper_controller/\nfollow_joint_trajectory"]
    end

    subgraph PY["auto_pick_and_place.py (Multi-Threaded Python)"]
        SPIN["Thread 1: rclpy.spin()\nLive Joint Telemetry"]
        FSM["Thread 2: 13-Stage Pick & Place\nCosine Trajectory Planner"]
        HUD["Thread 3: OpenCV Vision HUD\nFK Solver + HSV Detector (1080x540)"]
    end

    ROBOT --> JS --> SPIN
    SPIN --> FSM
    SPIN --> HUD
    FSM --> ARM_ACT --> ROBOT
    FSM --> GRIP_ACT --> ROBOT
    FSM -- "gz topic / gz service" --> PLUGIN
    FSM -- "Pose & Grasp State" --> HUD
```

---

## 4. 13-Stage Pick-and-Place Execution Flowchart

```mermaid
flowchart TD
    S0(("START / Press SPACE")) --> S1["1. Reset Gripper Neutral (0.0 rad)"]
    S1 --> S2["2. Move Arm to Home Pose (All 0.0 rad)"]
    S2 --> S2B["Reset green_box via gz service\n(0.0210, -0.2103, 0.7890)"]
    S2B --> S3["3. Slew Base to -0.4500 rad & Hover Above Cube"]
    S3 --> S4["4. Open Gripper Jaws (+0.5500 rad)"]
    S4 --> S5["5. Descend to Table Pocket\n(Shoulder 0.1571, Elbow 1.2566)"]
    S5 --> S6["6. Close Gripper (-0.2094 rad) & DetachableJoint Attach"]
    S6 --> S7["7. Lift Green Box Vertically Off Table"]
    S7 --> S8["8. Swing Base to Opposite Side (+4.1500 rad)\nOver Brown Basket (0.1850, -0.1750)"]
    S8 --> S9["9. Lower Green Box Inside Basket Walls"]
    S9 --> S10["10. DetachableJoint Release & Open Gripper"]
    S10 --> S11["11. Lift Clear Above Brown Basket"]
    S11 --> S12["12. Close Gripper to Neutral (0.0 rad)"]
    S12 --> S13["13. Return Arm to Home Pose"]
    S13 --> END(["CYCLE COMPLETE - Ready for Re-Run"])
```

---
## 5. Kinematic Calibration & Workspace Geometry

| Landmark / Parameter | World Coordinates ((X, Y, Z)) | `base_rotation_joint` | Specifications |
| :--- | :--- | :--- | :--- |
| **Robot Base Origin** | `(0.0000, 0.0000, 0.7700) m` | `0.0000 rad` | Mounted on `0.90 × 0.90 m` workstation table top. |
| **Green Cube (`green_box`)** | `(0.0210, -0.2103, 0.7890) m` | `-0.4500 rad` | `34 È 34 È 40 mm` rigid body (`mass = 0.040 kg`, `yaw = 0.0815 rad`). |
| **Brown Basket (`brown_basket`)** | `(0.1850, -0.1750, 0.7700) m` | `+4.1500 rad` | `130 × 130 È 48 mm` hollow static container on opposite side. |
| **Gripper Open / Close** | — | `+4.5500 / -0.2094 rad` | Coupled across 8 parallel-linkage joints. |

---

## 6. Core Engineering Solutions & Annotated Code

### A. Cosine-Interpolated Smooth Trajectory Generator
```python
for i in range(1, num_steps + 1):
    alpha = i / float(num_steps)
    s = 0.5 * (1.0 - math.cos(math.pi * alpha))
    pt = JointTrajectoryPoint()
    pt.positions = [
        start_dict[j] + (float(target_dict[j]) - start_dict[j]) * s
        for j in joint_order
    ]
    pt.velocities = [0.0] * len(joint_order)
    t = duration_sec * alpha
    pt.time_from_start = Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))
    goal.trajectory.points.append(pt)
```

### B. 8-Joint 4-Bar Parallel Linkage Gripper Coupling
```python
def make_gripper_dict(angle):
    a = float(angle)
    return {
        "gripper": a, "gear_arm_2_joint": -a,
        "link_1_joint": a, "link_2_joint": a,
        "link_3_joint": -a, "link_4_joint": -a,
        "left_grip_tip_joint": -a, "right_grip_tip_joint": a,
    }
```

### C. Forward Kinematics Synchronization for Overhead Pseudo-Camera
```python
theta = -math.pi / 2.0 + (b + 0.4500) * 1.25 + 0.0995
gx = reach * math.cos(theta)
gy = reach * math.sin(theta)
gz = 0.7700 + max(0.019, 0.28 - pitch_sum * 0.92)
```

---

## 7. Repository Directory Guide

```text
sw_arm_ws/
├── auto_pick_and_place.py              # 13-stage ROS 2 controller & OpenCV Vision HUD
├─—  update_house_scene.py               # Procedural binary STL mesh & Gazebo SDF scene builder
⦜── build_full_arm.py                   # URDF/Xacro assembly & joint configuration helper
├── fix_gazebo_physics.py               # Contact stiffness, damping & friction tuning script
├── src/
┉   ├── sw_arm_description/             # 5-DOF arm + 8-joint gripper URDF, STLs & DetachableJoint
┉   └── sw_arm_moveit_config/           # Gazebo world, ros2_controllers.yaml, SRDF & launch files
├── .gitattributes                      # Excludes binary STL/SDF assets from language stats
⦜── .gitignore                          # Excludes colcon build/, install/, log/, and backup_*
└── README.md                           # Project documentation booklet
```

---

## 8. Installation, Build & Launch Manual

1. **Build & Source Workspace:**
   ```bash
   git clone https://github.com/parthsail288-bit/5dof-pick-place-gazebo.git ~/sw_arm_ws
   cd ~/sw_arm_ws && colcon build --symlink-install && source install/setup.bash
   ```
2. **Terminal 1 — Launch Gazebo Sim & `ros2_control`:**
   ```bash
   cd ~/sw_arm_ws && source install/setup.bash
   ros2 launch sw_arm_moveit_config gazebo.launch.py
   ```
3. **Terminal 2 — Run Pick-and-Place & Vision HUD:**
   ```bash
   cd ~/sw_arm_ws && source install/setup.bash
   python3 ~/sw_arm_ws/auto_pick_and_place.py
   ```
   * **Hotkeys:** `SPACE` = Re-run cycle | `G` = Toggle grid overlays | `Q` = Quit

---

## 9. Version Control & Safe Branching Workflow

```bash
git checkout -b feature/new-update       # Branch off v1.0-working before editing
git add . && git commit -m "feat: ..." # Save tested changes
git checkout main                      # Revert anytime to verified baseline
```
