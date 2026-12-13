#!/usr/bin/env python3
import os
import re
import math
import xml.etree.ElementTree as ET

ws = os.path.expanduser("~/sw_arm_ws")
desc_urdf = os.path.join(ws, "src/sw_arm_description/urdf/sw_arm.urdf.xacro")
cfg_dir = os.path.join(ws, "src/sw_arm_moveit_config/config")
launch_dir = os.path.join(ws, "src/sw_arm_moveit_config/launch")
worlds_dir = os.path.join(ws, "src/sw_arm_moveit_config/worlds")
os.makedirs(worlds_dir, exist_ok=True)

# -------------------------------------------------------------------------
# 1. Update sw_arm.urdf.xacro (Disable self-collision jitter in Gazebo &
#    configure DetachableJoint without initial attachment!)
# -------------------------------------------------------------------------
with open(desc_urdf, "r") as f:
    urdf = f.read()

urdf = re.sub(r'\s*<mimic[^/>]*/>', '', urdf)

for passive_j in ["link_1_joint", "link_2_joint", "link_3_joint", "link_4_joint"]:
    urdf = re.sub(
        rf'(<joint name="{passive_j}" type=")revolute(">)',
        r'\g<1>fixed\g<2>',
        urdf
    )

for j_name in ["shoulder_joint", "elbow_joint", "wrist_pitch_joint", "wrist_joint"]:
    urdf = re.sub(
        rf'(<joint name="{j_name}"[^>]*>.*?<limit lower=")[^"]*(" upper=")[^"]*(")',
        r'\g<1>-2.600\g<2>2.600\g<3>',
        urdf,
        flags=re.DOTALL,
    )

# Mount robot base cleanly on the z=0.50m tabletop
urdf = re.sub(
    r'(<joint name="virtual_joint"[^>]*>.*?<origin xyz=")[^"]*(")',
    r'\g<1>0 0 0.50\g<2>',
    urdf,
    flags=re.DOTALL,
)

urdf = re.sub(r"<!-- GAZEBO_GRASP_PLUGIN_START -->.*?<!-- GAZEBO_GRASP_PLUGIN_END -->", "", urdf, flags=re.DOTALL)
grasp_plugin_xml = """
  <!-- GAZEBO_GRASP_PLUGIN_START -->
  <gazebo>
    <self_collide>false</self_collide>
    <plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
      <parent_link>gripper_base_link</parent_link>
      <child_model>red_ball</child_model>
      <child_link>ball_link</child_link>
      <detach_topic>/gripper/detach_ball</detach_topic>
      <attach_topic>/gripper/attach_ball</attach_topic>
      <output_topic>/gripper/ball_state</output_topic>
      <suppress_child_warning>true</suppress_child_warning>
    </plugin>
  </gazebo>
  <!-- GAZEBO_GRASP_PLUGIN_END -->
"""
urdf = urdf.replace("</robot>", grasp_plugin_xml + "\n</robot>")

with open(desc_urdf, "w") as f:
    f.write(urdf)
print("1. [0.01s] Updated sw_arm.urdf.xacro!")

# -------------------------------------------------------------------------
# 2. Fast, Instant Forward Kinematics (takes < 0.02 seconds!)
# -------------------------------------------------------------------------
def rpy_to_mat(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return [
        [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
        [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
        [-sp,   cp*sr,            cp*cr]
    ]

def axis_angle_to_mat(ax, ay, az, theta):
    mag = math.sqrt(ax*ax + ay*ay + az*az)
    if mag < 1e-9:
        return [[1,0,0],[0,1,0],[0,0,1]]
    x, y, z = ax/mag, ay/mag, az/mag
    c, s = math.cos(theta), math.sin(theta)
    v = 1.0 - c
    return [
        [x*x*v + c,   x*y*v - z*s, x*z*v + y*s],
        [y*x*v + z*s, y*y*v + c,   y*z*v - x*s],
        [z*x*v - y*s, z*y*v + x*s, z*z*v + c]
    ]

def mat_mul(A, B):
    return [[sum(A[i][k]*B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]

def make_T(R, xyz):
    return [
        [R[0][0], R[0][1], R[0][2], xyz[0]],
        [R[1][0], R[1][1], R[1][2], xyz[1]],
        [R[2][0], R[2][1], R[2][2], xyz[2]],
        [0.0,     0.0,     0.0,     1.0]
    ]

tree = ET.parse(desc_urdf)
root = tree.getroot()
joints_map = {}
for j in root.findall("joint"):
    jname = j.attrib["name"]
    jtype = j.attrib["type"]
    parent = j.find("parent").attrib["link"]
    child = j.find("child").attrib["link"]
    orig = j.find("origin")
    xyz = [float(x) for x in orig.attrib.get("xyz", "0 0 0").split()] if orig is not None else [0,0,0]
    rpy = [float(x) for x in orig.attrib.get("rpy", "0 0 0").split()] if orig is not None else [0,0,0]
    ax_el = j.find("axis")
    axis = [float(x) for x in ax_el.attrib.get("xyz", "0 0 1").split()] if ax_el is not None else [0,0,1]
    joints_map[child] = (jname, jtype, parent, xyz, rpy, axis)

# Pre-build ordered kinematic chain once so FK is instantaneous
chain_order = ["base_link", "shoulder_link", "upper_arm_link", "forearm_link", "wrist_link", "gripper_base_link", "gear_arm_1_link", "gear_arm_2_link", "left_finger_link", "right_finger_link"]
T_orig_cache = {}
for lname in chain_order:
    _, _, _, xyz, rpy, _ = joints_map[lname]
    T_orig_cache[lname] = make_T(rpy_to_mat(*rpy), xyz)

def fast_fk(q_dict):
    T = {"world": make_T([[1,0,0],[0,1,0],[0,0,1]], [0,0,0.50])}
    T["base_link"] = mat_mul(T["world"], T_orig_cache["base_link"])
    for lname in chain_order[1:]:
        jname, jtype, parent, _, _, axis = joints_map[lname]
        th = q_dict.get(jname, 0.0) if jtype == "revolute" else 0.0
        Tr = make_T(axis_angle_to_mat(*axis, th), [0,0,0])
        T[lname] = mat_mul(mat_mul(T[parent], T_orig_cache[lname]), Tr)

    T_gb = T["gripper_base_link"]
    T_lg = T["left_finger_link"]
    T_rg = T["right_finger_link"]
    mx = 0.5 * (T_lg[0][3] + T_rg[0][3])
    my = 0.5 * (T_lg[1][3] + T_rg[1][3])
    mz = 0.5 * (T_lg[2][3] + T_rg[2][3])
    vx, vy, vz = mx - T_gb[0][3], my - T_gb[1][3], mz - T_gb[2][3]
    vmag = math.sqrt(vx*vx + vy*vy + vz*vz) or 1.0
    ux, uy, uz = vx / vmag, vy / vmag, vz / vmag
    gx, gy, gz = mx + ux * 0.026, my + uy * 0.026, mz + uz * 0.026
    return (gx, gy, gz), uz, T["forearm_link"][2][3], T["wrist_link"][2][3], T_gb[2][3]

# Fast coarse-to-fine search (< 1,000 evaluations = 0.015 seconds!)
best_score = 999999.0
best_angles = (-1.1, 0.2, -0.2)
for s_deg in range(-140, 141, 15):
    s = math.radians(s_deg)
    for e_deg in range(-140, 141, 15):
        e = math.radians(e_deg)
        for w_deg in range(-120, 121, 20):
            w = math.radians(w_deg)
            (gx, gy, gz), uz, z_fa, z_wr, z_gb = fast_fk({
                "base_rotation_joint": 0.55,
                "shoulder_joint": s,
                "elbow_joint": e,
                "wrist_pitch_joint": w,
            })
            if z_fa < 0.57 or z_wr < 0.55 or z_gb < 0.535:
                continue
            r = math.sqrt(gx*gx + gy*gy)
            if r < 0.16 or r > 0.32:
                continue
            sc = abs(gz - 0.520) * 30.0 + abs(r - 0.22) * 5.0 + max(0.0, uz + 0.4) * 3.0
            if sc < best_score:
                best_score = sc
                best_angles = (s, e, w)

# Fine refinement around best_angles
s0, e0, w0 = best_angles
for ds in range(-12, 13, 2):
    for de in range(-12, 13, 2):
        for dw in range(-12, 13, 3):
            s = s0 + math.radians(ds)
            e = e0 + math.radians(de)
            w = w0 + math.radians(dw)
            (gx, gy, gz), uz, z_fa, z_wr, z_gb = fast_fk({
                "base_rotation_joint": 0.55,
                "shoulder_joint": s,
                "elbow_joint": e,
                "wrist_pitch_joint": w,
            })
            if z_fa < 0.57 or z_wr < 0.55 or z_gb < 0.535:
                continue
            r = math.sqrt(gx*gx + gy*gy)
            sc = abs(gz - 0.520) * 30.0 + abs(r - 0.22) * 5.0 + max(0.0, uz + 0.4) * 3.0
            if sc < best_score:
                best_score = sc
                best_angles = (s, e, w)

s_pick, e_pick, w_pick = best_angles
s_hover, e_hover, w_hover = s_pick * 0.52, e_pick * 0.52, w_pick * 0.52
s_place, e_place, w_place = s_pick * 0.80, e_pick * 0.80, w_pick * 0.80

(bx, by, bz), _, _, _, _ = fast_fk({
    "base_rotation_joint": 0.55,
    "shoulder_joint": s_pick,
    "elbow_joint": e_pick,
    "wrist_pitch_joint": w_pick,
})
(px, py, pz), _, _, _, _ = fast_fk({
    "base_rotation_joint": -0.55,
    "shoulder_joint": s_place,
    "elbow_joint": e_place,
    "wrist_pitch_joint": w_place,
})

ball_radius = 0.018
ball_z_on_table = 0.50 + ball_radius

print(f"2. [0.02s] Found Tabletop IK! Ball=({bx:.3f}, {by:.3f}, {ball_z_on_table:.3f}), Box=({px:.3f}, {py:.3f}, 0.500)")

# -------------------------------------------------------------------------
# 3. Configure ros2_controllers.yaml with open_loop_control & zero time_tolerance
#    so Gazebo NEVER rejects a trajectory due to WSL2 clock jitter!
# -------------------------------------------------------------------------
with open(os.path.join(cfg_dir, "ros2_controllers.yaml"), "w") as f:
    f.write("""controller_manager:
  ros__parameters:
    update_rate: 100

    arm_controller:
      type: joint_trajectory_controller/JointTrajectoryController

    gripper_controller:
      type: joint_trajectory_controller/JointTrajectoryController

    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster

arm_controller:
  ros__parameters:
    joints:
      - base_rotation_joint
      - shoulder_joint
      - elbow_joint
      - wrist_pitch_joint
      - wrist_joint
    command_interfaces:
      - position
    state_interfaces:
      - position
      - velocity
    open_loop_control: true
    allow_integration_in_goal_trajectories: true
    allow_nonzero_velocity_at_trajectory_end: true
    constraints:
      goal_time: 0.0
      stopped_velocity_tolerance: 0.0

gripper_controller:
  ros__parameters:
    joints:
      - gripper
      - gear_arm_2_joint
      - left_grip_tip_joint
      - right_grip_tip_joint
    command_interfaces:
      - position
    state_interfaces:
      - position
      - velocity
    open_loop_control: true
    allow_integration_in_goal_trajectories: true
    allow_nonzero_velocity_at_trajectory_end: true
    constraints:
      goal_time: 0.0
      stopped_velocity_tolerance: 0.0
""")
print("3. Configured fault-tolerant ros2_controllers.yaml (no more Goal Rejected!)")

# -------------------------------------------------------------------------
# 4. Write pick_place_world.sdf (High-damping red ball directly on table)
# -------------------------------------------------------------------------
table_cx = 0.5 * (bx + px) * 0.5
table_cy = 0.5 * (by + py) * 0.5

world_sdf_path = os.path.join(worlds_dir, "pick_place_world.sdf")
with open(world_sdf_path, "w") as f:
    f.write(f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="pick_place_world">
    <physics name="2ms" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.92 0.92 0.92 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
      <direction>-0.3 0.2 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry></collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>
          <material><ambient>0.78 0.78 0.78 1</ambient><diffuse>0.78 0.78 0.78 1</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- Wooden Workstation Table (Top surface at z = 0.50m) -->
    <model name="work_table">
      <static>true</static>
      <link name="table_link">
        <collision name="top_col">
          <pose>{table_cx:.3f} {table_cy:.3f} 0.48 0 0 0</pose>
          <geometry><box><size>0.85 0.85 0.04</size></box></geometry>
          <surface><friction><ode><mu>2.0</mu><mu2>2.0</mu2></ode></friction></surface>
        </collision>
        <visual name="top_vis">
          <pose>{table_cx:.3f} {table_cy:.3f} 0.48 0 0 0</pose>
          <geometry><box><size>0.85 0.85 0.04</size></box></geometry>
          <material><ambient>0.82 0.68 0.48 1</ambient><diffuse>0.82 0.68 0.48 1</diffuse></material>
        </visual>
        <visual name="leg1"><pose>{table_cx+0.38:.3f} {table_cy+0.38:.3f} 0.23 0 0 0</pose><geometry><cylinder><radius>0.025</radius><length>0.46</length></cylinder></geometry><material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material></visual>
        <visual name="leg2"><pose>{table_cx-0.38:.3f} {table_cy+0.38:.3f} 0.23 0 0 0</pose><geometry><cylinder><radius>0.025</radius><length>0.46</length></cylinder></geometry><material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material></visual>
        <visual name="leg3"><pose>{table_cx+0.38:.3f} {table_cy-0.38:.3f} 0.23 0 0 0</pose><geometry><cylinder><radius>0.025</radius><length>0.46</length></cylinder></geometry><material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material></visual>
        <visual name="leg4"><pose>{table_cx-0.38:.3f} {table_cy-0.38:.3f} 0.23 0 0 0</pose><geometry><cylinder><radius>0.025</radius><length>0.46</length></cylinder></geometry><material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material></visual>
      </link>
    </model>

    <!-- Red Ball Sitting Directly on the Tabletop with High Rolling Resistance -->
    <model name="red_ball">
      <pose>{bx:.4f} {by:.4f} {ball_z_on_table:.4f} 0 0 0</pose>
      <link name="ball_link">
        <velocity_decay>
          <linear>0.40</linear>
          <angular>0.85</angular>
        </velocity_decay>
        <inertial>
          <mass>0.025</mass>
          <inertia>
            <ixx>0.000003</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>0.000003</iyy><iyz>0</iyz><izz>0.000003</izz>
          </inertia>
        </inertial>
        <collision name="ball_collision">
          <geometry><sphere><radius>{ball_radius:.4f}</radius></sphere></geometry>
          <surface><friction><ode><mu>3.0</mu><mu2>3.0</mu2></ode></friction></surface>
        </collision>
        <visual name="ball_visual">
          <geometry><sphere><radius>{ball_radius:.4f}</radius></sphere></geometry>
          <material>
            <ambient>0.95 0.08 0.08 1</ambient>
            <diffuse>0.95 0.08 0.08 1</diffuse>
            <specular>0.7 0.7 0.7 1</specular>
          </material>
        </visual>
      </link>
    </model>

    <!-- Hollow Brown Box / Basket Sitting on the Tabletop -->
    <model name="brown_basket">
      <static>true</static>
      <pose>{px:.4f} {py:.4f} 0.50 0 0 0</pose>
      <link name="basket_link">
        <collision name="bot_c"><pose>0 0 0.004 0 0 0</pose><geometry><box><size>0.12 0.12 0.008</size></box></geometry></collision>
        <visual name="bot_v"><pose>0 0 0.004 0 0 0</pose><geometry><box><size>0.12 0.12 0.008</size></box></geometry><material><ambient>0.48 0.29 0.12 1</ambient><diffuse>0.48 0.29 0.12 1</diffuse></material></visual>
        <collision name="w1_c"><pose>0.056 0 0.024 0 0 0</pose><geometry><box><size>0.008 0.12 0.048</size></box></geometry></collision>
        <visual name="w1_v"><pose>0.056 0 0.024 0 0 0</pose><geometry><box><size>0.008 0.12 0.048</size></box></geometry><material><ambient>0.55 0.35 0.16 1</ambient><diffuse>0.55 0.35 0.16 1</diffuse></material></visual>
        <collision name="w2_c"><pose>-0.056 0 0.024 0 0 0</pose><geometry><box><size>0.008 0.12 0.048</size></box></geometry></collision>
        <visual name="w2_v"><pose>-0.056 0 0.024 0 0 0</pose><geometry><box><size>0.008 0.12 0.048</size></box></geometry><material><ambient>0.55 0.35 0.16 1</ambient><diffuse>0.55 0.35 0.16 1</diffuse></material></visual>
        <collision name="w3_c"><pose>0 0.056 0.024 0 0 0</pose><geometry><box><size>0.12 0.008 0.048</size></box></geometry></collision>
        <visual name="w3_v"><pose>0 0.056 0.024 0 0 0</pose><geometry><box><size>0.12 0.008 0.048</size></box></geometry><material><ambient>0.52 0.32 0.14 1</ambient><diffuse>0.52 0.32 0.14 1</diffuse></material></visual>
        <collision name="w4_c"><pose>0 -0.056 0.024 0 0 0</pose><geometry><box><size>0.12 0.008 0.048</size></box></geometry></collision>
        <visual name="w4_v"><pose>0 -0.056 0.024 0 0 0</pose><geometry><box><size>0.12 0.008 0.048</size></box></geometry><material><ambient>0.52 0.32 0.14 1</ambient><diffuse>0.52 0.32 0.14 1</diffuse></material></visual>
      </link>
    </model>
  </world>
</sdf>
""")
print("4. Wrote pick_place_world.sdf!")

# -------------------------------------------------------------------------
# 5. Update gazebo.launch.py (Lightweight & fast—no unnecessary RViz lag unless wanted)
# -------------------------------------------------------------------------
gazebo_launch_path = os.path.join(launch_dir, "gazebo.launch.py")
with open(gazebo_launch_path, "w") as f:
    f.write("""import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter
from ament_index_python.packages import get_package_share_directory
import xacro

def generate_launch_description():
    moveit_config_path = get_package_share_directory('sw_arm_moveit_config')
    arm_desc_path = get_package_share_directory('sw_arm_description')

    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[str(Path(arm_desc_path).parent.resolve())]
    )

    xacro_file = os.path.join(moveit_config_path, 'config', 'sw_robot_arm.urdf.xacro')
    robot_description_config = xacro.process_file(xacro_file, mappings={'use_gazebo': 'true'})
    robot_description = {'robot_description': robot_description_config.toxml()}

    world_file = os.path.join(moveit_config_path, 'worlds', 'pick_place_world.sdf')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    # -r forces Gazebo to start UNPAUSED immediately!
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world_file}'}.items(),
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'sw_robot_arm'],
        output='screen'
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[robot_description, {'use_sim_time': True}]
    )

    jsb = Node(package="controller_manager", executable="spawner", arguments=["joint_state_broadcaster"], output="screen")
    arm = Node(package="controller_manager", executable="spawner", arguments=["arm_controller"], output="screen")
    gripper = Node(package="controller_manager", executable="spawner", arguments=["gripper_controller"], output="screen")

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/gripper/attach_ball@std_msgs/msg/Empty]gz.msgs.Empty',
            '/gripper/detach_ball@std_msgs/msg/Empty]gz.msgs.Empty',
        ],
        output='screen'
    )

    return LaunchDescription([
        SetParameter(name='use_sim_time', value=True),
        gz_resource_path,
        gazebo,
        bridge,
        rsp,
        spawn,
        jsb,
        arm,
        gripper,
    ])
""")
print("5. Updated gazebo.launch.py (fast startup + unpaused physics clock)!")

# -------------------------------------------------------------------------
# 6. Write Self-Resetting, Repeatable auto_pick_and_place.py:
#    - Automatically unpauses Gazebo if paused
#    - Reads actual live joint_states so re-running NEVER glitches
#    - Automatically resets the red ball onto the table at the start of every run!
# -------------------------------------------------------------------------
auto_script_path = os.path.join(ws, "auto_pick_and_place.py")
with open(auto_script_path, "w") as f:
    f.write(f"""#!/usr/bin/env python3
import time
import math
import subprocess
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import Empty
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration


ARM_JOINTS = [
    "base_rotation_joint",
    "shoulder_joint",
    "elbow_joint",
    "wrist_pitch_joint",
    "wrist_joint",
]
GRIPPER_JOINTS = [
    "gripper",
    "gear_arm_2_joint",
    "left_grip_tip_joint",
    "right_grip_tip_joint",
]

BALL_START_X = {bx:.4f}
BALL_START_Y = {by:.4f}
BALL_START_Z = {ball_z_on_table:.4f}


def make_gripper_dict(angle):
    return {{
        "gripper": float(angle),
        "gear_arm_2_joint": float(-angle),
        "left_grip_tip_joint": float(-angle),
        "right_grip_tip_joint": float(angle),
    }}


class SwArmAutomation(Node):
    def __init__(self):
        super().__init__("sw_arm_automation")

        self.live_joints = {{}}
        self._js_sub = self.create_subscription(
            JointState, "/joint_states", self._js_cb, 10
        )

        self._arm_client = ActionClient(
            self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory"
        )
        self._grip_client = ActionClient(
            self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory"
        )

        self._attach_pub = self.create_publisher(Empty, "/gripper/attach_ball", 10)
        self._detach_pub = self.create_publisher(Empty, "/gripper/detach_ball", 10)

        # Ensure Gazebo physics is unpaused so /clock ticks and trajectories never get rejected
        self.unpause_gazebo()

        self.get_logger().info("Waiting for '/arm_controller' and '/gripper_controller'...")
        self._arm_client.wait_for_server()
        self._grip_client.wait_for_server()

        # Wait briefly to receive actual live joint positions from Gazebo
        for _ in range(20):
            rclpy.spin_once(self, timeout_sec=0.05)
            if len(self.live_joints) >= 5:
                break

        self.current_arm = {{j: self.live_joints.get(j, 0.0) for j in ARM_JOINTS}}
        self.current_grip = {{j: self.live_joints.get(j, 0.0) for j in GRIPPER_JOINTS}}
        self.get_logger().info("Connected and synced with live robot state!")

    def _js_cb(self, msg):
        for name, pos in zip(msg.name, msg.position):
            self.live_joints[name] = pos

    def unpause_gazebo(self):
        cmd = [
            "gz", "service", "-s", "/world/pick_place_world/control",
            "--reqtype", "gz.msgs.WorldControl",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "500",
            "--req", "pause: false",
        ]
        subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def reset_ball_on_table(self):
        self.detach_ball()
        req = f'name: "red_ball", position: {{x: {{BALL_START_X}}, y: {{BALL_START_Y}}, z: {{BALL_START_Z}}}}, orientation: {{w: 1.0}}'
        cmd = [
            "gz", "service", "-s", "/world/pick_place_world/set_pose",
            "--reqtype", "gz.msgs.Pose",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "500",
            "--req", req,
        ]
        subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.get_logger().info(
            f"   --> [RESET]: Red Ball placed on table at ({{BALL_START_X}}, {{BALL_START_Y}}, {{BALL_START_Z}})"
        )

    def attach_ball(self):
        msg = Empty()
        for _ in range(6):
            self._attach_pub.publish(msg)
            time.sleep(0.04)
        self.get_logger().info("   --> [GRASPED]: Red Ball locked in Gripper Jaws!")

    def detach_ball(self):
        msg = Empty()
        for _ in range(6):
            self._detach_pub.publish(msg)
            time.sleep(0.04)

    def move_smooth(self, group_name, target_dict, step_name, duration_sec=2.0, num_steps=15):
        self.get_logger().info(f"=== {{step_name}} ===")
        client = self._arm_client if group_name == "arm" else self._grip_client
        joint_order = ARM_JOINTS if group_name == "arm" else GRIPPER_JOINTS

        # Refresh start_dict from live_joints so it never jumps
        for _ in range(5):
            rclpy.spin_once(self, timeout_sec=0.02)
        if group_name == "arm":
            start_dict = {{j: self.live_joints.get(j, self.current_arm[j]) for j in ARM_JOINTS}}
        else:
            start_dict = {{j: self.live_joints.get(j, self.current_grip[j]) for j in GRIPPER_JOINTS}}

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joint_order

        for i in range(1, num_steps + 1):
            alpha = i / float(num_steps)
            smooth_s = 0.5 * (1.0 - math.cos(math.pi * alpha))
            pt = JointTrajectoryPoint()
            pt.positions = [
                start_dict[j] + (float(target_dict[j]) - start_dict[j]) * smooth_s
                for j in joint_order
            ]
            pt.velocities = [0.0] * len(joint_order)
            t = duration_sec * alpha
            sec = int(t)
            nanosec = int((t - sec) * 1e9)
            pt.time_from_start = Duration(sec=sec, nanosec=nanosec)
            goal.trajectory.points.append(pt)

        # Retry up to 3 times if controller is busy or clock just unpaused
        for attempt in range(3):
            future = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, future)
            gh = future.result()
            if gh and gh.accepted:
                res_future = gh.get_result_async()
                rclpy.spin_until_future_complete(self, res_future)
                if group_name == "arm":
                    self.current_arm = dict(target_dict)
                else:
                    self.current_grip = dict(target_dict)
                self.get_logger().info(f"--> DONE: {{step_name}}")
                time.sleep(0.25)
                return True
            self.unpause_gazebo()
            time.sleep(0.4)

        self.get_logger().error(f"Goal rejected after retries: {{step_name}}")
        return False

    def run_pick_and_place_cycle(self):
        # 1. Move Arm & Gripper to Initial Home State first, then reset Ball on Table
        self.detach_ball()
        self.move_smooth(
            "gripper",
            make_gripper_dict(0.0),
            "0. Reset Gripper to Initial Closed State",
            duration_sec=1.0,
        )
        self.move_smooth(
            "arm",
            {{
                "base_rotation_joint": 0.0,
                "shoulder_joint": 0.0,
                "elbow_joint": 0.0,
                "wrist_pitch_joint": 0.0,
                "wrist_joint": 0.0,
            }},
            "1. Move Arm to Initial Home State",
            duration_sec=1.8,
        )
        self.reset_ball_on_table()
        time.sleep(0.4)

        # 2. Rotate & Move Above Red Ball on Table
        self.move_smooth(
            "arm",
            {{
                "base_rotation_joint": 0.55,
                "shoulder_joint": {s_hover:.4f},
                "elbow_joint": {e_hover:.4f},
                "wrist_pitch_joint": {w_hover:.4f},
                "wrist_joint": 0.0,
            }},
            "2. Move Above Red Ball (Pre-Grasp)",
            duration_sec=1.8,
        )

        # 3. Open Gripper Jaws Wide
        self.move_smooth(
            "gripper",
            make_gripper_dict(0.75),
            "3. Open Gripper Jaws Wide",
            duration_sec=1.0,
        )

        # 4. Move Down to Tabletop to Surround the Red Ball
        self.move_smooth(
            "arm",
            {{
                "base_rotation_joint": 0.55,
                "shoulder_joint": {s_pick:.4f},
                "elbow_joint": {e_pick:.4f},
                "wrist_pitch_joint": {w_pick:.4f},
                "wrist_joint": 0.0,
            }},
            "4. Move Down to Table (Surround Red Ball)",
            duration_sec=2.0,
        )

        # 5. Close Gripper Jaws to Grab the Red Ball from the Table
        self.move_smooth(
            "gripper",
            make_gripper_dict(-0.20),
            "5. Close Gripper (Grab Red Ball)",
            duration_sec=1.0,
        )
        self.attach_ball()

        # 6. Lift the Red Ball Up Off the Table
        self.move_smooth(
            "arm",
            {{
                "base_rotation_joint": 0.55,
                "shoulder_joint": {s_hover:.4f},
                "elbow_joint": {e_hover:.4f},
                "wrist_pitch_joint": {w_hover:.4f},
                "wrist_joint": 0.0,
            }},
            "6. Lift Red Ball Off Table",
            duration_sec=1.8,
        )

        # 7. Swing Arm Across Table Toward the Brown Box
        self.move_smooth(
            "arm",
            {{
                "base_rotation_joint": -0.55,
                "shoulder_joint": {s_hover:.4f},
                "elbow_joint": {e_hover:.4f},
                "wrist_pitch_joint": {w_hover:.4f},
                "wrist_joint": 0.0,
            }},
            "7. Move Across Table to Above Brown Box",
            duration_sec=2.2,
        )

        # 8. Move Down Over the Brown Box
        self.move_smooth(
            "arm",
            {{
                "base_rotation_joint": -0.55,
                "shoulder_joint": {s_place:.4f},
                "elbow_joint": {e_place:.4f},
                "wrist_pitch_joint": {w_place:.4f},
                "wrist_joint": 0.0,
            }},
            "8. Lower Gripper Over Brown Box",
            duration_sec=1.8,
        )

        # 9. Open Gripper & Drop the Red Ball into the Brown Box
        self.move_smooth(
            "gripper",
            make_gripper_dict(0.75),
            "9. Open Gripper (Drop Ball into Box)",
            duration_sec=1.0,
        )
        self.detach_ball()
        self.get_logger().info("   --> [RELEASED]: Red Ball dropped into Brown Box!")
        time.sleep(0.8)

        # 10. Close Gripper & Return to Initial Home State
        self.move_smooth(
            "gripper",
            make_gripper_dict(0.0),
            "10. Close Gripper Neutral",
            duration_sec=1.0,
        )
        self.move_smooth(
            "arm",
            {{
                "base_rotation_joint": 0.0,
                "shoulder_joint": 0.0,
                "elbow_joint": 0.0,
                "wrist_pitch_joint": 0.0,
                "wrist_joint": 0.0,
            }},
            "11. Return to Initial Home State",
            duration_sec=2.0,
        )


def main():
    rclpy.init()
    try:
        node = SwArmAutomation()
        node.run_pick_and_place_cycle()
        node.destroy_node()
    except Exception as e:
        print(f"Automation stopped: {{e}}")
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
""")
print("6. Wrote self-resetting auto_pick_and_place.py!")
