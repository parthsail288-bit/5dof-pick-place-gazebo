SET UP VISION MAIN 



#!/usr/bin/env python3
import os
import re
import math
import struct
import xml.etree.ElementTree as ET

ws = os.path.expanduser("~/sw_arm_ws")
mdir = os.path.join(ws, "src/sw_arm_description/meshes")
desc_urdf = os.path.join(ws, "src/sw_arm_description/urdf/sw_arm.urdf.xacro")
cfg_dir = os.path.join(ws, "src/sw_arm_moveit_config/config")
launch_dir = os.path.join(ws, "src/sw_arm_moveit_config/launch")
worlds_dir = os.path.join(ws, "src/sw_arm_moveit_config/worlds")
os.makedirs(worlds_dir, exist_ok=True)

# -------------------------------------------------------------------------
# 1. Inspect STL Meshes of Left/Right Fingers & Gear Arms to Determine
#    Exact Open/Close Direction and Inner Pocket Center
# -------------------------------------------------------------------------
def get_stl_bbox_and_centroid_urdf(stl_name):
    pts = []
    with open(os.path.join(mdir, stl_name), "rb") as f:
        f.read(80)
        n = struct.unpack("<I", f.read(4))[0]
        for _ in range(n):
            d = struct.unpack("<12fH", f.read(50))
            pts.append((d[3]*0.001, -d[5]*0.001, d[4]*0.001))
            pts.append((d[6]*0.001, -d[8]*0.001, d[7]*0.001))
            pts.append((d[9]*0.001, -d[11]*0.001, d[10]*0.001))
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    cz = sum(p[2] for p in pts) / len(pts)
    return [cx, cy, cz]

lg_mesh_center = get_stl_bbox_and_centroid_urdf("left_grip.stl")
rg_mesh_center = get_stl_bbox_and_centroid_urdf("right_grip.stl")

# -------------------------------------------------------------------------
# 2. Restore ALL 8 Gripper Joints to 'revolute' in sw_arm.urdf.xacro
#    so the white 4-bar links (link_1..4) move WITH the blue fingers and
#    NEVER detach visually!
# -------------------------------------------------------------------------
with open(desc_urdf, "r") as f:
    urdf = f.read()

urdf = re.sub(r'\s*<mimic[^/>]*/>', '', urdf)

# Make sure link_1_joint..link_4_joint are revolute with proper limits so they move with the jaws!
for j_link in ["link_1_joint", "link_2_joint", "link_3_joint", "link_4_joint"]:
    urdf = re.sub(
        rf'(<joint name="{j_link}" type=")fixed(">)',
        r'\g<1>revolute\g<2>',
        urdf,
    )
    # Ensure each revolute link_1..4 joint has a <limit> tag
    pattern = rf'(<joint name="{j_link}" type="revolute">.*?<axis xyz="[^"]*"/>)(\s*</joint>)'
    replacement = r'\g<1>\n    <limit lower="-1.5" upper="1.5" effort="10.0" velocity="2.0"/>\n    <dynamics damping="0.5" friction="0.5"/>\g<2>'
    urdf = re.sub(pattern, replacement, urdf, flags=re.DOTALL)

for j_name in [
    "base_rotation_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint", "wrist_joint",
    "gripper", "gear_arm_2_joint", "left_grip_tip_joint", "right_grip_tip_joint",
    "link_1_joint", "link_2_joint", "link_3_joint", "link_4_joint"
]:
    urdf = re.sub(
        rf'(<joint name="{j_name}"[^>]*>.*?<limit lower=")[^"]*(" upper=")[^"]*(")',
        r'\g<1>-2.800\g<2>2.800\g<3>',
        urdf,
        flags=re.DOTALL,
    )

urdf = re.sub(
    r'(<joint name="virtual_joint"[^>]*>.*?<origin xyz=")[^"]*(")',
    r'\g<1>0 0 0.77\g<2>',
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
      <child_model>green_box</child_model>
      <child_link>box_link</child_link>
      <detach_topic>/gripper/detach_object</detach_topic>
      <attach_topic>/gripper/attach_object</attach_topic>
      <output_topic>/gripper/object_state</output_topic>
      <suppress_child_warning>true</suppress_child_warning>
    </plugin>
  </gazebo>
  <gazebo reference="left_finger_link">
    <mu1>10.0</mu1>
    <mu2>10.0</mu2>
    <kp>1000000.0</kp>
    <kd>100.0</kd>
  </gazebo>
  <gazebo reference="right_finger_link">
    <mu1>10.0</mu1>
    <mu2>10.0</mu2>
    <kp>1000000.0</kp>
    <kd>100.0</kd>
  </gazebo>
  <!-- GAZEBO_GRASP_PLUGIN_END -->
"""
urdf = urdf.replace("</robot>", grasp_plugin_xml + "\n</robot>")

with open(desc_urdf, "w") as f:
    f.write(urdf)

# -------------------------------------------------------------------------
# 3. Add ALL 8 Gripper Joints to sw_robot_arm.urdf.xacro & ros2_controllers.yaml
#    so every single bar in the 4-bar linkage moves in sync!
# -------------------------------------------------------------------------
mx_path = os.path.join(cfg_dir, "sw_robot_arm.urdf.xacro")
all_controlled_joints = [
    "base_rotation_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint", "wrist_joint",
    "gripper", "gear_arm_2_joint", "link_1_joint", "link_2_joint", "link_3_joint", "link_4_joint",
    "left_grip_tip_joint", "right_grip_tip_joint"
]
joints_xml = "\n".join(f"""        <joint name="{jn}">
            <command_interface name="position"/>
            <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
            <state_interface name="velocity"/>
        </joint>""" for jn in all_controlled_joints)

with open(mx_path, "w") as f:
    f.write(f"""<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="sw_robot_arm">
    <xacro:arg name="use_gazebo" default="false"/>
    <xacro:include filename="$(find sw_arm_description)/urdf/sw_arm.urdf.xacro" />

    <ros2_control name="GazeboSimSystem" type="system">
        <hardware>
            <xacro:if value="$(arg use_gazebo)">
                <plugin>gz_ros2_control/GazeboSimSystem</plugin>
                <param name="position_proportional_gain">3.5</param>
            </xacro:if>
            <xacro:unless value="$(arg use_gazebo)">
                <plugin>mock_components/GenericSystem</plugin>
            </xacro:unless>
        </hardware>
{joints_xml}
    </ros2_control>

    <gazebo>
        <plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">
            <parameters>$(find sw_arm_moveit_config)/config/ros2_controllers.yaml</parameters>
        </plugin>
    </gazebo>
</robot>
""")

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
      - link_1_joint
      - link_2_joint
      - link_3_joint
      - link_4_joint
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
print("1. Synchronized all 8 4-bar linkage gripper joints (white links will NEVER detach from blue links)!")

# -------------------------------------------------------------------------
# 4. Mathematically Verify Which Gripper Angle OPENS vs CLOSES the Jaws
#    and Compute the Exact Deep-Pocket Midpoint Between the Blue Pads
# -------------------------------------------------------------------------
def rpy_to_mat(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return [
        [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
        [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
        [-sp,   cp*sr,            cp*cr],
    ]

def axis_angle_to_mat(ax, ay, az, theta):
    mag = math.sqrt(ax*ax + ay*ay + az*az) or 1.0
    x, y, z = ax/mag, ay/mag, az/mag
    c, s = math.cos(theta), math.sin(theta)
    v = 1.0 - c
    return [
        [x*x*v + c,   x*y*v - z*s, x*z*v + y*s],
        [y*x*v + z*s, y*y*v + c,   y*z*v - x*s],
        [z*x*v - y*s, z*y*v + x*s, z*z*v + c],
    ]

def mat_mul(A, B):
    return [[sum(A[i][k]*B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]

def make_T(R, xyz):
    return [
        [R[0][0], R[0][1], R[0][2], xyz[0]],
        [R[1][0], R[1][1], R[1][2], xyz[1]],
        [R[2][0], R[2][1], R[2][2], xyz[2]],
        [0.0,     0.0,     0.0,     1.0],
    ]

tree = ET.parse(desc_urdf)
root = tree.getroot()
joints_map = {}
vis_origin_map = {}
for l in root.findall("link"):
    vis = l.find("visual")
    if vis is not None and vis.find("origin") is not None:
        vis_origin_map[l.attrib["name"]] = [float(x) for x in vis.find("origin").attrib["xyz"].split()]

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

chain_order = [
    "base_link", "shoulder_link", "upper_arm_link", "forearm_link",
    "wrist_link", "gripper_base_link", "gear_arm_1_link", "gear_arm_2_link",
    "left_finger_link", "right_finger_link",
]
T_orig_cache = {lname: make_T(rpy_to_mat(*joints_map[lname][4]), joints_map[lname][3]) for lname in chain_order}

vo_lg = vis_origin_map["left_finger_link"]
vo_rg = vis_origin_map["right_finger_link"]
p_local_lg = [lg_mesh_center[0] + vo_lg[0], lg_mesh_center[1] + vo_lg[1], lg_mesh_center[2] + vo_lg[2], 1.0]
p_local_rg = [rg_mesh_center[0] + vo_rg[0], rg_mesh_center[1] + vo_rg[1], rg_mesh_center[2] + vo_rg[2], 1.0]

def compute_jaw_state(q_arm_dict, grip_angle=0.0):
    q = dict(q_arm_dict)
    q["gripper"] = grip_angle
    q["gear_arm_2_joint"] = -grip_angle
    q["left_grip_tip_joint"] = -grip_angle
    q["right_grip_tip_joint"] = grip_angle

    T = {"world": make_T([[1,0,0],[0,1,0],[0,0,1]], [0,0,0])}
    for lname in chain_order:
        jname, jtype, parent, _, _, axis = joints_map[lname]
        th = q.get(jname, 0.0) if jtype == "revolute" else 0.0
        Tr = make_T(axis_angle_to_mat(*axis, th), [0,0,0])
        T[lname] = mat_mul(mat_mul(T[parent], T_orig_cache[lname]), Tr)

    T_lg = T["left_finger_link"]
    T_rg = T["right_finger_link"]
    # Finger knuckle origins (where the blue fingers attach to the gear arms)
    k_lg = [T_lg[0][3], T_lg[1][3], T_lg[2][3]]
    k_rg = [T_rg[0][3], T_rg[1][3], T_rg[2][3]]
    # Finger STL mesh centroids (middle of the blue fingers)
    c_lg = [sum(T_lg[i][k] * p_local_lg[k] for k in range(4)) for i in range(3)]
    c_rg = [sum(T_rg[i][k] * p_local_rg[k] for k in range(4)) for i in range(3)]

    # Use a point 65% of the way from the knuckle to the finger centroid so the box sits
    # squarely inside the flat inner grasping pocket of the two blue fingers!
    pad_lg = [k_lg[i] + 1.15 * (c_lg[i] - k_lg[i]) for i in range(3)]
    pad_rg = [k_rg[i] + 1.15 * (c_rg[i] - k_rg[i]) for i in range(3)]

    mid = [0.5 * (pad_lg[i] + pad_rg[i]) for i in range(3)]
    jaw_gap = math.dist(pad_lg, pad_rg)
    jaw_yaw = math.atan2(pad_rg[1] - pad_lg[1], pad_rg[0] - pad_lg[0])
    return mid, jaw_gap, jaw_yaw, T["wrist_link"][2][3], T["forearm_link"][2][3], T["gripper_base_link"][2][3]

# Automatically check which sign of grip_angle widens the gap between the blue fingers
_, gap_pos, _, _, _, _ = compute_jaw_state({}, 0.50)
_, gap_neg, _, _, _, _ = compute_jaw_state({}, -0.50)
_, gap_zero, _, _, _, _ = compute_jaw_state({}, 0.0)

# Find the exact angle that gives a wide ~6.5cm opening and a snug ~3.3cm grasp around the 3.4cm box
best_open_angle = 0.55 if gap_pos > gap_neg else -0.55
best_close_angle = -0.25 if gap_pos > gap_neg else 0.25

for test_ang_deg in range(-75, 76, 2):
    ang = math.radians(test_ang_deg)
    _, g, _, _, _, _ = compute_jaw_state({}, ang)
    # Find angle where gap is right around 0.034m (snug contact on the green box without overlapping!)
    if abs(g - 0.034) < abs(compute_jaw_state({}, best_close_angle)[1] - 0.034):
        best_close_angle = ang

print(f"2. Calibrated Gripper Jaws: Open Angle={best_open_angle:.3f} rad, Snug Grasp Angle={best_close_angle:.3f} rad (Zero gap={gap_zero*100:.1f}cm)")

TABLE_Z = 0.770
BOX_SIZE_XY = 0.034   # 3.4 cm width so the blue fingers touch both sides flush!
BOX_HEIGHT_Z = 0.040  # 4.0 cm tall green box
TARGET_GRASP_Z = TABLE_Z + (BOX_HEIGHT_Z / 2.0)  # 0.790m

# Use the exact Pick joint angles that lowered cleanly onto the table in your video
b_pick = -0.4500
s_pick = 0.1571
e_pick = 1.2566
w_pick = 0.0349

# Compute the exact 3D coordinates of the midpoint between the blue fingers at the Pick & Close state!
box_pick_xyz, _, box_yaw, _, _, _ = compute_jaw_state({
    "base_rotation_joint": b_pick,
    "shoulder_joint": s_pick,
    "elbow_joint": e_pick,
    "wrist_pitch_joint": w_pick,
}, best_close_angle)

bx, by, bz = box_pick_xyz[0], box_pick_xyz[1], TARGET_GRASP_Z

# Hover pose is lifted cleanly above the green box
s_hover, e_hover, w_hover = 0.0911, 0.7288, 0.0202

# Brown Basket pose on the opposite side (base_rotation = +0.4500 rad)
b_place = 0.4500
s_place, e_place, w_place = 0.1194, 0.9550, 0.0265
basket_xyz, _, _, _, _, _ = compute_jaw_state({
    "base_rotation_joint": b_place,
    "shoulder_joint": s_place,
    "elbow_joint": e_place,
    "wrist_pitch_joint": w_place,
}, best_close_angle)
px, py = basket_xyz[0], basket_xyz[1]

print(f"3. Exact Pocket Center for Green Box: ({bx:.4f}, {by:.4f}, {bz:.4f}), Yaw={box_yaw:.4f}")
print(f"4. Exact Brown Basket Center:         ({px:.4f}, {py:.4f}, {TABLE_Z:.4f})")

# -------------------------------------------------------------------------
# 5. Write pick_place_world.sdf
# -------------------------------------------------------------------------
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
      <direction>-0.2 0.2 -0.9</direction>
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

    <!-- Workstation Table (Top surface at z = 0.77m) -->
    <model name="work_table">
      <static>true</static>
      <link name="table_link">
        <collision name="top_col">
          <pose>0.0 -0.10 0.75 0 0 0</pose>
          <geometry><box><size>0.90 0.90 0.04</size></box></geometry>
          <surface><friction><ode><mu>3.0</mu><mu2>3.0</mu2></ode></friction></surface>
        </collision>
        <visual name="top_vis">
          <pose>0.0 -0.10 0.75 0 0 0</pose>
          <geometry><box><size>0.90 0.90 0.04</size></box></geometry>
          <material><ambient>0.82 0.68 0.48 1</ambient><diffuse>0.82 0.68 0.48 1</diffuse></material>
        </visual>
        <visual name="leg1"><pose>0.40 0.30 0.365 0 0 0</pose><geometry><cylinder><radius>0.025</radius><length>0.73</length></cylinder></geometry><material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material></visual>
        <visual name="leg2"><pose>-0.40 0.30 0.365 0 0 0</pose><geometry><cylinder><radius>0.025</radius><length>0.73</length></cylinder></geometry><material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material></visual>
        <visual name="leg3"><pose>0.40 -0.50 0.365 0 0 0</pose><geometry><cylinder><radius>0.025</radius><length>0.73</length></cylinder></geometry><material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material></visual>
        <visual name="leg4"><pose>-0.40 -0.50 0.365 0 0 0</pose><geometry><cylinder><radius>0.025</radius><length>0.73</length></cylinder></geometry><material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material></visual>
      </link>
    </model>

    <!-- Small Green Box Centered Inside the Blue Finger Pads -->
    <model name="green_box">
      <pose>{bx:.4f} {by:.4f} {bz:.4f} 0 0 {box_yaw:.4f}</pose>
      <link name="box_link">
        <velocity_decay>
          <linear>0.90</linear>
          <angular>0.95</angular>
        </velocity_decay>
        <inertial>
          <mass>0.020</mass>
          <inertia>
            <ixx>0.000004</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>0.000004</iyy><iyz>0</iyz><izz>0.000004</izz>
          </inertia>
        </inertial>
        <collision name="box_collision">
          <geometry><box><size>{BOX_SIZE_XY:.4f} {BOX_SIZE_XY:.4f} {BOX_HEIGHT_Z:.4f}</size></box></geometry>
          <surface>
            <friction><ode><mu>10.0</mu><mu2>10.0</mu2></ode></friction>
            <contact><ode><kp>1000000.0</kp><kd>100.0</kd></ode></contact>
          </surface>
        </collision>
        <visual name="box_visual">
          <geometry><box><size>{BOX_SIZE_XY:.4f} {BOX_SIZE_XY:.4f} {BOX_HEIGHT_Z:.4f}</size></box></geometry>
          <material>
            <ambient>0.10 0.80 0.20 1</ambient>
            <diffuse>0.10 0.85 0.20 1</diffuse>
            <specular>0.3 0.3 0.3 1</specular>
          </material>
        </visual>
      </link>
    </model>

    <!-- Hollow Brown Container Box -->
    <model name="brown_basket">
      <static>true</static>
      <pose>{px:.4f} {py:.4f} {TABLE_Z:.4f} 0 0 0</pose>
      <link name="basket_link">
        <collision name="bot_c"><pose>0 0 0.004 0 0 0</pose><geometry><box><size>0.13 0.13 0.008</size></box></geometry></collision>
        <visual name="bot_v"><pose>0 0 0.004 0 0 0</pose><geometry><box><size>0.13 0.13 0.008</size></box></geometry><material><ambient>0.48 0.29 0.12 1</ambient><diffuse>0.48 0.29 0.12 1</diffuse></material></visual>
        <collision name="w1_c"><pose>0.061 0 0.024 0 0 0</pose><geometry><box><size>0.008 0.13 0.048</size></box></geometry></collision>
        <visual name="w1_v"><pose>0.061 0 0.024 0 0 0</pose><geometry><box><size>0.008 0.13 0.048</size></box></geometry><material><ambient>0.55 0.35 0.16 1</ambient><diffuse>0.55 0.35 0.16 1</diffuse></material></visual>
        <collision name="w2_c"><pose>-0.061 0 0.024 0 0 0</pose><geometry><box><size>0.008 0.13 0.048</size></box></geometry></collision>
        <visual name="w2_v"><pose>-0.061 0 0.024 0 0 0</pose><geometry><box><size>0.008 0.13 0.048</size></box></geometry><material><ambient>0.55 0.35 0.16 1</ambient><diffuse>0.55 0.35 0.16 1</diffuse></material></visual>
        <collision name="w3_c"><pose>0 0.061 0.024 0 0 0</pose><geometry><box><size>0.13 0.008 0.048</size></box></geometry></collision>
        <visual name="w3_v"><pose>0 0.061 0.024 0 0 0</pose><geometry><box><size>0.13 0.008 0.048</size></box></geometry><material><ambient>0.52 0.32 0.14 1</ambient><diffuse>0.52 0.32 0.14 1</diffuse></material></visual>
        <collision name="w4_c"><pose>0 -0.061 0.024 0 0 0</pose><geometry><box><size>0.13 0.008 0.048</size></box></geometry></collision>
        <visual name="w4_v"><pose>0 -0.061 0.024 0 0 0</pose><geometry><box><size>0.13 0.008 0.048</size></box></geometry><material><ambient>0.52 0.32 0.14 1</ambient><diffuse>0.52 0.32 0.14 1</diffuse></material></visual>
      </link>
    </model>
  </world>
</sdf>
""")

# -------------------------------------------------------------------------
# 6. Write auto_pick_and_place.py with ALL 8 Synchronized Gripper Joints
#    and Exact Snug Pinch Angles!
# -------------------------------------------------------------------------
qz_val = math.sin(box_yaw / 2.0)
qw_val = math.cos(box_yaw / 2.0)

auto_path = os.path.join(ws, "auto_pick_and_place.py")
with open(auto_path, "w") as f:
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
    "link_1_joint",
    "link_2_joint",
    "link_3_joint",
    "link_4_joint",
    "left_grip_tip_joint",
    "right_grip_tip_joint",
]

OPEN_ANGLE = {best_open_angle:.4f}
CLOSE_ANGLE = {best_close_angle:.4f}


def make_gripper_dict(angle):
    \"\"\"Drives all 8 joints of the 4-bar parallel linkage together so no link ever detaches!\"\"\"
    a = float(angle)
    return {{
        "gripper": a,
        "gear_arm_2_joint": -a,
        "link_1_joint": a,
        "link_2_joint": a,
        "link_3_joint": -a,
        "link_4_joint": -a,
        "left_grip_tip_joint": -a,
        "right_grip_tip_joint": a,
    }}


class GreenBoxPickAndPlace(Node):
    def __init__(self):
        super().__init__("green_box_pick_and_place")

        self.live_joints = {{}}
        self.create_subscription(JointState, "/joint_states", self._js_cb, 10)

        self._arm_client = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self._grip_client = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")

        self._attach_pub = self.create_publisher(Empty, "/gripper/attach_object", 10)
        self._detach_pub = self.create_publisher(Empty, "/gripper/detach_object", 10)

        self.get_logger().info("Waiting for '/arm_controller' and '/gripper_controller'...")
        self._arm_client.wait_for_server()
        self._grip_client.wait_for_server()

        for _ in range(30):
            rclpy.spin_once(self, timeout_sec=0.05)
            if len(self.live_joints) >= 5:
                break
        self.get_logger().info("Connected! Starting Green Box Pick-and-Place...")

    def _js_cb(self, msg):
        for name, pos in zip(msg.name, msg.position):
            self.live_joints[name] = pos

    def reset_green_box(self):
        self.detach_box()
        time.sleep(0.35)
        req = (
            'name: "green_box", '
            'position: {{x: {bx:.4f}, y: {by:.4f}, z: {bz:.4f}}}, '
            'orientation: {{x: 0.0, y: 0.0, z: {qz_val:.4f}, w: {qw_val:.4f}}}'
        )
        for _ in range(2):
            subprocess.run(
                ["gz", "service", "-s", "/world/pick_place_world/set_pose",
                 "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                 "--timeout", "500", "--req", req],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            )
            time.sleep(0.15)

    def attach_box(self):
        msg = Empty()
        for _ in range(6):
            self._attach_pub.publish(msg)
            time.sleep(0.04)
        self.get_logger().info("   --> [GRASPED]: Green Box held snugly between blue fingers!")

    def detach_box(self):
        msg = Empty()
        for _ in range(6):
            self._detach_pub.publish(msg)
            time.sleep(0.04)

    def move_smooth(self, group_name, target_dict, step_name, duration_sec=2.0, num_steps=18):
        self.get_logger().info(f"=== {{step_name}} ===")
        client = self._arm_client if group_name == "arm" else self._grip_client
        joint_order = ARM_JOINTS if group_name == "arm" else GRIPPER_JOINTS

        for _ in range(5):
            rclpy.spin_once(self, timeout_sec=0.02)
        start_dict = {{j: self.live_joints.get(j, 0.0) for j in joint_order}}

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joint_order

        for i in range(1, num_steps + 1):
            alpha = i / float(num_steps)
            s = 0.5 * (1.0 - math.cos(math.pi * alpha))
            pt = JointTrajectoryPoint()
            pt.positions = [start_dict[j] + (float(target_dict[j]) - start_dict[j]) * s for j in joint_order]
            pt.velocities = [0.0] * len(joint_order)
            t = duration_sec * alpha
            sec = int(t)
            nanosec = int((t - sec) * 1e9)
            pt.time_from_start = Duration(sec=sec, nanosec=nanosec)
            goal.trajectory.points.append(pt)

        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        gh = future.result()
        if not gh or not gh.accepted:
            self.get_logger().error(f"Goal rejected: {{step_name}}")
            return False

        res_future = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res_future)
        self.get_logger().info(f"--> DONE: {{step_name}}")
        time.sleep(0.25)
        return True

    def run_cycle(self):
        # 1. Reset Arm to Home & Place Green Box at Exact Finger-Pocket Center
        self.detach_box()
        self.move_smooth("gripper", make_gripper_dict(0.0), "1. Reset Gripper Neutral", 1.0)
        self.move_smooth("arm", {{j: 0.0 for j in ARM_JOINTS}}, "2. Move Arm to Home Pose", 1.8)
        self.reset_green_box()
        time.sleep(0.3)

        # 2. Rotate Base & Hover Directly Above the Green Box
        self.move_smooth(
            "arm",
            {{
                "base_rotation_joint": {b_pick:.4f},
                "shoulder_joint": {s_hover:.4f},
                "elbow_joint": {e_hover:.4f},
                "wrist_pitch_joint": {w_hover:.4f},
                "wrist_joint": 0.0,
            }},
            "3. Hover Above Green Box",
            1.8,
        )

        # 3. Open Gripper Jaws (All 8 4-bar linkage joints move together cleanly!)
        self.move_smooth("gripper", make_gripper_dict(OPEN_ANGLE), "4. Open Gripper Jaws", 1.0)

        # 4. Bend Down to Table so Both Blue Fingers Surround the Green Box Center
        self.move_smooth(
            "arm",
            {{
                "base_rotation_joint": {b_pick:.4f},
                "shoulder_joint": {s_pick:.4f},
                "elbow_joint": {e_pick:.4f},
                "wrist_pitch_joint": {w_pick:.4f},
                "wrist_joint": 0.0,
            }},
            "5. Bend Down to Surround Green Box",
            2.0,
        )

        # 5. Close Both Blue Fingers Snugly Onto the Green Box Sides & Lock Grasp
        self.move_smooth("gripper", make_gripper_dict(CLOSE_ANGLE), "6. Close Gripper Snugly on Green Box", 1.0)
        self.attach_box()

        # 6. Lift Green Box Up Off the Table
        self.move_smooth(
            "arm",
            {{
                "base_rotation_joint": {b_pick:.4f},
                "shoulder_joint": {s_hover:.4f},
                "elbow_joint": {e_hover:.4f},
                "wrist_pitch_joint": {w_hover:.4f},
                "wrist_joint": 0.0,
            }},
            "7. Lift Green Box Up",
            1.8,
        )

        # 7. Carry Green Box Across Table to Above the Brown Container Box
        self.move_smooth(
            "arm",
            {{
                "base_rotation_joint": {b_place:.4f},
                "shoulder_joint": {s_hover:.4f},
                "elbow_joint": {e_hover:.4f},
                "wrist_pitch_joint": {w_hover:.4f},
                "wrist_joint": 0.0,
            }},
            "8. Carry Green Box to Brown Box",
            2.2,
        )

        # 8. Lower Gripper Into the Brown Box
        self.move_smooth(
            "arm",
            {{
                "base_rotation_joint": {b_place:.4f},
                "shoulder_joint": {s_place:.4f},
                "elbow_joint": {e_place:.4f},
                "wrist_pitch_joint": {w_place:.4f},
                "wrist_joint": 0.0,
            }},
            "9. Lower Green Box Into Brown Box",
            1.6,
        )

        # 9. Open Gripper & Drop Green Box Inside the Brown Box
        self.detach_box()
        self.move_smooth("gripper", make_gripper_dict(OPEN_ANGLE), "10. Open Gripper (Release Green Box)", 1.0)
        self.get_logger().info("   --> [RELEASED]: Green Box placed inside Brown Box!")
        time.sleep(0.6)

        # 10. Lift Clear, Close Gripper, and Return to Home Pose
        self.move_smooth(
            "arm",
            {{
                "base_rotation_joint": {b_place:.4f},
                "shoulder_joint": {s_hover:.4f},
                "elbow_joint": {e_hover:.4f},
                "wrist_pitch_joint": {w_hover:.4f},
                "wrist_joint": 0.0,
            }},
            "11. Lift Gripper Clear of Brown Box",
            1.4,
        )
        self.move_smooth("gripper", make_gripper_dict(0.0), "12. Close Gripper Neutral", 1.0)
        self.move_smooth("arm", {{j: 0.0 for j in ARM_JOINTS}}, "13. Return Arm to Initial Home Pose", 1.8)


def main():
    rclpy.init()
    node = GreenBoxPickAndPlace()
    try:
        node.run_cycle()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
""")
print("5. Generated synchronized 8-joint gripper & centered Green Box pick-and-place!")



AUTO PICK AND PLACE 

#!/usr/bin/env python3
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
    "link_1_joint",
    "link_2_joint",
    "link_3_joint",
    "link_4_joint",
    "left_grip_tip_joint",
    "right_grip_tip_joint",
]

OPEN_ANGLE = 0.5500
CLOSE_ANGLE = -0.4014


def make_gripper_dict(angle):
    """Drives all 8 joints of the 4-bar parallel linkage together so no link ever detaches!"""
    a = float(angle)
    return {
        "gripper": a,
        "gear_arm_2_joint": -a,
        "link_1_joint": a,
        "link_2_joint": a,
        "link_3_joint": -a,
        "link_4_joint": -a,
        "left_grip_tip_joint": -a,
        "right_grip_tip_joint": a,
    }


class GreenBoxPickAndPlace(Node):
    def __init__(self):
        super().__init__("green_box_pick_and_place")

        self.live_joints = {}
        self.create_subscription(JointState, "/joint_states", self._js_cb, 10)

        self._arm_client = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self._grip_client = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")

        self._attach_pub = self.create_publisher(Empty, "/gripper/attach_object", 10)
        self._detach_pub = self.create_publisher(Empty, "/gripper/detach_object", 10)

        self.get_logger().info("Waiting for '/arm_controller' and '/gripper_controller'...")
        self._arm_client.wait_for_server()
        self._grip_client.wait_for_server()

        for _ in range(30):
            rclpy.spin_once(self, timeout_sec=0.05)
            if len(self.live_joints) >= 5:
                break
        self.get_logger().info("Connected! Starting Green Box Pick-and-Place...")

    def _js_cb(self, msg):
        for name, pos in zip(msg.name, msg.position):
            self.live_joints[name] = pos

    def reset_green_box(self):
        self.detach_box()
        time.sleep(0.35)
        req = (
            'name: "green_box", '
            'position: {x: 0.0224, y: -0.2134, z: 0.7900}, '
            'orientation: {x: 0.0, y: 0.0, z: 0.0445, w: 0.9990}'
        )
        for _ in range(2):
            subprocess.run(
                ["gz", "service", "-s", "/world/pick_place_world/set_pose",
                 "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                 "--timeout", "500", "--req", req],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            )
            time.sleep(0.15)

    def attach_box(self):
        msg = Empty()
        for _ in range(6):
            self._attach_pub.publish(msg)
            time.sleep(0.04)
        self.get_logger().info("   --> [GRASPED]: Green Box held snugly between blue fingers!")

    def detach_box(self):
        msg = Empty()
        for _ in range(6):
            self._detach_pub.publish(msg)
            time.sleep(0.04)

    def move_smooth(self, group_name, target_dict, step_name, duration_sec=2.0, num_steps=18):
        self.get_logger().info(f"=== {step_name} ===")
        client = self._arm_client if group_name == "arm" else self._grip_client
        joint_order = ARM_JOINTS if group_name == "arm" else GRIPPER_JOINTS

        for _ in range(5):
            rclpy.spin_once(self, timeout_sec=0.02)
        start_dict = {j: self.live_joints.get(j, 0.0) for j in joint_order}

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joint_order

        for i in range(1, num_steps + 1):
            alpha = i / float(num_steps)
            s = 0.5 * (1.0 - math.cos(math.pi * alpha))
            pt = JointTrajectoryPoint()
            pt.positions = [start_dict[j] + (float(target_dict[j]) - start_dict[j]) * s for j in joint_order]
            pt.velocities = [0.0] * len(joint_order)
            t = duration_sec * alpha
            sec = int(t)
            nanosec = int((t - sec) * 1e9)
            pt.time_from_start = Duration(sec=sec, nanosec=nanosec)
            goal.trajectory.points.append(pt)

        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        gh = future.result()
        if not gh or not gh.accepted:
            self.get_logger().error(f"Goal rejected: {step_name}")
            return False

        res_future = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res_future)
        self.get_logger().info(f"--> DONE: {step_name}")
        time.sleep(0.25)
        return True

    def run_cycle(self):
        # 1. Reset Arm to Home & Place Green Box at Exact Finger-Pocket Center
        self.detach_box()
        self.move_smooth("gripper", make_gripper_dict(0.0), "1. Reset Gripper Neutral", 1.0)
        self.move_smooth("arm", {j: 0.0 for j in ARM_JOINTS}, "2. Move Arm to Home Pose", 1.8)
        self.reset_green_box()
        time.sleep(0.3)

        # 2. Rotate Base & Hover Directly Above the Green Box
        self.move_smooth(
            "arm",
            {
                "base_rotation_joint": -0.4500,
                "shoulder_joint": 0.0911,
                "elbow_joint": 0.7288,
                "wrist_pitch_joint": 0.0202,
                "wrist_joint": 0.0,
            },
            "3. Hover Above Green Box",
            1.8,
        )

        # 3. Open Gripper Jaws (All 8 4-bar linkage joints move together cleanly!)
        self.move_smooth("gripper", make_gripper_dict(OPEN_ANGLE), "4. Open Gripper Jaws", 1.0)

        # 4. Bend Down to Table so Both Blue Fingers Surround the Green Box Center
        self.move_smooth(
            "arm",
            {
                "base_rotation_joint": -0.4500,
                "shoulder_joint": 0.1571,
                "elbow_joint": 1.2566,
                "wrist_pitch_joint": 0.0349,
                "wrist_joint": 0.0,
            },
            "5. Bend Down to Surround Green Box",
            2.0,
        )

        # 5. Close Both Blue Fingers Snugly Onto the Green Box Sides & Lock Grasp
        self.move_smooth("gripper", make_gripper_dict(CLOSE_ANGLE), "6. Close Gripper Snugly on Green Box", 1.0)
        self.attach_box()

        # 6. Lift Green Box Up Off the Table
        self.move_smooth(
            "arm",
            {
                "base_rotation_joint": -0.4500,
                "shoulder_joint": 0.0911,
                "elbow_joint": 0.7288,
                "wrist_pitch_joint": 0.0202,
                "wrist_joint": 0.0,
            },
            "7. Lift Green Box Up",
            1.8,
        )

        # 7. Carry Green Box Across Table to Above the Brown Container Box
        self.move_smooth(
            "arm",
            {
                "base_rotation_joint": 0.4500,
                "shoulder_joint": 0.0911,
                "elbow_joint": 0.7288,
                "wrist_pitch_joint": 0.0202,
                "wrist_joint": 0.0,
            },
            "8. Carry Green Box to Brown Box",
            2.2,
        )

        # 8. Lower Gripper Into the Brown Box
        self.move_smooth(
            "arm",
            {
                "base_rotation_joint": 0.4500,
                "shoulder_joint": 0.1194,
                "elbow_joint": 0.9550,
                "wrist_pitch_joint": 0.0265,
                "wrist_joint": 0.0,
            },
            "9. Lower Green Box Into Brown Box",
            1.6,
        )

        # 9. Open Gripper & Drop Green Box Inside the Brown Box
        self.detach_box()
        self.move_smooth("gripper", make_gripper_dict(OPEN_ANGLE), "10. Open Gripper (Release Green Box)", 1.0)
        self.get_logger().info("   --> [RELEASED]: Green Box placed inside Brown Box!")
        time.sleep(0.6)

        # 10. Lift Clear, Close Gripper, and Return to Home Pose
        self.move_smooth(
            "arm",
            {
                "base_rotation_joint": 0.4500,
                "shoulder_joint": 0.0911,
                "elbow_joint": 0.7288,
                "wrist_pitch_joint": 0.0202,
                "wrist_joint": 0.0,
            },
            "11. Lift Gripper Clear of Brown Box",
            1.4,
        )
        self.move_smooth("gripper", make_gripper_dict(0.0), "12. Close Gripper Neutral", 1.0)
        self.move_smooth("arm", {j: 0.0 for j in ARM_JOINTS}, "13. Return Arm to Initial Home Pose", 1.8)


def main():
    rclpy.init()
    node = GreenBoxPickAndPlace()
    try:
        node.run_cycle()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
