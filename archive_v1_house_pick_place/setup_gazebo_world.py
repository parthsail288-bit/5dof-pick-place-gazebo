#!/usr/bin/env python3
import os
import re

ws = os.path.expanduser("~/sw_arm_ws")
desc_urdf = os.path.join(ws, "src/sw_arm_description/urdf/sw_arm.urdf.xacro")
cfg_dir = os.path.join(ws, "src/sw_arm_moveit_config/config")
launch_dir = os.path.join(ws, "src/sw_arm_moveit_config/launch")
worlds_dir = os.path.join(ws, "src/sw_arm_moveit_config/worlds")
os.makedirs(worlds_dir, exist_ok=True)

# 1. Patch sw_arm.urdf.xacro: mount base_link on tabletop (z=0.50m) & add Gazebo colors + finger friction
with open(desc_urdf, "r") as f:
    urdf = f.read()

# Ensure virtual_joint places base_link on top of the 0.50m table
if 'name="virtual_joint"' in urdf:
    urdf = re.sub(
        r'(<joint name="virtual_joint"[^>]*>.*?<origin xyz=")[^"]*(")',
        r'\g<1>0 0 0.50\g<2>',
        urdf,
        flags=re.DOTALL,
    )
else:
    world_anchor = """
  <link name="world"/>
  <joint name="virtual_joint" type="fixed">
    <parent link="world"/>
    <child link="base_link"/>
    <origin xyz="0 0 0.50" rpy="0 0 0"/>
  </joint>
"""
    urdf = urdf.replace('<link name="base_link">', world_anchor + '\n  <link name="base_link">')

# Remove old gazebo styling blocks if re-running
urdf = re.sub(r"<!-- GAZEBO_PHYSICS_AND_COLORS_START -->.*?<!-- GAZEBO_PHYSICS_AND_COLORS_END -->", "", urdf, flags=re.DOTALL)

gazebo_tags = """
  <!-- GAZEBO_PHYSICS_AND_COLORS_START -->
  <gazebo reference="base_link"><visual><material><ambient>0.92 0.92 0.92 1</ambient><diffuse>0.92 0.92 0.92 1</diffuse></material></visual></gazebo>
  <gazebo reference="shoulder_link"><visual><material><ambient>0.10 0.45 0.90 1</ambient><diffuse>0.10 0.45 0.90 1</diffuse></material></visual></gazebo>
  <gazebo reference="upper_arm_link"><visual><material><ambient>0.10 0.45 0.90 1</ambient><diffuse>0.10 0.45 0.90 1</diffuse></material></visual></gazebo>
  <gazebo reference="forearm_link"><visual><material><ambient>0.10 0.45 0.90 1</ambient><diffuse>0.10 0.45 0.90 1</diffuse></material></visual></gazebo>
  <gazebo reference="wrist_link"><visual><material><ambient>0.10 0.45 0.90 1</ambient><diffuse>0.10 0.45 0.90 1</diffuse></material></visual></gazebo>
  <gazebo reference="gripper_base_link"><visual><material><ambient>0.92 0.92 0.92 1</ambient><diffuse>0.92 0.92 0.92 1</diffuse></material></visual></gazebo>
  <gazebo reference="left_finger_link">
    <mu1>2.5</mu1><mu2>2.5</mu2>
    <visual><material><ambient>0.10 0.45 0.90 1</ambient><diffuse>0.10 0.45 0.90 1</diffuse></material></visual>
  </gazebo>
  <gazebo reference="right_finger_link">
    <mu1>2.5</mu1><mu2>2.5</mu2>
    <visual><material><ambient>0.10 0.45 0.90 1</ambient><diffuse>0.10 0.45 0.90 1</diffuse></material></visual>
  </gazebo>
  <!-- GAZEBO_PHYSICS_AND_COLORS_END -->
"""
urdf = urdf.replace("</robot>", gazebo_tags + "\n</robot>")
with open(desc_urdf, "w") as f:
    f.write(urdf)
print("1. Updated sw_arm.urdf.xacro (mounted on 0.50m table + high-friction finger pads + colors)!")

# 2. Write dual-mode sw_robot_arm.urdf.xacro (works with BOTH demo.launch.py and gazebo.launch.py!)
mx_path = os.path.join(cfg_dir, "sw_robot_arm.urdf.xacro")
with open(mx_path, "w") as f:
    f.write("""<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="sw_robot_arm">
    <xacro:arg name="use_gazebo" default="false"/>
    <xacro:include filename="$(find sw_arm_description)/urdf/sw_arm.urdf.xacro" />

    <ros2_control name="GazeboSimSystem" type="system">
        <hardware>
            <xacro:if value="$(arg use_gazebo)">
                <plugin>gz_ros2_control/GazeboSimSystem</plugin>
            </xacro:if>
            <xacro:unless value="$(arg use_gazebo)">
                <plugin>mock_components/GenericSystem</plugin>
            </xacro:unless>
        </hardware>
        <joint name="base_rotation_joint">
            <command_interface name="position"/>
            <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
            <state_interface name="velocity"/>
        </joint>
        <joint name="shoulder_joint">
            <command_interface name="position"/>
            <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
            <state_interface name="velocity"/>
        </joint>
        <joint name="elbow_joint">
            <command_interface name="position"/>
            <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
            <state_interface name="velocity"/>
        </joint>
        <joint name="wrist_pitch_joint">
            <command_interface name="position"/>
            <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
            <state_interface name="velocity"/>
        </joint>
        <joint name="wrist_joint">
            <command_interface name="position"/>
            <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
            <state_interface name="velocity"/>
        </joint>
        <joint name="gripper">
            <command_interface name="position"/>
            <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
            <state_interface name="velocity"/>
        </joint>
    </ros2_control>

    <gazebo>
        <plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">
            <parameters>$(find sw_arm_moveit_config)/config/ros2_controllers.yaml</parameters>
        </plugin>
    </gazebo>
</robot>
""")
print("2. Updated sw_robot_arm.urdf.xacro to support both Mock and Gazebo modes seamlessly!")

# 3. Create realistic Gazebo World SDF (Table + Pedestal + Red Ball + Hollow Brown Basket)
world_sdf_path = os.path.join(worlds_dir, "pick_place_world.sdf")
with open(world_sdf_path, "w") as f:
    f.write("""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="pick_place_world">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
    </light>

    <!-- Ground Plane -->
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>
          <material>
            <ambient>0.75 0.75 0.75 1</ambient>
            <diffuse>0.75 0.75 0.75 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <!-- Workstation Table (Top surface at z = 0.50m) -->
    <model name="work_table">
      <static>true</static>
      <link name="table_link">
        <collision name="top_col">
          <pose>0.10 0 0.48 0 0 0</pose>
          <geometry><box><size>0.75 0.75 0.04</size></box></geometry>
        </collision>
        <visual name="top_vis">
          <pose>0.10 0 0.48 0 0 0</pose>
          <geometry><box><size>0.75 0.75 0.04</size></box></geometry>
          <material>
            <ambient>0.82 0.68 0.48 1</ambient>
            <diffuse>0.82 0.68 0.48 1</diffuse>
          </material>
        </visual>
        <!-- 4 Steel Table Legs -->
        <visual name="leg1"><pose>0.43 0.33 0.23 0 0 0</pose><geometry><cylinder><radius>0.025</radius><length>0.46</length></cylinder></geometry><material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material></visual>
        <visual name="leg2"><pose>-0.23 0.33 0.23 0 0 0</pose><geometry><cylinder><radius>0.025</radius><length>0.46</length></cylinder></geometry><material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material></visual>
        <visual name="leg3"><pose>0.43 -0.33 0.23 0 0 0</pose><geometry><cylinder><radius>0.025</radius><length>0.46</length></cylinder></geometry><material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material></visual>
        <visual name="leg4"><pose>-0.23 -0.33 0.23 0 0 0</pose><geometry><cylinder><radius>0.025</radius><length>0.46</length></cylinder></geometry><material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material></visual>
      </link>
    </model>

    <!-- Small Ball Stand / Pedestal (keeps the ball from rolling before pick) -->
    <model name="ball_stand">
      <static>true</static>
      <pose>0.14 0.14 0.51 0 0 0</pose>
      <link name="link">
        <collision name="col"><geometry><cylinder><radius>0.022</radius><length>0.02</length></cylinder></geometry></collision>
        <visual name="vis">
          <geometry><cylinder><radius>0.022</radius><length>0.02</length></cylinder></geometry>
          <material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.3 0.3 0.3 1</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- Dynamic Red Ball (Grasp Target at x=0.14, y=0.14, z=0.536) -->
    <model name="red_ball">
      <pose>0.14 0.14 0.536 0 0 0</pose>
      <link name="ball_link">
        <inertial>
          <mass>0.020</mass>
          <inertia>
            <ixx>0.000002</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>0.000002</iyy><iyz>0</iyz><izz>0.000002</izz>
          </inertia>
        </inertial>
        <collision name="ball_collision">
          <geometry><sphere><radius>0.016</radius></sphere></geometry>
          <surface>
            <friction><ode><mu>2.5</mu><mu2>2.5</mu2></ode></friction>
          </surface>
        </collision>
        <visual name="ball_visual">
          <geometry><sphere><radius>0.016</radius></sphere></geometry>
          <material>
            <ambient>0.95 0.10 0.10 1</ambient>
            <diffuse>0.95 0.10 0.10 1</diffuse>
            <specular>0.6 0.6 0.6 1</specular>
          </material>
        </visual>
      </link>
    </model>

    <!-- Hollow Brown Basket / Box (Drop-off Target at x=0.14, y=-0.14, z=0.50) -->
    <model name="brown_basket">
      <static>true</static>
      <pose>0.14 -0.14 0.50 0 0 0</pose>
      <link name="basket_link">
        <!-- Bottom -->
        <collision name="bot_c"><pose>0 0 0.004 0 0 0</pose><geometry><box><size>0.11 0.11 0.008</size></box></geometry></collision>
        <visual name="bot_v"><pose>0 0 0.004 0 0 0</pose><geometry><box><size>0.11 0.11 0.008</size></box></geometry><material><ambient>0.48 0.29 0.12 1</ambient><diffuse>0.48 0.29 0.12 1</diffuse></material></visual>
        <!-- 4 Raised Walls -->
        <collision name="w1_c"><pose>0.051 0 0.035 0 0 0</pose><geometry><box><size>0.008 0.11 0.07</size></box></geometry></collision>
        <visual name="w1_v"><pose>0.051 0 0.035 0 0 0</pose><geometry><box><size>0.008 0.11 0.07</size></box></geometry><material><ambient>0.55 0.35 0.16 1</ambient><diffuse>0.55 0.35 0.16 1</diffuse></material></visual>
        <collision name="w2_c"><pose>-0.051 0 0.035 0 0 0</pose><geometry><box><size>0.008 0.11 0.07</size></box></geometry></collision>
        <visual name="w2_v"><pose>-0.051 0 0.035 0 0 0</pose><geometry><box><size>0.008 0.11 0.07</size></box></geometry><material><ambient>0.55 0.35 0.16 1</ambient><diffuse>0.55 0.35 0.16 1</diffuse></material></visual>
        <collision name="w3_c"><pose>0 0.051 0.035 0 0 0</pose><geometry><box><size>0.11 0.008 0.07</size></box></geometry></collision>
        <visual name="w3_v"><pose>0 0.051 0.035 0 0 0</pose><geometry><box><size>0.11 0.008 0.07</size></box></geometry><material><ambient>0.52 0.32 0.14 1</ambient><diffuse>0.52 0.32 0.14 1</diffuse></material></visual>
        <collision name="w4_c"><pose>0 -0.051 0.035 0 0 0</pose><geometry><box><size>0.11 0.008 0.07</size></box></geometry></collision>
        <visual name="w4_v"><pose>0 -0.051 0.035 0 0 0</pose><geometry><box><size>0.11 0.008 0.07</size></box></geometry><material><ambient>0.52 0.32 0.14 1</ambient><diffuse>0.52 0.32 0.14 1</diffuse></material></visual>
      </link>
    </model>
  </world>
</sdf>
""")
print("3. Created pick_place_world.sdf (Table, Pedestal, Red Ball, Hollow Brown Basket)!")

# 4. Update gazebo.launch.py to load pick_place_world.sdf and pass use_gazebo:=true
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

    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(moveit_config_path, 'launch', 'move_group.launch.py')),
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(moveit_config_path, 'launch', 'moveit_rviz.launch.py')),
    )

    jsb = Node(package="controller_manager", executable="spawner", arguments=["joint_state_broadcaster"], output="screen")
    arm = Node(package="controller_manager", executable="spawner", arguments=["arm_controller"], output="screen")
    gripper = Node(package="controller_manager", executable="spawner", arguments=["gripper_controller"], output="screen")

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/world/pick_place_world/set_pose@ros_gz_interfaces/srv/SetEntityPose'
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
        move_group,
        rviz
    ])
""")
print("4. Updated gazebo.launch.py to spawn the custom table/ball/basket world!")

# 5. Ensure CMakeLists.txt installs the 'worlds' directory
cmake_path = os.path.join(ws, "src/sw_arm_moveit_config/CMakeLists.txt")
if os.path.exists(cmake_path):
    with open(cmake_path, "r") as f:
        cmake = f.read()
    if "worlds" not in cmake:
        cmake = cmake.replace(
            "install(DIRECTORY config",
            "install(DIRECTORY worlds DESTINATION share/${PROJECT_NAME})\ninstall(DIRECTORY config",
        )
        with open(cmake_path, "w") as f:
            f.write(cmake)
        print("5. Added 'worlds' directory to CMakeLists.txt!")
