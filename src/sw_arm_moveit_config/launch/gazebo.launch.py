import os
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

    jsb = Node(package="controller_manager", executable="spawner", arguments=["joint_state_broadcaster"], output="screen")
    arm = Node(package="controller_manager", executable="spawner", arguments=["arm_controller"], output="screen")
    gripper = Node(package="controller_manager", executable="spawner", arguments=["gripper_controller"], output="screen")

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/world/pick_place_world/set_pose@ros_gz_interfaces/srv/SetEntityPose',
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
