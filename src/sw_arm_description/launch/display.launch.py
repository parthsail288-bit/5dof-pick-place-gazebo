from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    urdf_path = PathJoinSubstitution([
        FindPackageShare("sw_arm_description"),
        "urdf",
        "sw_arm.urdf.xacro"
    ])

    rviz_path = PathJoinSubstitution([
        FindPackageShare("sw_arm_description"),
        "rviz",
        "robot.rviz"
    ])

    robot_description = ParameterValue(
        Command(["xacro ", urdf_path]),
        value_type=str
    )

    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
            output="screen"
        ),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            parameters=[{"robot_description": robot_description}],  # <--- THIS HIDES THE MIMIC SLIDERS!
            output="screen"
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_path],
            output="screen"
        )
    ])
