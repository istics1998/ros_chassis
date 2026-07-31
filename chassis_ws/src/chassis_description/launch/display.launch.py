"""仅显示模型: robot_state_publisher + joint_state_publisher_gui + RViz。
用于单独检查 URDF 是否正确(可用 GUI 滑块转动轮子)。"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = get_package_share_directory('chassis_description')
    xacro_file = os.path.join(pkg, 'urdf', 'chassis.urdf.xacro')
    rviz_file = os.path.join(pkg, 'rviz', 'display.rviz')

    robot_desc = Command(['xacro ', xacro_file])

    use_gui = LaunchConfiguration('gui')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='用 joint_state_publisher_gui 手动转轮'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_desc}],
            output='screen',
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            condition=None,
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_file],
            output='screen',
        ),
    ])
