"""主启动文件: 虚拟车(RViz) + 键盘遥控,可选连实体车串口。

用法:
  仿真(无硬件,默认):
    ros2 launch chassis_bringup bringup.launch.py
  真机(驱动板插在本机 /dev/ttyUSB0):
    ros2 launch chassis_bringup bringup.launch.py use_serial:=true port:=/dev/ttyUSB0

键盘遥控在单独终端里跑(需要焦点接收按键):
    ros2 run teleop_twist_keyboard teleop_twist_keyboard
  i/j/k/l/, 控制前进后退转向。
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc_pkg = get_package_share_directory('chassis_description')
    xacro_file = os.path.join(desc_pkg, 'urdf', 'chassis.urdf.xacro')
    rviz_file = os.path.join(desc_pkg, 'rviz', 'display.rviz')

    robot_desc = Command(['xacro ', xacro_file])

    use_serial = LaunchConfiguration('use_serial')
    port = LaunchConfiguration('port')
    baud = LaunchConfiguration('baud')
    use_rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        DeclareLaunchArgument('use_serial', default_value='false',
                              description='true=连实体车串口, false=纯仿真'),
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('baud', default_value='115200'),
        DeclareLaunchArgument('rviz', default_value='true'),

        # URDF -> TF (base_link 及各传感器的静态关系)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_desc}],
            output='screen',
        ),

        # 底盘基节点: cmd_vel -> (串口/仿真) -> odom + TF + joint_states
        Node(
            package='chassis_base',
            executable='base_node',
            name='chassis_base',
            parameters=[{
                'use_serial': use_serial,
                'port': port,
                'baud': baud,
            }],
            output='screen',
        ),

        # RViz 可视化虚拟车
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_file],
            output='screen',
            condition=IfCondition(use_rviz),
        ),
    ])
