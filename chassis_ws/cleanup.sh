#!/usr/bin/env bash
# 清理上一轮残留的底盘相关进程,避免重复的 base_node / robot_state_publisher
# 同时发 TF 导致 RViz 里小车"闪烁"跳动。启动前调用。
pkill -9 -f "chassis_bringup"          2>/dev/null
pkill -9 -f "chassis_base.teleop_wasd" 2>/dev/null
pkill -9 -f "lib/chassis_base/base_node" 2>/dev/null
pkill -9 -f "robot_state_publisher"    2>/dev/null
pkill -9 -f "teleop_twist_keyboard"    2>/dev/null
pkill -9 -f "rviz2"                    2>/dev/null
# 给内核一点时间回收,避免端口/节点名仍被占用
sleep 0.5
exit 0
