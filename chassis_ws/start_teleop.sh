#!/usr/bin/env bash
# WASD 键盘遥控终端。窗口需保持焦点才能接收按键。
# w 前进  s 后退  a 左转  d 右转  空格/k 停  q 退出
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$HERE/install/setup.bash"
exec ros2 run chassis_base teleop_wasd
