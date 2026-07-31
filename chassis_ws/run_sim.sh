#!/usr/bin/env bash
# 在 snap 版 VS Code 内置终端里跑 RViz 会崩(snap 注入的库路径和系统 glibc 冲突)。
# 本脚本剥掉 snap 污染变量,再启动仿真 + RViz。
# 用法: bash run_sim.sh   然后另开终端跑 teleop_twist_keyboard
set -e

# 剥掉 snap / VS Code 注入的、会让 GUI 去加载 snap 旧库的变量
unset GTK_PATH LOCPATH GDK_PIXBUF_MODULE_FILE GDK_PIXBUF_MODULEDIR \
      GIO_MODULE_DIR GTK_IM_MODULE_FILE GTK_EXE_PREFIX \
      GSETTINGS_SCHEMA_DIR SNAP_LIBRARY_PATH LD_LIBRARY_PATH
export LD_LIBRARY_PATH=/opt/ros/humble/lib

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 启动前清掉上一轮残留进程,防止重复 TF 导致 RViz 小车闪烁
bash "$HERE/cleanup.sh"

source /opt/ros/humble/setup.bash
source "$HERE/install/setup.bash"

exec ros2 launch chassis_bringup bringup.launch.py "$@"
