#!/usr/bin/env bash
# 一键启动: 弹出两个终端窗口
#   窗口1 = 虚拟车 + RViz (run_sim.sh)
#   窗口2 = 键盘遥控 (start_teleop.sh, 需保持焦点)
# 可透传参数, 例如接实车:  start_all.sh use_serial:=true port:=/dev/ttyUSB0
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 若从 snap 版 VS Code 终端启动, 这些变量会让 gnome-terminal 加载 snap 旧库而崩,先剥掉
unset GTK_PATH LOCPATH GDK_PIXBUF_MODULE_FILE GDK_PIXBUF_MODULEDIR \
      GIO_MODULE_DIR GTK_IM_MODULE_FILE GTK_EXE_PREFIX \
      GSETTINGS_SCHEMA_DIR SNAP_LIBRARY_PATH LD_LIBRARY_PATH

# 弹窗前先清掉上一轮残留进程 (run_sim.sh 内也会再清一次, 双保险)
bash "$HERE/cleanup.sh"

# 窗口1: 仿真 + RViz (bash -i 让窗口在进程结束后不立刻消失便于看报错)
gnome-terminal --title="chassis: 虚拟车+RViz" -- \
  bash -c "bash '$HERE/run_sim.sh' $*; echo; echo '[已退出, 按回车关闭]'; read"

# 稍等 RViz/节点起来再开键盘窗口
sleep 3

# 窗口2: 键盘遥控
gnome-terminal --title="chassis: WASD遥控 (保持焦点!)" -- \
  bash -c "bash '$HERE/start_teleop.sh'; echo; echo '[已退出, 按回车关闭]'; read"
