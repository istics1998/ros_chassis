#!/usr/bin/env bash
# ============================================================
# 差速底盘 一键安装脚本
# 用法: 解压后在本目录执行  ./install.sh
# 作用: 装依赖 → 修 brltty 抢串口 → 加串口权限 → 编译 → 生成桌面快捷方式
# 前提: 已安装 ROS2 Humble (Ubuntu 22.04)
# ============================================================
set -e

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$HERE/chassis_ws"

c_info(){ echo -e "\033[1;36m[信息]\033[0m $*"; }
c_ok(){   echo -e "\033[1;32m[完成]\033[0m $*"; }
c_warn(){ echo -e "\033[1;33m[注意]\033[0m $*"; }
c_err(){  echo -e "\033[1;31m[错误]\033[0m $*"; }

echo "============================================"
echo "  差速底盘 安装程序"
echo "  (虚拟车 + 实体车 同步操控)"
echo "============================================"
echo ""

# --- 1. 检查 ROS2 Humble ---
c_info "检查 ROS2 Humble ..."
if [ ! -f /opt/ros/humble/setup.bash ]; then
  c_err "未找到 ROS2 Humble (/opt/ros/humble)。"
  echo "     本包需要 ROS2 Humble (Ubuntu 22.04)。请先安装:"
  echo "     https://docs.ros.org/en/humble/Installation.html"
  exit 1
fi
c_ok "ROS2 Humble 已就位。"
source /opt/ros/humble/setup.bash

# --- 2. sudo 说明 ---
echo ""
c_warn "接下来 装依赖 / 修 brltty / 加串口权限 需要管理员密码 (sudo)。"
c_warn "这些操作: 安装 pyserial 等软件包、禁用会抢串口的 brltty、把你加入 dialout 组。"
read -p "按回车继续, 或 Ctrl+C 取消 ... " _

# --- 3. 安装依赖 ---
echo ""
c_info "安装依赖 (pyserial / teleop / colcon / xacro / joint-state-publisher) ..."
sudo apt-get update -qq || c_warn "apt update 有告警, 继续尝试安装。"
sudo apt-get install -y \
  python3-serial \
  python3-colcon-common-extensions \
  ros-humble-teleop-twist-keyboard \
  ros-humble-xacro \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-robot-state-publisher \
  ros-humble-rviz2 \
  gnome-terminal \
  || { c_err "依赖安装失败, 请检查网络/apt源后重试。"; exit 1; }
c_ok "依赖安装完成。"

# --- 4. 修 brltty (盲文终端服务会抢占 CH340 USB 转串口) ---
echo ""
c_info "处理 brltty (它会抢占 CH340 串口, 导致 /dev/ttyUSB0 一闪就消失) ..."
if dpkg -l 2>/dev/null | grep -q "^ii  brltty"; then
  sudo systemctl stop brltty.service 2>/dev/null || true
  sudo systemctl disable brltty.service 2>/dev/null || true
  sudo systemctl stop brltty-udev.service 2>/dev/null || true
  sudo systemctl mask brltty.service brltty-udev.service 2>/dev/null || true
  # 屏蔽它抓 CH340 的 udev 规则
  if [ -f /usr/lib/udev/rules.d/85-brltty.rules ]; then
    sudo sed -i 's/^\(.*1a86.*7523.*\)$/# \1  # 已禁用: 避免抢占底盘 CH340 串口/' \
      /usr/lib/udev/rules.d/85-brltty.rules 2>/dev/null || true
  fi
  sudo udevadm control --reload-rules 2>/dev/null || true
  c_ok "brltty 已禁用, CH340 串口不会再被抢。"
else
  c_ok "系统未装 brltty, 无需处理。"
fi

# --- 5. 串口权限: 加入 dialout 组 ---
echo ""
c_info "把当前用户 ($USER) 加入 dialout 组 (串口读写权限) ..."
if id -nG "$USER" | grep -qw dialout; then
  c_ok "已在 dialout 组。"
  RELOGIN=0
else
  sudo usermod -aG dialout "$USER"
  c_ok "已加入 dialout 组。"
  RELOGIN=1
fi

# --- 6. 编译 ---
echo ""
c_info "编译工作空间 (colcon build) ..."
cd "$WS"
rm -rf build install log   # 清掉可能残留的、写死别人路径的产物
colcon build --symlink-install || { c_err "编译失败, 请把上面的报错发回。"; exit 1; }
c_ok "编译完成。"

# --- 7. 生成桌面快捷方式 (按本机实际路径写, 不硬编码) ---
echo ""
c_info "生成桌面快捷方式 ..."
# 兼容中文/英文桌面目录
DESKTOP_DIR="$(xdg-user-dir DESKTOP 2>/dev/null || true)"
[ -z "$DESKTOP_DIR" ] && DESKTOP_DIR="$HOME/桌面"
[ ! -d "$DESKTOP_DIR" ] && DESKTOP_DIR="$HOME/Desktop"
mkdir -p "$DESKTOP_DIR"

make_desktop(){
  local file="$1" name="$2" comment="$3" exec_line="$4"
  cat > "$file" <<EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=$name
Comment=$comment
Exec=$exec_line
Icon=input-gaming
Terminal=false
Categories=Development;Robotics;
EOF
  chmod +x "$file"
  # 标记为受信任, 避免 GNOME 首次双击拦截
  gio set "$file" metadata::trusted true 2>/dev/null || true
}

make_desktop "$DESKTOP_DIR/chassis-仿真.desktop" \
  "差速底盘 · 仿真" \
  "纯仿真: 虚拟车+RViz 和 WASD 遥控, 无需硬件" \
  "bash \"$WS/start_all.sh\""

make_desktop "$DESKTOP_DIR/chassis-真机.desktop" \
  "差速底盘 · 真机" \
  "连驱动板串口, 同步驱动实体车 + RViz 虚拟车" \
  "bash \"$WS/start_all.sh\" use_serial:=true port:=/dev/ttyUSB0"

c_ok "桌面快捷方式已生成: $DESKTOP_DIR"

# --- 完成 ---
echo ""
echo "============================================"
c_ok "安装完成!"
echo "============================================"
echo ""
echo "使用方法:"
echo "  • 纯仿真(先试这个): 双击桌面「差速底盘 · 仿真」"
echo "  • 连实车:           插上驱动板, 双击桌面「差速底盘 · 真机」"
echo "  • 会弹两个终端窗口: 一个是虚拟车+RViz, 一个是 WASD 遥控。"
echo "    ★ 按键只在「WASD遥控」窗口生效, 点一下那个窗口再按 w/a/s/d, 空格停。"
echo ""
if [ "${RELOGIN:-0}" = "1" ]; then
  c_warn "串口权限(dialout 组)需要【注销后重新登录】才生效。"
  c_warn "重新登录前, 连实车可能报权限错误。仿真不受影响, 可以先玩。"
fi
echo ""
c_info "实车串口若不是 /dev/ttyUSB0, 先运行:  ls /dev/ttyUSB* /dev/ttyACM*"
c_info "然后手动指定:  bash \"$WS/start_all.sh\" use_serial:=true port:=/dev/你的端口"


