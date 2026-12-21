# ros_chassis · ROS2 差速底盘（键盘遥控 + 数字孪生）

一台电脑同时操控 **RViz 虚拟车** 和 **实体小车**：
键盘 WASD/ijkl → `/cmd_vel` → 串口下发驱动板 → 实车动；驱动板回传真实位姿 → RViz 虚拟车按实车位置摆放（数字孪生）。

```
键盘 teleop → /cmd_vel ┬→ chassis_base(仿真积分) → /odom + TF + joint_states → RViz 虚拟车
                       └→ chassis_base(串口)     → 驱动板 → 实体车电机
                                                    ↑ 驱动板回传 x/y/yaw → RViz 定位
```

## 目录结构

| 路径 | 说明 |
|------|------|
| `chassis_ws/` | **主工作区**。键盘遥控 + 虚拟/实车联动，是当前交付的核心。 |
| `chassis_ws/src/chassis_base/` | 核心节点：`/cmd_vel` → 里程计/TF/joint_states，可选串口连驱动板 |
| `chassis_ws/src/chassis_bringup/` | 一键启动 launch |
| `chassis_ws/src/chassis_description/` | 小车 URDF 模型 + RViz 配置 |
| `chassis_dist/` | 干净的**可分发包源**：`install.sh` 一键安装 + `使用说明.md` |
| `rtt/ros2-rtt/` | 厂商原始 ROS2 工程（含 uart、lslidar、astra、nav2 等源码参考） |
| `ProPrj_嵌入式电机驱动板_2026-07-24/` | 驱动板 PCB 工程（嘉立创 EDA 专业版 `.epru`） |
| `HANDOFF.md` | 项目交接文档 |

> 编译产物（`build/ install/ log/ __pycache__/`）已 gitignore，`colcon build` 会重新生成。

## 快速复现（纯仿真，无需硬件）

需要 **Ubuntu 22.04 + ROS2 Humble**。

`/media/ist/KINGSTON/ros2_ws` 是独立的 Livox 与 Unitree 驱动试验工作区，最终底盘控制不依赖它。其 `build/`、`install/`、`log/` 是可再生成产物；复现本仓库无需复制该工作区。

首次构建前安装依赖：

```bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-serial ros-humble-xacro ros-humble-robot-state-publisher ros-humble-joint-state-publisher ros-humble-rviz2 ros-humble-teleop-twist-keyboard
```

```bash
git clone https://github.com/istics1998/ros_chassis.git
cd ros_chassis/chassis_ws

# 本机若装了 conda，其 python 会干扰构建，需指定系统 python：
source /opt/ros/humble/setup.bash
PATH="/usr/bin:$PATH" colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash

# 终端1：启动虚拟车 + RViz
ros2 launch chassis_bringup bringup.launch.py
# 终端2：键盘遥控（窗口保持焦点）
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
`i` 前进 `,` 后退 `j`/`l` 转向 `k` 停。RViz 里小车实时移动。

真机接线、串口协议、排错自查见 [chassis_ws/README.md](chassis_ws/README.md)。

## 串口协议（已对接 rtt 固件）
- 下行 PC→板（11 字节）：`0xAA 0x55` + `float32 线速度` + `float32 角速度` + 校验
- 上行 板→PC（35 字节）：`0xAA 0x55` + 8×`float32`(x,y,vx,vy,gyro_z,yaw,pitch,roll) + 校验

换固件只改 `chassis_base/protocol.py` 的 `encode_cmd()` / `parse_frame()`。

## 厂商资料（未入库，体积过大）

以下第三方 SDK / 手册未提交到本仓库（单文件超 GitHub 100MB 上限），需要时从原厂获取：

- **奥比中光 Astra Pro 深度相机 SDK**（Linux SDK / ROS2 教程 / 例程）
  官网：https://www.orbbec.com.cn/ ｜ ROS2 驱动：https://github.com/orbbec/OrbbecSDK_ROS2
- **镭神 N10 激光雷达资料**（驱动、上位机、STM32 例程）
  ROS2 驱动：https://github.com/Lslidar/lslidar_ros2_driver
- 上述打包 zip 亦未入库。

如需这些资料原件，请联系仓库所有者索取。
