# chassis_ws — 差速底盘 键盘遥控 + 虚拟车可视化

PC 键盘 (WASD/ijkl) → `/cmd_vel` → 同时驱动 **RViz 里的虚拟车** 和 **实体小车**。

```
键盘 teleop → /cmd_vel ┬→ chassis_base(仿真积分)→ /odom + TF + joint_states → RViz 虚拟车动
                       └→ chassis_base(串口)   → 驱动板 → 实体车电机动
```

## 包结构
- **chassis_description** — 小车 URDF 模型(车体+两轮+万向轮+N10雷达+Astra相机),RViz/Gazebo 显示用
- **chassis_base** — 核心节点: 订阅 `/cmd_vel`,发布 `/odom` + TF(odom→base_footprint) + `joint_states`;可选连驱动板串口
- **chassis_bringup** — 一键启动 launch

## 编译
本机 conda 的 python 会干扰 ROS 构建,需指定系统 python:
```bash
source /opt/ros/humble/setup.bash
cd ~/桌面/ros底盘/chassis_ws
PATH="/usr/bin:$PATH" colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

## 运行 —— 纯仿真(无硬件,先验证)
终端1: 启动虚拟车 + RViz
```bash
ros2 launch chassis_bringup bringup.launch.py
```
终端2: 键盘遥控(窗口需保持焦点)
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
按 `i` 前进 `,` 后退 `j`/`l` 转向 `k` 停。RViz 里小车实时移动。

## 运行 —— 真机(笔记本 USB 转 TTL 线直连驱动板)

### 接线(USB 转 TTL 模块,芯片 CP2102/CH340 均免驱)
只接 3 根,TX/RX 必须交叉:
```
USB线 TX  ──→  驱动板 RX
USB线 RX  ──→  驱动板 TX      # 交叉,接反 = 乱码
USB线 GND ──→  驱动板 GND      # 必接,不接 = 乱码
USB线 VCC     不接             # 驱动板自供电,接了可能烧
```

### 启动
```bash
# 1. 认设备:插线前后各跑一次,多出来的就是它
ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
# 2. 启动(用剥掉 snap 污染的脚本,否则 RViz 崩),端口按上一步结果
bash run_sim.sh use_serial:=true port:=/dev/ttyUSB0
# 3. 另开终端跑键盘
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
> 权限: 已在 dialout 组一般免设;若 Permission denied 临时用 `sudo chmod 666 /dev/ttyUSB0`。
> 波特率默认 115200(见固件);若回传乱码,改 `baud:=921600` 试。

### 第一次接必做的自查
- 测「读」: 启动后 `ros2 topic echo /odom`,手推车看 x/y 变不变 → 上行协议对上。
- 测「写」: 按 `i` 电机不动但回传正常 → 多半波特率错 / 驱动板没上强电。
- 全乱码: TX、RX 接反,对调两根线。

## 串口协议(已对接 ros2-rtt 固件)
`chassis_base/protocol.py` 已按官方 `rtt/ros2-rtt/src/uart_topic/uart_send_receive.py`
的真实帧格式实现:
- 下行 PC→板 (11字节): `0xAA 0x55` + `float32 线速度(m/s)` + `float32 角速度(rad/s)` + 求和校验
- 上行 板→PC (35字节): `0xAA 0x55` + 8×float32 `x,y,vx,vy,gyro_z,yaw,pitch,roll` + 校验

**数字孪生**: 真机模式下,板子回传绝对位姿 x/y/yaw,RViz 虚拟车直接用它定位 ——
虚拟车 = 实体车真实所在。仿真模式(无硬件)则靠 /cmd_vel 积分推算,虚拟车照样跑。

若换了不同固件/协议,只改 `protocol.py` 的 `encode_cmd()` 和 `parse_frame()` 即可。
需按实车核对的参数: 轮半径 `wheel_radius`、轮距 `wheel_sep`、波特率 `baud`。

## 后续可扩展
- N10 激光雷达驱动(资料里的 lslidar ROS2 SDK)→ RViz 显示 `/scan` 点云
- Astra 相机(OpenNI ROS2 SDK)→ 显示图像/点云
- Gazebo 物理仿真 / 建图导航(slam_toolbox + nav2)
