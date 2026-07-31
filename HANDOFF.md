# 交接文档 · ROS2 差速底盘项目

**日期**: 2026-07-31  
**会话**: 3023d832-2251-4139-b75e-af6a202d8e85  
**状态**: 封装完成，可分发

---

## 一、项目目标 (已完成)

一台电脑同时操控虚拟小车(RViz)和实体小车，键盘 WASD → `/cmd_vel` → 串口下发驱动板 → 实体车动；驱动板回传真实位姿 → RViz 虚拟车按实车位姿摆放（数字孪生）。

已封装成可分发的 **tar.gz 包**，接收者只需 ROS2 Humble + 运行 `./install.sh` 即可使用。

---

## 二、目录结构

```
/home/ist/ros_chassis/
├── chassis_dist.tar.gz          # 最终分发包 (18K, 可发给别人)
├── chassis_dist/                # 干净分发源目录
│   ├── install.sh               # 一键安装脚本 (语法已校验)
│   ├── 使用说明.md               # 接收者使用文档
│   └── chassis_ws/              # ROS2 工作区(仅源码)
│       ├── src/
│       │   ├── chassis_base/        # 核心节点 (协议/遥控/速度斜坡)
│       │   ├── chassis_bringup/     # launch 启动文件
│       │   └── chassis_description/ # URDF 车模型 + RViz 配置
│       ├── run_sim.sh           # 启动 bringup.launch.py (处理 snap 污染)
│       ├── start_all.sh         # 双窗口启动 (虚拟车+遥控)
│       ├── start_teleop.sh      # 单独启动遥控
│       └── cleanup.sh           # 杀残留进程
│
├── chassis_ws/                  # 开发工作区 (含 build/install/log)
│   └── (同上结构, 但 build/install 写死了 /home/ist 路径, 不能直接分发)
│
├── 奥比中光Astra Pro/           # 深度相机资料 (未集成)
├── ProPrj_嵌入式电机驱动板_2026-07-24/  # 驱动板 EasyEDA 项目
└── rtt/ros2-rtt/                # 反向工程原厂固件的草稿 (已废弃)
```

---

## 三、关键文件说明

### 3.1 核心节点代码 (chassis_base 包)

| 文件 | 作用 | 关键修改 |
|------|------|----------|
| `protocol.py` | 串口协议: 0xAA55 帧头, 下行 11 字节(v/w), 上行 35 字节(位姿/IMU) | 已反向工程 WHEELTEC 真实协议 |
| `base_node.py` | 底盘节点: 解析上行帧 → 发布 /odom + TF; 订阅 /cmd_vel → 下行速度 | **已加速度斜坡** (accel_lin=0.5, accel_ang=3.0, 50Hz) 消除启动抖动; 数字孪生模式 |
| `teleop_wasd.py` | 键盘遥控: WASD → /cmd_vel | speed=0.15, turn=0.8 (安全低速, 已用户确认) |

**关键技术点**:
- 串口协议 115200 baud, ~40Hz, sum 校验 (每字节累加取低 8 位)
- 速度斜坡 `_ramp(tgt, cur, max_delta, dt)` 在 `send_cmd` 里每 0.02s 调用, 解决了「前进先后退」启动抖动
- 四个方向已落地测试, 全部正确, **不需要取反**
- `use_serial:=true` 时串口模式, `false` 时纯仿真 (fake odom)

### 3.2 启动脚本 (全部用动态 `HERE` 路径, 无硬编码)

| 脚本 | 作用 |
|------|------|
| `run_sim.sh` | 剥离 snap 环境变量 (防 RViz 闪退), source ROS + install, 启动 bringup.launch.py |
| `start_all.sh` | 双窗口: 一个 `run_sim.sh`, 一个 `teleop_wasd` |
| `start_teleop.sh` | 单独启动遥控 |
| `cleanup.sh` | pkill 残留的 python3/rviz2/joint_state_publisher/robot_state_publisher |

### 3.3 分发脚本

**`install.sh`** (5.8K, 已验证语法):
1. 检查 ROS2 Humble 是否已装 (未装会报错退出)
2. 装依赖: python3-serial, colcon, teleop-twist-keyboard, xacro, joint/robot_state_publisher, rviz2, gnome-terminal
3. **禁用 brltty** (stop + disable + mask + sed 删 udev 规则中的 1a86:7523) — 防止抢 CH340 串口
4. 加 `dialout` 组 (串口权限), 若首次加入会设 `RELOGIN=1` 提示注销
5. `colcon build` (source Humble + 在 `$WS` 里编译)
6. **按接收者解压路径生成桌面快捷方式** (`chassis-仿真.desktop`, `chassis-真机.desktop`), 兼容中文/英文桌面目录, 设 `trusted` 避免首次拦截
7. 完成提示, 若 `RELOGIN=1` 会警告需要注销

**`使用说明.md`**: 接收者文档, 包含前提/安装/使用/键位/常见问题/技术说明。

---

## 四、已解决的问题

| 问题 | 原因 | 解决方案 | 验证 |
|------|------|----------|------|
| 串口一插就消失 | brltty 抢 CH340 (1a86:7523) | install.sh 自动禁用 brltty | 已写入 memory |
| 速度太快 | 初始 speed=0.3 | 改 0.15 | 用户确认「你调小一点」 |
| 前进先后退 / 后退先前进 | 电机启动阶梯响应 | 加速度斜坡 (50Hz, 0.5/3.0) | 用户「现在没问题了」 |
| 方向是否需要取反 | 台架测试 vx 为负引起的怀疑 | 落地四向测试, 确认全部正确 | 用户「四个方向没问题」 |
| RViz 闪退 | snap 版 VSCode 污染 LD_LIBRARY_PATH | run_sim.sh 剥离 snap 环境变量 | 无复发 |
| build 产物含 /home/ist 硬编码 | colcon 写绝对路径 | 分发仅源码, 接收者本地重编译 | chassis_dist 已验证 |
| 桌面快捷方式硬编码路径 | .desktop Exec 写死 | install.sh 按 $HERE 动态生成 | 已实现 |

---

## 五、硬件连接

- **驱动板**: CH340 USB 串口 → `/dev/ttyUSB0` (默认)
- **权限**: 需要在 `dialout` 组 (install.sh 自动加, 需注销生效)
- **协议**: 115200 8N1, 0xAA 0x55 帧头
  - **下行** (电脑 → 板): 11 字节 = `0xAA 0x55` + `float32 v` + `float32 w` + `uint8 sum`
  - **上行** (板 → 电脑): 35 字节 = `0xAA 0x55` + 8×`float32` (x, y, vx, vy, gyro_z, yaw, pitch, roll) + `uint8 sum`

---

## 六、用户操作流程 (已测试)

### 开发机 (ist@本机)
1. 双击桌面「差速底盘 · 仿真」或「真机」
2. 两窗口: RViz + WASD 遥控
3. 点 WASD 窗口, 按 `w/a/s/d`, 空格停, `q` 退出

### 接收者 (新机器)
1. 解压 `chassis_dist.tar.gz` 到任意目录
2. `cd chassis_dist && ./install.sh` (会要 sudo 密码)
3. 若提示「需要注销」, 注销再登录
4. 同上操作

---

## 七、待办 / 未来扩展

- ✅ 底盘控制 + 数字孪生 (已完成)
- ⬜ 激光雷达 (N10 系列资料在 `zip/` 里, 未集成)
- ⬜ 深度相机 (奥比中光 Astra Pro 资料在 `奥比中光Astra Pro/`, 未集成)
- ⬜ 导航 (Nav2, 需先集成雷达建图)
- ⬜ 视觉 (需先集成相机)

当前分发包 **仅含底盘控制**, 符合用户「只打包底盘控制」的封装要求。

---

## 八、Memory 记录

项目 memory 在 `/home/ist/.claude/projects/-home-ist-ros-chassis/memory/`:
- `chassis-serial-protocol.md` — 协议细节 + 问题解决历史
- `brltty-grabs-ch340.md` — brltty 禁用方案

---

## 九、分发清单

**接收者需要**:
- Ubuntu 22.04
- ROS2 Humble (需提前装好)
- USB 线连驱动板

**接收者收到**:
- `chassis_dist.tar.gz` (18K)

**接收者操作**:
```bash
tar -xzf chassis_dist.tar.gz
cd chassis_dist
./install.sh
# (若提示注销, 注销再登录)
# 双击桌面图标
```

**验证要点**:
- 仿真模式不需要硬件, 先试这个确认环境 OK
- 真机模式需要 `/dev/ttyUSB0` 存在 + dialout 权限 (注销后生效)
- 若串口不是 ttyUSB0, 手动指定: `bash chassis_ws/start_all.sh use_serial:=true port:=/dev/ttyACM0`

---

## 十、新会话继续工作的建议

1. **记住本会话已完成**: 底盘控制已封装可分发, 无遗留 bug, 所有测试通过。
2. **若要扩展新功能** (激光雷达/相机/导航):
   - 先读本文档 + memory
   - 查看 `zip/` 和 `奥比中光Astra Pro/` 里的硬件资料
   - 在 **开发工作区** `/home/ist/ros_chassis/chassis_ws` 里开发 (不要动 `chassis_dist`)
   - 完成后重新封装时, 更新 `chassis_dist` 源码 + `install.sh` 依赖列表 + `使用说明.md`
3. **若要修 bug / 改进现有功能**:
   - 先改开发工作区的源码 (`chassis_ws/src/`)
   - 测试通过后, 同步到 `chassis_dist/chassis_ws/src/`
   - 重新打包: `cd /home/ist/ros_chassis && tar -czf chassis_dist.tar.gz -C . chassis_dist`
4. **关键命令**:
   ```bash
   cd /home/ist/ros_chassis/chassis_ws
   colcon build                              # 编译
   source install/setup.bash                 # 加载环境
   ros2 launch chassis_bringup bringup.launch.py  # 测试启动
   bash cleanup.sh                           # 杀残留进程
   ```

---

## 十一、文件快速跳转

- 分发包: [chassis_dist.tar.gz](/home/ist/ros_chassis/chassis_dist.tar.gz)
- 安装脚本: [install.sh](/home/ist/ros_chassis/chassis_dist/install.sh)
- 使用说明: [使用说明.md](/home/ist/ros_chassis/chassis_dist/使用说明.md)
- 协议实现: [protocol.py](/home/ist/ros_chassis/chassis_ws/src/chassis_base/chassis_base/protocol.py)
- 底盘节点: [base_node.py](/home/ist/ros_chassis/chassis_ws/src/chassis_base/chassis_base/base_node.py)
- 遥控节点: [teleop_wasd.py](/home/ist/ros_chassis/chassis_ws/src/chassis_base/chassis_base/teleop_wasd.py)
- 启动脚本: [start_all.sh](/home/ist/ros_chassis/chassis_ws/start_all.sh)
- Memory 索引: [MEMORY.md](/home/ist/.claude/projects/-home-ist-ros-chassis/memory/MEMORY.md)
- 完整会话: [transcript](/home/ist/.claude/projects/-home-ist-ros-chassis/3023d832-2251-4139-b75e-af6a202d8e85.jsonl)

---

**新会话打开后, 先读本文档, 再决定下一步。祝顺利！**
