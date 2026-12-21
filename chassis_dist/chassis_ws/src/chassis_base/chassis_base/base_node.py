"""差速底盘基节点。

职责:
  1. 订阅 /cmd_vel (geometry_msgs/Twist),编码为串口帧下发驱动板 -> 实体车动。
  2. 读取驱动板上行帧,得到实测速度 -> 积分出里程计 /odom + TF(odom->base_footprint)。
  3. 发布 joint_states,让 RViz 里的虚拟轮子跟着转。

两种运行模式(参数 use_serial):
  - use_serial=True :  真机模式。连驱动板串口,里程来自编码器回传。
  - use_serial=False:  仿真模式。不连串口,直接把 /cmd_vel 当作实测速度积分,
                       虚拟车在 RViz 里照样跑 —— 无硬件也能验证键盘遥控。
"""
import math
import threading

import rclpy
from rclpy.node import Node
# 核心 ROS2 消息类型:
#   Twist         —— 速度指令(线速度+角速度),键盘遥控发出来的就是它,挂在 /cmd_vel 上
#   TransformStamped —— TF 坐标变换(带时间戳),用来告诉 RViz "车在 odom 坐标系里的哪里"
#   Quaternion     —— 四元数(ROS 里表示旋转的标准方式,避免欧拉角万向锁)
from geometry_msgs.msg import Twist, TransformStamped, Quaternion
#   Odometry       —— 里程计(位置+姿态+速度),导航/定位节点都吃这个
from nav_msgs.msg import Odometry
#   JointState     —— 关节状态,这里用来让 RViz 里的轮子"转起来"
from sensor_msgs.msg import JointState
#   TransformBroadcaster —— TF 广播器,把坐标变换发到 /tf 话题
from tf2_ros import TransformBroadcaster

from chassis_base import protocol

try:
    import serial  # pyserial
except ImportError:
    serial = None


def yaw_to_quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class BaseNode(Node):
    def __init__(self):
        super().__init__('chassis_base')

        # ---- 参数 ----
        # declare_parameter 是 ROS2 的标准做法: 把"可调旋钮"暴露出来,
        # 既能在代码里给默认值,也能通过 launch 文件 / 命令行 (param_name:=值) 覆盖,
        # 而不用改代码重编译。
        self.declare_parameter('use_serial', False)          # True=连真机串口; False=纯仿真
        self.declare_parameter('port', '/dev/ttyUSB0')       # 串口设备路径(驱动板 CH340)
        self.declare_parameter('baud', 115200)               # 波特率,需与驱动板固件一致
        self.declare_parameter('wheel_radius', 0.0325)       # 轮半径(m),用于轮速->转角
        self.declare_parameter('wheel_sep', 0.17)            # 左右轮间距(m),差速运动学用
        self.declare_parameter('odom_frame', 'odom')         # 里程计坐标系名
        self.declare_parameter('base_frame', 'base_footprint')  # 车体坐标系名
        self.declare_parameter('cmd_timeout', 0.5)  # 秒,超时无指令则停车(防失控)
        # 速度斜坡: 每秒最多变化多少, 避免起步阶跃导致驱动板反向抖动
        self.declare_parameter('accel_lin', 0.5)    # m/s^2, 线加速度限幅, 0.15m/s 约 0.3s 到位
        self.declare_parameter('accel_ang', 3.0)    # rad/s^2, 角加速度限幅

        self.use_serial = self.get_parameter('use_serial').value
        self.wheel_r = self.get_parameter('wheel_radius').value
        self.wheel_sep = self.get_parameter('wheel_sep').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.cmd_timeout = self.get_parameter('cmd_timeout').value
        self.accel_lin = self.get_parameter('accel_lin').value
        self.accel_ang = self.get_parameter('accel_ang').value

        # ---- 状态 ----
        self.x = self.y = self.th = 0.0
        self.cur_v = self.cur_w = 0.0        # 实测(仿真时=目标)
        self.tgt_v = self.tgt_w = 0.0        # 目标指令
        self.sent_v = self.sent_w = 0.0      # 经斜坡平滑后实际下发的速度
        self.left_pos = self.right_pos = 0.0  # 轮子累计转角(rad),供 joint_state
        self.last_cmd_time = self.get_clock().now()
        # 串口(真机)模式下,由驱动板回传的绝对位姿(数字孪生)
        self.have_pose = False               # 是否已收到过板子回传的位姿
        self.pose_x = self.pose_y = self.pose_th = 0.0

        # ---- 串口 ----
        self.ser = None
        if self.use_serial:
            self._open_serial()                       # 真机模式才打开串口

        # ---- 通信(ROS2 的"发布/订阅"核心) ----
        # 订阅者: 监听 /cmd_vel, 一旦有 Twist 消息进来就调用 self.on_cmd
        #   参数 10 是消息队列长度(缓冲区),防突发堆积
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        # 发布者: 本节点向外"广播"数据。别的节点(如 RViz、导航)可订阅它们。
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)        # 里程计
        self.js_pub = self.create_publisher(JointState, 'joint_states', 10)  # 轮关节
        self.tf_bc = TransformBroadcaster(self)        # TF 广播器(发坐标变换到 /tf)

        # ---- 定时器(Timer = 周期性回调,ROS2 里做"循环驱动"的标准方式) ----
        self.last_time = self.get_clock().now()
        self.create_timer(0.02, self.update)          # 每 0.02s(=50Hz) 跑一次 update: 积分位姿+发 TF
        if self.use_serial:
            self.create_timer(0.02, self.send_cmd)    # 50Hz 把速度指令下发驱动板
            self._rx_buf = bytearray()                # 串口接收缓冲区(累积字节)
            # 串口读是阻塞的,不能在 ROS 回调里卡住主线程,所以开一个【守护线程】专门读。
            # daemon=True 表示主程序退出时这个线程自动结束。
            threading.Thread(target=self._rx_loop, daemon=True).start()

        mode = '真机(串口)' if self.use_serial else '仿真(无硬件)'
        self.get_logger().info(f'chassis_base 启动,模式: {mode}')

    # ---------- 串口 ----------
    def _open_serial(self):
        if serial is None:
            self.get_logger().error('未安装 pyserial,退回仿真模式。 pip install pyserial')
            self.use_serial = False
            return
        port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value
        try:
            self.ser = serial.Serial(port, baud, timeout=0.1)
            self.get_logger().info(f'已打开串口 {port} @ {baud}')
        except Exception as e:
            self.get_logger().error(f'打开串口失败 {port}: {e} —— 退回仿真模式')
            self.use_serial = False

    @staticmethod
    def _ramp(cur, tgt, max_step):
        # 斜坡(限速)函数: 不让速度"瞬间跳变",而是每周期最多变化 max_step,平滑逼近目标。
        # 为什么需要它? 电机/驱动板对阶跃指令响应会"先抖一下、反向冲一下",
        # 限速后启动平稳,这就是学姐说的"前进先后退"抖动的根治办法。
        # 把 cur 朝 tgt 移动, 单周期变化量不超过 max_step
        d = tgt - cur
        if d > max_step:
            return cur + max_step     # 还没到目标,只能往前挪 max_step
        if d < -max_step:
            return cur - max_step     # 反向同理
        return tgt                    # 差距已小于一步,直接到位

    def send_cmd(self):
        # 真机模式下,周期性把"目标速度"经斜坡平滑后,编码成串口帧下发驱动板。
        if self.ser is None:
            return                    # 仿真模式没开串口,直接返回
        dt = 0.02  # 与定时器周期一致(50Hz)
        # 实际下发速度 = 上一帧下发速度 朝 目标速度 每周期最多走 (加速度限幅 * dt) 这么大一步。
        # accel_lin*dt = 0.5*0.02 = 0.01 m/s 每帧,从 0 到 0.15 需约 15 帧=0.3s,正是注释里的"约 0.3s 到位"。
        self.sent_v = self._ramp(self.sent_v, self.tgt_v, self.accel_lin * dt)
        self.sent_w = self._ramp(self.sent_w, self.tgt_w, self.accel_ang * dt)
        try:
            # 调 protocol.encode_cmd 打包成 11 字节帧,通过串口写出去 -> 实体车动
            self.ser.write(protocol.encode_cmd(self.sent_v, self.sent_w))
        except Exception as e:
            self.get_logger().warn(f'串口写失败: {e}')

    def _rx_loop(self):
        # 后台线程: 不断从串口读字节,喂给协议解析器,把驱动板回传的【绝对位姿】存进状态。
        while rclpy.ok() and self.ser is not None:
            try:
                data = self.ser.read(64)              # 一次最多读 64 字节(非阻塞,超时 0.1s)
                if data:
                    self._rx_buf.extend(data)         # 追加到缓冲区
                    while True:
                        # 反复尝试从缓冲区解析帧(可能一次收到多帧)
                        res, self._rx_buf = protocol.parse_frame(self._rx_buf)
                        if res is None:
                            break                     # 字节不够一帧,等下次
                        # 板子回传的是【绝对位姿】(不是增量),数字孪生直接采用:
                        self.pose_x = res['x']                         # 绝对 x (m)
                        self.pose_y = res['y']                         # 绝对 y (m)
                        self.pose_th = math.radians(res['yaw'])        # 航向角 deg->rad
                        # 实测线速度由 vx/vy 合成(车可能打滑,用矢量长度表示真实速度大小)
                        self.cur_v = math.hypot(res['vx'], res['vy'])
                        # 角速度取陀螺仪 z 轴读数, deg/s -> rad/s
                        self.cur_w = math.radians(res['gyro_z'])
                        self.have_pose = True          # 标记"已收到真实位姿",update 里就会改用它
            except Exception as e:
                self.get_logger().warn(f'串口读失败: {e}')

    # ---------- 回调 ----------
    def on_cmd(self, msg: Twist):
        # 订阅 /cmd_vel 的回调: 键盘遥控(teleop)每次按键就发一条 Twist 过来。
        # 这里只做"记录目标",真正的运动在下发的 send_cmd / 积分的 update 里体现。
        self.tgt_v = msg.linear.x       # 目标线速度 (m/s),前进/后退
        self.tgt_w = msg.angular.z      # 目标角速度 (rad/s),左转/右转
        self.last_cmd_time = self.get_clock().now()   # 记下收到指令的时间,用于超时保护

    def update(self):
        # 50Hz 周期回调: 核心任务 = 由速度推算位姿(航位推算/dead reckoning) + 发布里程计/TF。
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9   # 距上次回调的真实时间(秒)
        self.last_time = now
        if dt <= 0.0:
            return

        # 指令超时保护: 超过 cmd_timeout 秒没收到新 /cmd_vel(比如遥控窗口失焦/断连),
        # 就把目标速度清零 —— 防止车"收不到停令却一直跑"失控。
        if (now - self.last_cmd_time).nanoseconds * 1e-9 > self.cmd_timeout:
            self.tgt_v = self.tgt_w = 0.0

        # 仿真模式: 没有真实编码器,直接把"目标速度"当作"实测速度"。
        if not self.use_serial:
            self.cur_v, self.cur_w = self.tgt_v, self.tgt_w

        v, w = self.cur_v, self.cur_w

        if self.use_serial and self.have_pose:
            # 真机 + 已收到回传: 用驱动板算好的【绝对位姿】,虚拟车 == 实车真实所在(数字孪生)。
            self.x, self.y, self.th = self.pose_x, self.pose_y, self.pose_th
        else:
            # 仿真(或串口还没回传): 用【运动学积分】自己推算位姿。
            # 这是差速底盘最经典的"航位推算"公式:
            #   车朝向 th 时,线速度 v 在 x/y 上的分量 = v*cos(th), v*sin(th)
            #   角速度 w 直接累加进朝向 th
            self.x += v * math.cos(self.th) * dt
            self.y += v * math.sin(self.th) * dt
            self.th += w * dt

        # 差速运动学反解: 把"整车速度(v,w)"拆成"左右轮线速度"。
        #   内侧轮(转弯圆心侧)慢、外侧轮快,差值 = w * 轮间距/2。
        v_l = v - w * self.wheel_sep / 2.0      # 左轮线速度
        v_r = v + w * self.wheel_sep / 2.0      # 右轮线速度
        # 轮转角 (rad) = 轮走过的路程 / 轮半径;路程 = 速度 * 时间。用于 RViz 轮子可视化。
        self.left_pos += (v_l / self.wheel_r) * dt
        self.right_pos += (v_r / self.wheel_r) * dt

        self._pub_odom(now, v, w)
        self._pub_joints(now)

    def _pub_odom(self, now, v, w):
        # 同时发布两样东西,二者配合才能让 RViz / 导航正确显示车的位置:
        #   1) TF 变换: 告诉系统 "base_footprint(车体) 在 odom(世界) 坐标系里的位姿"
        #   2) Odometry 消息: 位置 + 姿态 + 速度,导航/定位节点都消费它
        # TF: odom -> base_footprint
        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = self.odom_frame      # 父坐标系 = 世界(里程计原点)
        t.child_frame_id = self.base_frame       # 子坐标系 = 车体
        t.transform.translation.x = self.x       # 车体相对原点的平移
        t.transform.translation.y = self.y
        t.transform.rotation = yaw_to_quat(self.th)  # 朝向用四元数表示
        self.tf_bc.sendTransform(t)

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = yaw_to_quat(self.th)
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.odom_pub.publish(odom)

    def _pub_joints(self, now):
        # 发布左右轮关节角度,robot_state_publisher 据此驱动 URDF 里的轮子 mesh 转起来,
        # 让 RViz 里的虚拟车"轮子跟着动",视觉上更真实。
        js = JointState()
        js.header.stamp = now.to_msg()
        js.name = ['left_wheel_joint', 'right_wheel_joint']
        js.position = [self.left_pos, self.right_pos]
        self.js_pub.publish(js)


def main():
    rclpy.init()
    node = BaseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser is not None:
            node.ser.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
