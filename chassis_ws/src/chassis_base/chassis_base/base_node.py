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
from geometry_msgs.msg import Twist, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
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
        self.declare_parameter('use_serial', False)
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('wheel_radius', 0.0325)
        self.declare_parameter('wheel_sep', 0.17)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('cmd_timeout', 0.5)  # 秒,超时无指令则停车
        # 速度斜坡: 每秒最多变化多少, 避免起步阶跃导致驱动板反向抖动
        self.declare_parameter('accel_lin', 0.5)    # m/s^2, 0.15m/s 约 0.3s 到位
        self.declare_parameter('accel_ang', 3.0)    # rad/s^2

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
            self._open_serial()

        # ---- 通信 ----
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.js_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.tf_bc = TransformBroadcaster(self)

        # ---- 定时器 ----
        self.last_time = self.get_clock().now()
        self.create_timer(0.02, self.update)          # 50Hz 里程/TF
        if self.use_serial:
            self.create_timer(0.02, self.send_cmd)    # 50Hz 下发
            self._rx_buf = bytearray()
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
        # 把 cur 朝 tgt 移动, 单周期变化量不超过 max_step
        d = tgt - cur
        if d > max_step:
            return cur + max_step
        if d < -max_step:
            return cur - max_step
        return tgt

    def send_cmd(self):
        if self.ser is None:
            return
        dt = 0.02  # 与定时器周期一致
        self.sent_v = self._ramp(self.sent_v, self.tgt_v, self.accel_lin * dt)
        self.sent_w = self._ramp(self.sent_w, self.tgt_w, self.accel_ang * dt)
        try:
            self.ser.write(protocol.encode_cmd(self.sent_v, self.sent_w))
        except Exception as e:
            self.get_logger().warn(f'串口写失败: {e}')

    def _rx_loop(self):
        while rclpy.ok() and self.ser is not None:
            try:
                data = self.ser.read(64)
                if data:
                    self._rx_buf.extend(data)
                    while True:
                        res, self._rx_buf = protocol.parse_frame(self._rx_buf)
                        if res is None:
                            break
                        # 板子回传绝对位姿: x/y (m), yaw (deg)
                        self.pose_x = res['x']
                        self.pose_y = res['y']
                        self.pose_th = math.radians(res['yaw'])
                        # 实测线速度由 vx/vy 合成,角速度取陀螺仪 z (deg/s -> rad/s)
                        self.cur_v = math.hypot(res['vx'], res['vy'])
                        self.cur_w = math.radians(res['gyro_z'])
                        self.have_pose = True
            except Exception as e:
                self.get_logger().warn(f'串口读失败: {e}')

    # ---------- 回调 ----------
    def on_cmd(self, msg: Twist):
        self.tgt_v = msg.linear.x
        self.tgt_w = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def update(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now
        if dt <= 0.0:
            return

        # 指令超时保护
        if (now - self.last_cmd_time).nanoseconds * 1e-9 > self.cmd_timeout:
            self.tgt_v = self.tgt_w = 0.0

        # 仿真模式:实测速度 = 目标速度
        if not self.use_serial:
            self.cur_v, self.cur_w = self.tgt_v, self.tgt_w

        v, w = self.cur_v, self.cur_w

        if self.use_serial and self.have_pose:
            # 数字孪生: 位姿直接采用驱动板回传的绝对值,虚拟车 = 实车真实所在
            self.x, self.y, self.th = self.pose_x, self.pose_y, self.pose_th
        else:
            # 仿真(或串口尚无回传): 积分推算位姿
            self.x += v * math.cos(self.th) * dt
            self.y += v * math.sin(self.th) * dt
            self.th += w * dt

        # 轮速 -> 轮转角(用于 RViz 里轮子转动),始终用当前 v/w 估算即可
        v_l = v - w * self.wheel_sep / 2.0
        v_r = v + w * self.wheel_sep / 2.0
        self.left_pos += (v_l / self.wheel_r) * dt
        self.right_pos += (v_r / self.wheel_r) * dt

        self._pub_odom(now, v, w)
        self._pub_joints(now)

    def _pub_odom(self, now, v, w):
        # TF: odom -> base_footprint
        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation = yaw_to_quat(self.th)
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
