"""WASD 键盘遥控 —— 按住持续动,松开自动停。

键位:
  w 前进   s 后退   a 左转   d 右转
  (可组合: w+a 边前进边左转)
  空格 / k : 立即停
  q : 退出

原理: 终端无法直接检测松键。按住某键时系统会【自动重复】该键,
      每次读到键就刷新目标速度与时间戳; 一旦 release_timeout 秒内
      没有任何按键(松手), 定时器把速度清零 —— 即"无指令停"。

参数:
  speed        (m/s)   默认 0.15  前进/后退线速度
  turn         (rad/s) 默认 0.8   转向角速度
  release_timeout (s)  默认 0.25  多久无按键则停
"""
import sys
import termios
import tty
import select
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


HELP = """
==== WASD 底盘遥控 ====
  w 前进    s 后退
  a 左转    d 右转     (w+a 等可组合)
  空格/k 停     q 退出
按住持续动,松开自动停。此窗口需保持焦点。
"""

# 每个键 -> (线速度系数, 角速度系数)
KEYMAP = {
    'w': (1.0, 0.0),
    's': (-1.0, 0.0),
    'a': (0.0, 1.0),
    'd': (0.0, -1.0),
}


class TeleopWASD(Node):
    def __init__(self):
        super().__init__('teleop_wasd')
        self.declare_parameter('speed', 0.15)
        self.declare_parameter('turn', 0.8)
        self.declare_parameter('release_timeout', 0.25)
        self.speed = self.get_parameter('speed').value
        self.turn = self.get_parameter('turn').value
        self.release_timeout = self.get_parameter('release_timeout').value

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self.lin = 0.0
        self.ang = 0.0
        self.ticks_since_key = 0          # 距上次按键的定时器周期数
        self.timer_period = 0.05          # 20Hz 发布
        self.timeout_ticks = max(1, int(self.release_timeout / self.timer_period))
        self.create_timer(self.timer_period, self.on_timer)

        self._running = True
        threading.Thread(target=self._read_loop, daemon=True).start()
        self.get_logger().info(HELP)

    def on_timer(self):
        # 超时无按键 -> 停
        self.ticks_since_key += 1
        if self.ticks_since_key >= self.timeout_ticks:
            self.lin = 0.0
            self.ang = 0.0
        t = Twist()
        t.linear.x = self.lin
        t.angular.z = self.ang
        self.pub.publish(t)

    def _read_loop(self):
        if not sys.stdin.isatty():
            self.get_logger().error(
                '标准输入不是终端,无法读键盘。请在真实终端窗口里运行本节点'
                '(桌面快捷方式已是如此),不要用管道/重定向。')
            return
        settings = termios.tcgetattr(sys.stdin)
        try:
            tty.setcbreak(sys.stdin.fileno())
            while self._running and rclpy.ok():
                # 0.1s 内有输入就读一个字符
                r, _, _ = select.select([sys.stdin], [], [], 0.1)
                if not r:
                    continue
                key = sys.stdin.read(1).lower()
                if key == 'q':
                    self._running = False
                    rclpy.shutdown()
                    break
                if key in (' ', 'k'):
                    self.lin = self.ang = 0.0
                    self.ticks_since_key = 0
                    continue
                if key in KEYMAP:
                    kl, ka = KEYMAP[key]
                    self.lin = kl * self.speed
                    self.ang = ka * self.turn
                    self.ticks_since_key = 0
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


def main():
    rclpy.init()
    node = TeleopWASD()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # 退出前发一条停车
        try:
            node.pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
