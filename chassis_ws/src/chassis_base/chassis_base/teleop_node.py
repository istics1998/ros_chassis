"""键盘遥控节点(自定义键位)。

  w        前进
  s        后退
  a / d    左右平移 (linear.y)  ⚠️ 差速底盘物理上无法平移,实车不动;
                                   仿真虚拟车可演示横移
  q / e    左转 / 右转 (angular.z)
  其它键/松开   停车

按住键持续动,一段时间没有按键(松开)自动停。Ctrl-C 退出。
终端窗口需保持焦点才能收到按键。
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
差速底盘键盘遥控
------------------------------
   q   w   e
   a   s   d
   w 前进 / s 后退
   a 左移 / d 右移 (仅仿真演示, 实车差速不平移)
   q 左转 / e 右转
   松开/其它键 = 停
------------------------------
   + / - : 加/减速    Ctrl-C 退出
"""

# 键 -> (vx, vy, wz) 方向系数
BINDINGS = {
    'w': (1.0, 0.0, 0.0),
    's': (-1.0, 0.0, 0.0),
    'a': (0.0, 1.0, 0.0),
    'd': (0.0, -1.0, 0.0),
    'q': (0.0, 0.0, 1.0),
    'e': (0.0, 0.0, -1.0),
}


def get_key(settings, timeout=0.1):
    tty.setraw(sys.stdin.fileno())
    r, _, _ = select.select([sys.stdin], [], [], timeout)
    key = sys.stdin.read(1) if r else ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


class TeleopNode(Node):
    def __init__(self):
        super().__init__('chassis_teleop')
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.declare_parameter('linear_speed', 0.3)   # m/s
        self.declare_parameter('angular_speed', 1.0)  # rad/s
        self.lin = self.get_parameter('linear_speed').value
        self.ang = self.get_parameter('angular_speed').value

    def send(self, vx, vy, wz):
        t = Twist()
        t.linear.x = vx * self.lin
        t.linear.y = vy * self.lin
        t.angular.z = wz * self.ang
        self.pub.publish(t)


def main():
    rclpy.init()
    node = TeleopNode()
    settings = termios.tcgetattr(sys.stdin)
    # 后台 spin 处理参数等
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    print(HELP)
    print(f'当前速度: 线速度 {node.lin:.2f} m/s, 角速度 {node.ang:.2f} rad/s')
    try:
        while rclpy.ok():
            key = get_key(settings)
            if key == '\x03':          # Ctrl-C
                break
            if key in BINDINGS:
                node.send(*BINDINGS[key])
            elif key in ('+', '='):
                node.lin *= 1.1; node.ang *= 1.1
                print(f'加速 -> 线 {node.lin:.2f} 角 {node.ang:.2f}')
            elif key in ('-', '_'):
                node.lin *= 0.9; node.ang *= 0.9
                print(f'减速 -> 线 {node.lin:.2f} 角 {node.ang:.2f}')
            else:
                node.send(0.0, 0.0, 0.0)   # 松开/其它键 = 停
    except KeyboardInterrupt:
        pass
    finally:
        node.send(0.0, 0.0, 0.0)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
