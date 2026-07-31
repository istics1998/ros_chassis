"""底盘串口通信协议 —— 匹配 ros2-rtt 官方驱动板固件。

协议来源: rtt/ros2-rtt/src/uart_topic/uart_send_receive.py
(WHEELTEC / ros2-rtt 固件),已核对帧格式一致。

帧格式(小端 little-endian):
  下行(PC -> 驱动板) 速度指令,共 11 字节:
    [0..1]  0xAA 0x55      帧头
    [2..5]  float32        目标线速度 (m/s)
    [6..9]  float32        目标角速度 (rad/s)   (固件字段名 steer_angle,实为角速度)
    [10]    uint8          校验 = 前 10 字节求和 & 0xFF

  上行(驱动板 -> PC) 位姿反馈,共 35 字节:
    [0..1]  0xAA 0x55      帧头
    [2..33] 8 x float32:   x, y, vx, vy, gyro_z(dps), yaw(deg), pitch(deg), roll(deg)
    [34]    uint8          校验(固件不强制,这里也可选)

注意: 与旧占位协议(0x7B/0x7D + int32 v/w)完全不同。
上行回传的是驱动板算好的【绝对位姿 x/y/yaw】,不是轮速,
所以里程计直接用它,无需再积分。
"""
import struct

HEAD0 = 0xAA
HEAD1 = 0x55
HEAD = bytes([HEAD0, HEAD1])

DOWN_LEN = 11          # 下行帧长
UP_LEN = 35            # 上行帧长
UP_PAYLOAD = struct.Struct('<ffffffff')   # 上行 8 个 float32


def encode_cmd(v: float, w: float) -> bytes:
    """把线速度 v(m/s)、角速度 w(rad/s) 编码成下行 11 字节帧。"""
    frame = HEAD + struct.pack('<ff', float(v), float(w))
    checksum = sum(frame) & 0xFF
    return frame + bytes([checksum])


def parse_frame(buf: bytearray):
    """从缓冲区尽量解析一条上行帧。

    返回 (result_dict 或 None, 剩余缓冲区)。
    result_dict = {
        'x','y'      : 绝对位置 (m)
        'vx','vy'    : 速度 (m/s)
        'gyro_z'     : z 轴角速度 (deg/s)
        'yaw'        : 航向角 (deg)
        'pitch','roll': (deg)
    }
    """
    while len(buf) >= UP_LEN:
        # 找帧头 0xAA 0x55
        if buf[0] != HEAD0 or buf[1] != HEAD1:
            del buf[0]
            continue
        frame = bytes(buf[:UP_LEN])
        x, y, vx, vy, gyro_z, yaw, pitch, roll = UP_PAYLOAD.unpack(frame[2:34])
        del buf[:UP_LEN]
        return {
            'x': x, 'y': y,
            'vx': vx, 'vy': vy,
            'gyro_z': gyro_z,
            'yaw': yaw, 'pitch': pitch, 'roll': roll,
        }, buf
    return None, buf
