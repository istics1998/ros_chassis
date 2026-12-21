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

# ---- 帧头与帧长常量 ----
# 串口是"字节流",没有消息边界,所以双方约定固定帧头(0xAA 0x55)来识别一帧的开始。
HEAD0 = 0xAA
HEAD1 = 0x55
HEAD = bytes([HEAD0, HEAD1])

DOWN_LEN = 11          # 下行帧长(电脑 -> 驱动板)
UP_LEN = 35            # 上行帧长(驱动板 -> 电脑)
# struct.Struct 预编译格式串,比每次 struct.unpack 更快。
# '<' = 小端(little-endian,低位字节在前,和 x86/ARM 一致,务必与固件一致!);
# 8 个 'f' = 8 个 float32,对应上行帧里 x,y,vx,vy,gyro_z,yaw,pitch,roll。
UP_PAYLOAD = struct.Struct('<ffffffff')


def encode_cmd(v: float, w: float) -> bytes:
    """把线速度 v(m/s)、角速度 w(rad/s) 编码成下行 11 字节帧。

    帧结构: [AA 55] [v:float32] [w:float32] [校验:uint8]
    返回的是可直接 ser.write() 的 bytes。
    """
    # 拼帧头 + 两个 float32(小端)。float(v) 防止传入 numpy 类型时打包报错。
    frame = HEAD + struct.pack('<ff', float(v), float(w))
    # 校验和: 前 10 字节逐字节累加,只保留低 8 位(& 0xFF)。
    # 驱动板收到后会重算一遍,不一致就丢弃 —— 防止串口噪声导致错帧。
    checksum = sum(frame) & 0xFF
    return frame + bytes([checksum])


def parse_frame(buf: bytearray):
    """从接收缓冲区里尽量解析出【一条】上行帧(串口读取是累积的,可能含半帧/多帧)。

    这是一个"流式解析"函数,核心思想:
      - 缓冲区里不一定恰好是一整帧,所以要循环检查长度够不够;
      - 找到帧头才认为是一帧开始,否则丢掉当前首字节(丢弃垃圾/错位数据);
      - 解析成功后把这一帧从缓冲区删掉,剩下部分留给下一次调用。

    返回 (result_dict 或 None, 剩余缓冲区):
      - 解析成功 -> (dict, 剩余 buf)
      - 数据还不够一帧 -> (None, 原 buf), 调用方应继续 read 更多字节后再试
    result_dict 字段含义:
        'x','y'      : 驱动板算好的【绝对位置】(m) —— 数字孪生直接用,无需积分
        'vx','vy'    : 速度分量 (m/s)
        'gyro_z'     : z 轴角速度 (deg/s) —— 来自陀螺仪
        'yaw'        : 航向角 (deg)
        'pitch','roll': 俯仰/横滚 (deg)
    """
    while len(buf) >= UP_LEN:           # 至少要攒够一整帧才开始解析
        # 找帧头 0xAA 0x55。串口流里可能夹着噪声,必须从帧头起才可靠。
        if buf[0] != HEAD0 or buf[1] != HEAD1:
            del buf[0]                  # 首字节不对,当作垃圾丢弃,滑动窗口继续找
            continue
        frame = bytes(buf[:UP_LEN])     # 取出一整帧(前 35 字节)
        # 跳过 [0..1] 帧头,从 [2..33] 解包 8 个 float32。
        x, y, vx, vy, gyro_z, yaw, pitch, roll = UP_PAYLOAD.unpack(frame[2:34])
        del buf[:UP_LEN]                # 消费掉这一帧,缓冲区前移
        return {
            'x': x, 'y': y,
            'vx': vx, 'vy': vy,
            'gyro_z': gyro_z,
            'yaw': yaw, 'pitch': pitch, 'roll': roll,
        }, buf
    return None, buf                    # 字节不够,等更多数据
