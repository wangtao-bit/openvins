#!/usr/bin/env python3
"""Read SC132GS exposure and sample stereo brightness without saving images."""
from functools import partial
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


# The replacement stereo pair has the opposite address assignment.
PORT_LAYOUTS = (
    ((6, '0x32'), (4, '0x33')),
    ((6, '0x33'), (4, '0x32')),
)
LINES_PER_SECOND = 84000
FRAMES = 60


def check_exposure():
    ports = []
    for port, bus in enumerate((6, 4)):
        status = Path(f'/sys/class/misc/port_{port}/status')
        cfg = dict(line.replace(' ', '').split(':', 1) for line in
                   (status / 'cfg').read_text().splitlines() if ':' in line)
        expected = {'sensor_name': 'sc132gs', 'bus_num': str(bus),
                    'mode': '1-LINEAR', 'lines_per_second': str(LINES_PER_SECOND), 'reg_width': '16'}
        if any(cfg.get(k) != v for k, v in expected.items()):
            sys.exit(f'端口 {port} 的传感器、总线或模式与此板不符，不访问 I²C。')
        ports.append((bus, cfg.get('sensor_addr', '').lower()))
    if tuple(ports) not in PORT_LAYOUTS:
        sys.exit(f'双目地址组合未验证 {ports}，不访问 I²C。')

    for port, (bus, addr) in enumerate(ports):
        # Set only the 16-bit register pointer, then read 0x3e00..0x3e02.
        data = subprocess.check_output(['/usr/sbin/i2ctransfer', '-y', str(bus),
                                        f'w2@{addr}', '0x3e', '0x00', 'r3'], timeout=2)
        hi, mid, lo = (int(x, 16) for x in data.split())
        lines = ((hi & 15) << 12) | (mid << 4) | (lo >> 4)
        print(f'端口 {port}（I²C {bus}, {addr}）：{lines} 行，曝光 {1000 * lines / LINES_PER_SECOND:.3f} ms')
        if lines != 84:
            sys.exit('曝光不是 1 ms，请检查相机启动日志。')


def sample(frames, msg):
    if len(frames) >= FRAMES:
        return
    if (msg.encoding not in ('mono8', '8UC1') or (msg.width, msg.height) != (1280, 640)
            or msg.step < msg.width or len(msg.data) != msg.step * msg.height):
        sys.exit('需要 1280×640 单通道双目原图。')
    image = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    frames.append(image[::5, :msg.width:5].copy())


def main():
    check_exposure()
    print('请保持相机和场景静止，正在采样双目亮度。')
    eyes = ([], [])
    rclpy.init()
    node = rclpy.create_node('sc132gs_brightness_check')
    try:
        for frames, topic in zip(eyes, ('/image_left_raw', '/image_right_raw')):
            node.create_subscription(Image, topic, partial(sample, frames), qos_profile_sensor_data)
        deadline = time.monotonic() + 8
        while min(map(len, eyes)) < FRAMES:
            if time.monotonic() > deadline:
                sys.exit(f'双目采样超时：左 {len(eyes[0])} 帧，右 {len(eyes[1])} 帧。')
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    check_exposure()
    for name, frames in zip(('左目', '右目'), eyes):
        pixels = np.stack(frames)
        centered = pixels.astype(np.float32)
        centered -= centered.mean(axis=(1, 2), keepdims=True)
        print(f'{name}：平均灰度 {pixels.mean():.1f}，暗部(<32) {(pixels < 32).mean():.1%}，'
              f'高光(>245) {(pixels > 245).mean():.1%}，静态波动 {np.median(centered.std(axis=0)):.2f}')


if __name__ == '__main__':
    main()
