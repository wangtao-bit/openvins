"""Short-lived X5 startup probe. Keep only timestamps, never record images."""
from collections import deque
from functools import partial
import subprocess
import sys
import time


REQUIRED = 10
MS = 1_000_000


class StereoCheck:
    def __init__(self):
        self.count = [0, 0]
        self.pending = [deque(maxlen=8), deque(maxlen=8)]
        self.previous = [0, 0]
        self.streak = 0
        self.reason = '等待左右目图像'

    def receive(self, eye, msg):
        self.count[eye] += 1
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        name = ('左目', '右目')[eye]
        if ((msg.width, msg.height) != (1280, 640) or msg.encoding not in ('mono8', '8UC1')
                or msg.step < msg.width or len(msg.data) != msg.step * msg.height):
            self.reason = f'{name}图像格式异常：{msg.width}×{msg.height} {msg.encoding}，{len(msg.data)} 字节'
        elif abs(time.time_ns() - stamp) > 500 * MS:
            self.reason = f'{name}图像时间戳与板端时间相差超过 500 ms'
        elif len(set(msg.data[::503])) == 1:
            self.reason = f'{name}图像采样像素全部相同'
        else:
            gap = stamp - self.previous[eye]
            if self.previous[eye] and not 20 * MS <= gap <= 50 * MS:
                self.streak = 0
                self.reason = f'{name}帧间隔异常：{gap / MS:.2f} ms'
                for queue in self.pending:
                    queue.clear()
            self.previous[eye] = stamp
            self.pending[eye].append(stamp)
            left, right = self.pending
            while left and right:
                skew = left[0] - right[0]
                if abs(skew) > MS:  # Same limit as ordered stereo in ROS2Visualizer.
                    self.streak = 0
                    self.reason = f'左右目时间差 {abs(skew) / MS:.2f} ms，超过 1 ms'
                    (left if skew < 0 else right).popleft()
                    continue
                left.popleft()
                right.popleft()
                self.streak += 1
            return

        self.streak = 0
        for queue in self.pending:
            queue.clear()

    def summary(self):
        return f'左目 {self.count[0]} 帧，右目 {self.count[1]} 帧，连续同步 {self.streak}/{REQUIRED} 对'


def main():
    import rclpy
    from sensor_msgs.msg import Image

    rclpy.init()
    node = rclpy.create_node('x5_stereo_startup_check')
    try:
        check = StereoCheck()
        for eye, topic in enumerate(('/image_left_raw', '/image_right_raw')):
            node.create_subscription(Image, topic, partial(check.receive, eye), 8)
        deadline = time.monotonic() + 20
        next_poll = 0
        while time.monotonic() < deadline:
            if time.monotonic() >= next_poll:
                if subprocess.call(['systemctl', '--user', 'is-active', '--quiet', 'x5-stereo-camera.service']):
                    sys.exit(f'相机服务已退出：{check.summary()}')
                next_poll = time.monotonic() + 0.5
            rclpy.spin_once(node, timeout_sec=0.1)
            if check.streak >= REQUIRED:
                print(f'双目检查通过：{check.summary()}')
                return
        sys.exit(f'双目检查超时：{check.summary()}，{check.reason}')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
