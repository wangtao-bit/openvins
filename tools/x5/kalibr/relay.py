#!/usr/bin/env python3
"""Publish lossless mono PNGs for recording on the PC, retaining camera headers."""
import cv2
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, CompressedImage


def main():
    cv2.setNumThreads(1)
    rclpy.init()
    node = rclpy.create_node('x5_kalibr_png_relay')
    qos = QoSProfile(depth=4, reliability=ReliabilityPolicy.RELIABLE)

    def publish(msg, publisher):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if ((stamp * 30 + 500_000_000) // 1_000_000_000) % 3:
            return
        if (msg.width, msg.height, msg.encoding) != (1280, 640, 'bgr8'):
            raise ValueError('Unexpected camera configuration')
        image = np.ndarray((msg.height, msg.width, 3), dtype=np.uint8, buffer=msg.data,
                           strides=(msg.step, 3, 1))
        ok, png = cv2.imencode('.png', cv2.cvtColor(image, cv2.COLOR_BGR2GRAY),
                               [cv2.IMWRITE_PNG_COMPRESSION, 1])
        if not ok:
            raise RuntimeError('PNG encoding failed')
        output = CompressedImage(header=msg.header, format='mono8; png compressed')
        output.data.frombytes(png.tobytes())
        publisher.publish(output)

    for side in ('left', 'right'):
        out = node.create_publisher(CompressedImage, f'/kalibr/{side}/compressed', qos)
        node.create_subscription(Image, f'/image_{side}_raw', lambda msg, p=out: publish(msg, p), qos)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
