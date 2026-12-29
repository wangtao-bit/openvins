"""Run in ROS 2 Humble with python3 -m unittest discover -s tools/x5/realtime."""
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import record_to_pc as pc


class StreamTest(unittest.TestCase):
    def read(self, data):
        r, w = os.pipe()
        with os.fdopen(w, 'wb') as sender:
            sender.write(data)
        with os.fdopen(r, 'rb') as reader:
            return list(pc.receive(reader.fileno(), lambda: None))

    def test_mixed_stream(self):
        messages = [(2, b'imu', 9), (0, b'left', 11), (2, b'imu', 13), (1, b'right', 15)]
        wire = b''.join(pc.HEADER.pack(i, len(data), stamp) + data for i, data, stamp in messages)
        self.assertEqual(self.read(wire), messages)

    def test_truncated_packet(self):
        packet = pc.HEADER.pack(1, 2, 33) + b'ab'
        for n in range(1, len(packet)):
            with self.subTest(n=n), self.assertRaises(EOFError):
                self.read(packet[:n])

    def test_invalid_header(self):
        for fields in [(3, 50, 11), (4, 50, 11), (1, 0, 11), (2, 2 * pc.MIB + 1, 11), (1, 1, -1)]:
            with self.subTest(fields=fields), self.assertRaises(ValueError):
                self.read(pc.HEADER.pack(*fields))

    def test_raw_order(self):
        self.assertEqual(list(pc.TOPICS), ['/image_left_raw', '/image_right_raw', '/fmu/out/sensor_combined'])
        self.assertEqual(pc.topics(True), list(pc.TOPICS.items()))
        self.assertEqual(pc.topics(False)[2:], pc.topics(True)[2:])

    def test_only_starts_sensor_stream(self):
        for raw, mode in [(False, 'jpeg'), (True, 'raw')]:
            with self.subTest(mode=mode), patch.dict(os.environ, X5_RELEASE='/mock'), \
                 patch.object(pc.subprocess, 'Popen') as popen, patch.object(pc.signal, 'signal'), \
                 patch.object(pc, 'read_exact', return_value=pc.MAGIC), patch.object(pc, 'open_bag'), \
                 patch.object(pc, 'receive', return_value=[]):
                # Even with no publishers there must be no attempt to launch anything else.
                with self.assertRaisesRegex(RuntimeError, '缺少数据'):
                    pc.capture(Path('/tmp/bag'), raw, None)
                popen.assert_called_once()
                self.assertEqual(popen.call_args.args[0][-1], '/mock/record-long _stream ' + mode)


class BagTest(unittest.TestCase):
    def test_decode_keeps_sensor_timestamps_and_drops_legacy_pose(self):
        import cv2
        import numpy as np
        import rosbag2_py as bag
        from rclpy.serialization import deserialize_message, serialize_message
        from sensor_msgs.msg import CompressedImage, Image

        msg = CompressedImage(format='mono8; jpeg compressed mono8')
        msg.header.frame_id = 'stereo'
        msg.header.stamp.sec, msg.header.stamp.nanosec = 15, 321
        gray = np.arange(640 * 1280, dtype=np.uint8).reshape(640, 1280)
        ok, encoded = cv2.imencode('.jpg', gray)
        self.assertTrue(ok)
        msg.data.frombytes(encoded.tobytes())
        data = serialize_message(msg)
        # Non-image CDRs are opaque to the host and need no local px4_msgs.
        values = [data, data, b'imu', b'pose']
        with TemporaryDirectory() as d:
            src, dest = Path(d) / 'bag', Path(d) / 'decoded'
            streams = pc.topics(False) + [('/xingji/odomimu', 'nav_msgs/msg/Odometry')]
            with pc.open_bag(src, streams) as writer:
                for i, (name, _) in enumerate(streams):
                    writer.write(name, values[i], 21_000_000_000 + i)
            with patch.object(pc, 'MIN_FREE', 0):
                pc.decode_bag(src, dest)
            reader = bag.SequentialReader()
            reader.open(bag.StorageOptions(uri=str(dest), storage_id='sqlite3'), bag.ConverterOptions('', ''))
            self.assertEqual({topic.name for topic in reader.get_all_topics_and_types()}, set(pc.TOPICS))
            for i, name in enumerate(pc.TOPICS):
                topic, payload, stamp = reader.read_next()
                self.assertEqual((topic, stamp), (name, 21_000_000_000 + i))
                if i < 2:
                    image = deserialize_message(payload, Image)
                    self.assertEqual(image.header, msg.header)
                    self.assertEqual((image.encoding, image.step), ('mono8', 1280))
                    self.assertEqual(image.data.tobytes(), cv2.imdecode(encoded, cv2.IMREAD_GRAYSCALE).tobytes())
                else:
                    self.assertEqual(payload, values[i])
            self.assertFalse(reader.has_next())


if __name__ == '__main__':
    unittest.main()
