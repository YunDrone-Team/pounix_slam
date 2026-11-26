#!/usr/bin/env python3
"""Exercise odometry output on a synthetic, stationary MID360 stream in an isolated DDS domain."""
import argparse
from collections import deque
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2


CLOUD = '/cloud_registered_1'
ODOM = '/Odometry_loc'
HIGH = '/Odometry_loc_high_freq'


def stamp(ns):
    return rclpy.time.Time(nanoseconds=ns).to_msg()


def room():
    positions = [i * 0.2 for i in range(-15, 16)]
    return [CustomPoint(x=float(x), y=float(y), z=float(z), reflectivity=25,
                        offset_time=i * 34000, line=i % 4)
            for i, (x, y, z) in enumerate(
              (xyz for a in positions for b in positions
               for xyz in ((4, a, b), (a, 5, b), (a, b, -1.7))))]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('backend', nargs='?', choices=['pointlio', 'fastlio'],
                   help='select an override; omit to exercise the real default')
    p.add_argument('--timeout', type=float, default=28)
    args = p.parse_args()
    # Never run this synthetic input alongside an operator's localization stack.
    if int(os.environ.get('ROS_DOMAIN_ID', '0')) < 80 or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise SystemExit('Set an isolated ROS_DOMAIN_ID >= 80 and ROS_LOCALHOST_ONLY=1')
    rclpy.init()
    node = rclpy.create_node('sunray_odometry_smoke')
    imu = node.create_publisher(Imu, '/livox/imu', 50)
    lidar = node.create_publisher(CustomMsg, '/livox/lidar', 5)
    counts = {topic: 0 for topic in (CLOUD, ODOM, HIGH)}
    stamps = {topic: deque(maxlen=300) for topic in counts}
    errors = []

    def received(topic, msg):
        if msg.header.frame_id != 'camera_init':
            errors.append((topic, 'unexpected frame'))
        ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if ns <= 0 or (stamps[topic] and ns <= stamps[topic][-1]):
            errors.append((topic, 'non-increasing timestamp'))
        if topic != CLOUD:
            pose = msg.pose.pose
            if not all(math.isfinite(x) for x in (pose.position.x, pose.position.y, pose.position.z,
                pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)):
                errors.append((topic, 'non-finite pose'))
        elif not msg.width or not msg.height:
            errors.append((topic, 'empty cloud'))
        stamps[topic].append(ns)
        counts[topic] += 1

    for topic in counts:
        node.create_subscription(PointCloud2 if topic == CLOUD else Odometry, topic,
                                 lambda msg, topic=topic: received(topic, msg), qos_profile_sensor_data)
    pts = room()
    launcher = Path(__file__).with_name('odometry_backend.py')
    with tempfile.TemporaryDirectory(prefix='sunray-smoke-') as tmp, tempfile.TemporaryFile() as logs:
        env = os.environ | {'SUNRAY_ODOM_RUNTIME_DIR': tmp,
                            'SUNRAY_ODOM_ENV_FILE': str(Path(tmp) / 'odometry.env')}
        env.pop('SUNRAY_ODOM_BACKEND', None)
        if args.backend:
            env['SUNRAY_ODOM_BACKEND'] = args.backend
        process = subprocess.Popen([sys.executable, str(launcher)], cwd=tmp, start_new_session=True,
                                   stdout=logs, stderr=logs, env=env)
        try:
            deadline = time.monotonic() + args.timeout
            next_imu = next_scan = time.monotonic()
            while time.monotonic() < deadline and min(counts.values()) < 8:
                if process.poll() is not None:
                    raise RuntimeError(f'launcher exited: {process.returncode}')
                now = time.monotonic()
                if now >= next_imu:
                    msg = Imu()
                    msg.header.stamp = stamp(time.time_ns())
                    msg.header.frame_id = 'livox_frame'
                    msg.linear_acceleration.z = 1.0
                    imu.publish(msg)
                    next_imu = max(next_imu + .005, now)
                if now >= next_scan:
                    ns = time.time_ns() - 100_000_000
                    msg = CustomMsg()
                    msg.header.stamp = stamp(ns)
                    msg.header.frame_id = 'livox_frame'
                    msg.timebase = ns
                    msg.points = pts
                    msg.point_num = len(pts)
                    lidar.publish(msg)
                    next_scan = max(next_scan + .10, now)
                rclpy.spin_once(node, timeout_sec=.001)
            expected = args.backend or 'pointlio'
            assert (Path(tmp) / 'producer.lock').read_text().strip() == expected
            print(expected, counts, flush=True)
            assert min(counts.values()) >= 8, 'missing odometry or registered cloud'
            assert not errors, errors[:4]
            for _ in range(2):
                end = time.monotonic() + 0.8
                before = counts[HIGH]
                while time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=.025)
                if _:
                    assert counts[HIGH] == before, 'high-rate output continued after input stopped'
            print('Topic, frame, timestamp and input-loss checks passed')
        except Exception:
            logs.seek(0)
            sys.stderr.write(logs.read().decode(errors='replace')[-9000:])
            raise
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
