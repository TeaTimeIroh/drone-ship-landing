#!/usr/bin/env python3
"""Print how noisy the inertial readings the autopilot publishes are, every few seconds.

For checking that sensors:=mild or harsh really reached the autopilot: nothing else in a
flight's records shows it. The autopilot publishes its accelerometer and gyro readings
(after its own filtering) on <prefix>/imu/experimental/data. Motor vibration only exists
while the motors run, so compare lines from the flight, not from the deck.

    python3 tools/sensor_check.py            until Ctrl+C; the trial scripts run it themselves

The noise is taken from the change between one reading and the next, so that the drone's
real motion, which is slow by comparison, does not count as noise.
"""
import math
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

EVERY = 5.0          # seconds of the autopilot's time per printed line


def jitter(values):
    """Standard deviation of the noise in a series, from its first differences."""
    if len(values) < 3:
        return float('nan')
    steps = [b - a for a, b in zip(values, values[1:])]
    mean = sum(steps) / len(steps)
    return math.sqrt(sum((s - mean) ** 2 for s in steps) / len(steps) / 2.0)


class SensorCheck(Node):

    def __init__(self):
        super().__init__('sensor_check')
        self.samples, self.start, self.subscription = [], None, None
        self.create_timer(1.0, self.find_topic)

    def find_topic(self):
        if self.subscription is not None:
            return
        for name, _ in self.get_topic_names_and_types():
            if name.endswith('/imu/experimental/data'):
                self.subscription = self.create_subscription(Imu, name, self.on_imu, qos_profile_sensor_data)
                print(f'# reading {name}', flush=True)
                print('# time s, readings, accelerometer noise m/s^2 (x y z), gyro noise deg/s (x y z), '
                      'mean acceleration m/s^2 (x y z)', flush=True)

    def on_imu(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        a, g = msg.linear_acceleration, msg.angular_velocity
        if self.start is None:
            self.start = stamp
        self.samples.append((a.x, a.y, a.z, g.x, g.y, g.z))
        if stamp - self.start < EVERY:
            return
        columns = list(zip(*self.samples))
        accel = ' '.join(f'{jitter(c):.3f}' for c in columns[:3])
        gyro = ' '.join(f'{math.degrees(jitter(c)):.3f}' for c in columns[3:])
        mean = ' '.join(f'{sum(c) / len(c):+.2f}' for c in columns[:3])
        print(f'{stamp:8.1f}, {len(self.samples):4d}, {accel}, {gyro}, {mean}', flush=True)
        self.samples, self.start = [], stamp


def main():
    rclpy.init()
    node = SensorCheck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
