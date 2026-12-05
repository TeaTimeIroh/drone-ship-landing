"""Blow on the drone: apply the wind's drag force to it in Gazebo.

Started by pad_sim.launch.py when wind:= is light or strong. The wind itself is in wind.py.

The force goes in through Gazebo's ApplyLinkWrench system, which the ship worlds load.
That system keeps every "persistent" force it is given until told to clear the ones on
an entity, and adds them up; it has no way to replace one. So the node takes turns
between two names for the same body, the model and its base link: it gives the new force
under one name and clears the old one under the other. Whatever order those two messages
arrive in, the force is at worst doubled or missing for a step or two, and a lost
message is put right at the next turn but one.

The drone's own velocity, which the drag depends on, is Gazebo's true one from /odometry.
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Entity, EntityWrench

from ship_landing.wind import LEVELS, Wind, describe, drag_force

PERIOD = 0.1             # s between changes of the force; gusts last seconds
REPORT_EVERY = 10.0      # s between progress lines
VELOCITY_MAX_AGE = 1.0   # s; with no newer velocity than this the drone is taken to stand still


class WindNode(Node):
    def __init__(self):
        super().__init__('wind')
        name = str(self.declare_parameter('wind', 'none').value)
        if name not in LEVELS:
            raise ValueError(f'wind must be one of {list(LEVELS)}, not {name!r}')
        self.from_deg = float(self.declare_parameter('wind_from', 60.0).value)
        seed = int(self.declare_parameter('wind_seed', 1).value)
        world = str(self.declare_parameter('world', 'ship').value)
        model = str(self.declare_parameter('model', 'iris').value)
        link = str(self.declare_parameter('link', 'base_link').value)
        self.wind = Wind(LEVELS[name], self.from_deg, seed)
        self.active = LEVELS[name].speed > 0.0
        self.names = [(model, Entity.MODEL), (f'{model}::{link}', Entity.LINK)]
        self.turn = 0
        self.set_pub = self.create_publisher(EntityWrench, f'/world/{world}/wrench/persistent', 10)
        self.clear_pub = self.create_publisher(Entity, f'/world/{world}/wrench/clear', 10)
        self.create_subscription(Odometry, '/odometry', self.on_odometry, qos_profile_sensor_data)
        self.velocity, self.velocity_at = (0.0, 0.0), None
        self.last, self.last_report = None, None
        self.sums, self.count, self.no_velocity = [0.0, 0.0, 0.0, 0.0], 0, False
        self.create_timer(PERIOD, self.tick)
        self.get_logger().info(f'Wind: {describe(name, self.from_deg)}, seed {seed}. Waiting for simulation time.')

    def on_odometry(self, msg):
        """Gazebo gives the velocity in the drone's own axes; turn it into east and north."""
        q, v = msg.pose.pose.orientation, msg.twist.twist.linear
        # Rotate (v.x, v.y, v.z) by the quaternion and keep the horizontal part.
        east = (1 - 2 * (q.y * q.y + q.z * q.z)) * v.x + 2 * (q.x * q.y - q.z * q.w) * v.y + 2 * (q.x * q.z + q.y * q.w) * v.z
        north = 2 * (q.x * q.y + q.z * q.w) * v.x + (1 - 2 * (q.x * q.x + q.z * q.z)) * v.y + 2 * (q.y * q.z - q.x * q.w) * v.z
        self.velocity, self.velocity_at = (east, north), self.now()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def tick(self):
        now = self.now()
        if not self.active or now <= 0.0:
            return
        dt = 0.0 if self.last is None else min(max(now - self.last, 0.0), 1.0)
        self.last = now
        air = self.wind.step(dt)
        fresh = self.velocity_at is not None and now - self.velocity_at < VELOCITY_MAX_AGE
        self.no_velocity = self.no_velocity or not fresh
        force = drag_force(air, self.velocity if fresh else (0.0, 0.0))
        self.apply(force)
        for i, value in enumerate((air[0], air[1], force[0], force[1])):
            self.sums[i] += value
        self.count += 1
        if self.last_report is None:
            self.last_report = now
        elif now - self.last_report >= REPORT_EVERY:
            self.report()
            self.last_report = now

    def apply(self, force):
        new, old = self.names[self.turn], self.names[1 - self.turn]
        self.turn = 1 - self.turn
        message = EntityWrench()
        message.entity.name, message.entity.type = new
        message.wrench.force.x, message.wrench.force.y = float(force[0]), float(force[1])
        self.set_pub.publish(message)
        clear = Entity()
        clear.name, clear.type = old
        self.clear_pub.publish(clear)

    def report(self):
        air_e, air_n, f_e, f_n = (s / self.count for s in self.sums)
        force = math.hypot(f_e, f_n)
        self.get_logger().info(
            f'wind over the last {REPORT_EVERY:.0f} s: {math.hypot(air_e, air_n):.1f} m/s on average '
            f'({air_e:+.1f} east, {air_n:+.1f} north); force on the drone {force:.2f} N on average '
            f'({f_e:+.2f} east, {f_n:+.2f} north), which a 1.5 kg drone holds by leaning about '
            f'{math.degrees(math.atan(force / (1.5 * 9.81))):.1f} deg'
            + ('; NO VELOCITY from /odometry for part of it, the drone was taken to stand still' if self.no_velocity else ''))
        self.sums, self.count, self.no_velocity = [0.0, 0.0, 0.0, 0.0], 0, False

    def stop(self):
        """Take the force off again (a later session may reuse the simulator)."""
        for name, kind in self.names:
            clear = Entity()
            clear.name, clear.type = name, kind
            self.clear_pub.publish(clear)


def main():
    rclpy.init()
    node = WindNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
