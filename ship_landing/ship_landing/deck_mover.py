"""Move the boat's deck as a sea would: heave, roll and pitch.

Started by pad_sim.launch.py in the ship world. By hand:

    ros2 run ship_landing deck_mover --ros-args -p use_sim_time:=true -p sea:=moderate

Change the sea while it runs; the old motion dies away and the new one comes in:

    ros2 param set /deck_mover sea rough        calm, slight, moderate or rough, or one of the last
                                                three with _irregular on the end: moderate_irregular

An irregular sea is a different one for every value of the parameter sea_seed.

The node sends a speed to each of the boat's heave, roll and pitch joints and reads the
true joint positions back from Gazebo, which it uses only to keep them on the reference.
The motion itself is in deck_motion.py. It is prescribed: no water moves the boat.
"""
import math

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from ship_landing.deck_motion import SEA_NAMES, DeckMotion, describe_sea, pad_offset

PERIOD = 0.02            # s between commands
MAX_STEP = 0.1           # s, longest time step the motion is advanced by at once
STATE_MAX_AGE = 1.0      # s, older joint positions than this are not used
REPORT_EVERY = 10.0      # s between progress lines


class DeckMover(Node):
    def __init__(self):
        super().__init__('deck_mover')
        sea = str(self.declare_parameter('sea', 'calm').value)
        if sea not in SEA_NAMES:
            raise ValueError(f'sea must be one of {list(SEA_NAMES)}, not {sea!r}')
        self.sea = sea
        seed = int(self.declare_parameter('sea_seed', 1).value)      # which irregular sea; unused by the regular ones
        self.motion = DeckMotion(sea=sea, seed=seed)
        self.add_on_set_parameters_callback(self.on_parameters)
        self.pubs = [self.create_publisher(Float64, f'ship/cmd_vel_{axis}', 10) for axis in DeckMotion.AXES]
        self.create_subscription(JointState, 'moving_pad/joint_states', self.on_joint_state, 10)
        self.measured = None
        self.measured_at = None
        self.last_step = None
        self.last_report = None
        self.worst = 0.0             # largest gap between a joint and its reference since the last report
        self.create_timer(PERIOD, self.tick)
        self.get_logger().info(
            f'Sea: {describe_sea(sea)}' + (f', seed {seed}' if self.motion.irregular else '')
            + '. Waiting for simulation time.')

    def on_parameters(self, changes):
        for change in changes:
            if change.name == 'sea':
                if change.value not in SEA_NAMES:
                    return SetParametersResult(successful=False, reason=f'sea must be one of {list(SEA_NAMES)}')
                self.sea = change.value
                self.motion.set_sea(change.value)
                self.get_logger().info(f'Sea set to {describe_sea(change.value)}')
            elif change.name != 'use_sim_time':
                return SetParametersResult(successful=False, reason='only sea can be changed while running')
        return SetParametersResult(successful=True)

    def on_joint_state(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if all(axis in positions for axis in DeckMotion.AXES):
            self.measured = tuple(positions[axis] for axis in DeckMotion.AXES)
            self.measured_at = self.get_clock().now()

    def tick(self):
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return
        if self.last_step is None:
            self.last_step = self.last_report = now
            return
        dt = (now - self.last_step).nanoseconds * 1e-9
        self.last_step = now
        if dt <= 0.0:
            return
        measured = None
        if self.measured_at is not None and (now - self.measured_at).nanoseconds * 1e-9 < STATE_MAX_AGE:
            measured = self.measured
            self.worst = max(self.worst, abs(measured[0] - self.motion.reference[0]),
                             *(abs(measured[i] - self.motion.reference[i]) for i in (1, 2)))
        speeds = self.motion.step(min(dt, MAX_STEP), measured)
        self.publish(speeds)
        if (now - self.last_report).nanoseconds * 1e-9 >= REPORT_EVERY:
            self.last_report = now
            self.report(measured)

    def publish(self, speeds):
        for pub, speed in zip(self.pubs, speeds):
            pub.publish(Float64(data=float(speed)))

    def report(self, measured):
        if measured is None:
            self.get_logger().warn(
                'No heave, roll and pitch positions from Gazebo on moving_pad/joint_states. '
                'The deck is driven without feedback. Is the ship world running?')
            return
        if self.sea == 'calm' and self.motion.scale in (0.0, 1.0) and self.worst < 0.002:
            self.worst = 0.0
            return                       # nothing to say about a deck at rest
        heave, roll, pitch = measured
        _, port, up = pad_offset(heave, roll, pitch)
        self.get_logger().info(
            f'deck ({self.sea}): heave {heave:+.2f} m, roll {math.degrees(roll):+.1f} deg, '
            f'pitch {math.degrees(pitch):+.1f} deg; pad {up:+.2f} m up, {port:+.2f} m to port of its place; '
            f'furthest from the commanded motion in the last {REPORT_EVERY:.0f} s: '
            f'{self.worst:.3f} (m or rad)')
        self.worst = 0.0


def main():
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init()
    node = DeckMover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            for _ in range(3):
                node.publish((0.0, 0.0, 0.0))
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
