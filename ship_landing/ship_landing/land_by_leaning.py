"""Land on the pad, static or moving, steering by lean angle with the camera as the only guide.

Needs a simulator running:

    ros2 run ship_landing land_by_leaning --ros-args -p use_sim_time:=true -p output:=results/lean_landing

The drone takes off as usual. Once the camera tracker has the pad and the autopilot
confirms it is taking our stick positions, the node switches to ALT_HOLD and from
there to the pad everything is done with three sticks (lean_landing.py): lean left
or right, lean forward or back, and throttle for the way down. The autopilot keeps
the drone level and its height steady and is not asked where it is or how fast it
moves. On the pad the throttle stick goes to the bottom and the motors are stopped.

Afterwards the pad is stopped and the true touchdown position is read from Gazebo.
If the pad is lost for good on the way down, the node goes back to GUIDED, returns
to where it took off and lands there.

In a sea (pad_sim.launch.py world:=ship sea:=moderate) add -p deck_aware:=true. The
landing then waits above the top of the deck's swing, learns the deck's motion for
half a minute, and commits at a moment chosen so that it meets the deck low in its
swing and moving slowly (lean_landing.py, deck_prediction.py). The drone's own height
for this is the autopilot's, which needs no GPS.

On the boat (pad_sim.launch.py world:=ship) add

    -p pad_x:=0.0 -p pad_y:=0.0 -p pad_z:=0.0 -p ship_speed:=2.0

The drone then takes off from the pad while the boat is at rest, holds over it, gets
the boat under way at that speed, follows it for `cruise_time` seconds and lands. Where
it "took off" is open water by then, so a landing given up ends in the sea.
"""
import math
from collections import deque

from ardupilot_msgs.srv import ArmMotors, ModeSwitch
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter

from ship_landing.flight_base import LAND, run
from ship_landing.ground_truth import gz_model_pose
from ship_landing.hold_over_pad import HoldOverPad
from ship_landing.deck_motion import deck_tilt, to_deck_frame
from ship_landing.deck_prediction import DeckPredictor
from ship_landing.lean_landing import LandingParams, LeanLander, deck_sample_weight
from ship_landing.levelling import heading

DISARM_RETRY = 0.4          # s between requests to stop the motors
LAND_MODE_AFTER = 10.0      # s on the pad after which the autopilot's own LAND mode is asked to finish
PAD_STOP_TIME = 5.0         # s for the pad to come to rest before measuring
PAD_ACCEL = 0.25            # m/s^2, how quickly pad_mover changes the pad's or the boat's speed
PAD_HALF = 0.625            # m, half the pad's side


class LandByLeaning(HoldOverPad):
    STATE_TIMEOUT = dict(HoldOverPad.STATE_TIMEOUT, HOLD=450.0)

    def __init__(self, name='land_by_leaning'):
        super().__init__(name)
        # A deck that moves up and down: time the touchdown (see lean_landing.py). `time_touchdown`
        # false keeps everything else and commits as soon as centred, for comparison.
        self.deck_aware = bool(self.declare_parameter('deck_aware', False).value)
        self.time_touchdown = bool(self.declare_parameter('time_touchdown', True).value)
        self.predictor = DeckPredictor()
        self.own_heights = deque(maxlen=200)     # (time, the autopilot's height), about 4 s
        self.truth = deque(maxlen=400)           # true gap, pad height and offset; for the records only
        self.lander = self.new_lander()
        self.lander_state = self.lander.state
        # The boat: 0 leaves whatever carries the pad alone; above 0 the node gets it under way itself.
        self.ship_speed = float(self.declare_parameter('ship_speed', 0.0).value)
        self.cruise_time = float(self.declare_parameter('cruise_time', 5.0).value)
        self.stage = 'settle' if self.ship_speed > 0.0 else 'land'
        self.stage_since = None
        self.settled_since = None
        self.landing_started = None
        self.contact_since = None
        self.next_disarm = None
        self.stop_delay = None
        self.used_land_mode = False
        self.pad_stop_sent = False
        self.measure_at = None
        self.result = None
        self.pad_history = deque(maxlen=40)      # (time, east, north) of the pad's true slide, for the records only
        self.pad_velocity_at_commit = None
        self.contact = None
        self.pad_param_cli = self.create_client(SetParameters, 'pad_mover/set_parameters')

    def new_lander(self):
        return LeanLander(LandingParams(hold=self.hold.params, time_touchdown=self.time_touchdown))

    # ---- the drone's own height, and the deck's ---------------------------------------------

    def on_pose(self, msg):
        super().on_pose(msg)
        if self.alt is not None:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.own_heights.append((stamp, self.alt))

    def own_height_at(self, stamp):
        """The autopilot's height at an earlier moment, or None if that is too long ago."""
        previous = None
        for entry in reversed(self.own_heights):
            if entry[0] <= stamp:
                if previous is None:
                    return entry[1] if stamp - entry[0] < 0.2 else None
                w = (stamp - entry[0]) / (previous[0] - entry[0])
                return entry[1] + w * (previous[1] - entry[1])
            previous = entry
        return None

    def own_climb(self):
        """The drone's own rate of climb over the last 0.4 s, m/s."""
        if len(self.own_heights) < 2:
            return 0.0
        last = self.own_heights[-1]
        first = next((h for h in self.own_heights if last[0] - h[0] <= 0.4), self.own_heights[0])
        return (last[1] - first[1]) / (last[0] - first[0]) if last[0] - first[0] > 0.1 else 0.0

    def on_pad(self, msg):
        super().on_pad(msg)
        if not self.deck_aware or self.sighting is None:
            return
        stamp, gap = self.sighting
        weight, own = deck_sample_weight(gap), self.own_height_at(stamp)
        if weight is not None and own is not None:
            # The pad's height in the autopilot's reference: the drone's own height then,
            # less the range the camera gave at that same moment.
            self.predictor.add(stamp, own - gap, weight)

    def on_truth(self, msg):
        super().on_truth(msg)
        p, pad = msg.pose.pose.position, self.true_pad()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.truth.append((stamp, p.z - pad[2], pad[2], (p.x - pad[0], p.y - pad[1], p.z - pad[2]), self.deck))

    def true_rates(self, span=0.25):
        """(how fast the drone and the pad are closing, the pad's own rate of climb), from Gazebo."""
        if len(self.truth) < 2:
            return None, None
        last = self.truth[-1]
        first = next((h for h in self.truth if last[0] - h[0] <= span), self.truth[0])
        dt = last[0] - first[0]
        if dt < 0.05:
            return None, None
        return (first[1] - last[1]) / dt, (last[2] - first[2]) / dt

    def on_pad_joints(self, msg):
        super().on_pad_joints(msg)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if not self.pad_history or stamp - self.pad_history[-1][0] >= 0.02:
            self.pad_history.append((stamp,) + tuple(self.pad_joints))

    def true_pad_velocity(self):
        """The pad's true velocity over the last 0.3 s or so. For the records; the landing does not use it."""
        if len(self.pad_history) < 2:
            return None
        last = self.pad_history[-1]
        first = next((h for h in self.pad_history if last[0] - h[0] <= 0.3), self.pad_history[0])
        if last[0] - first[0] < 0.05:
            return (0.0, 0.0)
        return ((last[1] - first[1]) / (last[0] - first[0]), (last[2] - first[2]) / (last[0] - first[0]))

    # ---- steering: called twenty times a second while in the 'hold' phase -----------------

    def steer(self, now):
        if self.stage != 'land':
            return self.before_landing(now)
        lander = self.lander
        if self.deck_aware and self.alt is not None:
            sticks = lander.update(now, self.track, heading(self.attitude), self.alt, self.own_climb(), self.predictor)
        else:
            sticks = lander.update(now, self.track, heading(self.attitude))
        self.command = self.hold.command(self.track, heading(self.attitude)) if lander.state not in (
            'CONTACT', 'FAILED', 'CLIMB') else None
        if lander.state != self.lander_state:
            why = f' ({lander.reason})' if lander.reason else ''
            self.get_logger().info(f'landing: {self.lander_state} -> {lander.state}{why} | {self.describe()}')
            self.lander_state = lander.state
            if lander.state == 'COMMIT':
                self.pad_velocity_at_commit = self.true_pad_velocity()
                if lander.planned_meeting:
                    self.get_logger().info(
                        f'Committing to meet the deck in {lander.planned_meeting[0]:.1f} s, when it should be '
                        f'moving at {lander.planned_meeting[1]:+.2f} m/s; it goes {self.predictor.swing():.2f} m '
                        'either side of its mean')
            elif lander.state == 'CONTACT':
                if lander.touched_early:
                    self.get_logger().warn('The drone reached the pad before it meant to commit')
                closing, deck_rate = self.true_rates()
                self.contact = {'time': now, 'pad_velocity': self.true_pad_velocity(),
                                'estimated_offset': tuple(self.track.position),
                                'touch_speed': closing, 'deck_rate': deck_rate,
                                'deck_tilt': math.degrees(deck_tilt(self.deck[1], self.deck[2]))}
                if self.deck_aware and closing is not None:
                    self.get_logger().info(
                        f'At contact (Gazebo): closing at {closing:.2f} m/s, the deck moving at {deck_rate:+.2f} m/s '
                        f'and tilted {self.contact["deck_tilt"]:.1f} deg')
        return (sticks.roll, sticks.pitch, sticks.throttle)

    def before_landing(self, now):
        """On the boat: hold over the pad, get the boat under way, follow it for a while."""
        track = self.track
        if track.age(now) > 1.0 or not track.ready:
            self.command = None
            return (0.0, 0.0, 0.0)
        self.command = self.hold.command(track, heading(self.attitude))
        if self.stage_since is None:
            self.stage_since = now
        if self.stage == 'settle':
            steady = math.hypot(*track.position) < 0.3 and track.speed() < 0.3
            if not steady:
                self.settled_since = None
            elif self.settled_since is None:
                self.settled_since = now
            elif now - self.settled_since >= 2.0 and self.set_pad_speed(self.ship_speed):
                self.get_logger().info(
                    f'Holding over the pad; the boat gets under way to {self.ship_speed:.1f} m/s | {self.describe()}')
                self.stage, self.stage_since = 'depart', now
        elif now - self.stage_since >= self.ship_speed / PAD_ACCEL + self.cruise_time:
            self.get_logger().info(f'The boat is at speed; starting the landing | {self.describe()}')
            self.stage, self.stage_since = 'land', now
            self.landing_started = now
        return (self.command.roll_stick, self.command.pitch_stick, 0.0)

    def landing_label(self):
        if self.phase != 'hold':
            return self.phase
        return self.lander.state if self.stage == 'land' else self.stage

    def describe(self):
        track = self.track
        if track.height is None:
            return 'pad not tracked'
        return (f'pad {track.position[0]:+.2f} m east, {track.position[1]:+.2f} m north, '
                f'{track.height:.2f} m below the drone, relative speed {track.speed():.2f} m/s, '
                f'climbing {track.climb:+.2f} m/s')

    # ---- supervision: called ten times a second -------------------------------------------

    def watch(self, seconds, elapsed, now):
        state = self.lander.state if self.stage == 'land' else self.stage
        if self.stage != 'land' and self.track.age(seconds) > 3.0:
            self.abort('The pad was not seen for 3 s while following the boat', seconds)
        elif state == 'FAILED':
            self.abort(f'Landing given up: {self.lander.reason}', seconds)
        elif state == 'CONTACT':
            self.contact_since = seconds
            self.next_phase('contact', seconds)
        elif elapsed > (360.0 if self.deck_aware else 240.0):
            self.abort('No landing in the time allowed', seconds)
        elif math.hypot(*self.track.position) > 8.0:
            self.abort('The pad is more than 8 m away', seconds)
        elif int(elapsed / 3.0) != int((elapsed - 0.1) / 3.0):
            self.get_logger().info(f'landing: {state} | {self.describe()}')

    def extra_phase(self, seconds, elapsed, now):
        if self.phase == 'contact':
            self.wait_for_motors(seconds, elapsed, now)
            return True
        if self.phase == 'measure':
            self.measure(seconds, elapsed, now)
            return True
        return False

    def wait_for_motors(self, seconds, elapsed, now):
        """On the pad: sticks level, throttle at the bottom, and ask for the motors to stop until they do."""
        sticks = self.lander.contact_sticks(seconds)
        self.send_sticks(sticks.roll, sticks.pitch, sticks.throttle)
        if self.armed is False:
            self.stop_delay = elapsed
            self.get_logger().info(f'Motors stopped on the pad after {elapsed:.1f} s of contact')
            self.next_phase('measure', seconds)
            return
        if elapsed > LAND_MODE_AFTER and not self.used_land_mode:
            self.get_logger().warn('The autopilot has not accepted the landing; asking its LAND mode to finish')
            self.used_land_mode = True
        if self.used_land_mode:
            if self.mode != LAND:
                self.call(self.mode_cli, ModeSwitch.Request(mode=LAND))
            return
        if self.pending is None and self.next_disarm is not None and seconds < self.next_disarm:
            return
        reply = self.call(self.arm_cli, ArmMotors.Request(arm=False))
        if reply is not None:
            self.next_disarm = seconds + DISARM_RETRY     # refused while it still counts as flying; ask again

    def set_pad_speed(self, speed):
        if not self.pad_param_cli.service_is_ready():
            return False
        request = SetParameters.Request()
        request.parameters = [Parameter('speed', Parameter.Type.DOUBLE, float(speed)).to_parameter_msg()]
        self.pad_param_cli.call_async(request)
        return True

    def measure(self, seconds, elapsed, now):
        """Stop the pad if it moves, then compare the drone's and the pad's true positions."""
        if not self.pad_stop_sent:
            moving = self.set_pad_speed(0.0)
            if not moving and elapsed < 2.0:
                return                                  # give pad_mover a moment to show up
            self.pad_stop_sent = True
            self.measure_at = seconds + (max(PAD_STOP_TIME, self.ship_speed / PAD_ACCEL + 3.0) if moving else 1.0)
            if moving:
                self.get_logger().info('Stopping the pad to measure where the drone stands on it')
            return
        if seconds < self.measure_at:
            return
        if self.deck_aware:
            self.measure_on_deck(now)
            return
        drone = gz_model_pose('iris')
        if drone is None:
            self.get_logger().warn('Could not read the true position from Gazebo')
        else:
            pad = self.true_pad()
            east, north = drone.x - pad[0], drone.y - pad[1]
            on_pad = abs(east) < PAD_HALF and abs(north) < PAD_HALF and drone.z - pad[2] > 0.1
            self.result = {'east': east, 'north': north, 'on_pad': on_pad, 'drone_z': drone.z,
                           'drone_x': drone.x, 'drone_y': drone.y}
            self.get_logger().info(
                f'True touchdown position (Gazebo): {100 * east:+.1f} cm east, {100 * north:+.1f} cm north '
                f'of the pad centre, {100 * math.hypot(east, north):.1f} cm off, '
                f'{"on the pad" if on_pad else "NOT on the pad"} (drone height {drone.z:.2f} m); '
                f'final descents started: {self.lander.final_attempts}')
        self.landing_measured(now)

    def measure_on_deck(self, now):
        """Where the drone stands on a deck that is still moving: its offset from the pad centre in the
        deck's own tilted frame, averaged over the last second of Gazebo's poses."""
        latest = self.truth[-1][0] if self.truth else None
        recent = [h for h in self.truth if latest - h[0] <= 1.0] if self.truth else []
        if len(recent) < 10:
            self.get_logger().warn('No true positions from Gazebo to measure the landing with')
            self.landing_measured(now)
            return
        seen = [to_deck_frame(h[3], h[4][1], h[4][2]) for h in recent]
        ahead, port, off = (sum(v[i] for v in seen) / len(seen) for i in range(3))
        on_pad = abs(ahead) < PAD_HALF and abs(port) < PAD_HALF and 0.1 < off < 0.3
        pad = self.true_pad()
        self.result = {'east': ahead, 'north': port, 'on_pad': on_pad, 'drone_z': off,
                       'drone_x': pad[0] + recent[-1][3][0], 'drone_y': pad[1] + recent[-1][3][1]}
        self.get_logger().info(
            f'True touchdown position (Gazebo, on the tilted deck): {100 * ahead:+.1f} cm ahead, {100 * port:+.1f} cm '
            f'to port of the pad centre, {100 * math.hypot(ahead, port):.1f} cm off, '
            f'{"on the pad" if on_pad else "NOT on the pad"} ({off:.2f} m off the deck); '
            f'final descents started: {self.lander.final_attempts}')
        self.landing_measured(now)

    def landing_measured(self, now):
        """Called once after the landing; self.result holds the true offset, or None."""
        self.finish()


def main():
    run(LandByLeaning)


if __name__ == '__main__':
    main()
