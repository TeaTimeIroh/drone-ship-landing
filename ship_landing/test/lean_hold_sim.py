"""A drone flown by stick positions, for testing the lean controller. Not a test itself.

The drone follows what the stick calibration and check flights measured: lean =
31.6 deg x (stick - 0.04), reached with a time constant of about 0.27 s after a short
delay, and acceleration g x tan(lean). The camera sees the pad ten times a second,
a little late, with noise that grows with height, and sometimes not at all.
"""
import math
import random
from dataclasses import dataclass

from ship_landing.lean_control import HoldParams, PadHold, StickMap
from ship_landing.deck_motion import DeckMotion, deck_tilt, pad_offset
from ship_landing.deck_prediction import DeckPredictor
from ship_landing.lean_landing import LandingParams, LeanLander, deck_sample_weight
from ship_landing.relative_tracking import G, RelativeParams, RelativeTrack

DT = 0.01


@dataclass
class Sim:
    pad: callable                    # t -> ((east, north), (ve, vn))
    start: tuple = (0.0, 0.0)
    height: float = 6.0
    seed: int = 0
    lean_lag: float = 0.27           # s
    stick_delay: float = 0.08        # s from sending a stick to the lean starting to change
    camera_delay: float = 0.10       # s
    noise_per_metre: float = 0.004   # m of detection noise per metre of height
    frame_loss: float = 0.15
    true_slope: float = 31.6
    true_dead_zone: float = 0.040
    drag: float = 0.05               # 1/s, a little air resistance
    seconds: float = 40.0
    control_period: float = 0.05
    params: HoldParams = None
    tracking: RelativeParams = None
    push: callable = None            # (t, velocity) -> (east, north) m/s^2 from outside, the wind for one


def run(sim):
    """Fly it. Returns a list of (time, distance from the pad centre, drone speed relative to the pad)."""
    rng = random.Random(sim.seed)
    hold = PadHold(sim.params or HoldParams(), StickMap())
    track = RelativeTrack(sim.tracking)
    yaw = math.pi / 2.0                                  # facing north
    position, velocity = list(sim.start), [0.0, 0.0]
    lean = [0.0, 0.0]                                    # degrees: nose down, left side down
    sticks, applied, stick_queue, frames = (0.0, 0.0), (0.0, 0.0), [], []
    out = []
    for step in range(int(sim.seconds / DT)):
        t = step * DT
        pad_position, pad_velocity = sim.pad(t)
        # sticks -> wanted lean, in the body frame; with yaw = north, forward is north and left is west
        stick_queue.append((t + sim.stick_delay, sticks))
        while stick_queue and stick_queue[0][0] <= t:
            _, applied = stick_queue.pop(0)

        def lean_for(stick):
            if abs(stick) <= sim.true_dead_zone:
                return 0.0
            return math.copysign(sim.true_slope * (abs(stick) - sim.true_dead_zone), stick)
        want_left_down = -lean_for(applied[0])        # positive roll stick lowers the right side
        want_nose_down = -lean_for(applied[1])        # positive pitch stick raises the nose
        lean[0] += (want_nose_down - lean[0]) * DT / sim.lean_lag
        lean[1] += (want_left_down - lean[1]) * DT / sim.lean_lag
        forward = G * math.tan(math.radians(lean[0]))
        left = G * math.tan(math.radians(lean[1]))
        accel = (forward * math.cos(yaw) - left * math.sin(yaw) - sim.drag * velocity[0],
                 forward * math.sin(yaw) + left * math.cos(yaw) - sim.drag * velocity[1])
        if sim.push is not None:
            pushed = sim.push(t, velocity)
            accel = (accel[0] + pushed[0], accel[1] + pushed[1])
        for i in (0, 1):
            position[i] += velocity[i] * DT + 0.5 * accel[i] * DT * DT
            velocity[i] += accel[i] * DT
        # what the tracker is told: the lean (so the thrust part of the acceleration), not the drag
        measured_accel = (forward * math.cos(yaw) - left * math.sin(yaw), forward * math.sin(yaw) + left * math.cos(yaw))
        track.predict(t, measured_accel)
        if step % 10 == 0 and rng.random() > sim.frame_loss:
            noise = sim.noise_per_metre * sim.height
            frames.append((t + sim.camera_delay, t, pad_position[0] - position[0] + rng.gauss(0, noise),
                           pad_position[1] - position[1] + rng.gauss(0, noise)))
        while frames and frames[0][0] <= t:
            _, stamp, east, north = frames.pop(0)
            track.update(stamp, east, north, sim.height)
        if step % round(sim.control_period / DT) == 0:
            if track.ready:
                command = hold.command(track, yaw)
                sticks = (command.roll_stick, command.pitch_stick)
            else:
                sticks = (0.0, 0.0)
        out.append((t, math.hypot(pad_position[0] - position[0], pad_position[1] - position[1]),
                    math.hypot(pad_velocity[0] - velocity[0], pad_velocity[1] - velocity[1])))
    return out


def still(t):
    return (3.0, 2.0), (0.0, 0.0)


def circle(t):
    w = 0.5 / 1.5
    return (4.0 + 1.5 * math.sin(w * t), 3.0 + 1.5 * (math.cos(w * t) - 1.0) * -1.0 - 1.5 + 1.5), (0.5 * math.cos(w * t), 0.5 * math.sin(w * t))


def line(t):
    """Back and forth along east: 8 s at 0.5 m/s, 4 s to turn round at 0.25 m/s^2."""
    u = t % 24.0
    if u < 8:
        x, v = 0.5 * u, 0.5
    elif u < 12:
        d = u - 8
        x, v = 4 + 0.5 * d - 0.125 * d * d, 0.5 - 0.25 * d
    elif u < 20:
        d = u - 12
        x, v = 4 - 0.5 * d, -0.5
    else:
        d = u - 20
        x, v = -0.5 * d + 0.125 * d * d, -0.5 + 0.25 * d
    return (2.0 + x, 3.0), (v, 0.0)


# ---- landing ---------------------------------------------------------------------------

REST = 0.20            # m, the drone's centre above the pad when it stands on it
CAMERA_BELOW = 0.10    # m, the camera below the drone's centre
MIN_CAMERA = 0.15      # m, closer than this the small marker cannot be relied on


@dataclass
class Landing:
    pad: callable
    start: tuple = (0.0, 0.0)
    height: float = 6.2              # m, drone centre above the pad at the start
    seed: int = 0
    lean_lag: float = 0.27
    stick_delay: float = 0.08
    climb_lag: float = 0.5           # s, how quickly the climb rate follows the throttle stick
    climb_delay: float = 0.15        # s before it starts to
    climb_accel: float = 0.2         # m/s^2, and no faster than this: in the step 5d flights a 0.5 m/s descent
    #                                  took about 3 s to stop
    sink_accel: float = 0.0          # m/s^2 downwards if different (a descent from a hover built up faster, 0.45)
    camera_delay: float = 0.10
    noise_per_metre: float = 0.003
    frame_loss: float = 0.15
    true_slope: float = 31.6
    true_dead_zone: float = 0.040
    throttle_dead_zone: float = 0.2
    throttle_full_rate: float = 2.5
    drag: float = 0.05
    seconds: float = 120.0
    params: LandingParams = None
    tracking: RelativeParams = None
    # A deck in a sea (deck_motion.py): None for a deck that only moves horizontally.
    sea: str = None
    sea_start: float = 0.0           # s, how far into the sea's motion the run begins
    irregular: bool = False          # the sea's kind and, for an irregular one, its seed
    sea_seed: int = 0
    hold_first: float = 0.0          # s to hold over the pad before the landing starts, as the boat flights do
    height_noise_per_metre: float = 0.02
    weak_band_loss: float = 0.35     # share of frames lost with the camera 0.9 to 1.6 m above the pad
    own_height_bias: float = 0.3     # m, the autopilot's height is in a reference of its own
    push: callable = None            # (t, velocity) -> (east, north) m/s^2 from outside, the wind for one


@dataclass
class Outcome:
    landed: bool
    error: float           # m from the pad centre at touchdown
    time: float
    state: str
    reason: str
    attempts: int
    sink: float            # m/s downwards at touchdown
    along: float = 0.0     # m, drone ahead of the pad centre along the pad's travel
    touch_speed: float = 0.0   # m/s, how fast the drone and the deck closed at touchdown
    deck_rate: float = 0.0     # m/s, the deck's own rate of climb then
    deck_tilt: float = 0.0     # deg
    planned: tuple = None      # (seconds to the meeting, deck rate) as predicted at the commit
    commit_time: float = None
    across: float = 0.0    # m, drone to the left of it


def land(sim):
    rng = random.Random(sim.seed)
    lander = LeanLander(sim.params)
    track = RelativeTrack(sim.tracking)
    yaw = math.pi / 2.0
    position, velocity = list(sim.start), [0.0, 0.0]
    height, climb = sim.height, 0.0
    lean = [0.0, 0.0]
    sticks, applied, stick_queue, frames = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), [], []
    throttle_queue, throttle_now = [], 0.0
    deck = DeckMotion(sea=sim.sea, irregular=sim.irregular, seed=sim.sea_seed) if sim.sea else None
    predictor = DeckPredictor() if sim.sea else None
    if deck:
        deck.scale = 1.0
        deck.time = sim.sea_start
    own, pad_up, pad_rate, commit_time = sim.height, 0.0, 0.0, None      # `own`: the drone above the level deck
    hold = PadHold(HoldParams())

    def lean_for(stick):
        if abs(stick) <= sim.true_dead_zone:
            return 0.0
        return math.copysign(sim.true_slope * (abs(stick) - sim.true_dead_zone), stick)

    def rate_for(stick):
        if abs(stick) <= sim.throttle_dead_zone:
            return 0.0
        return math.copysign(sim.throttle_full_rate * (abs(stick) - sim.throttle_dead_zone)
                             / (1.0 - sim.throttle_dead_zone), stick)

    for step in range(int(sim.seconds / DT)):
        t = step * DT
        pad_position, pad_velocity = sim.pad(t)
        if deck:
            deck.step(DT)
            ahead, port, up = pad_offset(*deck.reference)
            pad_position = (pad_position[0] + ahead, pad_position[1] + port)
            pad_rate, pad_up = (up - pad_up) / DT, up
        stick_queue.append((t + sim.stick_delay, sticks))
        while stick_queue and stick_queue[0][0] <= t:
            _, applied = stick_queue.pop(0)
        lean[0] += (-lean_for(applied[1]) - lean[0]) * DT / sim.lean_lag
        lean[1] += (-lean_for(applied[0]) - lean[1]) * DT / sim.lean_lag
        forward, left = G * math.tan(math.radians(lean[0])), G * math.tan(math.radians(lean[1]))
        thrust = (forward * math.cos(yaw) - left * math.sin(yaw), forward * math.sin(yaw) + left * math.cos(yaw))
        pushed = sim.push(t, velocity) if sim.push is not None else (0.0, 0.0)
        for i in (0, 1):
            accel = thrust[i] - sim.drag * velocity[i] + pushed[i]
            position[i] += velocity[i] * DT + 0.5 * accel * DT * DT
            velocity[i] += accel * DT
        throttle_queue.append((t + sim.climb_delay, applied[2]))
        while throttle_queue and throttle_queue[0][0] <= t:
            _, throttle_now = throttle_queue.pop(0)
        vertical = (rate_for(throttle_now) - climb) / sim.climb_lag
        if sim.climb_accel:
            vertical = max(-(sim.sink_accel or sim.climb_accel), min(sim.climb_accel, vertical))
        climb += vertical * DT
        own += climb * DT
        height = own - pad_up                # the gap: the drone's centre above the pad
        gap = math.hypot(pad_position[0] - position[0], pad_position[1] - position[1])
        if height <= REST:
            on_pad = abs(pad_position[0] - position[0]) < 0.625 and abs(pad_position[1] - position[1]) < 0.625
            speed = math.hypot(*pad_velocity) or 1.0
            east, north = position[0] - pad_position[0], position[1] - pad_position[1]
            outcome = Outcome(on_pad, gap, t, lander.state, lander.reason, lander.final_attempts, -climb)
            outcome.along = (east * pad_velocity[0] + north * pad_velocity[1]) / speed
            outcome.across = (north * pad_velocity[0] - east * pad_velocity[1]) / speed
            outcome.touch_speed, outcome.deck_rate = pad_rate - climb, pad_rate
            outcome.deck_tilt = math.degrees(deck_tilt(deck.reference[1], deck.reference[2])) if deck else 0.0
            outcome.planned, outcome.commit_time = lander.planned_meeting, commit_time
            return outcome
        track.predict(t, thrust)
        camera_height = height - CAMERA_BELOW
        loss = sim.frame_loss + (sim.weak_band_loss if deck and 0.9 < camera_height < 1.6 else 0.0)
        if step % 10 == 0 and rng.random() > loss and camera_height >= MIN_CAMERA:
            east, north = pad_position[0] - position[0], pad_position[1] - position[1]
            if abs(east) < 1.4 * camera_height - 0.11 and abs(north) < 1.0 * camera_height - 0.11:
                noise = sim.noise_per_metre * camera_height
                frames.append((t + sim.camera_delay, t, east + rng.gauss(0, noise), north + rng.gauss(0, noise),
                               height * 1.02 + (rng.gauss(0, sim.height_noise_per_metre * height) if deck else 0.0),
                               own + sim.own_height_bias))
        while frames and frames[0][0] <= t:
            _, stamp, east, north, seen_height, own_then = frames.pop(0)
            track.update(stamp, east, north, seen_height)
            if predictor:
                # The range as the camera gave it, against the drone's own height at that same
                # moment: the tracker's smoothed height runs behind on the way down.
                weight = deck_sample_weight(seen_height)
                if weight is not None:
                    predictor.add(stamp, own_then - seen_height, weight)
        if step % 5 == 0:
            if t < sim.hold_first:
                command = hold.command(track, yaw) if track.ready else None
                sticks = (command.roll_stick, command.pitch_stick, 0.0) if command else (0.0, 0.0, 0.0)
                continue
            command = lander.update(t, track, yaw, own + sim.own_height_bias if deck else None, climb, predictor)
            if lander.state == 'COMMIT' and commit_time is None:
                commit_time = t
            sticks = (command.roll, command.pitch, command.throttle)
            if lander.state == 'FAILED':
                return Outcome(False, float('nan'), t, 'FAILED', lander.reason, lander.final_attempts, 0.0)
    return Outcome(False, float('nan'), sim.seconds, lander.state, 'ran out of time', lander.final_attempts, 0.0)
