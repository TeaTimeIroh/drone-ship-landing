"""How the boat's deck moves in a sea: heave, roll and pitch. No ROS in here.

The motion is prescribed, not produced by water: each of the three is a sum of two
sine waves of nearby periods, which gives the slow swelling and fading of a real
ship's motion without pretending to be one.

    heave   the whole boat up and down, metres
    roll    about the boat's long axis at the waterline, radians, positive = starboard side down
    pitch   about the boat's cross axis at the waterline amidships, radians, positive = bow down

The pad is on the aft deck, 3.4 m behind that cross axis and 0.52 m above the
waterline, so pitch lifts and drops the pad and roll moves it sideways.
`pad_offset` gives where the pad's centre is for given heave, roll and pitch.
"""
import math
from dataclasses import dataclass, field

# The point the boat rolls and pitches about, relative to the centre of the pad's surface,
# in the boat's frame: x ahead, y to port, z up.
PIVOT = (3.4, 0.0, -0.52)

# name: (heave m, roll deg, pitch deg), the largest values the sum of both waves reaches
SEAS = {
    'calm': (0.0, 0.0, 0.0),
    'slight': (0.15, 2.5, 1.0),
    'moderate': (0.30, 5.0, 2.0),
    'rough': (0.60, 10.0, 4.0),
}


@dataclass
class Wave:
    """One axis: two sine waves, the second at 0.4 of the first one's size."""

    amplitude: float = 0.0       # the largest value the sum reaches
    period: float = 7.0          # s, of the larger wave
    second_period: float = 5.3   # s, of the smaller one
    phase: float = 0.0           # rad

    def _parts(self):
        a = self.amplitude / 1.4
        return ((a, 2.0 * math.pi / self.period, self.phase),
                (0.4 * a, 2.0 * math.pi / self.second_period, 1.7 * self.phase + 1.0))

    def value(self, t):
        return sum(a * math.sin(w * t + p) for a, w, p in self._parts())

    def rate(self, t):
        return sum(a * w * math.cos(w * t + p) for a, w, p in self._parts())


@dataclass
class DeckParams:
    heave: Wave = field(default_factory=lambda: Wave(period=7.0, second_period=5.3, phase=0.0))
    roll: Wave = field(default_factory=lambda: Wave(period=6.0, second_period=8.1, phase=1.3))
    pitch: Wave = field(default_factory=lambda: Wave(period=5.0, second_period=6.7, phase=2.1))
    ramp_time: float = 8.0           # s over which a change of sea comes in or dies away
    correction_gain: float = 2.0     # 1/s, pull towards the reference when the true joint position is known
    max_correction: float = 0.3      # m/s or rad/s


def sea_amplitudes(name):
    """(heave m, roll rad, pitch rad) for a named sea."""
    if name not in SEAS:
        raise ValueError(f'unknown sea {name!r}, expected one of {sorted(SEAS)}')
    heave, roll, pitch = SEAS[name]
    return heave, math.radians(roll), math.radians(pitch)


class DeckMotion:
    """Reference heave, roll and pitch, and the joint speeds that follow them."""

    AXES = ('heave', 'roll', 'pitch')

    def __init__(self, params=None, sea='calm'):
        self.params = params or DeckParams()
        self.time = 0.0
        self.scale = 0.0             # 0 to 1: how much of the sea has come in
        self.target = sea_amplitudes(sea)
        self.active = self.target    # the amplitudes in use while the scale is above 0
        self.reference = (0.0, 0.0, 0.0)
        self.reference_rate = (0.0, 0.0, 0.0)

    def set_sea(self, sea):
        self.target = sea_amplitudes(sea)

    def step(self, dt, measured=None):
        """Advance by dt and return the (heave, roll, pitch) speeds to command.

        `measured` is the true (heave, roll, pitch) if known, used only to stop the
        joints drifting away from the reference.
        """
        p = self.params
        pull = [0.0, 0.0, 0.0]
        if measured is not None:
            for i in range(3):
                pull[i] = max(-p.max_correction,
                              min(p.max_correction, p.correction_gain * (self.reference[i] - measured[i])))
        # A new sea first lets the old one die away, then brings the new one in.
        if self.active != self.target:
            self.scale = max(0.0, self.scale - dt / p.ramp_time)
            if self.scale == 0.0:
                self.active = self.target
        else:
            self.scale = min(1.0, self.scale + dt / p.ramp_time)
        previous, previous_scale = self.reference, self.scale
        self.time += dt
        waves = (p.heave, p.roll, p.pitch)
        reference = []
        for wave, amplitude in zip(waves, self.active):
            wave.amplitude = amplitude
            reference.append(previous_scale * wave.value(self.time))
        self.reference = tuple(reference)
        self.reference_rate = tuple((self.reference[i] - previous[i]) / dt for i in range(3))
        return tuple(self.reference_rate[i] + pull[i] for i in range(3))


def pad_offset(heave, roll, pitch):
    """Where the pad's centre is, relative to where it is on a level boat: (ahead, to port, up), metres.

    Roll and pitch are the joint angles: both turn the boat about axes through PIVOT,
    pitch about the cross axis first and roll about the long axis on top of it.
    """
    x, y, z = -PIVOT[0], -PIVOT[1], -PIVOT[2]            # the pad seen from the pivot
    x, z = x * math.cos(pitch) + z * math.sin(pitch), -x * math.sin(pitch) + z * math.cos(pitch)
    y, z = y * math.cos(roll) - z * math.sin(roll), y * math.sin(roll) + z * math.cos(roll)
    return x + PIVOT[0], y + PIVOT[1], z + PIVOT[2] + heave


def to_deck_frame(vector, roll, pitch):
    """A world-frame (east, north, up) vector seen from the tilted deck: (ahead, to port, off the deck).

    The boat's bow points east. Undoes the turning `pad_offset` applies.
    """
    x, y, z = vector
    y, z = y * math.cos(roll) + z * math.sin(roll), -y * math.sin(roll) + z * math.cos(roll)
    x, z = x * math.cos(pitch) - z * math.sin(pitch), x * math.sin(pitch) + z * math.cos(pitch)
    return x, y, z


def deck_tilt(roll, pitch):
    """Angle between the deck and the horizontal, radians."""
    return math.acos(max(-1.0, min(1.0, math.cos(roll) * math.cos(pitch))))
