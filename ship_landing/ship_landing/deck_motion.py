"""How the boat's deck moves in a sea: heave, roll and pitch. No ROS in here.

The motion is prescribed, not produced by water. There are two kinds:

    regular     each of the three is a sum of two sine waves of nearby periods, which
                gives a slow swelling and fading that repeats
    irregular   each is a sum of 24 sine waves whose periods are scattered around the
                same middle period, with sizes that fall away from it and phases drawn
                at random from a seed. It never repeats within a flight, quiet spells
                and groups of large swings come without notice, and now and then a
                swing is half again as large as the sea's nominal size.

In a regular sea the named size (0.30 m of heave in the moderate one) is the largest
value reached. In an irregular sea it is the significant amplitude, the mean of the
highest third of the swings, which is twice the motion's standard deviation. That is
how a sea is usually sized, and it makes the two kinds about equally energetic: the
standard deviation is 0.50 of the named size irregular and 0.54 regular.

    heave   the whole boat up and down, metres
    roll    about the boat's long axis at the waterline, radians, positive = starboard side down
    pitch   about the boat's cross axis at the waterline amidships, radians, positive = bow down

The pad is on the aft deck, 3.4 m behind that cross axis and 0.52 m above the
waterline, so pitch lifts and drops the pad and roll moves it sideways.
`pad_offset` gives where the pad's centre is for given heave, roll and pitch.
"""
import math
import random
from dataclasses import dataclass, field

# The point the boat rolls and pitches about, relative to the centre of the pad's surface,
# in the boat's frame: x ahead, y to port, z up.
PIVOT = (3.4, 0.0, -0.52)

# name: (heave m, roll deg, pitch deg): the largest values a regular sea reaches, the significant
# amplitudes of an irregular one
SEAS = {
    'calm': (0.0, 0.0, 0.0),
    'slight': (0.15, 2.5, 1.0),
    'moderate': (0.30, 5.0, 2.0),
    'rough': (0.60, 10.0, 4.0),
}


IRREGULAR_PARTS = 24         # sine waves in one axis of an irregular sea
IRREGULAR_SPREAD = 0.20      # how far the periods scatter about the middle one (standard deviation of log period)


@dataclass
class Wave:
    """One axis. Regular: two sine waves, the second at 0.4 of the first one's size.
    Irregular: IRREGULAR_PARTS sine waves around `period`, random phases from `seed`."""

    amplitude: float = 0.0       # regular: the largest value the sum reaches; irregular: the significant amplitude
    period: float = 7.0          # s, of the larger wave, or the middle of the irregular ones
    second_period: float = 5.3   # s, of the smaller one (regular only)
    phase: float = 0.0           # rad (regular only)
    irregular: bool = False
    seed: int = 0
    _shape: tuple = field(default=None, repr=False, compare=False)

    def _irregular_shape(self):
        """(relative size, angular frequency, phase) per part, sizes scaled to a standard deviation of 1."""
        if self._shape is None or self._shape[0] != (self.seed, self.period):
            rng = random.Random(f'{self.seed}/{self.period}')
            n, parts = IRREGULAR_PARTS, []
            for i in range(n):
                # Periods spread evenly over two and a half standard deviations either side of the
                # middle, each nudged at random so that no two axes or seeds share a set.
                u = -2.5 + 5.0 * (i + rng.uniform(0.1, 0.9)) / n
                size = math.exp(-0.25 * u * u)                   # the square root of a bell curve: energy per part
                omega = 2.0 * math.pi / (self.period * math.exp(IRREGULAR_SPREAD * u))
                parts.append((size, omega, rng.uniform(0.0, 2.0 * math.pi)))
            norm = math.sqrt(sum(a * a for a, _, _ in parts) / 2.0)
            self._shape = ((self.seed, self.period), tuple((a / norm, w, ph) for a, w, ph in parts))
        return self._shape[1]

    def _parts(self):
        if self.irregular:
            sigma = self.amplitude / 2.0
            return tuple((sigma * a, w, ph) for a, w, ph in self._irregular_shape())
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


IRREGULAR = '_irregular'     # a sea's name with this on the end is the irregular kind: moderate_irregular
SEA_NAMES = tuple(SEAS) + tuple(name + IRREGULAR for name in SEAS if name != 'calm')


def parse_sea(name):
    """(the sea's size name, whether it is irregular) for a name such as 'moderate' or 'moderate_irregular'."""
    if name not in SEA_NAMES:
        raise ValueError(f'unknown sea {name!r}, expected one of {list(SEA_NAMES)}')
    irregular = name.endswith(IRREGULAR)
    return (name[:-len(IRREGULAR)] if irregular else name), irregular


def sea_amplitudes(name):
    """(heave m, roll rad, pitch rad) for a named sea of either kind."""
    heave, roll, pitch = SEAS[parse_sea(name)[0]]
    return heave, math.radians(roll), math.radians(pitch)


def describe_sea(name):
    """One line for a log: what the name means."""
    size, irregular = parse_sea(name)
    heave, roll, pitch = SEAS[size]
    if irregular:
        return (f'{size}, irregular (significant heave {heave:.2f} m, roll {roll:.1f} deg, pitch {pitch:.1f} deg; '
                'single swings can be half again as large)')
    return f'{size} (heave up to {heave:.2f} m, roll {roll:.1f} deg, pitch {pitch:.1f} deg)'


class DeckMotion:
    """Reference heave, roll and pitch, and the joint speeds that follow them."""

    AXES = ('heave', 'roll', 'pitch')

    def __init__(self, params=None, sea='calm', irregular=False, seed=0):
        if irregular and not sea.endswith(IRREGULAR) and sea != 'calm':
            sea += IRREGULAR
        self.params = params or DeckParams()
        self.seed = int(seed)
        self.time = 0.0
        self.scale = 0.0             # 0 to 1: how much of the sea has come in
        self.target = self._target(sea)
        self.active = self.target    # (amplitudes, irregular) in use while the scale is above 0
        self.reference = (0.0, 0.0, 0.0)
        self.reference_rate = (0.0, 0.0, 0.0)

    @staticmethod
    def _target(sea):
        return sea_amplitudes(sea), parse_sea(sea)[1]

    @property
    def irregular(self):
        return self.active[1]

    def set_sea(self, sea):
        self.target = self._target(sea)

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
        amplitudes, irregular = self.active
        for wave, amplitude in zip(waves, amplitudes):
            wave.amplitude, wave.irregular, wave.seed = amplitude, irregular, self.seed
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
