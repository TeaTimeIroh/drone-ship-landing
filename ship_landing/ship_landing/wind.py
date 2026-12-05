"""Wind on the drone: a steady wind with gusts, and the force it puts on the airframe.

No ROS in this file; wind_node.py applies the force in Gazebo.

What this is: the air moves over the sea at a mean speed from a set direction, with gusts
along and across that direction. The drone feels drag from the air moving past it, so
its own speed counts: following the boat at 2 m/s into a 7 m/s wind it meets 9 m/s of air.

What this is not: the air behind the boat's cabin is not disturbed (on a real ship that
wake over the deck is the hard part), the wind does not change with height, there is no
rising or sinking air, the force acts at the centre of the drone and so does not twist
it, and the propellers' own reaction to a side wind is folded into one drag figure.
"""
import math
import random
from dataclasses import dataclass

AIR_DENSITY = 1.225      # kg/m^3

# Drag area (drag coefficient times frontal area) of the whole drone to a side wind, m^2.
# An estimate for a quadcopter of the Iris's size, not a measurement: it makes the drone
# lean about 7 degrees to stand still in 9 m/s of air, which is the order real ones show.
DRAG_AREA = 0.04


@dataclass(frozen=True)
class WindLevel:
    speed: float = 0.0           # m/s, mean wind over the sea
    gust: float = 0.0            # standard deviation of the gusts along the wind, as a share of the mean
    cross: float = 0.8           # gusts across the wind, as a share of those along it
    length: float = 20.0         # m, size of a gust; with the mean speed this sets how long one lasts


LEVELS = {
    'none': WindLevel(),
    'light': WindLevel(speed=4.0, gust=0.15),
    'strong': WindLevel(speed=7.0, gust=0.20),
}


def describe(name, from_deg):
    level = LEVELS[name]
    if level.speed == 0.0:
        return 'no wind (and no air drag at all, as in every run before step 7d)'
    return (f'{name}: {level.speed:.0f} m/s from {from_deg:.0f} deg (compass), gusts of about '
            f'{level.gust * level.speed:.1f} m/s either way lasting about {level.length / level.speed:.0f} s')


class Wind:
    """The wind's velocity over the ground as time goes on: (east, north) in m/s."""

    def __init__(self, level, from_deg=60.0, seed=1):
        self.level = level
        bearing = math.radians(from_deg)                 # where it comes from, clockwise from north
        self.along = (-math.sin(bearing), -math.cos(bearing))     # the way the air travels
        self.across = (-self.along[1], self.along[0])
        self.rng = random.Random(seed)
        sigma = level.gust * level.speed
        # Start somewhere in the gusts' usual range, not at zero, so a short flight is not favoured.
        self.gusts = [self.rng.gauss(0.0, sigma), self.rng.gauss(0.0, sigma * level.cross)]

    def step(self, dt):
        """Advance the gusts by dt seconds and return the wind's velocity (east, north)."""
        level = self.level
        if level.speed <= 0.0:
            return (0.0, 0.0)
        if dt > 0.0 and level.gust > 0.0:
            # Each gust component wanders about zero and forgets itself over length / speed
            # seconds (a first-order process: the simplest that has a size and a duration).
            keep = math.exp(-dt * level.speed / level.length)
            for i, sigma in enumerate((level.gust * level.speed, level.gust * level.speed * level.cross)):
                self.gusts[i] = keep * self.gusts[i] + math.sqrt(1.0 - keep * keep) * self.rng.gauss(0.0, sigma)
        u, v = level.speed + self.gusts[0], self.gusts[1]
        return (u * self.along[0] + v * self.across[0], u * self.along[1] + v * self.across[1])


def drag_force(wind, velocity, drag_area=DRAG_AREA):
    """Force in newtons (east, north) on a drone moving at `velocity` through air moving at `wind`."""
    air = (wind[0] - velocity[0], wind[1] - velocity[1])         # the air as the drone meets it
    speed = math.hypot(*air)
    k = 0.5 * AIR_DENSITY * drag_area * speed
    return (k * air[0], k * air[1])
