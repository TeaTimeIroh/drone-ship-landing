import math

import pytest

from ship_landing.wind import LEVELS, Wind, drag_force


def test_no_wind_is_no_force_whatever_the_drone_does_not_do():
    wind = Wind(LEVELS['none'])
    assert wind.step(0.1) == (0.0, 0.0)
    assert drag_force((0.0, 0.0), (0.0, 0.0)) == (0.0, 0.0)


def test_wind_from_the_east_blows_west_and_from_the_north_blows_south():
    steady = LEVELS['strong'].__class__(speed=5.0, gust=0.0)
    east, north = Wind(steady, from_deg=90.0).step(0.1)
    assert east == pytest.approx(-5.0) and north == pytest.approx(0.0, abs=1e-9)
    east, north = Wind(steady, from_deg=0.0).step(0.1)
    assert east == pytest.approx(0.0, abs=1e-9) and north == pytest.approx(-5.0)


def test_drag_pushes_the_way_the_air_goes_and_grows_with_the_square_of_its_speed():
    one = drag_force((-4.0, 0.0), (0.0, 0.0))
    two = drag_force((-8.0, 0.0), (0.0, 0.0))
    assert one[0] < 0.0 and one[1] == 0.0
    assert two[0] == pytest.approx(4.0 * one[0])


def test_a_drone_moving_with_the_air_feels_nothing_and_one_moving_into_it_feels_more():
    assert drag_force((3.0, 1.0), (3.0, 1.0)) == (0.0, 0.0)
    still = drag_force((-7.0, 0.0), (0.0, 0.0))
    following_the_boat = drag_force((-7.0, 0.0), (2.0, 0.0))
    assert abs(following_the_boat[0]) == pytest.approx(abs(still[0]) * (9.0 / 7.0) ** 2)


def test_a_drone_flying_in_still_air_is_held_back():
    force = drag_force((0.0, 0.0), (2.0, 0.0))
    assert force[0] < 0.0


def test_gusts_have_the_stated_size_and_average_out():
    level = LEVELS['strong']
    wind = Wind(level, from_deg=90.0, seed=3)
    along = [-wind.step(0.1)[0] for _ in range(60000)]          # 100 minutes
    mean = sum(along) / len(along)
    spread = math.sqrt(sum((a - mean) ** 2 for a in along) / len(along))
    assert mean == pytest.approx(level.speed, abs=0.15)
    assert spread == pytest.approx(level.gust * level.speed, rel=0.15)


def test_a_gust_lasts_seconds_not_one_step():
    level = LEVELS['strong']
    wind = Wind(level, from_deg=90.0, seed=5)
    along = [-wind.step(0.1)[0] - level.speed for _ in range(60000)]
    lag = round(level.length / level.speed / 0.1)               # one gust duration later
    here = sum(a * b for a, b in zip(along, along[lag:])) / sum(a * a for a in along)
    assert 0.25 < here < 0.5                                    # e^-1 = 0.37 remains of it


def test_each_seed_is_a_different_wind_and_the_same_seed_the_same():
    series = lambda seed: [Wind(LEVELS['light'], seed=seed).step(0.1) for _ in range(3)]      # noqa: E731
    assert series(1) == series(1)
    assert series(1) != series(2)


def test_the_strong_wind_can_be_held_within_the_lean_limit_on_average():
    # The hold controller leans at most 10 degrees. Following the boat at 2 m/s east into the
    # strong wind from 60 degrees takes about 7; a gust can take more, which the flights will show.
    from ship_landing.lean_control import HoldParams
    level = LEVELS['strong']
    air = Wind(level.__class__(speed=level.speed, gust=0.0), from_deg=60.0).step(0.1)
    force = math.hypot(*drag_force(air, (2.0, 0.0)))
    lean = math.degrees(math.atan(force / (1.5 * 9.81)))
    assert 5.0 < lean < HoldParams().max_lean
