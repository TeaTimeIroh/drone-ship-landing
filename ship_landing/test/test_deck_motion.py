"""The prescribed motion of the boat's deck."""
import math

import pytest

from ship_landing.deck_motion import SEAS, DeckMotion, Wave, deck_tilt, pad_offset, sea_amplitudes


def run(motion, seconds, dt=0.05):
    values = []
    for _ in range(int(seconds / dt)):
        motion.step(dt)
        values.append(motion.reference)
    return values


def test_calm_sea_does_not_move_the_deck():
    assert all(v == (0.0, 0.0, 0.0) for v in run(DeckMotion(), 30.0))


def test_a_sea_comes_in_gradually_and_stays_within_its_amplitudes():
    motion = DeckMotion(sea='moderate')
    values = run(motion, 200.0)
    heave, roll, pitch = sea_amplitudes('moderate')
    assert max(abs(v[0]) for v in values[:10]) < 0.02                 # no jump at the start
    assert 0.8 * heave < max(abs(v[0]) for v in values) <= heave + 1e-9
    assert 0.8 * roll < max(abs(v[1]) for v in values) <= roll + 1e-9
    assert 0.8 * pitch < max(abs(v[2]) for v in values) <= pitch + 1e-9


def test_the_commanded_speeds_carry_the_joints_along_the_reference():
    motion = DeckMotion(sea='rough')
    joints, dt = [0.0, 0.0, 0.0], 0.05
    for _ in range(int(60.0 / dt)):
        speeds = motion.step(dt, tuple(joints))
        joints = [j + s * dt for j, s in zip(joints, speeds)]
    assert all(abs(j - r) < 0.01 for j, r in zip(joints, motion.reference))


def test_changing_the_sea_dies_away_before_the_new_one_comes_in():
    motion = DeckMotion(sea='rough')
    run(motion, 30.0)
    motion.set_sea('calm')
    values = run(motion, 20.0)
    assert values[-1] == (0.0, 0.0, 0.0)
    steps = [abs(b[0] - a[0]) for a, b in zip(values, values[1:])]
    assert max(steps) < 0.05                                          # 1 m/s at most: no jump


def test_unknown_sea_is_refused():
    with pytest.raises(ValueError):
        DeckMotion(sea='tsunami')
    assert set(SEAS) >= {'calm', 'moderate', 'rough'}


def test_wave_rate_is_the_slope_of_its_value():
    wave = Wave(amplitude=0.3)
    for t in (0.0, 1.3, 4.0):
        assert abs((wave.value(t + 1e-4) - wave.value(t - 1e-4)) / 2e-4 - wave.rate(t)) < 1e-5


def test_pad_offset():
    assert pad_offset(0.0, 0.0, 0.0) == pytest.approx((0.0, 0.0, 0.0))
    assert pad_offset(0.25, 0.0, 0.0) == pytest.approx((0.0, 0.0, 0.25))
    # Bow down: the stern, and the pad on it, come up. 3.4 m behind the axis, 2 degrees: about 12 cm.
    ahead, port, up = pad_offset(0.0, 0.0, math.radians(2.0))
    assert up == pytest.approx(3.4 * math.sin(math.radians(2.0)) - 0.52 * (1 - math.cos(math.radians(2.0))), abs=1e-6)
    assert port == pytest.approx(0.0) and abs(ahead) < 0.03
    # Starboard side down: a point above the roll axis moves to starboard (negative port).
    ahead, port, up = pad_offset(0.0, math.radians(5.0), 0.0)
    assert port == pytest.approx(-0.52 * math.sin(math.radians(5.0)), abs=1e-6)
    assert ahead == pytest.approx(0.0) and abs(up) < 0.003


def test_deck_tilt():
    assert deck_tilt(0.0, 0.0) == 0.0
    assert deck_tilt(math.radians(5.0), 0.0) == pytest.approx(math.radians(5.0))
    assert deck_tilt(math.radians(5.0), math.radians(2.0)) > math.radians(5.0)


def test_to_deck_frame_undoes_the_turning_of_pad_offset():
    from ship_landing.deck_motion import PIVOT, to_deck_frame
    roll, pitch = math.radians(7.0), math.radians(-3.0)
    # A point 0.2 m off the deck above the pad, carried along by the boat ...
    ahead, port, up = pad_offset(0.0, roll, pitch)
    lifted = [a - b for a, b in zip(pad_offset(0.0, roll, pitch), (0.0, 0.0, 0.0))]
    # ... is found again 0.2 m off the deck when the world offset of a drone standing there is turned back.
    # Build that world offset: the deck's normal, turned as the boat is, times 0.2.
    normal = (0.0, 0.0, 0.2)
    x, y, z = normal
    x, z = x * math.cos(pitch) + z * math.sin(pitch), -x * math.sin(pitch) + z * math.cos(pitch)
    y, z = y * math.cos(roll) - z * math.sin(roll), y * math.sin(roll) + z * math.cos(roll)
    back = to_deck_frame((x, y, z), roll, pitch)
    assert back == pytest.approx((0.0, 0.0, 0.2), abs=1e-9)
    assert PIVOT[0] == 3.4 and lifted == [ahead, port, up]


def test_an_irregular_sea_has_the_named_significant_amplitude_and_does_not_repeat():
    motion = DeckMotion(sea='moderate_irregular', seed=4)
    motion.scale = 1.0
    heave = [v[0] for v in run(motion, 1800.0)]
    named = sea_amplitudes('moderate_irregular')[0]
    assert named == sea_amplitudes('moderate')[0]
    deviation = math.sqrt(sum(h * h for h in heave) / len(heave))
    assert 0.9 * named / 2.0 < deviation < 1.1 * named / 2.0           # significant amplitude = 2 standard deviations
    assert 1.3 * named < max(abs(h) for h in heave) < 2.2 * named      # single swings well beyond it, none absurd
    # No stretch of a minute comes back: compare the first minute with every later one.
    first = heave[:1200]
    for start in range(1200, len(heave) - 1200, 1200):
        later = heave[start:start + 1200]
        assert max(abs(a - b) for a, b in zip(first, later)) > 0.5 * named


def test_irregular_seas_differ_by_seed_and_are_the_same_for_the_same_seed():
    def heave(seed):
        motion = DeckMotion(sea='moderate_irregular', seed=seed)
        motion.scale = 1.0
        return [v[0] for v in run(motion, 60.0)]
    assert heave(1) == heave(1)
    assert max(abs(a - b) for a, b in zip(heave(1), heave(2))) > 0.1


def test_the_kind_of_sea_changes_only_after_the_old_one_has_died_away():
    motion = DeckMotion(sea='moderate')
    run(motion, 30.0)
    motion.set_sea('moderate_irregular')
    run(motion, 2.0)
    assert not motion.irregular and 0.0 < motion.scale < 1.0
    run(motion, 20.0)
    assert motion.irregular and motion.scale == 1.0
    with pytest.raises(ValueError):
        DeckMotion(sea='calm_irregular')
