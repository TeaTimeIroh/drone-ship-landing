"""Landing by leaning: the throttle map, the stages on the way down, and whole landings in the model."""
import math
import os
import random
import statistics
import sys

sys.path.insert(0, os.path.dirname(__file__))

from lean_hold_sim import Landing, circle, land, line, still  # noqa: E402

from ship_landing.lean_landing import LandingParams, LeanLander, ThrottleMap  # noqa: E402
from ship_landing.relative_tracking import RelativeParams, RelativeTrack  # noqa: E402


def track_at(east, north, height, now=10.0):
    """A tracker that has just seen the pad at rest at this offset for a second."""
    track = RelativeTrack()
    for k in range(10):
        t = now - 0.9 + 0.1 * k
        track.predict(t, (0.0, 0.0))
        track.update(t, east, north, height)
    track.predict(now, (0.0, 0.0))
    return track


def test_throttle_stick_holds_height_inside_the_dead_zone_and_matches_the_measured_rate():
    throttle = ThrottleMap()
    assert throttle.stick(0.0) == 0.0
    assert abs(throttle.stick(0.33) - 0.3) < 0.01          # measured in step 5d-1: +0.3 gave 0.33 m/s
    assert abs(throttle.stick(-0.5) + 0.36) < 0.01
    assert throttle.stick(-10.0) == -1.0


def test_descends_only_inside_the_cone():
    lander = LeanLander()
    lander.state = 'DESCEND'
    inside = lander.update(10.0, track_at(0.10, 0.0, 3.0), math.pi / 2)
    assert inside.throttle < -0.2
    lander = LeanLander()
    lander.state = 'DESCEND'
    outside = lander.update(10.0, track_at(0.60, 0.0, 3.0), math.pi / 2)
    assert outside.throttle == 0.0
    assert outside.roll != 0.0 or outside.pitch != 0.0       # still steering towards the pad


def test_waits_above_the_pad_until_centred_then_commits():
    lander = LeanLander()
    lander.state, lander.state_since = 'WAIT', 10.0
    track = track_at(0.20, 0.0, 0.5)
    for k in range(11):
        lander.update(10.0 + 0.05 * k, track, math.pi / 2)
    assert lander.state == 'WAIT'
    track = track_at(0.01, 0.0, 0.5, now=12.0)
    for k in range(11):
        lander.update(12.0 + 0.05 * k, track, math.pi / 2)
    assert lander.state == 'COMMIT'


def test_contact_presses_down_gently_before_cutting_the_throttle():
    lander = LeanLander()
    lander.state, lander.state_since = 'COMMIT', 10.0
    lander.lowest_time = 10.0
    first = lander.update(10.0, track_at(0.0, 0.0, 0.22), math.pi / 2)
    assert lander.state == 'CONTACT'
    assert -0.5 < first.throttle < -0.2 and first.roll == 0.0 and first.pitch == 0.0
    assert lander.update(11.0, None, 0.0).throttle == -1.0


def test_pad_lost_high_up_means_climb_and_then_giving_up():
    lander = LeanLander()
    lander.state = 'DESCEND'
    track = track_at(0.0, 0.0, 3.0)
    track.predict(12.0, (0.0, 0.0))
    sticks = lander.update(12.0, track, math.pi / 2)
    assert lander.state == 'CLIMB' and sticks.throttle > 0.2 and sticks.roll == 0.0
    track.predict(19.0, (0.0, 0.0))
    lander.update(19.0, track, math.pi / 2)
    assert lander.state == 'FAILED'


def landings(pad, n=20, **changes):
    return [land(Landing(pad=pad, seed=seed, start=(pad(0.0)[0][0] + 2.5, pad(0.0)[0][1] - 1.5), **changes))
            for seed in range(n)]


def test_lands_on_a_still_pad_within_a_few_centimetres():
    results = landings(still)
    assert all(r.landed for r in results)
    assert max(r.error for r in results) < 0.05


def anywhere_along(path, seed):
    """The same path begun at a random point of its cycle.

    Started from the same point every time, every landing meets the pad at the same place,
    and whether that is the straight or the turn decides the whole result: a change that
    makes the landing 3 s quicker then looks like a change in accuracy.
    """
    phase = random.Random(900 + seed).uniform(0.0, 40.0)
    return lambda t: path(t + phase)


def test_lands_on_the_moving_pad():
    # On the line a landing is either on the straight, a few centimetres off, or caught by
    # the turn, 10 to 16 cm off. Waiting until the pad is not changing its velocity keeps
    # nearly all of them on the straight; without that wait about a third are caught.
    for path, near, share_near, worst in ((line, 0.06, 0.9, 0.25), (circle, 0.08, 1.0, 0.12)):
        results = []
        for seed in range(30):
            pad = anywhere_along(path, seed)
            results.append(land(Landing(pad=pad, seed=seed, start=(pad(0.0)[0][0] + 2.5, pad(0.0)[0][1] - 1.5))))
        assert all(r.landed for r in results)
        errors = [r.error for r in results]
        assert sum(e < near for e in errors) >= share_near * len(errors) and max(errors) < worst


def test_committing_on_a_turning_pad_is_what_the_wait_for_a_steady_pad_prevents():
    def caught(params):
        results = []
        for seed in range(30):
            pad = anywhere_along(line, seed)
            results.append(land(Landing(pad=pad, seed=seed, params=params,
                                        start=(pad(0.0)[0][0] + 2.5, pad(0.0)[0][1] - 1.5))))
        return sum(r.error > 0.10 for r in results)
    assert caught(LandingParams()) <= 2
    assert caught(LandingParams(commit_accel=99.0)) >= 8


def test_a_camera_a_quarter_of_a_second_late_still_lands_and_did_not_before():
    """Step 7. A detection that arrives late has to be carried forward to the present.

    Used as if it had just been made, each late detection corrects an error the one before
    it had already corrected, and beyond one frame of delay (0.1 s) the hold over the pad
    swings wider and wider. The simulator's camera is about 0.05 s late, so no flight had
    shown it.
    """
    def run(carry):
        results = []
        for seed in range(12):
            pad = anywhere_along(circle, seed)
            results.append(land(Landing(pad=pad, seed=seed, camera_delay=0.25,
                                        start=(pad(0.0)[0][0] + 2.5, pad(0.0)[0][1] - 1.5),
                                        tracking=RelativeParams(carry_forward=carry))))
        return results
    carried = run(True)
    assert all(r.landed for r in carried)
    assert max(r.error for r in carried) < 0.12
    assert not any(r.landed for r in run(False))


def test_still_lands_when_the_stick_maps_are_off():
    results = landings(circle, true_slope=26.0, true_dead_zone=0.06, throttle_full_rate=2.0)
    assert all(r.landed for r in results)
    assert max(r.error for r in results) < 0.20


# ---- a deck that goes up and down --------------------------------------------------------

def ship_course(t):
    return ((2.0 * t, 0.0), (2.0, 0.0))


def sea_landings(sea, n=16, **params):
    import random
    out = []
    for seed in range(n):
        rng = random.Random(900 + seed)
        out.append(land(Landing(pad=ship_course, seed=seed, start=(0.0, 0.0), height=5.5, sea=sea,
                                sea_start=rng.uniform(0.0, 300.0), hold_first=12.0, seconds=240.0,
                                sink_accel=5.0, climb_accel=0.17, climb_lag=0.3, climb_delay=0.22,
                                params=LandingParams(**params))))
    return out


def test_meeting_with_a_still_deck_takes_as_long_as_the_recorded_commits():
    from ship_landing.deck_prediction import DeckPredictor
    deck = DeckPredictor(min_span=5.0)
    for i in range(300):
        deck.add(0.1 * i, 1.0)
    assert deck.fit(30.0)
    tau, rate = LeanLander().meeting_with_deck(30.0, 0.57, -0.07, deck)
    assert 1.0 < tau < 1.5 and abs(rate) < 0.02          # the recorded ones: 0.37 m in 1.23 s


def test_on_a_calm_sea_the_deck_aware_landing_is_as_good_as_the_plain_one():
    results = sea_landings('calm', n=8)
    assert all(r.landed for r in results)
    assert max(r.error for r in results) < 0.05
    assert all(0.4 < r.touch_speed < 0.6 for r in results)


def test_timing_the_touchdown_softens_it_in_a_moderate_sea():
    timed = sea_landings('moderate')
    untimed = sea_landings('moderate', time_touchdown=False)
    assert all(r.landed for r in timed) and all(r.landed for r in untimed)
    assert max(r.error for r in timed) < 0.10
    worst = lambda results: sorted(r.touch_speed for r in results)[-2]     # noqa: E731
    assert worst(timed) < 0.70                      # a still deck is met at 0.5 m/s
    assert worst(timed) < worst(untimed) - 0.10
    assert max(r.deck_rate for r in timed) < 0.25   # never a deck coming up fast


def lost(track, now):
    """The same tracker moved on to `now` without a sighting since."""
    track.predict(now, (0.0, 0.0))
    return track


def test_pad_lost_just_above_the_deck_while_committed_finishes_the_descent():
    # Everything together, light wind: a drone that had reached the deck believed itself
    # 0.4 m up, had not seen the pad for 1.5 s, and climbed away into the wind.
    lander = LeanLander()
    track = track_at(0.05, 0.0, 0.5)
    lander.update(10.0, track, math.pi / 2)
    lander.state, lander.state_since, lander.lowest_time = 'COMMIT', 10.0, 10.0
    leaning = lander.update(10.05, lost(track, 10.05), math.pi / 2)
    assert leaning.roll != 0.0 or leaning.pitch != 0.0
    blind = lander.update(11.0, lost(track, 11.0), math.pi / 2)             # 0.95 s unseen: lost
    assert lander.state == 'COMMIT'
    assert blind.throttle < -0.2 and (blind.roll, blind.pitch) == (leaning.roll, leaning.pitch)
    lander.update(11.5, lost(track, 11.5), math.pi / 2)
    assert lander.state == 'COMMIT'                                         # 0.3 m at 0.55 m/s, and a margin
    lander.update(12.0, lost(track, 12.0), math.pi / 2)
    assert lander.state == 'CONTACT'


def test_pad_lost_higher_up_while_committed_still_means_climb():
    lander = LeanLander()
    track = track_at(0.0, 0.0, 0.9)
    lander.state, lander.state_since, lander.lowest_time = 'COMMIT', 10.0, 10.0
    lander.update(11.0, lost(track, 11.0), math.pi / 2)
    assert lander.state == 'CLIMB'


def test_seeing_the_pad_again_ends_the_blind_descent():
    lander = LeanLander()
    track = track_at(0.0, 0.0, 0.5)
    lander.state, lander.state_since, lander.lowest_time = 'COMMIT', 10.0, 10.0
    lander.update(11.0, lost(track, 11.0), math.pi / 2)
    assert lander.blind_until is not None
    track.update(11.1, 0.0, 0.0, 0.45)
    lander.update(11.1, lost(track, 11.1), math.pi / 2)
    assert lander.state == 'COMMIT' and lander.blind_until is None
