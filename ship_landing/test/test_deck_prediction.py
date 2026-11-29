"""Predicting the deck's height a second or two ahead."""
import math
import random

from ship_landing.deck_motion import DeckMotion, pad_offset
from ship_landing.deck_prediction import DeckPredictor


def pad_heights(sea, seconds, dt=0.05):
    motion = DeckMotion(sea=sea)
    motion.scale = 1.0                       # the sea already fully in
    out = []
    for i in range(int(seconds / dt)):
        motion.step(dt)
        out.append((i * dt, pad_offset(*motion.reference)[2]))
    return out


def test_no_answer_before_there_is_enough_history():
    predictor = DeckPredictor()
    for t, z in pad_heights('moderate', 20.0):
        predictor.add(t, z)
    assert not predictor.fit(20.0) and predictor.height(9.0) is None and predictor.rate(9.0) is None


def test_predicts_a_moderate_sea_two_seconds_ahead_through_noise_and_gaps():
    rng = random.Random(3)
    truth = pad_heights('moderate', 120.0)
    predictor = DeckPredictor()
    errors, naive, rate_errors = [], [], []
    for i, (t, z) in enumerate(truth):
        if i % 2 == 0 and rng.random() > 0.1:                 # 10 Hz, one frame in ten lost
            predictor.add(t, z + rng.gauss(0.0, 0.03))        # 3 cm of noise, as in the check flights
        if t > 40.0 and i % 10 == 0 and i + 45 < len(truth) and predictor.fit(t):
            ahead = truth[i + 40]                             # 2 s later
            errors.append(predictor.height(ahead[0]) - ahead[1])
            naive.append(z - ahead[1])
            true_rate = (truth[i + 41][1] - truth[i + 39][1]) / 0.1
            rate_errors.append(predictor.rate(ahead[0]) - true_rate)
    rms = lambda v: math.sqrt(sum(e * e for e in v) / len(v))      # noqa: E731
    assert rms(errors) < 0.09
    assert rms(errors) < 0.3 * rms(naive)                     # far better than "it stays where it is"
    assert rms(rate_errors) < 0.10


def test_a_still_deck_is_predicted_still():
    rng = random.Random(1)
    predictor = DeckPredictor()
    for i in range(400):
        predictor.add(0.1 * i, 0.4 + rng.gauss(0.0, 0.02))
    assert predictor.fit(40.0)
    assert abs(predictor.height(42.0) - 0.4) < 0.05 and abs(predictor.rate(42.0)) < 0.05
    assert predictor.swing() < 0.1 and abs(predictor.mean() - 0.4) < 0.01


def test_old_history_is_dropped_and_clear_starts_again():
    predictor = DeckPredictor(window=30.0)
    for i in range(1000):
        predictor.add(0.1 * i, 0.0)
    assert predictor.span <= 30.0 + 1e-9
    predictor.clear()
    assert not predictor.ready and predictor.span == 0.0


def test_a_long_gap_in_the_sightings_starts_the_history_again():
    """Sightings from the climb after take-off must not count towards the watch before landing."""
    predictor = DeckPredictor()
    truth = pad_heights('moderate', 40.0)
    for t, z in truth:
        if t < 3.0 or t >= 23.0:                              # seen for 3 s, unseen for 20 s, seen for 17 s
            predictor.add(t, z)
    assert predictor.span < 18.0
    assert not predictor.fit(40.0)                            # 37 s from first to last, yet not 25 s of watching
