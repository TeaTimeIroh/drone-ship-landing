import pytest

from ship_landing.touchdown import rates_at_touchdown


def descent(rate=0.4, deck_rate=-0.1, stand_for=0.0, step=0.02):
    """Heights of a drone coming down at `rate` onto a deck moving at `deck_rate`, then standing on it."""
    history, t, gap, pad = [], 0.0, 0.8, 0.0
    while gap > 0.20:
        history.append((t, gap, pad))
        t, gap, pad = t + step, gap - rate * step, pad + deck_rate * step
    for _ in range(int(stand_for / step)):
        history.append((t, 0.20, pad))
        t, pad = t + step, pad + deck_rate * step
    return history


def test_measured_as_it_touches_the_closing_speed_is_the_descent():
    closing, deck = rates_at_touchdown(descent())
    assert closing == pytest.approx(0.4, abs=0.02) and deck == pytest.approx(-0.1, abs=0.01)


def test_noticed_a_second_late_it_is_still_the_speed_at_which_they_met():
    # With everything together, 5 of 15 landings were recorded as closing at nothing: the lander
    # was still finishing its descent on a drone that already stood on the deck.
    closing, deck = rates_at_touchdown(descent(stand_for=1.0))
    assert closing == pytest.approx(0.4, abs=0.05) and deck == pytest.approx(-0.1, abs=0.01)


def test_not_down_yet_means_now():
    history = [h for h in descent() if h[1] > 0.4]
    closing, _ = rates_at_touchdown(history)
    assert closing == pytest.approx(0.4, abs=0.02)


def test_too_little_to_go_on():
    assert rates_at_touchdown([]) == (None, None)
    assert rates_at_touchdown([(0.0, 0.5, 0.0), (0.01, 0.5, 0.0)]) == (None, None)
