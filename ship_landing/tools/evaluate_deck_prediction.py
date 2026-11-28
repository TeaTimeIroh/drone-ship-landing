#!/usr/bin/env python3
"""How well the deck's motion can be predicted from a recorded check flight.

    python3 tools/evaluate_deck_prediction.py docs/checks/deck_check_moderate [more folders]

Replays the recording of a "tracker over the moving deck" flight through
DeckPredictor, exactly as a landing would feed it (the drone's own height minus the
tracked height above the pad, only while the pad is in view), and compares what it
says about the pad's height and rate of climb now and up to 3 s ahead with the truth
from Gazebo. No simulator needed.
"""
import csv
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ship_landing.deck_prediction import DeckPredictor  # noqa: E402

HORIZONS = (0.0, 0.5, 1.0, 1.5, 2.0, 3.0)


def interpolate(times, values, t):
    lo, hi = 0, len(times) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if times[mid] <= t:
            lo = mid
        else:
            hi = mid
    w = (t - times[lo]) / (times[hi] - times[lo])
    return values[lo] + w * (values[hi] - values[lo])


def rms(values):
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else float('nan')


def evaluate(folder):
    with open(Path(folder) / 'hold.csv', newline='') as handle:
        rows = [r for r in csv.DictReader(handle) if r['phase'] == 'hold']
    for r in rows:
        for key in ('time', 'age', 'height', 'true_height', 'drone_z', 'climb'):
            r[key] = float(r[key])
    # From the moment the drone has stopped coming down to its hold height.
    settled = sorted(r['drone_z'] for r in rows[-len(rows) // 3:])[len(rows) // 6]
    first = next(i for i in range(len(rows)) if all(abs(r['drone_z'] - settled) < 0.25 for r in rows[i:]))
    rows = rows[first:]
    times = [r['time'] for r in rows]
    truth = [r['drone_z'] - r['true_height'] for r in rows]
    true_rate = [(truth[min(i + 3, len(rows) - 1)] - truth[max(i - 3, 0)])
                 / (times[min(i + 3, len(rows) - 1)] - times[max(i - 3, 0)]) for i in range(len(rows))]
    predictor = DeckPredictor()
    height_error = {h: [] for h in HORIZONS}
    rate_error = {h: [] for h in HORIZONS}
    hold_last = {h: [] for h in HORIZONS}
    tracker_rate_error = []
    last_seen = None
    for i, r in enumerate(rows):
        if r['age'] < 0.12:
            last_seen = r['drone_z'] - r['height']
            predictor.add(r['time'], last_seen)
        if i % 4 or not predictor.fit(r['time']):
            continue
        tracker_rate_error.append(-r['climb'] - true_rate[i])          # the tracker's own rate, for comparison
        for h in HORIZONS:
            t = r['time'] + h
            if t > times[-1] - 0.2:
                continue
            actual = interpolate(times, truth, t)
            height_error[h].append(predictor.height(t) - actual)
            rate_error[h].append(predictor.rate(t) - interpolate(times, true_rate, t))
            hold_last[h].append(last_seen - actual)
    swing = 0.5 * (max(truth) - min(truth))
    lines = [f'## {Path(folder).name}', '',
             f'The pad moved {swing:.2f} m either side of its mean, at up to {max(abs(v) for v in true_rate):.2f} m/s. '
             f'{len(height_error[0.0])} predictions over {times[-1] - times[0]:.0f} s.', '',
             '| Looking ahead | Height: typical error | worst | Same, assuming the pad stays where it was last seen '
             '| Rate of climb: typical error | worst |', '|---|---|---|---|---|---|']
    for h in HORIZONS:
        if not height_error[h]:
            continue
        lines.append(f'| {h:.1f} s | {100 * rms(height_error[h]):.1f} cm | {100 * max(abs(e) for e in height_error[h]):.1f} cm '
                     f'| {100 * rms(hold_last[h]):.1f} cm | {rms(rate_error[h]):.2f} m/s '
                     f'| {max(abs(e) for e in rate_error[h]):.2f} m/s |')
    lines += ['', f"For comparison, the tracker's own rate of climb at the same moments: typical error "
              f'{rms(tracker_rate_error):.2f} m/s, worst {max(abs(e) for e in tracker_rate_error):.2f} m/s.', '']
    return '\n'.join(lines)


if __name__ == '__main__':
    folders = sys.argv[1:] or ['results/deck_check_moderate']
    print('# Predicting the deck from the recorded check flights\n')
    for folder in folders:
        print(evaluate(folder))
