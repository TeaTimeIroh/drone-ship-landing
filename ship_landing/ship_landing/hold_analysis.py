"""How well the drone held over the pad, from a hold_over_pad recording. No ROS."""
import csv
import math


def load(path):
    rows = []
    with open(path, newline='') as f:
        for row in csv.DictReader(f):
            rows.append({k: (v if k in ('phase', 'landing') else float(v)) for k, v in row.items()})
    return rows


def percentile(values, share):
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(share * len(ordered)))]


def rms(values):
    return math.sqrt(sum(v * v for v in values) / len(values))


def deck_lines(rows):
    """What a moving deck did and how well the tracker followed it. Nothing for a deck at rest or old recordings."""
    if 'deck_heave' not in rows[0] or len(rows) < 100:
        return []
    from ship_landing.deck_motion import pad_offset
    if max(max(abs(r['deck_heave']), abs(r['deck_roll']), abs(r['deck_pitch'])) for r in rows) < 0.002:
        return []
    # Only the part where the drone holds its own height: after any descent to the hold height.
    settled = sorted(r['drone_z'] for r in rows[-len(rows) // 3:])[len(rows) // 6]
    first = next(i for i in range(len(rows)) if all(abs(r['drone_z'] - settled) < 0.25 for r in rows[i:]))
    rows = rows[first:]
    if len(rows) < 100:
        return ['- Too little time at a steady height to judge the deck motion.']
    offsets = [pad_offset(r['deck_heave'], r['deck_roll'], r['deck_pitch']) for r in rows]
    span = rows[-1]['time'] - rows[0]['time']

    def slope(values, i, k=3):
        a, b = max(0, i - k), min(len(rows) - 1, i + k)
        return (values[b] - values[a]) / (rows[b]['time'] - rows[a]['time'])

    true_height = [r['true_height'] for r in rows]
    true_rate = [slope(true_height, i) for i in range(len(rows))]
    pad_up = [o[2] for o in offsets]
    pad_rate = [slope(pad_up, i) for i in range(len(rows))]
    drone_rate = [slope([r['drone_z'] for r in rows], i) for i in range(len(rows))]
    height_error = [r['height'] - r['true_height'] for r in rows]
    rate_error = [r['climb'] - v for r, v in zip(rows, true_rate)]
    # How late the tracker's rate is: the shift that makes it fit the true one best.
    step = span / (len(rows) - 1)
    best = min(range(0, 16), key=lambda n: sum(
        (rows[i]['climb'] - true_rate[i - n]) ** 2 for i in range(n, len(rows))) / (len(rows) - n))
    mean_height_error = sum(height_error) / len(height_error)
    return [
        '',
        f'**The deck in motion** ({span:.0f} s with the drone at a steady height):',
        '',
        f'- Deck: heave {min(r["deck_heave"] for r in rows):+.2f} to {max(r["deck_heave"] for r in rows):+.2f} m, '
        f'roll up to {math.degrees(max(abs(r["deck_roll"]) for r in rows)):.1f} deg, '
        f'pitch up to {math.degrees(max(abs(r["deck_pitch"]) for r in rows)):.1f} deg',
        f'- The pad itself: {min(pad_up):+.2f} to {max(pad_up):+.2f} m up and down, at up to '
        f'{max(abs(v) for v in pad_rate):.2f} m/s; {100 * min(o[1] for o in offsets):+.1f} to '
        f'{100 * max(o[1] for o in offsets):+.1f} cm sideways, {100 * min(o[0] for o in offsets):+.1f} to '
        f'{100 * max(o[0] for o in offsets):+.1f} cm fore and aft',
        f'- The drone meanwhile: its own height varied by {max(r["drone_z"] for r in rows) - min(r["drone_z"] for r in rows):.2f} m, '
        f'moving up or down at up to {max(abs(v) for v in drone_rate):.2f} m/s',
        f'- Height above the pad as tracked: on average {100 * mean_height_error:+.1f} cm from the truth, '
        f'typical error around that {100 * rms([e - mean_height_error for e in height_error]):.1f} cm, '
        f'worst {100 * max(abs(e) for e in height_error):.1f} cm',
        f'- Rate of change of that height as tracked: typical error {rms(rate_error):.2f} m/s, worst '
        f'{max(abs(e) for e in rate_error):.2f} m/s, against a true rate of up to {max(abs(v) for v in true_rate):.2f} m/s; '
        f'the tracked rate runs about {best * step:.2f} s late',
    ]


def to_markdown(rows, title='Holding over the pad by lean angle'):
    hold = [r for r in rows if r['phase'] == 'hold']
    if len(hold) < 40:
        return f'# {title}\n\nThe hold phase is too short to analyse ({len(hold)} rows).\n'
    start = hold[0]['time']
    gap = [(r['time'] - start, math.hypot(r['true_east'], r['true_north'])) for r in hold]
    arrival = next((t for t, d in gap if d < 0.3), None)
    lines = [f'# {title}', '',
             f'- Hold phase: {gap[-1][0]:.0f} s, starting {gap[0][1]:.2f} m from the pad centre, '
             f'{hold[0]["true_height"]:.1f} m above the pad']
    if arrival is None:
        lines.append(f'- The drone never came within 0.3 m of the pad centre; closest {min(d for _, d in gap):.2f} m')
        return '\n'.join(lines) + '\n'
    after = [(r, d) for r, (t, d) in zip(hold, gap) if t > arrival + 3.0]
    lines.append(f'- First within 0.3 m of the centre after {arrival:.1f} s')
    if len(after) < 40:
        lines.append('- Too little time after arriving to judge the hold.')
        return '\n'.join(lines) + '\n'
    distances = [d for _, d in after]
    tracker = [math.hypot(r['east'] - r['true_east'], r['north'] - r['true_north']) for r, _ in after]
    lean = [math.hypot(r['lean_forward'], r['lean_left']) for r, _ in after]
    seen = sum(1 for r, _ in after if r['age'] < 0.5) / len(after)
    mean_east = sum(r['true_east'] for r, _ in after) / len(after)
    mean_north = sum(r['true_north'] for r, _ in after) / len(after)
    lines += [
        f'- From 3 s after arriving ({after[-1][0]["time"] - after[0][0]["time"]:.0f} s): distance from the pad centre '
        f'median {100 * percentile(distances, 0.5):.1f} cm, 95% within {100 * percentile(distances, 0.95):.1f} cm, '
        f'worst {100 * max(distances):.1f} cm',
        f'- Average position of the pad relative to the drone in that time: {100 * mean_east:+.1f} cm east, '
        f'{100 * mean_north:+.1f} cm north (a steady offset shows here)',
        f"- The tracker's error in that time: typical {100 * rms(tracker):.1f} cm, worst {100 * max(tracker):.1f} cm; "
        f'pad in view {100 * seen:.0f}% of the time',
        f'- Lean commanded: typical {rms(lean):.1f} deg, largest {max(lean):.1f} deg',
        f'- Height above the pad: {min(r["true_height"] for r, _ in after):.2f} to '
        f'{max(r["true_height"] for r, _ in after):.2f} m',
    ]
    lines += deck_lines([r for r, _ in after])
    return '\n'.join(lines) + '\n'
