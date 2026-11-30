"""What the demo video needs besides ROS: frame timing, the optional inset, the flight's times.

A recording of the simulator's window plays at whatever speed the simulator managed,
which on this machine is half of real time and uneven. The demo is recorded from a
camera inside the simulation instead, and every frame is placed by its simulation
time, so the video plays at the speed things happened.
"""
import csv

import cv2

FONT = cv2.FONT_HERSHEY_SIMPLEX


class FrameClock:
    """How many times to write each incoming frame so that the video keeps simulation time."""

    def __init__(self, fps):
        self.period = 1.0 / fps
        self.next_time = None

    def copies(self, stamp):
        if self.next_time is None:
            self.next_time = stamp
        if stamp - self.next_time > 5.0:          # a long hole (the simulator was paused): do not fill it
            self.next_time = stamp
        count = 0
        while self.next_time <= stamp + 1e-9:
            count += 1
            self.next_time += self.period
        return count


def add_inset(frame, inset, width=360, margin=16, label='Drone camera'):
    """Draw `inset` (the drone's own view) in the top right corner of `frame`, in place."""
    if inset is None:
        return frame
    height = int(round(inset.shape[0] * width / inset.shape[1]))
    small = cv2.resize(inset, (width, height), interpolation=cv2.INTER_AREA)
    if small.ndim == 2:
        small = cv2.cvtColor(small, cv2.COLOR_GRAY2BGR)
    x0 = frame.shape[1] - width - margin
    y0 = margin
    if x0 < 0 or y0 + height > frame.shape[0]:
        return frame
    frame[y0:y0 + height, x0:x0 + width] = small
    cv2.rectangle(frame, (x0 - 1, y0 - 1), (x0 + width, y0 + height), (255, 255, 255), 2)
    cv2.putText(frame, label, (x0 + 8, y0 + height - 10), FONT, 0.55, (0, 0, 0), 5, cv2.LINE_AA)
    cv2.putText(frame, label, (x0 + 8, y0 + height - 10), FONT, 0.55, (255, 255, 255), 2, cv2.LINE_AA)
    return frame


def flight_span(path, before=14.0, after=6.0):
    """(start, end) in simulation time of the part of a flight worth showing.

    From `before` seconds ahead of the flight recording's first row, which is the climb
    off the deck that the landing node does not record, to `after` seconds past the
    touchdown, or to the last row if the flight never touched down.
    """
    with open(path, newline='') as handle:
        rows = [row for row in csv.DictReader(handle) if row.get('time')]
    if not rows:
        raise ValueError(f'{path} has no rows')
    first, last = float(rows[0]['time']), float(rows[-1]['time'])
    touchdown = next((float(row['time']) for row in rows if row.get('landing') in ('CONTACT', 'contact')), None)
    return first - before, (touchdown + after if touchdown is not None else last), touchdown
