"""Where the deck will be a second or two from now. No ROS in here.

A deck in a seaway goes up and down in a mix of slow swings whose periods lie in a
known band. Over half a minute such a motion is well described by a constant plus a
dozen sine waves of fixed periods spread across that band, and a description of that
kind can be read off at a time that has not come yet.

`DeckPredictor` is fed the pad's height as the drone sees it,

    pad height = the drone's own height - the tracked height of the drone above the pad

keeps the last half minute, fits the sine waves to it by least squares, and answers
with the pad's height and its rate of change at any time near now. The fit is held
back a little (ridge regression), which keeps it from chasing the noise in the camera's
range with large waves that cancel inside the window and blow up outside it.

What it cannot know is in its assumption: that the motion is made of swings with
periods between about 3.5 and 12 s and that the next two seconds will be like the
last thirty. A deck hit by a single odd wave does not announce it.
"""
import math
from collections import deque

import numpy as np


class DeckPredictor:
    def __init__(self, window=30.0, waves=12, shortest_period=3.5, longest_period=12.0, ridge=3e-3,
                 min_span=25.0, min_samples=60, refit_every=0.2, max_gap=3.0):
        self.window = window                 # s of history that is kept and fitted
        self.frequencies = np.linspace(1.0 / longest_period, 1.0 / shortest_period, waves)    # Hz
        self.ridge = ridge
        self.min_span = min_span             # s of history before any answer is given
        self.min_samples = min_samples
        self.refit_every = refit_every       # s between fits; in between the last one is reused
        self.max_gap = max_gap               # s without a sighting after which the history starts again
        self.samples = deque()               # (time, pad height, weight)
        self.coefficients = None
        self.origin = None                   # the time the fitted waves are counted from
        self.fitted_at = None
        self.residual = None                 # m, typical distance of the samples from the fit

    def add(self, t, height, weight=1.0):
        """One more sighting of the pad's height. `weight` says how much it counts: the camera's
        range is worse from high up, so a caller can pass, say, 1 / gap^2."""
        if self.samples and t - self.samples[-1][0] > self.max_gap:
            # The history has to be one unbroken watch. A few sightings from the climb after take-off
            # and a few from the descent half a minute later span 25 s between them and say nothing
            # about the time in between; two recorded landings were let down on a fit like that.
            self.clear()
        self.samples.append((t, height, weight))
        while self.samples and t - self.samples[0][0] > self.window:
            self.samples.popleft()

    def clear(self):
        self.samples.clear()
        self.coefficients = self.fitted_at = self.residual = None

    @property
    def span(self):
        return self.samples[-1][0] - self.samples[0][0] if self.samples else 0.0

    def _basis(self, times):
        phase = 2.0 * math.pi * self.frequencies[None, :] * (np.asarray(times, dtype=float)[:, None] - self.origin)
        return np.hstack([np.ones((len(times), 1)), np.cos(phase), np.sin(phase)])

    def _rate_basis(self, times):
        omega = 2.0 * math.pi * self.frequencies[None, :]
        phase = omega * (np.asarray(times, dtype=float)[:, None] - self.origin)
        return np.hstack([np.zeros((len(times), 1)), -omega * np.sin(phase), omega * np.cos(phase)])

    def fit(self, now):
        """Fit the waves to the history. True if there is a fit to answer from."""
        if self.fitted_at is not None and 0.0 <= now - self.fitted_at < self.refit_every:
            return True
        if len(self.samples) < self.min_samples or self.span < self.min_span:
            self.coefficients = None
            return False
        times = np.array([s[0] for s in self.samples])
        heights = np.array([s[1] for s in self.samples])
        self.origin = now
        basis = self._basis(times)
        penalty = self.ridge * len(heights) * np.eye(basis.shape[1])
        penalty[0, 0] = 0.0                  # the constant is not held back
        weights = np.array([s[2] for s in self.samples])
        weights = weights / weights.mean()
        weighted = basis * weights[:, None]
        self.coefficients = np.linalg.solve(basis.T @ weighted + penalty, weighted.T @ heights)
        self.residual = float(np.sqrt(np.mean(weights * (basis @ self.coefficients - heights) ** 2)))
        self.fitted_at = now
        return True

    @property
    def ready(self):
        return self.coefficients is not None

    def height(self, t):
        """The pad's height at time t, or None without a fit."""
        if self.coefficients is None:
            return None
        return float(self._basis([t])[0] @ self.coefficients)

    def rate(self, t):
        """The pad's rate of climb at time t, m/s, or None without a fit."""
        if self.coefficients is None:
            return None
        return float(self._rate_basis([t])[0] @ self.coefficients)

    def mean(self):
        """The height the pad swings about."""
        return None if self.coefficients is None else float(self.coefficients[0])

    def swing(self):
        """How far the pad goes either side of its mean, by the fit over the history.

        Read off the fit and not off the samples, which from high up are noisy enough to
        make a still deck look as if it moved.
        """
        if self.coefficients is None:
            return 0.0
        times = np.linspace(self.samples[0][0], self.samples[-1][0], 120)
        fitted = self._basis(times) @ self.coefficients
        return float(max(fitted.max() - self.coefficients[0], self.coefficients[0] - fitted.min()))
