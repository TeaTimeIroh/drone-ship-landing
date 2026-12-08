"""Land on the pad by leaning and by the throttle stick, from the camera-only tracker. No ROS.

lean_control.PadHold keeps the drone over the pad. This adds the way down:

    APPROACH   hold the height until the drone is over the pad and moving with it
    DESCEND    come down while inside a cone that narrows towards the pad; pause when outside
    WAIT       close above the pad, hold until centred and matched in speed for a moment
    COMMIT     the short drop that is left, without pausing
    CONTACT    on the pad: level sticks, throttle stick at the bottom, until the motors stop
    CLIMB      pad lost from view: level the drone and climb to find it again
    FAILED     pad not found again; the caller takes the drone back

The drone is steered the whole way by PadHold, including during COMMIT, because the
small marker stays in view almost to the pad. Height is the tracker's: the drone's
centre above the pad's surface.

On a deck that goes up and down the same stages are flown differently, when `update`
is also given the drone's own height and a DeckPredictor (deck_prediction.py):

    DESCEND    to a height of its own, above the top of the deck's swing, and not lower
               than 2 m above the pad until the deck's motion is known
    WAIT       hold that height, not the gap: the deck comes and goes underneath
    COMMIT     started when the deck is predicted to be near the top of its swing, or
               falling gently, at the moment the drone will meet it

A drone that cannot change its rate of descent quickly cannot follow a deck; it can
choose when to go.
"""
import math
from dataclasses import dataclass, field

from ship_landing.lean_control import HoldParams, PadHold, StickMap


def deck_sample_weight(gap):
    """How much a sighting of the pad from `gap` metres above it should count for the DeckPredictor.

    None from more than 3 m up: the camera's range is a couple of per cent long, so as the
    drone comes down the pad seems to creep upwards, and a predictor shown that mistakes
    it for part of the deck's motion. Below 3 m the creep is under 5 cm.
    """
    if gap is None or gap > 3.0:
        return None
    return 1.0 / max(gap, 1.0)


STANDING = 0.20          # m, the height of the drone's centre above the pad when it stands on it


@dataclass
class ThrottleMap:
    """Throttle stick for a climb rate in ALT_HOLD: nothing inside the dead zone, then linear."""

    dead_zone: float = 0.2     # stick travel either side of centre that holds the height
    full_rate: float = 2.5     # m/s at full stick

    def stick(self, climb_rate):
        if abs(climb_rate) < 0.01:
            return 0.0
        return math.copysign(min(1.0, self.dead_zone + (1.0 - self.dead_zone) * abs(climb_rate) / self.full_rate),
                             climb_rate)


@dataclass
class LandingParams:
    arrive_gap: float = 0.30         # m, "over the pad" for starting the descent
    arrive_speed: float = 0.30       # m/s, relative
    cone_base: float = 0.08          # m, allowed gap at the pad
    cone_slope: float = 0.06         # m of extra allowed gap per metre of height
    descent_fast: float = 0.5        # m/s, high up
    brake: float = 0.08              # m/s^2, the descent slows towards the waiting height at this rate.
    #                                  In ALT_HOLD this drone took about 3 s to stop a 0.5 m/s descent
    #                                  (0.17 m/s^2), so half of that is planned for
    rate_gain: float = 0.5           # extra throttle per m/s that the measured descent differs from the planned one
    wait_height: float = 0.60        # m, drone centre above the pad (its legs are then about 0.4 m above it)
    hold_gain: float = 1.0           # 1/s, climb rate per metre of height error while waiting
    commit_gap: float = 0.05         # m
    commit_speed: float = 0.10       # m/s, relative
    commit_hold: float = 0.4         # s these must hold
    commit_accel: float = 0.15       # m/s2: the pad's own change of velocity, as tracked, must be under this
    patience: float = 8.0            # s of waiting after which the two limits start to widen
    widen_per_second: float = 0.01   # m (and m/s) wider per second beyond that, up to three times the limit
    commit_descent: float = 0.5      # m/s
    contact_height: float = 0.24     # m, the drone stands on the pad with its centre 0.20 m above it
    stall_time: float = 0.6          # s without getting lower during COMMIT also counts as contact
    near_pad: float = 0.35           # m, but only this close to the pad; so does losing the marker there
    # Losing the marker during the committed descent, higher than `near_pad` but below this,
    # does not turn the drone back: it finishes the descent blind, keeping its lean, for as
    # long as the remaining height should take plus `blind_margin`, and then takes itself to
    # be down. In the flights with everything together one drone reached the deck 9 cm from
    # the centre, had not seen the pad for 1.5 s, believed itself 0.4 m up, and climbed away.
    commit_through: float = 0.6      # m
    blind_margin: float = 0.4        # s
    touch_time: float = 0.3          # s at the pad's height outside COMMIT after which the drone is taken to stand on it
    touch_seen: float = 0.4          # s: and only while the pad was seen this recently, not on a height carried forward
    press_time: float = 0.6          # s of pressing down gently on contact before the throttle goes to the bottom
    lost_after: float = 0.8          # s without a detection
    climb_rate: float = 0.4          # m/s while looking for the pad again
    give_up_after: float = 6.0       # s
    # On a moving deck (see the top of this file):
    deck_clear: float = 0.60         # m between the drone's centre and the top of the deck's swing while waiting
    swing_margin: float = 1.15       # the swing seen so far is taken to be this much larger
    unknown_deck_gap: float = 2.2    # m above the pad to stay until the deck's motion is known, which takes
    #                                  25 s of watching it from below 3 m
    deck_rate_min: float = -0.30     # m/s, the deck may be falling this fast when the drone meets it
    deck_rate_max: float = 0.10      # m/s, or rising this fast
    deck_low: float = 0.3            # and it must then be this share of its swing below its mean, or lower
    look_ahead: float = 3.5          # s, no meeting further off than this is planned for
    commit_delay: float = 0.18       # s before the drone answers the commit,
    commit_lag: float = 0.44         # s over which its descent then builds up, and
    commit_reached: float = 0.55     # m/s, the descent it settles at when asked for `commit_descent`. Fitted to the
    #                                  15 timed landings of step 6c, whose descents ran 1.6 to 2.6 s. The first
    #                                  values (0.30 s, 0.30 s, 0.50 m/s) came from descents of about a second
    #                                  over a still deck and put the drone 6 cm too high after 2 s; over a deck
    #                                  that is falling away at 0.3 m/s that is 0.3 s of timing.
    rest_height: float = 0.20        # m, the drone's centre above the pad when it stands on it
    deck_patience: float = 30.0      # s of waiting for a good moment after which the two rate limits widen
    deck_widen: float = 0.01         # m/s wider per second beyond that, up to 0.25 m/s
    deck_lost_after: float = 1.5     # s without a detection over a moving deck (close above it the marker is
    #                                  read less reliably, and climbing away at every gap gets nowhere)
    time_touchdown: bool = True      # False: commit as soon as centred, whatever the deck is doing
    hold: HoldParams = field(default_factory=HoldParams)


@dataclass
class Sticks:
    roll: float = 0.0
    pitch: float = 0.0
    throttle: float = 0.0


class LeanLander:
    def __init__(self, params=None, sticks=None, throttle=None):
        self.params = params or LandingParams()
        self.hold = PadHold(self.params.hold, sticks or StickMap())
        self.throttle = throttle or ThrottleMap()
        self.state = 'APPROACH'
        self.state_since = None
        self.good_since = None
        self.lowest = None
        self.lowest_time = None
        self.final_attempts = 0
        self.contact_time = None
        self.touch_since = None
        self.touched_early = False
        self.blind_until = None          # when a descent being finished without sight of the pad is taken as done
        self.last_lean = (0.0, 0.0)      # the roll and pitch sticks last given while the pad was in sight
        self.reason = ''
        self.meeting = None              # (seconds to the meeting, deck rate then), the last one worked out
        self.planned_meeting = None      # the same, as it stood when the commit was made

    def _enter(self, state, now, reason=''):
        self.state, self.state_since, self.reason = state, now, reason
        self.good_since = None
        self.blind_until = None
        if state == 'CONTACT':
            self.contact_time = now
        if state == 'COMMIT':
            self.final_attempts += 1
            self.lowest, self.lowest_time = None, now

    def _held(self, condition, now, seconds):
        """True once `condition` has been true for `seconds` without a break."""
        if not condition:
            self.good_since = None
            return False
        if self.good_since is None:
            self.good_since = now
        return now - self.good_since >= seconds

    def _pad_steady(self, track, now):
        """True while the pad is not changing its velocity much, or the wait has gone on too long.

        The drop that follows a commit takes over a second, and a pad that is turning round
        is somewhere else by the end of it. The tracker follows a turning pad well enough to
        look centred on it, so being centred is not enough reason to go. A pad that never
        stops turning, on a circle, is accepted once the patience has run out.
        """
        p = self.params
        if now - self.state_since > p.patience:
            return True
        return math.hypot(*track.pad_accel) < p.commit_accel

    def _slack(self, now):
        """How much wider the commit limits are by now: a drone that cannot quite centre must still land."""
        p = self.params
        waited = now - self.state_since - p.patience
        return max(0.0, min(2.0 * p.commit_gap, p.widen_per_second * waited))

    def contact_sticks(self, now):
        """Level, pressing down gently at first in case the pad is still a little way below, then throttle off."""
        p = self.params
        if now - self.contact_time < p.press_time:
            return Sticks(0.0, 0.0, self.throttle.stick(-p.commit_descent))
        return Sticks(0.0, 0.0, -1.0)

    def meeting_with_deck(self, now, gap_height, own_climb, deck):
        """When a descent started now would reach the deck, and how fast the deck will then be moving.

        Returns (seconds from now, deck rate of climb then), or None if they do not meet
        within `look_ahead`. After `commit_delay` the drone's rate of climb goes from what
        it is now to `commit_reached` downwards with the time constant `commit_lag`.

        `gap_height` is the tracked height above the pad now. The predictor is asked only
        how far the deck will have moved from where it is now, not where it is: its idea
        of the deck's level is a fit through half a minute of ranges taken from further up.
        """
        p = self.params
        deck_now = deck.height(now)
        change = -p.commit_reached - own_climb
        tau = 0.1
        while tau <= p.look_ahead:
            x = max(0.0, tau - p.commit_delay)
            moved = own_climb * tau + change * (x - p.commit_lag * (1.0 - math.exp(-x / p.commit_lag)))
            if gap_height + moved - p.rest_height <= deck.height(now + tau) - deck_now:
                return tau, deck.rate(now + tau)
            tau += 0.05
        return None

    def _good_moment(self, now, gap_height, own_climb, deck):
        p = self.params
        self.meeting = self.meeting_with_deck(now, gap_height, own_climb, deck)
        if not p.time_touchdown:
            return True
        if self.meeting is None:
            return False
        widen = max(0.0, min(0.25, p.deck_widen * (now - self.state_since - p.deck_patience)))
        swing = deck.swing()
        low_enough = swing < 0.05 or deck.height(now + self.meeting[0]) <= deck.mean() - p.deck_low * swing
        return low_enough and p.deck_rate_min - widen <= self.meeting[1] <= p.deck_rate_max + widen

    def update(self, now, track, yaw, own_height=None, own_climb=0.0, deck=None):
        """Stick positions for this moment. `track` is a RelativeTrack moved on to `now`.

        `own_height`, `own_climb` and `deck` are for a moving deck: the drone's own height
        and rate of climb in whatever reference the DeckPredictor `deck` was fed in.
        """
        p = self.params
        if self.state_since is None:
            self.state_since = now
        if self.state == 'CONTACT':
            return self.contact_sticks(now)
        if self.state == 'FAILED':
            return Sticks()

        age = track.age(now)
        if self.state == 'CLIMB':
            if age < 0.3 and track.ready:
                self._enter('APPROACH', now, 'pad found again')
            elif now - self.state_since > p.give_up_after:
                self._enter('FAILED', now, f'the pad was not seen for {p.give_up_after:.0f} s')
                return Sticks()
            else:
                return Sticks(0.0, 0.0, self.throttle.stick(p.climb_rate))
        moving_deck = deck is not None and own_height is not None
        if age > (p.deck_lost_after if moving_deck else p.lost_after) or not track.ready or track.height is None:
            if self.state == 'COMMIT' and track.height is not None and track.height < p.near_pad:
                # Too close for the camera on the way down: this is the pad arriving, not the pad lost.
                self._enter('CONTACT', now, 'reached the pad (marker too close to see)')
                return self.contact_sticks(now)
            if self.state == 'COMMIT' and track.height is not None and (
                    self.blind_until is not None or track.height < p.commit_through):
                if self.blind_until is None:
                    left = max(0.0, track.height - STANDING) / p.commit_reached
                    self.blind_until = now + left + p.blind_margin
                if now >= self.blind_until:
                    self._enter('CONTACT', now, 'finished the descent without seeing the pad')
                    return self.contact_sticks(now)
                return Sticks(self.last_lean[0], self.last_lean[1], self.throttle.stick(-p.commit_descent))
            self._enter('CLIMB', now, 'pad lost from view')
            return Sticks(0.0, 0.0, self.throttle.stick(p.climb_rate))
        self.blind_until = None

        command = self.hold.command(track, yaw)
        gap, speed, height = math.hypot(*track.position), track.speed(), track.height
        climb = 0.0

        if self.state != 'COMMIT':
            # Standing on the pad without having meant to: accept it and not take off again.
            # The height must come from a recent sighting. In the flight with every condition
            # at its worst, sightings a second apart sent the believed height below zero with
            # the drone 0.8 m up; that was taken for standing on the pad and the motors stopped.
            if height > p.contact_height or age > p.touch_seen:
                self.touch_since = None
            elif self.touch_since is None:
                self.touch_since = now
            elif now - self.touch_since >= p.touch_time:
                self.touched_early = True
                self._enter('CONTACT', now, 'touched the pad before committing')
                return self.contact_sticks(now)

        if self.state == 'APPROACH':
            if self._held(gap < p.arrive_gap and speed < p.arrive_speed, now, 1.0):
                self._enter('DESCEND', now)
        elif moving_deck and self.state in ('DESCEND', 'WAIT'):
            known = deck.fit(now)
            if known:
                # Wait above the top of the swing: the deck's mean height, its swing and a clearance.
                above = own_height - (deck.mean() + p.swing_margin * deck.swing() + p.deck_clear)
            else:
                above = height - p.unknown_deck_gap
            inside = gap < p.cone_base + p.cone_slope * height
            if self.state == 'DESCEND':
                if above <= 0.05:
                    if known:
                        self._enter('WAIT', now)
                    else:
                        climb = -p.rate_gain * own_climb            # hold here until the deck is known
                else:
                    planned = min(p.descent_fast, math.sqrt(2.0 * p.brake * above)) if inside else 0.0
                    climb = max(-2.0 * p.descent_fast, min(0.6, -planned + p.rate_gain * (-planned - own_climb)))
            if self.state == 'WAIT':
                centred = gap < p.commit_gap + self._slack(now) and speed < p.commit_speed + self._slack(now)
                if not known or above > 0.35:
                    self._enter('DESCEND', now)
                elif self._held(centred, now, p.commit_hold) and self._good_moment(now, height, own_climb, deck):
                    self.planned_meeting = self.meeting
                    self._enter('COMMIT', now)
                else:
                    climb = max(-0.3, min(0.6, -p.hold_gain * above - p.rate_gain * own_climb))
        elif self.state == 'DESCEND':
            if height <= p.wait_height + 0.05:
                self._enter('WAIT', now)
            else:
                # Planned descent speed for this height, zero outside the cone; the throttle
                # asks for more or less than that by how far the measured descent is off.
                inside = gap < p.cone_base + p.cone_slope * height
                planned = min(p.descent_fast, math.sqrt(2.0 * p.brake * (height - p.wait_height))) if inside else 0.0
                climb = -planned + p.rate_gain * (-planned - track.climb)
                climb = max(-2.0 * p.descent_fast, min(0.6, climb))
        if self.state == 'WAIT' and not moving_deck:
            if height > p.wait_height + 0.25:
                self._enter('DESCEND', now)
            elif self._held(gap < p.commit_gap + self._slack(now) and speed < p.commit_speed + self._slack(now)
                            and self._pad_steady(track, now), now, p.commit_hold):
                self._enter('COMMIT', now)
            else:
                climb = p.hold_gain * (p.wait_height - height) - p.rate_gain * track.climb
                climb = max(-0.3, min(0.6, climb))
        if self.state == 'COMMIT':
            climb = -p.commit_descent
            if self.lowest is None or height < self.lowest - 0.01:
                self.lowest, self.lowest_time = height, now
            if height <= p.contact_height:
                self._enter('CONTACT', now, 'reached the pad height')
            elif height < p.near_pad and now - self.lowest_time > p.stall_time:
                self._enter('CONTACT', now, 'stopped getting lower')
            if self.state == 'CONTACT':
                return self.contact_sticks(now)
        self.last_lean = (command.roll_stick, command.pitch_stick)
        return Sticks(command.roll_stick, command.pitch_stick, self.throttle.stick(climb))
