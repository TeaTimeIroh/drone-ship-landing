"""When the drone really met the deck, and how fast, from Gazebo's true positions. No ROS.

For the records only; the landing does not use any of this.
"""

DOWN = 0.225         # m: the drone's centre is 0.20 m above the pad when it stands on it


def rates_at_touchdown(history, span=0.25, down=DOWN):
    """(closing speed, the pad's own rate of climb) at the moment the drone came down, or (None, None).

    `history` is a sequence of (time, the drone's height above the pad, the pad's height, ...),
    oldest first, ending now. The lander can notice that it is down some time after it is:
    with a poor camera it may still be finishing its descent on a drone that already stands
    on the deck. Measured then, the two would be closing at nothing. So the moment is taken
    from the heights themselves: the start of the last stretch in which the drone was down.
    If it is not down yet, the moment is now.
    """
    if len(history) < 2:
        return None, None
    end = len(history) - 1
    while end > 0 and history[end][1] <= down and history[end - 1][1] <= down:
        end -= 1
    last = history[end]
    first = next((h for h in history[:end + 1] if last[0] - h[0] <= span), history[0])
    dt = last[0] - first[0]
    if dt < 0.05:
        return None, None
    return (first[1] - last[1]) / dt, (last[2] - first[2]) / dt
