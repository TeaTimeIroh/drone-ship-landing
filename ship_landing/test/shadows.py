"""Shadows drawn onto the test images of the pad: an edge, a thin band, and the drone's own.

For measuring what a shadow across the pattern does to the detector without the
simulator. The shapes are laid out in metres on the pad's plane and drawn into the
image at the scale of the camera's height, which is right for a camera looking
nearly straight down. In the simulator the shadows are real ones, cast by the sun
(worlds/ship_sun_*.sdf); these only imitate them.
"""
import math

import cv2
import numpy as np


def _to_pixels(points, centre, scale, turn):
    c, s = math.cos(turn), math.sin(turn)
    return np.array([[centre[0] + scale * (c * x - s * y), centre[1] + scale * (s * x + c * y)] for x, y in points],
                    np.int32)


def shade(image, mask, keep, soft):
    """Darken `image` where `mask` is set, to the fraction `keep`, with an edge `soft` pixels wide."""
    weight = mask.astype(np.float32)
    if soft > 0.3:
        weight = cv2.GaussianBlur(weight, (0, 0), soft)
    out = image.astype(np.float32) * (1.0 - (1.0 - keep) * weight)
    return np.clip(out, 0, 255).astype(np.uint8)


def edge(image, centre, scale, rng, keep=0.4, reach=0.4):
    """Half of the picture in shadow, the boundary passing within `reach` metres of the pad centre."""
    turn, far = rng.uniform(0, 2 * math.pi), 50.0
    offset = rng.uniform(-reach, reach)
    polygon = _to_pixels([(offset, -far), (far, -far), (far, far), (offset, far)], centre, scale, turn)
    mask = np.zeros(image.shape[:2], np.uint8)
    cv2.fillPoly(mask, [polygon], 1)
    return shade(image, mask, keep, 0.01 * scale)


def band(image, centre, scale, rng, keep=0.4, width=0.10, reach=0.4):
    """A thin shadow such as a mast's, `width` metres wide, across the pad."""
    turn, far = rng.uniform(0, 2 * math.pi), 50.0
    offset = rng.uniform(-reach, reach)
    polygon = _to_pixels([(offset - width / 2, -far), (offset + width / 2, -far),
                          (offset + width / 2, far), (offset - width / 2, far)], centre, scale, turn)
    mask = np.zeros(image.shape[:2], np.uint8)
    cv2.fillPoly(mask, [polygon], 1)
    return shade(image, mask, keep, 0.01 * scale)


def drone(image, centre, scale, rng, keep=0.4, height=1.0, slant=0.15, span=0.55):
    """The drone's own shadow: a body, four arms and four rotor discs, `span` metres across.

    With the sun `slant` (the tangent of its angle from overhead) off the vertical, the
    shadow of a drone `height` metres above the pad centre falls height * slant from it.
    """
    turn = rng.uniform(0, 2 * math.pi)
    where = (height * slant * math.cos(turn), height * slant * math.sin(turn))
    yaw = rng.uniform(0, 2 * math.pi)
    mask = np.zeros(image.shape[:2], np.uint8)
    middle = _to_pixels([where], centre, scale, 0.0)[0]
    cv2.circle(mask, tuple(int(v) for v in middle), max(1, int(0.10 * scale)), 1, -1)
    for k in range(4):
        angle = yaw + math.pi / 4 + k * math.pi / 2
        tip = (where[0] + 0.5 * span * math.cos(angle), where[1] + 0.5 * span * math.sin(angle))
        tip_px = _to_pixels([tip], centre, scale, 0.0)[0]
        cv2.line(mask, tuple(int(v) for v in middle), tuple(int(v) for v in tip_px), 1, max(1, int(0.04 * scale)))
        cv2.circle(mask, tuple(int(v) for v in tip_px), max(1, int(0.12 * scale)), 1, -1)
    return shade(image, mask, keep, max(0.5, 0.004 * height * scale))
