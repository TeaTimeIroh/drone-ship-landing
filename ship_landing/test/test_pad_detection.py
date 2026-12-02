"""Check PadDetector against synthetic camera views with a known marker position."""
import math
from pathlib import Path

import cv2
import numpy as np
import pytest

from ship_landing.pad_detection import PadDetector

TEXTURE = Path(__file__).resolve().parents[1] / 'models/aruco_pad/materials/textures/aruco_pad.png'
PAD_SIZE = 1.25          # metres, the whole textured pad
WIDTH, HEIGHT = 640, 480
FOCAL = (WIDTH / 2) / math.tan(1.0)     # horizontal field of view 2.0 rad, as in the simulator
K = np.array([[FOCAL, 0, WIDTH / 2], [0, FOCAL, HEIGHT / 2], [0, 0, 1.0]])


def render(position, yaw_deg=0.0, tilt_deg=0.0, noise=3.0, seed=0):
    """Draw the pad as a camera would see it with the pad centre at `position` (camera frame)."""
    texture = cv2.imread(str(TEXTURE), cv2.IMREAD_GRAYSCALE)
    size = texture.shape[0]
    yaw, tilt = math.radians(yaw_deg), math.radians(tilt_deg)
    rot_z = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    rot_x = np.array([[1, 0, 0], [0, math.cos(tilt), -math.sin(tilt)], [0, math.sin(tilt), math.cos(tilt)]])
    # Pad frame with x right and y down in the texture, so an untilted pad faces the camera.
    rotation = rot_x @ rot_z
    corners_pad = np.array([[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]], dtype=float) * PAD_SIZE / 2
    corners_cam = corners_pad @ rotation.T + np.asarray(position, dtype=float)
    pixels = corners_cam @ K.T
    pixels = (pixels[:, :2] / pixels[:, 2:]).astype(np.float32)
    source = np.array([[0, 0], [size, 0], [size, size], [0, size]], dtype=np.float32)
    image = np.full((HEIGHT, WIDTH), 110, np.uint8)
    cv2.warpPerspective(texture, cv2.getPerspectiveTransform(source, pixels), (WIDTH, HEIGHT),
                        dst=image, borderMode=cv2.BORDER_TRANSPARENT, flags=cv2.INTER_AREA)
    rng = np.random.default_rng(seed)
    image = cv2.GaussianBlur(image, (3, 3), 0).astype(float) + rng.normal(0, noise, image.shape)
    return np.clip(image, 0, 255).astype(np.uint8)


@pytest.mark.parametrize('position', [
    (0.0, 0.0, 5.0), (3.0, 2.0, 5.0), (-2.0, 1.5, 3.0), (0.3, -0.2, 1.5), (0.0, 0.0, 1.0),
])
def test_position_is_recovered_at_landing_range(position):
    """Within 5 m the estimate should be good to a few centimetres."""
    detection = PadDetector(marker_size=1.0).detect(render(position, yaw_deg=25), K)
    assert detection is not None
    error = np.linalg.norm(detection.position - np.array(position))
    assert error < 0.06, f'{error:.3f} m error at {position}'


@pytest.mark.parametrize('position', [(0.0, 0.0, 8.0), (4.0, -3.0, 10.0), (1.0, 1.0, 12.0)])
def test_direction_is_recovered_from_far_away(position):
    """From far away the marker is ~20 px wide: range is biased, but the direction holds."""
    detection = PadDetector(marker_size=1.0).detect(render(position, yaw_deg=25), K)
    assert detection is not None
    truth = np.array(position)
    range_error = abs(detection.distance - np.linalg.norm(truth)) / np.linalg.norm(truth)
    cosine = detection.position @ truth / (detection.distance * np.linalg.norm(truth))
    assert range_error < 0.10, f'range off by {range_error:.1%} at {position}'
    assert math.degrees(math.acos(min(1.0, cosine))) < 1.0


def test_tilted_marker_is_recovered():
    detection = PadDetector(marker_size=1.0).detect(render((0.5, 0.5, 4.0), tilt_deg=15), K)
    assert detection is not None
    assert np.linalg.norm(detection.position - np.array([0.5, 0.5, 4.0])) < 0.2


def test_no_marker_gives_none():
    blank = np.full((HEIGHT, WIDTH), 110, np.uint8)
    assert PadDetector().detect(blank, K) is None


def test_other_marker_id_is_ignored():
    assert PadDetector(marker_id=7).detect(render((0.0, 0.0, 5.0)), K) is None


def test_mirrored_marker_is_flagged():
    detector = PadDetector()
    mirrored = cv2.flip(render((0.0, 0.0, 5.0)), 1)
    assert detector.detect(mirrored, K) is None
    assert detector.is_mirrored(mirrored)


@pytest.mark.parametrize('height', [0.5, 0.4, 0.3, 0.2])
def test_small_marker_takes_over_close_up(height):
    """Too close for the large marker to fit in the image, the small one gives the pad centre."""
    detector = PadDetector()
    position = (0.03, -0.02, height)
    detection = detector.detect(render(position, yaw_deg=25), K)
    assert detection is not None
    assert detection.marker_id != detector.marker_id and detection.marker_size == 0.16
    assert np.linalg.norm(detection.position - np.array(position)) < 0.01


def test_large_marker_alone_is_lost_close_up():
    """Without the small marker the pad is not seen from 0.4 m: the gap the small marker closes."""
    assert PadDetector(small_marker_id=None).detect(render((0.0, 0.0, 0.4), yaw_deg=25), K) is None


def test_pad_is_seen_all_the_way_down():
    """No height between 4 m and 0.2 m at which neither marker can be read, or read badly."""
    detector = PadDetector()
    for height in np.arange(4.0, 0.19, -0.1):
        position = np.array([0.1 * height, -0.05 * height, height])
        detection = detector.detect(render(position, yaw_deg=25, tilt_deg=8), K)
        assert detection is not None, f'pad not seen from {height:.1f} m'
        error = np.linalg.norm(detection.position - position)
        assert error < 0.01 + 0.02 * height, f'{error:.3f} m error from {height:.1f} m'


# Shadows on the pattern (step 7b). The shadows are drawn on the rendered image by
# test/shadows.py and leave 30% of the light, which is darker than a real one in daylight.

def shadowed(kind, height, seed):
    import shadows
    rng = np.random.default_rng(seed)
    position = (rng.uniform(-0.1, 0.1) * height, rng.uniform(-0.1, 0.1) * height, height)
    image = render(position, yaw_deg=rng.uniform(0, 360), tilt_deg=rng.uniform(0, 6), noise=2.0, seed=seed)
    centre = (K[0, 2] + FOCAL * position[0] / height, K[1, 2] + FOCAL * position[1] / height)
    extra = {'height': height} if kind == 'drone' else {}
    return position, getattr(shadows, kind)(image, centre, FOCAL / height, rng, keep=0.3, **extra)


def shadow_results(detector, kind, height, count=12):
    found, range_errors = 0, []
    for seed in range(count):
        position, image = shadowed(kind, height, seed)
        detection = detector.detect(image, K, None)
        if detection is not None:
            found += 1
            range_errors.append(abs(detection.position[2] - height))
    return found, range_errors


def test_a_shadow_edge_across_the_marker_is_seen_through():
    for height in (0.6, 1.5, 2.2, 4.0):
        found, range_errors = shadow_results(PadDetector(), 'edge', height)
        assert found == 12
        assert max(range_errors) < 0.03 * height + 0.01


def test_without_the_fix_a_shadow_edge_loses_the_marker_or_misjudges_its_range():
    found, range_errors = shadow_results(PadDetector(through_shadow=False), 'edge', 2.2)
    assert found < 12 or max(range_errors) > 0.2


def test_the_drones_own_shadow_is_seen_through_close_up():
    old = PadDetector(through_shadow=False)
    for height in (0.4, 1.0, 1.5):
        found, range_errors = shadow_results(PadDetector(), 'drone', height)
        assert found == 12 and max(range_errors) < 0.03
        assert shadow_results(old, 'drone', height)[0] <= 3


def test_a_thin_shadow_is_seen_through_below_two_metres_with_a_poorer_range():
    # A shadow 10 cm wide, a mast's. The marker is found every time; its range is usually
    # right and now and then several percent out, which the fix does not remove.
    for height in (0.6, 1.0, 1.5):
        found, range_errors = shadow_results(PadDetector(), 'band', height)
        assert found == 12 and np.median(range_errors) < 0.02 and max(range_errors) < 0.1 * height


def test_looking_through_shadows_changes_nothing_in_even_light():
    for height in (0.4, 1.5, 3.0, 5.5):
        for seed in range(6):
            image = render((0.05 * height, -0.08 * height, height), yaw_deg=40.0 * seed, tilt_deg=4.0, noise=2.0, seed=seed)
            new = PadDetector().detect(image, K, None)
            old = PadDetector(through_shadow=False).detect(image, K, None)
            assert new.marker_id == old.marker_id
            assert np.linalg.norm(new.position - old.position) < 0.004 * height + 0.002


def test_the_position_does_not_jump_as_a_shadow_edge_moves_across_the_pattern():
    # In the first flights with dark shadows the measured position jumped by centimetres
    # between images, which the tracker read as speed. The corners had moved by a fraction
    # of a pixel; the solver had changed its mind about the tilt.
    import shadows
    detector, height, position = PadDetector(), 1.2, (0.03, -0.02, 1.2)
    centre = (K[0, 2] + FOCAL * position[0] / height, K[1, 2] + FOCAL * position[1] / height)
    rows, columns = np.mgrid[0:480, 0:640]
    found = []
    for seed, offset in enumerate(np.linspace(-0.45, 0.45, 19)):
        image = render(position, yaw_deg=90.0, tilt_deg=3.0, noise=2.0, seed=seed)
        mask = (columns - centre[0]) * 0.98 + (rows - centre[1]) * 0.2 > offset * FOCAL / height
        found.append(detector.detect(shadows.shade(image, mask, 0.43, 1.5), K, None).position[:2])
    found = np.array(found)
    assert np.abs(found - position[:2]).max() < 0.008
    assert np.linalg.norm(np.diff(found, axis=0), axis=1).max() < 0.006
