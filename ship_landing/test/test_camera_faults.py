"""What each level of camera fault does to the image and to the detector."""
import numpy as np
import pytest
from test_pad_detection import K, render

from ship_landing.camera_faults import LEVELS, CameraFaults, streak
from ship_landing.pad_detection import PadDetector


def seen(level, height, frames=60):
    """(share of frames in which the pad is found, median position error in m) at one height."""
    detector, rng = PadDetector(), np.random.default_rng(3)
    errors = []
    for i in range(frames):
        position = (rng.uniform(-0.15, 0.15) * height, rng.uniform(-0.15, 0.15) * height, height)
        image = render(position, yaw_deg=rng.uniform(0, 360), tilt_deg=rng.uniform(0, 6), noise=0.0, seed=i)
        found = detector.detect(LEVELS[level].apply(image, rng, time=0.37 * i), K, None)
        if found is not None:
            errors.append(float(np.linalg.norm(np.array(found.position) - np.array(position))))
    return len(errors) / frames, (float(np.median(errors)) if errors else float('nan'))


def test_the_clean_camera_changes_nothing():
    image = render((0.2, -0.1, 3.0))
    assert np.array_equal(LEVELS['clean'].apply(image, np.random.default_rng(0)), image)
    assert not LEVELS['clean'].lost(np.random.default_rng(0))


@pytest.mark.parametrize('height', [0.3, 1.0, 2.2, 4.0])
def test_below_four_metres_every_level_still_finds_the_pad(height):
    for level in ('mild', 'harsh'):
        share, error = seen(level, height)
        assert share == 1.0
        assert error < 0.06


def test_from_the_height_the_landing_starts_at_the_harsh_camera_costs_frames_and_accuracy():
    clean, mild, harsh = (seen(level, 5.5, frames=100) for level in ('clean', 'mild', 'harsh'))
    assert clean[0] == 1.0 and mild[0] >= 0.97
    assert 0.80 <= harsh[0] < 1.0                     # it loses some, and is not blinded
    assert clean[1] < mild[1] < harsh[1] < 0.20


def test_the_share_of_lost_frames_is_the_one_named():
    rng = np.random.default_rng(5)
    lost = sum(LEVELS['harsh'].lost(rng) for _ in range(4000)) / 4000
    assert abs(lost - LEVELS['harsh'].drop) < 0.02


def test_a_streak_keeps_the_brightness_and_colour_images_keep_their_shape():
    for length in (1.0, 2.5, 5.0):
        assert streak(length, 0.7).sum() == pytest.approx(1.0)
    colour = np.full((48, 64, 3), 120, np.uint8)
    out = CameraFaults(noise=5.0, blur=1.0, smear=4.0, exposure=0.3).apply(colour, np.random.default_rng(1), 2.0)
    assert out.shape == colour.shape and out.dtype == np.uint8
