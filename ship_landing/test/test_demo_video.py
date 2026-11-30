"""The demo video's frame timing, inset and cut, and the demo world."""
import numpy as np

from ship_landing.demo_video import FrameClock, add_inset, flight_span


def test_frames_are_placed_by_simulation_time():
    clock = FrameClock(fps=20.0)
    stamps = [10.00, 10.05, 10.10, 10.25, 10.26, 10.30]       # one hole of 0.15 s, one frame too early
    copies = [clock.copies(stamp) for stamp in stamps]
    assert copies == [1, 1, 1, 3, 0, 1]
    assert sum(copies) == round((stamps[-1] - stamps[0]) * 20.0) + 1


def test_a_long_pause_is_not_filled_with_copies():
    clock = FrameClock(fps=20.0)
    assert clock.copies(5.0) == 1
    assert clock.copies(65.0) == 1


def test_the_inset_goes_in_the_top_right_corner_and_nowhere_else():
    frame = np.zeros((720, 1280, 3), np.uint8)
    add_inset(frame, np.full((480, 640, 3), 200, np.uint8), width=360, margin=16)
    assert frame[100, 1280 - 16 - 180].tolist() == [200, 200, 200]
    assert not frame[:, :880].any() and not frame[320:].any()
    untouched = np.zeros((720, 1280, 3), np.uint8)
    add_inset(untouched, None)
    assert not untouched.any()


def test_the_flight_span_runs_from_before_the_first_row_to_after_touchdown(tmp_path):
    path = tmp_path / 'hold.csv'
    path.write_text('time,landing\n100.0,settle\n130.0,WAIT\n140.0,COMMIT\n143.0,CONTACT\n160.0,measure\n')
    assert flight_span(path, before=14.0, after=6.0) == (86.0, 149.0, 143.0)
    path.write_text('time,landing\n100.0,settle\n130.0,WAIT\n')
    assert flight_span(path, before=0.0) == (100.0, 130.0, None)


def test_the_demo_world_is_the_ship_world_plus_sea_marks_and_is_up_to_date():
    import subprocess
    import sys
    from pathlib import Path
    package = Path(__file__).resolve().parents[1]
    subprocess.run([sys.executable, str(package / 'tools' / 'make_demo_world.py'), '--check'], check=True)
    ship = (package / 'worlds' / 'ship.sdf').read_text()
    demo = (package / 'worlds' / 'ship_demo.sdf').read_text()
    assert '<world name="ship">' in demo and '<model name="sea_marks">' in demo and 'sea_marks' not in ship
    assert '<collision' not in demo[demo.index('<model name="sea_marks">'):demo.index('</model>', demo.index('sea_marks'))]
