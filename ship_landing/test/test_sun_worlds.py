"""The ship worlds with the sun moved are made from ship.sdf and differ from it only in the sun."""
import subprocess
import sys
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[1]


def test_sun_worlds_are_up_to_date_and_differ_only_in_the_sun():
    subprocess.run([sys.executable, str(PACKAGE / 'tools' / 'make_sun_worlds.py'), '--check'], check=True)
    ship = (PACKAGE / 'worlds' / 'ship.sdf').read_text().splitlines()
    for name in ('ahead', 'high'):
        world = (PACKAGE / 'worlds' / f'ship_sun_{name}.sdf').read_text().splitlines()
        changed = [line for line in world if line not in ship]
        assert len(changed) == 5 and sum('<direction>' in line for line in changed) == 1
        assert sum('<ambient>' in line or '<diffuse>' in line for line in changed) == 2
        assert '<world name="ship">' in '\n'.join(world)


def test_the_low_sun_puts_the_cabins_shadow_edge_on_the_pad():
    sys.path.insert(0, str(PACKAGE / 'tools'))
    from make_sun_worlds import SUNS
    x, _, z = (float(v) for v in SUNS['ahead'][0].split())
    edge = 3.6 + 2.78 * x / -z         # where the cabin's shadow ends; 2.78 m is from the first flight's images
    assert abs(edge) < 0.3             # the pad reaches 0.6 m either side of its centre
