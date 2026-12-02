#!/usr/bin/env python3
"""Write worlds/ship_sun_<name>.sdf: the ship world with the sun somewhere else.

In worlds/ship.sdf the sun is astern, so the boat's own shadows fall forward, away from the
pad, and the pattern is always evenly lit. These copies put shadows on it:

  ahead  The sun low over the bow. The cabin's shadow ends about at the middle of the pad
         and moves across it as the boat pitches; the masts' thin shadows lie along it and
         move sideways as the boat rolls.
  high   The sun nearly overhead. The boat's shadows stay off the pad, and the drone's own
         shadow falls on the pattern, growing sharper as it comes down.

    python3 tools/make_sun_worlds.py            write the files
    python3 tools/make_sun_worlds.py --check    fail if a file is not what this would write
"""
import re
import sys
from pathlib import Path

WORLDS = Path(__file__).resolve().parents[1] / 'worlds'

# The direction the light travels (x towards the bow, z up). The cabin's rear edge is 3.6 m
# ahead of the pad's centre and 2.4 m above it: a slope of 2.4 / 3.6 puts its shadow's edge there.
SUNS = {
    'ahead': ('-0.83 0.08 -0.555', 'From ahead and low: the cabin and masts throw their shadows onto the pad.'),
    'high': ('0.15 0.05 -0.99', 'Nearly overhead: the drone throws its own shadow onto the pad.'),
}
SUN = re.compile(r'(?P<indent> *)<!--[^\n]*-->\n *<direction>[^<]*</direction>(?=\s*</light>)')


def sun_world(name):
    direction, note = SUNS[name]
    ship = (WORLDS / 'ship.sdf').read_text()
    if len(SUN.findall(ship)) != 1:
        raise SystemExit('ship.sdf: expected one sun, a comment line and then its <direction>')
    text = SUN.sub(lambda m: f'{m["indent"]}<!-- {note} -->\n{m["indent"]}<direction>{direction}</direction>', ship)
    header = '<!-- Made from ship.sdf by tools/make_sun_worlds.py: do not edit, run the tool again. -->\n'
    first_line_end = text.index('\n') + 1
    return text[:first_line_end] + header + text[first_line_end:]


def main():
    for name in SUNS:
        target = WORLDS / f'ship_sun_{name}.sdf'
        text = sun_world(name)
        if '--check' in sys.argv:
            if not target.exists() or target.read_text() != text:
                raise SystemExit(f'{target} is out of date: run tools/make_sun_worlds.py')
            print(f'{target.name} is up to date')
        else:
            target.write_text(text)
            print(f'Wrote {target}')


if __name__ == '__main__':
    main()
