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
# ahead of the pad's centre. Its shadow is thrown from about 2.8 m above the pad, not from the
# 2.4 m of the roof: in the first flight, with a slope of 0.67, the edge lay 0.55 m astern of
# the centre. A slope of 2.8 / 3.6 puts it on the centre.
SUNS = {
    'ahead': ('-0.79 0.08 -0.61', 'From ahead and low: the cabin and masts throw their shadows onto the pad.'),
    'high': ('0.15 0.05 -0.99', 'Nearly overhead: the drone throws its own shadow onto the pad.'),
}
# In ship.sdf the light that reaches a shadow is strong: white in shadow shows at 74% of white
# in the sun (measured in the camera's images). On a clear day it is nearer a half. Less light
# from the sky and more from the sun, in these worlds only, to bring it there.
AMBIENT = ('<ambient>1.0 1.0 1.0</ambient>', '<ambient>0.25 0.25 0.25</ambient>')
DIFFUSE = ('<diffuse>0.8 0.8 0.8 1</diffuse>', '<diffuse>1.0 1.0 1.0 1</diffuse>')
SUN = re.compile(r'(?P<indent> *)<!--[^\n]*-->\n *<direction>[^<]*</direction>(?=\s*</light>)')


def sun_world(name, base='ship'):
    """The world `base`.sdf with the sun moved: 'ship', or 'ship_demo' for the demo video's world."""
    direction, note = SUNS[name]
    ship = (WORLDS / f'{base}.sdf').read_text()
    if len(SUN.findall(ship)) != 1:
        raise SystemExit(f'{base}.sdf: expected one sun, a comment line and then its <direction>')
    text = SUN.sub(lambda m: f'{m["indent"]}<!-- {note} -->\n{m["indent"]}<direction>{direction}</direction>', ship)
    light = text.index('<light type="directional" name="sun">')
    for old, new in (AMBIENT, DIFFUSE):
        if text.count(old, 0 if old is AMBIENT[0] else light, light if old is AMBIENT[0] else light + 400) != 1:
            raise SystemExit(f'{base}.sdf: expected {old} once')
    text = text[:light].replace(*AMBIENT) + text[light:light + 400].replace(*DIFFUSE) + text[light + 400:]
    header = f'<!-- Made from {base}.sdf by tools/make_sun_worlds.py: do not edit, run the tool again. -->\n'
    first_line_end = text.index('\n') + 1
    return text[:first_line_end] + header + text[first_line_end:]


def main():
    # The plain ship world for the measured runs, and the demo video's world (buoys and foam).
    for base, name in ((base, name) for base in ('ship', 'ship_demo') for name in SUNS):
        target = WORLDS / f'{base}_sun_{name}.sdf'
        text = sun_world(name, base)
        if '--check' in sys.argv:
            if not target.exists() or target.read_text() != text:
                raise SystemExit(f'{target} is out of date: run tools/make_sun_worlds.py')
            print(f'{target.name} is up to date')
        else:
            target.write_text(text)
            print(f'Wrote {target}')


if __name__ == '__main__':
    main()
