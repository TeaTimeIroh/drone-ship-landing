#!/usr/bin/env python3
"""Write worlds/ship_demo.sdf: the ship world plus things on the sea that stay where they are.

    python3 tools/make_demo_world.py            writes the file
    python3 tools/make_demo_world.py --check    exits with an error if the file is out of date

The sea of the ship world is one flat colour and is drawn travelling with the boat, so
a camera that travels with the boat too sees nothing go by: the boat looks as if it
were standing still. This world adds buoys and streaks of foam that are fixed in the
world, along the 500 m the boat can cover. They are only looked at; nothing can touch
them, and the lane the boat runs in is kept clear so that none is ever drawn over the
deck. The measured runs use ship.sdf, which has none of this.
"""
import random
import sys
from pathlib import Path

WORLDS = Path(__file__).resolve().parents[1] / 'worlds'
WATERLINE = -0.52            # m, the sea's level in the ship model's frame
LANE = 4.5                   # m either side of the boat's track kept clear (the boat is 5.0 m wide)
START, END = -40.0, 460.0    # m along the track: the boat starts at 0 and makes 2 m/s


def buoy(name, x, y, colour):
    r, g, b = colour
    material = (f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
                '<specular>0.2 0.2 0.2 1</specular></material>')
    return f'''        <visual name="{name}_body">
          <pose>{x:.1f} {y:.1f} {WATERLINE + 0.25:.2f} 0 0 0</pose>
          <geometry><cylinder><radius>0.35</radius><length>0.9</length></cylinder></geometry>
          {material}
        </visual>
        <visual name="{name}_top">
          <pose>{x:.1f} {y:.1f} {WATERLINE + 1.15:.2f} 0 0 0</pose>
          <geometry><cylinder><radius>0.08</radius><length>0.9</length></cylinder></geometry>
          {material}
        </visual>
'''


def streak(name, x, y, length, width, yaw, shade):
    return f'''        <visual name="{name}">
          <pose>{x:.1f} {y:.1f} {WATERLINE + 0.02:.2f} 0 0 {yaw:.2f}</pose>
          <cast_shadows>false</cast_shadows>
          <geometry><plane><normal>0 0 1</normal><size>{width:.2f} {length:.1f}</size></plane></geometry>
          <material><ambient>{shade} 1</ambient><diffuse>{shade} 1</diffuse><specular>0 0 0 1</specular></material>
        </visual>
'''


def sea_marks():
    rng = random.Random(7)       # the same file every time
    parts = []
    # Buoys in pairs like a marked channel, red to port and green to starboard, and a
    # farther yellow row for depth.
    for i, x in enumerate(range(int(START) + 10, int(END), 20)):
        parts.append(buoy(f'buoy_green_{i}', x, -9.0, (0.05, 0.55, 0.15)))
        parts.append(buoy(f'buoy_red_{i}', x + 10.0, 9.0, (0.75, 0.08, 0.05)))
        if i % 2 == 0:
            parts.append(buoy(f'buoy_yellow_{i}', x + 5.0, -30.0, (0.85, 0.70, 0.05)))
    # Streaks of foam: long and thin, lying roughly across the track like wave crests,
    # a little lighter than the sea. More of them near the track, where they are seen.
    for i in range(520):
        side = -1.0 if rng.random() < 0.7 else 1.0           # the camera looks to starboard
        y = side * (LANE + abs(rng.gauss(0.0, 28.0)) + 0.5 * rng.random())
        length = rng.uniform(2.0, 7.0)
        yaw = rng.gauss(0.0, 0.25)
        reach = 0.5 * length + 0.3                             # how far towards the track it can reach
        if abs(y) - reach < LANE:
            y = side * (LANE + reach)
        shade = rng.choice(('0.16 0.36 0.52', '0.22 0.42 0.56', '0.10 0.28 0.44', '0.45 0.60 0.70'))
        parts.append(streak(f'streak_{i}', rng.uniform(START, END), y, length, rng.uniform(0.15, 0.45), yaw, shade))
    return ('''    <!-- Things on the sea that stay where they are, so that the boat is seen to move.
         Written by tools/make_demo_world.py; looked at only, nothing can touch them. -->
    <model name="sea_marks">
      <static>true</static>
      <link name="marks">
''' + ''.join(parts) + '''      </link>
    </model>

''')


def demo_world():
    ship = (WORLDS / 'ship.sdf').read_text()
    cut = ship.rindex('  </world>')
    header = ('<!-- Made from ship.sdf by tools/make_demo_world.py: do not edit, run the tool again. -->\n')
    first_line_end = ship.index('\n') + 1
    return ship[:first_line_end] + header + ship[first_line_end:cut] + sea_marks() + ship[cut:]


def main():
    target = WORLDS / 'ship_demo.sdf'
    text = demo_world()
    if '--check' in sys.argv:
        if not target.exists() or target.read_text() != text:
            raise SystemExit(f'{target} is out of date: run tools/make_demo_world.py')
        print(f'{target.name} is up to date')
        return
    target.write_text(text)
    print(f'Wrote {target} ({text.count("<visual")} things to look at)')


if __name__ == '__main__':
    main()
