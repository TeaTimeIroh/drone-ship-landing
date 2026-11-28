# Holding over the pad by lean angle: deck_check_rough

- Hold phase: 115 s, starting 0.09 m from the pad centre, 5.1 m above the pad
- First within 0.3 m of the centre after 0.0 s
- From 3 s after arriving (112 s): distance from the pad centre median 5.7 cm, 95% within 21.1 cm, worst 41.4 cm
- Average position of the pad relative to the drone in that time: +0.4 cm east, -1.3 cm north (a steady offset shows here)
- The tracker's error in that time: typical 4.0 cm, worst 24.7 cm; pad in view 91% of the time
- Lean commanded: typical 3.9 deg, largest 14.1 deg
- Height above the pad: 0.71 to 3.99 m

**The deck in motion** (106 s with the drone at a steady height):

- Deck: heave -0.60 to +0.60 m, roll up to 10.0 deg, pitch up to 4.0 deg
- The pad itself: -0.76 to +0.79 m up and down, at up to 0.83 m/s; -10.8 to +11.4 cm sideways, -2.8 to +4.3 cm fore and aft
- The drone meanwhile: its own height varied by 0.25 m, moving up or down at up to 0.33 m/s
- Height above the pad as tracked: on average +4.2 cm from the truth, typical error around that 19.1 cm, worst 156.7 cm
- Rate of change of that height as tracked: typical error 0.30 m/s, worst 1.43 m/s, against a true rate of up to 0.83 m/s; the tracked rate runs about 0.66 s late
