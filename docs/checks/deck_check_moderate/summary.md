# Holding over the pad by lean angle: deck_check_moderate

- Hold phase: 115 s, starting 0.06 m from the pad centre, 5.1 m above the pad
- First within 0.3 m of the centre after 0.0 s
- From 3 s after arriving (112 s): distance from the pad centre median 2.5 cm, 95% within 4.8 cm, worst 9.5 cm
- Average position of the pad relative to the drone in that time: +0.6 cm east, -0.9 cm north (a steady offset shows here)
- The tracker's error in that time: typical 1.1 cm, worst 4.7 cm; pad in view 99% of the time
- Lean commanded: typical 1.2 deg, largest 5.0 deg
- Height above the pad: 1.19 to 4.00 m

**The deck in motion** (106 s with the drone at a steady height):

- Deck: heave -0.30 to +0.30 m, roll up to 5.0 deg, pitch up to 2.0 deg
- The pad itself: -0.38 to +0.40 m up and down, at up to 0.41 m/s; -5.4 to +5.1 cm sideways, -1.6 to +2.0 cm fore and aft
- The drone meanwhile: its own height varied by 0.25 m, moving up or down at up to 0.29 m/s
- Height above the pad as tracked: on average +0.3 cm from the truth, typical error around that 3.4 cm, worst 19.1 cm
- Rate of change of that height as tracked: typical error 0.09 m/s, worst 0.38 m/s, against a true rate of up to 0.41 m/s; the tracked rate runs about 0.48 s late
