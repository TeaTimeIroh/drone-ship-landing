# Holding over the pad by lean angle: deck_check_rough

- Hold phase: 115 s, starting 0.11 m from the pad centre, 5.5 m above the pad
- First within 0.3 m of the centre after 0.0 s
- From 3 s after arriving (112 s): distance from the pad centre median 4.2 cm, 95% within 11.6 cm, worst 17.8 cm
- Average position of the pad relative to the drone in that time: +0.6 cm east, -0.8 cm north (a steady offset shows here)
- The tracker's error in that time: typical 1.5 cm, worst 7.0 cm; pad in view 99% of the time
- Lean commanded: typical 1.9 deg, largest 7.3 deg
- Height above the pad: 0.77 to 3.49 m

**The deck in motion** (108 s with the drone at a steady height):

- Deck: heave -0.59 to +0.60 m, roll up to 10.0 deg, pitch up to 4.0 deg
- The pad itself: -0.75 to +0.79 m up and down, at up to 0.81 m/s; -12.6 to +11.4 cm sideways, -2.8 to +4.4 cm fore and aft
- The drone meanwhile: its own height varied by 0.24 m, moving up or down at up to 0.49 m/s
- Height above the pad as tracked: on average +0.5 cm from the truth, typical error around that 6.7 cm, worst 30.9 cm
- Rate of change of that height as tracked: typical error 0.18 m/s, worst 0.59 m/s, against a true rate of up to 0.80 m/s; the tracked rate runs about 0.48 s late
