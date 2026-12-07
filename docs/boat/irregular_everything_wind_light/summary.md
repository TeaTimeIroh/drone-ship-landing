# Moving pad landing trials

- Pad motion: straight at 2 m/s
- Attempts: 13, landed on the pad and measured: 11, touched down off the pad: 0, failed: 2
- Failure reasons: Hold ended early: Landing given up: the pad was not seen for 6 s; Hold ended early: The pad is more than 8 m away
- Touchdown error from the pad centre: median 6.9 cm, mean 9.0 cm, 95th percentile 26.6 cm, worst 26.6 cm
- More than 15 cm off: 1 of 11
- Along the pad's direction of travel (11 landings): on average 2.7 cm behind the centre, spread 5.8 cm. Across it: on average 0.6 cm to the right, spread 9.0 cm
- Landings where the pad held its velocity between commitment and touchdown: 11, median 6.9 cm, worst 26.6 cm
- The drone's own estimate of its offset at touchdown differed from the truth by 1.9 cm (median)
- Time from the start point to touchdown: mean 55.8 s, longest 98.4 s (simulation time); final descents started per landing: 1.0
- Motors stopped 1.7 s after contact on average; LAND mode fallback used 0 times
- Touchdown on the moving deck in the moderate irregular sea: the drone and the deck closed at 0.34 m/s (median), 0.70 m/s (95th percentile), 0.70 m/s at worst; the deck itself was then moving between -0.33 and +0.14 m/s (up is positive) and was tilted 1.8 deg (median), 6.4 deg at most

| Batch | Attempts | Landed | Median | Mean | 95th pct | Worst |
|---|---|---|---|---|---|---|
| batch1 | 5 | 5 | 6.9 cm | 6.9 cm | 10.3 cm | 10.3 cm |
| batch2 | 3 | 2 | 9.0 cm | 9.0 cm | 12.7 cm | 12.7 cm |
| batch3 | 5 | 4 | 8.4 cm | 11.6 cm | 26.6 cm | 26.6 cm |
