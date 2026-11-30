# Moving pad landing trials

- Pad motion: straight at 2 m/s
- Attempts: 15, landed on the pad and measured: 15, touched down off the pad: 0, failed: 0
- Touchdown error from the pad centre: median 1.5 cm, mean 2.0 cm, 95th percentile 5.7 cm, worst 5.7 cm
- More than 15 cm off: 0 of 15
- Along the pad's direction of travel (15 landings): on average 0.3 cm behind the centre, spread 0.8 cm. Across it: on average 0.0 cm to the left, spread 2.3 cm
- Landings where the pad held its velocity between commitment and touchdown: 15, median 1.5 cm, worst 5.7 cm
- The drone's own estimate of its offset at touchdown differed from the truth by 0.7 cm (median)
- Time from the start point to touchdown: mean 39.7 s, longest 44.6 s (simulation time); final descents started per landing: 1.0
- Motors stopped 2.0 s after contact on average; LAND mode fallback used 0 times
- Touchdown on the moving deck in the moderate irregular sea: the drone and the deck closed at 0.42 m/s (median), 0.70 m/s (95th percentile), 0.70 m/s at worst; the deck itself was then moving between -0.30 and +0.13 m/s (up is positive) and was tilted 1.9 deg (median), 5.4 deg at most

| Batch | Attempts | Landed | Median | Mean | 95th pct | Worst |
|---|---|---|---|---|---|---|
| batch1 | 5 | 5 | 1.2 cm | 1.5 cm | 3.3 cm | 3.3 cm |
| batch2 | 5 | 5 | 2.0 cm | 1.7 cm | 2.7 cm | 2.7 cm |
| batch3 | 5 | 5 | 1.6 cm | 2.7 cm | 5.7 cm | 5.7 cm |
