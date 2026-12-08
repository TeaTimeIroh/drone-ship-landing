# Results

*Part of the project's working notes, written step by step as it was built. The short overview is the [README](../README.md). Other notes: [how it works](how-it-works.md), [results](results.md), [lessons learned](lessons.md), [building and running](running.md), [limitations and history](limitations.md), [repository layout](layout.md).*

Where these notes say "Numbers" they mean [results](results.md); "Lessons learned" is [lessons](lessons.md), "Build and run" is [running](running.md) and "Known limitations" is [limitations](limitations.md). Step numbers such as 5d or 6c are listed in the history table in [limitations](limitations.md).

Every measurement of the project, in the order it was made, so the later sections build on the earlier ones. The newest results, on the boat, are in the sections from "On the boat, flat sea" to "Landing in the irregular sea".

Landing accuracy on the static pad. Each run is 3 batches of 10 landings with the simulator restarted between batches. Each landing started from a random point 1.5 to 4 m from the pad at 5 m height. The error is the distance from the pad centre to the drone's true touchdown position as reported by Gazebo, not the drone's own estimate.

There are two runs. The first showed a constant offset, the second tested an explanation for it. Both used the same 30 start points.

| | Run 1: camera assumed at the drone's centre | Run 2: camera position corrected |
|---|---|---|
| Landings attempted / completed | 30 / 30 | 30 / 30 |
| Median error | 2.2 cm | 1.5 cm |
| Mean error | 2.3 cm | 1.3 cm |
| 95th percentile | 3.0 cm | 2.1 cm |
| Worst | 3.2 cm | 2.4 cm |
| Inside the 1.0 m marker | 30 / 30 | 30 / 30 |
| Average miss | 1.4 cm west, 1.6 cm south | 0.3 cm west, 0.0 cm south |
| Batch means | 2.2, 2.3, 2.3 cm | 1.5, 1.0, 1.4 cm |
| Start point to touchdown (simulation time) | mean 17.2 s, longest 20.7 s | mean 17.4 s, longest 21.5 s |

![Touchdown points relative to the pad centre, run 2](static_pad/corrected/touchdowns.png)

**Run 1.** Most of the error was a constant offset, not scatter: the landings clustered about 2 cm south-west of the centre, with roughly 1 cm of spread around that point. The suspected cause was that the camera does not sit at the drone's centre in the Iris model, so centring the camera over the marker leaves the body to one side.

**Run 2.** The camera's position was worked out from the model files (2.0 cm forward and 1.0 cm right of the drone's centre once it is pitched down) and added to the controller before the run. It was not fitted to the run 1 data, which would have implied 1.6 cm and 1.4 cm. The average miss fell from 2.1 cm to 0.3 cm. With about 1 cm of scatter and 30 landings, 0.3 cm is too small to tell apart from chance, so what remains is scatter around the centre.

This supports the camera-position explanation but does not prove it. The drone faced north in every landing, so an offset fixed to the drone and an offset fixed to the world, such as a pad placed slightly off its stated position, would look the same. Landings at a second heading would tell them apart.

Batch 2 of run 2 was tighter than the other two (mean 1.0 cm against 1.5 and 1.4). With ten landings per batch I would not read anything into that.

The detector's range matched the true height of the drone above the pad within 0.4% in both runs (ratio 0.996 to 1.004). The camera hangs about 0.1 m below the point Gazebo reports, so the detector actually reads about 2% long at 5 m, in line with the synthetic tests.

## Without GPS

Step 5 switched GPS off and put a simulated optical flow sensor and rangefinder in its place. The flights below are on the static pad, except the last table.

**What the autopilot does without GPS and without a replacement:**

| Test | Result |
|---|---|
| Arm on the ground | Refused: `Arm: GPS 1: Bad fix` |
| Lose GPS while hovering | `EKF3 stopped aiding`, then no reaction and about 2 cm of drift in the 31 s the flight had left |
| Whether it acts after its 30 s dead-reckoning timeout | Not settled; the one longer flight could not confirm that GPS was off |

The 2 cm is a property of the simulation, not of flying without GPS. The simulated inertial sensors are close to perfect; a real drone on inertial sensors alone drifts by metres in that time.

**Is flow as good as GPS here?** The same check flight in both setups, against Gazebo's truth:

| | With GPS | With optical flow |
|---|---|---|
| Distance the autopilot believes it flew / distance flown, four 6 m legs | 1.00 | 1.00 |
| Position error after the square and a 60 s hover | 4 cm | 6 cm |
| Drift during the 60 s hover | 1 cm | under 1 cm |
| Time to reach half of a commanded 1 m/s | 0.63 s | 0.60 to 0.66 s |
| Peak speed on that command | 1.07 to 1.08 m/s | 1.07 to 1.08 m/s |
| Distance to stop from 1 m/s | 0.61 to 0.64 m | 0.65 to 0.68 m |
| Autopilot's speed behind the true speed | 0.05 s | 0.05 s |
| True height held, target 5 m | 5.12 m | 6.32 m |

In everything but height the two are the same. The height is not an estimation error: the autopilot reports 6.33 m and holds it on purpose. Why it aims 1.2 m higher once a rangefinder is fitted is not explained (see "Known limitations").

**Landing accuracy,** 3 batches of 10 landings each, same procedure and start points as the runs above:

| | GPS, before step 5 | GPS, tilt-corrected | Optical flow, tilt-corrected |
|---|---|---|---|
| Landings attempted / completed | 30 / 30 | 30 / 30 | 30 / 30 |
| Median error | 1.5 cm | 1.3 cm | 1.2 cm |
| Mean error | 1.3 cm | 1.2 cm | 1.2 cm |
| 95th percentile | 2.1 cm | 2.1 cm | 2.5 cm |
| Worst | 2.4 cm | 2.2 cm | 2.5 cm |
| Average miss | 0.3 cm west, 0.0 cm south | 0.5 cm west, 0.3 cm north | 0.2 cm west, 0.6 cm north |
| Start point to touchdown | mean 17.4 s | mean 16.7 s | mean 19.0 s |

![Touchdown points without GPS](static_pad/flow/touchdowns.png)

Without GPS the landing is as accurate as with it. The flow landings take about 2 s longer because they start 1.2 m higher.

What this does and does not show. The camera does the centring in both cases, and the last metre is flown by the autopilot's LAND mode, which now holds position on flow instead of GPS; the result says that hand-over still works. It does not say much about optical flow as a sensor. SITL computes the flow reading from the drone's true velocity over flat, still ground, without noise that depends on the surface, and without looking at the scene. A real flow sensor over a marker pad, a deck or water would be worse, and over a moving pad it would report speed relative to the pad.

**An instability found on the way.** The first landing without GPS reached the pad but swung back and forth over it for most of a minute first. Three explanations were tested and ruled out by measurement before the fourth held:

| Explanation | Test | Outcome |
|---|---|---|
| Flow gives a wrong speed, so the drone overshoots | Square flight against Gazebo | Ruled out: distance ratio 1.00 |
| The estimator misjudges its height, scaling the speed | Same flight | Ruled out: reported and true height agree |
| The estimate lags behind the true motion with flow | Recorded response to velocity steps | Ruled out: 0.05 s in both setups |
| The start height itself, 6.5 m instead of 5.3 m | GPS from 6.5 m; flow from 5.3 m | Held: GPS from 6.5 m swung up to 1.25 m either side; flow from 5.3 m flew straight in |

The static-pad landing did not correct for the camera tilting with the drone. A lean shifts where the pad appears, by more the higher the drone is, and the lean made to chase the pad moves the pad in the image. Below about 6 m the loop stays calm; above it, it does not. Every flight before step 5 started from 5.3 m, just under the threshold, and optical flow exposed the weakness only by making the drone climb higher. With the tilt correction from step 4b applied, the same flight from 6.5 m was 0.15 m off when it began descending and within 2 cm from there down.

A simplified model with a gentle drone did not reproduce this at any height. One shaped on the measured response (a delay, then a quick rise) did, though with the threshold nearer 8 m than 6 m, and showed the corrected landing steady from every height.

**The moving pad without GPS.** Same pad paths, speed, start points and code as the step 4e runs, with only the navigation source changed:

| | Circle, GPS | Circle, flow | Line, GPS | Line, flow |
|---|---|---|---|---|
| Landed on the pad | 30 / 30 | 30 / 30 | 30 / 30 | 30 / 30 |
| Median error | 3.1 cm | 3.0 cm | 2.1 cm | 2.3 cm |
| Mean error | 3.2 cm | 3.1 cm | 3.3 cm | 4.4 cm |
| 95th percentile | 4.7 cm | 4.5 cm | 16.6 cm | 21.0 cm |
| Worst | 5.2 cm | 5.1 cm | 22.8 cm | 21.8 cm |
| More than 15 cm off | 0 | 0 | 2 | 4 |
| Worst when the pad held its velocity | | | 4.7 cm (26 landings) | 3.5 cm (26 landings) |
| Average position along the pad's travel | 3.0 cm ahead | 2.7 cm ahead | 2.0 cm ahead | 3.4 cm ahead |
| Start point to touchdown | 28.2 s | 30.2 s | 21.8 s | 24.6 s |

![Touchdown points on the line without GPS](moving_pad_velocity/line_flow/touchdowns.png)

On the circle the two are the same to within a millimetre or two, including the 3 cm steady offset ahead of the centre, which therefore belongs to the landing logic and not to the navigation source. On the line, the landings where the pad held its velocity are the same too. The flow run has four landings over 15 cm against two with GPS. With 30 landings each that is not a difference: these are the landings where the pad began to brake as the drone committed, and how many of 30 start points fall into that moment is chance. Taken together it happened in 6 of 60 landings, which is more often than the 1 in 20 the model predicted in step 4e.

The flow landings take 2 to 3 s longer because the drone starts 1.2 m higher. Batch 3 of the circle run was repeated on its own, with the same start points, after the simulator stalled during it (see "Lessons learned").

As on the static pad, the caveat is the sensor. The simulated flow sensor does not see the pad moving underneath. A real one, looking down at a pad that fills more and more of its view, would report speed relative to the pad during the last metres, and the autopilot would take the pad's motion for its own. That case is not covered by these numbers.

The check flights are in `docs/checks/response_gps/` and `docs/checks/response_flow/`, the static landing runs in `docs/static_pad/gps_levelled/` and `docs/static_pad/flow/`, the moving-pad runs in `docs/moving_pad_velocity/circle_flow/` and `docs/moving_pad_velocity/line_flow/`.

## Without the autopilot's position: landing by leaning

Step 5c still leaned on the autopilot's position as a local reference, fed by a simulated flow sensor that is better than a real one (it does not see the pad). Step 5d removes that dependence for the landing itself: from the switch to ALT_HOLD down to the pad, the only horizontal reference is the marker. It was built in four parts, each checked in flight before the next.

**Sticks.** A check flight pushed each stick and compared the drone's lean with Gazebo's. Roll stick positive puts the right side down; pitch stick positive puts the nose up. The lean follows the stick as 31.6 degrees × (stick − 0.040), reaches its value in 0.24 to 0.30 s, and a throttle stick of +0.3 gives a 0.33 m/s climb.

**Tracker.** Recorded passively during ordinary moving-pad flights and compared with the truth: the relative velocity was typically 8 cm/s off and 0.05 to 0.10 s late; the relative position was within 0.3 to 3.8 cm below 2 m and 5.9 to 11.8 cm above it, where the range reads about 2% long for a pad away from the image centre.

**Holding over the pad** for 40 s from 6.4 m, one flight each, distance between the drone and the pad centre from 3 s after arriving:

| Pad | Arrived after | Median | 95% within | Worst |
|---|---|---|---|---|
| Static | 2.9 s | 2.4 cm | 4.4 cm | 5.6 cm |
| Circle, 0.5 m/s | 2.6 s | 5.3 cm | 8.6 cm | 12.7 cm |
| Line, 0.5 m/s | 3.9 s | 4.3 cm | 16.2 cm | 25.7 cm |

All three flights show the same steady offset of about 2 cm, which is 0.2 degrees from that height. Its cause is not found.

**Landing.** The same trials as step 5c: same pad paths and speed, and for each seed the same start points and waits. Flying to the start point is still done in GUIDED on the autopilot's position. The landing was measured twice, because the first run did not fly the way it was designed to.

| | Circle, 5c | Circle, first run | Circle, corrected | Line, 5c | Line, first run | Line, corrected |
|---|---|---|---|---|---|---|
| Landed on the pad | 30 / 30 | 28 / 28 | 30 / 30 | 30 / 30 | 30 / 30 | 30 / 30 |
| Median error | 3.0 cm | 4.7 cm | 4.1 cm | 2.3 cm | 1.3 cm | 1.7 cm |
| Mean error | 3.1 cm | 4.7 cm | 4.2 cm | 4.4 cm | 1.4 cm | 3.1 cm |
| 95th percentile | 4.5 cm | 5.7 cm | 5.5 cm | 21.0 cm | 2.7 cm | 10.1 cm |
| Worst | 5.1 cm | 5.7 cm | 5.9 cm | 21.8 cm | 3.0 cm | 12.8 cm |
| More than 15 cm off | 0 | 0 | 0 | 4 | 0 | 0 |
| Average position along the pad's travel | 2.7 cm ahead | 3.4 cm ahead | 3.3 cm ahead | 3.4 cm ahead | 0.0 cm | 2.1 cm ahead |
| Average position across it | | 3.2 cm outside | 2.5 cm outside | | 0.1 cm | 0.1 cm |
| Start point to touchdown | 30.2 s | 23.1 s | 21.3 s | 24.6 s | 22.5 s | 21.0 s |
| Reached the pad before committing | | most | 0 | | most | 0 |

![Touchdown points on the line, landing by leaning](moving_pad_leaning/line/touchdowns.png)

![Touchdown points on the circle, landing by leaning](moving_pad_leaning/circle/touchdowns.png)

**The first run was not flown as designed.** The recordings of three of its six batches show that in 34 of 42 arrivals at the waiting height the drone did not stop there: it carried on down at about 0.5 m/s and stood on the pad before any decision to commit. In 11 of those it then lost sight of the marker, took off again from the pad and came back for a second landing. Its touchdown positions are true, and every landing ended on the pad, but they are the result of a steady descent straight onto the pad with steering to the end. Two faults combined:

- The tracker's height was a smoothed average with no rate of its own, so on the way down it read 0.23 m high (median).
- In ALT_HOLD this airframe changes its climb rate slowly: stopping a 0.5 m/s descent took about 3 s, where the model had assumed a third of a second. The stick calibration had only measured a short climb.

The summaries did not show it, because a landing that reached the pad early still counted as one final descent; the per-flight recordings did. The correction replaced the height average with a filter that tracks the rate of descent, planned the descent with half the braking the drone had shown, made the tracker believe detections more when close to the pad, treated standing on the pad as a landing whichever stage it is in, and counted such landings in the summary.

**The corrected run did fly as designed**, checked in its recordings and not only in its summaries: all 60 landings went descend, wait, commit, contact. The drone arrived at the waiting height between 0.62 and 0.66 m, never came lower than 0.47 m before committing, waited 0.4 s in the median and 2.6 s at most, and took about 1.0 s from the commit to the pad, arriving at 0.5 m/s. The tracked height ran 7 cm high on the way down, where it had run 23 cm high.

What these numbers do and do not show:

- **The line.** Better than step 5c: nothing over 15 cm, where step 5c had four. Worse than the first run, and for the reason expected: a drone that waits and then commits can meet the pad starting to brake during the commit. The 15 landings where the pad changed speed in that second have a median of 4.2 cm and a worst of 12.8 cm; the other 15 have a median of 0.9 cm. The first run's uninterrupted descent happened to be the better tactic on this path, but it is not one that can stop above a deck that is not ready.
- **The circle.** Still behind step 5c by about a centimetre, and not because of noise: every landing sits in the same place, 3.3 cm ahead of the centre and 2.5 cm to the outside of the turn, with a spread under 1 cm. The model lands in the same place (3.1 cm ahead, 2.1 cm outside), so this is a property of the controller and not of the simulator. Step 4e removed the same kind of offset with a slowly learnt correction that turns with the pad; that has not been added here.
- **The model.** After the correction it predicted a median of 1.9 cm and a worst of 14.8 cm on the line and 3.7 cm on the circle; the flights gave 1.7, 12.8 and 4.1 cm. Before it, the model had the vertical response wrong by a factor of ten and predicted a landing that did not happen. It agrees now because it was corrected from these flights, which is weaker evidence than a prediction made beforehand.
- **One landing in the first run needed LAND mode** to stop the motors, which ended its batch at 8 landings. It was one that had reached the pad early; none did in the corrected run.
- **What "camera only" covers.** The horizontal steering from the switch to ALT_HOLD to the pad, and the height above the pad used for the descent. The height hold itself is still the autopilot's, takeoff and the flight to the start point still use its flow-based position, and the stick map was measured on this one simulated airframe. The model still lands with a stick map 20% off, more slowly and about twice as far out on the circle.

The runs are in `docs/moving_pad_leaning/` (`line` and `circle` corrected, `line_first` and `circle_first` before), with the per-flight recordings, the hold flights in `docs/checks/hold_*/`, the stick flights in `docs/checks/stick_check/` and the tracker recordings in `docs/checks/relative_check/`.

## On the boat, flat sea

The `ship` world has a 13.7 m workboat with the pad in the middle of its aft deck, 3.3 m behind the cabin and the masts and 3.3 m ahead of the stern, with walls 0.65 m high on three sides. The boat does not float: it hangs on joints, like the moving pad, and its motion is commanded. In each trial the drone takes off from the pad with the boat at rest, holds over it by leaning, the boat gets under way to 2 m/s at 0.25 m/s², the drone follows for a random 0 to 12 s more and then lands with the step 5d landing, unchanged.

| 30 landings, boat at 2 m/s | |
|---|---|
| Landed on the pad | 30 / 30 |
| Median error | 1.2 cm |
| 95th percentile | 2.0 cm |
| Worst | 2.7 cm |
| Average position along the boat's travel | 0.5 cm behind the centre |
| Average position across it | 0.9 cm to port |
| Landing start to touchdown | 13.6 s |

![Touchdown points on the boat at 2 m/s](boat/straight_2ms/touchdowns.png)

- **Speed alone costs nothing measurable.** A boat on a steady course is, for the camera, a pad standing still: these numbers match the static pad (1.2 cm), not the moving one. The drone leans a little into the air it flies through and the tracker absorbs that as a constant.
- **What this does not test.** The boat neither turns, nor changes speed during a landing, nor moves in the waves. The line and circle runs above are the evidence for a pad that changes its velocity; nothing yet is evidence for a deck that heaves or tilts.
- **The take-off is from a boat at rest.** A GUIDED take-off holds a position over the ground, so from a deck already moving at 2 m/s the drone would be pulled backwards toward the stern wall as it lifted. Taking off by sticks would avoid that and has not been built.
- **The first run of this measurement failed, and not in the landing.** Every landing was on the pad, but each take-off ended lower than the one before (6.72, 6.02, 5.56, 5.04 m above the pad in one batch), and the fourth or fifth never reached its height. The drops followed the distance the boat had sailed. SITL has its own ground, separate from Gazebo's: it looks up real terrain at the drone's coordinates, and its simulated rangefinder measures against that. ArduCopter takes the height of a GUIDED take-off from a healthy rangefinder. So as the boat sailed east, the simulated ground fell away under the sea and each take-off climbed less. With SITL's terrain lookup switched off for this world (`config/ship.parm`), all 30 trials completed. The explanation rests on that before-and-after and on reading the ArduPilot source, not on a direct measurement of the simulated ground.

The run is in `docs/boat/straight_2ms/`.

## The deck in a sea

The boat can now heave, roll and pitch. The motion is prescribed (`deck_motion.py`): each of the three is the sum of two sine waves of nearby periods between 5 and 8 s, so it swells and fades. Roll and pitch turn the boat about a point on the waterline amidships, 3.4 m ahead of the pad, so pitching also lifts and drops the pad.

| Sea | Heave | Roll | Pitch | The pad itself moves |
|---|---|---|---|---|
| calm | 0 | 0 | 0 | not at all |
| slight | ±0.15 m | ±2.5° | ±1° | |
| moderate | ±0.30 m | ±5° | ±2° | ±0.39 m up and down at up to 0.41 m/s, ±5 cm sideways |
| rough | ±0.60 m | ±10° | ±4° | ±0.78 m up and down at up to 0.83 m/s, ±11 cm sideways |

No landing yet. One check flight per sea: take off from the boat at rest in that sea, come down to 2 m above the pad, hold over it by leaning for 90 s with the throttle stick centred, and record the tracker against the truth.

| | Calm | Moderate | Rough |
|---|---|---|---|
| Distance from the pad centre, median | 1.6 cm | 2.5 cm | 4.2 cm |
| Worst | 6.7 cm | 9.5 cm | 17.8 cm |
| Pad in view | 99% | 99% | 99% |
| Tracked height above the pad, typical error | | 3.4 cm | 6.7 cm |
| Tracked rate of change of that height, typical error | | 0.09 m/s | 0.18 m/s |
| The tracked rate runs late by | | 0.48 s | 0.48 s |

- **Staying over the pad is not the problem.** In the moderate sea the hold is as good as on a still deck, with the pad swinging 5 cm sideways under the drone; in the rough sea, with 12 cm of swing, the median is 4.2 cm.
- **The drone holds its own height while the deck moves under it.** With the throttle stick centred its height stayed constant to the centimetre, and the gap to the pad ran from 1.19 to 1.97 m. The deck comes to the drone, not the drone to the deck.
- **The tracker knows the gap well and its rate of change late.** Half a second is a twelfth of the deck's period, too late to choose the moment of touchdown by.
- **The rough flight had to be flown twice.** The sea is drawn as a flat sheet at the waterline, and in the rough sea the pad dips below that level at the bottom of every swing. The first time, the sheet hid the marker: with the pad below the waterline it was unseen 85% of the time, the tracked height was 19 cm out and the drone wandered up to 41 cm from the pad. No water is in the boat, so this was the drawing's fault. The drawn sea now leaves a gap over the aft deck, and the numbers above are from the second flight.
- **Between about 1.0 and 1.7 m above the pad the marker is read less reliably**: unseen for 0.3 s or more during 7 to 22% of the time, against none at 1.8 m and above. That is the range where the large marker begins to leave the picture and the small one is still small. A landing passes through it in two or three seconds; a drone waiting above a heaving deck sits in it.

**Predicting the deck.** A landing has to know where the pad will be when the drone gets there. `deck_prediction.py` keeps the last 30 s of the pad's height (the drone's own height minus the tracked gap), fits a dozen sine waves with periods between 3.5 and 12 s to it, and reads the fit off a little ahead of now. Replayed on the recording of the moderate flight (`tools/evaluate_deck_prediction.py`), fed exactly what a landing would have:

| Looking ahead | Pad height, typical error | Assuming instead that the pad stays where it was last seen | Pad rate of climb, typical error |
|---|---|---|---|
| now | 2.2 cm | 4.4 cm | 0.02 m/s |
| 1.0 s | 3.8 cm | 18.5 cm | 0.04 m/s |
| 2.0 s | 5.4 cm | 28.8 cm | 0.07 m/s |
| 3.0 s | 8.6 cm | 32.3 cm | 0.11 m/s |

On the rough flight, with twice the motion, the errors are about twice as large: 11 cm and 0.13 m/s at 2 s.

This is better than it deserves to look. The sea here is itself a sum of six sine waves inside the band the predictor assumes, which is the kindest case there is; a real sea has no fixed set of periods, and a single odd wave announces itself to nobody. The settings are also touchy: a 40 s window with eight waves, which sounds like a small change, doubled the error. The table shows that the method works on this sea, not how far it can be trusted.

The check flights are in `docs/checks/deck_check_calm/`, `deck_check_moderate/` and `deck_check_rough/`.

**An irregular sea.** The seas above repeat: two sine waves per axis. Each also exists in an irregular kind (`moderate_irregular` and so on): 24 sine waves per axis, their periods scattered around the same middle period, sizes falling away from it, phases drawn at random from a seed. It does not repeat within a flight, and quiet spells and groups of large swings come unannounced. The named size is then the significant amplitude (the mean of the highest third of the swings, twice the standard deviation), which gives the two kinds about the same energy. In the moderate irregular sea the pad reaches ±0.6 m in half an hour, against ±0.39 m regular, and its rate reaches 0.6 m/s, which is faster than the drone descends.

Replayed on the recordings of two check flights, each 107 s of holding about 2 m above the pad, the predictor loses some accuracy on the irregular sea and stays far ahead of assuming the pad stays put:

| Looking ahead | Regular: height, rate | Irregular: height, rate | Irregular, pad assumed to stay put |
|---|---|---|---|
| 0 s | 2.2 cm, 0.02 m/s | 3.5 cm, 0.05 m/s | 5.8 cm |
| 1 s | 3.8 cm, 0.04 m/s | 5.9 cm, 0.07 m/s | 18.4 cm |
| 2 s | 5.4 cm, 0.07 m/s | 7.4 cm, 0.10 m/s | 27.4 cm |
| 3 s | 8.6 cm, 0.11 m/s | 10.3 cm, 0.14 m/s | 29.7 cm |

Holding over the pad was unaffected: 2.5 cm from the centre in the median, 8.0 cm at worst, the pad in view 99% of the time.

What the predictor is sensitive to is how widely the periods scatter, and that was tried in the model only. With half again the scatter its error at 2 s goes from 7 to 10 cm, and with twice the scatter to 19 cm, close to the 26 cm that assuming a still pad gives there. How widely a real boat's motion scatters depends on the boat and the sea, and is not something this project measures.

The check flight is in `docs/checks/deck_check_moderate_irregular/`.

## Landing on the moving deck

The boat steams at 2 m/s in the moderate sea, the pad going ±0.39 m up and down. The drone takes off from the deck, follows the boat by leaning and lands on it. It cannot follow the deck: stopping a 0.5 m/s descent takes it about 3 s, half the deck's period. So it chooses when to go.

1. **Learn.** It comes down to 2.2 m above the pad and watches the pad's height for 25 s (the predictor of the last section).
2. **Wait.** It holds its own height 0.6 m above the top of the deck's swing.
3. **Commit.** It starts the final descent only when it expects to meet the deck low in its swing, with the deck moving between 0.30 m/s downwards and 0.10 m/s upwards.

Two runs of 15 landings each, with the same starts and the same sea: one as above, one that learns and waits the same way and then commits as soon as it is centred. Closing speed is how fast the drone and the deck meet; on a still deck it is 0.5 m/s.

| 15 landings each | Timed | Not timed | Model, timed | Model, not timed |
|---|---|---|---|---|
| Landed on the pad | 15 | 15 | | |
| Closing speed, median | 0.37 m/s | 0.57 m/s | 0.44 m/s | 0.51 m/s |
| Closing speed, worst | 0.60 m/s | 0.81 m/s | 0.68 m/s | 0.91 m/s |
| Landings harder than 0.6 m/s | 0 | 7 | | |
| The deck at touchdown was moving | 0.36 m/s down to 0.06 m/s up | 0.12 m/s down to 0.28 m/s up | | |
| Distance from the pad centre, median | 3.1 cm | 1.7 cm | | |
| Distance from the pad centre, worst | 4.4 cm | 4.2 cm | | |
| Start to touchdown, mean | 37 s | 35 s | | |
| Deck tilt at touchdown, median and most | 2.9°, 4.7° | 2.6°, 4.9° | | |

- **Timing removes the hard landings.** Untimed, the deck was coming up in 7 of 15 landings and the drone met it at 0.64 to 0.81 m/s. Timed, the deck was going down or nearly still in all 15.
- **The wait for a good moment is short**: 1.7 s in the median, 13 s at most. The 25 s of learning is the cost, and both runs paid it.
- **The motors stopped by the ordinary route every time**, 1.3 to 2.4 s after contact, and the drone then stood on the rolling deck for 13 s without moving more than 3.5 cm. Both had been open questions.
- **The softest landings were the least centred.** The four timed landings that closed at under 0.3 m/s ended 3.1 to 4.4 cm off; the other eleven had a median of 2.3 cm, one of them also at 4.4 cm. A drone that settles slowly onto a deck that is falling away and rolling spends longer half-landed, which may be why; four landings do not settle it.
- **The drone met the deck earlier than it planned in several landings**, with the deck still at mid-swing and falling at up to 0.36 m/s, outside the 0.30 m/s it aims for. That side of the error makes a landing softer, which is partly why the run beats the model; an error of the same size the other way would not be harmless. Replaying the 15 commits against the true deck traced it to the lander's picture of its own descent: it was fitted to descents of about a second over a still deck (0.3 s of delay, then 0.5 m/s), and over two seconds the drone is 6 cm lower than that, settling at 0.55 m/s. With a deck falling away at 0.3 m/s, 6 cm is 0.3 s. Refitted to these landings, the replayed error drops from 0.32 s to 0.07 s, and the next run, in the irregular sea, confirmed it.
- **One landing in each run skipped the learning.** The predictor counted its history as long enough when it spanned 25 s, and a few sightings from the climb after take-off plus a few from the descent 20 s later did. Those two landings (timed batch 1 landing 3, untimed batch 3 landing 2) came down after 7 s of watching on a fit with a 20 s hole in it; both happened to land well. The history now starts again after 3 s without a sighting. The runs were not re-flown, so 14 of the 15 timed landings were timed as designed.
- **15 landings per run is few**, and the sea is the kind one the predictor was built for (see above). The rough sea is not attempted: in the model the timing does not help there, because the deck falls faster than the drone descends.

The runs are in `docs/boat/moderate_timed/` and `docs/boat/moderate_untimed/`.

## Landing in the irregular sea

The same two runs as above, in the moderate irregular sea, a different sea for each batch of five. During the flights the pad went as far as 0.54 m below its level and 0.60 m above it, at up to 0.58 m/s.

| 15 landings each | Timed | Not timed | Model, timed | Model, not timed |
|---|---|---|---|---|
| Landed on the pad | 15 | 15 | 59 of 60 | 59 of 60 |
| Closing speed, median | 0.42 m/s | 0.57 m/s | 0.46 m/s | 0.61 m/s |
| Closing speed, worst | 0.70 m/s | 0.85 m/s | 0.65 m/s | 1.13 m/s |
| Landings harder than 0.6 m/s | 1 | 6 | | |
| The deck at touchdown was moving | 0.30 m/s down to 0.13 m/s up | 0.20 m/s down to 0.28 m/s up | | |
| Distance from the pad centre, median | 1.5 cm | 2.1 cm | | |
| Distance from the pad centre, worst | 5.7 cm | 6.0 cm | | |
| Start to touchdown, mean | 40 s | 37 s | | |
| Deck tilt at touchdown, median and most | 1.9°, 5.4° | 2.0°, 5.4° | | |

- **The timing works about as well as on the regular sea.** One timed landing in 15 was harder than 0.6 m/s, against six untimed. That one met a deck rising at 0.13 m/s where 0.10 m/s is the limit it aims inside: a miss of the prediction, and the kind to expect more of as a sea gets less regular.
- **All 30 landings learned the deck for 27 to 29 s** before waiting; the gap in the readiness test found in the last run is closed.
- **The meeting now comes when planned.** With the descent refitted, the 15 timed commits met the deck 0.01 s earlier than planned on average, against 0.32 s earlier before; the largest single errors were 0.4 s.
- **Waiting for a good moment took 2.9 s in the median and 8.3 s at most.** In a single flight before the runs it took 20 s, so longer waits happen.
- **The wait is higher above the pad here**, up to 1.5 m, where the marker is read least reliably. The hold stayed within 7.6 cm of the centre and no sighting was more than 0.56 s old. The model had lost the pad there once in 60 landings; the flights did not.
- **Soft landings are again the less centred ones.** The six timed landings that closed under 0.35 m/s ended 2.3 cm off in the median, the other nine 1.2 cm; on the regular sea it was 4.0 cm against 2.1 cm. Eleven landings in two runs make it likely that settling slowly onto a deck that is falling away costs a centimetre or two. Between the timed and untimed runs the centring differs by no more than that, one way on the regular sea and the other way here.
- **This is 15 landings per run in one size of sea.** The closing speeds are taken when the landing declares contact, a few centimetres before the legs meet the deck; measured at the meeting itself the untimed run has seven landings over 0.6 m/s and the timed run still one.

The runs are in `docs/boat/irregular_timed/` and `docs/boat/irregular_untimed/`.

## A less than perfect camera

Every result above was flown with the simulator's own camera: sharp, evenly exposed, without noise, and about 0.05 s behind. The detector can now be given a spoiled image instead (`camera:=mild` or `camera:=harsh` when starting the simulator). The image is spoiled inside the detector node, so everything after it runs on the result.

| | mild | harsh |
|---|---|---|
| Noise on each pixel, of 255 grey levels | 4 | 10 |
| Lens blur | 0.6 pixels | 1.0 pixels |
| Motion smear, in a direction that changes each frame | up to 2.5 pixels | up to 5 pixels |
| Brightness swinging over some seconds | 15% | 35% |
| Frames lost | 2% | 10% |
| Every frame late by | 0.05 s | 0.15 s |

It imitates the picture, not the optics: no rolling shutter, no lens distortion, no glare off the water, no shadow across the pattern.

**What it does to the detector**, on drawn images of the pad at known positions (120 per height). Share of frames in which the pad is found, and the typical error of its measured position:

| Height above the pad | clean | mild | harsh |
|---|---|---|---|
| 1.0 m | 100%, 0.3 cm | 100%, 0.3 cm | 100%, 0.6 cm |
| 2.2 m | 100%, 0.7 cm | 100%, 0.9 cm | 100%, 1.5 cm |
| 4.0 m | 100%, 2.0 cm | 100%, 3.0 cm | 100%, 4.5 cm |
| 5.5 m | 100%, 3.3 cm | 100%, 5.9 cm | 92%, 10.7 cm |
| 7.0 m | 100%, 9.1 cm | 99%, 14.4 cm | 70%, 36.0 cm |

The detector itself holds up below 4 m. The lost frames come on top of these.

**What it did to the landing, in the model, before any flight.** Noise and lost frames cost little. The delay broke it: with the camera 0.15 s late instead of 0.10 s, none of 30 landings in the model reached the deck, and the hold over the pad swung wider and wider.

- **The cause was in the tracker.** A detection that arrives late was compared with what the tracker had believed at the moment of the image, which is right, and the correction was then applied as if the detection had just been made, which is not. With more than one frame of delay (0.1 s), the next detection had been taken before the first correction and found the same error again, so the velocity was corrected twice.
- **The fix** carries each correction forward over the time the detection is late, and moves the tracker's record of its own past with it. In the model the hold then barely changes up to 0.35 s of delay (1.2 m above a pad on the line: 1.7 cm at 0.10 s, 2.5 cm at 0.35 s; before, 2.2 cm and 237 cm).
- **No flight had shown this**, because the simulator's camera is under one frame late. A real camera and its processing are usually later than that.

**Flown.** Landing on the boat at 2 m/s in the moderate irregular sea, with the fix, 15 landings with each camera, the same starts and seas:

| | clean | harsh |
|---|---|---|
| Landed on the pad | 15 | 15 |
| Distance from the pad centre, median | 1.5 cm | 4.2 cm |
| Distance from the pad centre, worst | 5.7 cm | 9.0 cm |
| Closing speed with the deck, median | 0.42 m/s | 0.45 m/s |
| Landings harder than 0.6 m/s | 1 | 1 |
| Age of the newest detection while landing, median | 0.12 s | 0.32 s |
| Farthest from the centre while waiting above the deck | 7.6 cm | 16.8 cm |
| Wait for a good moment, median and longest | 2.9 s, 8.3 s | 9.5 s, 28.7 s |
| Start to touchdown, mean | 40 s | 47 s |

- **The landing survives the harsh camera.** It is less centred, by about 3 cm, and it holds more loosely over the pad, so it takes longer to find a moment when it is both centred and the deck is right. The touchdown is no harder.
- **The model had said 57 of 60 and 3.4 cm**; the flights gave 15 of 15 and 4.2 cm.
- **The fix was needed.** One control flight with the harsh camera and the fix switched off (`CARRY=false`) did what the model said. Still over the boat at rest, 5.5 m up, the drone swung wider and wider over the pad for 90 s, from 0.4 m to 2.9 m off with the tracked relative speed reaching 5.8 m/s, until the pad was more than 8 m away and the flight was abandoned. With the fix, the same camera landed 15 of 15. It is one flight, and it failed before the boat had moved.
- The clean run is the one of step 6d, flown before the tracker was changed. A quick check of two landings with the clean camera and the changed tracker landed both; it is not kept in the repository, so there is no measured clean run with the changed tracker on the boat.

**A second finding, on the moving pad.** With the tracker following a turning pad better, the model's landings on the back-and-forth line got worse: 27 of 60 were caught by the turn, 10 to 16 cm off, against 17 of 60 before. The landing had been committing whenever it was centred, and its poorer tracking in the turns had kept it from looking centred there. Being centred on a turning pad is not a reason to go, because the drop takes over a second. The landing now also waits until the pad's own change of velocity, as tracked, is under 0.15 m/s², and gives that up after 8 s for a pad that never stops turning.

Flown on the line at 0.5 m/s with the clean camera, 30 landings, against the run of step 5d:

| | Before | With the changed tracker and the wait |
|---|---|---|
| Landed on the pad | 30 | 30 |
| Distance from the pad centre, median | 1.7 cm | 1.2 cm |
| Landings within 2 cm | 17 | 24 |
| Landings more than 8 cm off | 3 | 5 |
| Worst | 12.8 cm | 14.0 cm |

- **Most landings got tighter, and the worst ones did not go away.** The model had predicted 2 of 60 caught by the turn; the flights gave 5 of 30.
- **The five are a different case from the one the wait addresses.** In each, the pad was steady when the drone committed (its tracked change of velocity was under 0.06 m/s²) and began its turn during the descent. Nothing the drone can measure tells it that a pad moving steadily is about to turn. Only knowing the pad's path would, and a boat does not turn in a second.
- The model's line turns more gently than the simulator's, which is why it missed this.

The runs are in `docs/boat/irregular_harsh/` and `docs/moving_pad_leaning/line_steady/`, the control flight in `docs/boat/irregular_harsh_no_fix/`.

## Shadows on the pattern

**Flown: 15 of 15 landings with a dark shadow edge moving across the pattern, 2.9 cm median.** The first two tables in this section were measured on drawn images, outside the simulator; the flights follow them.

In every run so far the sun was astern, so the boat's shadows fell forward and the pattern was evenly lit. Two more suns can now be chosen: `sun:=ahead` puts the cabin's and the masts' shadows on the pad, moving across it as the boat pitches and rolls, and `sun:=high` puts the drone's own shadow on it.

Before flying, three kinds of shadow were drawn on the test images (`test/shadows.py`): a straight edge across the pattern (the cabin), a band 10 cm wide (a mast), and the outline of the drone. A shadow that leaves half the light hardly matters. The table is for a shadow that leaves 30% of it, which is darker than a real one under an open sky. Each cell is: share of images in which the pad was found, and the range error not exceeded in 9 of 10 of those, in cm.

| Height | 0.6 m | 1.0 m | 1.5 m | 2.2 m | 3.0 m | 4.0 m | 5.5 m |
|---|---|---|---|---|---|---|---|
| No shadow | 100%, 0.3 | 100%, 0.2 | 100%, 0.4 | 100%, 0.8 | 100%, 2.0 | 100%, 2.9 | 100%, 6.3 |
| Edge, detector as it was | 87%, 0.4 | 79%, 6.0 | 75%, 14.6 | 75%, 33.2 | 41%, 17.2 | 50%, 3.1 | 62%, 7.4 |
| Edge, now | 100%, 0.4 | 100%, 0.3 | 100%, 0.6 | 100%, 1.4 | 100%, 2.0 | 100%, 3.1 | 100%, 8.0 |
| Band, as it was | 87%, 0.3 | 79%, 6.8 | 75%, 17.3 | 83%, 33.7 | 29%, 11.1 | 0% | 0% |
| Band, now | 100%, 0.3 | 100%, 1.0 | 100%, 2.5 | 100%, 5.6 | 100%, 9.8 | 100%, 17.9 | 75%, 38.3 |
| Own shadow, as it was | 0% | 0% | 0% | 25%, 20.6 | 33%, 15.2 | 50%, 6.1 | 83%, 21.2 |
| Own shadow, now | 100%, 0.4 | 100%, 0.8 | 100%, 1.6 | 100%, 5.4 | 100%, 9.7 | 100%, 17.9 | 100%, 17.7 |

(24 images per cell, random position, heading and tilt. The sideways error stays under 5 cm in every cell and is left out.)

Two separate faults showed up in the detector as it was:

- **The pad is not found.** A marker is read by sorting its cells into a dark and a light half. White in a dark shadow lands in the dark half, and the code no longer matches.
- **The pad is found and its range is wrong, by up to 15%.** This is the more dangerous one because nothing reports it. With the large marker unreadable, the detector fell back on the small marker in its centre, then looked for the large one behind it, and found a square whose corners had been drawn towards the shadow's edge. The centre hardly moves; the size, and with it the range, does.

What was changed (`pad_detection.py`):

1. The brightness that white would have at each point is estimated, and the image is divided by it. A shadow larger than the cells of the pattern disappears, with its edge.
2. For a shadow too thin for that, the image is also cut into pure black and white at a low level, which white in shadow still passes.
3. If the pad is not found in the image as it comes, it is looked for in these. If it is found, its corners are taken again from the first, and checked against the second.

The cost is about 15 ms more per image, on a camera that gives one every 100 ms. In even light the result is unchanged (first row; a test holds this).

What it does not fix: under a thin shadow or the drone's own, the range from above 2 m is still 3 to 7% out. The deck's motion is learned from below 3 m, so this could matter and the flights will have to show it. `SHADOW_FIX=false` turns the change off for a control flight.

### First flights

| Flight (2 landings each) | White in shadow, of white in sun | Detections that needed the shadow taken out | Touchdown errors |
|---|---|---|---|
| Sun ahead, the simulator's usual light (`irregular_sun_ahead`) | 74% | 3 of about 1,000 | 1.7 and 3.3 cm |
| Sun ahead, darker shadows (`irregular_sun_ahead_dark`) | 43% | 217 of 1,389 | 4.8 and 5.1 cm |
| Sun high, darker shadows (`irregular_sun_high_dark`) | 36% | 75 of 978 | 12.2 and 3.6 cm |

The first flight tested nothing: the simulator's shadows were faint, and the cabin's shadow covered the whole pattern evenly instead of crossing it. For the other two, the sun worlds were given less light from the sky and more from the sun, and the low sun was raised so that the edge crosses the pad's centre.

All six landings were on the pad, and the shadow code did its work: the pad was seen throughout. But the last descent was plainly worse than in the same sea without shadows:

| During the final descent (median over the landings) | No shadow (15 landings) | Poor camera (15) | Sun ahead, dark (2) | Sun high, dark (2) |
|---|---|---|---|---|
| Furthest the drone got from the pad's centre | 3.4 cm | 6.3 cm | 13.6 cm | 9.2 cm |
| Highest speed the tracker believed the pad had, relative to the drone | 0.06 m/s | 0.18 m/s | 0.30 m/s | 0.27 m/s |
| Error of the position the drone believed (9 in 10 below) | 1.0 cm | 3.5 cm | 5.8 cm | 4.3 cm |

**The cause was not the shadow code but something it exposed.** Replayed on drawn images with an edge moving across the pattern, the marker's corners moved by less than half a pixel between images, while the reported position jumped by 2 to 3 cm. A flat square seen from nearly straight above fits two different tilts almost equally well, and the solver that turns four corners into a position changed its mind between them from image to image. The two tilts put the centre centimetres apart. At ten images a second a 3 cm jump reads as 0.3 m/s, which is what the tracker reported. The same flip happens without any shadow, only rarely.

The centre does not need the tilt at all: the diagonals of the square cross at it however the square is tilted. The detector now takes the direction to the pad from that crossing and only the range from the solver. On the drawn images the jumps went from about 3 cm to 0.1 cm, and without any shadow the sideways error at 1 m went from 0.8 to 0.1 cm.

### After the change

Checked first without shadows, because it changes the detector in every condition (`irregular_centre_check`, 2 landings: 1.2 and 3.1 cm, the final descent as before). Then the full run with the sun ahead, in the moderate irregular sea, boat at 2 m/s:

| | No shadow (`irregular_timed`) | Shadow edge across the pattern (`irregular_sun_ahead_full`) |
|---|---|---|
| Landed on the pad | 15 of 15 | 15 of 15 |
| Touchdown error, median / worst | 1.5 / 5.7 cm | 2.9 / 5.9 cm |
| Closing speed with the deck, median | 0.42 m/s | 0.43 m/s |
| Landings closing faster than 0.6 m/s | 1 | 2 |
| Furthest from the centre during the final descent, median | 3.4 cm | 4.4 cm |
| Highest pad speed the tracker believed, median / worst | 0.06 / 0.09 m/s | 0.08 / 0.20 m/s |

![Touchdowns with the sun ahead](boat/irregular_sun_ahead_full/touchdowns.png)

The pad was seen in 98% of images, and 1,229 of those 8,482 sightings were made only after the shadow had been taken out. The landings are about twice as far from the centre as without shadows and well inside the 1.25 m pad. The choice of moment is unaffected.

**Control flight with the shadow code off** (`irregular_sun_ahead_no_fix`, `SHADOW_FIX=false`, 2 landings). Both landed, 1.2 and 3.1 cm from the centre. So at this darkness the shadow code is not what makes the landing possible, and two landings cannot show whether it makes it more reliable. What they do show is what the detector delivered on the way down:

| | Shadow code on (15 landings) | Off (2 landings) |
|---|---|---|
| Images in which the pad was seen | 98% | 91% |
| Range error between 1.2 and 3 m, 9 in 10 below | 6.1 cm | 19.0 cm |
| Sideways error between 1.2 and 3 m, 9 in 10 below | 1.7 cm | 4.8 cm |
| Furthest from the centre during the final descent, median | 4.4 cm | 10.8 cm |

The wrong range that the drawn images predicted is there in flight, in the band from which the deck's motion is learned, and the landing got through it. Close to the deck the small marker takes over and the difference disappears.

What these flights do not cover: a shadow darker than 43% (the drawn images at 30% were much harder), a full run with the drone's own shadow (two landings only, 2.6 and 2.9 cm), and a thin shadow lying across the pattern for long, which the masts' shadows in this world did not do.

## Sensors that are not ideal

**Flown: 14 of 14 landings at the harsh level, 3.4 cm median.** The first quick checks were incomplete, which is told below because it changed what was built.

### What was set up

The landing itself steers by the camera, but it leans on the autopilot for three things: the drone's tilt, which is used to correct where the pad appears in the image; holding height while it waits above the deck; and the take-off and climb, flown on optical flow. Those come from sensors the autopilot's simulator (SITL) makes up from the drone's true motion. Reading its source showed what it does by default, which is what every run so far had:

| Sensor | In every run so far | `sensors:=mild` | `sensors:=harsh` |
|---|---|---|---|
| Accelerometers: vibration while the motors run, at about the propellers' rate | none | 1 m/s² | 3 m/s² |
| Accelerometers: fixed error | none | up to 0.08 m/s² | up to 0.25 m/s² |
| Gyros: vibration while the motors run | none | 5 deg/s at full throttle | 15 deg/s |
| Gyros: fixed error | none (a slow drift of up to 0.25 deg/s) | 0.3 deg/s | 1 deg/s |
| Barometer: noise, and creep | 0.2 m, none | 0.3 m, 12 cm a minute | 0.6 m, 30 cm a minute |
| Rangefinder: noise | none | 3 cm | 10 cm |
| Optical flow: noise | 0.05 rad/s | 0.1 rad/s | 0.25 rad/s |

The values are a judgement of an ordinary small drone (mild) and of cheap sensors on a shaking frame (harsh). They are not taken from a product's data sheet. The two inertial sensors get different errors, as two real ones would.

Left as they were, and why:

- **What the rangefinder and the flow sensor look at.** SITL measures both against its own flat ground, not against the sea or the deck in Gazebo. A real rangefinder would see the deck come up under the drone, and a real flow sensor over a moving deck or over water would be misled. Noise does not imitate that; it stays the largest gap in the sensors (see [limitations](limitations.md)).
- **Rangefinder glitches and flow delay.** SITL has parameters with those names, but in the source the first is not used for this kind of rangefinder and the second is counted in samples while documented in milliseconds. Neither is set, because their effect could not be confirmed by reading.
- **The compass.** The landing does not steer by heading.

### The first quick checks had no vibration

Six landings at the mild and harsh levels all reached the pad, 1.9 to 6.3 cm from the centre, against 1.2 to 3.1 cm in three landings with the usual sensors: too few to call a difference. A record of the inertial readings, added to check that the levels reached the autopilot (`tools/sensor_check.py`, `sensors_1.txt` in each results folder), showed that the fixed errors did and the vibration did not: at rest the accelerometers read 0.18, -0.13, -9.52 m/s² at the harsh level against 0.02, -0.01, -9.80 without it, but in flight their noise was the same 0.002 m/s² either way. The simulator shakes the sensors only while it believes the motors run, and with Gazebo doing the physics it has to be told which outputs are motors; and it applies the accelerometer value only as a shake at a set frequency. Both settings were missing and have been added. Those six landings therefore tested fixed errors and noise on the barometer, rangefinder and flow sensor, and no vibration.

### Full run at the harsh level

Moderate irregular sea, boat at 2 m/s, usual camera and sun (`irregular_sensors_harsh_full`). The record of the inertial readings shows the vibration in every flight: accelerometer noise about 0.13 m/s² after the autopilot's own filtering, against 0.002 without it.

| | Usual sensors (`irregular_timed`) | Harsh sensors |
|---|---|---|
| Landed on the pad | 15 of 15 | 14 of 14 |
| Touchdown error, median / worst | 1.5 / 5.7 cm | 3.4 / 5.7 cm |
| Landings more than 3 cm from the centre | 3 | 10 |
| Closing speed with the deck, median | 0.42 m/s | 0.45 m/s |
| Landings closing faster than 0.6 m/s | 1 | 3 |
| Highest pad speed the tracker believed during the final descent, median | 0.06 m/s | 0.05 m/s |
| Error of the position the drone believed during the final descent (9 in 10 below) | 1.0 cm | 1.0 cm |

![Touchdowns with harsh sensors](boat/irregular_sensors_harsh_full/touchdowns.png)

Every landing was on the pad and none was further out than the worst with the usual sensors, but the typical one is about 2 cm further from the centre. The camera's side is unchanged: the drone knew where the pad was as well as before, and the tracker was as steady. What is worse is how well the drone held the place it knew, which is the autopilot flying on shaken and offset inertial sensors. Three landings closed faster than 0.6 m/s against one; with 14 and 15 landings that is not enough to call a difference.

The run is 14 landings and not 15 because Gazebo stopped during the fifth flight of the first batch, with the drone holding steadily 5 m above the pad. Its last log line was "Interrupted system call"; the autopilot reported no fault. The cause is not known and it has happened once. The trial script now ends a batch when the simulator stops answering and can carry on a run from a given batch.

Not covered: the mild level as a full run (the harsh one bounds it), and what the rangefinder and flow sensor look at, described above.

## Wind

**Flown: 15 of 15 landings on the pad in the strong wind, but 9.8 cm from the centre at the median and 31.6 cm at worst. Wind is the condition that costs the most.** What was built comes first, then the flights.

Until now the drone flew in no air at all: not only no wind, but no drag either, even while following the boat at 2 m/s. `wind:=light` and `wind:=strong` put a wind over the sea and the drag it causes on the drone.

| | `light` | `strong` |
|---|---|---|
| Mean wind | 4 m/s | 7 m/s |
| Gusts along the wind (standard deviation), across it | 0.6 m/s, 0.5 m/s | 1.4 m/s, 1.1 m/s |
| How long a gust lasts | about 5 s | about 3 s |
| Lean needed to follow the boat, on average | about 3 degrees | about 7 degrees |

The wind comes from 30 degrees off the boat's bow unless told otherwise, so the drone following the boat meets the wind's speed plus most of its own. Each batch has different gusts. The force is drag, growing with the square of the air's speed past the drone, with a drag area of 0.04 m², which is an estimate for a drone of this size and not a measurement (`wind.py`).

What to expect, before any flight:

- The hold controller has no term that learns a steady push. What stands in for one is the tracker's estimate of the pad's acceleration, which was built for a turning pad: to the camera, a drone being pushed back looks the same as a pad pulling ahead. Whether that is quick enough for gusts is what the flights will show.
- The controller leans at most 10 degrees. The strong wind takes about 7 on average and a hard gust more than 10, so for moments the drone will not be able to keep up.
- After touchdown the wind keeps pushing on a drone standing on a rolling deck with its motors off, and the touchdown position is measured some 20 s later. If the drone slides, the measurement will show a miss that the landing did not make.

What this wind is not, which matters more than the numbers above: on a real ship the hard part is the disturbed air behind the superstructure, right over the deck. Here the cabin does not shelter the pad or stir the air. The wind is the same at every height, has no rising or sinking air, pushes at the drone's centre without twisting it, and does not touch the boat.

### Flights

The first check, in the light wind, showed the force acting as intended: the drone held a steady lean of 2.8 degrees while following the boat, the tracker read the wind as the pad accelerating at 0.47 m/s² (the force divided by the drone's mass), and the drone's average position over the pad stayed where it was without wind. After touchdown the drone moved less than 4 cm on the deck in any flight, so the measured positions are where it landed.

Moderate irregular sea, boat at 2 m/s, usual camera, sun and sensors:

| | No wind (`irregular_timed`, 15) | Light (`irregular_wind_light`, 2) | Strong (`irregular_wind_strong_full`, 15) |
|---|---|---|---|
| Landed on the pad | 15 | 2 | 15 |
| Touchdown error, median / worst | 1.5 / 5.7 cm | 2.9 and 5.1 cm | 9.8 / 31.6 cm |
| Closing speed with the deck, median | 0.42 m/s | 0.47 and 0.51 m/s | 0.39 m/s |
| Landings closing faster than 0.6 m/s | 1 | 0 | 0 |
| Steady lean while following the boat | 0.1 degrees | 2.8 degrees | 5.5 degrees |
| Distance from the centre while following, median / 9 in 10 below | 2.5 / 5.1 cm | 3.7 / 7.9 cm | 9.8 / 23.2 cm |

![Touchdowns in the strong wind](boat/irregular_wind_strong_full/touchdowns.png)

In the strong wind every landing was still on the 1.25 m pad, and the choice of moment was not affected: the closing speed is as good as without wind. The position is what suffers. At the moment of committing the drone was on average within 1 cm of the centre along the wind; two seconds later, at touchdown, it was on average 7 cm downwind, and 10 of the 15 landings ended downwind. The lander commits when the drone happens to be well placed, and by touchdown the drone is back to being as far out as it usually is in that wind.

Two limits of the controller were being hit, both set earlier for other reasons:

- The tracker believes a pad acceleration of at most 1.0 m/s² on each axis, a figure chosen for a turning pad. The strong wind is worth 1.1 m/s² on average and more in gusts: the estimate sat at its limit 22% of the time.
- The hold controller leans at most 10 degrees; it was at that limit 4% of the time.

**Raising both did not help** (`irregular_wind_strong_room`: the first at 3 m/s², the second at 15 degrees, the same wind and gusts):

| Strong wind, 15 landings each | Limits as they were | Limits raised |
|---|---|---|
| Landed on the pad | 15 | 15 |
| Touchdown error, median / worst | 9.8 / 31.6 cm | 13.7 / 35.6 cm |
| Mean touchdown position along the wind | 7.1 cm downwind | 9.0 cm downwind |
| Distance from the centre while following, median / 9 in 10 below | 9.8 / 23.2 cm | 9.0 / 19.8 cm |
| Closing speed with the deck, median | 0.39 m/s | 0.44 m/s |

The drone followed the boat slightly closer and landed no better; with 15 landings each, neither difference is more than chance could give. The limits were being hit but were not what decided the result, so they stay as they were. The offline model had said this would help. That model matches the light-wind flight (3.5 / 6.7 cm while following, against the flown 3.7 / 7.9) and is far too pessimistic in the strong wind (it puts most landings off the pad, where all 30 flown were on it), so it is no guide there, and its test for the strong wind was taken out.

What the flights do show is where the error arises. Averaged over each run, step by step through the last descent:

| Time after committing | 0 s | 0.5 s | 1.0 s | 1.5 s | 2.0 s |
|---|---|---|---|---|---|
| Position downwind of the centre, limits as they were | -0.8 cm | +0.4 | +4.0 | +6.7 | +5.0 |
| Position downwind, limits raised | -3.8 cm | -2.6 | +2.3 | +7.9 | +4.3 |
| Lean, limits as they were | 4.8° | 5.1° | 6.2° | 6.6° | 4.7° |
| No wind, for comparison: position | +0.3 cm | -0.1 | -0.9 | -0.9 | -1.0 |

While following the boat the drone is not pushed off to one side on average. During the two seconds of the final descent it is carried downwind by some 7 cm, sees it (what it believes matches the truth to a centimetre), leans further, and has begun to come back when it touches down. Something about sinking weakens its hold against the wind. **The cause has not been found.** One explanation was tried in the offline model, that thrust dips as the drone starts to sink and takes the sideways part that balances the wind with it; the model did not reproduce the drift with it. This is left open, and it is the most useful thing to look at next for landing in wind.

## Everything together

**With every condition at its hard level and the strong wind, neither of two flights landed on the pad. With the light wind instead, 11 of 13 did at first and, after one change, 15 of 15.** The strong-wind flights first: poor camera, shadow edge across the pattern, harsh sensors and strong wind at once, in the moderate irregular sea (`irregular_everything_check`). The drone came down 86 cm from the centre, on the deck beside the pad. What happened, from the flight record:

1. **The hold was loose all the way down.** In the strong wind with every camera image 0.15 s late, the drone was typically 10 to 40 cm from the centre and once nearly a metre. Either condition alone had been held far closer (strong wind: 9.8 cm at the median; poor camera: 4 cm).
2. **About 1 m above the deck the pad was seen only now and then.** At that height the large marker no longer fits in the image and the small one is still small; with frames dropped and a shadow on top, sightings were up to a second apart.
3. **The believed height then swung by metres.** The tracker corrects its estimate of the rate of climb as if a sighting came every tenth of a second. With sightings a second apart each correction was ten times too strong, and the believed height went from 0.2 to 2.5 m and then below zero while the drone was really between 0.8 and 1.1 m.
4. **The lander took a height below the pad for standing on it** and stopped the motors 0.8 m up and 48 cm off centre. The drone fell onto the deck.

Steps 3 and 4 are faults, and both are changed, **not yet flown**:

- After a gap of more than 0.35 s the tracker spreads its rate corrections over the time since the last sighting. A lost frame or two is handled as before, so flights with few gaps are unaffected. In a test with sightings about a second apart over a heaving deck, the believed height had been wrong by up to 2.3 m and is now within 0.6 m, most of which is the deck's own swing.
- The lander accepts "standing on the pad" only while the pad was seen within the last 0.4 s, never on a height carried forward.

Step 1 is not a fault but a limit: strong wind and a late camera together are more than the hold copes with well. That is not changed.

**Second flight, with those two changes** (`irregular_everything_check2`): no landing, and no false contact either. The believed height stayed within 0.4 m of the truth through the sparse sightings and the motors were not stopped in the air, so the two changes did what they were for. The drone reached the waiting height, 1 m above the deck, and waited there 27 s without ever being placed well enough to commit: it was 10 to 30 cm from the centre throughout. Then a gust carried it 1.4 m off. From 1 m up the camera sees little more than the pad, so the pad left the image; the lander did what it does when the pad is lost, which is to level off and climb to find it again; and a level drone in a 7 m/s wind is carried away. Four seconds later it was 7 m downwind. It gave up, as designed, and flew off.

Two things this shows, neither changed:

- **Waiting low in gusts is exposed.** Choosing the moment costs time close to the deck, where the camera's view is narrowest and a gust does the most harm. Without wind that wait is harmless.
- **The recovery assumes still air.** Levelling off to climb gives up the lean that was holding the drone against the wind.

### Without conditions, with the code as it now is

The tracker change touches every flight, so the irregular-sea run without any conditions was flown again (`irregular_clean_after_7e`), in the same seas and from the same starting points as the first (`irregular_timed`):

| | First run | Flown again |
|---|---|---|
| Landed on the pad | 15 of 15 | 15 of 15 |
| Touchdown error, median / worst | 1.5 / 5.7 cm | 3.0 / 7.2 cm |
| Landings more than 3 cm from the centre | 3 | 7 |
| Closing speed with the deck, median | 0.42 m/s | 0.39 m/s |
| Distance from the centre while following, median / 9 in 10 below | 2.5 / 5.2 cm | 2.5 / 5.2 cm |
| Furthest from the centre during the final descent, median | 3.4 cm | 3.7 cm |

Landing for landing, 10 of the 15 ended further out than the same landing in the first run and 4 closer. The tracker's new handling of gaps was the obvious suspect, so the run was flown a third time with it switched off (`irregular_clean_gaps_off`, `SPREAD_GAPS=false`):

| | First run | Flown again | Again, gap handling off |
|---|---|---|---|
| Landed on the pad | 15 of 15 | 15 of 15 | 15 of 15 |
| Touchdown error, median / worst | 1.5 / 5.7 cm | 3.0 / 7.2 cm | 3.0 / 6.5 cm |
| Landings more than 3 cm from the centre | 3 | 7 | 8 |
| Further out than the same landing in the first run / closer | | 10 / 4 | 12 / 3 |

The gap handling is cleared: with or without it the result is the same. And the shift itself now looks real. Two runs agree on it, and in the second, 12 of 15 landings further out would happen by chance about one time in twenty-five. It is small, 1.5 cm at the median on a pad 1.25 m across, and every landing is on the pad. The hold and the final descent are the same in every measure taken; the difference is in where the drone ends up standing.

**The cause is among three changes, with the reading through shadows the likeliest part of it.** A fourth run had everything switched off that can be (`irregular_clean_switchables_off`: `CARRY=false SHADOW_FIX=false RECORD_SENSORS=false SPREAD_GAPS=false`), and the result went back to where it started:

| The same 15 landings | First run | Current code | Current, gap handling off | Current, all four switched off | Current, only shadow reading off |
|---|---|---|---|---|---|
| Touchdown error, median / worst | 1.5 / 5.7 cm | 3.0 / 7.2 cm | 3.0 / 6.5 cm | 1.7 / 6.1 cm | 2.2 / 5.7 cm |
| Landings more than 3 cm from the centre | 3 | 7 | 8 | 3 | 5 |

Taking the two runs with the changes on against the two without, landing by landing, 13 of the 15 landings were further out with them on, by 1.2 cm on average; chance would give a split that uneven less than one time in a hundred. So the shift is real and it comes from one or more of: using late camera images properly (`CARRY`), reading through shadows (`SHADOW_FIX`), and the recorder that runs beside each flight (`RECORD_SENSORS`). The gap handling was cleared by the run before, and the two changes that cannot be switched off (taking the pad's direction from where the marker's diagonals cross, and one more plugin in the simulator's world) are cleared by this one.

The likeliest of the three was the reading through shadows, which adds about 15 ms of work to every image and re-takes the marker's corners even when there is no shadow. A fifth run switched off that alone (`irregular_clean_shadow_off`) and came out in between: 2.2 cm at the median, 5 landings more than 3 cm out, 5.7 cm at worst. Landing by landing it is 0.7 cm closer on average than the runs with everything on and 0.5 cm further than the runs with everything off, and neither difference is beyond what chance gives with 15 landings. So the reading through shadows probably accounts for part of the shift, perhaps most, and the rest is the late-image handling, the recorder or chance.

That is as far as runs of 15 landings can take it. The whole shift is 1.2 cm and what is left to divide is about half a centimetre, which is the size of the run-to-run scatter; telling the remaining pieces apart would take several times as many landings. It is left there. Each of the three was added to fix a fault under a hard condition, so none can simply be removed: what this says is that at least one of them costs about a centimetre when the conditions are easy. The other rows of the results table were flown at stages in between and were not repeated.

### Everything together, in the light wind

Poor camera, shadow edge across the pattern, harsh sensors and the 4 m/s wind. First (`irregular_everything_wind_light`):

| | |
|---|---|
| Flights | 13 (a flight that fails ends its batch, so two batches stopped short of five) |
| Landed on the pad | 11 |
| Touchdown error of those, median / worst | 6.9 / 26.6 cm |
| Distance from the centre while following, median / 9 in 10 below | 7.3 / 17.1 cm |

The three batches are three different seas and winds, five landings each from different starting points. Their results differ (5, 2 of 3 and 4 of 5 on the pad) by no more than five landings each can differ by chance; nothing carries over from one batch to the next, since the simulator starts afresh.

Both failures began the same way: close to the deck the pad was not seen for more than a second.

- **One had in effect landed.** It committed, came down to the deck 9 cm from the centre, and while it stood there the pad had not been seen for 1.5 s. The lander believed it was still 0.4 m up, declared the pad lost, levelled off and climbed, and the wind carried it away.
- **The other was waiting 0.75 m up** when sightings became a second apart. The believed height went wrong again (as far as 1.3 m below the pad, in spite of the change above, which bounds the swing over a longer run of sparse sightings but not a single long extrapolation), the pad was declared lost, and the climb ended the same way.

So the combination that fails is specific: just above the deck the large marker no longer fits in the image and the small one is hard to read through blur, noise and shadow; the lander then has no height it can trust; and its answer to losing the pad, climbing with the drone level, does not work in wind. None of the three is solved here.

One smaller thing was changed: a drone that loses the pad during the committed descent, within 0.6 m of it, no longer turns back. It finishes the descent without sight of the pad, keeping its lean against the wind, for as long as the remaining height should take, and then takes itself to be down. Flown again in the same seas and winds (`irregular_everything_wind_light2`):

| | Before | With that change |
|---|---|---|
| Flights | 13 | 15 |
| Landed on the pad | 11 | 15 |
| Touchdown error, median / worst | 6.9 / 26.6 cm | 6.5 / 15.4 cm |
| Closing speed with the deck, median | 0.53 m/s | 0.44 m/s |
| Landings closing faster than 0.6 m/s | 1 of 11 | 4 of 15 |

![Touchdowns with everything together in a light wind](boat/irregular_everything_wind_light2/touchdowns.png)

All 15 landed. The change was written for one of the two earlier failures; that both kinds are gone in 15 flights is good and is not proof, since the second kind, the pad lost while waiting above the deck, was not addressed and happened once in 13 before.

Two cautions about this result:

- **The landings are harder than without the conditions.** The closing speed is about the same at the median, but 4 of 15 met the deck faster than 0.6 m/s, against 1 or 2 of 15 without conditions. With the pad seen only now and then near the deck, the moment is chosen on poorer information.
- **The closing speeds in this table were worked out afterwards from the true heights, and differ from the two runs' own summaries** (which say 0.34 and 0.24 m/s). The summaries measured the speed when the lander noticed it was down, and with a poor camera that can be a second after it is: 5 and 8 landings were recorded as closing at next to nothing. The measurement is corrected for later runs (`touchdown.py`). In the runs with one condition at a time the two ways agree, to within 0.04 m/s at the median, so those figures stand.

What is still not solved:

1. A marker of intermediate size, or a camera with a wider view, for the last metre.
2. Height close to the deck from something other than the camera, which on a real drone would be the rangefinder looking at the deck.
3. A recovery that keeps leaning into the wind while it climbs.


## Tilt correction

A separate flight checks the tilt correction. The drone hovers 1.5 m west and 1 m south of the static pad at 5 m and swings hard east-west and then north-south, tilting up to 20 degrees. Each detection is converted to a pad position with and without the correction and compared with the pad's true offset, taken from the autopilot's position estimate. The correction is also tried with roll, pitch or both reversed, so that a misread attitude convention would show up as one of those winning.

| Conversion (RMS horizontal error) | All 308 detections | Tilted more than 4° (127) | Tilted less than 1.5° (99) |
|---|---|---|---|
| Camera as it is, tilt ignored | 0.74 m | 1.13 m | 0.10 m |
| Corrected with the attitude as published | 0.05 m | 0.06 m | 0.05 m |
| Corrected, roll reversed | 0.99 m | 1.51 m | 0.13 m |
| Corrected, pitch reversed | 0.96 m | 1.47 m | 0.11 m |
| Corrected, both reversed | 1.38 m | 2.10 m | 0.16 m |

![Error in the pad's position with and without the tilt correction](checks/tilt_check/tilt_check.png)

The correction as written wins clearly and every reversed variant is worse than no correction, so the attitude is being read correctly. No time offset between image and pose timestamps improved the result, and the heading implied by the camera (89.3°) agrees with the autopilot's (89.9°).

The 5 cm that remains is the same whether the drone is tilted or level, so it does not come from the correction. It is a mix of the autopilot's own position error, which this comparison cannot separate out, and the detector reading about 2% long, which is about 4 cm at the distances flown. This was one flight at one heading and one height.

## Moving pad

Landing on the pad moving back and forth along its line: 2.5 m each way at 0.5 m/s, slowing down and turning round at 0.25 m/s². Each run is 3 batches of 10 landings with the simulator restarted between batches. Each landing starts from a random point 1.5 to 4 m from the middle of the pad's path at 5 m height, after a random wait of up to 12 s so that the pad is caught at a different point of its path each time. After the motors stop, the pad is brought to rest and the drone's and the pad's true positions are read from Gazebo.

There are three runs. The first exposed a fault in the landing logic, the second tested the fix, and the third repeats the second with a fault in the trial setup removed.

| | Run 1: first version | Run 2: commit rule fixed | Run 3: trial setup fixed |
|---|---|---|---|
| Attempts | 19 | 19 | 30 |
| Landed on the pad | 17 | 17 | 30 |
| Pad not found from the start point | 2 | 2 | 0 |
| Median error | 8.8 cm | 2.4 cm | 3.0 cm |
| Mean error | 13.2 cm | 4.5 cm | 5.3 cm |
| 95th percentile | 27.6 cm | 30.3 cm | 27.6 cm |
| Worst | 27.6 cm | 30.3 cm | 28.5 cm |
| More than 15 cm off | 7 | 1 | 3 |
| Average error along the pad's travel | 12.3 cm ahead | 4.1 cm ahead | 4.1 cm ahead |
| Spread across the pad's travel | 1.0 cm | 0.8 cm | 1.0 cm |
| Start point to touchdown (simulation time) | mean 21.1 s | mean 23.8 s | mean 19.3 s, longest 25.3 s |

![Touchdown points on the moving pad, run 3, relative to the pad's direction of travel](moving_pad_velocity/run3/touchdowns.png)

In the plot, right is ahead of the pad centre in the direction the pad was travelling at touchdown. The two groups are split by what the pad really did between the drone's commitment and touchdown, not by batch.

**Across the pad's travel the error is about 1 cm in every run.** Detection and the tilt correction are not the limit. Everything of interest happens along the direction of travel.

**Run 1** had two groups of landings: 8 within about 5 cm, and 7 between 22 and 28 cm ahead of the centre. I had predicted misses of that size from the pad changing speed during the blind last half metre, but the log showed that only 2 of the 7 were that. The other 5 followed a different pattern. While the pad turned round, the drone trailed it by up to 0.27 m and could not commit. When the turn-around ended, the drone caught up and committed at once, with the estimate still saying the pad was accelerating. The marker then went out of view, the estimate was never corrected, and the drone flew the last stretch at 0.62 to 0.68 m/s against the pad's 0.5 m/s. The waiting rule was steering commitments to the worst moment.

**Run 2** changed the rule: commit only when the pad's estimated acceleration has been near zero for 0.4 s, and fly the final stretch on velocity alone. With the same start points and seeds, none of the five turn-around cases repeated, and the landings more than 15 cm off fell from 7 to 1.

**Runs 1 and 2 shared a fault in the trial setup**, described under "Lessons learned": from the second landing of each batch, the start points were several metres from where they were meant to be, mostly 7 m east and 3 m north of the pad, at the edge of the camera's view. Two start points in each run were out of view altogether, the pad was never found, and the batch ended. The landing errors of those runs are valid measurements, but the start points were not the ones described above.

**Run 3** has the start points where they should be. All 30 landings ended on the pad. In the 27 where the pad held its velocity through the final descent, the worst error was 6.6 cm and the median 2.6 cm. In the 3 where the pad began to turn round after the drone had committed, the errors were 25 to 28.5 cm, all ahead of the centre: the drone kept the pad's earlier speed while the pad braked, and could not see it. That is 1 landing in 10, close to what the timing predicts for this path, where a turn-around begins every 12 s and the final descent takes about 1.5 s.

**On the circle** (radius 1.5 m, also 0.5 m/s, same 3 batches of 10), the picture is different:

| | Line, run 3 | Circle |
|---|---|---|
| Landed on the pad | 30 / 30 | 30 / 30 |
| Median error | 3.0 cm | 10.2 cm |
| 95th percentile | 27.6 cm | 12.5 cm |
| Worst | 28.5 cm | 12.9 cm |
| More than 15 cm off | 3 | 0 |
| Average position along the pad's travel | 4.1 cm ahead | 9.7 cm ahead |
| Average position across it | 0.1 cm right | 2.3 cm left (the outside of the turn) |
| Spread along / across | 8.1 cm / 1.0 cm | 1.2 cm / 1.1 cm |

![Touchdown points on the pad moving in a circle](moving_pad_velocity/circle/touchdowns.png)

There are no large misses, because a pad on a circle never changes pace suddenly. Instead every landing is off by nearly the same amount in the same direction: the touchdown points sit in a cluster about 1 cm wide, 10 cm from the centre. I first put this down to the blind last stretch, flown on an extrapolation that does not follow the curve. That was wrong, as the next section shows.

## Moving pad, with the small marker and the revised landing logic

Step 4e added the small marker and changed the landing logic. The paths, speed and trial procedure are the same as above.

| | Line, before | Line, after | Circle, before | Circle, after |
|---|---|---|---|---|
| Landed on the pad | 30 / 30 | 30 / 30 | 30 / 30 | 30 / 30 |
| Median error | 3.0 cm | 2.1 cm | 10.2 cm | 3.1 cm |
| Mean error | 5.3 cm | 3.3 cm | 10.0 cm | 3.2 cm |
| 95th percentile | 27.6 cm | 16.6 cm | 12.5 cm | 4.7 cm |
| Worst | 28.5 cm | 22.8 cm | 12.9 cm | 5.2 cm |
| More than 15 cm off | 3 | 2 | 0 | 0 |
| Average position along the pad's travel | 4.1 cm ahead | 2.0 cm ahead | 9.7 cm ahead | 3.0 cm ahead |
| Model's prediction for "after": median / worst | | 2.0 / 22.2 cm | | 2.4 / 4.5 cm |

![Touchdown points on the circle after step 4e](moving_pad_velocity/circle_4e/touchdowns.png)

![Touchdown points on the line after step 4e](moving_pad_velocity/line_4e/touchdowns.png)

**The circle offset was a fault in the controller, not in what the drone could see.** Before changing anything, the model was run with the pad visible all the way down: the offset stayed at 9 cm. The drone was riding a fixed distance ahead of the pad throughout the descent. The controller has a slow correction for steady offsets of that kind, but it kept the correction in a fixed frame, and over a pad on a circle the offset turns with the pad, so the correction always pointed where the pad had been heading a few seconds earlier. Turning the stored correction at the pad's own turn rate brought the offset from 9.7 to 3.0 cm. The 3 cm that remain are still systematic (spread 1.1 cm) and are not explained.

**On the line, the misses are smaller and no rarer.** The drone now waits 0.30 m above the pad instead of 0.85 m, so the drop after committing takes a fraction of a second. In the 26 landings where the pad held its velocity through that drop, the worst error was 4.7 cm. In the 4 where it began to turn round, the errors were 5, 7, 17 and 23 cm. Two landings over 15 cm against three before is no difference at this sample size; what changed is the size of the worst miss, 22.8 cm against 28.5 cm. The cause that remains is the estimate, not the view: when the pad starts to brake, the filter needs about half a second to notice, and the drone commits in that time. Further adjustments in the model did not remove these cases, and I stopped there instead of tuning against the model.

The model predicted both results before the runs, including that the line misses would remain.

What none of these numbers show: two paths at one speed, the pad level, no wind, a noiseless camera, the drone facing north throughout, and GPS in use for the drone's own position. Faster pads have not been measured. The simplified model in `test/moving_pad_sim.py` predicted the blind-descent misses but not the turn-around fault of run 1, because its drone followed turn-arounds more closely than the simulated ArduCopter does. All runs are in `docs/moving_pad_velocity/`.

What the static-pad landing numbers do not show: the pad was static, there was no wind, the camera was noiseless and undistorted, the drone always faced north, and the last metre was flown by the autopilot using GPS. They describe this simulation, not a real aircraft. The raw data, summaries and plots of both runs are in `docs/static_pad/baseline/` and `docs/static_pad/corrected/`, and the tilt check recording is in `docs/checks/tilt_check/`.
