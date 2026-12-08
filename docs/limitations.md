# Limitations and history

*Part of the project's working notes, written step by step as it was built. The short overview is the [README](../README.md). Other notes: [how it works](how-it-works.md), [results](results.md), [lessons learned](lessons.md), [building and running](running.md), [limitations and history](limitations.md), [repository layout](layout.md).*

Where these notes say "Numbers" they mean [results](results.md); "Lessons learned" is [lessons](lessons.md), "Build and run" is [running](running.md) and "Known limitations" is [limitations](limitations.md). Step numbers such as 5d or 6c are listed in the history table in [limitations](limitations.md).

- **The sea is flat and the boat's motion is imposed.** It hangs on joints and is driven at commanded speeds; no water pushes it. Its heave, roll and pitch are sums of sine waves, which a predictor built on sine waves finds easy.
- **The landing on the moving deck is measured in one size of sea (regular and irregular), at one boat speed, on 15 landings per run.** The rough sea is outside what it can do as built, and the tilt of the deck at touchdown (up to 4.9°) is recorded but not used in choosing the moment.
- **The irregular sea is still a sum of sine waves with a chosen spread of periods.** The predictor's error grows quickly with that spread (in the model), and no real boat's motion has been used.
- **The simulated rangefinder and flow sensor do not see the boat or the water.** They measure against SITL's own flat ground. The autopilot's height hold near the deck is therefore not tested by the deck.
- **Take-off is from a boat at rest**, see "Numbers".
- **Runs slower than real time.** On WSL2 with an RTX 3060 the simulation runs at roughly 0.5 to 0.8 times real time. ArduPilot and Gazebo advance in lockstep, so flight behaviour is unaffected, but it makes every test slower.
- **Without GPS, both landings are measured only with the ideal simulated sensor** described in the next point.
- **The simulated optical flow sensor is ideal.** SITL computes it from the drone's true velocity over flat, still ground. It has no surface-dependent noise and does not see the pad, the deck or water. Over a moving pad a real sensor would report speed relative to the pad.
- **With the rangefinder fitted the drone climbs 1.2 m higher than asked**, to 6.3 m for a 5 m target, and the cause is not pinned down.
- **What the autopilot does about a lost GPS after its 30 s timeout is not established.**
- **One landing handed over to LAND mode at 1.45 m instead of 1.0 m** because the detector went quiet for a moment around 1.5 m. How often that happens has not been counted.
- **The camera is fixed to the body, not stabilised.** When the drone tilts to accelerate, the pad appears displaced in the image. Both landings correct for this with the drone's attitude, verified in flight. On a real aircraft the correction would also inherit the error of the attitude estimate.
- **The last metre of the static-pad landing is flown by the autopilot.** Below about 1 m LAND mode takes over and holds position on GPS or optical flow, so the final accuracy depends on that source.
- **Landing accuracy is measured only in easy conditions.** See "Numbers" for what the trials leave out.
- **The camera-position correction is checked at one heading only.** It removed a constant 2 cm offset in landings facing north. Whether it holds at other headings has not been measured.
- **Range is biased when the marker is small.** In the synthetic tests the position is good to a few centimetres within 5 m. Beyond about 8 m the marker is roughly 20 pixels wide and the range reads up to 5% long, while the direction stays within a degree. In the simulator, hovering at 5 m with the pad 3.61 m to the side, the detector reported a sideways offset of 3.67 m and found the marker in essentially every frame. The landing trials later checked range against the simulator's ground truth at 5 m; see "Numbers".
- **A pad that brakes just as the drone commits is still missed.** On the 0.5 m/s line this happened in 6 of 60 landings across the GPS and optical flow runs, 16 to 23 cm off. The filter needs about half a second to notice the pad's change of pace. Knowing the pad's path in advance would remove it; a ship's motion is not known in advance.
- **About 3 cm of steady offset remains on the circle**, ahead of the centre, unexplained.
- **A circle at 1.0 m/s never lands** in the model: the pad's acceleration is beyond what the filter tracks, and the drone waits. Not tried in the simulator.
- **The drone waits with about 0.2 m under its legs.** Gazebo here models no ground effect or rotor wash off the pad; a real drone would need more room or a different final approach.
- **The moving-pad landing is measured at one speed.** Faster pads run in the model and have not been measured in the simulator. The drone also trails a turning pad by up to 0.27 m higher up, which suggests it lags its commands more than the 0.4 s the controller allows for; that has not been tuned.
- **The velocity-command landing relies on the autopilot's position** as a local reference. The landing by leaning (step 5d) does not, from the switch to ALT_HOLD onwards; its takeoff, its flight to the start point and its height still come from the autopilot.
- **The landing by leaning stands 4.1 cm off centre on the circle**, ahead and to the outside of the turn, the same in every landing. See "Numbers".
- **The landing by leaning is measured on 30 landings per path at one pad speed.** That is too few to say the line's outliers are gone; its worst landing was 12.8 cm off.
- **The stick map is measured, for one airframe.** A different drone, weight or parameter set needs the calibration flight again.
- **The landing touches down at 0.5 m/s** and waits only 0.4 s in the median before committing; neither has been tuned.
- **ALT_HOLD changes its climb rate slowly on this airframe** (about 3 s to stop a 0.5 m/s descent). Whether that is the simulated drone, its parameters or the mode has not been separated.
- **A steady offset of about 2 cm showed in all three hold flights from 6.4 m**, cause not found.
- **The moving pad stays level.** It slides east and north only. It cannot heave, roll or pitch.
- **The large marker is unreadable below about 0.6 m and the small one below about 0.15 m.** With the drone standing on the pad the small marker was still read, 0.09 m from the lens, but the rendered-image tests put reliable reading at 0.15 m.
- **Long runs with the Gazebo window open have stalled twice**, cause unknown. See "Lessons learned".
- **No hardware validation.** Nothing here has flown on a real vehicle. The project reduces known contributors to the sim-to-real gap; it cannot measure the gap itself.

| Step | Goal | State |
|------|------|-------|
| 1 | ArduPilot SITL, Gazebo, ROS 2 and Mission Planner running together | Done |
| 2 | ROS 2 node commanding takeoff, velocity and landing | Done |
| 3a | World with a marker pad and a downward camera | Done |
| 3b | Detector node: marker position relative to the camera | Done |
| 3c | Landing controller: centre over the marker and descend, GPS still on | Done |
| 3d | Landing error measured over repeated runs | Done |
| 4a | Pad that moves along a line or a circle, followed by the detector from a hover | Done |
| 4b | Camera measurement corrected for the drone's tilt, checked in flight | Done |
| 4c | Controller that matches the pad's speed and lands without LAND mode | Done |
| 4d | Landing error on the moving pad, measured over repeated landings (line and circle at 0.5 m/s) | Done |
| 4e | A second, smaller marker so the pad stays in view down to touchdown, and the landing logic revised to use it | Done |
| 5a | GPS switched off with nothing in its place: what the autopilot does | Done |
| 5b | Optical flow in place of GPS: checked against truth, static-pad landing measured | Done |
| 5c | Moving-pad landing without GPS, measured against step 4e | Done |
| 5d | Landing steered by lean angle with the camera as the only horizontal reference: stick check, tracker, hold, landing measured against 5c | Done |
| 6a | A boat that carries the pad: take off from it, follow it at 2 m/s on a flat sea and land on it, measured | Done |
| 6b | Deck motion: heave, roll and pitch, recorded against the tracker, and a predictor for the deck's height | Done |
| 6c | The drone's vertical response, and landing on a heaving and tilting deck with touchdown timing (moderate sea) | Done |
| 6d | An irregular sea for a fairer test of the predictor, and landing in it | Done |
| 6e | Demo video recorded from a camera that travels with the boat | Done |
| | Deck tilt in the choice of moment, take-off from a moving deck, the rough sea | Not planned: see the README |
| 7a | A less than perfect camera: noise, blur, lost and late frames. The tracker made to take late detections, the landing to wait for a steady pad | Done |
| 7b | Shadows on the pattern: suns that put the boat's or the drone's shadow on the pad, a detector that reads through them, and a pad position that no longer jumps between images | Done: 15 of 15 with a shadow edge across the pattern |
| 7c | Sensors that are not ideal: vibration, fixed errors and noise on the autopilot's inertial sensors, barometer, rangefinder and flow sensor | Done: 14 of 14 at the harsh level, about 2 cm further from the centre |
| 7d | Wind: a mean wind with gusts and the drag it puts on the drone | Done: 15 of 15 on the pad in a 7 m/s wind, 9.8 cm median. The drone is carried downwind during the last descent; raising two controller limits did not help and the cause is open |
| 7e | Everything together: poor camera, shadow, noisy sensors and wind in one run | Done. Light wind: 11 of 13 on the pad. Strong wind: 0 of 2. Two faults found and fixed; the pad is lost close to the deck, and the recovery climb does not work in wind |
