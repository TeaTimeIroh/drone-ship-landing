# Lessons learned

*Part of the project's working notes, written step by step as it was built. The short overview is the [README](../README.md). Other notes: [how it works](how-it-works.md), [results](results.md), [lessons learned](lessons.md), [building and running](running.md), [limitations and history](limitations.md), [repository layout](layout.md).*

Where these notes say "Numbers" they mean [results](results.md); "Lessons learned" is [lessons](lessons.md), "Build and run" is [running](running.md) and "Known limitations" is [limitations](limitations.md). Step numbers such as 5d or 6c are listed in the history table in [limitations](limitations.md).

These cost time during setup and are not obvious from the guides.

**ArduPilot build fails with a missing `config.h.in`.** A git submodule was not checked out:

```bash
cd ~/ardu_ws/src/ardupilot
git submodule update --init --recursive --force
```

**Gazebo opens but no drone appears; the log shows `Unable to find uri[package://ardupilot_gazebo/...]`.** The model search path is missing one folder. Add to `~/.bashrc`:

```bash
source ~/ardu_ws/install/setup.bash
export GZ_SIM_RESOURCE_PATH=$HOME/ardu_ws/install/ardupilot_gazebo/share:$GZ_SIM_RESOURCE_PATH
export SDF_PATH=$GZ_SIM_RESOURCE_PATH
```

**MAVProxy floods the terminal with "time moved backwards" (WSL2).** The Linux clock was jumping back by more than a second, several times a minute. Turning off the NTP service inside Ubuntu, so that Windows is the only time source, stopped it. I did not confirm the root cause beyond that.

```bash
sudo timedatectl set-ntp false
```

**Mission Planner cannot connect over UDP (WSL2 on Windows 10).** Connect with TCP to `127.0.0.1`, port `5762`.

**ROS 2 topic and service names change with a parameter.** They are `/ap/v1/...` when the autopilot parameter `DDS_USE_NS` is 1 and `/ap/...` when it is 0. Check with `ros2 service list -t | grep ap/`. After being caught by this, the nodes now look the prefix up when they start.

**The order of the autopilot's defaults files matters.** Adding my own parameter file to the end of the `--defaults` list silently changed `DDS_USE_NS` from 1 to 0, which renamed every topic. Reading ArduPilot's loader (`AP_Param.cpp`) suggests why: it re-reads the defaults later in start-up only if the last file in the list contained parameters it could not place the first time, and the DDS parameters depend on that second read. Keeping a DDS file last, as the upstream launch file does, restored the names. `param show <name>` in MAVProxy shows the value actually in use, and was what exposed this. Two earlier explanations (a start-up race, then saved parameters in `eeprom.bin`) were wrong.

**ArduPilot's body-frame velocity command has +y pointing right.** ROS convention (REP-103), and the comment in ArduPilot's own `AP_DDS_ExternalControl.cpp`, say +y is left. On the first marker-guided flight the drone closed the forward gap correctly while flying away sideways, ending 8.6 m from the pad. The detector's log made the cause obvious: one offset shrinking, the other growing. `flight_base.py` now flips the sign in one documented place.

**A node that starts before the autopilot has finished booting can arm and then be unable to take off.** In the first automated run the mode change was accepted early, arming succeeded later, and every takeoff was then refused. The likely cause is the autopilot's own start-up resetting the flight mode after the early change; this was not confirmed. The nodes now wait for the autopilot's pre-arm check, and read back the reported mode and arming state before each step, repeating the sequence if either has changed. Commanding a state and assuming it held was the mistake.

**The simulator stalled twice in long runs and the cause is not found.** Both times a measurement run went silent in mid-flight while Gazebo's window barely responded, although it still showed 70 to 80% of real time. The nodes run on simulation time, so a clock that stops reaching them stops them. The second time memory was checked and ruled out (9 GB free, no swap in use), and the simulator's log ended with routine lines. Both stalls happened with the Gazebo window open, well into a long session; the next three hour-long runs, without the window, went through. Two stalls and three clean runs suggest the window and do not establish it. A stalled batch can be repeated on its own with the same seed, which is what was done.

**Sticks sent to a topic nobody reads look exactly like centred sticks, until the mode changes.** The first stick flight published to `/joy` instead of `/ap/v1/joy`, because the base class never stored the prefix it had found. In GUIDED nothing showed. On the switch to ALT_HOLD the autopilot read the simulator's own throttle stick, which rests at the bottom, and the drone sank 4.5 m at 2.5 m/s before the node took it back. The nodes now hand over only after the autopilot's `rc` topic has shown their stick values in force for a second, and return to GUIDED at once if the height moves without being asked to.

**A summary can be right about where the drone landed and silent about how.** Thirty landings by leaning came back with a median error of 1.3 cm and one final descent each. One log line, `WAIT -> CONTACT`, did not fit: the drone was on the pad before it had decided to land. The per-flight recordings showed that most landings had gone that way. The counters had been written for the path the code was meant to take. Recording the true height next to the tracked one, and the throttle stick next to both, is what made the fault visible in minutes once someone looked.

**The autopilot's simulator and the world's simulator each have their own ground.** Gazebo knows the boat, the sea and the pad. SITL knows none of them: its rangefinder and optical flow sensor measure against a ground of its own, which by default is the real terrain around its start location. On a runway the two agree well enough to go unnoticed. On a boat that sails 300 m they do not, and the first sign was a take-off that got lower every time. Anything the autopilot does with those two sensors near the deck is, in this setup, not tested against the deck.

**A sea that is only a picture can still get in the way, twice.** The sea was a solid flat sheet. First the boat's collision boxes landed on it: the deck heaved up but never down, stopping 2 cm below its rest position with its roll locked at zero, and it took a recording of the true joint angles to see that what looked like an odd motion was a boat sitting on the water. Then, with that fixed, the sheet hid the marker whenever the deck dipped below the waterline. Neither had anything to do with the landing, and both would have been blamed on it.

**Starting a second simulator stops the clock for every node.** With one Gazebo already running, a second one logs `Found additional publishers on /clock, using namespaced clock topic only` and publishes its clock under another name. No simulation time reaches ROS, so nodes using `use_sim_time` wait forever, while camera images keep arriving and make everything look alive. Stop the old simulator first; `pgrep -a -f "gz sim"` shows whether one is still running.

**A one-line stop command killed itself.** The VS Code task that stops the simulator was a chain of `pkill -f <name>` commands. `pkill -f` matches whole command lines, and the task's own shell had every one of those names in its command line, so the second `pkill` ended the shell and the rest never ran. Gazebo stopped, the autopilot and the other processes did not, and "stopped" was never printed. The commands now live in `tools/stop_sim.sh`, whose command line contains none of the names, and it lists anything still running.

**A joint driven by speed commands ignores its position limits unless it has an effort limit.** Gazebo's physics engine reports this in the log. The moving pad's joints have both.

**The autopilot will not stop the motors on request while it thinks it is flying.** A disarm request over DDS is refused until ArduPilot's landing detector is satisfied. That is useful as a safeguard, but the detector does not accept a leaning drone. On the first moving-pad landing the drone, standing on the pad, was still commanded to fly at the pad's last estimated velocity. The pad turned round, the estimate could not follow because the marker was out of view, and the autopilot leaned against the pad to correct a velocity error that grew to 1 m/s. The motors ran for 10 s until the fallback. Commanding the velocity the drone already has, measured from its own position, removed the error; the motors then stopped 1.7 s after contact.

**A rule meant to pick a good moment picked the worst one.** The moving-pad landing waited above the pad until it was centred and the pad "steady", then committed. In flight, the drone was off-centre for as long as the pad was turning round, so the first moment that passed the test was just after a turn-around, when the estimate of the pad's acceleration was still out of date and about to be frozen by the blind descent. Five of seventeen landings missed by about 26 cm because of it. The test now asks for what was actually needed, no estimated acceleration, instead of a proxy for it. The closed-loop model had not shown the problem, because its drone was better at following turn-arounds than the real one.

**A plausible explanation was wrong, and a cheap check showed it.** The circle landings were all about 10 cm ahead of the centre. I blamed the blind final descent and planned the small marker as the cure. Running the model with the pad visible to the bottom, before building anything, left the offset where it was, which pointed to the controller instead. The marker was still worth adding, but it would not have fixed the circle.

**OpenCV versions treat a marker inside a marker differently.** OpenCV 4.5 reports both. OpenCV 5.0, which this machine runs, reports only the inner one once it can be read, and from 3 m the inner marker is about ten pixels wide and its position was 10 cm off. The detector now paints over the small marker and looks again whenever the large one should still fit in the image.

**Waiting close above the pad needs a gentle arrival.** With the waiting height at 0.30 m, a sluggish drone in the model overshot the height and touched the pad before committing. The descent rate now falls off with the distance still to go.

**A weakness can sit just under the conditions you always test in.** The static-pad landing was measured over 60 landings and looked finished. All of them started from 5.3 m. It turned unstable a metre higher, and nothing in those 60 landings hinted at it. The cause, the uncorrected camera tilt, was listed under "Known limitations" as something the landing "relies on low speeds" to get away with.

**Three plausible explanations in a row were wrong.** When the first landing without GPS wandered, the new sensor was the obvious suspect, and it was blamed in three different ways. Each was cheap to test against Gazebo's truth and each test said no. What remained was the one thing that differed and had nothing to do with navigation: the starting height. Changing one thing at a time, GPS at the new height and flow at the old one, settled it in two flights.

**A perfect simulated sensor makes a hard problem look solved.** Losing GPS in flight cost 2 cm of drift in half a minute, and optical flow matched GPS to the centimetre. Both say more about the simulated sensors than about flying without GPS. The numbers are reported as measured, with that caveat next to them.

**Adding a rangefinder changed what "take off to 5 m" means.** The drone climbed to 6.3 m instead of 5.3 m and held it knowingly. ArduCopter measures a GUIDED takeoff height against the terrain when a rangefinder is available, which is the likely reason, but Mission Planner showed a rangefinder reading of zero throughout and the cause is not pinned down.

**The autopilot's position is measured from home, and home moves when the motors are armed.** `pose/filtered` is relative to home, and ArduCopter resets home at every arming. The moving-pad trials re-arm on the pad, so from the second landing on, every position was measured from a different spot, and start points given in world coordinates ended up metres away. The landing itself did not care, since it only uses differences, which is why the fault survived two runs: it showed only as start points at the edge of the camera's view and two "pad was not found" failures that happened to be the two northernmost start points. The trials now tie the autopilot's frame to the world before each flight, using the drone's known position on the ground.

**Restarting the pad synchronised it with the trial.** Each trial sets the stopped pad moving again and then lands some fairly constant time later, so the pad was always at a similar point of its path at touchdown. In a rehearsal against a stand-in autopilot, all three landings fell during a turn-around. The random wait before each landing now spans a full leg of the pad's path.

**Rebuild after editing.** Even with `colcon build --symlink-install`, an edited node kept running its old code until the package was rebuilt.

**Files copied in through Windows Explorer bring `:Zone.Identifier` files with them.** They are ignored in `.gitignore` now.

**Read the first error, not the last.** When the launch failed, hundreds of lines followed, but one early line named the missing file and everything after it was a consequence.
**"Long enough" is not "complete".** The deck predictor waited until its history spanned 25 s. A few seconds of sightings during the climb after take-off and a few more during the descent span 25 s too, with nothing in between. Two of 30 landings on the moving deck were let down on such a fit, and both landed well, so no summary showed it; the two landings that took 15 s instead of 37 did. A test of readiness has to ask what the data covers, not only how far apart its ends are.
