# Building and running

*Part of the project's working notes, written step by step as it was built. The short overview is the [README](../README.md). Other notes: [how it works](how-it-works.md), [results](results.md), [lessons learned](lessons.md), [building and running](running.md), [limitations and history](limitations.md), [repository layout](layout.md).*

Where these notes say "Numbers" they mean [results](results.md); "Lessons learned" is [lessons](lessons.md), "Build and run" is [running](running.md) and "Known limitations" is [limitations](limitations.md). Step numbers such as 5d or 6c are listed in the history table in [limitations](limitations.md).

Follow the official ArduPilot guides in this order. They create the workspace `~/ardu_ws` used below.

1. [ROS 2 with SITL](https://ardupilot.org/dev/docs/ros2-sitl.html)
2. [ROS 2 with Gazebo](https://ardupilot.org/dev/docs/ros2-gazebo.html)

Then clone and build this package:

```bash
cd ~/ardu_ws/src
git clone https://github.com/TeaTimeIroh/drone-ship-landing.git
cd ~/ardu_ws
colcon build --packages-select ship_landing
source install/setup.bash
```

Terminal 1, the simulator with the landing pad and the marker detector. Start it from the workspace folder, because the simulator writes its own files into the folder it is started from:

```bash
cd ~/ardu_ws
ros2 launch ship_landing pad_sim.launch.py
```

Add `view:=true` to also open the camera view with the detection drawn on it. `landing_pad.launch.py` starts the simulator alone, without the detector.

Add `nav:=flow` to fly without GPS, on simulated optical flow:

```bash
ros2 launch ship_landing pad_sim.launch.py nav:=flow
```

Values written from Mission Planner are saved by the autopilot and override the parameter files on later starts.

For the moving pad, add `world:=moving_pad`. This also starts `pad_mover`:

```bash
ros2 launch ship_landing pad_sim.launch.py world:=moving_pad
ros2 launch ship_landing pad_sim.launch.py world:=moving_pad pattern:=circle pad_speed:=1.0
ros2 param set /pad_mover speed 0.0          # change the speed while it runs; 0 stops the pad
```

To land on it:

```bash
ros2 run ship_landing land_on_moving_pad --ros-args -p use_sim_time:=true
```

After the motors stop, the node stops the pad and prints the true touchdown position from Gazebo. Restart the simulator before another landing, because the drone is then standing on the pad, not at its take-off point. `land_on_pad` is for the static pad and should not be used in this world. To only watch the detector follow the pad, hover with `ros2 run ship_landing takeoff_demo --ros-args -p use_sim_time:=true -p cruise_speed:=0.0 -p cruise_time:=60.0`.

Terminal 2, once the simulator log shows "EKF3 IMU0 is using GPS": take off and land on the pad.

```bash
ros2 run ship_landing land_on_pad --ros-args -p use_sim_time:=true
```

To check where it landed, ask Gazebo for the drone's true position; the pad centre is at x = 3, y = 2:

```bash
gz model -m iris -p
```

The simpler demo, without the camera, takes off, flies east for 5 s and lands:

```bash
ros2 run ship_landing takeoff_demo --ros-args -p use_sim_time:=true
```

Optional, for watching autopilot status: `mavproxy.py --console --map --aircraft test --master=:14550`. Add `rviz:=true` to the launch command for RViz; it is off by default because it slows the simulation.

Parameters, all optional:

| Node | Parameter | Default | Meaning |
|------|-----------|---------|---------|
| both flight nodes | `prefix` | found at start-up | Namespace of the ArduPilot DDS topics and services, for example `/ap/v1` |
| both flight nodes | `target_alt` | `5.0` | Takeoff altitude in metres |
| `takeoff_demo` | `cruise_speed` | `1.0` | Speed of the cruise leg, m/s |
| `takeoff_demo` | `cruise_time` | `5.0` | Length of the cruise leg, seconds of simulation time |
| `land_on_pad` | `gain` | `0.5` | Horizontal speed per metre of offset, 1/s |
| `land_on_pad` | `max_speed` | `1.0` | Horizontal speed limit, m/s |
| `land_on_pad` | `descent_fast`, `descent_slow` | `0.5`, `0.3` | Descent rate above and below 2 m, m/s |
| `land_on_pad` | `handover_height` | `1.0` | Height at which LAND mode takes over, m |
| `land_on_pad` | `camera_forward`, `camera_left` | `0.020`, `-0.010` | Camera position relative to the drone's centre, m |
| `land_on_moving_pad` | `gain` | `1.0` | Extra speed per metre of offset from the pad, 1/s |
| `land_on_moving_pad` | `lead_time` | `0.4` | How far ahead the pad's velocity is taken, to cover the drone's lag, s |
| `land_on_moving_pad` | `max_closing_speed` | `1.0` | Speed relative to the pad while catching up, m/s |
| `land_on_moving_pad` | `commit_height` | `0.30` | Camera height above the pad at which it waits before the final descent, m |
| `land_on_moving_pad` | `final_descent` | `0.5` | Rate of the final descent, m/s |
| `land_on_moving_pad` | `measure` | `true` | Stop the pad after landing and report the true touchdown position |
| `pad_mover` | `pattern` | `line` | Path of the pad: `line` or `circle` |
| `pad_mover` | `speed` | `0.5` | Speed along the path, m/s, 0 to 3; can be changed while running |
| `pad_mover` | `travel`, `heading` | `2.5`, `0.0` | Line: distance each way from the start point, m, and direction in degrees (0 is east-west) |
| `pad_mover` | `radius` | `1.5` | Circle: radius, m |
| `pad_mover` | `accel` | `0.25` | How quickly the pad's speed changes, m/s² |

Example: `ros2 run ship_landing land_on_pad --ros-args -p use_sim_time:=true -p target_alt:=8.0`

`marker_detector` publishes `landing_pad/pose` (`geometry_msgs/PoseStamped`, marker centre in the camera optical frame: x right in the image, y down in the image, z out of the lens) and `landing_pad/debug_image`. With the camera pointing down, image-right was the drone's right and image-up was the drone's forward direction; this was observed at one heading only. Its parameters are `image_topic`, `camera_info_topic`, `marker_size` (metres, default 1.0), `marker_id` (default 0) and `publish_debug_image`.

## Measuring landing accuracy

`landing_trials` repeats the landing from random start points 1.5 to 4 m from the pad and records, for each one, the drone's true touchdown position as reported by Gazebo. `run_trials.sh` runs several batches, restarting the simulator between batches so they are independent, then writes a summary and a plot of the touchdown points:

```bash
cd ~/ardu_ws/src/drone-ship-landing
ship_landing/tools/run_trials.sh 3 10        # 3 batches of 10 landings, about 35 minutes
```

`tilt_check` records the flight behind the tilt correction table, in the static pad world, and `analyze_tilt.py` turns the recording into a summary and a plot:

```bash
ros2 run ship_landing tilt_check --ros-args -p use_sim_time:=true -p output:=results/tilt_check
python3 ship_landing/tools/analyze_tilt.py results/tilt_check
```

Results go to `results/<date_time>/`: one CSV per batch, `summary.md` and `touchdowns.png`. The two runs reported under "Numbers" are kept in `docs/static_pad/`. The start points depend only on the batch number, so two runs can be compared landing by landing. To re-run only the analysis: `python3 ship_landing/tools/analyze_trials.py results/<run>/batch_*.csv --out results/<run>`.

## Measuring accuracy on the moving pad

`moving_pad_trials` does the same on the moving pad. Each landing is followed by a measurement with the pad at rest, and the next one takes off from the pad. A trial that does not end with the drone standing on the pad ends its batch, since a drone left on the ground would be in the pad's way.

```bash
bash ship_landing/tools/run_moving_trials.sh 3 10              # 3 batches of 10 landings, about an hour
PATTERN=circle bash ship_landing/tools/run_moving_trials.sh    # the pad on its circle
PAD_SPEED=1.0 bash ship_landing/tools/run_moving_trials.sh     # a faster pad
NAV=flow bash ship_landing/tools/run_moving_trials.sh          # GPS off, optical flow instead
GUI=false bash ship_landing/tools/run_moving_trials.sh         # without the Gazebo window
```

Results go to `results/moving_<date_time>/`: one CSV per batch, `summary.md` and `touchdowns.png`, drawn relative to the pad's direction of travel.

On the boat:

```bash
WORLD=ship SHIP_SPEED=2.0 GUI=false bash ship_landing/tools/run_moving_trials.sh 3 10
```

or by hand, `ros2 launch ship_landing pad_sim.launch.py world:=ship nav:=flow` and then `land_by_leaning` with `-p pad_x:=0.0 -p pad_y:=0.0 -p pad_z:=0.0 -p ship_speed:=2.0`.

The same script measures the landing by leaning, which writes its results in the same columns:

```bash
LANDER=lean NAV=flow GUI=false bash ship_landing/tools/run_moving_trials.sh 3 10
```

A single landing by leaning, with the moving pad world running without GPS:

```bash
ros2 run ship_landing land_by_leaning --ros-args -p use_sim_time:=true -p output:=results/lean_landing
```

For the static pad add `-p pad_x:=3.0 -p pad_y:=2.0`; these say where the pad starts and are used only for the truth columns of the recording. `hold_over_pad` takes the same arguments and holds over the pad for 40 s without landing.

## A less than perfect camera

Add `camera:=mild` or `camera:=harsh` to any `pad_sim.launch.py` command to spoil the image the detector is given (noise, blur, smear, changing exposure, lost and late frames; see [results](results.md)). `rqt` then shows the spoiled image with the detection drawn on it. In the measurement script it is `CAMERA=harsh`, and it is written into the run's `run_info.txt`.

```bash
ros2 launch ship_landing pad_sim.launch.py world:=ship nav:=flow sea:=moderate_irregular camera:=harsh
WORLD=ship SEA=moderate_irregular CAMERA=harsh GUI=false bash ship_landing/tools/run_moving_trials.sh 3 5
```

## Recording the demo video

A recording of the simulator's window plays at the speed the simulator ran, about half of real time here and uneven. The demo is recorded from a camera inside the simulation instead: it rides off the boat's port quarter, level, while the hull heaves and rolls in front of it, and every frame is placed by its simulation time, so the video plays at true speed.

Because the camera travels with the boat and the sea is one flat colour, nothing in its view would show that the boat is moving. `demo:=true` therefore loads `worlds/ship_demo.sdf`, the ship world with buoys and streaks of foam that are fixed in the world and go by at the boat's 2 m/s. They are only looked at, and the lane the boat runs in is clear of them. The measured runs use the plain world and no camera.

```bash
ros2 launch ship_landing pad_sim.launch.py world:=ship nav:=flow sea:=moderate_irregular demo:=true
ros2 run ship_landing demo_recorder --ros-args -p use_sim_time:=true -p output:=results/demo
ros2 run ship_landing land_by_leaning --ros-args -p use_sim_time:=true -p pad_x:=0.0 -p pad_y:=0.0 -p pad_z:=0.0 \
    -p ship_speed:=2.0 -p deck_aware:=true -p time_touchdown:=true -p output:=results/demo_flight
# when the landing is measured, stop the simulator; the recorder then finishes the file by itself
python3 ship_landing/tools/make_demo.py results/demo results/demo_flight
```

The conditions can be added to the first line (`camera:=harsh sun:=ahead sensors:=harsh wind:=light`) to record the same flight under them; with a sun option the demo world with that sun is loaded (`worlds/ship_demo_sun_*.sdf`).

`make_demo.py` cuts the video to the flight, from the take-off to 6 s after the touchdown, and makes the GIF. Nothing is drawn on the video and nothing is left out in between. `demo.mp4` is at true speed; the GIF plays the whole of it at 3 times the speed, because a landing takes about 80 s. In VS Code these are the four tasks named "Demo 1" to "Demo 4". After changing `worlds/ship.sdf`, run `python3 ship_landing/tools/make_demo_world.py` to write the demo world again.

## From VS Code

With the repository folder open in VS Code (WSL), the same commands are available as tasks: Terminal > Run Task, or Ctrl+Shift+P and "Tasks: Run Task". They are defined in `.vscode/tasks.json` and set up their own environment from `env.sh`. The start tasks refuse to run while a simulator is already up, because a second one leaves every node without a clock.

| Task | What it does |
|------|--------------|
| Sim: start static pad | Simulator, autopilot and detector |
| Sim: start static pad with camera view | The same, plus the camera view |
| Sim: start static pad without GPS (optical flow) | The same, with GPS off and optical flow on |
| Sim: start moving pad | The moving pad world with the camera view; asks for line or circle, and GPS or optical flow |
| Sim: stop everything | Stops the simulator and any leftover processes, and lists any that survive |
| Fly: land on static pad | Marker-guided landing |
| Fly: land on moving pad | Follow the moving pad, land on it, report the true touchdown position |
| Fly: takeoff demo | Take off, fly east, land |
| Fly: hover and watch | Hover at 5 m for 60 s, then land where it took off |
| Pad: set speed | Changes the moving pad's speed; 0 stops it |
| Measure: static pad quick check | Two landings with the simulator already running |
| Measure: static pad full run | Three batches of ten landings, starting its own simulator |
| Measure: static pad full run without GPS | The same on optical flow |
| Measure: moving pad quick check | Two landings on the moving pad, starting its own simulator; asks the same two things |
| Measure: moving pad full run | Three batches of ten landings on the moving pad |
| Measure: tilt check | Swinging flight near the static pad, then the tilt correction summary |
| Check: navigation against Gazebo | Flies a square and a hover, compares the autopilot's position with the truth |
| Check: response to velocity commands | Records how the true speed follows a command, then summarises it |
| Fly: hold over static / moving pad by leaning | Hold over the pad for 40 s on lean angles, camera only, then summarise |
| Fly: land on static / moving pad by leaning | Land that way and report the true touchdown position |
| Measure: landing by leaning quick check / full run | The moving-pad trials flown by leaning, on optical flow, starting their own simulator |
| Check: steering by stick positions | Pushes each stick in ALT_HOLD and reports which way the drone leans |
| Check: calibrate the sticks | Measures lean against stick position |
| Check: camera-only pad tracking | Records the relative tracker against the truth while another node flies |
| Check: where is the drone | True position from Gazebo |
| Build package | `colcon build` for this package (Ctrl+Shift+B) |
| Run tests | The pytest suite |

## Tests

The detection code is tested against synthetic camera views with a known marker position, the landing logic against a closed-loop model with camera delay, noise, dropped frames and a camera that tilts with the drone, and the pad's path generator against its travel, speed and acceleration limits, the tilt correction against a model of a drone that leans as it accelerates, and the moving-pad landing in a closed-loop model with a pad on a line or a circle, a lagging drone, late and missing camera frames and a camera that loses the marker when it is too close or too far to the side. The relative tracker, the lean controller and the landing by leaning have a second model of their own, with a lean that lags the stick, a delayed stick, and stick maps that can be made wrong on purpose. No simulator is needed:

```bash
cd ~/ardu_ws/src/drone-ship-landing/ship_landing
python3 -m pytest test/test_pad_detection.py test/test_landing_control.py test/test_ground_truth.py test/test_trial_stats.py test/test_pad_motion.py test/test_levelling.py test/test_pad_tracking.py test/test_moving_trial_stats.py test/test_relative_tracking.py test/test_lean_control.py test/test_lean_landing.py
```

These tests check the logic. They say little about real accuracy, because the drone model in them is far simpler than the simulator.

## Shadows on the pad

```bash
# two landings with the boat's shadows on the pad; keeps a camera image every 2 s
WORLD=ship SEA=moderate_irregular SUN=ahead FRAMES=true bash ship_landing/tools/run_moving_trials.sh 1 2
# the drone's own shadow
WORLD=ship SEA=moderate_irregular SUN=high FRAMES=true bash ship_landing/tools/run_moving_trials.sh 1 2
# control: the detector as it was before it could read through shadows
WORLD=ship SEA=moderate_irregular SUN=ahead SHADOW_FIX=false bash ship_landing/tools/run_moving_trials.sh 1 2
```

`SUN` is `astern` (the default, no shadow on the pad), `ahead` or `high`. The worlds are `worlds/ship_sun_ahead.sdf` and `ship_sun_high.sdf`, written from `ship.sdf` by `python3 ship_landing/tools/make_sun_worlds.py`; run it again after changing `ship.sdf`. With `FRAMES=true` the images go to `frames_<batch>/` in the results folder, named by simulation time and the range at which the pad was found, or `none`. The detector's log line says how many recent detections were made only after taking a shadow out.

## Sensors that are not ideal

```bash
WORLD=ship SEA=moderate_irregular SENSORS=mild  bash ship_landing/tools/run_moving_trials.sh 1 2
WORLD=ship SEA=moderate_irregular SENSORS=harsh bash ship_landing/tools/run_moving_trials.sh 1 2
```

`SENSORS` is `clean` (the default, the simulator's usual), `mild` or `harsh`. It adds `config/sensors_mild.parm` or `sensors_harsh.parm` to the autopilot's parameters; the files say what each line does. This is separate from `CAMERA`, which is the drone's camera.

## Wind

```bash
WORLD=ship SEA=moderate_irregular WIND=light  bash ship_landing/tools/run_moving_trials.sh 1 2
WORLD=ship SEA=moderate_irregular WIND=strong bash ship_landing/tools/run_moving_trials.sh 1 2
```

`WIND` is `none` (the default: no wind and no air drag), `light` or `strong`. `WIND_FROM` is the compass bearing it comes from, 60 by default; the boat heads east, 90. Ship world only. Every 10 s the `wind` node writes the average wind and force to the simulator log, with the lean that force takes to hold.

## Switching later changes off, for comparison

```bash
SPREAD_GAPS=false WORLD=ship SEA=moderate_irregular GUI=false bash ship_landing/tools/run_moving_trials.sh 3 5
```

`SPREAD_GAPS=false` runs the tracker as it was before it treated gaps between sightings specially; `RECORD_SENSORS=false` leaves out the recorder of inertial readings; `SHADOW_FIX=false` and `CARRY=false` do the same for the two earlier changes. Seas, winds and starting points depend only on the batch number, so two runs with the same options otherwise are the same landings and can be compared one by one.
