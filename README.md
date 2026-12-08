# Drone Ship Landing

A simulated quadcopter takes off from a moving boat, follows it, and lands back on its deck while the deck rises, falls and rolls. GPS is switched off. The drone finds the deck with its own downward camera and steers by that alone.

![The drone takes off from the boat, follows it and lands on its heaving deck](docs/demo.gif)

*One whole flight in the simulator, shown at 3 times the speed. The camera travels with the boat; the buoys and foam are fixed in place, so you can see the boat moving. Nothing is drawn on the video.*

This is a learning project, built to understand ROS 2, the ArduPilot autopilot and the Gazebo simulator by making them do something hard. **Everything here is simulation.** Nothing has flown on a real drone.

## How the landing works

The landing pad carries a printed square pattern, one metre across, that a camera can recognise and measure its distance from.

1. **Find the pad.** The drone's camera looks straight down. A program finds the pattern in each image and works out where the pad is relative to the drone, to within a few centimetres.
2. **Follow it.** The autopilot only keeps the drone level and holds its height. Another program steers by tilting the drone, the way a pilot would with the sticks, to stay over the pad as the boat moves at 2 m/s (a brisk walk).
3. **Watch the deck.** In a sea the deck goes up and down by more than a metre in total, about every seven seconds. The drone comes down to 2 m above it and watches for half a minute, which is enough to predict the deck's height a few seconds ahead.
4. **Choose the moment.** The drone needs about three seconds to stop a descent, so it cannot follow the deck up and down. It waits just above the highest point the deck reaches and starts its final descent only when it expects to meet the deck going down or nearly still.
5. **Touch down.** On contact it cuts the motors, and the boat carries it on.

## Results

Each landing is checked against the simulator's exact positions. "Typical" is the median: half of the landings were closer to the centre of the pad than this. The pad is 1.25 m across.

| Where the pad is | Landings | Landed on the pad | Typical distance from the centre | Worst |
|---|---|---|---|---|
| On the ground, still | 30 | 30 | 1.2 cm | 2.5 cm |
| Moving back and forth at 0.5 m/s | 30 | 30 | 1.7 cm | 12.8 cm |
| Moving in a circle at 0.5 m/s | 30 | 30 | 4.1 cm | 5.9 cm |
| On the boat at 2 m/s, flat sea | 30 | 30 | 1.2 cm | 2.7 cm |
| On the boat, deck moving in a regular sea | 15 | 15 | 3.1 cm | 4.4 cm |
| On the boat, deck moving in an irregular sea | 15 | 15 | 1.5 cm | 5.7 cm |
| The same, with a poor camera: noisy, blurred, 1 frame in 10 lost, every frame 0.15 s late | 15 | 15 | 4.2 cm | 9.0 cm |
| The same sea, good camera, with the cabin's shadow moving across the pattern | 15 | 15 | 2.9 cm | 5.9 cm |
| The same sea, with motor vibration, fixed errors and noise on the autopilot's sensors | 14 | 14 | 3.4 cm | 5.7 cm |
| The same sea, in a 7 m/s wind with gusts | 15 | 15 | 9.8 cm | 31.6 cm |
| Poor camera, shadow and noisy sensors together, in a 4 m/s wind | 15 | 15 | 6.5 cm | 15.4 cm |
| The same with the 7 m/s wind | 2 | 0 | | |

All of these are without GPS. The first row uses a simulated ground-speed sensor in place of GPS; the others steer by the camera alone.

**Does choosing the moment help?** On a still deck the drone touches down at 0.5 m/s. A deck that is coming up makes the landing harder. The same 15 landings were flown with and without choosing the moment:

| Sea | Landings harder than 0.6 m/s when the moment is chosen | When it is not |
|---|---|---|
| Regular | 0 of 15 | 7 of 15 |
| Irregular | 1 of 15 | 6 of 15 |

## What this does not show

- **It is a simulation, and its hard conditions are simple ones.** By default the camera is clean, the sensors nearly perfect and the air still. Each can be made worse: a poor camera, a shadow across the pattern, noisy sensors, wind (the lower rows of the table). One at a time, every landing stayed on the pad, and wind cost the most accuracy. All together in a light wind, 11 of 13 landed at first; after one change to what the drone does when it loses sight of the pad just above the deck, 15 of 15 did, which is the row in the table. All together in the strong wind, neither of two flights landed. The wind is a plain one over open sea, without the disturbed air behind a ship's superstructure, which is the hard part on a real ship.
- **The rows were flown at different stages of the code.** The irregular-sea row was flown twice more with the code as it is now, the same 15 landings each time: 15 of 15 on the pad both times, 3.0 cm typical, 7.2 cm worst. That is 1.5 cm further out than the first time. A further run with the later changes switched off went back to 1.7 cm, so the difference is real and comes from the changes made to cope with a poor camera and with shadows: coping with hard conditions costs about a centimetre in easy ones. Reading through shadows looks like the larger part of it; the runs are too few to divide it further.
- **The sea is a prescribed motion, not water.** The deck is moved up and down and tilted by a formula. No real boat's motion has been used.
- **Few landings on the moving deck.** 15 per run, in one size of sea: the deck rises and falls by up to 0.6 m and rolls by up to 7°. In a rougher sea the deck falls faster than this drone descends, and the method does not work.
- **The take-off is from a boat at rest.** The boat gets under way once the drone is in the air.
- **No real hardware.** The project removes some known differences between simulation and reality. It cannot measure the ones that remain.

The full list is in [limitations](docs/limitations.md).

## Run it

You need Ubuntu 22.04 (WSL2 on Windows works) with ROS 2 Humble, Gazebo Harmonic and ArduPilot's simulator, set up by following ArduPilot's guides for [ROS 2](https://ardupilot.org/dev/docs/ros2-sitl.html) and [Gazebo](https://ardupilot.org/dev/docs/ros2-gazebo.html). Then:

```bash
cd ~/ardu_ws/src
git clone https://github.com/TeaTimeIroh/drone-ship-landing.git
cd ~/ardu_ws && colcon build --packages-select ship_landing && source install/setup.bash

# terminal 1: the boat in an irregular sea, GPS off
ros2 launch ship_landing pad_sim.launch.py world:=ship nav:=flow sea:=moderate_irregular

# terminal 2: take off from the boat, follow it and land on it
ros2 run ship_landing land_by_leaning --ros-args -p use_sim_time:=true \
    -p pad_x:=0.0 -p pad_y:=0.0 -p pad_z:=0.0 -p ship_speed:=2.0 -p deck_aware:=true -p time_touchdown:=true
```

Every other flight, the measurement runs, the tests and the VS Code tasks are in [building and running](docs/running.md).

## What is in the repository

```
README.md                  this page
docs/                      the working notes (below), the measured runs with their plots, the demo
ship_landing/              the ROS 2 package
├── ship_landing/          the programs. Each flight program is a thin ROS node around logic
│   │                      that runs and is tested without ROS:
│   ├── marker_detector    finds the pad in the camera image        (pad_detection, camera_faults)
│   ├── land_by_leaning    follows the pad or the boat and lands    (relative_tracking, lean_control,
│   │                                                                lean_landing, deck_prediction)
│   ├── pad_mover, deck_mover   move the pad, the boat and its deck (pad_motion, deck_motion)
│   ├── lean_trials        repeats landings and measures each one
│   └── demo_recorder      records the video at the top of this page
├── worlds/, models/       the simulated scenes: a pad on the ground, a moving pad, the boat
├── launch/                starts the simulator, the autopilot and the detector together
├── config/                autopilot settings: camera pointing down, GPS off
├── tools/                 measurement runs, analysis, plots, the demo cut
└── test/                  170 tests, most of them flying the landing in a small model
.vscode/tasks.json         the common commands as VS Code tasks
```

The full file-by-file list is in [repository layout](docs/layout.md).

## More detail

The project was built in small steps, each one measured before the next. The notes from that are kept in full:

- [How it works](docs/how-it-works.md): each program and the reasons for its design
- [Results](docs/results.md): every measurement, including the runs that went wrong and why
- [Lessons learned](docs/lessons.md): mistakes worth not repeating
- [Limitations and history](docs/limitations.md): everything known to be missing, and the steps in order
- [Repository layout](docs/layout.md)

| Built with | Version |
|---|---|
| ROS 2 | Humble |
| Gazebo | Harmonic |
| ArduPilot (ArduCopter, simulated) | 4.8.0-dev |
| OpenCV | 5.0 |
| Ubuntu on WSL2, Windows 10 | 22.04 |

## Credits and AI assistance

This project stands on [ArduPilot](https://ardupilot.org) (ArduCopter SITL, the DDS interface and MAVProxy), [Gazebo](https://gazebosim.org) Harmonic, [ROS 2](https://docs.ros.org) Humble, the ArduPilot Gazebo integration packages [`ardupilot_gazebo`](https://github.com/ArduPilot/ardupilot_gazebo) and [`ardupilot_gz`](https://github.com/ArduPilot/ardupilot_gz), the Micro XRCE-DDS agent, and Mission Planner, and on [OpenCV](https://opencv.org) for marker detection. The Iris quadcopter model and the runway come from those ArduPilot packages. `worlds/landing_pad.sdf` is derived from `runway.sdf` in `ardupilot_gz`, which is licensed GPL-3.0.

The boat in the `ship` world uses the hull mesh and textures of ["Vessel E" by OpenRobotics](https://app.gazebosim.org/OpenRobotics/fuel/models/Vessel%20E) from Gazebo Fuel, licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The mesh and textures are unchanged; the model file around them is this project's (see `ship_landing/models/ship/ATTRIBUTION.md`).

This is a learning project: my first time working with ROS 2, ArduPilot and Gazebo. I used it to learn how the pieces fit together and how to test a flight system step by step, not to write or study every line myself. I can explain what each part does, why it is built that way and what the measurements show; I have not gone through the code line by line.

The project was built with Claude (Anthropic) as a coding assistant. Claude proposed the staged roadmap, wrote the nodes, the launch files, the pad models, the tests and the first drafts of this README and the notes, and diagnosed setup errors from the logs and screenshots I supplied, and analysed the landing trials. Several of its first diagnoses and designs were wrong and were corrected by checking against what the simulator actually did. I chose the project and its goals, installed and built the whole stack, ran every command and every flight in the simulator, and decided what to keep. The problems under [lessons learned](docs/lessons.md) were found by running each step and reading its output, and the fixes listed are the ones that worked on my machine.

## License

MIT, see [LICENSE](LICENSE), except the world files in `ship_landing/worlds/`, which are derived from a GPL-3.0 file as noted above. The hull mesh and textures in `ship_landing/models/ship/` are CC BY 4.0, as noted above.
