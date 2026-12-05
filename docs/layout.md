# Repository layout

*Part of the project's working notes, written step by step as it was built. The short overview is the [README](../README.md). Other notes: [how it works](how-it-works.md), [results](results.md), [lessons learned](lessons.md), [building and running](running.md), [limitations and history](limitations.md), [repository layout](layout.md).*

Where these notes say "Numbers" they mean [results](results.md); "Lessons learned" is [lessons](lessons.md), "Build and run" is [running](running.md) and "Known limitations" is [limitations](limitations.md). Step numbers such as 5d or 6c are listed in the history table in [limitations](limitations.md).

The name `ship_landing` appears twice on purpose. The outer folder is the ROS 2 package, and a ROS 2 Python package keeps its code in an inner folder of the same name. That is the layout `colcon` expects, so it stays.

```
drone-ship-landing/
├── README.md
├── LICENSE
├── env.sh                            shell setup: ROS, workspace, Gazebo paths
├── .vscode/tasks.json                VS Code tasks for the common commands
├── docs/                             these notes, and the measured runs they report
│   ├── *.md                          how it works, results, lessons, running, limitations, layout
│   ├── demo.gif                      the flight at the top of the README
│   ├── static_pad/                   landings on the static pad (steps 3 and 5)
│   ├── moving_pad_velocity/          landings on the moving pad by velocity commands (steps 4 and 5c)
│   ├── moving_pad_leaning/           landings on the moving pad by leaning (step 5d)
│   ├── boat/                         landings on the boat (step 6)
│   └── checks/                       single check flights: tilt, navigation response, sticks, tracker, hold
└── ship_landing/                     ROS 2 Python package
    ├── package.xml
    ├── setup.py
    ├── launch/landing_pad.launch.py  simulator, autopilot and bridge in either world
    ├── launch/pad_sim.launch.py      the above plus the detector, and the pad motion if it moves
    ├── worlds/landing_pad.sdf        runway world with the static landing pad
    ├── worlds/moving_pad.sdf         runway world with the moving landing pad
    ├── worlds/ship.sdf               open water with the boat that carries the pad
    ├── worlds/ship_demo.sdf          the same with buoys and foam on the sea, for the demo video
    ├── worlds/ship_sun_*.sdf         the same with the sun moved, for shadows on the pad (tools/make_sun_worlds.py)
    ├── models/aruco_pad/             the static pad model and its marker texture
    ├── models/moving_pad/            the pad on two sliding joints
    ├── models/ship/                  the boat with the pad on its aft deck (hull mesh: "Vessel E", CC BY 4.0)
    ├── config/camera_down.parm       autopilot parameters: camera straight down
    ├── config/optical_flow.parm      autopilot parameters: GPS off, optical flow on
    ├── config/sensors_*.parm         autopilot parameters: sensors that are not ideal, mild and harsh
    ├── config/ship.parm              autopilot parameters for the ship world: SITL's own ground made flat
    ├── tools/make_marker.py          regenerates the marker texture
    ├── tools/run_trials.sh           batches of landings with simulator restarts
    ├── tools/run_moving_trials.sh    the same on the moving pad
    ├── tools/analyze_moving_trials.py  summary and plot for the moving pad trials
    ├── tools/stop_sim.sh             stops the simulator and everything started with it
    ├── tools/analyze_tilt.py         summary and plot from a tilt check recording
    ├── tools/analyze_response.py     summary from a response check recording
    ├── tools/analyze_trials.py       summary and touchdown plot from trial CSVs
    ├── test/test_pad_detection.py    tests for the detection code
    ├── test/test_landing_control.py  closed-loop tests for the landing logic
    ├── test/test_ground_truth.py     tests for reading Gazebo's pose output
    ├── test/test_trial_stats.py      tests for the trial statistics
    ├── test/test_pad_motion.py       tests for the moving pad's path
    ├── test/test_levelling.py        tests for the tilt correction and its analysis
    ├── test/test_pad_tracking.py     tests for following and landing on the moving pad
    ├── test/moving_pad_sim.py        the closed-loop model those tests fly in
    ├── test/test_moving_trial_stats.py  tests for the moving pad trial statistics
    ├── test/test_relative_tracking.py   tests for the camera-only tracker
    ├── test/test_lean_control.py     tests for the lean controller
    ├── test/test_lean_landing.py     tests for the landing by leaning
    ├── test/lean_hold_sim.py         the closed-loop model those three fly in
    └── ship_landing/
        ├── flight_base.py            shared: connect, arm, take off, land, timeouts
        ├── takeoff_demo.py           takeoff, cruise and landing node
        ├── land_on_pad.py            takeoff and marker-guided landing node
        ├── landing_trials.py         repeated landings with ground-truth logging
        ├── ground_truth.py           true model position from Gazebo
        ├── trial_stats.py            statistics over trial results, no ROS
        ├── landing_control.py        landing decisions, no ROS
        ├── levelling.py              tilt correction of the camera's view, no ROS
        ├── tilt_check.py             flight that records data to check the tilt correction
        ├── tilt_analysis.py          analysis of that recording, no ROS
        ├── nav_check.py              flight comparing the autopilot's position with Gazebo's
        ├── response_check.py         flight recording the response to velocity commands
        ├── response_analysis.py      analysis of that recording, no ROS
        ├── marker_detector.py        camera image to marker position, ROS node
        ├── pad_detection.py          marker detection and pose estimate, no ROS
        ├── camera_faults.py          noise, blur, lost and late frames for a less than perfect camera
        ├── land_on_moving_pad.py     takeoff and landing on the moving pad, ROS node
        ├── pad_tracking.py           pad estimate and moving-pad landing decisions, no ROS
        ├── moving_pad_trials.py      repeated moving-pad landings with ground-truth logging
        ├── moving_trial_stats.py     statistics for those trials, no ROS
        ├── stick_base.py             shared: stick positions over DDS, and the check that they are in force
        ├── stick_check.py            flight that pushes each stick and calibrates the stick map
        ├── stick_analysis.py         analysis of that recording, no ROS
        ├── relative_tracking.py      pad position and velocity relative to the drone, camera only, no ROS
        ├── relative_check.py         records that tracker against the truth
        ├── relative_analysis.py      analysis of that recording, no ROS
        ├── lean_control.py           lean angles and stick positions to stay over the pad, no ROS
        ├── hold_over_pad.py          holds over the pad by leaning, ROS node
        ├── hold_analysis.py          analysis of a hold flight, no ROS
        ├── lean_landing.py           the way down by throttle stick, no ROS
        ├── land_by_leaning.py        landing by leaning, ROS node
        ├── lean_trials.py            repeated landings by leaning with ground-truth logging
        ├── pad_mover.py              drives the moving pad, ROS node
        ├── deck_motion.py            heave, roll and pitch of the boat's deck, no ROS
        ├── deck_mover.py             drives them, ROS node
        ├── wind.py, wind_node.py     wind with gusts, and the node that pushes the drone with it
        ├── demo_video.py             the demo video's frame timing and cut
        ├── demo_recorder.py          records it from the camera on the boat, ROS node
        ├── deck_prediction.py        the pad's height a second or two ahead, no ROS
        ├── pad_motion.py             path of the moving pad, no ROS
        └── ap_names.py               finds the autopilot's topic prefix
```
