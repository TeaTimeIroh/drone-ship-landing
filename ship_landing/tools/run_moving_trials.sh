#!/usr/bin/env bash
# Measure landing accuracy on the moving pad: several batches of landings, restarting
# the simulator between batches so the batches are independent of each other.
#
#   bash ship_landing/tools/run_moving_trials.sh                 3 batches of 10 landings, line at 0.5 m/s
#   bash ship_landing/tools/run_moving_trials.sh 1 3             1 batch of 3
#   PATTERN=circle bash ship_landing/tools/run_moving_trials.sh  the pad on its circle
#   PAD_SPEED=1.0 bash ship_landing/tools/run_moving_trials.sh   a faster pad
#   GUI=false bash ship_landing/tools/run_moving_trials.sh       without the Gazebo window (lighter)
#   NAV=flow bash ship_landing/tools/run_moving_trials.sh        GPS off, optical flow instead
#   LANDER=lean NAV=flow bash ship_landing/tools/run_moving_trials.sh   land by leaning, camera only (step 5d)
#   WORLD=ship SHIP_SPEED=2.0 bash ship_landing/tools/run_moving_trials.sh   land on the boat (step 6); always
#                                                                by leaning and on optical flow
#   WORLD=ship SEA=moderate bash ship_landing/tools/run_moving_trials.sh 3 5   the same in a sea, with the
#                                                                touchdown timed; TIMED=false to compare
#
# Results go to results/moving_<date_time>/: one CSV per batch, the simulator logs,
# summary.md and touchdowns.png. Stop with Ctrl+C; finished trials are kept.
#
#   OUT=results/moving_<date_time> FIRST=2 bash ship_landing/tools/run_moving_trials.sh 3 5
#                                              carry on an earlier run from its second batch
# A batch ends early if a trial does not finish with the drone standing on the pad.

BATCHES="${1:-3}"
TRIALS="${2:-10}"
PATTERN="${PATTERN:-line}"
PAD_SPEED="${PAD_SPEED:-0.5}"
GUI="${GUI:-true}"
NAV="${NAV:-gps}"
LANDER="${LANDER:-velocity}"      # velocity: GUIDED velocity commands; lean: ALT_HOLD sticks, camera only
WORLD="${WORLD:-moving_pad}"      # moving_pad, or ship: the boat with the pad on its deck
SHIP_SPEED="${SHIP_SPEED:-2.0}"
SEA="${SEA:-calm}"                # ship world: calm, slight, moderate or rough; add _irregular for a sea that does
                                  # not repeat (moderate_irregular). Each batch then gets a different sea.
CAMERA="${CAMERA:-clean}"        # the drone's camera: clean (the simulator's own), mild or harsh
WIND="${WIND:-none}"              # ship world: none, light (4 m/s) or strong (7 m/s), with gusts; WIND_FROM is the
WIND_FROM="${WIND_FROM:-60}"      # compass bearing it comes from (the boat heads east, 90)
SENSORS="${SENSORS:-clean}"       # the autopilot's own sensors: clean (the simulator's usual), mild or harsh
SUN="${SUN:-astern}"              # ship world: astern (no shadow on the pad), ahead (the boat's shadows on
                                  # it) or high (the drone's own shadow on it)
SHADOW_FIX="${SHADOW_FIX:-true}"  # false: the detector does not look through shadows, as before step 7b
FRAMES="${FRAMES:-false}"         # true: keep one camera image every 2 s in the results folder
MAX_LEAN="${MAX_LEAN:-10.0}"      # degrees, the most the hold controller leans the drone
MAX_PAD_ACCEL="${MAX_PAD_ACCEL:-1.0}"   # m/s^2, the largest pad acceleration the tracker believes; wind on the
                                  # drone shows up as this, and a strong wind needs more than 1
# ROS takes 15 for a whole number and refuses it where it expects 15.0, so write both as decimals.
MAX_LEAN=$(python3 -c "print(float('$MAX_LEAN'))")
MAX_PAD_ACCEL=$(python3 -c "print(float('$MAX_PAD_ACCEL'))")
SPREAD_GAPS="${SPREAD_GAPS:-true}"   # false: the tracker does not treat gaps between sightings specially, as before step 7e
RECORD_SENSORS="${RECORD_SENSORS:-true}"   # false: do not run the recorder of the inertial readings alongside
CARRY="${CARRY:-true}"            # false: use late camera frames as if they were fresh, as before step 7a
TIMED="${TIMED:-true}"            # in a sea: choose the moment of touchdown (true) or commit as soon as centred
DECK_AWARE=false; [ "$SEA" != "calm" ] && DECK_AWARE=true
if [ "$WORLD" = "ship" ]; then
    LANDER=lean; NAV=flow; PATTERN=straight; PAD_SPEED="$SHIP_SPEED"
fi

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$REPO/env.sh"
FIRST="${FIRST:-1}"               # the first batch to run; with OUT set to an earlier results folder this
                                  # carries on a run that was cut short, keeping its finished batches
OUT="${OUT:-$REPO/results/moving_$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$OUT"

stop_simulator() {
    bash "$REPO/ship_landing/tools/stop_sim.sh" > /dev/null
}

# Gazebo has been seen to stop in the middle of a flight (its last line in the log was
# "Interrupted system call"): the autopilot then repeats "No JSON sensor message received"
# for ever and the trials node waits for ever. Watch the simulator's log, and when its
# last lines are nearly all that message, end the batch so the next one can start.
watch_simulator() {
    local log="$1"
    while sleep 20; do
        if [ "$(tail -n 40 "$log" 2>/dev/null | grep -c 'No JSON sensor message received')" -ge 30 ]; then
            echo "=== The simulator stopped answering the autopilot; ending this batch ==="
            echo "simulator stopped answering during batch $batch" >> "$OUT/stalls.txt"
            pkill -INT -f 'lean_trials|moving_pad_trials'
            return
        fi
    done
}
trap 'echo; echo "Interrupted, stopping the simulator"; stop_simulator; exit 130' INT TERM

echo "Results folder: $OUT"
echo "Pad: $PATTERN at $PAD_SPEED m/s, navigation: $NAV, landing by: $LANDER"
[ -f "$OUT/run_info.txt" ] || echo "world=$WORLD pattern=$PATTERN pad_speed=$PAD_SPEED nav=$NAV lander=$LANDER sea=$SEA timed=$TIMED camera=$CAMERA carry_late=$CARRY sun=$SUN through_shadow=$SHADOW_FIX sensors=$SENSORS wind=$WIND wind_from=$WIND_FROM max_lean=$MAX_LEAN max_pad_accel=$MAX_PAD_ACCEL spread_gaps=$SPREAD_GAPS record_sensors=$RECORD_SENSORS" > "$OUT/run_info.txt"
stop_simulator      # make sure nothing is left over from an earlier session

for batch in $(seq "$FIRST" "$BATCHES"); do
    # An empty value (frames_dir:=) is not a launch argument ros2 accepts, so pass it only when set.
    FRAMES_ARG=(); [ "$FRAMES" = "true" ] && FRAMES_ARG=(frames_dir:="$OUT/frames_$batch")
    echo
    echo "=== Batch $batch of $BATCHES: starting the simulator ==="
    (cd "$ARDU_WS" && exec ros2 launch ship_landing pad_sim.launch.py world:="$WORLD" \
        pattern:="$PATTERN" pad_speed:="$PAD_SPEED" gui:="$GUI" nav:="$NAV" sea:="$SEA" sea_seed:="$batch" camera:="$CAMERA" \
        sun:="$SUN" through_shadow:="$SHADOW_FIX" sensors:="$SENSORS" \
        wind:="$WIND" wind_from:="$WIND_FROM" wind_seed:="$batch" "${FRAMES_ARG[@]}") > "$OUT/sim_$batch.log" 2>&1 &

    watch_simulator "$OUT/sim_$batch.log" &
    WATCH=$!

    # Record how noisy the autopilot's inertial readings are, as evidence of what SENSORS did.
    SENSOR_CHECK=""
    if [ "$RECORD_SENSORS" = "true" ]; then
        python3 "$REPO/ship_landing/tools/sensor_check.py" > "$OUT/sensors_$batch.txt" 2>/dev/null &
        SENSOR_CHECK=$!
    fi

    # The trials node waits for the autopilot itself, so it can start straight away.
    if [ "$WORLD" = "ship" ]; then
        ros2 run ship_landing lean_trials --ros-args -p use_sim_time:=true \
            -p trials:="$TRIALS" -p seed:="$batch" -p batch:="batch$batch" \
            -p pattern:=straight -p ship_speed:="$SHIP_SPEED" -p pad_x:=0.0 -p pad_y:=0.0 -p pad_z:=0.0 \
            -p sea:="$SEA" -p deck_aware:="$DECK_AWARE" -p time_touchdown:="$TIMED" -p carry_late:="$CARRY" -p max_lean:="$MAX_LEAN" -p max_pad_accel:="$MAX_PAD_ACCEL" -p spread_gaps:="$SPREAD_GAPS" \
            -p results:="$OUT/batch_$batch.csv" -p output:="$OUT" -p csv_name:="flight_$batch.csv"
    elif [ "$LANDER" = "lean" ]; then
        ros2 run ship_landing lean_trials --ros-args -p use_sim_time:=true \
            -p trials:="$TRIALS" -p seed:="$batch" -p batch:="batch$batch" \
            -p pattern:="$PATTERN" -p pad_speed:="$PAD_SPEED" -p results:="$OUT/batch_$batch.csv" \
            -p output:="$OUT" -p csv_name:="flight_$batch.csv"
    else
        ros2 run ship_landing moving_pad_trials --ros-args -p use_sim_time:=true \
            -p trials:="$TRIALS" -p seed:="$batch" -p batch:="batch$batch" \
            -p pattern:="$PATTERN" -p pad_speed:="$PAD_SPEED" -p output:="$OUT/batch_$batch.csv"
    fi
    echo "=== Batch $batch finished with exit code $? ==="
    [ -n "$SENSOR_CHECK" ] && { kill -INT "$SENSOR_CHECK" 2>/dev/null; wait "$SENSOR_CHECK" 2>/dev/null; }
    kill "$WATCH" 2>/dev/null; wait "$WATCH" 2>/dev/null
    stop_simulator
done

echo
python3 "$REPO/ship_landing/tools/analyze_moving_trials.py" "$OUT"/batch_*.csv --out "$OUT"
