#!/usr/bin/env bash
# run_batch.sh - Runs many Gazebo experiments one after another, unattended (Session 16).
#
# For every repeat and scenario it: starts Gazebo, starts all estimators (with the fault
# scenario), starts the recorder, lets auto_driver drive the robot, then stops everything
# and moves on. One CSV per run in experiments/results/, logs in experiments/logs/.
#
# Usage (from the project folder, in a normal terminal - no other ROS terminals running):
#   bash scripts/run_batch.sh                      # defaults below
#   REPEATS=1 SCENARIOS="none" bash scripts/run_batch.sh      # one quick test run
#   PREFIX=session17 PROFILE=reverse_wall SCENARIOS="none" bash scripts/run_batch.sh
#       (Session 17: with another profile than weave, its name is added to the run name,
#        e.g. session17_clean_reverse_wall_r1)
#
# Already finished runs (CSV with > 1000 rows) are skipped, so after an interruption just
# start it again and it continues where it stopped.

PREFIX=${PREFIX:-session16}
PROFILE=${PROFILE:-weave}
REPEATS=${REPEATS:-3}
SCENARIOS=${SCENARIOS:-"none wheel_slip gyro_bias scan_dropout outliers"}
GZ_WAIT=${GZ_WAIT:-25}        # s to let Gazebo start
EST_WAIT=${EST_WAIT:-12}      # s to let the estimators start

ROOT=~/projects/robust-perception-state-estimation
RESULTS=$ROOT/experiments/results
LOGS=$ROOT/experiments/logs
mkdir -p "$RESULTS" "$LOGS"

source /opt/ros/jazzy/setup.bash
source "$ROOT/ros2_ws/install/setup.bash"
export TURTLEBOT3_MODEL=burger

start() {                      # start a command in its own process group, logging to $1
  # Background jobs of a script ignore Ctrl + C (SIGINT); the small python step switches
  # SIGINT back to normal first, so each program can be stopped exactly like Ctrl + C.
  local log=$1; shift
  setsid python3 -c 'import os, signal, sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.execvp(sys.argv[1], sys.argv[1:])' "$@" > "$log" 2>&1 &
}

stop_group() {                 # Ctrl + C a whole process group, then make sure it is gone
  local pgid=$1
  kill -INT -- "-$pgid" 2>/dev/null
  for _ in $(seq 20); do
    kill -0 -- "-$pgid" 2>/dev/null || return 0
    sleep 0.5
  done
  kill -KILL -- "-$pgid" 2>/dev/null
}

cleanup_leftovers() {          # anything Gazebo or ROS left behind from the run
  pkill -INT -f "gz sim" 2>/dev/null
  sleep 3
  pkill -KILL -f "gz sim" 2>/dev/null
  pkill -KILL -f "parameter_bridge" 2>/dev/null
  pkill -KILL -f "robot_state_publisher" 2>/dev/null
  pkill -KILL -f "rpse_ekf/lib" 2>/dev/null
  pkill -KILL -f "robot_localization" 2>/dev/null
  sleep 2
}

trap 'echo; echo "Batch stopped by user"; cleanup_leftovers; exit 1' INT TERM

total=$(( REPEATS * $(echo $SCENARIOS | wc -w) ))
n=0
start_all=$(date +%s)
for r in $(seq 1 "$REPEATS"); do
  for s in $SCENARIOS; do
    n=$((n + 1))
    label=$s; [ "$s" = "none" ] && label=clean
    [ "$PROFILE" != "weave" ] && label=${label}_${PROFILE}
    name=${PREFIX}_${label}_r${r}
    csv=$RESULTS/$name.csv
    if [ -f "$csv" ] && [ "$(wc -l < "$csv")" -gt 1000 ]; then
      echo "[$n/$total] $name: already done, skipping"
      continue
    fi
    echo "[$n/$total] $name: starting ($(date +%H:%M:%S))"
    cleanup_leftovers

    start "$LOGS/${name}_gazebo.log" ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
    gz=$!
    sleep "$GZ_WAIT"
    start "$LOGS/${name}_estimators.log" ros2 launch rpse_ekf estimators.launch.py scenario:=$s seed:=$r
    est=$!
    sleep "$EST_WAIT"
    start "$LOGS/${name}_recorder.log" ros2 run rpse_ekf gt_recorder --ros-args -p use_sim_time:=true -p run_name:=$name
    rec=$!
    sleep 3

    # Drive (blocks until the drive is finished; at most 6 minutes of real time)
    timeout 360 ros2 run rpse_ekf auto_driver --ros-args -p use_sim_time:=true -p profile:=$PROFILE \
      > "$LOGS/${name}_driver.log" 2>&1
    sleep 2

    stop_group $rec            # recorder first, so the CSV is saved
    stop_group $est
    stop_group $gz
    cleanup_leftovers
    rows=0; [ -f "$csv" ] && rows=$(( $(wc -l < "$csv") - 1 ))
    echo "[$n/$total] $name: done, $rows rows ($(date +%H:%M:%S))"
    if [ "$rows" -lt 1000 ]; then
      echo "    WARNING: few rows - check $LOGS/${name}_*.log"
    fi
  done
done
echo "Batch finished: $total runs in $(( ($(date +%s) - start_all) / 60 )) min"
