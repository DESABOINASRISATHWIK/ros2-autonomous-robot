#!/usr/bin/env bash
# Run the full mission N times (fresh simulation each time) and aggregate.
#   bash run_trials.sh 5 known           # 5 runs with known object pose
#   bash run_trials.sh 5 perception
# Each run: launch headless, wait for /mission/state SUCCESS|FAILED (or timeout), kill.
set -u
N=${1:-3}; SRC=${2:-known}; TIMEOUT=${3:-900}
for i in $(seq 1 "$N"); do
  echo "=== run $i/$N (object_source=$SRC)"
  ros2 launch mobile_manipulator_bringup mobile_manipulator.launch.py gui:=false rviz:=false \
       object_source:="$SRC" > "/tmp/mm_run_$i.log" 2>&1 &
  PID=$!
  START=$(date +%s)
  while true; do
    S=$(timeout 3 ros2 topic echo /mission/state --once --qos-durability transient_local 2>/dev/null | sed -n 's/^data: //p')
    case "$S" in SUCCESS|FAILED) echo "    -> $S"; break;; esac
    [ $(( $(date +%s) - START )) -gt "$TIMEOUT" ] && { echo "    -> TIMEOUT"; break; }
    sleep 5
  done
  kill -INT $PID; sleep 8; kill -9 $PID 2>/dev/null; pkill -f "gz sim" 2>/dev/null; sleep 3
done
ros2 run mobile_manipulator_bringup evaluate
