#!/bin/bash
# usage: ~/run_tests.sh "task2 1.0" "task2b 1.0 0.06 0.15" ...     fields: world speed [start_y start_yaw]
# Each run stops by itself and is retried up to 3 times if Gazebo fails to start.
source /opt/ros/lyrical/setup.bash
source ~/ahmed_ws/install/setup.bash
mkdir -p ~/ahmed_ws/results
cleanup() {
  pkill -9 -f "gz sim" 2>/dev/null; pkill -9 -f ruby 2>/dev/null
  pkill -9 -f parameter_bridge 2>/dev/null; pkill -9 -f ros_gz_sim 2>/dev/null
  for _w in $(seq 1 30); do pgrep -f "gz sim" > /dev/null || break; sleep 1; done
  sleep 6
}
stamp=$(date +%m%d_%H%M); run_no=0; logs=()
for cfg in "$@"; do
  read -r task speed sy syaw <<< "$cfg"
  sy=${sy:-0.0}; syaw=${syaw:-0.0}
  run_no=$((run_no + 1))
  log=~/ahmed_ws/results/${stamp}_run${run_no}_${task}_${speed}_${sy}_${syaw}.log
  for attempt in 1 2 3; do
    echo ">>> $task at $speed m/s, start offset $sy m, rotation $syaw rad (attempt $attempt) ..."
    cleanup
    timeout -s INT 170 ros2 launch ahmed_sim sim.launch.py world:=$task speed:=$speed start_y:=$sy start_yaw:=$syaw > "$log" 2>&1
    grep -q FINISHED "$log" && break
    echo "!!! no FINISHED, retrying"
  done
  logs+=("$log")
done
cleanup
echo; echo "=========== SUMMARY ==========="
for f in "${logs[@]}"; do
  echo "--- $(basename "$f")"
  grep -E "OBSTACLE|FINISHED|RESULT|COLLISION" "$f" | sed -E 's/^\[[a-z_]+(-[0-9]+)?\] \[INFO\] \[[0-9.]+\] \[[a-z_]+\]: //'
done
