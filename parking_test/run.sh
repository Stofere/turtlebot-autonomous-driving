#!/bin/bash
# Usage: run.sh <xy tolerance in meters> <yaw tolerance in radians> [seed]
# Starts Nav2 with config/nav2.yaml and these two tolerances, then drives the course once.
# Each seed gives the simulated robot slightly different wheels.
set -eo pipefail
xy=${1:?give the xy tolerance, for example 0.08}
yaw=${2:?give the yaw tolerance, for example 0.15}
seed=${3:-1}

source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1
here=$(dirname "$(readlink -f "$0")")
work=$(mktemp -d)
trap 'kill $(jobs -p) 2>/dev/null; wait 2>/dev/null; rm -rf "$work"' EXIT

# The robot's launch file turns simulated time off, so do the same.
sed -E "s/^( *xy_goal_tolerance:).*/\1 $xy/; s/^( *yaw_goal_tolerance:).*/\1 $yaw/; s/(use_sim_time:).*/\1 false/" \
  /repo/config/nav2.yaml > "$work/nav2.yaml"
sed -E 's/(use_sim_time:).*/\1 false/' "$here/localization.yaml" > "$work/localization.yaml"

start() { # start <package> <program> [options]
  local program=$2
  "/opt/ros/humble/lib/$1/$program" --ros-args "${@:3}" > "$work/$program.log" 2>&1 &
}
manage() { # manage <name> <nodes>: switches the nodes on in order
  start nav2_lifecycle_manager lifecycle_manager -r "__node:=$1" -p autostart:=true -p "node_names:=$2"
}

localization=(--params-file "$work/localization.yaml")
nav2=(--params-file "$work/nav2.yaml")
scan=(-r /local_costmap/scan:=/scan -r /global_costmap/scan:=/scan)
python3 "$here/robot.py" "$here/arena.yaml" "$work/track.csv" "$seed" &
start nav2_map_server map_server "${localization[@]}" -p "yaml_filename:=$here/arena.yaml"
start nav2_amcl amcl "${localization[@]}"
start nav2_controller controller_server "${nav2[@]}" "${scan[@]}" -r cmd_vel:=cmd_vel_nav
start nav2_smoother smoother_server "${nav2[@]}"
start nav2_planner planner_server "${nav2[@]}" "${scan[@]}"
start nav2_behaviors behavior_server "${nav2[@]}"
start nav2_bt_navigator bt_navigator "${nav2[@]}"
start nav2_velocity_smoother velocity_smoother "${nav2[@]}" -r cmd_vel:=cmd_vel_nav -r cmd_vel_smoothed:=cmd_vel
manage lifecycle_manager_localization "['map_server','amcl']"
manage lifecycle_manager_navigation \
  "['controller_server','smoother_server','planner_server','behavior_server','bt_navigator','velocity_smoother']"

echo "Tolerance: $xy m and $yaw rad"
python3 "$here/drive.py" /repo/config/coordinates.csv "$work/track.csv" 2> "$work/drive.log" \
  || { tail -n 20 "$work/drive.log"; exit 1; }
