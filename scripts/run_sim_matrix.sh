#!/usr/bin/env bash
# Run the full planner x controller grid in Gazebo, unattended.
# Usage: ./scripts/run_sim_matrix.sh [runs_per_config] [odometry]
#   odometry: raw (default) or fused. "fused" also needs the EKF set up in sim, see docs/setup.md.
set -euo pipefail

RUNS=${1:-20}
ODOM=${2:-raw}
PLANNERS=(navfn smac2d)
CONTROLLERS=(dwb rpp mppi)
PARAM_DIR=$(mktemp -d)
export TURTLEBOT3_MODEL=burger

source /opt/ros/jazzy/setup.bash
source install/setup.bash

for planner in "${PLANNERS[@]}"; do
  for controller in "${CONTROLLERS[@]}"; do
    params="$PARAM_DIR/nav2_${planner}_${controller}.yaml"
    ros2 run tb3_benchmark make_params --planner "$planner" --controller "$controller" --out "$params"

    echo "=== $planner + $controller + $ODOM: starting simulation ==="
    setsid ros2 launch nav2_bringup tb3_simulation_launch.py \
      headless:=True use_sim_time:=True params_file:="$params" > "/tmp/sim_${planner}_${controller}.log" 2>&1 &
    SIM_PGID=$!
    if [[ "$ODOM" == "fused" ]]; then
      setsid ros2 launch tb3_benchmark ekf.launch.py use_sim_time:=true > /tmp/ekf.log 2>&1 &
      EKF_PGID=$!
    fi
    sleep 20  # let Gazebo + Nav2 come up

    ros2 run tb3_benchmark run_benchmark --planner "$planner" --controller "$controller" \
      --odometry "$ODOM" --env sim --runs "$RUNS" --ros-args -p use_sim_time:=true || true

    kill -INT -- -"$SIM_PGID" 2>/dev/null || true
    [[ "$ODOM" == "fused" ]] && kill -INT -- -"$EKF_PGID" 2>/dev/null || true
    sleep 10
    pkill -f "gz sim" 2>/dev/null || true
  done
done
echo "All configs done. Results in data/results/"
