# Experiment protocol (v1)

## Research question
Does the ranking of Nav2 local controllers change with the global planner and with odometry quality,
and do the simulation results hold on a low-cost real robot (TurtleBot3 Burger)?

## Factors
| Factor | Levels |
| --- | --- |
| Global planner | NavFn, Smac 2D |
| Local controller | DWB, RPP, MPPI |
| Odometry | raw (wheel only) vs fused (EKF: wheel + IMU) |

SLAM is fixed: one map made with SLAM Toolbox before any runs.

## Fixed for every run
- Max forward speed 0.15 m/s (all controllers and the velocity smoother)
- Same map, same route (`src/tb3_benchmark/config/routes/maze_route.yaml`), same start pose
- Goal tolerances from the base params (xy 0.25 m, yaw 0.25 rad)
- Battery above 11.4 V on the real robot (check before each block of runs)
- Params frozen and tagged in git before the real runs (`git tag real-runs-v1`)

## Raw vs fused: important detail
In ROS 2 Jazzy the TurtleBot3 diff drive controller already uses the OpenCR IMU for heading
(`odometry.use_imu: true` in `turtlebot3_bringup/param/burger.yaml`). So:
- **raw** = set `use_imu: false` (heading from wheels only)
- **fused** = `use_imu: false`, `publish_tf: false`, and run the EKF (`ros2 launch tb3_benchmark ekf.launch.py`)

## Runs
- Simulation: 12 configs x 20 runs (each run = the full route)
- Real robot: 4 configs chosen from the sim results x 10 runs, every run recorded with `ros2 bag record -a -o data/bags/<config>_<run>`

## Metrics (logged per goal by `run_benchmark`)
success, time to goal, path length, minimum obstacle clearance, angular-velocity oscillations,
final position and heading error (AMCL pose vs goal).

## Known limitations (write these into the report)
- No external ground truth yet: final errors are measured against AMCL, not reality
- One environment only
- 10 real runs per config is a small sample: report mean +/- std and treat differences cautiously
