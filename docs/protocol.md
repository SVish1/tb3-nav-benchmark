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
- Goal tolerances xy 0.25 m, yaw 0.25 rad (same in sim and real)
- Battery above 11.4 V on the real robot (check before each block of runs)
- Params frozen and tagged in git before the real runs (`git tag real-runs-v1`)

## Changes from the default TurtleBot3 Nav2 params
All configs get the same changes (`apply_common_overrides()` in `make_params.py`):
- collision monitor scan timeout 0.2 s -> 1.0 s (scans arrive ~0.2 s late on my laptop)
- no voxel layer in the costmaps (2D LiDAR only)
- inflation radius 0.5 m -> 0.25 m (1 m wide corridors)
- AMCL: update_min_a 0.1, max_beams 120 (less drift after turns)
- goal tolerance kept at 0.25 m / 0.25 rad (TurtleBot default). 0.10 and 0.15 m were tried: MPPI crept
  around every goal for 40-90 s, and the real robot localizes worse than sim

DWB only: wrapped in Nav2's RotationShimController (turns on the spot when the path is >45 deg off,
then hands over to DWB; plain DWB kept stalling at the 90 deg turns). So results are "DWB + rotation shim".
MPPI only: model_dt 0.05 -> 0.1 (Jazzy MPPI refuses to start if model_dt is shorter than the 10 Hz controller
period), time_steps 56 -> 28 (same 2.8 s look-ahead), batch_size 2000 -> 1000 (laptop).
DWB also: vx_samples 8, vtheta_samples 16, sim_time 1.0 s (default 20 x 40 samples was too slow
for my laptop, ~7 Hz instead of 10 Hz) and trans_stopped_velocity 0.05 (must be below the 0.15 m/s cap).
Also forward_prune_distance 2.0 -> 0.8 m: with 2.0 the local plan wrapped around into the corridor above
(only 1 m away through the wall) and DWB turned the robot towards the wall.

Simulation only: the maze map has a 1.5 m free border, because NavFn's max path length depends on map size.
The simulated Burger uses a copy of the ROBOTIS model with a low-friction caster ball (models/turtlebot3_burger);
with the original, the caster dragged when turning and the wheel odometry drifted.
The gaps between corridors were widened from 0.75 m to ~1 m (DWB could not make the 90 deg turns).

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
final position and heading error (map -> base_footprint TF when the robot stops vs goal), and in sim
also the true error from Gazebo's pose.

## Known limitations (write these into the report)
- Real robot: no external ground truth yet, final errors are measured against AMCL, not reality
  (in sim the true error comes from Gazebo)
- One environment only
- 10 real runs per config is a small sample: report mean +/- std and treat differences cautiously
