# TurtleBot3 Nav2 Benchmark

**Does the ranking of Nav2 local controllers change with the global planner and with odometry quality, and do simulation results hold on a low-cost real robot?**

A reproducible benchmark on a TurtleBot3 Burger with ROS 2 Jazzy:

| Factor | Levels |
| --- | --- |
| Global planner | NavFn, Smac 2D |
| Local controller | DWB, Regulated Pure Pursuit, MPPI |
| Odometry | raw wheel vs EKF-fused (wheel + IMU) |

12 configurations x 20 runs in Gazebo, plus 4 configurations x 10 runs on the real robot. Full design: [docs/protocol.md](docs/protocol.md).

## Repo layout
```
src/tb3_benchmark/            ROS 2 package
  config/base/                TurtleBot3 Burger Nav2 params (from ROBOTIS, unchanged)
  config/planners/            navfn.yaml, smac2d.yaml
  config/controllers/         dwb.yaml, rpp.yaml, mppi.yaml (all capped at 0.15 m/s)
  config/routes/              benchmark route (start pose + goals)
  config/ekf.yaml             robot_localization EKF for the fused condition
  tb3_benchmark/make_params.py   builds one Nav2 params file per planner x controller
  tb3_benchmark/run_benchmark.py drives the route N times and logs metrics to CSV
  launch/ekf.launch.py
scripts/run_sim_matrix.sh     runs the full grid in Gazebo, unattended
analysis/analyze.py           summary table + plots from all CSVs
data/results/                 CSV results (committed); rosbags stay out of git
esp32/                        ESP32 sensor firmware (ToF distance, OLED, IMU)
docs/                         setup guide and experiment protocol
```

## Quick start (simulation)
```bash
colcon build --symlink-install && source install/setup.bash

# one config by hand
ros2 run tb3_benchmark make_params --planner smac2d --controller mppi --out /tmp/nav2.yaml
ros2 launch nav2_bringup tb3_simulation_launch.py use_sim_time:=True params_file:=/tmp/nav2.yaml
ros2 run tb3_benchmark run_benchmark --planner smac2d --controller mppi --odometry raw \
    --env sim --runs 3 --ros-args -p use_sim_time:=true

# the whole grid (leave it running overnight)
./scripts/run_sim_matrix.sh 20 raw

# results
python3 analysis/analyze.py data/results
```
Set up the laptop and robot first: [docs/setup.md](docs/setup.md).

## Real robot
1. Bring up the robot and Nav2 with the saved maze map and the generated params file.
2. Run with `--env real --pause`: the script waits for Enter so you can put the robot back at the start pose.
3. Record every run: `ros2 bag record -a -o data/bags/<config>_<run>`.

## Before the first real run
- [ ] Replace the placeholder goals in `config/routes/maze_route.yaml` with poses measured in your maze map
- [ ] Check topic names on your robot (`/odom`, `/imu/data`, `/cmd_vel` as TwistStamped) and adjust if needed
- [ ] Freeze params: `git tag real-runs-v1`

## Goals, tasks and plan
See [docs/plan.md](docs/plan.md): the research goal, the two-week plan (28 Nov - 11 Dec 2026), the task checklist and the papers to read.

## Team
Shamita and Pavan, working on all parts together.

| Branch | Use |
| --- | --- |
| `main` | Working, reviewed version only |
| `shamita` | Shamita's work |
| `pavan` | Pavan's work |

Workflow: commit to your own branch, open a pull request into `main`, the other person reviews. Log each robot session in `docs/sessions.md` (date, what changed, what broke).

## Related work
- [Systems 14(3):228, 2026](https://www.mdpi.com/2079-8954/14/3/228): DWB vs RPP vs MPPI benchmark in simulation
- [SIMPAR 2025](https://www.researchgate.net/publication/391680785_Comparative_Analysis_of_Local_Trajectory_Planning_Algorithms_in_ROS2): real-robot comparison of DWB, MPPI, RPP
- Macenski et al., Regulated Pure Pursuit, Autonomous Robots 2023
- Moore & Stouch, robot_localization EKF, IAS-13 2014

## License
Apache-2.0. Base Nav2 params are from [ROBOTIS-GIT/turtlebot3](https://github.com/ROBOTIS-GIT/turtlebot3) (Apache-2.0).
