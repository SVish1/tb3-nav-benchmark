# Plan

## Goal
Answer one question with a reproducible benchmark:

**Does the ranking of Nav2 local controllers change with the global planner and with odometry quality, and do the simulation results hold on a real TurtleBot3 Burger?**

| Layer | What it does | In this project |
| --- | --- | --- |
| SLAM | Builds the map once, before navigation | Fixed: SLAM Toolbox, one clean map |
| Global planner | Draws the whole route on the map | NavFn, Smac 2D |
| Local controller | Follows the route moment by moment | DWB, RPP, MPPI |
| Odometry | How the robot tracks its own motion | Raw wheel vs EKF-fused (wheel + IMU) |

- Simulation: 2 planners x 3 controllers x 2 odometry = 12 setups, 20 runs each (240 runs)
- Real robot: the 4 most interesting setups from simulation, 10 runs each (40 runs)

How the robot runs: build the map with SLAM by driving the maze by hand, save the map, then run Nav2 with that map plus AMCL and send goals.

## Two-week plan (28 Nov - 11 Dec 2026)

| Day | Task | Done when |
| --- | --- | --- |
| Sat 28 Nov | Repo + ROS 2 workspace; install Nav2, SLAM Toolbox, TurtleBot3 sim | Nav2 reaches a goal in sim |
| Sun 29 Nov | Read papers 1 and 2; review the protocol | Protocol agreed |
| Mon 30 Nov | Gazebo maze matching the real maze; map it with SLAM Toolbox | Saved sim map |
| Tue 1 Dec | Benchmark script runs and writes a CSV | One config, 3 goals, CSV saved |
| Wed 2 Dec | All 6 planner x controller pairs launch | Each pair completes one run |
| Thu 3 Dec | **Robot session 1:** time sync (chrony), LiDAR fix, IMU on `/imu/data` | Steady `/scan`, no TF errors |
| Fri 4 Dec | EKF in sim with a raw/fused switch | `/odometry/filtered` in sim |
| Sat 5 Dec | **Robot session 2:** EKF on the robot, 4 x 90 deg heading test, real maze map | Heading error table, raw vs fused |
| Sun 6 Dec | Full sim grid overnight: 12 setups x 20 runs | 240-run CSV |
| Mon 7 Dec | Analyse sim results; pick 4 setups for the real robot | Sim plots + chosen setups |
| Tue 8 Dec | Freeze params (`git tag real-runs-v1`); real-run checklist | Params tagged |
| Wed 9 Dec | **Robot session 3:** 2 setups x 10 runs, rosbag every run | 20 real runs |
| Thu 10 Dec | **Robot session 4:** remaining 2 setups x 10 runs | 40 real runs |
| Fri 11 Dec | Plots sim vs real, results table, README | Results on GitHub |

**If the robot isn't ready by 5 Dec:** keep the sim grid on schedule and cut the real runs to 2 setups (top controller, raw vs fused).

**Moved to after 11 Dec:** safety stop with `/front_distance`, autonomous exploration, the Graceful controller, SLAM comparison.

## Tasks

### Setup
- [ ] Ubuntu 24.04 + ROS 2 Jazzy on both laptops ([setup.md](setup.md))
- [ ] Gazebo, RViz2, Nav2, SLAM Toolbox, robot_localization installed
- [ ] Repo cloned and built (`colcon build`)
- [ ] Same `ROS_DOMAIN_ID` on laptops and robot

### Simulation
- [ ] Gazebo maze world matching the real maze
- [ ] Sim map saved
- [ ] Real goal poses in `config/routes/maze_route.yaml`
- [ ] Benchmark script tested on one config
- [ ] All 6 planner x controller pairs launch
- [ ] EKF working in sim (fused condition)
- [ ] Full 240-run grid done

### Robot
- [ ] Time sync with chrony
- [ ] LiDAR scans clean and steady
- [ ] IMU publishing on `/imu/data`
- [ ] EKF running; heading test raw vs fused
- [ ] Real maze map saved
- [ ] 40 real runs recorded with rosbag

### Results
- [ ] `analysis/analyze.py` summary + plots
- [ ] Sim vs real comparison
- [ ] README results section
- [ ] Short write-up (2-4 pages)

## Papers to read
1. [Theoretical Analysis and Systematic Comparison of Local Navigation Control Strategies in Semi-Structured Environments, Systems 14(3):228, 2026](https://www.mdpi.com/2079-8954/14/3/228): DWB vs RPP vs MPPI in simulation. The paper we replicate.
2. [Comparative Analysis of Local Trajectory Planning Algorithms in ROS2, SIMPAR 2025](https://www.researchgate.net/publication/391680785_Comparative_Analysis_of_Local_Trajectory_Planning_Algorithms_in_ROS2): real-robot comparison of the same controllers.
3. [Macenski et al., survey of ROS 2 mobile robotics algorithms, arXiv 2307.15236](https://arxiv.org/abs/2307.15236)
4. [Macenski et al., Regulated Pure Pursuit for Robot Path Tracking, Autonomous Robots 2023](https://arxiv.org/abs/2305.20026)
5. [Moore & Stouch, A Generalized EKF Implementation for ROS (robot_localization), IAS-13 2014](https://docs.ros.org/en/api/robot_localization/html/_downloads/1c51b4cda4ceb8a27476715a980a5ec2/robot_localization_ias13_revised.pdf)
