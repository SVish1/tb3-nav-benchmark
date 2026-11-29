# Setup

## 1. Laptop (Ubuntu 24.04 + ROS 2 Jazzy)

ROS 2 Jazzy needs Ubuntu 24.04. Options, best first:

| Option | Simulation (Gazebo, RViz) | Talking to the real robot over Wi-Fi | Verdict |
| --- | --- | --- | --- |
| Native Ubuntu (dual boot or USB SSD) | Full speed | Just works | Best, especially for robot sessions |
| WSL2 (Windows 11) | Good; GUIs work through WSLg | Default NAT networking blocks ROS 2 discovery; use mirrored networking (below) | Best on Windows for development + sim |
| Virtual machine (VirtualBox/VMware) | Slow 3D, Gazebo struggles | Works with a bridged adapter | Avoid for Gazebo |

### WSL2 install
```powershell
wsl --install -d Ubuntu-24.04      # can sit next to an existing Ubuntu-22.04 distro
```
For real-robot sessions, add to `C:\Users\<you>\.wslconfig` and run `wsl --shutdown`:
```ini
[wsl2]
networkingMode=mirrored
```
If the laptop still can't see the robot's topics, use native Ubuntu or run RViz on your friend's laptop.

### ROS 2 Jazzy + packages
Follow the official ROS 2 Jazzy install guide (Ubuntu debs), then:
```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-minimal-tb3-sim \
  ros-jazzy-slam-toolbox ros-jazzy-robot-localization ros-jazzy-turtlebot3* \
  python3-colcon-common-extensions python3-pandas python3-matplotlib chrony
echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
echo 'export TURTLEBOT3_MODEL=burger' >> ~/.bashrc
echo 'export ROS_DOMAIN_ID=30' >> ~/.bashrc   # same value on the robot
```

## 2. Build this repo
```bash
git clone <repo-url> ~/tb3-nav-benchmark
cd ~/tb3-nav-benchmark
colcon build --symlink-install
source install/setup.bash
```

## 3. Robot (Raspberry Pi)
- Same `ROS_DOMAIN_ID` and `TURTLEBOT3_MODEL=burger` as the laptop
- LiDAR model: `export LDS_MODEL=LDS-01` (or LDS-02, check the sticker)
- Time sync: install `chrony` on both; point the Pi at the laptop as its time server.
  Clock drift between the machines causes the intermittent TF errors seen on Day 5.
- Check: `ros2 topic hz /scan` (steady ~5 Hz for LDS-01), `ros2 run tf2_ros tf2_monitor`

## 4. Raw vs fused odometry on the robot
Edit `turtlebot3_bringup/param/burger.yaml` on the Pi (`diff_drive_controller.odometry`):

| Condition | `use_imu` | `publish_tf` | Also run |
| --- | --- | --- | --- |
| raw | false | true | nothing |
| fused | false | false | `ros2 launch tb3_benchmark ekf.launch.py` |

The EKF expects wheel odometry on `/odom` and the IMU on `/imu/data` (see `src/tb3_benchmark/config/ekf.yaml`).
In simulation, the fused condition needs the same change on the simulated diff drive; set that up before running `run_sim_matrix.sh ... fused`.
