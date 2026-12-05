"""Drive the benchmark route N times with the Nav2 stack that is currently running and log metrics.

One CSV row per goal per run. Nav2 (with the params built by make_params) must already be up.

Example (simulation):
    ros2 run tb3_benchmark run_benchmark --planner navfn --controller dwb --odometry raw \
        --env sim --runs 20 --ros-args -p use_sim_time:=true

Example (real robot, put the robot on the start pose before each run):
    ros2 run tb3_benchmark run_benchmark --planner navfn --controller dwb --odometry raw \
        --env real --runs 10 --pause

Start pose:
    sim  - AMCL is set to the robot's true pose from Gazebo, then the robot drives to the route
           start (not logged). So it doesn't matter where the robot was before.
    real - AMCL is set to the route start, so the robot has to be placed there by hand.

Metrics per goal:
    result              succeeded / failed / canceled
    time_s              time from sending the goal to the result
    path_length_m       distance travelled, integrated from the odometry topic
    min_clearance_m     smallest LiDAR range seen while driving (closest obstacle to the LiDAR)
    oscillations        sign flips of the commanded angular velocity (|wz| > 0.1 rad/s)
    final_xy_error_m    goal vs where the robot thinks it is (map -> base_footprint TF) when it stops
    final_yaw_error_rad same for heading
    true_xy_error_m     goal vs the real pose from Gazebo (sim only, empty on the real robot)
    true_yaw_error_rad  same for heading
"""
import argparse
import csv
import math
import re
import subprocess
import time
from datetime import datetime
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from tb3_benchmark.make_params import CONFIG_DIR

OSC_THRESHOLD = 0.1  # rad/s
GOAL_TIMEOUT_S = 120.0


def yaw_to_quat(yaw: float):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def gazebo_pose(model: str = "burger"):
    """True robot pose (x, y, yaw) from Gazebo via `gz model -m burger -p`, or None if that fails."""
    try:
        out = subprocess.run(["gz", "model", "-m", model, "-p"], capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.TimeoutExpired):
        return None
    # output has two lines like "[x y z]" and "[roll pitch yaw]"
    vectors = re.findall(r"\[\s*([-\d.e+]+)\s+([-\d.e+]+)\s+([-\d.e+]+)\s*\]", out)
    if len(vectors) < 2:
        return None
    x, y = float(vectors[0][0]), float(vectors[0][1])
    yaw = float(vectors[1][2])
    return x, y, yaw


class Recorder:
    """Collects metrics from topics while a goal is active. Callbacks run on the navigator node."""

    def __init__(self, node, odom_topic: str):
        self.active = False
        self.last_odom_xy = None
        self.path_length = 0.0
        self.min_clearance = math.inf
        self.oscillations = 0
        self.last_wz_sign = 0
        node.create_subscription(Odometry, odom_topic, self._odom, 20)
        node.create_subscription(LaserScan, "/scan", self._scan, qos_profile_sensor_data)
        node.create_subscription(TwistStamped, "/cmd_vel", self._cmd, 20)

    def reset(self):
        self.active = True
        self.last_odom_xy = None
        self.path_length = 0.0
        self.min_clearance = math.inf
        self.oscillations = 0
        self.last_wz_sign = 0

    def _odom(self, msg: Odometry):
        if not self.active:
            return
        p = msg.pose.pose.position
        if self.last_odom_xy is not None:
            self.path_length += math.hypot(p.x - self.last_odom_xy[0], p.y - self.last_odom_xy[1])
        self.last_odom_xy = (p.x, p.y)

    def _scan(self, msg: LaserScan):
        if not self.active:
            return
        valid = [r for r in msg.ranges if msg.range_min < r < msg.range_max and math.isfinite(r)]
        if valid:
            self.min_clearance = min(self.min_clearance, min(valid))

    def _cmd(self, msg: TwistStamped):
        if not self.active:
            return
        wz = msg.twist.angular.z
        if abs(wz) < OSC_THRESHOLD:
            return
        sign = 1 if wz > 0 else -1
        if self.last_wz_sign and sign != self.last_wz_sign:
            self.oscillations += 1
        self.last_wz_sign = sign


def make_pose(nav: BasicNavigator, frame: str, x: float, y: float, yaw: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = frame
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    qx, qy, qz, qw = yaw_to_quat(float(yaw))
    pose.pose.orientation.x, pose.pose.orientation.y = qx, qy
    pose.pose.orientation.z, pose.pose.orientation.w = qz, qw
    return pose


def drive(nav: BasicNavigator, pose: PoseStamped) -> tuple[TaskResult, float]:
    t0 = nav.get_clock().now()
    nav.goToPose(pose)
    wall0 = time.monotonic()
    while not nav.isTaskComplete():  # spins the node, so Recorder callbacks run here
        if time.monotonic() - wall0 > GOAL_TIMEOUT_S:
            nav.cancelTask()
    dt = (nav.get_clock().now() - t0).nanoseconds / 1e9
    return nav.getResult(), dt


def estimated_pose(nav: BasicNavigator, tf_buffer: Buffer, frame: str):
    """Where the robot thinks it is right now (map -> base_footprint), or None."""
    for _ in range(10):  # let a few TF messages come in after the robot stopped
        rclpy.spin_once(nav, timeout_sec=0.05)
    try:
        t = tf_buffer.lookup_transform(frame, "base_footprint", Time())
    except Exception:
        return None
    return t.transform.translation.x, t.transform.translation.y, quat_to_yaw(t.transform.rotation)


def errors(pose, goal):
    if pose is None:
        return "", ""
    x, y, yaw = pose
    return round(math.hypot(x - goal["x"], y - goal["y"]), 3), round(abs(wrap(yaw - goal["yaw"])), 3)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--planner", required=True)
    ap.add_argument("--controller", required=True)
    ap.add_argument("--odometry", choices=["raw", "fused"], required=True)
    ap.add_argument("--env", choices=["sim", "real"], required=True)
    ap.add_argument("--runs", type=int, default=10)
    ap.add_argument("--route", default=str(CONFIG_DIR / "routes" / "maze_route.yaml"))
    ap.add_argument("--odom-topic", default=None, help="default: /odom (raw) or /odometry/filtered (fused)")
    ap.add_argument("--out-dir", default="data/results")
    ap.add_argument("--pause", action="store_true", help="wait for Enter between runs (real robot)")
    args, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    nav = BasicNavigator(node_name="tb3_benchmark")
    odom_topic = args.odom_topic or ("/odom" if args.odometry == "raw" else "/odometry/filtered")
    rec = Recorder(nav, odom_topic)
    tf_buffer = Buffer()
    TransformListener(tf_buffer, nav)

    with open(args.route) as f:
        route = yaml.safe_load(f)
    frame = route.get("frame_id", "map")
    start = route["start"]
    start_pose = make_pose(nav, frame, start["x"], start["y"], start["yaw"])

    # Tell AMCL where the robot is. In sim use the real pose from Gazebo, so this also works when the
    # robot isn't at the start (e.g. after driving it around by hand).
    true_now = gazebo_pose() if args.env == "sim" else None
    if args.env == "sim" and true_now is None:
        nav.get_logger().warn("Could not read the robot pose from Gazebo, assuming it is at the start")
    if true_now is not None:
        nav.setInitialPose(make_pose(nav, frame, *true_now))
    else:
        nav.setInitialPose(start_pose)
    nav.waitUntilNav2Active()

    if true_now is not None and math.hypot(true_now[0] - start["x"], true_now[1] - start["y"]) > 0.15:
        nav.get_logger().info("Robot is not at the start, driving there first (not logged)")
        drive(nav, start_pose)

    config = f"{args.planner}+{args.controller}+{args.odometry}"
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out = Path(args.out_dir) / f"{stamp}_{args.env}_{config.replace('+', '_')}.csv"
    out.parent.mkdir(parents=True, exist_ok=True)
    fields = ["timestamp", "env", "config", "planner", "controller", "odometry", "run", "goal",
              "result", "time_s", "path_length_m", "min_clearance_m", "oscillations",
              "final_xy_error_m", "final_yaw_error_rad", "true_xy_error_m", "true_yaw_error_rad"]

    with open(out, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for run in range(1, args.runs + 1):
            if args.pause:
                input(f"Run {run}/{args.runs}: place the robot at the start pose, then press Enter...")
                nav.setInitialPose(start_pose)
            for g in route["goals"]:
                rec.reset()
                result, dt = drive(nav, make_pose(nav, frame, g["x"], g["y"], g["yaw"]))
                rec.active = False
                est_xy, est_yaw = errors(estimated_pose(nav, tf_buffer, frame), g)
                true_xy, true_yaw = errors(gazebo_pose(), g) if args.env == "sim" else ("", "")
                writer.writerow({
                    "timestamp": datetime.now().isoformat(timespec="seconds"),
                    "env": args.env, "config": config, "planner": args.planner,
                    "controller": args.controller, "odometry": args.odometry, "run": run,
                    "goal": g["name"], "result": result.name.lower(), "time_s": round(dt, 2),
                    "path_length_m": round(rec.path_length, 3),
                    "min_clearance_m": round(rec.min_clearance, 3) if math.isfinite(rec.min_clearance) else "",
                    "oscillations": rec.oscillations,
                    "final_xy_error_m": est_xy, "final_yaw_error_rad": est_yaw,
                    "true_xy_error_m": true_xy, "true_yaw_error_rad": true_yaw,
                })
                f.flush()
                nav.get_logger().info(f"run {run} {g['name']}: {result.name} in {dt:.1f}s"
                                      f" (error {est_xy} m, true {true_xy} m)")
            # Back to the start (not logged) so every run starts from the same place.
            if not args.pause:
                drive(nav, start_pose)

    nav.get_logger().info(f"Saved {out}")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
