"""Drive the benchmark route N times with the Nav2 stack that is currently running and log metrics.

One CSV row per goal per run. Nav2 (with the params built by make_params) must already be up.

Example (simulation):
    ros2 run tb3_benchmark run_benchmark --planner navfn --controller dwb --odometry raw \
        --env sim --runs 20 --ros-args -p use_sim_time:=true

Metrics per goal:
    result            succeeded / failed / canceled
    time_s            time from sending the goal to the result
    path_length_m     distance travelled, integrated from the odometry topic
    min_clearance_m   smallest LiDAR range seen while driving (closest obstacle)
    oscillations      sign flips of the commanded angular velocity (|wz| > 0.1 rad/s)
    final_xy_error_m  distance between the AMCL pose and the goal at the end
    final_yaw_error   absolute heading error at the end (rad)
"""
import argparse
import csv
import math
import time
from datetime import datetime
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from tb3_benchmark.make_params import CONFIG_DIR

OSC_THRESHOLD = 0.1  # rad/s
GOAL_TIMEOUT_S = 120.0


def yaw_to_quat(yaw: float):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class Recorder:
    """Collects metrics from topics while a goal is active. Callbacks run on the navigator node."""

    def __init__(self, node, odom_topic: str):
        self.active = False
        self.last_odom_xy = None
        self.path_length = 0.0
        self.min_clearance = math.inf
        self.oscillations = 0
        self.last_wz_sign = 0
        self.amcl_pose = None
        node.create_subscription(Odometry, odom_topic, self._odom, 20)
        node.create_subscription(LaserScan, "/scan", self._scan, qos_profile_sensor_data)
        node.create_subscription(TwistStamped, "/cmd_vel", self._cmd, 20)
        node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._amcl, 10)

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

    def _amcl(self, msg: PoseWithCovarianceStamped):
        self.amcl_pose = msg.pose.pose


def make_pose(nav: BasicNavigator, frame: str, g: dict) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = frame
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = float(g["x"])
    pose.pose.position.y = float(g["y"])
    qx, qy, qz, qw = yaw_to_quat(float(g["yaw"]))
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

    with open(args.route) as f:
        route = yaml.safe_load(f)
    frame = route.get("frame_id", "map")

    nav.setInitialPose(make_pose(nav, frame, route["start"]))
    nav.waitUntilNav2Active()

    config = f"{args.planner}+{args.controller}+{args.odometry}"
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out = Path(args.out_dir) / f"{stamp}_{args.env}_{config.replace('+', '_')}.csv"
    out.parent.mkdir(parents=True, exist_ok=True)
    fields = ["timestamp", "env", "config", "planner", "controller", "odometry", "run", "goal",
              "result", "time_s", "path_length_m", "min_clearance_m", "oscillations",
              "final_xy_error_m", "final_yaw_error_rad"]

    with open(out, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for run in range(1, args.runs + 1):
            if args.pause:
                input(f"Run {run}/{args.runs}: place the robot at the start pose, then press Enter...")
            for g in route["goals"]:
                rec.reset()
                result, dt = drive(nav, make_pose(nav, frame, g))
                rec.active = False
                xy_err = yaw_err = float("nan")
                if rec.amcl_pose is not None:
                    p = rec.amcl_pose
                    xy_err = math.hypot(p.position.x - g["x"], p.position.y - g["y"])
                    yaw_err = abs(wrap(quat_to_yaw(p.orientation) - g["yaw"]))
                writer.writerow({
                    "timestamp": datetime.now().isoformat(timespec="seconds"),
                    "env": args.env, "config": config, "planner": args.planner,
                    "controller": args.controller, "odometry": args.odometry, "run": run,
                    "goal": g["name"], "result": result.name.lower(), "time_s": round(dt, 2),
                    "path_length_m": round(rec.path_length, 3),
                    "min_clearance_m": round(rec.min_clearance, 3) if math.isfinite(rec.min_clearance) else "",
                    "oscillations": rec.oscillations,
                    "final_xy_error_m": round(xy_err, 3), "final_yaw_error_rad": round(yaw_err, 3),
                })
                f.flush()
                nav.get_logger().info(f"run {run} {g['name']}: {result.name} in {dt:.1f}s")
            # Return to the start pose (not logged) so every run starts from the same place.
            if not args.pause:
                drive(nav, make_pose(nav, frame, route["start"]))

    nav.get_logger().info(f"Saved {out}")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
