"""Build one Nav2 params file from the base file + a planner overlay + a controller overlay.

Example:
    ros2 run tb3_benchmark make_params --planner smac2d --controller mppi --out /tmp/nav2_smac2d_mppi.yaml

The planner overlay replaces planner_server.GridBased completely and the controller overlay
replaces controller_server.FollowPath completely, so no settings leak between configs.
"""
import argparse
import copy
from pathlib import Path

import yaml

try:
    from ament_index_python.packages import get_package_share_directory
    CONFIG_DIR = Path(get_package_share_directory("tb3_benchmark")) / "config"
except Exception:  # running from the source tree without ROS sourced
    CONFIG_DIR = Path(__file__).resolve().parents[1] / "config"

PLANNERS = ["navfn", "smac2d"]
CONTROLLERS = ["dwb", "rpp", "mppi"]


def load(path: Path) -> dict:
    with open(path) as f:
        return yaml.safe_load(f)


def apply_common_overrides(params: dict) -> dict:
    """Changes to the ROBOTIS base params that apply to every configuration (sim and real).

    - Collision monitor: the base value lets a laser scan be at most 0.2 s old. On a loaded laptop
      (Gazebo + Nav2 + RViz in WSL) scans often arrive 0.2-0.3 s late, so the robot keeps getting
      stopped ("Robot to stop due to invalid source"). 1.0 s still catches a dead sensor.
    - Inflation 0.5 m -> 0.25 m and AMCL updates during turns: see the comments in the code below.
    - Costmaps: the base config feeds the same /scan into both an obstacle layer and a voxel layer.
      The voxel layer only matters for 3D sensors; on a 2D LiDAR it doubles the work and, with late
      scans, leaves extra phantom obstacles. Keep obstacle + inflation only.
    """
    for costmap in ("local_costmap", "global_costmap"):
        node = params.get(costmap, {}).get(costmap, {}).get("ros__parameters", {})
        if "inflation_layer" in node:
            # Corridors in the maze are 1 m wide. A 0.5 m inflation radius paints the whole corridor
            # as high cost, so NavFn's gradient path tracing gets lost on long routes ("Failed to create
            # a plan from potential when a legal potential was found"). 0.25 m leaves a free lane in the
            # middle and still keeps the 0.2 m wide Burger well away from walls.
            node["inflation_layer"]["inflation_radius"] = 0.25
            node["inflation_layer"]["cost_scaling_factor"] = 4.0

    amcl = params.get("amcl", {}).get("ros__parameters", {})
    if amcl:
        # AMCL re-checks against the LiDAR more often when turning and uses more scan points.
        # (alpha1 stays at the default 0.2: I tried 0.4 while odometry was slipping, but after the
        # caster fix odometry is accurate and 0.4 made the localization tilt a few degrees.)
        amcl["update_min_a"] = 0.1   # rad between filter updates (was 0.2)
        amcl["max_beams"] = 120      # more scan points for matching (was 60)

    # Goal tolerance stays at the TurtleBot default 0.25 m / 0.25 rad. I tried 0.10 and 0.15 m: MPPI
    # then crept around every goal for 40-90 s (AMCL itself wobbles ~5 cm), and on the real robot
    # localization is worse. How precisely each controller stops is in true_xy_error_m (sim only).
    gc = params.get("controller_server", {}).get("ros__parameters", {}).get("goal_checker")
    if gc is not None:
        gc["xy_goal_tolerance"] = 0.25

    cm = params.get("collision_monitor", {}).get("ros__parameters", {})
    if "scan" in cm:
        cm["scan"]["source_timeout"] = 1.0

    for costmap in ("local_costmap", "global_costmap"):
        node = params.get(costmap, {}).get(costmap, {}).get("ros__parameters", {})
        if "plugins" in node and "voxel_layer" in node["plugins"]:
            node["plugins"] = [p for p in node["plugins"] if p != "voxel_layer"]
            node.pop("voxel_layer", None)
    return params


def build(planner: str, controller: str, max_speed: float | None = None) -> dict:
    params = apply_common_overrides(copy.deepcopy(load(CONFIG_DIR / "base" / "nav2_burger_base.yaml")))
    p_overlay = load(CONFIG_DIR / "planners" / f"{planner}.yaml")
    c_overlay = load(CONFIG_DIR / "controllers" / f"{controller}.yaml")

    params["planner_server"]["ros__parameters"]["GridBased"] = \
        p_overlay["planner_server"]["ros__parameters"]["GridBased"]
    params["controller_server"]["ros__parameters"]["FollowPath"] = \
        c_overlay["controller_server"]["ros__parameters"]["FollowPath"]

    # Keep the velocity smoother from clipping differently than the controllers.
    if max_speed is not None and "velocity_smoother" in params:
        vs = params["velocity_smoother"]["ros__parameters"]
        if "max_velocity" in vs:
            vs["max_velocity"][0] = max_speed
    return params


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--planner", choices=PLANNERS, required=True)
    ap.add_argument("--controller", choices=CONTROLLERS, required=True)
    ap.add_argument("--max-speed", type=float, default=0.15, help="m/s, applied to the velocity smoother")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    params = build(args.planner, args.controller, args.max_speed)
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "w") as f:
        f.write(f"# Generated by make_params.py: planner={args.planner} controller={args.controller}\n")
        yaml.safe_dump(params, f, sort_keys=False)
    print(out)


if __name__ == "__main__":
    main()
