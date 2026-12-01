"""TurtleBot3 Burger in the benchmark maze (Gazebo Harmonic) + Nav2 + RViz.

Examples:
    # Nav2 on the ground-truth maze map, default params
    ros2 launch tb3_benchmark maze_sim.launch.py

    # One benchmark config
    ros2 run tb3_benchmark make_params --planner smac2d --controller mppi --out /tmp/nav2.yaml
    ros2 launch tb3_benchmark maze_sim.launch.py params_file:=/tmp/nav2.yaml

    # Build your own map with SLAM Toolbox instead (drive with teleop, then save it)
    ros2 launch tb3_benchmark maze_sim.launch.py slam:=True

    # Unattended runs: no Gazebo window, no RViz
    ros2 launch tb3_benchmark maze_sim.launch.py headless:=True use_rviz:=False

Needs TURTLEBOT3_MODEL=burger and the turtlebot3_gazebo, ros_gz_sim and nav2_bringup packages.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory("tb3_benchmark")
    tb3_gazebo = get_package_share_directory("turtlebot3_gazebo")
    ros_gz_sim = get_package_share_directory("ros_gz_sim")
    nav2_bringup = get_package_share_directory("nav2_bringup")

    world = os.path.join(pkg, "worlds", "maze.sdf")
    x_pose = LaunchConfiguration("x_pose")
    y_pose = LaunchConfiguration("y_pose")
    headless = LaunchConfiguration("headless")
    use_rviz = LaunchConfiguration("use_rviz")
    nav = LaunchConfiguration("nav")

    args = [
        DeclareLaunchArgument("x_pose", default_value="-1.0", description="Spawn x (m); matches the route start"),
        DeclareLaunchArgument("y_pose", default_value="-1.0", description="Spawn y (m); matches the route start"),
        DeclareLaunchArgument("headless", default_value="False", description="True = no Gazebo window"),
        DeclareLaunchArgument("use_rviz", default_value="True"),
        DeclareLaunchArgument("nav", default_value="True", description="Start Nav2"),
        DeclareLaunchArgument("slam", default_value="False", description="True = SLAM Toolbox instead of the saved map"),
        DeclareLaunchArgument("map", default_value=os.path.join(pkg, "maps", "maze.yaml")),
        DeclareLaunchArgument("params_file", default_value=os.path.join(pkg, "config", "base", "nav2_burger_base.yaml")),
    ]

    gz_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": ["-r -s -v2 ", world], "on_exit_shutdown": "true"}.items(),
    )
    gz_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": "-g -v2 ", "on_exit_shutdown": "true"}.items(),
        condition=UnlessCondition(headless),
    )
    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(tb3_gazebo, "launch", "robot_state_publisher.launch.py")),
        launch_arguments={"use_sim_time": "true"}.items(),
    )
    spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(tb3_gazebo, "launch", "spawn_turtlebot3.launch.py")),
        launch_arguments={"x_pose": x_pose, "y_pose": y_pose}.items(),
    )
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup, "launch", "bringup_launch.py")),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "slam": LaunchConfiguration("slam"),
            "params_file": LaunchConfiguration("params_file"),
            "use_sim_time": "true",
            "autostart": "true",
        }.items(),
        condition=IfCondition(nav),
    )
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup, "launch", "rviz_launch.py")),
        launch_arguments={"use_sim_time": "true"}.items(),
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription(args + [
        SetEnvironmentVariable("TURTLEBOT3_MODEL", os.environ.get("TURTLEBOT3_MODEL", "burger")),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.join(tb3_gazebo, "models")),
        gz_server,
        gz_client,
        robot_state_publisher,
        spawn,
        nav2,
        rviz,
    ])
