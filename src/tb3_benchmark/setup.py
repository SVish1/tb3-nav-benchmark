from glob import glob

from setuptools import find_packages, setup

package_name = "tb3_benchmark"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config/base", glob("config/base/*.yaml")),
        ("share/" + package_name + "/config/planners", glob("config/planners/*.yaml")),
        ("share/" + package_name + "/config/controllers", glob("config/controllers/*.yaml")),
        ("share/" + package_name + "/config/routes", glob("config/routes/*.yaml")),
        ("share/" + package_name + "/config", ["config/ekf.yaml"]),
        ("share/" + package_name + "/worlds", glob("worlds/*.sdf")),
        ("share/" + package_name + "/maps", glob("maps/*")),
        ("share/" + package_name + "/models/turtlebot3_burger", glob("models/turtlebot3_burger/*")),
    ],
    install_requires=["setuptools", "pyyaml"],
    zip_safe=True,
    maintainer="Shamita",
    maintainer_email="you@example.com",
    description="Nav2 planner x controller x odometry benchmark on TurtleBot3",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "make_params = tb3_benchmark.make_params:main",
            "run_benchmark = tb3_benchmark.run_benchmark:main",
        ],
    },
)
