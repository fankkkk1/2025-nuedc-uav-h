from glob import glob
from setuptools import find_packages, setup

package_name = "h_flight_task"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", glob("config/*.yaml")),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="Electric Contest Team",
    maintainer_email="team@example.com",
    description="ROS2 MAVROS flight task node for takeoff, waypoint traversal, and landing.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "flight_task_node = h_flight_task.flight_task_node:main",
        ],
    },
)
