from glob import glob

from setuptools import find_packages, setup


package_name = "h_flight_task_velocity"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", glob("config/*.yaml")),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/worlds", glob("worlds/*.sdf")),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="Electric Contest Team",
    maintainer_email="team@example.com",
    description="PX4 ROS 2 MAVROS velocity-control reproduction of the H flight task.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "flight_task_velocity_node = h_flight_task_velocity.flight_task_node:main",
        ],
    },
)
