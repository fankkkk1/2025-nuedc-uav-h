from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mission_file = LaunchConfiguration("mission_file")
    mavros_ns = LaunchConfiguration("mavros_ns")
    use_guided_mode = LaunchConfiguration("use_guided_mode")
    start_paused = LaunchConfiguration("start_paused")

    default_mission = PathJoinSubstitution(
        [FindPackageShare("h_flight_task"), "config", "h_map_mission.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("mission_file", default_value=default_mission),
            DeclareLaunchArgument("mavros_ns", default_value="/mavros"),
            DeclareLaunchArgument("use_guided_mode", default_value="false"),
            DeclareLaunchArgument("start_paused", default_value="false"),
            Node(
                package="h_flight_task",
                executable="flight_task_node",
                name="h_flight_task",
                output="screen",
                parameters=[
                    {
                        "mission_file": mission_file,
                        "mavros_ns": mavros_ns,
                        "use_guided_mode": ParameterValue(use_guided_mode, value_type=bool),
                        "start_paused": ParameterValue(start_paused, value_type=bool),
                    }
                ],
            ),
        ]
    )
