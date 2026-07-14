from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mission_file = LaunchConfiguration("mission_file")
    mavros_ns = LaunchConfiguration("mavros_ns")
    start_paused = LaunchConfiguration("start_paused")
    position_source = LaunchConfiguration("position_source")
    fast_lio_odom_topic = LaunchConfiguration("fast_lio_odom_topic")
    publish_vision_pose_from_odom = LaunchConfiguration(
        "publish_vision_pose_from_odom"
    )
    wait_for_mavros_local_position = LaunchConfiguration(
        "wait_for_mavros_local_position"
    )
    max_position_age_sec = LaunchConfiguration("max_position_age_sec")
    odom_offset_x = LaunchConfiguration("odom_offset_x")
    odom_offset_y = LaunchConfiguration("odom_offset_y")
    odom_offset_z = LaunchConfiguration("odom_offset_z")

    default_mission = PathJoinSubstitution(
        [
            FindPackageShare("h_flight_task_velocity"),
            "config",
            "h_map_mission_velocity.yaml",
        ]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("mission_file", default_value=default_mission),
            DeclareLaunchArgument("mavros_ns", default_value="/mavros"),
            DeclareLaunchArgument("start_paused", default_value="false"),
            DeclareLaunchArgument(
                "position_source", default_value="fast_lio_odom"
            ),
            DeclareLaunchArgument("fast_lio_odom_topic", default_value="/Odometry"),
            DeclareLaunchArgument(
                "publish_vision_pose_from_odom", default_value="true"
            ),
            DeclareLaunchArgument(
                "wait_for_mavros_local_position", default_value="true"
            ),
            DeclareLaunchArgument("max_position_age_sec", default_value="0.5"),
            DeclareLaunchArgument("odom_offset_x", default_value="0.0"),
            DeclareLaunchArgument("odom_offset_y", default_value="0.0"),
            DeclareLaunchArgument("odom_offset_z", default_value="0.0"),
            Node(
                package="h_flight_task_velocity",
                executable="flight_task_velocity_node",
                name="h_flight_task_velocity",
                output="screen",
                parameters=[
                    {
                        "mission_file": mission_file,
                        "mavros_ns": mavros_ns,
                        "start_paused": ParameterValue(
                            start_paused, value_type=bool
                        ),
                        "position_source": position_source,
                        "fast_lio_odom_topic": fast_lio_odom_topic,
                        "publish_vision_pose_from_odom": ParameterValue(
                            publish_vision_pose_from_odom, value_type=bool
                        ),
                        "wait_for_mavros_local_position": ParameterValue(
                            wait_for_mavros_local_position, value_type=bool
                        ),
                        "max_position_age_sec": ParameterValue(
                            max_position_age_sec, value_type=float
                        ),
                        "odom_offset_x": ParameterValue(
                            odom_offset_x, value_type=float
                        ),
                        "odom_offset_y": ParameterValue(
                            odom_offset_y, value_type=float
                        ),
                        "odom_offset_z": ParameterValue(
                            odom_offset_z, value_type=float
                        ),
                    }
                ],
            ),
        ]
    )
