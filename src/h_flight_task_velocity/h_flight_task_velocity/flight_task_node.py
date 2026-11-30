from enum import Enum, auto
from pathlib import Path
import math
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml

from h_flight_task_velocity.mission import (
    MissionConfig,
    Waypoint,
    limit_velocity_step,
    load_mission_config,
    point_in_no_fly_zone,
    quaternion_to_yaw,
    velocity_to_waypoint,
    waypoint_reached,
)


class Phase(Enum):
    WAIT_FCU = auto()
    WARMUP_SETPOINTS = auto()
    SET_MODE = auto()
    ARM = auto()
    TAKEOFF = auto()
    WAYPOINTS = auto()
    LAND = auto()
    DONE = auto()
    PAUSED = auto()
    ABORTED = auto()


class FlightTaskVelocityNode(Node):
    def __init__(self) -> None:
        super().__init__("h_flight_task_velocity")

        self.declare_parameter("mission_file", "")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("mavros_ns", "/mavros")
        self.declare_parameter("start_paused", False)
        self.declare_parameter("position_source", "fast_lio_odom")
        self.declare_parameter("fast_lio_odom_topic", "/Odometry")
        self.declare_parameter("publish_vision_pose_from_odom", True)
        self.declare_parameter("wait_for_mavros_local_position", True)
        self.declare_parameter("max_position_age_sec", 0.5)
        self.declare_parameter("odom_offset_x", 0.0)
        self.declare_parameter("odom_offset_y", 0.0)
        self.declare_parameter("odom_offset_z", 0.0)

        self.frame_id = str(self.get_parameter("frame_id").value)
        self.mavros_ns = str(self.get_parameter("mavros_ns").value).rstrip("/")
        self.position_source = str(self.get_parameter("position_source").value)
        self.fast_lio_odom_topic = str(
            self.get_parameter("fast_lio_odom_topic").value
        )
        self.publish_vision_pose_from_odom = bool(
            self.get_parameter("publish_vision_pose_from_odom").value
        )
        self.wait_for_mavros_local_position = bool(
            self.get_parameter("wait_for_mavros_local_position").value
        )
        self.max_position_age_sec = float(
            self.get_parameter("max_position_age_sec").value
        )
        self.odom_offset = (
            float(self.get_parameter("odom_offset_x").value),
            float(self.get_parameter("odom_offset_y").value),
            float(self.get_parameter("odom_offset_z").value),
        )
        self.config = self._load_config()

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        self.state_sub = self.create_subscription(
            State, f"{self.mavros_ns}/state", self._on_state, 10
        )
        self.pose_sub = self.create_subscription(
            PoseStamped, f"{self.mavros_ns}/local_position/pose", self._on_pose, qos
        )
        self.odom_sub = self.create_subscription(
            Odometry, self.fast_lio_odom_topic, self._on_fast_lio_odom, qos
        )
        self.setpoint_pub = self.create_publisher(
            TwistStamped, f"{self.mavros_ns}/setpoint_velocity/cmd_vel", 10
        )
        self.vision_pose_pub = self.create_publisher(
            PoseStamped, f"{self.mavros_ns}/vision_pose/pose", 10
        )
        self.status_pub = self.create_publisher(String, "~/status", 10)

        self.arm_client = self.create_client(
            CommandBool, f"{self.mavros_ns}/cmd/arming"
        )
        self.mode_client = self.create_client(
            SetMode, f"{self.mavros_ns}/set_mode"
        )
        self.land_client = self.create_client(
            CommandTOL, f"{self.mavros_ns}/cmd/land"
        )

        self.pause_srv = self.create_service(Trigger, "~/pause", self._pause)
        self.resume_srv = self.create_service(Trigger, "~/resume", self._resume)
        self.land_srv = self.create_service(Trigger, "~/land_now", self._land_now)
        self.abort_srv = self.create_service(Trigger, "~/abort", self._abort)

        self.state = State()
        self.current_pose: Optional[PoseStamped] = None
        self.fast_lio_pose: Optional[PoseStamped] = None
        self.locked_yaw_rad: Optional[float] = None
        self.last_mavros_pose_time = None
        self.last_fast_lio_time = None
        self.phase = (
            Phase.PAUSED
            if self.get_parameter("start_paused").value
            else Phase.WAIT_FCU
        )
        self.previous_phase = Phase.WAIT_FCU
        self.active_wp_index = 0
        self.phase_started = self.get_clock().now()
        self.hold_started = None
        self.pending_mode = False
        self.pending_arm = False
        self.pending_land = False
        self.last_velocity_command = (0.0, 0.0, 0.0)

        self.timer_period = 1.0 / max(self.config.setpoint_rate_hz, 2.0)
        self.timer = self.create_timer(self.timer_period, self._tick)
        self.get_logger().info(
            f"Loaded {len(self.config.waypoints)} waypoints for velocity control, "
            f"cruise_speed={self.config.cruise_speed:.2f} m/s, "
            f"position_source={self.position_source}"
        )

    def _load_config(self) -> MissionConfig:
        mission_file = str(self.get_parameter("mission_file").value)
        if not mission_file:
            raise RuntimeError("Set parameter 'mission_file' to a YAML mission file.")
        path = Path(mission_file).expanduser()
        if not path.exists():
            raise RuntimeError(f"Mission file does not exist: {path}")
        with path.open("r", encoding="utf-8") as stream:
            return load_mission_config(yaml.safe_load(stream))

    def _on_state(self, msg: State) -> None:
        self.state = msg

    def _on_pose(self, msg: PoseStamped) -> None:
        self.current_pose = msg
        self.last_mavros_pose_time = self.get_clock().now()

    def _on_fast_lio_odom(self, msg: Odometry) -> None:
        pose = PoseStamped()
        pose.header = msg.header
        pose.header.frame_id = self.frame_id
        pose.pose = msg.pose.pose
        pose.pose.position.x += self.odom_offset[0]
        pose.pose.position.y += self.odom_offset[1]
        pose.pose.position.z += self.odom_offset[2]
        self.fast_lio_pose = pose
        self.last_fast_lio_time = self.get_clock().now()
        if self.publish_vision_pose_from_odom:
            vision = PoseStamped()
            vision.header = pose.header
            vision.header.stamp = self.get_clock().now().to_msg()
            vision.pose = pose.pose
            self.vision_pose_pub.publish(vision)

    def _tick(self) -> None:
        if self._inside_no_fly_zone():
            self.get_logger().error(
                "Vehicle entered a no-fly zone. Requesting immediate landing."
            )
            self._goto(Phase.LAND)

        self._publish_velocity_setpoint()
        self._publish_status()

        if self.phase == Phase.PAUSED:
            return
        if self.phase == Phase.WAIT_FCU:
            self._wait_fcu()
        elif self.phase == Phase.WARMUP_SETPOINTS:
            self._warmup()
        elif self.phase == Phase.SET_MODE:
            self._set_flight_mode()
        elif self.phase == Phase.ARM:
            self._arm()
        elif self.phase == Phase.TAKEOFF:
            self._takeoff()
        elif self.phase == Phase.WAYPOINTS:
            self._run_waypoints()
        elif self.phase == Phase.LAND:
            self._land()

    def _wait_fcu(self) -> None:
        if (
            self.state.connected
            and self._position_ready()
            and self._mavros_local_ready_if_required()
            and self._lock_initial_yaw()
        ):
            self._goto(Phase.WARMUP_SETPOINTS)

    def _lock_initial_yaw(self) -> bool:
        if self.locked_yaw_rad is not None:
            return True
        pose = self._selected_pose()
        if pose is None:
            return False
        q = pose.pose.orientation
        try:
            self.locked_yaw_rad = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        except ValueError:
            return False
        self.get_logger().info(
            f"Locked takeoff yaw at {math.degrees(self.locked_yaw_rad):.1f} deg"
        )
        return True

    def _warmup(self) -> None:
        if self._phase_age_sec() >= self.config.offboard_setpoint_warmup_sec:
            self._goto(Phase.SET_MODE)

    def _set_flight_mode(self) -> None:
        if self.state.mode == "OFFBOARD":
            self._goto(Phase.ARM)
            return
        if self.pending_mode or not self.mode_client.service_is_ready():
            return
        request = SetMode.Request()
        request.custom_mode = "OFFBOARD"
        future = self.mode_client.call_async(request)
        future.add_done_callback(lambda _: setattr(self, "pending_mode", False))
        self.pending_mode = True

    def _arm(self) -> None:
        if self.state.armed:
            self._goto(Phase.TAKEOFF)
            return
        if self.pending_arm or not self.arm_client.service_is_ready():
            return
        request = CommandBool.Request()
        request.value = True
        future = self.arm_client.call_async(request)
        future.add_done_callback(lambda _: setattr(self, "pending_arm", False))
        self.pending_arm = True

    def _takeoff(self) -> None:
        if not self._position_ready():
            return
        target = self._takeoff_waypoint()
        if waypoint_reached(self._current_xyz(), target, self.config.acceptance_radius):
            self._goto(Phase.WAYPOINTS)

    def _run_waypoints(self) -> None:
        if not self._position_ready():
            return
        if self.active_wp_index >= len(self.config.waypoints):
            next_phase = Phase.LAND if self.config.auto_land_after_mission else Phase.DONE
            self._goto(next_phase)
            return

        target = self.config.waypoints[self.active_wp_index]
        if not waypoint_reached(
            self._current_xyz(), target, self.config.acceptance_radius
        ):
            self.hold_started = None
            return

        if self.hold_started is None:
            self.hold_started = self.get_clock().now()
            self.get_logger().info(
                f"Reached {target.name}, holding {target.hold_sec:.1f}s"
            )
            return

        hold_age = (self.get_clock().now() - self.hold_started).nanoseconds / 1e9
        if hold_age >= target.hold_sec:
            self.active_wp_index += 1
            self.hold_started = None
            if self.active_wp_index < len(self.config.waypoints):
                self.get_logger().info(
                    f"Next waypoint: {self.config.waypoints[self.active_wp_index].name}"
                )

    def _land(self) -> None:
        if not self.state.armed:
            self._goto(Phase.DONE)
            return
        if self.pending_land or not self.land_client.service_is_ready():
            return
        request = CommandTOL.Request()
        future = self.land_client.call_async(request)
        future.add_done_callback(lambda _: setattr(self, "pending_land", False))
        self.pending_land = True

    def _publish_velocity_setpoint(self) -> None:
        desired = self._desired_velocity()
        moving = self.phase in (Phase.TAKEOFF, Phase.WAYPOINTS)
        if moving and self._position_ready():
            command = limit_velocity_step(
                self.last_velocity_command,
                desired,
                self.config.max_acceleration,
                self.timer_period,
            )
        else:
            command = (0.0, 0.0, 0.0)

        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.twist.linear.x = command[0]
        msg.twist.linear.y = command[1]
        msg.twist.linear.z = command[2]
        msg.twist.angular.z = 0.0
        self.setpoint_pub.publish(msg)
        self.last_velocity_command = command

    def _desired_velocity(self) -> Tuple[float, float, float]:
        current = self._current_xyz()
        if current is None or not self._position_ready():
            return (0.0, 0.0, 0.0)
        target = self._active_target()
        if waypoint_reached(current, target, self.config.acceptance_radius):
            return (0.0, 0.0, 0.0)
        return velocity_to_waypoint(
            current,
            target,
            self.config.position_gain,
            self.config.cruise_speed,
            self.config.max_vertical_speed,
        )

    def _publish_status(self) -> None:
        target = self._active_target()
        vx, vy, vz = self.last_velocity_command
        locked_yaw_deg = (
            math.degrees(self.locked_yaw_rad)
            if self.locked_yaw_rad is not None
            else "pending"
        )
        msg = String()
        msg.data = (
            f"phase={self.phase.name}, waypoint={target.name}, "
            f"index={self.active_wp_index}, control=velocity, "
            f"velocity=({vx:.3f},{vy:.3f},{vz:.3f}), "
            f"position_source={self.position_source}, "
            f"position_ready={self._position_ready()}, locked_yaw_deg="
            f"{locked_yaw_deg}"
        )
        self.status_pub.publish(msg)

    def _active_target(self) -> Waypoint:
        if self.phase in (
            Phase.WAIT_FCU,
            Phase.WARMUP_SETPOINTS,
            Phase.SET_MODE,
            Phase.ARM,
            Phase.TAKEOFF,
        ):
            return self._takeoff_waypoint()
        if self.active_wp_index < len(self.config.waypoints):
            return self.config.waypoints[self.active_wp_index]
        return self.config.waypoints[-1]

    def _takeoff_waypoint(self) -> Waypoint:
        first = self.config.waypoints[0]
        return Waypoint(
            "takeoff",
            first.x,
            first.y,
            self.config.takeoff_altitude,
            first.yaw_deg,
        )

    def _current_xyz(self) -> Optional[Tuple[float, float, float]]:
        pose = self._selected_pose()
        if pose is None:
            return None
        position = pose.pose.position
        return (position.x, position.y, position.z)

    def _selected_pose(self) -> Optional[PoseStamped]:
        if self.position_source == "fast_lio_odom":
            return self.fast_lio_pose
        if self.position_source == "mavros_local":
            return self.current_pose
        self.get_logger().error(
            "Invalid position_source. Use 'fast_lio_odom' or 'mavros_local'."
        )
        return None

    def _position_ready(self) -> bool:
        if self.position_source == "fast_lio_odom":
            return self.fast_lio_pose is not None and self._fresh(
                self.last_fast_lio_time
            )
        if self.position_source == "mavros_local":
            return self.current_pose is not None and self._fresh(
                self.last_mavros_pose_time
            )
        return False

    def _mavros_local_ready_if_required(self) -> bool:
        if not self.wait_for_mavros_local_position:
            return True
        return self.current_pose is not None and self._fresh(
            self.last_mavros_pose_time
        )

    def _fresh(self, stamp) -> bool:
        if stamp is None:
            return False
        age = (self.get_clock().now() - stamp).nanoseconds / 1e9
        return age <= self.max_position_age_sec

    def _inside_no_fly_zone(self) -> bool:
        xyz = self._current_xyz()
        if xyz is None:
            return False
        x, y, _ = xyz
        return any(
            point_in_no_fly_zone(x, y, zone) for zone in self.config.no_fly_zones
        )

    def _goto(self, phase: Phase) -> None:
        if phase != self.phase:
            self.get_logger().info(f"{self.phase.name} -> {phase.name}")
            self.phase = phase
            self.phase_started = self.get_clock().now()

    def _phase_age_sec(self) -> float:
        return (self.get_clock().now() - self.phase_started).nanoseconds / 1e9

    def _pause(self, _request, response):
        if self.phase != Phase.PAUSED:
            self.previous_phase = self.phase
            self._goto(Phase.PAUSED)
        response.success = True
        response.message = "Mission paused; zero velocity is being published."
        return response

    def _resume(self, _request, response):
        if self.phase == Phase.PAUSED:
            self._goto(self.previous_phase)
        response.success = True
        response.message = "Mission resumed."
        return response

    def _land_now(self, _request, response):
        self._goto(Phase.LAND)
        response.success = True
        response.message = "Landing requested."
        return response

    def _abort(self, _request, response):
        self._goto(Phase.ABORTED)
        response.success = True
        response.message = (
            "Mission aborted; zero velocity is being published. "
            "Land manually or call land_now."
        )
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FlightTaskVelocityNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
