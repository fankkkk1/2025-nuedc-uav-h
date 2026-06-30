from enum import Enum, auto
from pathlib import Path
import math
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml

from h_flight_task.mission import (
    MissionConfig,
    Waypoint,
    load_mission_config,
    waypoint_reached,
    yaw_to_quaternion,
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


class FlightTaskNode(Node):
    def __init__(self) -> None:
        super().__init__("h_flight_task")

        self.declare_parameter("mission_file", "")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("mavros_ns", "/mavros")
        self.declare_parameter("start_paused", False)
        self.declare_parameter("use_guided_mode", False)

        self.frame_id = self.get_parameter("frame_id").value
        self.mavros_ns = str(self.get_parameter("mavros_ns").value).rstrip("/")
        self.use_guided_mode = bool(self.get_parameter("use_guided_mode").value)
        self.config = self._load_config()

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        self.state_sub = self.create_subscription(
            State, f"{self.mavros_ns}/state", self._on_state, 10
        )
        self.pose_sub = self.create_subscription(
            PoseStamped, f"{self.mavros_ns}/local_position/pose", self._on_pose, qos
        )
        self.setpoint_pub = self.create_publisher(
            PoseStamped, f"{self.mavros_ns}/setpoint_position/local", 10
        )
        self.status_pub = self.create_publisher(String, "~/status", 10)

        self.arm_client = self.create_client(CommandBool, f"{self.mavros_ns}/cmd/arming")
        self.mode_client = self.create_client(SetMode, f"{self.mavros_ns}/set_mode")
        self.takeoff_client = self.create_client(CommandTOL, f"{self.mavros_ns}/cmd/takeoff")
        self.land_client = self.create_client(CommandTOL, f"{self.mavros_ns}/cmd/land")

        self.pause_srv = self.create_service(Trigger, "~/pause", self._pause)
        self.resume_srv = self.create_service(Trigger, "~/resume", self._resume)
        self.land_srv = self.create_service(Trigger, "~/land_now", self._land_now)
        self.abort_srv = self.create_service(Trigger, "~/abort", self._abort)

        self.state = State()
        self.current_pose: Optional[PoseStamped] = None
        self.phase = Phase.PAUSED if self.get_parameter("start_paused").value else Phase.WAIT_FCU
        self.previous_phase = Phase.WAIT_FCU
        self.active_wp_index = 0
        self.phase_started = self.get_clock().now()
        self.hold_started = None
        self.pending_mode = False
        self.pending_arm = False
        self.pending_takeoff = False
        self.pending_land = False

        timer_period = 1.0 / max(self.config.setpoint_rate_hz, 2.0)
        self.timer = self.create_timer(timer_period, self._tick)
        self.get_logger().info(
            f"Loaded {len(self.config.waypoints)} waypoints, "
            f"takeoff_altitude={self.config.takeoff_altitude:.2f} m"
        )

    def _load_config(self) -> MissionConfig:
        mission_file = str(self.get_parameter("mission_file").value)
        if not mission_file:
            raise RuntimeError("Set parameter 'mission_file' to a YAML mission file.")
        path = Path(mission_file).expanduser()
        if not path.exists():
            raise RuntimeError(f"Mission file does not exist: {path}")
        with path.open("r", encoding="utf-8") as f:
            return load_mission_config(yaml.safe_load(f))

    def _on_state(self, msg: State) -> None:
        self.state = msg

    def _on_pose(self, msg: PoseStamped) -> None:
        self.current_pose = msg

    def _tick(self) -> None:
        self._publish_active_setpoint()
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
        if self.state.connected and self.current_pose is not None:
            self._goto(Phase.WARMUP_SETPOINTS)

    def _warmup(self) -> None:
        if self._phase_age_sec() >= self.config.offboard_setpoint_warmup_sec:
            self._goto(Phase.SET_MODE)

    def _set_flight_mode(self) -> None:
        target_mode = "GUIDED" if self.use_guided_mode else "OFFBOARD"
        if self.state.mode == target_mode:
            self._goto(Phase.ARM)
            return
        if self.pending_mode or not self.mode_client.service_is_ready():
            return
        req = SetMode.Request()
        req.custom_mode = target_mode
        future = self.mode_client.call_async(req)
        future.add_done_callback(lambda _: setattr(self, "pending_mode", False))
        self.pending_mode = True

    def _arm(self) -> None:
        if self.state.armed:
            self._goto(Phase.TAKEOFF)
            return
        if self.pending_arm or not self.arm_client.service_is_ready():
            return
        req = CommandBool.Request()
        req.value = True
        future = self.arm_client.call_async(req)
        future.add_done_callback(lambda _: setattr(self, "pending_arm", False))
        self.pending_arm = True

    def _takeoff(self) -> None:
        target = self._takeoff_waypoint()
        if waypoint_reached(self._current_xyz(), target, self.config.acceptance_radius):
            self._goto(Phase.WAYPOINTS)
            return
        if self.use_guided_mode and not self.pending_takeoff and self.takeoff_client.service_is_ready():
            req = CommandTOL.Request()
            req.altitude = self.config.takeoff_altitude
            future = self.takeoff_client.call_async(req)
            future.add_done_callback(lambda _: setattr(self, "pending_takeoff", False))
            self.pending_takeoff = True

    def _run_waypoints(self) -> None:
        if self.active_wp_index >= len(self.config.waypoints):
            self._goto(Phase.LAND if self.config.auto_land_after_mission else Phase.DONE)
            return

        target = self.config.waypoints[self.active_wp_index]
        if not waypoint_reached(self._current_xyz(), target, self.config.acceptance_radius):
            self.hold_started = None
            return

        if self.hold_started is None:
            self.hold_started = self.get_clock().now()
            self.get_logger().info(f"Reached {target.name}, holding {target.hold_sec:.1f}s")
            return

        if (self.get_clock().now() - self.hold_started).nanoseconds / 1e9 >= target.hold_sec:
            self.active_wp_index += 1
            self.hold_started = None
            if self.active_wp_index < len(self.config.waypoints):
                self.get_logger().info(f"Next waypoint: {self.config.waypoints[self.active_wp_index].name}")

    def _land(self) -> None:
        if not self.state.armed:
            self._goto(Phase.DONE)
            return
        if self.pending_land or not self.land_client.service_is_ready():
            return
        req = CommandTOL.Request()
        future = self.land_client.call_async(req)
        future.add_done_callback(lambda _: setattr(self, "pending_land", False))
        self.pending_land = True

    def _publish_active_setpoint(self) -> None:
        wp = self._active_setpoint()
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.pose.position.x = wp.x
        msg.pose.position.y = wp.y
        msg.pose.position.z = wp.z
        qx, qy, qz, qw = yaw_to_quaternion(math.radians(wp.yaw_deg))
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        self.setpoint_pub.publish(msg)

    def _publish_status(self) -> None:
        wp = self._active_setpoint()
        msg = String()
        msg.data = f"phase={self.phase.name}, waypoint={wp.name}, index={self.active_wp_index}"
        self.status_pub.publish(msg)

    def _active_setpoint(self) -> Waypoint:
        if self.phase in (Phase.WAIT_FCU, Phase.WARMUP_SETPOINTS, Phase.SET_MODE, Phase.ARM, Phase.TAKEOFF):
            return self._takeoff_waypoint()
        if self.phase == Phase.LAND and self.current_pose is not None:
            xyz = self._current_xyz()
            return Waypoint("land_hold", xyz[0], xyz[1], max(0.1, xyz[2]), 0.0)
        if self.active_wp_index < len(self.config.waypoints):
            return self.config.waypoints[self.active_wp_index]
        return self.config.waypoints[-1]

    def _takeoff_waypoint(self) -> Waypoint:
        if self.config.waypoints:
            first = self.config.waypoints[0]
            return Waypoint("takeoff", first.x, first.y, self.config.takeoff_altitude, first.yaw_deg)
        return Waypoint("takeoff", 0.0, 0.0, self.config.takeoff_altitude, 0.0)

    def _current_xyz(self) -> Optional[tuple[float, float, float]]:
        if self.current_pose is None:
            return None
        p = self.current_pose.pose.position
        return (p.x, p.y, p.z)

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
        response.message = "Mission paused."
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
        response.message = "Mission aborted. Vehicle setpoints stopped changing; land manually or call land_now."
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FlightTaskNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
