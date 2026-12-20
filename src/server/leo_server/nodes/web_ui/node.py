"""Operator pages. Input becomes ROS messages; the mode manager is the only mode owner."""

from __future__ import annotations

import argparse
import json
import threading
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.parameter import Parameter
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import String

from leo_protocol.console import http_url, server_ready_line, write
from leo_server.common.config import config_from_env
from leo_server.common.heartbeat import Heartbeat
from leo_server.nodes.mode_manager.modes import MODES
from leo_server.nodes.web_ui.app import UiState, create_app
from leo_server.nodes.web_ui.map_image import grid_png
from leo_server.nodes.web_ui.motion import LidarAcceleration

_LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class WebUi(Node):
    def __init__(self, config) -> None:
        super().__init__("web_ui")
        self._state = UiState(list(MODES), config.network["robot_ip"], float(config.web_ui["reply_timeout_sec"]))
        self._state.monitor_port = int(config.monitor["port"])
        self._lidar_accel = LidarAcceleration(config.odometry, config.geometry)
        self._heartbeat = Heartbeat(self)
        self._input_pub = self.create_publisher(String, "/teleop/input", 10)
        self._ip_pub = self.create_publisher(String, "/leo/robot_ip_set", 10)
        from rcl_interfaces.srv import SetParameters

        self._set_param_type = SetParameters
        self._mode_client = self.create_client(SetParameters, "/mode_manager/set_parameters")
        self.create_subscription(String, "/leo/mode", self._on_mode, _LATCHED)
        self.create_subscription(String, "/leo/robot_ip", self._on_robot_ip, _LATCHED)
        self.create_subscription(String, "/robot/status", self._on_robot_status, 10)
        self.create_subscription(String, "/leo/ui", self._on_ui, 10)
        self.create_subscription(String, "/leo/system_stats", self._on_stats, 10)
        self.create_subscription(CompressedImage, "/camera/image/compressed", self._on_image, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, 10)
        self.create_timer(1.0, self._heartbeat.tick)
        from leo_server.nodes.web_ui.calibration import Calibration
        calibration = Calibration(config.path, self._state)
        settings = self.create_publisher(String, "/leo/imu/settings", 1)
        calibration.publish_imu = lambda cfg: settings.publish(String(data=json.dumps(cfg)))
        self.create_subscription(String, "/leo/imu/data", calibration.receive_imu, 1)
        control = self.create_publisher(String, "/leo/calibration/control", 1)
        self.create_subscription(String, "/leo/calibration/feedback", calibration.receive, 1)
        self.create_timer(0.05, lambda: calibration.tick(control))
        self._camera_pub = self.create_publisher(String, "/leo/camera/settings", _LATCHED)
        app = create_app(self._state, self._publish, calibration, config.client["camera"], config)
        thread = threading.Thread(
            target=lambda: app.run(host=config.web_ui["host"], port=int(config.web_ui["port"]), threaded=True, use_reloader=False),
            name="web",
            daemon=True,
        )
        thread.start()
        host = str(config.web_ui["host"])
        port = int(config.web_ui["port"])
        self.get_logger().info(f"web ui on {host}:{port}")
        write(server_ready_line(http_url(host, port)))

    def _publish(self, kind: str, payload) -> None:
        if kind == "mode":
            if not self._mode_client.service_is_ready():
                return
            request = self._set_param_type.Request()
            request.parameters = [Parameter("mode", value=str(payload)).to_parameter_msg()]
            self._mode_client.call_async(request)
            return
        message = String()
        if kind == "camera":
            self._camera_pub.publish(String(data=json.dumps(payload)))
            return
        if kind == "input":
            message.data = json.dumps(payload)
            self._input_pub.publish(message)
            return
        if kind == "ip":
            ip = str(payload).strip()
            message.data = ip
            self._ip_pub.publish(message)
            with self._state.lock:
                self._state.robot_ip = ip

    def _on_robot_status(self, message: String) -> None:
        try:
            payload = json.loads(message.data)
        except json.JSONDecodeError:
            return
        if not isinstance(payload, dict):
            return
        age = payload.get("reply_age_sec")
        modules = payload.get("modules")
        if not isinstance(modules, dict):
            modules = {}
        self._state.note_reply(None if age is None else float(age), modules)

    def _on_robot_ip(self, message: String) -> None:
        ip = message.data.strip()
        if not ip:
            return
        with self._state.lock:
            self._state.robot_ip = ip

    def _on_mode(self, message: String) -> None:
        self._state.note_mode(message.data)

    def _on_ui(self, message: String) -> None:
        with self._state.lock:
            self._state.ui = json.loads(message.data)

    def _on_stats(self, message: String) -> None:
        with self._state.lock:
            self._state.stats = json.loads(message.data)

    def _on_image(self, message: CompressedImage) -> None:
        with self._state.lock:
            self._state.jpeg = bytes(message.data)

    def _on_scan(self, message: LaserScan) -> None:
        acceleration = self._lidar_accel.update(message)
        step = max(1, len(message.ranges) // 360)
        intensities = list(message.intensities)
        sampled = intensities[::step] if len(intensities) == len(message.ranges) else []
        with self._state.lock:
            if acceleration is not None:
                self._state.lidar_accel = (time.monotonic(), acceleration)
            self._state.scan = {
                "angle_min": float(message.angle_min),
                "angle_increment": float(message.angle_increment) * step,
                "range_min": float(message.range_min),
                "range_max": float(message.range_max),
                "ranges": [float(value) for value in message.ranges[::step]],
                "intensities": [float(value) for value in sampled],
            }

    def _on_map(self, message: OccupancyGrid) -> None:
        png = grid_png(int(message.info.width), int(message.info.height), list(message.data))
        with self._state.lock:
            self._state.map_png = png


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default=None)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = WebUi(config_from_env(args.config))
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
