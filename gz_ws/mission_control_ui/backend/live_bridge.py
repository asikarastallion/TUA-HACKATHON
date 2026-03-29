#!/usr/bin/env python3
import argparse
import asyncio
import base64
import json
import math
import threading
import time
from collections import deque
from io import BytesIO
from typing import Any, Deque, Dict, List, Optional, Tuple

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from PIL import Image
from rclpy.node import Node
from sensor_msgs.msg import Image as RosImage
from sensor_msgs.msg import Imu, LaserScan
from std_srvs.srv import Empty, Trigger
from tf2_msgs.msg import TFMessage
from rosgraph_msgs.msg import Clock
import websockets


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class RosMissionBridge(Node):
    def __init__(self) -> None:
        super().__init__("mission_ui_live_bridge")
        self.lock = threading.Lock()
        self.start_wall_time = time.time()

        self.mission_name = "Lunar Traverse Autonomy Validation"
        self.mission_state = "INITIALIZING"
        self.goal_status = "Idle"
        self.navigation_state = "Waiting"
        self.recovery_count = 0
        self.emergency_latched = False

        self.last_clock_time = 0.0
        self.last_map_time = 0.0
        self.last_odom_time = 0.0
        self.last_scan_time = 0.0
        self.last_imu_time = 0.0
        self.last_tf_time = 0.0
        self.last_plan_time = 0.0
        self.last_local_plan_time = 0.0
        self.last_nav_status_time = 0.0

        self.linear_speed = 0.0
        self.angular_speed = 0.0
        self.heading_deg = 0.0
        self.pose = {"x": 0.0, "y": 0.0, "z": 0.0}
        self.localization = "Converging"
        self.obstacle_warning = False

        self.map_image_url: str = ""
        self.map_meta: Optional[Dict[str, float]] = None
        self.map_coverage_pct = 0.0
        self.global_path: List[Dict[str, float]] = []
        self.local_path: List[Dict[str, float]] = []
        self.goal_pose: Optional[Dict[str, float]] = None

        self.camera_state: Dict[str, Dict[str, Any]] = {
            "front": {"topic": "/camera/front/image_raw", "streamUrl": "", "fps": 0.0, "latencyMs": 0.0, "last": 0.0, "status": "offline"},
            "left": {"topic": "/camera/left/image_raw", "streamUrl": "", "fps": 0.0, "latencyMs": 0.0, "last": 0.0, "status": "offline"},
            "right": {"topic": "/camera/right/image_raw", "streamUrl": "", "fps": 0.0, "latencyMs": 0.0, "last": 0.0, "status": "offline"},
            "rear": {"topic": "/camera/rear/image_raw", "streamUrl": "", "fps": 0.0, "latencyMs": 0.0, "last": 0.0, "status": "offline"},
            "top": {"topic": "/camera/top/image_raw", "streamUrl": "", "fps": 0.0, "latencyMs": 0.0, "last": 0.0, "status": "offline"},
        }

        self.events: Deque[Dict[str, str]] = deque(maxlen=180)
        self.last_event_time = 0.0
        self.append_event("info", "Mission UI bridge initialized.")
        self.append_event("warn", "Top camera feed unavailable: no subscriber mapped for /camera/top/image_raw.")

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        self.mission_start_client = self.create_client(Trigger, "/mission/start")
        self.mission_stop_client = self.create_client(Trigger, "/mission/stop")
        self.mission_reset_client = self.create_client(Trigger, "/mission/reset_navigation")
        self.mission_estop_client = self.create_client(Trigger, "/mission/emergency_stop")
        self.clear_local_client = self.create_client(Empty, "/local_costmap/clear_entirely_local_costmap")
        self.clear_global_client = self.create_client(Empty, "/global_costmap/clear_entirely_global_costmap")

        self.create_subscription(Clock, "/clock", self.on_clock, 20)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, 10)
        self.create_subscription(Odometry, "/odometry/filtered", self.on_odom, 20)
        self.create_subscription(LaserScan, "/scan", self.on_scan, 20)
        self.create_subscription(Imu, "/imu/data", self.on_imu, 20)
        self.create_subscription(TFMessage, "/tf", self.on_tf, 20)
        self.create_subscription(Path, "/plan", self.on_plan, 10)
        self.create_subscription(Path, "/local_plan", self.on_local_plan, 10)
        self.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status", self.on_nav_status, 10)

        self.create_subscription(RosImage, "/camera/front/image_raw", lambda msg: self.on_camera("front", msg), 5)
        self.create_subscription(RosImage, "/camera/left/image_raw", lambda msg: self.on_camera("left", msg), 5)
        self.create_subscription(RosImage, "/camera/right/image_raw", lambda msg: self.on_camera("right", msg), 5)
        self.create_subscription(RosImage, "/camera/rear/image_raw", lambda msg: self.on_camera("rear", msg), 5)

    def append_event(self, level: str, message: str) -> None:
        self.last_event_time = time.time()
        self.events.appendleft(
            {
                "id": f"evt-{int(time.time() * 1000)}-{len(self.events)}",
                "timestampIso": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                "level": level,
                "message": message,
            }
        )

    def health_from_age(self, age: float, healthy_s: float = 1.5, stale_s: float = 4.0) -> str:
        if age <= healthy_s:
            return "healthy"
        if age <= stale_s:
            return "stale"
        return "unavailable"

    def on_clock(self, _msg: Clock) -> None:
        self.last_clock_time = time.time()

    def on_imu(self, _msg: Imu) -> None:
        self.last_imu_time = time.time()

    def on_tf(self, _msg: TFMessage) -> None:
        self.last_tf_time = time.time()

    def on_scan(self, msg: LaserScan) -> None:
        self.last_scan_time = time.time()
        values = [v for v in msg.ranges if math.isfinite(v) and v > 0.01]
        if not values:
            return
        self.obstacle_warning = min(values) < 0.9

    def on_odom(self, msg: Odometry) -> None:
        self.last_odom_time = time.time()
        self.linear_speed = float(msg.twist.twist.linear.x)
        self.angular_speed = float(msg.twist.twist.angular.z)

        pose = msg.pose.pose
        self.pose = {
            "x": float(pose.position.x),
            "y": float(pose.position.y),
            "z": float(pose.position.z),
        }

        self.heading_deg = (math.degrees(yaw_from_quaternion(
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )) + 360.0) % 360.0

        cov = msg.pose.covariance
        quality = (cov[0] + cov[7] + cov[35]) / 3.0
        if quality < 0.1:
            self.localization = "Nominal"
        elif quality < 1.0:
            self.localization = "Converging"
        else:
            self.localization = "Uncertain"

    def on_plan(self, msg: Path) -> None:
        self.last_plan_time = time.time()
        pts = msg.poses
        if not pts:
            self.global_path = []
            self.goal_pose = None
            return

        step = max(1, len(pts) // 180)
        simplified = []
        for pose in pts[::step]:
            simplified.append({"x": float(pose.pose.position.x), "y": float(pose.pose.position.y)})
        self.global_path = simplified
        last = pts[-1].pose.position
        self.goal_pose = {"x": float(last.x), "y": float(last.y)}

    def on_local_plan(self, msg: Path) -> None:
        self.last_local_plan_time = time.time()
        pts = msg.poses
        if not pts:
            self.local_path = []
            return

        step = max(1, len(pts) // 120)
        simplified = []
        for pose in pts[::step]:
            simplified.append({"x": float(pose.pose.position.x), "y": float(pose.pose.position.y)})
        self.local_path = simplified

    def on_nav_status(self, msg: GoalStatusArray) -> None:
        self.last_nav_status_time = time.time()
        if not msg.status_list:
            return

        latest = msg.status_list[-1].status
        if latest in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING):
            if self.goal_status not in ("Planning", "Executing"):
                self.append_event("info", "Goal accepted. Navigation executing.")
            self.goal_status = "Executing"
            self.navigation_state = "Navigating"
        elif latest == GoalStatus.STATUS_SUCCEEDED:
            self.goal_status = "Reached"
            self.navigation_state = "Exploring"
            self.append_event("info", "Goal reached successfully.")
        elif latest in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED):
            self.goal_status = "Failed"
            self.navigation_state = "Recovering"
            self.recovery_count += 1
            self.append_event("warn", "Goal failed or canceled. Recovery cycle engaged.")

    def on_camera(self, camera_id: str, msg: RosImage) -> None:
        now = time.time()
        state = self.camera_state[camera_id]
        last = state["last"]

        if last > 0.0:
            dt = max(1e-3, now - last)
            state["fps"] = 1.0 / dt
        state["last"] = now

        if now - state.get("last_render", 0.0) < 0.25:
            return

        data_url = self.image_msg_to_data_url(msg)
        if data_url:
            state["streamUrl"] = data_url
            state["last_render"] = now

    def on_map(self, msg: OccupancyGrid) -> None:
        now = time.time()
        self.last_map_time = now

        info = msg.info
        total = len(msg.data)
        known = sum(1 for v in msg.data if v >= 0)
        self.map_coverage_pct = (100.0 * known / total) if total else 0.0

        self.map_meta = {
            "width": int(info.width),
            "height": int(info.height),
            "resolution": float(info.resolution),
            "originX": float(info.origin.position.x),
            "originY": float(info.origin.position.y),
        }

        if now - getattr(self, "_last_map_render", 0.0) < 0.8:
            return

        pixels = bytearray(total)
        for i, value in enumerate(msg.data):
            if value < 0:
                pixels[i] = 80
            elif value > 50:
                pixels[i] = 20
            else:
                pixels[i] = 235

        img = Image.frombytes("L", (info.width, info.height), bytes(pixels))
        img = img.transpose(Image.FLIP_TOP_BOTTOM)
        self.map_image_url = self.pil_to_data_url(img, "PNG")
        self._last_map_render = now

    def image_msg_to_data_url(self, msg: RosImage) -> Optional[str]:
        try:
            width = int(msg.width)
            height = int(msg.height)
            raw = bytes(msg.data)
            encoding = msg.encoding.lower()

            if encoding in ("rgb8", "8uc3"):
                img = Image.frombytes("RGB", (width, height), raw)
            elif encoding == "bgr8":
                img = Image.frombytes("RGB", (width, height), raw, "raw", "BGR")
            elif encoding == "rgba8":
                img = Image.frombytes("RGBA", (width, height), raw).convert("RGB")
            elif encoding == "bgra8":
                img = Image.frombytes("RGBA", (width, height), raw, "raw", "BGRA").convert("RGB")
            elif encoding == "mono8":
                img = Image.frombytes("L", (width, height), raw).convert("RGB")
            else:
                return None

            return self.pil_to_data_url(img, "JPEG")
        except Exception:
            return None

    def pil_to_data_url(self, img: Image.Image, fmt: str) -> str:
        buff = BytesIO()
        if fmt == "JPEG":
            img.save(buff, format=fmt, quality=68, optimize=True)
            mime = "image/jpeg"
        else:
            img.save(buff, format=fmt, optimize=True)
            mime = "image/png"
        encoded = base64.b64encode(buff.getvalue()).decode("ascii")
        return f"data:{mime};base64,{encoded}"

    def call_trigger_service(self, client, service_name: str) -> Tuple[bool, str]:
        if not client.wait_for_service(timeout_sec=1.0):
            return False, f"Service unavailable: {service_name}"

        future = client.call_async(Trigger.Request())
        done = threading.Event()

        def _set_done(_):
            done.set()

        future.add_done_callback(_set_done)
        if not done.wait(timeout=2.5):
            return False, f"Service timeout: {service_name}"

        try:
            result = future.result()
        except Exception as exc:
            return False, f"Service error ({service_name}): {exc}"

        return bool(result.success), str(result.message)

    def perform_command(self, command: str) -> Tuple[bool, str]:
        self.append_event("info", f"Command sent: {command}")

        if command == "start_autonomous_mission":
            ok, msg = self.call_trigger_service(self.mission_start_client, "/mission/start")
            if ok:
                self.mission_state = "AUTONOMOUS_RUNNING"
                self.navigation_state = "Exploring"
                self.goal_status = "Planning"
                self.emergency_latched = False
                self.append_event("info", f"Command acknowledged: {command} -> {msg}")
            else:
                self.append_event("error", f"Command failed: {command} -> {msg}")
            return ok, msg

        if command == "stop_autonomous_mission":
            ok, msg = self.call_trigger_service(self.mission_stop_client, "/mission/stop")
            if ok:
                self.mission_state = "READY"
                self.navigation_state = "Waiting"
                self.goal_status = "Idle"
                self.append_event("info", f"Command acknowledged: {command} -> {msg}")
            else:
                self.append_event("error", f"Command failed: {command} -> {msg}")
            return ok, msg

        if command == "reset_navigation":
            ok, msg = self.call_trigger_service(self.mission_reset_client, "/mission/reset_navigation")
            if not ok:
                if self.clear_local_client.wait_for_service(timeout_sec=0.5):
                    self.clear_local_client.call_async(Empty.Request())
                if self.clear_global_client.wait_for_service(timeout_sec=0.5):
                    self.clear_global_client.call_async(Empty.Request())
                fallback_msg = "Fallback reset executed via clear costmap services."
                self.append_event("warn", f"Command acknowledged (fallback): {command} -> {fallback_msg}")
                return True, fallback_msg

            self.mission_state = "RECOVERY"
            self.navigation_state = "Recovering"
            self.append_event("warn", "Recovery triggered by navigation reset command.")
            self.append_event("info", f"Command acknowledged: {command} -> {msg}")
            return ok, msg

        if command == "emergency_stop":
            ok, msg = self.call_trigger_service(self.mission_estop_client, "/mission/emergency_stop")
            if not ok:
                stop = Twist()
                for _ in range(6):
                    self.cmd_pub.publish(stop)
                    time.sleep(0.03)
                msg = "Mission emergency service unavailable; direct /cmd_vel halt issued."
                ok = True

            self.emergency_latched = True
            self.mission_state = "EMERGENCY_STOP"
            self.navigation_state = "Waiting"
            self.goal_status = "Failed"
            self.append_event("error", "Emergency stop triggered from UI command.")
            self.append_event("info", f"Command acknowledged: {command} -> {msg}")
            return ok, msg

        unsupported = f"Unsupported command: {command}"
        self.append_event("error", f"Command failed: {command} -> {unsupported}")
        return False, unsupported

    def build_snapshot(self) -> Dict[str, Any]:
        now = time.time()

        for state in self.camera_state.values():
            age = now - state["last"] if state["last"] > 0 else 1e9
            state["status"] = self.health_from_age(age)
            if age > 1.5:
                state["fps"] = 0.0

        cameras_payload = [
            {
                "id": "front",
                "label": "Front Camera",
                "topic": self.camera_state["front"]["topic"],
                "status": self.camera_state["front"]["status"],
                "fps": round(float(self.camera_state["front"]["fps"]), 1),
                "latencyMs": 0,
                "streamUrl": self.camera_state["front"]["streamUrl"],
                "unavailableReason": "No fresh data on /camera/front/image_raw" if self.camera_state["front"]["status"] == "unavailable" else "",
            },
            {
                "id": "left",
                "label": "Left Camera",
                "topic": self.camera_state["left"]["topic"],
                "status": self.camera_state["left"]["status"],
                "fps": round(float(self.camera_state["left"]["fps"]), 1),
                "latencyMs": 0,
                "streamUrl": self.camera_state["left"]["streamUrl"],
                "unavailableReason": "No fresh data on /camera/left/image_raw" if self.camera_state["left"]["status"] == "unavailable" else "",
            },
            {
                "id": "right",
                "label": "Right Camera",
                "topic": self.camera_state["right"]["topic"],
                "status": self.camera_state["right"]["status"],
                "fps": round(float(self.camera_state["right"]["fps"]), 1),
                "latencyMs": 0,
                "streamUrl": self.camera_state["right"]["streamUrl"],
                "unavailableReason": "No fresh data on /camera/right/image_raw" if self.camera_state["right"]["status"] == "unavailable" else "",
            },
            {
                "id": "rear",
                "label": "Rear Camera",
                "topic": self.camera_state["rear"]["topic"],
                "status": self.camera_state["rear"]["status"],
                "fps": round(float(self.camera_state["rear"]["fps"]), 1),
                "latencyMs": 0,
                "streamUrl": self.camera_state["rear"]["streamUrl"],
                "unavailableReason": "No fresh data on /camera/rear/image_raw" if self.camera_state["rear"]["status"] == "unavailable" else "",
            },
            {
                "id": "top",
                "label": "Top Camera",
                "topic": self.camera_state["top"]["topic"],
                "status": self.camera_state["top"]["status"],
                "fps": 0,
                "latencyMs": 0,
                "streamUrl": "",
                "unavailableReason": "No publisher mapped for /camera/top/image_raw",
            },
        ]

        camera_states = [c["status"] for c in cameras_payload]
        if all(s == "healthy" for s in camera_states):
            camera_summary = "healthy"
        elif any(s in ("healthy", "stale") for s in camera_states):
            camera_summary = "stale"
        else:
            camera_summary = "unavailable"

        nav_age = min(now - self.last_nav_status_time if self.last_nav_status_time else 1e9, now - self.last_plan_time if self.last_plan_time else 1e9)
        map_health = self.health_from_age(now - self.last_map_time if self.last_map_time else 1e9, healthy_s=2.5, stale_s=7.0)

        if self.emergency_latched:
            mission_state = "EMERGENCY_STOP"
        elif self.goal_status in ("Executing", "Planning"):
            mission_state = "AUTONOMOUS_RUNNING"
        elif self.mission_state == "RECOVERY":
            mission_state = "RECOVERY"
        else:
            mission_state = self.mission_state if self.mission_state != "INITIALIZING" else "READY"

        return {
            "missionName": self.mission_name,
            "missionState": mission_state,
            "uptimeSec": int(now - self.start_wall_time),
            "missionClockSec": int(now - self.start_wall_time),
            "lastUpdateIso": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            "cameras": cameras_payload,
            "health": {
                "ros2": "healthy",
                "gazebo": self.health_from_age(now - self.last_clock_time if self.last_clock_time else 1e9, healthy_s=1.5, stale_s=5.0),
                "map": map_health,
                "nav2": self.health_from_age(nav_age, healthy_s=2.0, stale_s=6.0),
                "odom": self.health_from_age(now - self.last_odom_time if self.last_odom_time else 1e9, healthy_s=1.5, stale_s=5.0),
                "plan": self.health_from_age(now - self.last_plan_time if self.last_plan_time else 1e9, healthy_s=2.0, stale_s=6.0),
                "localPlan": self.health_from_age(now - self.last_local_plan_time if self.last_local_plan_time else 1e9, healthy_s=2.0, stale_s=6.0),
                "events": self.health_from_age(now - self.last_event_time if self.last_event_time else 1e9, healthy_s=20.0, stale_s=90.0),
                "ekf": self.health_from_age(now - self.last_odom_time if self.last_odom_time else 1e9),
                "sensors": self.health_from_age(min(now - self.last_scan_time if self.last_scan_time else 1e9, now - self.last_imu_time if self.last_imu_time else 1e9), healthy_s=1.0, stale_s=4.0),
                "tf": self.health_from_age(now - self.last_tf_time if self.last_tf_time else 1e9),
                "cameras": camera_summary,
            },
            "telemetry": {
                "linearSpeed": self.linear_speed,
                "angularSpeed": self.angular_speed,
                "headingDeg": self.heading_deg,
                "pose": self.pose,
                "localization": self.localization,
                "goalStatus": self.goal_status,
                "navigationState": self.navigation_state,
                "recoveryCount": self.recovery_count,
                "obstacleWarning": self.obstacle_warning,
            },
            "map": {
                "status": map_health,
                "sourceLabel": "ROS OccupancyGrid + Path Overlay",
                "streamUrl": "",
                "mapImageUrl": self.map_image_url,
                "mapMeta": self.map_meta,
                "robotPose": {"x": self.pose["x"], "y": self.pose["y"]},
                "globalPath": self.global_path,
                "localPath": self.local_path,
                "goalPose": self.goal_pose,
                "mapCoveragePct": self.map_coverage_pct,
                "globalPathReady": len(self.global_path) > 1,
                "localPathReady": len(self.local_path) > 1,
                "goalVisible": self.goal_pose is not None,
            },
            "events": list(self.events),
        }


class MissionBridgeServer:
    def __init__(self, node: RosMissionBridge, host: str, port: int):
        self.node = node
        self.host = host
        self.port = port
        self.clients = set()
        self._broadcast_task: Optional[asyncio.Task] = None

    async def ws_handler(self, websocket):
        self.clients.add(websocket)
        try:
            await websocket.send(json.dumps({"type": "snapshot", "payload": self.node.build_snapshot()}))
            async for message in websocket:
                await self.handle_message(websocket, message)
        finally:
            self.clients.discard(websocket)

    async def handle_message(self, websocket, message: str) -> None:
        try:
            payload = json.loads(message)
        except json.JSONDecodeError:
            return

        if payload.get("type") != "command":
            return

        command = str(payload.get("command", ""))
        request_id = str(payload.get("requestId", ""))
        ok, detail = await asyncio.to_thread(self.node.perform_command, command)
        await websocket.send(
            json.dumps(
                {
                    "type": "command_result",
                    "command": command,
                    "requestId": request_id,
                    "ok": ok,
                    "detail": detail,
                }
            )
        )

    async def broadcast_loop(self):
        while True:
            if self.clients:
                snapshot_msg = json.dumps({"type": "snapshot", "payload": self.node.build_snapshot()})
                closed = []
                for client in list(self.clients):
                    try:
                        await client.send(snapshot_msg)
                    except Exception:
                        closed.append(client)
                for client in closed:
                    self.clients.discard(client)
            await asyncio.sleep(0.5)

    async def run(self):
        async with websockets.serve(self.ws_handler, self.host, self.port, max_size=8_000_000):
            self.node.get_logger().info(f"Mission UI live bridge websocket listening on ws://{self.host}:{self.port}")
            self._broadcast_task = asyncio.create_task(self.broadcast_loop())
            await asyncio.Future()


def main() -> None:
    parser = argparse.ArgumentParser(description="Mission Control UI live ROS bridge")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()

    rclpy.init()
    node = RosMissionBridge()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    server = MissionBridgeServer(node=node, host=args.host, port=args.port)

    try:
        asyncio.run(server.run())
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
