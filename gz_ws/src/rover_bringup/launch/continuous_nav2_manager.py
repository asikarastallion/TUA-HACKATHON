#!/usr/bin/env python3
import math
import random
import signal
from dataclasses import dataclass
from typing import List, Optional, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from std_srvs.srv import Empty


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def roll_pitch_yaw_from_quaternion(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    yaw = yaw_from_quaternion(x, y, z, w)
    return roll, pitch, yaw


@dataclass
class MapStats:
    known_cells: int
    free_cells: int
    occupied_cells: int
    known_ratio: float


class ContinuousNav2Manager(Node):
    def __init__(self) -> None:
        super().__init__("continuous_nav2_manager")

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.map_sub = self.create_subscription(OccupancyGrid, "/map", self.on_map, 10)
        self.odom_sub = self.create_subscription(Odometry, "/odometry/filtered", self.on_odom, 20)
        self.scan_sub = self.create_subscription(LaserScan, "/scan", self.on_scan, 20)

        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.clear_local_client = self.create_client(Empty, "/local_costmap/clear_entirely_local_costmap")
        self.clear_global_client = self.create_client(Empty, "/global_costmap/clear_entirely_global_costmap")

        self.start_srv = self.create_service(Trigger, "/mission/start", self.on_start_mission)
        self.stop_srv = self.create_service(Trigger, "/mission/stop", self.on_stop_mission)
        self.reset_srv = self.create_service(Trigger, "/mission/reset_navigation", self.on_reset_navigation)
        self.estop_srv = self.create_service(Trigger, "/mission/emergency_stop", self.on_emergency_stop)

        self.control_timer = self.create_timer(0.05, self.on_control_tick)
        self.status_timer = self.create_timer(2.0, self.on_status_tick)

        self.map_msg: Optional[OccupancyGrid] = None
        self.odom_msg: Optional[Odometry] = None
        self.scan_msg: Optional[LaserScan] = None

        self.state = "EXPLORE"
        self.goal_active = False
        self.current_goal_handle = None
        self.goal_sent_sec = 0.0
        self.last_progress_sec = self.now_sec()
        self.last_distance_remaining = float("inf")
        self.goal_start_time = self.get_clock().now()
        self.last_goal_pose: Optional[Tuple[float, float]] = None
        self.last_feedback_log_sec = 0
        self.consecutive_failures = 0
        self.goal_successes = 0
        self.goal_failures = 0
        self.latest_recoveries = 0
        self.explore_started_at = self.get_clock().now()
        self.explore_phase_sign = 1.0
        self.recovery_explore_until_sec = 0.0
        self.last_server_warn_sec = 0
        self.next_goal_earliest_sec = self.now_sec()
        self.autonomy_enabled = True
        self.emergency_stop_latched = False
        self.avoidance_active = False
        self.avoidance_until_sec = 0.0
        self.avoidance_turn_sign = 1.0
        self.avoidance_stop_issued = False
        self.escape_reverse_until_sec = 0.0
        self.escape_turn_until_sec = 0.0
        self.escape_turn_sign = 1.0
        self.tip_recovery_until_sec = 0.0
        self.last_tip_warn_sec = 0

        self.get_logger().info("continuous_nav2_manager started (untimed).")

    def on_start_mission(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        self.emergency_stop_latched = False
        self.autonomy_enabled = True
        self.state = "EXPLORE"
        response.success = True
        response.message = "Autonomous mission started."
        self.get_logger().info(response.message)
        return response

    def on_stop_mission(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        self.autonomy_enabled = False
        self.cancel_active_goal("mission stop")
        self.stop_robot()
        self.state = "EXPLORE"
        response.success = True
        response.message = "Autonomous mission stopped."
        self.get_logger().warn(response.message)
        return response

    def on_reset_navigation(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        self.cancel_active_goal("navigation reset")
        self.request_costmap_clear()
        self.recovery_explore_until_sec = self.now_sec() + 10.0
        self.state = "EXPLORE"
        self.consecutive_failures = 0
        self.next_goal_earliest_sec = self.now_sec() + 2.0
        response.success = True
        response.message = "Navigation state reset and costmaps clear requested."
        self.get_logger().warn(response.message)
        return response

    def on_emergency_stop(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        self.emergency_stop_latched = True
        self.autonomy_enabled = False
        self.cancel_active_goal("emergency stop")
        self.stop_robot()
        response.success = True
        response.message = "Emergency stop latched. Motion is halted."
        self.get_logger().error(response.message)
        return response

    def graceful_stop(self, reason: str) -> None:
        self.get_logger().warn(f"Graceful stop requested: {reason}")
        try:
            self.cancel_active_goal("shutdown")
        except Exception:
            pass
        self.stop_robot()

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def on_map(self, msg: OccupancyGrid) -> None:
        self.map_msg = msg

    def on_odom(self, msg: Odometry) -> None:
        self.odom_msg = msg

    def on_scan(self, msg: LaserScan) -> None:
        self.scan_msg = msg

    def map_stats(self) -> Optional[MapStats]:
        if self.map_msg is None:
            return None

        data = self.map_msg.data
        total = len(data)
        known = 0
        free = 0
        occupied = 0
        for v in data:
            if v >= 0:
                known += 1
                if v == 0:
                    free += 1
                elif v > 50:
                    occupied += 1

        known_ratio = float(known) / float(total) if total > 0 else 0.0
        return MapStats(known_cells=known, free_cells=free, occupied_cells=occupied, known_ratio=known_ratio)

    def map_ready_for_nav(self) -> bool:
        stats = self.map_stats()
        if stats is None:
            return False
        return stats.free_cells >= 2800 and stats.known_ratio >= 0.08

    def robot_pose_xy_yaw(self) -> Optional[Tuple[float, float, float]]:
        if self.odom_msg is None:
            return None
        p = self.odom_msg.pose.pose.position
        q = self.odom_msg.pose.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        return p.x, p.y, yaw

    def robot_roll_pitch(self) -> Optional[Tuple[float, float]]:
        if self.odom_msg is None:
            return None
        q = self.odom_msg.pose.pose.orientation
        roll, pitch, _ = roll_pitch_yaw_from_quaternion(q.x, q.y, q.z, q.w)
        return roll, pitch

    def tip_hazard_active(self) -> bool:
        rp = self.robot_roll_pitch()
        if rp is None:
            return False

        roll, pitch = rp
        roll_deg = abs(math.degrees(roll))
        pitch_deg = abs(math.degrees(pitch))

        # Front lift and lateral tipping are both treated as hazards.
        if pitch_deg > 16.0 or roll_deg > 20.0:
            now_int = int(self.now_sec())
            if now_int != self.last_tip_warn_sec:
                self.last_tip_warn_sec = now_int
                self.get_logger().warn(
                    "TIP_HAZARD roll=%.1fdeg pitch=%.1fdeg -> stabilizing" % (roll_deg, pitch_deg)
                )
            self.tip_recovery_until_sec = self.now_sec() + 1.2
            return True

        return self.now_sec() < self.tip_recovery_until_sec

    def ahead_clearance(self) -> float:
        if self.scan_msg is None or not self.scan_msg.ranges:
            return 100.0

        ranges = self.scan_msg.ranges
        n = len(ranges)
        if n < 10:
            return min(ranges)

        center = n // 2
        width = max(6, n // 18)
        window = ranges[max(0, center - width):min(n, center + width + 1)]
        valid = [r for r in window if math.isfinite(r) and r > 0.01]
        if not valid:
            return 100.0
        return min(valid)

    def side_clearance(self, left: bool) -> float:
        if self.scan_msg is None or not self.scan_msg.ranges:
            return 100.0

        ranges = self.scan_msg.ranges
        n = len(ranges)
        if n < 10:
            return 100.0

        half = n // 2
        if left:
            window = ranges[min(n - 1, half + 5):min(n, half + n // 6)]
        else:
            window = ranges[max(0, half - n // 6):max(0, half - 5)]
        valid = [r for r in window if math.isfinite(r) and r > 0.01]
        if not valid:
            return 100.0
        return min(valid)

    def publish_cmd(self, lin_x: float, ang_z: float) -> None:
        twist = Twist()
        twist.linear.x = float(lin_x)
        twist.angular.z = float(ang_z)
        self.cmd_pub.publish(twist)

    def stop_robot(self) -> None:
        try:
            self.publish_cmd(0.0, 0.0)
        except Exception:
            pass

    def perform_exploration_step(self) -> None:
        t = self.now_sec() - (self.explore_started_at.nanoseconds / 1e9)
        now = self.now_sec()

        if self.tip_hazard_active():
            # Pull back slightly and stop yawing while the chassis settles.
            self.publish_cmd(-0.30, 0.0)
            return

        front = self.ahead_clearance()

        if now < self.escape_turn_until_sec:
            self.publish_cmd(0.0, 0.70 * self.escape_turn_sign)
            return

        if now < self.escape_reverse_until_sec:
            self.publish_cmd(-0.45, 0.15 * self.escape_turn_sign)
            return

        if front < 0.55:
            left = self.side_clearance(left=True)
            right = self.side_clearance(left=False)
            self.escape_turn_sign = 1.0 if left > right else -1.0
            self.escape_reverse_until_sec = now + 0.8
            self.escape_turn_until_sec = self.escape_reverse_until_sec + 1.2
            self.avoidance_active = False
            self.avoidance_stop_issued = False
            self.publish_cmd(-0.45, 0.15 * self.escape_turn_sign)
            self.get_logger().warn(
                "OBSTACLE_TOO_CLOSE reverse_turn_escape dir=%s front=%.2f"
                % ("left" if self.escape_turn_sign > 0 else "right", front)
            )
            return

        # Discrete obstacle response: stop -> turn -> continue at max forward speed.
        if self.avoidance_active:
            if front > 1.25 and now >= self.avoidance_until_sec:
                self.avoidance_active = False
                self.avoidance_stop_issued = False
                self.get_logger().info("OBSTACLE_CLEAR continue fast")
            else:
                self.publish_cmd(0.0, 0.55 * self.avoidance_turn_sign)
                return

        if front < 0.95:
            left = self.side_clearance(left=True)
            right = self.side_clearance(left=False)
            self.avoidance_turn_sign = 1.0 if left > right else -1.0

            if not self.avoidance_stop_issued:
                self.publish_cmd(0.0, 0.0)
                self.avoidance_stop_issued = True
                self.avoidance_active = True
                self.avoidance_until_sec = now + 1.2
                self.get_logger().warn(
                    "OBSTACLE_FRONT stop_then_turn dir=%s front=%.2f"
                    % ("left" if self.avoidance_turn_sign > 0 else "right", front)
                )
            else:
                self.publish_cmd(0.0, 0.55 * self.avoidance_turn_sign)
            return

        self.avoidance_stop_issued = False

        # Keep throttle visually continuous in exploration: mostly constant forward speed
        # with a mild steering bias to avoid looking "on-off".
        cycle = int(t) % 40
        if cycle == 0:
            self.explore_phase_sign *= -1.0

        steer_bias = 0.08 * self.explore_phase_sign
        self.publish_cmd(1.20, steer_bias)

    def world_to_grid(self, x: float, y: float) -> Optional[Tuple[int, int]]:
        if self.map_msg is None:
            return None
        info = self.map_msg.info
        gx = int((x - info.origin.position.x) / info.resolution)
        gy = int((y - info.origin.position.y) / info.resolution)
        if gx < 0 or gy < 0 or gx >= info.width or gy >= info.height:
            return None
        return gx, gy

    def grid_to_world(self, gx: int, gy: int) -> Optional[Tuple[float, float]]:
        if self.map_msg is None:
            return None
        info = self.map_msg.info
        x = info.origin.position.x + (gx + 0.5) * info.resolution
        y = info.origin.position.y + (gy + 0.5) * info.resolution
        return x, y

    def is_goal_cell_safe(self, gx: int, gy: int, radius_cells: int = 5) -> bool:
        if self.map_msg is None:
            return False
        info = self.map_msg.info
        data = self.map_msg.data

        if gx < radius_cells or gy < radius_cells:
            return False
        if gx >= info.width - radius_cells or gy >= info.height - radius_cells:
            return False

        unknown_limit = 3
        unknown_count = 0
        for iy in range(gy - radius_cells, gy + radius_cells + 1):
            row = iy * info.width
            for ix in range(gx - radius_cells, gx + radius_cells + 1):
                v = data[row + ix]
                if v < 0:
                    unknown_count += 1
                    if unknown_count > unknown_limit:
                        return False
                elif v > 35:
                    return False

        center_v = data[gy * info.width + gx]
        return center_v == 0

    def line_path_is_likely_free(self, x0: float, y0: float, x1: float, y1: float) -> bool:
        if self.map_msg is None:
            return False

        info = self.map_msg.info
        data = self.map_msg.data
        dist = math.hypot(x1 - x0, y1 - y0)
        if dist < 0.2:
            return True

        step = max(0.12, info.resolution * 2.0)
        n = max(2, int(dist / step))
        for i in range(n + 1):
            a = float(i) / float(n)
            x = x0 + (x1 - x0) * a
            y = y0 + (y1 - y0) * a
            g = self.world_to_grid(x, y)
            if g is None:
                return False
            gx, gy = g
            v = data[gy * info.width + gx]
            if v < 0 or v > 35:
                return False
        return True

    def pick_navigation_goal(self) -> Optional[Tuple[float, float]]:
        if self.map_msg is None:
            return None

        pose = self.robot_pose_xy_yaw()
        if pose is None:
            return None
        rx, ry, _ = pose
        robot_grid = self.world_to_grid(rx, ry)
        if robot_grid is None:
            return None

        info = self.map_msg.info
        data = self.map_msg.data

        min_dist = 0.8
        max_dist = 3.2
        if self.consecutive_failures > 0:
            max_dist = max(1.4, 2.8 - 0.3 * self.consecutive_failures)

        candidates: List[Tuple[float, float, float]] = []
        sample_count = 260
        for _ in range(sample_count):
            gx = random.randint(6, info.width - 7)
            gy = random.randint(6, info.height - 7)

            idx = gy * info.width + gx
            if data[idx] != 0:
                continue
            if not self.is_goal_cell_safe(gx, gy, radius_cells=4):
                continue

            world = self.grid_to_world(gx, gy)
            if world is None:
                continue
            x, y = world
            dist = math.hypot(x - rx, y - ry)
            if dist < min_dist or dist > max_dist:
                continue
            if not self.line_path_is_likely_free(rx, ry, x, y):
                continue
            candidates.append((x, y, dist))

        if not candidates:
            return None

        candidates.sort(key=lambda c: c[2], reverse=True)
        best = candidates[0]
        return best[0], best[1]

    def send_goal(self, x: float, y: float) -> None:
        if not self.nav_client.wait_for_server(timeout_sec=0.2):
            now_int = int(self.now_sec())
            if now_int != self.last_server_warn_sec:
                self.last_server_warn_sec = now_int
                self.get_logger().warn("navigate_to_pose action server not ready yet.")
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.orientation.w = 1.0

        self.goal_active = True
        self.goal_sent_sec = self.now_sec()
        self.last_progress_sec = self.goal_sent_sec
        self.last_distance_remaining = float("inf")
        self.goal_start_time = self.get_clock().now()
        self.last_goal_pose = (x, y)
        self.latest_recoveries = 0

        self.get_logger().info(f"NAV_GOAL sent x={x:.2f}, y={y:.2f}, failures={self.consecutive_failures}")
        send_future = self.nav_client.send_goal_async(goal_msg, feedback_callback=self.on_goal_feedback)
        send_future.add_done_callback(self.on_goal_response)

    def on_goal_feedback(self, feedback_msg) -> None:
        feedback = feedback_msg.feedback
        self.latest_recoveries = int(feedback.number_of_recoveries)
        dist = float(feedback.distance_remaining)

        if dist + 0.12 < self.last_distance_remaining:
            self.last_progress_sec = self.now_sec()
        self.last_distance_remaining = dist

        now_int = int(self.now_sec())
        if now_int != self.last_feedback_log_sec:
            self.last_feedback_log_sec = now_int
            self.get_logger().info(
                "NAV_FEEDBACK distance_remaining=%.2f m, recoveries=%d"
                % (dist, self.latest_recoveries)
            )

    def on_goal_response(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn("NAV_GOAL rejected")
            self.goal_active = False
            self.current_goal_handle = None
            self.goal_failures += 1
            self.consecutive_failures += 1
            return

        self.current_goal_handle = goal_handle

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.on_goal_result)

    def on_goal_result(self, future) -> None:
        result = future.result()
        status = result.status

        self.goal_active = False
        self.current_goal_handle = None
        self.stop_robot()

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.goal_successes += 1
            self.consecutive_failures = 0
            self.next_goal_earliest_sec = self.now_sec() + 1.5
            self.get_logger().info("NAV_RESULT SUCCEEDED")
        else:
            self.goal_failures += 1
            self.consecutive_failures += 1
            self.next_goal_earliest_sec = self.now_sec() + 5.0
            self.get_logger().warn(
                f"NAV_RESULT FAILED status={status}, recoveries={self.latest_recoveries}, consecutive_failures={self.consecutive_failures}"
            )
            self.request_costmap_clear()

            if self.consecutive_failures >= 3:
                self.recovery_explore_until_sec = self.now_sec() + 40.0
                self.state = "EXPLORE"
                self.get_logger().warn("Entering recovery exploration cooldown for 40s.")

    def cancel_active_goal(self, reason: str) -> None:
        if not self.goal_active or self.current_goal_handle is None:
            return

        self.get_logger().warn(f"Cancelling stuck goal: {reason}")
        self.current_goal_handle.cancel_goal_async()
        self.goal_active = False
        self.current_goal_handle = None
        self.goal_failures += 1
        self.consecutive_failures += 1
        self.next_goal_earliest_sec = self.now_sec() + 6.0
        self.request_costmap_clear()
        self.recovery_explore_until_sec = self.now_sec() + 20.0
        self.state = "EXPLORE"
        self.stop_robot()

    def request_costmap_clear(self) -> None:
        if self.clear_local_client.wait_for_service(timeout_sec=0.2):
            self.clear_local_client.call_async(Empty.Request())
        if self.clear_global_client.wait_for_service(timeout_sec=0.2):
            self.clear_global_client.call_async(Empty.Request())

    def on_control_tick(self) -> None:
        if self.map_msg is None or self.odom_msg is None:
            return

        if self.emergency_stop_latched:
            self.stop_robot()
            return

        if not self.autonomy_enabled:
            self.stop_robot()
            return

        map_ready = self.map_ready_for_nav()
        now = self.now_sec()

        if self.tip_hazard_active():
            self.stop_robot()
            self.state = "EXPLORE"
            return

        if now < self.recovery_explore_until_sec:
            self.state = "EXPLORE"

        if self.goal_active:
            now = self.now_sec()
            if self.latest_recoveries >= 8:
                self.cancel_active_goal("high recoveries")
                return
            if now - self.goal_sent_sec > 120.0:
                self.cancel_active_goal("goal timeout")
                return
            if now - self.last_progress_sec > 45.0:
                self.cancel_active_goal("no progress")
                return
            self.state = "NAVIGATE"
            return

        if not map_ready:
            self.state = "EXPLORE"
        else:
            if self.state != "NAVIGATE":
                self.state = "NAVIGATE"

        if self.state == "EXPLORE":
            self.perform_exploration_step()
            return

        if self.now_sec() < self.next_goal_earliest_sec:
            self.perform_exploration_step()
            return

        goal = self.pick_navigation_goal()
        if goal is None:
            self.get_logger().warn("No valid in-bounds goal found, continuing exploration.")
            self.state = "EXPLORE"
            self.perform_exploration_step()
            return

        self.send_goal(goal[0], goal[1])

    def on_status_tick(self) -> None:
        stats = self.map_stats()
        if stats is None:
            return
        self.get_logger().info(
            "STATUS state=%s map_free=%d map_known_ratio=%.3f success=%d fail=%d recoveries=%d"
            % (
                self.state,
                stats.free_cells,
                stats.known_ratio,
                self.goal_successes,
                self.goal_failures,
                self.latest_recoveries,
            )
        )


def main() -> None:
    rclpy.init()
    node = ContinuousNav2Manager()

    def _signal_handler(signum, _frame):
        node.graceful_stop(f"signal {signum}")
        if rclpy.ok():
            rclpy.shutdown()

    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.graceful_stop("finalize")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
