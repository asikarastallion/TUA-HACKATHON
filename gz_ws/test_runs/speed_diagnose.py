#!/usr/bin/env python3
import time
from statistics import median

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterType
from rclpy.node import Node
from rclpy.parameter_client import AsyncParameterClient
from std_srvs.srv import Trigger

DURATION_SEC = 90.0


class SpeedDiagnose(Node):
    def __init__(self) -> None:
        super().__init__("speed_diagnose")
        self.cmd_nav = []
        self.cmd = []
        self.odom = []

        self.create_subscription(Twist, "/cmd_vel_nav", self._on_cmd_nav, 20)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 20)
        self.create_subscription(Odometry, "/odometry/filtered", self._on_odom, 20)

        self.start_cli = self.create_client(Trigger, "/mission/start")

    def _on_cmd_nav(self, msg: Twist) -> None:
        self.cmd_nav.append((float(msg.linear.x), float(msg.angular.z)))

    def _on_cmd(self, msg: Twist) -> None:
        self.cmd.append((float(msg.linear.x), float(msg.angular.z)))

    def _on_odom(self, msg: Odometry) -> None:
        tw = msg.twist.twist
        self.odom.append((float(tw.linear.x), float(tw.angular.z)))


def summarize(samples):
    if not samples:
        return None

    lin = [x for x, _ in samples]
    ang = [z for _, z in samples]
    lin_abs = sorted(abs(v) for v in lin)
    ang_abs = sorted(abs(v) for v in ang)
    p95_i = int(0.95 * (len(samples) - 1))

    return {
        "count": len(samples),
        "lin_typ_p95": lin_abs[p95_i],
        "lin_median_abs": median(abs(v) for v in lin),
        "lin_max": max(lin),
        "lin_min": min(lin),
        "ang_typ_p95": ang_abs[p95_i],
        "ang_median_abs": median(abs(v) for v in ang),
        "ang_max": max(ang),
        "ang_min": min(ang),
    }


def wait_future(node: Node, future, timeout_sec: float):
    start = time.time()
    while rclpy.ok() and not future.done() and (time.time() - start) < timeout_sec:
        rclpy.spin_once(node, timeout_sec=0.1)


def read_params(node: Node, target_node: str, names):
    client = AsyncParameterClient(node, target_node)
    if not client.wait_for_services(timeout_sec=3.0):
        return {n: "UNAVAILABLE" for n in names}

    future = client.get_parameters(names)
    wait_future(node, future, 5.0)
    if not future.done() or future.exception() is not None:
        return {n: "ERROR" for n in names}

    out = {}
    response = future.result()
    values = response.values if hasattr(response, "values") else response

    def decode_param_value(p):
        if p.type == ParameterType.PARAMETER_BOOL:
            return p.bool_value
        if p.type == ParameterType.PARAMETER_INTEGER:
            return p.integer_value
        if p.type == ParameterType.PARAMETER_DOUBLE:
            return p.double_value
        if p.type == ParameterType.PARAMETER_STRING:
            return p.string_value
        if p.type == ParameterType.PARAMETER_BYTE_ARRAY:
            return list(p.byte_array_value)
        if p.type == ParameterType.PARAMETER_BOOL_ARRAY:
            return list(p.bool_array_value)
        if p.type == ParameterType.PARAMETER_INTEGER_ARRAY:
            return list(p.integer_array_value)
        if p.type == ParameterType.PARAMETER_DOUBLE_ARRAY:
            return list(p.double_array_value)
        if p.type == ParameterType.PARAMETER_STRING_ARRAY:
            return list(p.string_array_value)
        return None

    for name, p in zip(names, values):
        out[name] = decode_param_value(p)
    return out


def print_summary(name: str, samples):
    s = summarize(samples)
    if s is None:
        print(f"{name}: NO_SAMPLES")
        return

    print(
        f"{name}: "
        f"count={s['count']} "
        f"lin_typ_p95={s['lin_typ_p95']:.3f} "
        f"lin_median_abs={s['lin_median_abs']:.3f} "
        f"lin_min={s['lin_min']:.3f} lin_max={s['lin_max']:.3f} "
        f"ang_typ_p95={s['ang_typ_p95']:.3f} "
        f"ang_median_abs={s['ang_median_abs']:.3f} "
        f"ang_min={s['ang_min']:.3f} ang_max={s['ang_max']:.3f}"
    )


def classify_cmd_state(lin_x: float, ang_z: float) -> str:
    if abs(lin_x) < 0.03 and abs(ang_z) < 0.08:
        return "S"  # stop
    if abs(lin_x) < 0.10 and abs(ang_z) >= 0.35:
        return "T"  # turn in place
    if lin_x >= 1.5:
        return "F"  # fast forward
    return "O"  # other


def count_stop_turn_fast_sequences(samples) -> int:
    states = [classify_cmd_state(x, z) for x, z in samples]
    count = 0
    i = 0
    n = len(states)
    while i < n:
        if states[i] != "S":
            i += 1
            continue

        j = i + 1
        while j < n and states[j] == "S":
            j += 1
        if j >= n or states[j] != "T":
            i = j
            continue

        k = j + 1
        while k < n and states[k] == "T":
            k += 1
        if k < n and states[k] == "F":
            count += 1
            i = k + 1
            continue

        i = k
    return count


def main():
    rclpy.init()
    node = SpeedDiagnose()

    if node.start_cli.wait_for_service(timeout_sec=3.0):
        f = node.start_cli.call_async(Trigger.Request())
        wait_future(node, f, 4.0)

    start = time.time()
    while rclpy.ok() and (time.time() - start) < DURATION_SEC:
        rclpy.spin_once(node, timeout_sec=0.1)

    print(f"DURATION_SEC={DURATION_SEC}")
    print_summary("cmd_vel_nav", node.cmd_nav)
    print_summary("cmd_vel", node.cmd)
    print_summary("odometry_filtered", node.odom)
    print("CMD_VEL_STOP_TURN_FAST_SEQUENCES=", count_stop_turn_fast_sequences(node.cmd))

    ctrl = read_params(
        node,
        "/controller_server",
        [
            "FollowPath.plugin",
            "FollowPath.max_vel_x",
            "FollowPath.max_speed_xy",
            "FollowPath.max_vel_theta",
            "FollowPath.acc_lim_x",
            "FollowPath.decel_lim_x",
            "FollowPath.acc_lim_theta",
        ],
    )
    sm = read_params(node, "/velocity_smoother", ["max_velocity", "min_velocity", "max_accel", "max_decel"])
    cm = read_params(node, "/collision_monitor", ["FootprintApproach.time_before_collision"])

    print("PARAMS_CONTROLLER:", ctrl)
    print("PARAMS_SMOOTHER:", sm)
    print("PARAMS_COLLISION_MONITOR:", cm)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
