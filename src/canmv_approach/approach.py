#!/usr/bin/env python3
import argparse
import math
import re
import time

import rclpy
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args


def parse_center(line):
    match = re.search(r"\bCAMERA_POSE (Red|Blue) X=(\S+) Y=(\S+) Z=(\S+) mm\b", line)
    if not match:
        raise ValueError("需要一行有效的 CAMERA_POSE 输出")
    x, y, z = (float(value) / 1000 for value in match.groups()[1:])
    if not all(math.isfinite(v) for v in (x, y, z)) or z <= 0:
        raise ValueError("相机坐标无效，Z 必须为正")
    return x, z


def rotate(x, y, angle):
    c, s = math.cos(angle), math.sin(angle)
    return c*x - s*y, s*x + c*y


def plan_goal(camera_point, robot, args):
    camera_right, camera_forward = camera_point
    forward, left = rotate(camera_forward, -camera_right, math.radians(args.camera_yaw))
    forward += args.camera_forward
    left += args.camera_left
    # Keep the bumper short of the box even when the box is rotated.
    stop_forward = forward - args.front_offset - args.gap - 0.350 / math.sqrt(2)
    x, y, yaw = robot
    if forward <= 0:
        raise ValueError("目标不在车身前方")
    if stop_forward <= 0:
        return x, y, 0.0
    travel = math.hypot(stop_forward, left)
    dx, dy = rotate(stop_forward, left, yaw)
    return x + dx, y + dy, travel


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("pose", help="Paste one CAMERA_POSE line while the car is stationary")
    parser.add_argument("--camera-forward", type=float, required=True, help="metres from base_link")
    parser.add_argument("--camera-left", type=float, required=True, help="metres from base_link")
    parser.add_argument("--camera-yaw", type=float, default=0, help="degrees, left positive")
    parser.add_argument("--front-offset", type=float, required=True, help="base_link to bumper, metres")
    parser.add_argument("--gap", type=float, default=0.30, help="desired minimum gap, metres")
    parser.add_argument("--max-speed", type=float, default=0.10, help="metres/second")
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args(remove_ros_args()[1:])
    if not all(math.isfinite(v) for v in (
        args.camera_forward, args.camera_left, args.camera_yaw, args.front_offset,
        args.gap, args.max_speed
    )) or args.front_offset < 0 or args.gap < 0.20 or not 0 < args.max_speed <= 0.20:
        parser.error("安装参数必须有效，间隙至少 0.20 m，速度上限 0.20 m/s")
    try:
        camera_point = parse_center(args.pose)
    except ValueError as error:
        parser.error(str(error))

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("canmv_approach")
    latest = None
    last_stamp = None

    def on_odom(msg):
        nonlocal latest, last_stamp
        if msg.header.frame_id != "odom" or msg.child_frame_id != "base_link":
            return
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if last_stamp is not None and stamp <= last_stamp:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w)):
            return
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        last_stamp = stamp
        latest = (p.x, p.y, yaw, time.monotonic())

    odom = node.create_subscription(
        Odometry, "/mecanum_drive_controller/odometry", on_odom, 10
    )
    goal_pub = node.create_publisher(PointStamped, "/canmv/approach_goal", 10)
    command = None
    try:
        deadline = time.monotonic() + 3
        while rclpy.ok() and latest is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if latest is None:
            raise RuntimeError("未收到 odom / base_link 里程计")
        goal_x, goal_y, travel = plan_goal(camera_point, latest[:3], args)
        goal = PointStamped()
        goal.header.frame_id = "odom"
        goal.point.x, goal.point.y = goal_x, goal_y
        node.get_logger().info(f"odom goal x={goal_x:.3f} y={goal_y:.3f}, travel={travel:.3f} m")
        if not args.execute:
            node.get_logger().info("预览模式。按 Ctrl+C 结束。")
            while rclpy.ok():
                goal.header.stamp = node.get_clock().now().to_msg()
                goal_pub.publish(goal)
                rclpy.spin_once(node, timeout_sec=0.2)
            return
        if travel < 0.03:
            node.get_logger().info("已在停车范围")
            return
        if travel > 1.0:
            raise RuntimeError("试跑目标超过 1 m，请重新摆放方块")
        cmd_topic = "/mecanum_drive_controller/reference_unstamped"
        publishers = node.get_publishers_info_by_topic(cmd_topic)
        if publishers:
            names = sorted({
                f"{info.node_namespace.rstrip('/')}/{info.node_name}" for info in publishers
            })
            raise RuntimeError(f"{cmd_topic} 已有速度发布者：{', '.join(names)}")
        command = node.create_publisher(Twist, cmd_topic, 1)
        start_x, start_y, start_yaw, _ = latest
        ux, uy = (goal_x - start_x) / travel, (goal_y - start_y) / travel
        deadline = time.monotonic() + min(60, 2*travel/args.max_speed + 8)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            now = time.monotonic()
            x, y, yaw, received = latest
            if now - received > 0.30 or now > deadline:
                raise RuntimeError("里程计断更或试跑超时，停车")
            drift = math.atan2(math.sin(yaw-start_yaw), math.cos(yaw-start_yaw))
            if abs(drift) > math.radians(10):
                raise RuntimeError("车头偏转超过 10 度，停车")
            dx, dy = goal_x - x, goal_y - y
            if dx*ux + dy*uy <= 0 or math.hypot(dx, dy) < 0.03:
                node.get_logger().info("到达停车点")
                break
            speed = min(args.max_speed, 0.8 * math.hypot(dx, dy))
            vx, vy = rotate(dx, dy, -yaw)
            scale = speed / math.hypot(dx, dy)
            msg = Twist()
            msg.linear.x, msg.linear.y = vx * scale, vy * scale
            command.publish(msg)
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    except (RuntimeError, ValueError) as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        if command is not None and rclpy.ok():
            for _ in range(3):
                command.publish(Twist())
                time.sleep(0.05)
        node.destroy_subscription(odom)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
