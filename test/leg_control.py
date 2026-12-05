#!/usr/bin/env python3
"""
手动控制腿：向 /leg/lift 发 goal，切到指定姿态并等到位结果。

用法（先 source 工作空间，且 leg 控制器已在跑）：
    source install/setup.bash

    # 单次模式：到位或超时后退出（退出码 0=到位，可脚本化调用）
    python3 test/leg_control.py 3
    python3 test/leg_control.py front

    # 交互模式：不带参数启动，按提示输入状态，q 退出
    python3 test/leg_control.py

状态（对应 leg_system.hpp 里的 LegStatus）：
    0 / init   INIT        收腿归零
    1 / front  LIFT_FRONT  抬前腿
    2 / back   LIFT_BACK   抬后腿
    3 / all    LIFT_ALL    全抬
"""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from leg_msgs.action import Lift

# 对应 leg_system.hpp 里的 LegStatus 枚举
INIT = 0
LIFT_FRONT = 1
LIFT_BACK = 2
LIFT_ALL = 3

STATUS_DESC = {
    INIT: "INIT（收腿归零）",
    LIFT_FRONT: "LIFT_FRONT（抬前腿）",
    LIFT_BACK: "LIFT_BACK（抬后腿）",
    LIFT_ALL: "LIFT_ALL（全抬）",
}

# 命令行别名 → 状态值
ALIAS = {
    "init": INIT,
    "front": LIFT_FRONT,
    "back": LIFT_BACK,
    "all": LIFT_ALL,
}

WAIT_SERVER_S = 30.0   # 等 action server 的总超时（秒）
WAIT_GOAL_S = 10.0     # 等 goal 应答的超时（秒）
WAIT_RESULT_S = 30.0   # 等 result 的兜底超时（秒），控制器自身的超时默认只有 8s


def parse_status(text):
    """把命令行输入解析成状态值，非法返回 None"""
    text = text.strip().lower()
    if text.isdigit():
        status = int(text)
        return status if status in STATUS_DESC else None
    return ALIAS.get(text)


class LegControl(Node):
    def __init__(self):
        super().__init__("leg_control")
        self.client = ActionClient(self, Lift, "/leg/lift")

    def wait_server(self):
        """等 action server，最多 WAIT_SERVER_S 秒"""
        deadline = time.monotonic() + WAIT_SERVER_S
        while rclpy.ok():
            if self.client.wait_for_server(timeout_sec=1.0):
                return True
            if time.monotonic() >= deadline:
                return False
            self.get_logger().info("等待 /leg/lift 的 action server ...")
        return False

    def send(self, status):
        """发一个 goal 并同步等到 result

        @return (accepted, success, message, 耗时秒)
        """
        begin = time.monotonic()

        goal = Lift.Goal()
        goal.status = status

        goal_future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, goal_future, timeout_sec=WAIT_GOAL_S)
        if not goal_future.done():
            return False, False, "等待 goal 应答超时", time.monotonic() - begin
        handle = goal_future.result()
        if handle is None or not handle.accepted:
            return False, False, "REJECT（控制器在忙？稍后重试）", time.monotonic() - begin

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=WAIT_RESULT_S)
        if not result_future.done():
            return True, False, "等待 result 超时（控制器无响应）", time.monotonic() - begin

        result = result_future.result().result
        return True, result.success, result.message, time.monotonic() - begin


def run_once(node, status):
    """单次发送并打印结果；返回退出码（0=到位，1=失败，3=被拒）"""
    node.get_logger().info(f"发送 goal：{STATUS_DESC[status]}")
    accepted, success, message, elapsed = node.send(status)

    if not accepted:
        node.get_logger().warn(f"goal 被拒（{message}），耗时 {elapsed:.1f}s")
        return 3
    if success:
        node.get_logger().info(f"到位（{elapsed:.1f}s）：{message}")
        return 0
    node.get_logger().error(f"失败（{elapsed:.1f}s）：{message}")
    return 1


def interactive(node):
    """交互模式：循环读输入发 goal，q 退出"""
    print("可用状态：0-3 / init / front / back / all，q 退出")
    while rclpy.ok():
        try:
            line = input("leg> ").strip().lower()
        except EOFError:
            break
        if line in ("q", "quit", "exit"):
            break
        if line == "":
            continue
        status = parse_status(line)
        if status is None:
            print("  非法输入，可选 0-3 / init / front / back / all（q 退出）")
            continue
        run_once(node, status)


def main():
    # 解析参数：无参 → 交互模式；带参 → 单次模式（不合法直接退，不起 ROS）
    one_shot = None
    if len(sys.argv) > 2:
        print(f"用法: {sys.argv[0]} [状态 0-3 / init / front / back / all]，不带参数则进入交互模式")
        sys.exit(2)
    if len(sys.argv) == 2:
        one_shot = parse_status(sys.argv[1])
        if one_shot is None:
            print(f"非法状态 '{sys.argv[1]}'，可选 0-3 / init / front / back / all")
            sys.exit(2)

    rclpy.init()
    exit_code = 0
    node = None
    try:
        node = LegControl()
        if not node.wait_server():
            node.get_logger().error("action server 没起来：先跑 robot.launch 确认 leg_controller 已加载")
            exit_code = 1
        elif one_shot is not None:
            exit_code = run_once(node, one_shot)
        else:
            interactive(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == "__main__":
    main()
