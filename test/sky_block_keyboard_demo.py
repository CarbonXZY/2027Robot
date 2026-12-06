#!/usr/bin/env python3
"""
@file    sky_block_keyboard_demo.py
@author  lyh
@date    2026-11-27
@brief   天空方块命令行调试：启动时打印指令编号，输入编号并回车即可执行。

用法（先 source 工作空间，并让 sky_block_controller 处于 active）：
    source install/setup.bash
    python3 test/sky_block_keyboard_demo.py

说明：
- 一条指令会阻塞到 action 返回 result（或等待超时）后才重新询问，
  避免动作执行中重复下发。
- 服务端在动作执行期间会拒绝新 goal。
"""
import threading

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from sky_block_msgs.action import Command

ACTION_NAME = "/sky_block/command"

INIT = 0
GUARD_BALL = 1
GRIP_BALL = 2
LIFT_BALL = 3
PREPARE_SKY = 4
GRIP_SKY = 5
LIFT_SKY = 6
RELEASE_SKY = 7

ACTION_NAMES = {
    INIT: "INIT",
    GUARD_BALL: "GUARD_BALL",
    GRIP_BALL: "GRIP_BALL",
    LIFT_BALL: "LIFT_BALL",
    PREPARE_SKY: "PREPARE_SKY",
    GRIP_SKY: "GRIP_SKY",
    LIFT_SKY: "LIFT_SKY",
    RELEASE_SKY: "RELEASE_SKY",
}

# 等 result 的上限，比控制器的 command_timeout(20s) 略长
RESULT_TIMEOUT = 25.0

# 指令编号 -> 动作常量
COMMANDS = {
    "1": INIT,
    "2": GUARD_BALL,
    "3": GRIP_BALL,
    "4": LIFT_BALL,
    "5": PREPARE_SKY,
    "6": GRIP_SKY,
    "7": LIFT_SKY,
    "8": RELEASE_SKY,
}

QUIT_COMMAND = "0"

# 菜单里的目标值必须与 src/sky_block/include/sky_block/sky_block_system.hpp
# 中的 big_arm_target_ / small_arm_target_ / wrist_target_ / gripper_target_ 保持一致。
MENU = """
支持的指令（顺序：大臂mm / 小臂deg / 舵机0~1 / 夹爪mm，0=张开）：
  1) INIT         收纳            0 / 90 / 0.46 / 0
  2) GUARD_BALL   护球          340 / -22 / 0.46 / 0
  3) GRIP_BALL    夹球          340 / -22 / 0.46 / 35
  4) LIFT_BALL    抬球          340 / 45 / 0.46 / 35
  5) PREPARE_SKY  预备夹天空      0 / -22 / 0.46 / 0
  6) GRIP_SKY     夹天空          0 / -22 / 0.46 / 15
  7) LIFT_SKY     抬天空        340 / -22 / 0.46 / 15
  8) RELEASE_SKY  放天空        340 / -22 / 0.46 / 0
  0) quit         退出
注意：目标值需与 sky_block_system.hpp 的四个目标数组保持一致。
"""


class SkyBlockCommandDemo(Node):
    def __init__(self):
        super().__init__("sky_block_keyboard_demo")
        self.client = ActionClient(self, Command, ACTION_NAME)
        # 主线程等结果，回调线程收到后置位
        self._done = threading.Event()
        self._result = None
        self._rejected = False

    def wait_for_server(self):
        print(f"等待 action server {ACTION_NAME} ...")
        while rclpy.ok() and not self.client.wait_for_server(timeout_sec=0.5):
            pass
        if rclpy.ok():
            print("action server 就绪")

    def send(self, status):
        self._done.clear()
        self._result = None
        self._rejected = False

        goal = Command.Goal()
        goal.status = status
        print(f"发送 {ACTION_NAMES[status]} (status={status}) ...")
        self.client.send_goal_async(goal).add_done_callback(self._goal_response)

    def _goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self._rejected = True
            self._done.set()
            return

        print("[接受] 等待 result ...")
        goal_handle.get_result_async().add_done_callback(self._result)

    def _result(self, future):
        self._result = future.result().result
        self._done.set()

    def wait_result(self, timeout):
        if not self._done.wait(timeout):
            print(f"[超时] {timeout:.0f}s 内没有收到 result")
            return

        if self._rejected:
            print("[拒绝] goal 被服务端拒绝（可能正忙，或当前状态不允许该动作）")
            return

        result = self._result
        print(f"[结果] success={result.success}, message='{result.message}'")


def main():
    rclpy.init()
    node = SkyBlockCommandDemo()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    node.wait_for_server()

    if not rclpy.ok():
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        return

    print(MENU)

    try:
        while rclpy.ok():
            try:
                command = input("输入指令: ").strip()
            except EOFError:
                print()
                break

            if not command:
                continue

            if command == QUIT_COMMAND:
                print("退出")
                break

            status = COMMANDS.get(command)
            if status is None:
                print("无效指令，请输入 1/2/3/0")
                continue

            node.send(status)
            node.wait_result(RESULT_TIMEOUT)
    except KeyboardInterrupt:
        print("\nCtrl+C，退出")
    finally:
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
