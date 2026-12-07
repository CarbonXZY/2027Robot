#!/usr/bin/env python3
"""
地块键鼠控制 demo：终端里单键触发左右地块的 Pickup / Place，按 q 退出。

用法（先 source 工作空间，并让左右 earth_block 控制器都处于 active）：
    source install/setup.bash
    python3 test/earth_block_keyboard_demo.py

说明：
- 单键触发，不需要回车（Linux termios cbreak 模式）。
- PICKUP：status=1，走 kPick -> kUp。
- PLACE ：status=0，走 kPlace -> kInit。
- 左右地块各自独立：键 1/2 控制左地块，键 3/4 控制右地块。
- 同侧上一条 action 未结束时，新按键会被 demo 忽略；服务端也会用 busy 拒绝。
"""
import sys
import termios
import threading
import tty

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from earth_block_msgs.action import Command

SIDE_LEFT = "left"
SIDE_RIGHT = "right"
SIDES = (SIDE_LEFT, SIDE_RIGHT)

ACTION_NAMES = {
    SIDE_LEFT: "/earth_block/left/command",
    SIDE_RIGHT: "/earth_block/right/command",
}

PLACE = 0
PICKUP = 1
COMMAND_NAMES = {PLACE: "PLACE", PICKUP: "PICKUP"}


class EarthBlockKeyboardDemo(Node):
    def __init__(self):
        super().__init__("earth_block_keyboard_demo")
        self.action_clients = {
            side: ActionClient(self, Command, ACTION_NAMES[side]) for side in SIDES
        }
        self._lock = threading.Lock()
        self._busy = {side: False for side in SIDES}

    def wait_for_server(self):
        for side in SIDES:
            name = ACTION_NAMES[side]
            print(f"等待 {side} action server {name} ...")
            while rclpy.ok() and not self.action_clients[side].wait_for_server(timeout_sec=0.5):
                pass
        if rclpy.ok():
            print("左右 action server 均就绪")

    def send(self, side, status):
        with self._lock:
            if self._busy[side]:
                print(
                    f"[跳过] {side} 上一条 action 还没结束，"
                    f"不能发 {COMMAND_NAMES[status]}"
                )
                return
            self._busy[side] = True

        goal = Command.Goal()
        goal.status = status
        print(f"发送 {side} {COMMAND_NAMES[status]} (status={status})")
        future = self.action_clients[side].send_goal_async(goal)
        future.add_done_callback(lambda f: self._goal_response(f, side))

    def _goal_response(self, future, side):
        goal_handle = future.result()
        if not goal_handle.accepted:
            print(
                f"[拒绝] {side} goal 被服务端拒绝"
                "（可能 busy，或当前状态不允许该动作）"
            )
            with self._lock:
                self._busy[side] = False
            return

        print(f"[接受] {side} 等待 result ...")
        goal_handle.get_result_async().add_done_callback(
            lambda f: self._result(f, side)
        )

    def _result(self, future, side):
        result = future.result().result
        print(
            f"[结果] {side} success={result.success}, message='{result.message}'"
        )
        with self._lock:
            self._busy[side] = False


def main():
    if not sys.stdin.isatty():
        print("错误：stdin 不是交互式终端，单键模式不可用。请在真实终端里运行本脚本。")
        return

    rclpy.init()
    node = EarthBlockKeyboardDemo()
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

    print()
    print("地块控制 demo（单键，无需回车）：")
    print("  1 = 左地块 PICKUP  (Pick + Up)")
    print("  2 = 左地块 PLACE   (Place + Init)")
    print("  3 = 右地块 PICKUP  (Pick + Up)")
    print("  4 = 右地块 PLACE   (Place + Init)")
    print("  q = 退出")
    print()

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            key = sys.stdin.read(1)
            if key == "1":
                node.send(SIDE_LEFT, PICKUP)
            elif key == "2":
                node.send(SIDE_LEFT, PLACE)
            elif key == "3":
                node.send(SIDE_RIGHT, PICKUP)
            elif key == "4":
                node.send(SIDE_RIGHT, PLACE)
            elif key in ("q", "Q"):
                print("退出")
                break
    except KeyboardInterrupt:
        print("\nCtrl+C，退出")
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
