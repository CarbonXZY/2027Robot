#!/usr/bin/env python3
"""Run the bundled CanMV program over USB, then approach a single box."""
import argparse
import json
import math
from pathlib import Path
import re
import struct
import subprocess
import sys
import time

import serial
from serial.tools import list_ports
from ament_index_python.packages import get_package_share_directory


def camera_port(path):
    matches = [port.device for port in list_ports.comports()
               if (port.vid, port.pid) == (0x1209, 0xABD1)]
    if path:
        if not any(Path(path).resolve() == Path(port).resolve() for port in matches):
            raise RuntimeError("指定端口没有匹配 CanMV USB ID 1209:ABD1")
        return path
    if len(matches) != 1:
        raise RuntimeError("请只连接一块 CanMV，或用 --camera-port 指定它的设备路径")
    return matches[0]


def packet(opcode, size):
    return struct.pack("<BBI", 0x30, opcode, size)


def read_reply(port, opcode, size):
    port.write(packet(opcode, size))
    data = port.read(size)
    if len(data) != size:
        raise RuntimeError("CanMV USB 调试协议响应超时，请确认 IDE 已断开")
    return data


def capture_pose(port, script, color):
    read_reply(port, 0x80, 12)
    arch = read_reply(port, 0x83, 64)
    if b"k230d" not in arch.lower():
        raise RuntimeError("未识别到 K230D 固件，本包使用 2 号 K230D 板的标定参数")
    # Same USB debug commands as the official CanMV VS Code backend.
    payload = script + b"\n"
    if len(payload) % 64 == 0:
        payload += b"\n"
    port.write(packet(0x06, 0))
    time.sleep(0.2)
    port.write(packet(0x05, len(payload)))
    time.sleep(0.5)
    port.write(payload)
    time.sleep(0.5)
    pending = b""
    previous = None
    consecutive = 0
    valid_count = 0
    best_streak = 0
    last_status = None
    last_pose = None
    deadline = time.monotonic() + 30
    try:
        while time.monotonic() < deadline:
            size, = struct.unpack("<I", read_reply(port, 0x8E, 4))
            if size > 65536:
                raise RuntimeError("CanMV 返回了无效的日志长度")
            if size:
                lines = (pending + read_reply(port, 0x8F, size)).split(b"\n")
                pending = lines.pop()[-2048:]
                for raw in lines:
                    line = raw.decode("utf-8", errors="replace").strip()
                    if line.startswith("Traceback") or "Error:" in line:
                        raise RuntimeError("板端运行失败：" + line)
                    if line.startswith(f"CAMERA_STATUS {color} ") and line != last_status:
                        last_status = line
                        print(line, flush=True)
                    prefix = f"CAMERA_POSE {color} "
                    if not line.startswith(prefix):
                        continue
                    match = re.match(r"X=(\S+) Y=(\S+) Z=(\S+) mm\b", line[len(prefix):])
                    if match is None:
                        previous, consecutive = None, 0
                        continue
                    center = tuple(float(value) for value in match.groups())
                    if not all(math.isfinite(value) for value in center) or center[2] <= 0:
                        previous, consecutive = None, 0
                        continue
                    consecutive = consecutive + 1 if previous and math.dist(center, previous) <= 35 else 1
                    previous = center
                    valid_count += 1
                    best_streak = max(best_streak, consecutive)
                    last_pose = line
                    if consecutive >= 3:
                        return line
            time.sleep(0.08)
        raise RuntimeError(
            f"30 秒内未获得稳定箱体坐标，有效位姿 {valid_count} 条，连续稳定最多 {best_streak}/3。"
            f"板端状态：{last_status or '未收到'}。末次位姿：{last_pose or '无'}"
        )
    finally:
        port.write(packet(0x06, 0))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera-port")
    parser.add_argument("--color", choices=("red", "blue"), default="red")
    parser.add_argument("--robot-running", action="store_true", help="底盘已启动时使用")
    parser.add_argument("--camera-only", action="store_true", help="只测试识别与 USB")
    parser.add_argument("--camera-forward", type=float)
    parser.add_argument("--camera-left", type=float)
    parser.add_argument("--front-offset", type=float)
    parser.add_argument("--camera-yaw", type=float, default=0)
    parser.add_argument("--gap", type=float, default=0.30)
    parser.add_argument("--max-speed", type=float, default=0.10)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()
    if args.camera_only and args.execute:
        parser.error("--camera-only 不能和 --execute 一起使用")
    if not args.camera_only and None in (args.camera_forward, args.camera_left, args.front_offset):
        parser.error("请填写 --camera-forward、--camera-left 和 --front-offset")
    robot = None
    try:
        port_path = camera_port(args.camera_port)
        share = Path(get_package_share_directory("canmv_approach"))
        data = json.loads((share / "camera_board_02_320x240.json").read_text(encoding="utf-8"))
        matrix = data["camera_matrix"]
        source = (share / "red_cube_canmv.py").read_text(encoding="utf-8")
        settings = {
            "COLOR_MODE": 1 if args.color == "red" else 2,
            "CALIBRATION_PREVIEW": False,
            "OUTPUT_POSE_CORNERS": False,
            "OUTPUT_CAMERA_POSE": True,
            "POSE_INTRINSICS": (matrix[0][0], matrix[1][1], matrix[0][2], matrix[1][2]),
            "POSE_DISTORTION": tuple(data["distortion"]),
        }
        for name, value in settings.items():
            source, count = re.subn(rf"^{name} = .*$", f"{name} = {value!r}",
                                    source, count=1, flags=re.MULTILINE)
            if count != 1:
                raise RuntimeError(f"相机脚本缺少 {name}")
        if not args.camera_only and not args.robot_running:
            robot = subprocess.Popen(["ros2", "launch", "robot", "robot.launch"])
        print(f"Waiting for a stable {args.color} box on {port_path} (board 2).", flush=True)
        with serial.Serial(port_path, 12000000, timeout=1, write_timeout=2, exclusive=True) as port:
            pose = capture_pose(port, source.encode("utf-8"), args.color.capitalize())
        if robot is not None and robot.poll() is not None:
            raise RuntimeError("2027Robot 底盘启动进程已退出")
        print(pose, flush=True)
        if args.camera_only:
            return 0
        command = [sys.executable, str(Path(__file__).with_name("approach")), pose]
        for option in ("camera_forward", "camera_left", "front_offset", "camera_yaw",
                       "gap", "max_speed"):
            command.extend(("--" + option.replace("_", "-"), str(getattr(args, option))))
        if args.execute:
            command.append("--execute")
        return subprocess.run(command, check=False).returncode
    except KeyboardInterrupt:
        return 130
    except (OSError, RuntimeError, ValueError) as error:
        print(error, file=sys.stderr)
        return 1
    finally:
        if robot is not None and robot.poll() is None:
            robot.send_signal(2)
            try:
                robot.wait(timeout=8)
            except subprocess.TimeoutExpired:
                robot.terminate()


if __name__ == "__main__":
    raise SystemExit(main())
