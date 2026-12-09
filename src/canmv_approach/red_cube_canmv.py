import math
import os

from media.display import Display
from media.media import MediaManager
from media.sensor import Sensor

# 颜色模式：1 = 只识别红箱，2 = 只识别蓝箱，3 = 两种颜色都识别。
# 修改下面的值后，在 CanMV IDE 中重新运行脚本。
COLOR_MODE = 1
# 标定时设为 True，输出无标注的原始 320×240 预览。
CALIBRATION_PREVIEW = False
# 标定完成后可设为 True，向 IDE 终端输出用于位姿求解的角点。
OUTPUT_POSE_CORNERS = False
# 2 号板相机在 320×240 下的标定。换镜头或分辨率后需重新标定。
OUTPUT_CAMERA_POSE = True
POSE_INTRINSICS = (271.651619, 360.615735, 161.649087, 127.919505)
POSE_DISTORTION = (-0.007322, 0.560742, 0.004562, -0.001634, -2.067642)

WIDTH = 320
HEIGHT = 240
GRID = 32
FACE_INTERVAL = 4
# LAB 阈值顺序：L 最小/最大，A 最小/最大，B 最小/最大。
RED_LAB = (10, 95, 21, 127, -14, 111)
BLUE_LAB = (8, 95, -40, 100, -128, -15)
# 每种颜色的显示标签、LAB 阈值和 RGB 主通道索引。
RED_TARGET = ("Red", RED_LAB, 0, 350.0)   # 红箱边长，毫米
BLUE_TARGET = ("Blue", BLUE_LAB, 2, 350.0)  # 蓝箱边长，毫米
TARGETS_BY_MODE = {1: (RED_TARGET,), 2: (BLUE_TARGET,), 3: (RED_TARGET, BLUE_TARGET)}
FACE_COLORS = ((0, 255, 0), (0, 220, 255), (255, 220, 0))
EDGE_CONTRAST = 12
# Hard floor for the parallelogram check. Normal bad shapes only lose a few
# confidence points (color dominates); near-degenerate quads are dropped.
PARALLEL_MIN = 0.30
# Distance calibration (2026-12-06): f_px from points 700mm/151.6px and
# 800mm/132.4px with a 450mm edge, mean of 235.8 and 235.3.
CALIB_F_PX = 235.6
TARGET_ROI = (28, 8, 264, 232)


def cross(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def hull(points):
    points.sort()
    lower, upper = [], []
    for points_in_order, chain in ((points, lower), (reversed(points), upper)):
        for point in points_in_order:
            while len(chain) >= 2 and cross(chain[-2], chain[-1], point) <= 0:
                chain.pop()
            chain.append(point)
    return lower[:-1] + upper[:-1]


def face_shape_score(corners):
    """Return (score, keep).

    score in 0..1 measures how parallelogram-like the quad is (opposite sides
    parallel and similar length). keep is False only for clearly degenerate
    shapes, so a weird quad mostly loses confidence instead of being dropped.
    """
    edges = [
        (corners[(i + 1) % 4][0] - corners[i][0],
         corners[(i + 1) % 4][1] - corners[i][1])
        for i in range(4)
    ]
    lengths_sq = [dx * dx + dy * dy for dx, dy in edges]
    if min(lengths_sq) < 4 or max(lengths_sq) == 0:
        return 0.0, False
    # Sliver guard: a quad with one side far shorter than the opposite side
    # is a triangle in disguise, never a projected cube face.
    if lengths_sq[0] < 0.15 * lengths_sq[1] or lengths_sq[1] < 0.15 * lengths_sq[0]:
        return 0.0, False
    parallelism = 1.0
    score = 1.0
    for i in range(2):
        ax, ay = edges[i]
        bx, by = edges[i + 2]
        a_sq, b_sq = lengths_sq[i], lengths_sq[i + 2]
        dot = ax * bx + ay * by
        parallel = dot * dot / (a_sq * b_sq) if dot < 0 else 0.0
        balance = min(a_sq, b_sq) / max(a_sq, b_sq)
        parallelism = min(parallelism, parallel)
        score = min(score, 0.8 * parallel + 0.2 * balance)
    return score, parallelism >= PARALLEL_MIN


def trace_faces(frame, rect, channel):
    x, y, width, height = rect
    step = (max(width, height) + GRID - 1) // GRID
    cols, rows = width // step, height // step
    if min(cols, rows) < 6:
        return []

    # Zero represents background. Sample only this fixed-size grid.
    values = bytearray(cols * rows)
    color_strength = bytearray(len(values))
    for row in range(rows):
        for col in range(cols):
            pixel = frame.get_pixel(x + col * step + step // 2,
                                    y + row * step + step // 2)
            if isinstance(pixel, int):
                red = ((pixel >> 11) & 31) * 255 // 31
                green = ((pixel >> 5) & 63) * 255 // 63
                blue = (pixel & 31) * 255 // 31
            else:
                red, green, blue = pixel
            # 蓝色模式交换红蓝通道，沿用相同的纯度和分面参数。
            dominant, other = (red, blue) if channel == 0 else (blue, red)
            excess = dominant - max(green, other)
            if dominant >= 32 and excess >= 16:
                index = row * cols + col
                values[index] = (2 * dominant + green + other) // 4
                color_strength[index] = min(100, 4 * excess * 100 // (3 * dominant))

    colored_cells = sum(1 for value in values if value)
    minimum = max(9, colored_cells // 22)
    visited = bytearray(len(values))
    faces = []
    for start in range(len(values)):
        if not values[start] or visited[start]:
            continue
        region = [start]
        visited[start] = 1
        count = 0
        while count < len(region):
            index = region[count]
            count += 1
            row, col = divmod(index, cols)
            for across, down in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                nr, nc = row + down, col + across
                if 0 <= nr < rows and 0 <= nc < cols:
                    neighbor = nr * cols + nc
                    if (not visited[neighbor] and values[neighbor]
                            and abs(values[index] - values[neighbor]) <= EDGE_CONTRAST):
                        visited[neighbor] = 1
                        region.append(neighbor)
        if count < minimum:
            continue

        corners = hull([(i % cols, i // cols) for i in region])
        while len(corners) > 4:
            weakest = min(
                range(len(corners)),
                key=lambda j: abs(cross(corners[j - 1], corners[j],
                                        corners[(j + 1) % len(corners)])),
            )
            corners.pop(weakest)
        if len(corners) != 4:
            continue
        area = abs(cross(corners[0], corners[1], corners[2])
                   + cross(corners[0], corners[2], corners[3])) / 2
        if area < count * 0.50 or area > count * 1.40:
            continue

        color_score = sum(color_strength[i] for i in region) / (100 * count)
        shape_score, shape_ok = face_shape_score(corners)
        if not shape_ok:
            continue
        confidence = 0.85 * color_score + 0.15 * shape_score
        if confidence >= 0.42:
            # Penalize odd quads softly; keep color-driven detections alive.
            faces.append((count * confidence * (0.55 + 0.45 * shape_score),
                          [(cx * step + step // 2, cy * step + step // 2)
                           for cx, cy in corners]))

    faces.sort(key=lambda face: face[0], reverse=True)
    return [corners for _, corners in faces[:3]]


def detect_target(frame, threshold, channel, edge_mm, previous_distance):
    blobs = frame.find_blobs(
        [threshold], roi=TARGET_ROI, pixels_threshold=350,
        area_threshold=520, merge=True, margin=5
    )
    candidates = [b for b in blobs if min(b.w(), b.h()) >= 24
                  and b.pixels() >= b.w() * b.h() * 0.40]
    if not candidates:
        return None, [], 0.0

    rect = max(candidates, key=lambda b: b.pixels()).rect()
    faces = trace_faces(frame, rect, channel)
    # Use the strongest face's mean edge, or the box width as fallback.
    px = float(rect[2])
    if faces:
        top = faces[0]
        px = 0.0
        for i in range(4):
            dx = top[i][0] - top[i - 1][0]
            dy = top[i][1] - top[i - 1][1]
            px += math.sqrt(dx * dx + dy * dy)
        px /= 4.0
    if px <= 1.0:
        return rect, faces, 0.0
    distance = CALIB_F_PX * edge_mm / px
    if previous_distance:
        distance = 0.7 * previous_distance + 0.3 * distance
    return rect, faces, distance


def draw_target(frame, rect, faces):
    if not rect:
        return
    x, y, _, _ = rect
    for index, corners in enumerate(faces):
        color = FACE_COLORS[index]
        for edge in range(4):
            x0, y0 = corners[edge - 1]
            x1, y1 = corners[edge]
            frame.draw_line(x + x0, y + y0, x + x1, y + y1,
                            color=color, thickness=2)
        cx = x + sum(point[0] for point in corners) // 4
        cy = y + sum(point[1] for point in corners) // 4
        frame.draw_string_advanced(cx, cy, 16, str(index + 1), color=color)
    if not faces:
        frame.draw_rectangle(rect, color=(255, 255, 255))


def undistort_point(px, py):
    fx, fy, cx, cy = POSE_INTRINSICS
    k1, k2, p1, p2, k3 = POSE_DISTORTION
    xd, yd = (px - cx) / fx, (py - cy) / fy
    x, y = xd, yd
    for _ in range(8):
        radius = x * x + y * y
        radial = 1 + radius * (k1 + radius * (k2 + radius * k3))
        if radial < 0.5:
            return None
        x, y = ((xd - 2*p1*x*y - p2*(radius + 2*x*x)) / radial,
                (yd - p1*(radius + 2*y*y) - 2*p2*x*y) / radial)
    return x, y


def camera_pose(corners, rect, edge_mm):
    # Solve the four-point homography in normalized camera coordinates.
    left, top, _, _ = rect
    system = []
    for (u, v), (px, py) in zip(((-1, -1), (1, -1), (1, 1), (-1, 1)), corners):
        pixel = undistort_point(left + px, top + py)
        if pixel is None:
            return None
        x, y = pixel
        system.append([u, v, 1, 0, 0, 0, -u*x, -v*x, x])
        system.append([0, 0, 0, u, v, 1, -u*y, -v*y, y])
    for col in range(8):
        pivot = max(range(col, 8), key=lambda row: abs(system[row][col]))
        system[col], system[pivot] = system[pivot], system[col]
        divisor = system[col][col]
        if abs(divisor) < 1e-8:
            return None
        system[col] = [value / divisor for value in system[col]]
        for row in range(8):
            if row != col:
                factor = system[row][col]
                system[row] = [value - factor * base
                               for value, base in zip(system[row], system[col])]
    h = [row[-1] for row in system]
    a, b = (h[0], h[3], h[6]), (h[1], h[4], h[7])
    len_a = math.sqrt(sum(value * value for value in a))
    len_b = math.sqrt(sum(value * value for value in b))
    if min(len_a, len_b) < 1e-6 or max(len_a, len_b) > 1.35 * min(len_a, len_b):
        return None
    if abs(sum(x*y for x, y in zip(a, b))) > 0.30 * len_a * len_b:
        return None
    nx = a[1]*b[2] - a[2]*b[1]
    ny = a[2]*b[0] - a[0]*b[2]
    nz = a[0]*b[1] - a[1]*b[0]
    length = math.sqrt(nx*nx + ny*ny + nz*nz)
    if length < 1e-8 or 1 <= abs(h[6]) + abs(h[7]):
        return None
    # The inward normal points from the observed face to the cube center.
    sign = 1 if nx*h[2] + ny*h[5] + nz >= 0 else -1
    nx, ny, nz = nx*sign/length, ny*sign/length, nz*sign/length
    half = edge_mm / 2
    z_face = edge_mm / (len_a + len_b)
    tilt = math.acos(max(-1, min(1, nz))) * 180 / math.pi
    heading = math.atan2(nx, nz) * 180 / math.pi
    pitch = math.atan2(ny, math.sqrt(nx*nx + nz*nz)) * 180 / math.pi
    return (h[2]*z_face + half*nx, h[5]*z_face + half*ny,
            z_face + half*nz, heading, pitch, tilt)


def _release(fn):
    # Previous crashed runs can leave the media pipeline initialized; ignore
    # failures here since there is usually nothing to free on a clean boot.
    try:
        fn()
    except Exception:
        pass


if COLOR_MODE not in TARGETS_BY_MODE:
    raise ValueError("COLOR_MODE must be 1, 2, or 3")
targets = TARGETS_BY_MODE[COLOR_MODE]

_release(Sensor.deinit)
_release(Display.deinit)
_release(MediaManager.deinit)
sensor = Sensor(id=2)
sensor.reset()
sensor.set_framesize(w=WIDTH, h=HEIGHT)
sensor.set_pixformat(Sensor.RGB565)
Display.init(Display.VIRT, width=WIDTH, height=HEIGHT, to_ide=True)
MediaManager.init()

try:
    sensor.run()
    # Keep separate face and smoothing state for each color.
    detections = [(None, [], 0.0) for _ in targets]
    frame_number = 0
    while True:
        os.exitpoint()
        frame = sensor.snapshot()
        if CALIBRATION_PREVIEW:
            Display.show_image(frame)
            continue
        if frame_number % FACE_INTERVAL == 0:
            for index, (_, threshold, channel, edge_mm) in enumerate(targets):
                detections[index] = detect_target(
                    frame, threshold, channel, edge_mm, detections[index][2]
                )
        frame_number += 1

        for index, (label, _, _, edge_mm) in enumerate(targets):
            rect, faces, dist_mm = detections[index]
            if OUTPUT_CAMERA_POSE and frame_number % (FACE_INTERVAL * 5) == 0:
                print("CAMERA_STATUS %s blob=%d faces=%d" % (label, bool(rect), len(faces)))
            draw_target(frame, rect, faces)
            header = label + " Faces: " if COLOR_MODE == 3 else "Faces: "
            y = 4 + index * 40
            frame.draw_string_advanced(4, y, 16, header + str(len(faces)),
                                       color=(255, 255, 255))
            if dist_mm > 0.0:
                frame.draw_string_advanced(4, y + 18, 16,
                                           "D: %d mm" % round(dist_mm),
                                           color=(0, 255, 255))
                if frame_number % (FACE_INTERVAL * 5) == 0:
                    prefix = label + " " if COLOR_MODE == 3 else ""
                    if not OUTPUT_CAMERA_POSE:
                        print(prefix + "D=%.0fmm  faces=%d" % (dist_mm, len(faces)))
                    if OUTPUT_CAMERA_POSE:
                        pose = camera_pose(faces[0], rect, edge_mm) if faces else None
                        if pose is None:
                            print("CAMERA_POSE " + label + " unavailable")
                        else:
                            print(("CAMERA_POSE " + label +
                                   " X=%.1f Y=%.1f Z=%.1f mm yaw=%.1f pitch=%.1f tilt=%.1f deg") % pose)
                    if OUTPUT_POSE_CORNERS and faces:
                        x, y, _, _ = rect
                        coordinates = [str(v) for px, py in faces[0] for v in (px + x, py + y)]
                        print("POSE " + label + " " + " ".join(coordinates))
        Display.show_image(frame)
finally:
    _release(sensor.stop)
    _release(Display.deinit)
    _release(MediaManager.deinit)
    try:
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    except Exception:
        pass
