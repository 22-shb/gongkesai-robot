"""Parking-zone boundary preview for MaixVision, or pass photo paths on a PC."""
from collections import deque
import sys
import time

import cv2
import numpy as np

FRAME_WIDTH, FRAME_HEIGHT = 320, 240
PURPLE_LOW, PURPLE_HIGH = (128, 65, 33), (169, 255, 255)
LIGHT_LOW, LIGHT_HIGH = (0, 0, 72), (179, 75, 255)
MIN_PURPLE_RATIO = .085
CONFIRM_FRAMES = 3
CORNER_JITTER_PX = 8
KERNEL = np.ones((3, 3), np.uint8)


def edge_support(start, end, purple, light):
    delta = (end - start).astype(float)
    length = np.linalg.norm(delta)
    normal = np.array([-delta[1], delta[0]]) / length
    samples = start + np.linspace(.08, .92, 24)[:, None] * delta
    offsets = np.array([3, 7, 12, 16]) * min(purple.shape) / 240
    h, w = purple.shape

    def sample(mask, side):
        xy = np.rint(samples[:, None, :] + side * offsets[None, :, None] * normal).astype(int)
        x, y = xy[..., 0], xy[..., 1]
        inside = (x >= 0) & (x < w) & (y >= 0) & (y < h)
        return (mask[y.clip(0, h - 1), x.clip(0, w - 1)] != 0) & inside

    for side in (1, -1):
        # Each accepted point needs support from both sides of the same line.
        shared = (sample(purple, side).sum(axis=1) >= 2) & (sample(light, -side).sum(axis=1) >= 2)
        if shared.mean() >= .67 and all(group.mean() >= .375 for group in np.array_split(shared, 3)):
            return float(shared.mean())
    return 0.0


def detect_parking(bgr):
    """Return the purple zone's supported light border(s) in original pixels."""
    height, width = bgr.shape[:2]
    scale = min(1.0, 320 / max(height, width))
    work = cv2.resize(bgr, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale < 1 else bgr
    h, w = work.shape[:2]
    if min(h, w) < 36:
        return None
    hsv = cv2.cvtColor(work, cv2.COLOR_BGR2HSV)
    purple = cv2.inRange(hsv, PURPLE_LOW, PURPLE_HIGH)
    purple = cv2.morphologyEx(purple, cv2.MORPH_OPEN, KERNEL)
    purple = cv2.morphologyEx(purple, cv2.MORPH_CLOSE, KERNEL, iterations=2)
    light = cv2.inRange(hsv, LIGHT_LOW, LIGHT_HIGH)
    contours, _ = cv2.findContours(purple, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    min_side = min(h, w)

    for contour in sorted(contours, key=cv2.contourArea, reverse=True):
        area = cv2.contourArea(contour) / (w * h)
        if area < MIN_PURPLE_RATIO:
            break
        polygon = cv2.approxPolyDP(contour, max(2, min_side * .021), True).reshape(-1, 2)
        edges = []
        for start, end in zip(polygon, np.roll(polygon, -1, axis=0)):
            length = np.linalg.norm(end - start)
            if length < max(24, min_side * .25):
                continue
            support = edge_support(start, end, purple, light)
            if support:
                edges.append((start, end, length, support))
        if not edges:
            continue
        edges.sort(key=lambda edge: edge[2] * edge[3], reverse=True)
        primary = edges[0]
        selected = [primary]
        direction = (primary[1] - primary[0]) / primary[2]
        for edge in edges[1:]:
            angle = abs(np.dot(direction, (edge[1] - edge[0]) / edge[2]))
            joint_distance = min(np.linalg.norm(a - b) for a in primary[:2] for b in edge[:2])
            if angle < .42 and joint_distance < min_side * .12:
                selected.append(edge)
                break

        def original(point):
            return (int(round(point[0] * width / w)), int(round(point[1] * height / h)))

        corner = None
        if len(selected) == 2:
            # Solve for the intersection of the two supporting lines.
            first, second = selected
            axes = np.column_stack((first[1] - first[0], second[0] - second[1]))
            along = np.linalg.solve(axes, second[0] - first[0])[0]
            x, y = original(first[0] + along * (first[1] - first[0]))
            if 0 <= x < width and 0 <= y < height:
                corner = x, y
            else:
                selected.pop()

        return {
            "kind": "CORNER" if corner is not None else "EDGE",
            "corner": corner,
            "purple_ratio": float(area),
            "edges": [(original(start), original(end), support) for start, end, _, support in selected],
        }
    return None


def confirm_corner(recent, corner):
    """Return a median corner only after three nearby consecutive frames."""
    if corner is None:
        recent.clear()
        return None
    if any((corner[0]-x)**2 + (corner[1]-y)**2 > CORNER_JITTER_PX**2 for x, y in recent):
        recent.clear()
    recent.append(corner)
    if len(recent) < CONFIRM_FRAMES:
        return None
    return tuple(int(value) for value in np.median(recent, axis=0))


def load_photo(path):
    # imdecode handles the Windows OneDrive and Chinese path names used in testing.
    photo = cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)
    if photo is None:
        raise ValueError("Cannot read image: " + str(path))
    return photo


def camera_preview():
    from maix import app, camera, display, image

    print('PARKING CAMERA PREVIEW / CORNER XY', flush=True)

    cam = camera.Camera(FRAME_WIDTH, FRAME_HEIGHT, fps=25, buff_num=3)
    cam.hmirror(0)
    cam.vflip(0)
    cam.exp_mode(camera.AeMode.Auto)
    cam.awb_mode(camera.AwbMode.Auto)
    screen = display.Display()
    locked, frames = 0, 0
    recent = deque(maxlen=CONFIRM_FRAMES)
    next_log = time.monotonic()
    try:
        while not app.need_exit():
            frame = cam.read(block=True, block_ms=200)
            if frame is None:
                recent.clear()
                continue
            bgr = image.image2cv(frame, ensure_bgr=True, copy=False)
            result = detect_parking(bgr)
            frames += 1
            corner = result["corner"] if result else None
            confirmed = confirm_corner(recent, corner)
            if confirmed is not None:
                locked += 1
                status = "PARK CORNER X:%d Y:%d" % confirmed
            elif corner is not None:
                status = "CHECK CORNER"
            else:
                status = "EDGE ONLY" if result else "NO ZONE"
            if result:
                color = image.COLOR_GREEN if confirmed is not None else image.COLOR_YELLOW
                for start, end, _ in result["edges"]:
                    frame.draw_line(*start, *end, color, 2)
                mark = confirmed if confirmed is not None else corner
                if mark is not None:
                    x, y = mark
                    frame.draw_line(max(0, x-5), y, min(FRAME_WIDTH-1, x+5), y, color, 2)
                    frame.draw_line(x, max(0, y-5), x, min(FRAME_HEIGHT-1, y+5), color, 2)
            frame.draw_string(4, 5, status, image.COLOR_WHITE)
            frame.draw_string(4, 25, "locked %d/%d" % (locked, frames), image.COLOR_WHITE)
            screen.show(frame)
            now = time.monotonic()
            if now >= next_log:
                print(status, "locked", locked, "/", frames,
                      "edges", result["edges"] if result else [], flush=True)
                next_log = now + 1
    finally:
        cam.close()


if __name__ == "__main__":
    if sys.argv[1:]:
        for path in sys.argv[1:]:
            print(path, detect_parking(load_photo(path)))
    else:
        camera_preview()
