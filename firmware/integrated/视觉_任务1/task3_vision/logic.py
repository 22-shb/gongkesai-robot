"""Pure center sampling and recognition; no Maix or UART imports."""
import math
from .config import SHAPES, WIDTH, HEIGHT, validate_observation

MIN_SCORE = 0.60
REQUIRED_FRAMES, STABLE_MS = 20, 1000
MAX_GAP_MS, MAX_SPAN_PX = 300, 4.0


def valid_detections(detections):
    result = []
    for item in detections or ():
        try:
            validate_observation(item)
            x, y, w, h = item["rect"]
            score = item["score"]
            if (type(item["shape"]) is int and item["shape"] in SHAPES
                    and type(score) in (int, float) and math.isfinite(score)
                    and MIN_SCORE <= score <= 1 and x >= 2 and y >= 2
                    and x + w <= WIDTH - 2 and y + h <= HEIGHT - 2):
                result.append(item)
        except (KeyError, TypeError, ValueError):
            continue
    return result


def scene_order(detections):
    """A complete, separated, single-row scene; never infer missing classes."""
    items = sorted(valid_detections(detections), key=lambda d: d["center"][0])
    if len(items) != 3 or sorted(d["shape"] for d in items) != [1, 2, 3]:
        return None
    if max(d["center"][1] for d in items) - min(d["center"][1] for d in items) > max(d["rect"][3] for d in items) * .8:
        return None
    if any(a["rect"][0] + a["rect"][2] + 4 > b["rect"][0] for a, b in zip(items, items[1:])):
        return None
    return items


def median(values):
    values = sorted(values)
    n = len(values)
    return (values[(n - 1) // 2] + values[n // 2]) / 2


class StableWindow:
    def __init__(self):
        self.reset()

    def reset(self):
        self.frames = []
        self.started = self.last = None
        self.span_ms = 0

    def add(self, observations, now_ms):
        if not observations:
            self.reset()
            return None
        observations = [dict(o, center=list(o["center"]), rect=list(o["rect"])) for o in observations]
        identity = tuple(o["shape"] for o in observations)
        if self.last is not None and (now_ms - self.last > MAX_GAP_MS or now_ms < self.last
                or identity != tuple(o["shape"] for o in self.frames[0])):
            self.reset()
        proposed = self.frames + [observations]
        unstable = False
        for i in range(len(observations)):
            for axis in (0, 1):
                values = [f[i]["center"][axis] for f in proposed]
                unstable |= max(values) - min(values) > MAX_SPAN_PX
            for axis in (2, 3):
                sizes = [f[i]["rect"][axis] for f in proposed]
                unstable |= max(sizes) - min(sizes) > max(4, min(sizes) * .10)
        if unstable:
            self.reset()
        if self.started is None:
            self.started = now_ms
        self.last = now_ms
        self.frames.append(observations)
        # Runtime caps acquisition to 20 Hz; bound memory even with a different caller.
        if len(self.frames) > 128:
            self.reset()
            return None
        self.span_ms = now_ms - self.started
        if len(self.frames) < REQUIRED_FRAMES or self.span_ms < STABLE_MS:
            return None
        result = []
        for i, item in enumerate(observations):
            # Average rectangles as a unit so center remains exactly x+w/2,y+h/2.
            rect = [sum(f[i]["rect"][a] for f in self.frames) / len(self.frames) for a in range(4)]
            result.append({"shape": item["shape"], "rect": rect,
                           "center": [rect[0] + rect[2] / 2, rect[1] + rect[3] / 2],
                           "score": min(f[i]["score"] for f in self.frames)})
        return result


class CalibrationCollector:
    def __init__(self, mode, shape=2):
        if mode not in ("reference", "layout") or shape not in SHAPES:
            raise ValueError("Invalid calibration mode/shape")
        self.mode, self.shape = mode, shape
        self.armed = False
        self.window = StableWindow()

    def arm(self):
        self.window.reset()
        self.armed = True

    def cancel(self):
        self.window.reset()
        self.armed = False

    def select(self, shape):
        if shape not in SHAPES:
            raise ValueError("Invalid shape")
        self.cancel()
        self.shape = shape

    def update(self, detections, now_ms):
        if not self.armed:
            return None
        items = valid_detections(detections)
        if self.mode == "layout":
            observations = scene_order(items)
        else:
            observations = [d for d in items if d["shape"] == self.shape]
            if len(observations) != 1:
                observations = None
            elif any(overlap(observations[0], d) > .4 for d in items if d["shape"] != self.shape):
                observations = None
        stable = self.window.add(observations, now_ms)
        if stable is None:
            return None
        self.armed = False
        return {"observations": stable, "samples": len(self.window.frames), "span_ms": self.window.span_ms}


def overlap(a, b):
    ax, ay, aw, ah = a["rect"]
    bx, by, bw, bh = b["rect"]
    inter = max(0, min(ax + aw, bx + bw) - max(ax, bx)) * max(0, min(ay + ah, by + bh) - max(ay, by))
    return inter / max(1, aw * ah + bw * bh - inter)


def select_target(detections, shape, layout):
    """Slot is rank among all three CURRENT shapes; no stale layout label reuse."""
    if layout is None:
        return None
    ordered = scene_order(detections)
    if ordered:
        return next((dict(d, slot=i + 1) for i, d in enumerate(ordered) if d["shape"] == shape), None)
    # Partial view: require current target within exactly one calibrated slot's interior.
    items = valid_detections(detections)
    hits = [d for d in items if d["shape"] == shape]
    if len(hits) != 1:
        return None
    hit = hits[0]
    if any(overlap(hit, d) > .4 for d in items if d["shape"] != shape):
        return None
    slots = layout["observations"]
    centers = [o["center"][0] for o in slots]
    cx, cy = hit["center"]
    boundaries = [0, (centers[0] + centers[1]) / 2, (centers[1] + centers[2]) / 2, WIDTH]
    candidates = []
    for i, observation in enumerate(slots):
        left, right = boundaries[i:i + 2]
        pad = (right - left) * .2
        x, y, w, h = observation["rect"]
        if left + pad <= cx <= right - pad and y - 12 <= cy <= y + h + 12:
            candidates.append(i + 1)
    return dict(hit, slot=candidates[0]) if len(candidates) == 1 else None
