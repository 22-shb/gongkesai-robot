"""Task-three settings; field data is never bundled with the application."""
import json
import math
import os
import time

WIDTH, HEIGHT = 320, 240
SHAPES = {1: "cylinder", 2: "cone", 3: "waist_drum"}
FIXED_QR = (1, 3, 2)
MODEL_TAG = "v6-yolo11s-11135"
CAMERA_SIGNATURE = {"width": WIDTH, "height": HEIGHT, "fps": 25,
                    "hmirror": False, "vflip": False, "light": 0,
                    "exposure": "auto", "white_balance": "auto"}
DATA_DIR = os.path.join(os.path.expanduser("~"), "task3_vision")
DEFAULT_PATH = os.path.join(DATA_DIR, "calibration.json")


def defaults():
    return {"schema": 1, "model": MODEL_TAG, "camera": dict(CAMERA_SIGNATURE),
            "references": {}, "layout": None}


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def validate_observation(item):
    center, rect = item.get("center"), item.get("rect")
    if not isinstance(center, (list, tuple)) or len(center) != 2:
        raise ValueError("Invalid center")
    if not isinstance(rect, (list, tuple)) or len(rect) != 4:
        raise ValueError("Invalid rectangle")
    if not all(number(v) for v in list(center) + list(rect)):
        raise ValueError("Non-finite geometry")
    x, y, w, h = rect
    if not (0 <= x < WIDTH and 0 <= y < HEIGHT and w >= 8 and h >= 12
            and x + w <= WIDTH and y + h <= HEIGHT):
        raise ValueError("Rectangle outside frame or too small")
    if abs(center[0] - x - w / 2) > 1 or abs(center[1] - y - h / 2) > 1:
        raise ValueError("Reference must be the object's bounding-box center")


def validate_record(record, count):
    if not isinstance(record, dict) or not isinstance(record.get("observations"), list):
        raise ValueError("Invalid calibration record")
    if len(record["observations"]) != count:
        raise ValueError("Incomplete calibration record")
    if type(record.get("samples")) is not int or record["samples"] < 20:
        raise ValueError("Need at least 20 samples")
    if not number(record.get("span_ms")) or record["span_ms"] < 1000:
        raise ValueError("Need at least 1000 ms stability")
    for observation in record["observations"]:
        if not isinstance(observation, dict):
            raise ValueError("Invalid observation")
        validate_observation(observation)
        if type(observation.get("shape")) is not int or observation["shape"] not in SHAPES:
            raise ValueError("Unknown shape")


def validate(config):
    if not isinstance(config, dict) or config.get("schema") != 1:
        raise ValueError("Unsupported task-three calibration schema")
    if config.get("model") != MODEL_TAG or config.get("camera") != CAMERA_SIGNATURE:
        raise ValueError("Calibration model/camera settings do not match this application")
    refs = config.get("references")
    if not isinstance(refs, dict) or any(k not in ("1", "2", "3") for k in refs):
        raise ValueError("Invalid references")
    for shape, record in refs.items():
        validate_record(record, 1)
        if record["observations"][0]["shape"] != int(shape):
            raise ValueError("Reference shape mismatch")
    if config.get("layout") is not None:
        record = config["layout"]
        validate_record(record, 3)
        observations = record["observations"]
        if sorted(o["shape"] for o in observations) != [1, 2, 3]:
            raise ValueError("Layout needs three different shapes")
        for left, right in zip(observations, observations[1:]):
            if left["rect"][0] + left["rect"][2] + 4 > right["rect"][0]:
                raise ValueError("Layout objects overlap or are not left-to-right")
    return config


def load_config(path=DEFAULT_PATH):
    try:
        with open(path, "r", encoding="utf-8") as stream:
            return validate(json.load(stream))
    except FileNotFoundError:
        return defaults()


def save_record(config, mode, record, path=DEFAULT_PATH):
    """Validate and commit atomically. Caller keeps the old config on failure."""
    result = json.loads(json.dumps(config))
    record = json.loads(json.dumps(record))
    record["captured_unix"] = int(time.time())
    if mode == "reference":
        shape = record["observations"][0]["shape"]
        result["references"][str(shape)] = record
    elif mode == "layout":
        result["layout"] = record
    else:
        raise ValueError("Unknown calibration mode")
    validate(result)
    path = os.path.abspath(path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    temporary = path + ".tmp"
    try:
        with open(temporary, "w", encoding="utf-8") as stream:
            json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.remove(temporary)
    return result
