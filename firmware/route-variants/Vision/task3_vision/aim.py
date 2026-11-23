"""One manually placed pixel reference, independent of models and sampling."""
import json
import os
from .config import WIDTH, HEIGHT, DEFAULT_PATH

DEFAULT_AIM_PATH = os.path.join(os.path.dirname(DEFAULT_PATH), "aim.json")


def validate_point(point):
    if (not isinstance(point, (list, tuple)) or len(point) != 2
            or any(type(v) is not int for v in point)
            or not 0 <= point[0] < WIDTH or not 0 <= point[1] < HEIGHT):
        raise ValueError("Reference point must be integer pixels inside 320x240")
    return tuple(point)


def load_point(path=DEFAULT_AIM_PATH):
    try:
        with open(path, encoding="utf-8") as stream:
            data = json.load(stream)
        if data.get("schema") != 1 or data.get("size") != [WIDTH, HEIGHT]:
            raise ValueError("Reference point image size/schema mismatch")
        return validate_point(data["point"])
    except FileNotFoundError:
        return (160, 120)


def save_point(point, path=DEFAULT_AIM_PATH):
    point = validate_point(point)
    path = os.path.abspath(path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    temporary = path + ".tmp"
    try:
        with open(temporary, "w", encoding="utf-8") as stream:
            json.dump({"schema": 1, "size": [WIDTH, HEIGHT], "point": list(point)}, stream)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.remove(temporary)
    return point
