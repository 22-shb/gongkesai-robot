"""Shared runtime/calibration detector. Always use the actual screen resolution."""
from detector import detect_targets as geometry_detect


def detect_targets(bgr, color=3, config=None):
    if bgr is None or bgr.shape != (240, 320, 3):
        raise ValueError('Expected 320x240 BGR frame')
    ranges = None if config is None else config['hsv'][str(color)]
    return geometry_detect(bgr, color, ranges)
