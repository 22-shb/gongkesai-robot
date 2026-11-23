"""Versioned field calibration. Missing file uses explicit defaults; bad file fails closed."""
import copy
import json
import os
from pathlib import Path
from detector import HSV_RANGES

# MaixVision executes editor files in /tmp/maixpy_run: never keep calibration there.
# Both entry points use the same persistent home-directory path.
DEFAULT_PATH = Path(os.environ.get('TASK2_CALIBRATION_PATH',
                                  str(Path.home() / 'task2_large_target' / 'calibration.json'))).expanduser().resolve()


def defaults():
    return {'version': 1, 'resolution': [320, 240], 'reference': [160, 120],
            'source': 'defaults-unmeasured',
            'hsv': {str(c): [[list(lo), list(hi)] for lo, hi in ranges]
                    for c, ranges in HSV_RANGES.items()}}


def validate(config):
    if not isinstance(config, dict) or config.get('version') != 1:
        raise ValueError('Unsupported calibration version')
    if config.get('resolution') != [320, 240] or config.get('reference') != [160, 120]:
        raise ValueError('Calibration resolution/reference mismatch; recalibrate at 320x240')
    if config.get('source') not in ('defaults-unmeasured', 'camera-field', 'photo-offline'):
        raise ValueError('Invalid calibration provenance')
    hsv = config.get('hsv')
    if not isinstance(hsv, dict) or set(hsv) != {'1', '2', '3'}:
        raise ValueError('Need all three colors')
    for ranges in hsv.values():
        if not isinstance(ranges, list) or not 1 <= len(ranges) <= 2:
            raise ValueError('Invalid HSV intervals')
        for interval in ranges:
            if not isinstance(interval, list) or len(interval) != 2:
                raise ValueError('Invalid HSV endpoints')
            lo, hi = interval
            if not all(isinstance(v, list) and len(v) == 3 for v in (lo, hi)):
                raise ValueError('Need HSV triplets')
            for a, b, limit in zip(lo, hi, (179, 255, 255)):
                if type(a) is not int or type(b) is not int or not 0 <= a <= b <= limit:
                    raise ValueError('Invalid HSV bounds')
    return copy.deepcopy(config)


def load_config(path=DEFAULT_PATH):
    path = Path(path)
    if not path.exists():
        return defaults(), False
    if path.stat().st_size > 16384:
        raise ValueError('Oversized calibration')
    config = validate(json.loads(path.read_text(encoding='utf-8')))
    return config, config['source'] == 'camera-field'


def save_config(config, path=DEFAULT_PATH):
    config = validate(config)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + '.tmp')
    try:
        with temporary.open('w', encoding='utf-8') as stream:
            json.dump(config, stream, ensure_ascii=False, indent=2)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(str(temporary), str(path))
    finally:
        if temporary.exists():
            temporary.unlink()
