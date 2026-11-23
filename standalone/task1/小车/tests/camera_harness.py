"""Run the shipped fixed312 code with a deterministic Maix SDK substitute."""
import builtins
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch

SOURCE = Path(__file__).resolve().parents[2] / '视觉' / 'main.py'


class Frame:
    def __init__(self):
        self.draws = 0
        self.draw_calls = []

    def __getattr__(self, name):
        if name.startswith('draw_'):
            def draw(*args, **kwargs):
                self.draws += 1
                self.draw_calls.append((name, args))
            return draw
        raise AttributeError(name)


def load(block_cv=False, source=SOURCE, display_forbidden=False, maix_extra=None):
    clock = S(now=0)
    clock.ticks_ms = lambda: clock.now
    clock.sleep_ms = lambda ms: setattr(clock, 'now', clock.now + ms)
    reads, shows, frames, notes = [], [], [], []
    serial = S(tx=[], rx=b'')
    def read(*args):
        reads.append(args)
        result, serial.rx = serial.rx, b''
        return result
    serial.read = read
    serial.write = lambda data: serial.tx.append(data) or len(data)
    def frame_read(**kwargs):
        frame = Frame()
        frames.append(frame)
        return frame
    cam = S(read=frame_read, hmirror=lambda v: None, vflip=lambda v: None)
    def make_display():
        if display_forbidden:
            raise AssertionError('Display constructor must not be called')
        return S(show=lambda img: shows.append(img) or 0)
    maix = S(camera=S(Camera=lambda *a, **kw: cam),
             display=S(Display=make_display),
             image=S(COLOR_WHITE=0, COLOR_GREEN=1, COLOR_RED=2, COLOR_YELLOW=3, COLOR_BLACK=4),
             app=S(need_exit=lambda: False), uart=S(), pinmap=S(), time=clock,
             err=S(Err=S(ERR_NONE=0)), sys=S(device_id=lambda: 'test'))
    for name, value in (maix_extra or {}).items():
        setattr(maix, name, value)
    original_import = builtins.__import__
    imports = []
    def tracked_import(name, *args, **kwargs):
        if name in ('cv2', 'numpy'):
            imports.append(name)
            if block_cv:
                raise AssertionError('Fixed ball startup imported ' + name)
            return S()
        return original_import(name, *args, **kwargs)
    ns = dict(__name__='fixed312_test', __file__=str(source))
    with patch.dict(sys.modules, maix=maix), patch('builtins.__import__', tracked_import):
        exec(compile(source.read_text(encoding='utf-8'), str(source), 'exec'), ns)
    ns.update(init_uart=lambda: serial, runtime_note=notes.append, log=lambda *a: None)
    if display_forbidden:
        ns['PREVIEW_ENABLED'] = False  # Explicit headless mode for UART/control regressions.
    v = ns['Vision']()
    v.lock_wait = 0
    frames.clear()
    v.ball_candidates = lambda img: {3: [(3, 223, 84, 32, 300, (207, 68, 32, 32))]}
    return S(ns=ns, v=v, clock=clock, reads=reads, shows=shows, frames=frames,
             notes=notes, imports=imports, maix=maix)



