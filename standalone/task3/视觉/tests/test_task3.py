import copy
import importlib
import json
import math
import struct
import sys
import unittest
import uuid
import shutil
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import config
from config import defaults, load_config, save_record, validate
from logic import CalibrationCollector, scene_order, select_target, valid_detections
from protocol import CmdParser, RecognitionSession, pack_frame, qr_frame
from runtime import Vision, touch_to_image
from detector import Detector, find_model, MODEL_FILES


@contextmanager
def work_directory():
    # Windows sandbox tokens cannot reopen Python 3.13's private-mode mkdtemp dirs.
    # Use a unique ordinary workspace directory, with a checked cleanup boundary.
    boundary = ROOT / "tests" / ".work"
    folder = boundary / uuid.uuid4().hex
    folder.mkdir(parents=True)
    try:
        yield str(folder)
    finally:
        resolved = folder.resolve()
        resolved.relative_to(boundary.resolve())
        shutil.rmtree(resolved)


def det(shape=2, cx=160, cy=100, w=32, h=60, score=.9):
    return {"shape": shape, "center": [cx, cy], "rect": [cx-w/2, cy-h/2, w, h], "score": score}


def scene():
    return [det(3, 65), det(1, 160), det(2, 255)]


def record(items):
    return {"observations": copy.deepcopy(items), "samples": 21, "span_ms": 1000}


def calibrated():
    result = defaults()
    result["references"] = {str(i): record([det(i, 223, 84)]) for i in (1, 2, 3)}
    result["layout"] = record(scene())
    return validate(result)


def unpack(packet):
    assert len(packet) == 14 and packet[:2] == b"\xa3\xb3" and packet[-1] == 0xc3
    assert sum(packet[2:12]) & 255 == packet[12]
    return struct.unpack("<BBBBhhH", packet[2:12])


class SamplingTests(unittest.TestCase):
    def test_explicit_snap_then_frames_and_time(self):
        c = CalibrationCollector("reference")
        for t in range(0, 2000, 50):
            self.assertIsNone(c.update([det()], t))
        c.arm()
        for t in range(0, 1000, 50):
            self.assertIsNone(c.update([det()], t))
        got = c.update([det()], 1000)
        self.assertEqual(got["observations"][0]["center"], [160, 100])
        self.assertEqual(got["samples"], 21)
        self.assertFalse(c.armed)
        self.assertIsNone(c.update([det()], 1050))

    def test_frame_count_does_not_replace_time(self):
        c = CalibrationCollector("reference")
        c.arm()
        for t in range(100):
            self.assertIsNone(c.update([det()], t))

    def test_slow_drift_never_passes_adjacent_only_check(self):
        c = CalibrationCollector("reference")
        c.arm()
        for i in range(80):
            self.assertIsNone(c.update([det(cx=100+i)], i*50))

    def test_miss_duplicate_and_class_conflict_reset(self):
        for bad in ([], [det(), det(cx=220)], [det(), det(1)]):
            with self.subTest(bad=bad):
                c = CalibrationCollector("reference")
                c.arm()
                for t in range(0, 950, 50):
                    c.update([det()], t)
                self.assertIsNone(c.update(bad, 950))
                self.assertEqual(len(c.window.frames), 0)
                self.assertIsNone(c.update([det()], 1000))

    def test_gap_and_backwards_clock_reset(self):
        for stamp in (1400, -50):
            c = CalibrationCollector("reference")
            c.arm()
            for t in range(0, 950, 50):
                c.update([det()], t)
            self.assertIsNone(c.update([det()], stamp))
            self.assertEqual(len(c.window.frames), 1)

    def test_size_change_and_shape_switch_reset(self):
        c = CalibrationCollector("reference")
        c.arm()
        for t in range(0, 950, 50):
            c.update([det()], t)
        self.assertIsNone(c.update([det(w=60)], 950))
        self.assertEqual(len(c.window.frames), 1)
        c.select(1)
        self.assertFalse(c.armed)
        self.assertEqual(len(c.window.frames), 0)

    def test_layout_stable_left_to_right(self):
        c = CalibrationCollector("layout")
        c.arm()
        for t in range(0, 1000, 50):
            self.assertIsNone(c.update(list(reversed(scene())), t))
        result = c.update(scene(), 1000)
        self.assertEqual([d["shape"] for d in result["observations"]], [3, 1, 2])

    def test_layout_missing_duplicate_overlap(self):
        self.assertIsNone(scene_order(scene()[:2]))
        self.assertIsNone(scene_order([det(1, 65), det(1), det(2, 255)]))
        self.assertIsNone(scene_order([det(1, 100), det(2, 120), det(3, 255)]))

    def test_nan_edge_low_confidence_rejected(self):
        for item in (det(cx=math.nan), det(cx=5), det(score=.59), det(score=math.inf)):
            self.assertEqual(valid_detections([item]), [])


class ConfigTests(unittest.TestCase):
    def test_save_round_trip_preserves_other_calibrations(self):
        with work_directory() as folder:
            path = str(Path(folder)/"calibration.json")
            self.assertEqual(load_config(path), defaults())
            cfg = save_record(defaults(), "reference", record([det(2, 223, 84)]), path)
            original = copy.deepcopy(cfg)
            cfg = save_record(cfg, "layout", record(scene()), path)
            self.assertEqual(cfg["references"], original["references"])
            self.assertEqual(load_config(path), cfg)
            self.assertIsNone(original["layout"])

    def test_corrupt_and_different_camera_rejected(self):
        with work_directory() as folder:
            path = Path(folder)/"calibration.json"
            path.write_text("broken", encoding="utf-8")
            with self.assertRaises(ValueError):
                load_config(str(path))
        cfg = calibrated()
        cfg["camera"]["fps"] = 30
        with self.assertRaises(ValueError):
            validate(cfg)

    def test_failed_atomic_replace_keeps_previous_file(self):
        with work_directory() as folder:
            path = str(Path(folder)/"calibration.json")
            cfg = save_record(defaults(), "reference", record([det()]), path)
            previous = Path(path).read_bytes()
            with patch("config.os.replace", side_effect=OSError("disk failure")):
                with self.assertRaises(OSError):
                    save_record(cfg, "layout", record(scene()), path)
            self.assertEqual(Path(path).read_bytes(), previous)
            self.assertFalse(Path(path+".tmp").exists())
            self.assertIsNone(cfg["layout"])

    def test_incomplete_or_invalid_record_not_written(self):
        for change in (lambda r: r.update(samples=19), lambda r: r.update(span_ms=999),
                       lambda r: r["observations"][0].update(center=[1, 2])):
            cfg = calibrated()
            change(cfg["references"]["2"])
            with self.assertRaises(ValueError):
                validate(cfg)


class ProtocolTests(unittest.TestCase):
    def test_direct_model_single_object_needs_no_calibration(self):
        s = RecognitionSession(defaults())
        s.handle(4)
        for t in (0, 50, 100):
            result = s.observe([det(2, 180, 130)], t)
        self.assertEqual(unpack(result), (4, 2, 1, 90, 20, 10, 0))

    def test_direct_model_current_three_objects_give_slot(self):
        s = RecognitionSession(defaults())
        s.handle(4)
        for t in (0, 50, 100):
            result = s.observe(scene(), t)
        self.assertEqual(unpack(result), (4, 2, 1, 90, 95, -20, 3))

    def test_fixed_qr_bytes(self):
        self.assertEqual(qr_frame().hex(" "), "a3 b3 01 01 03 02 00 00 00 00 00 00 07 c3")
        self.assertEqual(unpack(qr_frame())[:4], (1, 1, 3, 2))

    def test_fragmented_and_sticky_commands(self):
        p = CmdParser()
        self.assertEqual(p.feed(b"garbage\xa5\x04"), [])
        self.assertEqual(p.feed(b"\x00\x5aok\xa5\x00\x00\x5aO"), [(4, 0), ("ACK", 0), (0, 0)])
        self.assertEqual(p.feed(b"K"), [("ACK", 0)])
        self.assertEqual(p.feed(b"\xa5ok\x5a"), [(111, 107)])
        self.assertLessEqual(len(p.buf), 3)

    def test_wait_then_actual_center_and_slot(self):
        s = RecognitionSession(calibrated(), use_calibration=True)
        self.assertIsNone(s.observe(scene(), 0))
        s.handle(4, 0)
        for t in (0, 50):
            self.assertEqual(unpack(s.observe(scene(), t))[2], 0)
        self.assertEqual(unpack(s.observe(scene(), 100)), (4, 2, 1, 90, 32, 16, 3))
        moved = [det(3, 60), det(1, 150), det(2, 245)]
        self.assertEqual(unpack(s.observe(moved, 150))[4:7], (22, 16, 3))

    def test_no_calibration_no_valid_frame(self):
        for missing in ("reference", "layout"):
            cfg = calibrated()
            if missing == "reference":
                cfg["references"].clear()
            else:
                cfg["layout"] = None
            s = RecognitionSession(cfg, use_calibration=True)
            s.handle("ACK")
            for t in range(0, 2000, 50):
                self.assertEqual(unpack(s.observe(scene(), t))[2:], (0, 0, 0, 0, 0))

    def test_stop_repeat_and_shape_override(self):
        s = RecognitionSession(calibrated(), use_calibration=True)
        self.assertEqual(s.handle(5), qr_frame())
        s.handle(4, 2)
        s.observe(scene(), 0)
        s.handle(4, 2)
        s.observe(scene(), 50)
        self.assertEqual(unpack(s.observe(scene(), 100))[2], 1)
        s.handle(4, 1)
        self.assertEqual(unpack(s.observe(scene(), 150))[1:3], (1, 0))
        s.handle(0)
        self.assertIsNone(s.observe(scene(), 200))
        s.handle("ACK")
        self.assertEqual(s.shape, 2)

    def test_lost_jump_slot_change_and_gap_clear_confirmation(self):
        for frames, stamp in (([], 150), ([det(2, 220)], 150), (scene(), 500),
                              ([det(2, 65), det(1, 160), det(3, 255)], 150)):
            s = RecognitionSession(calibrated(), use_calibration=True)
            s.handle(4)
            for t in (0, 50, 100):
                s.observe(scene(), t)
            self.assertEqual(unpack(s.observe(frames, stamp))[2], 0)

    def test_partial_view_uses_position_never_saved_class(self):
        layout = calibrated()["layout"]
        selected = select_target([det(2, 65)], 2, layout)
        self.assertEqual(selected["slot"], 1)  # Stored slot1 had a waist drum.
        self.assertIsNone(select_target([det(2, 112)], 2, layout))
        self.assertIsNone(select_target([det(2, 65), det(2, 255)], 2, layout))


class FakeImage:
    def __init__(self):
        self.drawn = False
        self.saved_clean = False

    def save(self, path, quality=95):
        self.saved_clean = not self.drawn
        Path(path).write_bytes(b"fake clean camera JPEG")

    def draw_string(self, *args, **kwargs):
        self.drawn = True

    draw_rect = draw_string
    draw_cross = draw_string
    draw_line = draw_string


class FakeResource:
    def __init__(self, *args, **kwargs):
        self.closed = False
        self.img = FakeImage()

    def close(self): self.closed = True
    def hmirror(self, value): pass
    def vflip(self, value): pass
    def exp_mode(self, value): pass
    def awb_mode(self, value): pass
    def duty(self, value): pass
    def show(self, img): pass
    def width(self): return 640
    def height(self): return 480
    def read(self, **kwargs): return self.img


class FakeTouch(FakeResource):
    def read(self): return (0, 0, False)


class FakePort(FakeResource):
    def __init__(self):
        super().__init__()
        self.rx = b""
        self.tx = []
    def read(self, *args):
        result, self.rx = self.rx, b""
        return result
    def write(self, packet):
        self.tx.append(packet)
        return len(packet)


def fake_sdk():
    return NS(nn=NS(), comm=NS(), camera=NS(Camera=FakeResource, AeMode=NS(Auto=0), AwbMode=NS(Auto=0)),
              display=NS(Display=FakeResource), touchscreen=NS(TouchScreen=FakeTouch),
              image=NS(COLOR_WHITE=1, COLOR_GREEN=2, COLOR_YELLOW=3),
              pinmap=NS(set_pin_function=lambda *a: 0), err=NS(Err=NS(ERR_NONE=0)),
              pwm=NS(PWM=FakeResource), time=NS(sleep_ms=lambda t: None), app=NS(need_exit=lambda: False))


class FakeDetector(FakeResource):
    def detect(self, img): return scene()


class RuntimeTests(unittest.TestCase):
    def test_direct_mode_ignores_even_corrupt_old_calibration(self):
        with work_directory() as folder:
            path = Path(folder)/"calibration.json"
            path.write_text("invalid old calibration", encoding="utf-8")
            port = FakePort()
            v = Vision(fake_sdk(), "track", str(path), FakeDetector, lambda _: port)
            try:
                v.open()
                v.session.handle(4)
                for t in range(0, 501, 50):
                    v.process(v.cam.img, t)
                self.assertEqual(unpack(port.tx[-1])[2], 1)
                v.draw(v.cam.img, scene())
            finally:
                v.close()

    def test_both_calibrations_never_open_uart_and_save_clean_image(self):
        for mode in ("reference", "layout"):
            with work_directory() as folder:
                path = str(Path(folder)/"calibration.json")
                def forbidden(_): raise AssertionError("Calibration must not open UART")
                v = Vision(fake_sdk(), mode, path, FakeDetector, forbidden)
                try:
                    v.open()
                    self.assertIsNone(v.serial)
                    v.collector.arm()
                    for stamp in range(0, 1001, 50):
                        v.process(v.cam.img, stamp)
                    self.assertTrue(v.cam.img.saved_clean)
                    saved = load_config(path)
                    self.assertIsNotNone(saved["layout"] if mode == "layout" else saved["references"].get("2"))
                    self.assertEqual(len(list((Path(folder)/"captures").glob("*.jpg"))), 1)
                    v.draw(v.cam.img, scene())
                finally:
                    cam, light = v.cam, v.light
                    v.close()
                    self.assertTrue(cam.closed and light.closed)

    def test_tracking_fixed_qr_and_camera_loss_clears_validity(self):
        with work_directory() as folder:
            path = Path(folder)/"calibration.json"
            path.write_text(json.dumps(calibrated()), encoding="utf-8")
            port = FakePort()
            v = Vision(fake_sdk(), "track", str(path), FakeDetector, lambda _: port, use_calibration=True)
            try:
                v.open()
                self.assertEqual(port.tx, [qr_frame()])
                port.rx = b"\xa5\x04\x00\x5a"
                v.poll_uart()
                self.assertEqual(v.warmup, 20)
                v.warmup = 0
                port.rx = b"\xa5\x04\x00\x5a"
                v.poll_uart()
                self.assertEqual(v.warmup, 0)
                for stamp in (0, 50, 100):
                    v.process(v.cam.img, stamp)
                self.assertEqual(unpack(port.tx[-1])[2], 1)
                v.cam.img = None
                v.step()
                self.assertEqual(unpack(port.tx[-1])[2], 0)
                self.assertIsNone(v.session.target)
            finally:
                v.close()
            self.assertTrue(port.closed)

    def test_save_failure_does_not_claim_success(self):
        with work_directory() as folder:
            v = Vision(fake_sdk(), "reference", str(Path(folder)/"calibration.json"), FakeDetector)
            try:
                v.open()
                v.collector.arm()
                with patch("runtime.save_record", side_effect=OSError("disk full")):
                    for stamp in range(0, 1001, 50):
                        v.process(v.cam.img, stamp)
                self.assertIn("SAVE FAILED", v.message)
                self.assertEqual(v.config["references"], {})
            finally:
                v.close()

    def test_touch_coordinates_include_letterbox_and_snap(self):
        self.assertEqual(touch_to_image(320, 240, 640, 480), (160, 120))
        self.assertEqual(touch_to_image(320, 180, 640, 360), (160, 120))
        with work_directory() as folder:
            v = Vision(fake_sdk(), "reference", str(Path(folder)/"c.json"), FakeDetector)
            try:
                v.open()
                v.touch.read = lambda: (10, 440, True)
                v.poll_touch()
                self.assertTrue(v.collector.armed)
                v.collector.window.frames = [[det()]]
                v.poll_touch()  # Long press must not restart every frame.
                self.assertEqual(len(v.collector.window.frames), 1)
            finally:
                v.close()


class ModelTests(unittest.TestCase):
    def test_original_model_files_are_present(self):
        self.assertEqual(Path(find_model()).name, MODEL_FILES[0])

    def test_labels_actual_centers_synchronous_and_bucket_excluded(self):
        model = NS(labels=["cone", "bucket", "waist_drum", "cylinder"],
                   detect=lambda *a, **k: [NS(class_id=0, score=.91, x=100, y=40, w=30, h=70),
                                          NS(class_id=1, score=.95, x=10, y=10, w=50, h=80)])
        def create(**kwargs):
            self.assertFalse(kwargs["dual_buff"])
            return model
        d = Detector(NS(YOLO11=create), backend="sdk")
        self.assertEqual(d.detect(None), [dict(det(2, 115, 75, 30, 70, .91))])
        d.close()

    def test_unknown_labels_rejected_without_position_guess(self):
        with self.assertRaises(ValueError):
            Detector(NS(YOLO11=lambda **k: NS(labels=["0", "1", "2", "3"])), backend="sdk")


if __name__ == "__main__":
    unittest.main()
