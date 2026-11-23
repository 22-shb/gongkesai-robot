"""Exercise the real camera entry, wire parser and controller with a simulated chassis."""
import ctypes as C
import io
import itertools
import math
import sys
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import mock_open, patch

import numpy as np
from camera_harness import SOURCE, load

MODEL_LABELS = ("ball_red", "ball_green", "ball_blue", "target_red", "target_green", "target_blue")
DEFAULT_LABELS = ("cylinder", "cone", "waist_drum", "bucket")
MAIX_RUN = Path(__file__).with_name("output") / "maixpy_run"

DLL = C.CDLL(str(Path(__file__).with_name("output") / "sim_b.dll"))
DLL.sim_raw.restype = DLL.sim_origin.restype = DLL.sim_m1.restype = C.c_int64
DLL.sim_rpm.restype = C.c_float
DLL.sim_rx.argtypes = (C.c_char_p, C.c_uint)


class Plant:
    def __init__(self, order, positions=(250, 420, 665)):
        DLL.sim_reset()
        self.order = order
        self.positions = positions
        self.model_failed = False
        self.hide_middle = False
        self.bucket_case = "valid"
        self.bucket_dx = 0
        self.models_loaded = []
        self.frames = []
        self.phases = set()
        self.return_speeds = []
        self.replay_speeds = []
        self.turn_seen = False
        self.held_at_turn = False
        self.cmds_seen = self.frames_seen = 0
        self.h = load(maix_extra={"comm": S(rm_default_comm_listener=lambda: True)})
        self.h.ns["REF_BALL"] = (223, 84)  # Fixed geometry for the simulated track.
        self.h.ns["LOCK_EXPOSURE"] = False
        self.h.v.preview_due = False
        self.h.v.bucket_reference.reference = dict(cx=160, cy=80, size=72)
        self.h.v.ball_candidates = self.h.ns["Vision"].ball_candidates.__get__(self.h.v)
        self.h.maix.nn = S(YOLO11=self.load_model, NN=self.load_bucket_model)
        self.h.maix.tensor = S(tensor_to_numpy_float32=lambda data, copy: data)
        self.h.ns["image"].Fit = S(FIT_CONTAIN=1)

    def load_model(self, model, **kwargs):
        filename = Path(model).name
        self.models_loaded.append(filename)
        if filename == "model_11175.mud":
            return S(labels=MODEL_LABELS, detect=self.detect)
        if filename == "hostage_yolo11s.mud":
            def fail(*args, **kwargs):
                raise RuntimeError("Invalid arguments: Tensors get tensor idx error")
            return S(labels=DEFAULT_LABELS, detect=fail)
        raise AssertionError(filename)

    def load_bucket_model(self, model, **kwargs):
        filename = Path(model).name
        self.models_loaded.append(filename)
        assert filename == "hostage_yolo11s.mud"
        return S(extra_info_labels=lambda: DEFAULT_LABELS,
                 extra_info=lambda: {"mean": "0,0,0", "scale": "0.0039215686,0.0039215686,0.0039215686"},
                 inputs_info=lambda: [S(shape=(1, 3, 256, 320))],
                 forward_image=self.bucket_tensors)

    def bucket_tensors(self, img, mean, scale, fit, copy_result):
        assert fit == 1 and not copy_result
        scores = np.zeros((1, 4, 1680), dtype=np.float32)
        distances = np.zeros((1, 4, 1680, 1), dtype=np.float32)
        for box in self.detect_bucket(img):
            top = box.y + 8
            col, row = int((box.x + box.w / 2) // 8), int((top + box.h / 2) // 8)
            anchor_x, anchor_y = (col + 0.5) * 8, (row + 0.5) * 8
            index = row * 40 + col
            scores[0, box.class_id, index] = box.score
            distances[0, :, index, 0] = ((anchor_x - box.x) / 8, (anchor_y - top) / 8,
                                         (box.x + box.w - anchor_x) / 8,
                                         (top + box.h - anchor_y) / 8)
        return {"/model.23/Sigmoid_output_0": scores, "/model.23/dfl/conv/Conv_output_0": distances}

    def detect_bucket(self, img, **kwargs):
        if self.bucket_case == "inference_failed":
            raise RuntimeError("test bucket inference failure")
        if self.bucket_case == "missing":
            return []
        if self.bucket_case == "two_buckets":
            return [S(class_id=3, score=.9, x=x, y=50, w=72, h=60) for x in (124, 215)]
        return [S(class_id=0 if self.bucket_case == "other_class" else 3,
                  score=.4 if self.bucket_case == "low_score" else .9,
                  x=124 + self.bucket_dx,
                  y=160 if self.bucket_case == "wheel_area" else 50,
                  w=36 if self.bucket_case == "wrong_size" else 72,
                  h=30 if self.bucket_case == "wrong_size" else 60)]

    def forward(self):
        wheel_mm = [(DLL.sim_raw(i) - DLL.sim_origin(i)) * (1 if i < 2 else -1) * math.pi * 80 / 65536
                    for i in range(4)]
        return sum(wheel_mm) / 4

    def detect(self, img, **kwargs):
        if self.model_failed:
            raise RuntimeError("test inference failure")
        out = []
        for i, color in enumerate(self.order):
            if DLL.sim_carrying() and (color == 3 or (i == 1 and self.hide_middle)):
                continue
            x = self.positions[i] - 2 * self.forward()
            if 12 <= x < 308:
                out.append(S(class_id=color - 1, score=.9, x=x - 15, y=69, w=30, h=30))
        self.frames.append(tuple(d.class_id + 1 for d in out))
        return out

    def step(self):
        DLL.sim_step(20)
        self.h.clock.now = DLL.sim_now()
        phase = DLL.sim_phase()
        self.phases.add(phase)
        if phase == 12:
            self.return_speeds.append(DLL.sim_rpm(0))
        if phase == 17:
            self.replay_speeds.append(DLL.sim_rpm(0))
        if DLL.sim_m1() < 0 and not self.turn_seen:
            self.turn_seen = True
            self.held_at_turn = DLL.sim_jaw() == 0
        count = DLL.sim_tx_count()
        if count != self.cmds_seen:
            self.h.v.serial.rx = bytes([0xA5, DLL.sim_cmd(), DLL.sim_token(), 0x5A])
        self.cmds_seen = count
        self.h.v.poll_uart()
        with patch.dict(sys.modules, maix=self.h.maix), redirect_stdout(io.StringIO()):
            self.h.v.step_ball()
        for frame in self.h.v.serial.tx[self.frames_seen:]:
            DLL.sim_rx(frame, len(frame))
        self.frames_seen = len(self.h.v.serial.tx)

    def until(self, predicate, steps=3600):
        for _ in range(steps):
            self.step()
            if DLL.sim_fault():
                raise AssertionError(("controller fault", DLL.sim_fault_from(), DLL.sim_single_error(), DLL.sim_error(), DLL.sim_now(), self.h.v.single_ball.order, DLL.sim_cmd(), DLL.sim_picked_slot()))
            if predicate():
                return
        raise AssertionError(("timeout", DLL.sim_phase(), DLL.sim_trace(), self.h.v.single_ball.order, self.forward()))


class SweepTests(unittest.TestCase):
    def test_idle_preview_shows_current_grab_reference(self):
        h = load(maix_extra={"comm": S(rm_default_comm_listener=lambda: True)})
        h.ns["REF_BALL"] = (228, 80)
        h.maix.app.need_exit = iter((False, True)).__next__
        h.v.run()
        calls = h.shows[0].draw_calls
        self.assertIn(("draw_cross", (228, 80, h.maix.image.COLOR_GREEN, 12, 2)), calls)
        self.assertTrue(any("GRAB REF X=228 Y=80" in args for _, args in calls))
        self.assertEqual(h.v.serial.tx, [])

    def test_maixvision_single_file_run_loads_both_models(self):
        with patch.dict(sys.modules, ball_yolo=None, yolo_engine=None, yolo_logic=None, cv2=None):
            plant = Plant((1, 3, 2))
            plant.h.ns["__file__"] = str(MAIX_RUN / "main.py")
            plant.h.ns["TASK_MODEL_DIR"] = str(SOURCE.parent / "models")
            plant.until(DLL.sim_done)
            self.assertEqual(plant.models_loaded, ["model_11175.mud", "hostage_yolo11s.mud"])

    def test_missing_models_keep_sweep_stopped_and_log_the_path(self):
        plant = Plant((1, 3, 2))
        plant.h.ns["__file__"] = str(MAIX_RUN / "main.py")
        plant.h.ns["TASK_MODEL_DIR"] = str(MAIX_RUN)
        plant.until(lambda: plant.h.v.ball_model_error is not None)
        self.assertIn(str(MAIX_RUN / "model_11175.mud"), plant.h.v.ball_model_error)
        self.assertEqual(DLL.sim_rpm(0), 0)
        self.assertEqual(plant.models_loaded, [])

    def check_delivery(self, order):
        plant = Plant(order)
        picked = order.index(3) + 1
        plant.until(DLL.sim_done)
        self.assertEqual(DLL.sim_picked_slot(), picked)
        self.assertTrue(plant.turn_seen and plant.held_at_turn)
        self.assertEqual(DLL.sim_jaw(), 60)
        expected = ["model_11175.mud"] if DLL.sim_fixed_drop() else ["model_11175.mud", "hostage_yolo11s.mud"]
        self.assertEqual(plant.models_loaded, expected)
        self.assertEqual(plant.h.v.single_ball.order[:2], list(order[:2]))
        self.assertTrue(any(len(f) == 1 for f in plant.frames))
        self.assertTrue(all(len(f) <= 2 for f in plant.frames))
        if picked == 1:
            self.assertTrue(any(v > 0 for v in plant.return_speeds))
            self.assertNotIn(17, plant.phases)
        elif picked == 2:
            self.assertNotIn(12, plant.phases)
            self.assertNotIn(17, plant.phases)
        else:
            self.assertTrue(any(v < 0 for v in plant.replay_speeds))
            self.assertEqual(plant.h.v.single_ball.order, list(order))
        return plant

    def test_three_balls_across_frames_for_every_color_order(self):
        for order in itertools.permutations((1, 2, 3)):
            with self.subTest(order=order):
                plant = self.check_delivery(order)
                if order.index(3) > 0:
                    self.assertTrue(any(len(frame) == 2 for frame in plant.frames))

    def test_only_two_balls_and_either_is_target(self):
        for order in ((3, 1), (1, 3)):
            with self.subTest(order=order):
                self.check_delivery(order)

    @unittest.skipUnless(DLL.sim_fixed_drop(), "fixed-pose firmware")
    def test_fixed_drop_keeps_jaw_closed_until_arm_finishes(self):
        for order in ((3, 1, 2), (1, 3, 2), (1, 2, 3)):
            with self.subTest(order=order):
                plant = Plant(order)
                plant.until(lambda: DLL.sim_phase() == 14)
                self.assertTrue(plant.held_at_turn)
                self.assertEqual(DLL.sim_jaw(), 0)
                self.assertEqual(DLL.sim_rpm(0), 0)
                plant.until(DLL.sim_done)
                self.assertEqual(DLL.sim_jaw(), 60)
                self.assertEqual(plant.models_loaded, ["model_11175.mud"])
                self.assertTrue({10, 11}.isdisjoint(plant.phases))

    def test_both_side_targets_can_return_to_middle_at_50_then_ramp_to_stop(self):
        for order, positions, direction in (((3, 1, 2), (250, 610, 920), 1),
                                            ((1, 2, 3), (250, 460, 860), -1)):
            with self.subTest(order=order):
                plant = Plant(order, positions)
                plant.until(lambda: DLL.sim_phase() in (12, 17))
                speeds = [DLL.sim_rpm(0)]
                while DLL.sim_phase() in (12, 17):
                    plant.step()
                    self.assertFalse(DLL.sim_fault())
                    speeds.append(DLL.sim_rpm(0))
                    self.assertLessEqual(len(speeds), 1500)
                self.assertIn(50 * direction, speeds)
                self.assertTrue(all(abs(a - b) <= 3 for a, b in zip(speeds, speeds[1:])))
                self.assertEqual(DLL.sim_phase(), 13)
                self.assertEqual(DLL.sim_rpm(0), 0)
                self.assertAlmostEqual(round(positions[1] - 2 * plant.forward()), 223, delta=3)
                plant.until(DLL.sim_done)

    def test_unseen_target_does_not_grab_a_different_color(self):
        plant = Plant((1, 2))
        for _ in range(500):
            plant.step()
        self.assertEqual(plant.h.v.single_ball.order, [1, 2])
        self.assertEqual(DLL.sim_picked_slot(), 255)
        self.assertFalse(plant.turn_seen)

    def test_failed_inference_stops_scan(self):
        plant = Plant((1, 2, 3), positions=(470, 615, 800))
        plant.until(lambda: DLL.sim_rpm(0) == 50)
        plant.model_failed = True
        for _ in range(40):
            plant.step()
        self.assertEqual(DLL.sim_rpm(0), 0)
        self.assertEqual(DLL.sim_picked_slot(), 255)

    def test_sweep_ramps_from_50_to_30_then_to_zero(self):
        plant = Plant((1, 2, 3), positions=(470, 615, 800))
        plant.until(lambda: DLL.sim_rpm(0) == 50)
        self.assertEqual([DLL.sim_rpm(i) for i in range(4)], [50] * 4)
        plant.until(lambda: plant.h.v.single_ball.ball_seen)
        previous = 50
        for _ in range(15):
            plant.step()
            speed = DLL.sim_rpm(0)
            self.assertLessEqual(previous - speed, 3)
            self.assertTrue(30 <= speed <= previous)
            previous = speed
        self.assertEqual([DLL.sim_rpm(i) for i in range(4)], [30] * 4)
        plant.positions = (1000, 1200, 1400)  # Valid frames with all balls out of view.
        for _ in range(10):
            plant.step()
            self.assertEqual([DLL.sim_rpm(i) for i in range(4)], [30] * 4)
        # Empty but fresh frames after a known target is lost request a normal stop.
        plant.h.v.single_ball.order.append(3)
        previous = 30
        for _ in range(24):
            plant.step()
            speed = DLL.sim_rpm(0)
            self.assertLessEqual(previous - speed, 3)
            self.assertTrue(0 <= speed <= previous)
            previous = speed
        self.assertEqual([DLL.sim_rpm(i) for i in range(4)], [0] * 4)
        self.assertEqual(DLL.sim_picked_slot(), 255)

    def test_scan_stale_uart_stops_without_waiting_for_ramp(self):
        plant = Plant((1, 2, 3), positions=(470, 615, 800))
        plant.until(lambda: DLL.sim_rpm(0) == 50)
        for _ in range(14):
            DLL.sim_step(20)
        self.assertEqual(DLL.sim_rpm(0), 50)
        for _ in range(3):
            DLL.sim_step(20)
        self.assertEqual(DLL.sim_rpm(0), 0)

    def test_grab_commit_waits_until_wheel_ramp_reaches_zero(self):
        plant = Plant((1, 2, 3), positions=(470, 615, 800))
        plant.until(lambda: DLL.sim_rpm(0) == 50)
        plant.h.v.ball_candidates = lambda _: {3: [(3, 223, 84, 30, 1, (208, 69, 30, 30))]}
        plant.until(lambda: DLL.sim_phase() == 2)
        self.assertGreater(DLL.sim_rpm(0), 0)
        while DLL.sim_rpm(0) > 0:
            self.assertNotEqual(DLL.sim_cmd(), 0x88)
            self.assertEqual(DLL.sim_picked_slot(), 255)
            plant.step()
        plant.until(lambda: DLL.sim_cmd() == 0x88)
        self.assertEqual([DLL.sim_rpm(i) for i in range(4)], [0] * 4)

    def test_camera_restart_during_scan_cannot_renumber(self):
        plant = Plant((1, 2, 3))
        plant.until(lambda: plant.h.v.single_ball.order == [1] and DLL.sim_rpm(0) > 0)
        plant.h.v.single_ball.reset()
        for _ in range(40):
            plant.step()
        self.assertEqual(DLL.sim_rpm(0), 0)
        self.assertEqual(plant.h.v.single_ball.order, [])
        self.assertEqual(DLL.sim_picked_slot(), 255)

    def test_no_middle_after_replay_holds_gripper(self):
        plant = Plant((1, 2, 3))
        plant.hide_middle = True
        plant.until(lambda: DLL.sim_phase() == 12)
        for _ in range(50):
            plant.step()
        self.assertEqual(DLL.sim_rpm(0), 0)
        self.assertEqual(DLL.sim_jaw(), 0)
        self.assertFalse(plant.turn_seen)

    def test_bucket_requires_one_fresh_yolo_box_matching_calibrated_scale(self):
        plant = Plant((1, 3, 2))
        plant.bucket_dx = 15
        plant.until(lambda: DLL.sim_phase() == 10 and DLL.sim_rpm(0) != 0)
        self.assertEqual(DLL.sim_jaw(), 0)
        plant.bucket_dx = 0
        for case in ("missing", "other_class", "low_score", "wheel_area",
                     "two_buckets", "wrong_size", "inference_failed"):
            with self.subTest(case=case):
                plant.bucket_case = case
                for _ in range(15):
                    plant.step()
                self.assertEqual(DLL.sim_rpm(0), 0)
                self.assertEqual(DLL.sim_jaw(), 0)
                self.assertIsNone(plant.h.v.bin_detection)
        plant.bucket_case = "valid"
        plant.until(DLL.sim_done)
        self.assertEqual(DLL.sim_jaw(), 60)

    def test_uncalibrated_yolo_bucket_holds_until_three_centered_frames(self):
        plant = Plant((1, 3, 2))
        plant.h.v.bucket_reference.reference = None
        plant.until(lambda: plant.h.v.bin_tx_count > 0)
        for _ in range(12):
            plant.step()
            self.assertEqual(DLL.sim_jaw(), 0)
            self.assertEqual(DLL.sim_rpm(0), 0)
        plant.h.v.bucket_reference.reference = dict(cx=160, cy=80, size=72)
        for _ in range(2):
            plant.step()
            self.assertEqual(plant.h.v.serial.tx[-1][3], 0)
            self.assertEqual(DLL.sim_jaw(), 0)
        plant.step()
        self.assertEqual(plant.h.v.serial.tx[-1][3], 1)
        plant.until(DLL.sim_done)

    def test_calibration_requires_20_stable_box_centers_and_rejects_legacy_rim(self):
        plant = Plant((1, 3, 2))
        ns = plant.h.ns
        with patch("builtins.open", mock_open(read_data='{"schema":2,"cx":160,"cy":80,"size":56}')):
            reference = ns["BucketReference"]("reference.json")
        self.assertIsNone(reference.reference)
        bucket = ns["YoloDetection"]("bucket", 0.9, 124, 50, 72, 60)
        with patch("builtins.open", mock_open()) as opened, patch.object(ns["os"], "replace") as replace:
            for _ in range(10):
                reference.teach(bucket)
            reference.teach(None)
            for _ in range(19):
                reference.teach(bucket)
            self.assertFalse(reference.saved)
            reference.teach(bucket)
        self.assertEqual(reference.reference, dict(cx=160, cy=80, size=72))
        self.assertTrue(reference.saved)
        opened.assert_called_once_with("reference.json.tmp", "w", encoding="utf-8")
        replace.assert_called_once_with("reference.json.tmp", "reference.json")

    def test_dimmer_ball_exposure_is_restored_before_bucket_alignment(self):
        plant = Plant((1, 3, 2))
        vision = plant.h.v
        camera_calls = []
        plant.h.ns["LOCK_EXPOSURE"] = True
        plant.h.maix.camera.AeMode = S(Auto="ae-auto")
        plant.h.maix.camera.AwbMode = S(Auto="awb-auto", Manual="awb-manual")
        vision.cam.exp_mode = lambda mode: camera_calls.append(mode)
        vision.cam.awb_mode = lambda mode: camera_calls.append(mode)
        vision.cam.exposure = lambda value=None: 8000 if value is None else camera_calls.append(("exp", value))
        vision.cam.gain = lambda value=None: 6500 if value is None else camera_calls.append(("gain", value))

        vision.lock_wait = 1
        vision.step_lock()
        self.assertEqual(camera_calls, [("exp", 6000), ("gain", 6500), "awb-manual"])
        self.assertEqual(vision.bin_tx_count, 0)
        plant.until(lambda: vision.bin_tx_count > 0)
        self.assertEqual(camera_calls, [("exp", 6000), ("gain", 6500), "awb-manual", ("exp", 8000)])
        plant.until(DLL.sim_done)

    def test_reappearance_and_reversed_or_duplicate_frames(self):
        plant = Plant((1, 2, 3))
        scan = plant.h.v.single_ball

        def ball(color, x):
            return (color, x, 84, 30, 1, (x - 15, 69, 30, 30))

        for t in range(0, 150, 50):
            scan.observe({2: [ball(2, 100)]}, t)
        for t in range(150, 300, 50):
            scan.observe({2: [ball(2, 30)], 3: [ball(3, 170)]}, t)
        self.assertEqual(scan.order, [2, 3])
        for t in range(300, 450, 50):
            scan.observe({2: [ball(2, 30)], 3: [ball(3, 140)], 1: [ball(1, 250)]}, t)
        scan.observe({3: [ball(3, 110)]}, 450)
        scan.observe({2: [ball(2, 230)]}, 500)
        self.assertEqual(scan.order, [2, 3, 1])
        self.assertEqual(scan.observe({3: [ball(3, 90)], 2: [ball(2, 220)]}, 550), ({}, False))
        self.assertEqual(scan.observe({2: [ball(2, 20), ball(2, 80)]}, 600), ({}, False))


if __name__ == "__main__":
    unittest.main(verbosity=2)


