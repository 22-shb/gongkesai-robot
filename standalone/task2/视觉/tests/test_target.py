# -*- coding: utf-8 -*-
import importlib.util
from pathlib import Path
import struct
from types import SimpleNamespace
import sys
import unittest
from unittest.mock import patch

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from detection import detect_targets

spec = importlib.util.spec_from_file_location("target_app", ROOT / "main.py")
target = importlib.util.module_from_spec(spec)
spec.loader.exec_module(target)


def scene(center=(160, 110), axes=(50, 50), rings=2, color=(0, 220, 0)):
    frame = np.full((240, 320, 3), 100, np.uint8)
    cv2.rectangle(frame, (5, 195), (95, 235), (0, 220, 0), -1)  # 同色地面
    cv2.ellipse(frame, center, axes, 0, 0, 360, color, -1)
    face = (int(axes[0] * 0.60), int(axes[1] * 0.60))
    cv2.ellipse(frame, center, face, 0, 0, 360, (20, 20, 20), -1)
    cv2.ellipse(frame, center, (face[0] - 2, face[1] - 2), 0, 0, 360, (210, 210, 210), -1)
    for radius in (0.24, 0.48)[:rings]:
        cv2.ellipse(frame, center, (int(axes[0] * radius), int(axes[1] * radius)),
                    0, 0, 360, (20, 20, 20), 2)
    return frame


def detection(center=(180.0, 110.0), color=2):
    return {"center": center, "color": color, "confidence": 90, "size": 80,
            "rect": (140, 70, 80, 80)}


class ProtocolTests(unittest.TestCase):
    def test_signed_little_endian_and_checksum(self):
        packet = target.pack_frame(3, 2, 1, 90, -103, 7, 119)
        self.assertEqual(len(packet), 14)
        self.assertEqual(packet[:2], b"\xa3\xb3")
        self.assertEqual(packet[-1], 0xC3)
        self.assertEqual(sum(packet[2:12]) & 255, packet[12])
        self.assertEqual(struct.unpack("<BBBBhhH", packet[2:12]), (3, 2, 1, 90, -103, 7, 119))

    def test_saturation(self):
        body = target.pack_frame(3, dx=-99999, dy=99999, size=99999)[2:12]
        self.assertEqual(struct.unpack("<BBBBhhH", body)[4:], (-32768, 32767, 65535))

    def test_split_ack_and_coalesced_commands(self):
        parser = target.CmdParser()
        result = []
        for value in b"garbage\xa5\x03\x02\x5aOk\r\n\xa5\x00\x00\x5aok":
            result.extend(parser.feed(bytes((value,))))
        self.assertEqual(result, [(3, 2), ("ACK", 0), (0, 0), ("ACK", 0)])

    def test_framed_payload_is_not_ack(self):
        parser = target.CmdParser()
        self.assertEqual(parser.feed(b"\xa5ok\x5a"), [(0x6F, 0x6B)])

    def test_noise_and_bad_frame_resync(self):
        parser = target.CmdParser()
        self.assertEqual(parser.feed(b"x" * 10000 + b"\xa5\x03\x02\x00ok"), [("ACK", 0)])
        self.assertLessEqual(len(parser.buf), 3)


class SessionTests(unittest.TestCase):
    def test_explicit_green_waits_for_ok(self):
        session = target.TargetSession(color=2)
        self.assertEqual(session.color, 2)
        for command in ((3, 2), (1, 0), (ord("8"), 0)):
            session.handle(*command)
        self.assertEqual(session.state, "WAIT_OK")
        self.assertIsNone(session.observe(detection()))
        session.handle("ACK")
        for _ in range(target.CONFIRM_FRAMES - 1):
            self.assertEqual(session.observe(detection())[4], 0)
        packet = session.observe(detection())
        self.assertEqual(packet[2:5], bytes((3, 2, 1)))
        self.assertEqual(struct.unpack_from("<hh", packet, 6), (20, -10))

    def test_optional_uart_color_change_rearms_handshake(self):
        session = target.TargetSession(color=2, allow_override=True)
        session.handle("ACK")
        session.handle(3, 3)
        self.assertEqual((session.state, session.color), ("WAIT_OK", 3))
        self.assertIsNone(session.observe(detection(color=3)))
        session.handle("ACK")
        self.assertEqual(session.state, "TRACK")

    def test_stop_requires_new_ok_and_new_observations(self):
        session = target.TargetSession(color=2)
        session.handle("ACK")
        for _ in range(target.CONFIRM_FRAMES):
            packet = session.observe(detection())
        self.assertEqual(packet[4], 1)
        session.handle(0)
        self.assertIsNone(session.observe(detection()))
        session.handle("ACK")
        self.assertEqual(session.observe(detection())[4], 0)

    def test_lost_and_jump_clear_stability_and_coordinates(self):
        session = target.TargetSession(color=2)
        session.handle("ACK")
        for _ in range(target.CONFIRM_FRAMES):
            session.observe(detection())
        lost = session.observe(None)
        self.assertEqual(lost, target.pack_frame(3, 2, 0))
        self.assertEqual(session.observe(detection())[4], 0)
        for _ in range(target.CONFIRM_FRAMES):
            session.observe(detection())
        self.assertEqual(session.observe(detection(center=(70, 80)))[4], 0)

    def test_duplicate_ok_and_same_color_do_not_interrupt_tracking(self):
        session = target.TargetSession(color=2)
        session.handle("ACK")
        for _ in range(target.CONFIRM_FRAMES):
            session.observe(detection())
        session.handle("ACK")
        session.handle(3, 2)
        self.assertEqual(session.observe(detection())[4], 1)



class DetectorTests(unittest.TestCase):
    def test_green_rings_and_ground_rejection(self):
        found = detect_targets(scene(), 2)
        self.assertEqual(len(found), 1)
        self.assertLess(np.linalg.norm(np.array(found[0]["center"]) - (160, 110)), 1.5)
        self.assertGreaterEqual(found[0]["rings"], 2)

    def test_perspective_ellipse(self):
        found = detect_targets(scene(axes=(38, 52)), 2)
        self.assertEqual(len(found), 1)
        self.assertLess(np.linalg.norm(np.array(found[0]["center"]) - (160, 110)), 1.5)

    def test_solid_circle_and_empty_or_single_ring_face_rejected(self):
        frame = np.full((240, 320, 3), 100, np.uint8)
        cv2.circle(frame, (160, 110), 50, (0, 220, 0), -1)
        self.assertEqual(detect_targets(frame, 2), [])
        self.assertEqual(detect_targets(scene(rings=0), 2), [])
        self.assertEqual(detect_targets(scene(rings=1), 2), [])

    def test_wrong_color_and_clipped_target_rejected(self):
        self.assertEqual(detect_targets(scene(color=(0, 0, 220)), 2), [])
        self.assertEqual(detect_targets(scene(center=(10, 110)), 2), [])

    def test_red_blue_configuration(self):
        for color, bgr in ((1, (0, 0, 220)), (3, (220, 0, 0))):
            self.assertEqual(len(detect_targets(scene(color=bgr), color)), 1)

    def test_choice_follows_nearest_previous_center(self):
        a, b = detection((20, 40)), detection((200, 70))
        self.assertIs(target.choose_target([a, b], (190, 75)), b)


class FakeSerial:
    def __init__(self):
        self.rx = []
        self.tx = []
        self.closed = False

    def read(self, length, timeout):
        return self.rx.pop(0) if self.rx else b""

    def write(self, data):
        self.tx.append(data)
        return len(data)

    def close(self):
        self.closed = True


class FakeCamera:
    def __init__(self):
        self.no_frame = False
        self.reads = []
        self.locks = []
        self.closed = False

    def read(self, **kwargs):
        self.reads.append(kwargs)
        return None if self.no_frame else object()

    def exp_mode(self, value):
        pass

    def awb_mode(self, value):
        pass

    def exposure(self, value=None):
        self.locks.append(("exposure", value))
        return 1000

    def gain(self, value=None):
        self.locks.append(("gain", value))
        return 1

    def close(self):
        self.closed = True


def fake_vision():
    clock = SimpleNamespace(now=0)
    sdk = SimpleNamespace(
        camera=SimpleNamespace(AeMode=SimpleNamespace(Auto=1), AwbMode=SimpleNamespace(Auto=1, Manual=0)),
        time=SimpleNamespace(ticks_ms=lambda: clock.now))
    vision = target.Vision(sdk)
    vision.session = target.TargetSession(color=2)
    vision.target_classes = {1: 3, 2: 4, 3: 5}
    vision.model = SimpleNamespace(detect=lambda img, **kwargs: [
        SimpleNamespace(class_id=4, x=110, y=60, w=100, h=100, score=.85),
        SimpleNamespace(class_id=1, x=20, y=20, w=40, h=40, score=.99),
        SimpleNamespace(class_id=5, x=200, y=20, w=50, h=50, score=.98),
    ])
    vision.serial = FakeSerial()
    vision.cam = FakeCamera()
    vision.disp = SimpleNamespace(show=lambda img: None, close=lambda: None)
    vision.draw = lambda img, detection: None
    vision.log = lambda *args: None
    return vision, clock


class RuntimeTests(unittest.TestCase):
    def test_real_step_wait_split_ok_warmup_and_report(self):
        vision, clock = fake_vision()
        vision.step()
        self.assertEqual(vision.serial.tx, [])
        vision.serial.rx = [b"o"]
        vision.step()
        self.assertEqual(vision.serial.tx, [])
        vision.serial.rx = [b"k"]
        vision.step()
        self.assertEqual(vision.session.state, "TRACK")
        for _ in range(target.LOCK_WARMUP_FRAMES - 1):
            vision.step()
        self.assertTrue(all(packet[4] == 0 for packet in vision.serial.tx))
        self.assertEqual(vision.cam.locks, [])  # AE stays active in the bright field.
        for _ in range(target.CONFIRM_FRAMES):
            vision.step()
        self.assertEqual(vision.serial.tx[-1], target.pack_frame(3, 2, 1, 85, 0, -10, 100))
        self.assertEqual(vision.cam.reads[-1]["block_ms"], target.CAM_READ_TIMEOUT_MS)

    def test_camera_loss_invalidates_previous_hit(self):
        vision, clock = fake_vision()
        vision.session.handle("ACK")
        for _ in range(target.CONFIRM_FRAMES):
            vision.step()
        self.assertEqual(vision.serial.tx[-1][4], 1)
        vision.cam.no_frame = True
        vision.step()
        self.assertEqual(vision.serial.tx[-1], target.pack_frame(3, 2, 0))
        vision.cam.no_frame = False
        vision.step()
        self.assertEqual(vision.serial.tx[-1][4], 0)

    def test_preview_failure_does_not_stop_uart(self):
        vision, clock = fake_vision()
        vision.session.handle("ACK")
        def fail(img):
            raise RuntimeError("preview disconnected")
        vision.disp.show = fail
        for _ in range(target.CONFIRM_FRAMES):
            clock.now += 200
            vision.step()
        self.assertEqual(vision.serial.tx[-1][4], 1)
        self.assertEqual(vision.display_errors, target.CONFIRM_FRAMES)

    def test_stop_and_ok_in_same_read_resets_stability(self):
        vision, clock = fake_vision()
        vision.session.handle("ACK")
        for _ in range(target.CONFIRM_FRAMES):
            vision.step()
        vision.serial.rx = [b"\xa5\x00\x00\x5aok"]
        vision.step()
        self.assertEqual(vision.serial.tx[-1][4], 0)
        self.assertEqual(vision.lock_wait, target.LOCK_WARMUP_FRAMES - 1)

    def test_short_write_fails_and_close_is_idempotent(self):
        vision, clock = fake_vision()
        vision.serial.write = lambda packet: 5
        with self.assertRaises(RuntimeError):
            vision.send(target.pack_frame(3))
        serial, cam = vision.serial, vision.cam
        vision.close()
        vision.close()
        self.assertTrue(serial.closed and cam.closed)


if __name__ == "__main__":
    unittest.main()
