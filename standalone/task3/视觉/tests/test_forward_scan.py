import struct
import unittest

from config import defaults
from protocol import FORWARD_MODE, RecognitionSession


def detection(shape, x):
    return {"shape": shape, "center": [x, 120], "rect": [x - 12, 96, 24, 48], "score": .9}


def frame(packet):
    mode, shape, valid, score, dx, dy, slot = struct.unpack("<BBBBhhH", packet[2:12])
    assert (mode, shape) == (FORWARD_MODE, 2)
    return valid, dx, dy, slot


class ForwardScanTests(unittest.TestCase):
    def setup_session(self):
        session = RecognitionSession(defaults(), staged_slots=True, require_ok=True)
        session.handle(FORWARD_MODE, 2)
        self.assertIsNone(session.observe([detection(2, 160)], 0))
        session.handle("ACK")
        return session

    def test_blank_start_and_moving_non_target_keep_cruise_heartbeat(self):
        session = self.setup_session()
        self.assertEqual(frame(session.observe([], 0)), (0, 0, 0, 1))
        for i, stamp in enumerate(range(50, 401, 50)):
            packet = session.observe([detection(1, 170-5*i)], stamp)
            self.assertEqual(frame(packet), (0, 0, 0, 1))
        self.assertEqual(session.slots.mapping, {1: 1})
        overlapping = [detection(1, 120), detection(3, 130)]
        self.assertEqual(frame(session.observe(overlapping, 450)), (0, 0, 0, 1))
        self.assertEqual(frame(session.observe([], 500, healthy=False)), (0, 0, 0, 0))

    def test_single_left_target_gets_slot_one(self):
        session = self.setup_session()
        for stamp in range(0, 351, 50):
            packet = session.observe([detection(2, 160)], stamp)
        self.assertEqual(frame(packet), (1, 0, 0, 1))

    def test_full_scene_resolves_right_pair_and_keeps_global_slot(self):
        session = self.setup_session()
        for stamp in range(0, 351, 50):
            packet = session.observe([detection(1, 100)], stamp)
        self.assertEqual(frame(packet), (0, 0, 0, 1))
        for i, stamp in enumerate(range(400, 751, 50)):
            packet = session.observe([detection(1, 65-i), detection(3, 140-i), detection(2, 215-i)], stamp)
        self.assertEqual(frame(packet), (1, 48, 0, 3))
        packet = session.observe([detection(3, 132), detection(2, 207)], 800)
        self.assertEqual(frame(packet), (1, 47, 0, 3))
        self.assertEqual(frame(session.observe([], 850, healthy=False)), (0, 0, 0, 0))

    def test_right_pair_resolves_after_single_left_seed(self):
        session = self.setup_session()
        for stamp in range(0, 351, 50):
            session.observe([detection(1, 100)], stamp)
        for stamp in range(400, 751, 50):
            packet = session.observe([detection(3, 120), detection(2, 220)], stamp)
        self.assertEqual(frame(packet), (1, 60, 0, 3))

    def test_left_pair_seeds_middle_and_remaining_shape(self):
        session = self.setup_session()
        for stamp in range(0, 351, 50):
            packet = session.observe([detection(1, 80), detection(2, 170)], stamp)
        self.assertEqual(frame(packet), (1, 10, 0, 2))
        self.assertEqual(session.slots.mapping, {1: 1, 2: 2, 3: 3})

    def test_unmapped_target_brakes_without_slot_and_conflict_inhibits_search(self):
        session = self.setup_session()
        for stamp in range(0, 351, 50):
            session.observe([detection(1, 100)], stamp)
        for stamp in range(400, 551, 50):
            packet = session.observe([detection(2, 180)], stamp)
        self.assertEqual(frame(packet), (1, 20, 0, 0))
        conflict = [detection(2, 80), detection(3, 160), detection(1, 240)]
        self.assertEqual(frame(session.observe(conflict, 600)), (0, 0, 0, 0))
