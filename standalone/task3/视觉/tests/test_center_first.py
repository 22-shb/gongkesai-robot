import unittest
from config import defaults
from protocol import RecognitionSession
from test_task3 import det, unpack, work_directory, fake_sdk, FakeDetector, FakePort
from runtime import Vision
from pathlib import Path

class CenterFirstTests(unittest.TestCase):
    def test_non_target_middle_before_target(self):
        s=RecognitionSession(defaults(),staged_slots=True,require_ok=True)
        s.handle(6,0)
        self.assertIsNone(s.observe([det(2,80),det(1,220)],0))
        s.handle('ACK')
        for t in range(0,551,50):p=s.observe([det(2,80),det(1,220)],t)
        self.assertEqual(unpack(p)[:3],(6,1,1))
        self.assertEqual(unpack(p)[-1],2)
        saved=dict(s.slots.mapping)
        s.handle(4,2)
        self.assertEqual(s.slots.mapping,saved)
        for t in range(600,851,50):p=s.observe([det(2,80),det(1,220)],t)
        self.assertEqual(unpack(p)[:3],(4,2,1))
        self.assertEqual(unpack(p)[-1],1)

    def center_session(self, items):
        s=RecognitionSession(defaults(),staged_slots=True,require_ok=True)
        s.handle(6);s.handle('ACK')
        for t in range(0,551,50):p=s.observe(items,t)
        return s,p

    def test_middle_is_target_still_requires_explicit_phase_switch(self):
        items=[det(1,80),det(2,220)]
        s,p=self.center_session(items)
        self.assertEqual(unpack(p)[:3],(6,2,1))
        self.assertEqual(unpack(s.observe(items,600))[0],6)
        s.handle(4,2)
        self.assertEqual(unpack(s.observe(items,650))[0],4)
        self.assertEqual(unpack(s.observe(items,650))[2],0)
        for t in range(700,901,50):p=s.observe(items,t)
        self.assertEqual(unpack(p)[:3],(4,2,1))

    def test_middle_missing_or_conflicting_is_not_target_data(self):
        s,p=self.center_session([det(2,80),det(1,220)])
        self.assertEqual(unpack(p)[4:6],(60,-20))
        for items in ([],[det(2,80)],[det(2,80),det(3,220)]):
            q=unpack(s.observe(items,600))
            self.assertEqual(q,(6,0,0,0,0,0,0))
        self.assertEqual(s.slots.mapping,{1:2,2:1})

    def test_confirmed_left_target_stays_valid_when_neighbor_leaves_view(self):
        pair = [det(2, 80), det(1, 220)]
        session, _ = self.center_session(pair)
        session.handle(4, 2)
        for stamp in range(600, 901, 50):
            packet = session.observe(pair, stamp)
        self.assertEqual(unpack(packet)[2], 1)

        # Left yaw moves both boxes right. The neighbor is clipped first.
        for stamp, x in enumerate(range(90, 211, 10), 19):
            packet = session.observe([det(2, x)], stamp * 50)
            fields = unpack(packet)
            self.assertEqual(fields[2], 1)
            self.assertEqual(fields[4], x - 160)
            self.assertEqual(fields[-1], 1)

        # The neighbor comes back during correction without a new slot.
        packet = session.observe([det(2, 195), det(1, 293)], 1600)
        self.assertEqual(unpack(packet)[2], 1)
        self.assertEqual(session.slots.mapping, {1: 2, 2: 1})
        # A reversed pair conflicts with the confirmed map.
        conflict = session.observe([det(1, 80), det(2, 195)], 1650)
        self.assertEqual(unpack(conflict), (4, 2, 0, 0, 0, 0, 1))
        self.assertEqual(unpack(session.observe([], 1700)), (4, 2, 0, 0, 0, 0, 1))

    def test_confirmed_left_slot_hint_has_no_stale_errors(self):
        s,p=self.center_session([det(2,80),det(1,220)])
        s.handle(4,2)
        q=unpack(s.observe([],600))
        self.assertEqual(q,(4,2,0,0,0,0,1))

    def test_unknown_third_is_not_inferred_then_confirmed_right_is_remembered(self):
        s,p=self.center_session([det(3,80),det(1,220)])
        s.handle(4,2)
        self.assertEqual(unpack(s.observe([],600)),(4,2,0,0,0,0,0))
        for t in range(650,1201,50):p=s.observe([det(1,80),det(2,220)],t)
        self.assertEqual(unpack(p)[:3],(4,2,1))
        self.assertEqual(unpack(p)[-1],3)
        self.assertEqual(unpack(s.observe([],1250)),(4,2,0,0,0,0,3))

    def test_repeated_center_select_does_not_reset_map_or_confirmation(self):
        items=[det(2,80),det(1,220)]
        s,p=self.center_session(items);saved=dict(s.slots.mapping);started=s.started
        s.handle(6);s.handle('ACK')
        self.assertEqual(s.started,started)
        self.assertEqual(s.slots.mapping,saved)
        self.assertEqual(unpack(s.observe(items,600))[:3],(6,1,1))

    def test_runtime_same_shape_phase_handoff_drains_cache_and_preserves_map(self):
        with work_directory() as folder:
            port=FakePort();v=Vision(fake_sdk(),'track_ok',str(Path(folder)/'calibration.json'),FakeDetector,lambda _:port)
            try:
                v.open();initial=len(port.tx)
                port.rx=b'\xa5\x06\x00\x5aO';v.poll_uart()
                for t in range(0,501,50):v.process(v.cam.img,t)
                self.assertFalse(v.session.active);self.assertEqual(len(port.tx),initial)
                port.rx=b'K';v.poll_uart();self.assertEqual(v.warmup,20)
                for t in range(550,1101,50):v.process(v.cam.img,t)
                self.assertEqual(unpack(port.tx[-1])[0],6)
                mapping=dict(v.session.slots.mapping)
                v.warmup=0;port.rx=b'\xa5\x04\x02\x5a';v.poll_uart()
                self.assertTrue(v.session.active);self.assertFalse(v.session.center_first)
                self.assertEqual(v.warmup,20);self.assertEqual(v.session.slots.mapping,mapping)
                for t in range(1150,1401,50):v.process(v.cam.img,t)
                self.assertEqual(unpack(port.tx[-1])[0],4)
                v.draw(v.cam.img,[])
            finally:v.close()

if __name__=='__main__':unittest.main()
