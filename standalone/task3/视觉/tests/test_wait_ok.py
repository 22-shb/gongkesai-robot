import unittest
from pathlib import Path
from config import defaults
from protocol import RecognitionSession, CmdParser, qr_frame
from runtime import Vision
from test_task3 import scene, unpack, work_directory, fake_sdk, FakeDetector, FakePort


class WaitOKTests(unittest.TestCase):
    def test_cmd4_selects_but_never_starts_before_ok(self):
        s=RecognitionSession(defaults(),staged_slots=True,require_ok=True)
        self.assertEqual(s.reason,'WAIT ASCII OK FROM CAR')
        for t in range(0,501,50):self.assertIsNone(s.observe(scene(),t))
        s.handle(4,1)
        self.assertEqual(s.shape,1)
        self.assertFalse(s.active)
        self.assertEqual(s.slots.mapping,{})
        for t in range(550,1051,50):self.assertIsNone(s.observe(scene(),t))
        self.assertEqual(s.handle(1),qr_frame())
        self.assertEqual(s.handle(5),qr_frame())
        self.assertFalse(s.active)

    def test_fragmented_ascii_ok_starts_selected_shape(self):
        p=CmdParser();s=RecognitionSession(defaults(),staged_slots=True,require_ok=True)
        s.handle(4,1)
        self.assertEqual(p.feed(b'O'),[])
        self.assertFalse(s.active)
        for cmd,arg in p.feed(b'K'):s.handle(cmd,arg)
        self.assertTrue(s.active)
        for t in range(0,551,50):packet=s.observe(scene(),t)
        self.assertEqual(unpack(packet)[1:3],(1,1))
        self.assertEqual(unpack(packet)[-1],2)

    def test_repeated_ok_retains_confirmed_slot_memory(self):
        s=RecognitionSession(defaults(),staged_slots=True,require_ok=True);s.handle('ACK')
        for t in range(0,551,50):s.observe(scene(),t)
        mapping=dict(s.slots.mapping);started=s.started
        s.handle('ACK')
        self.assertEqual(s.slots.mapping,mapping)
        self.assertEqual(s.started,started)
        self.assertEqual(unpack(s.observe(scene(),600))[1:3],(2,1))

    def test_stop_requires_new_ok_and_new_mapping(self):
        s=RecognitionSession(defaults(),staged_slots=True,require_ok=True);s.handle('ACK')
        for t in range(0,551,50):s.observe(scene(),t)
        s.handle(0);s.handle(4,2)
        self.assertFalse(s.active)
        self.assertIsNone(s.observe(scene(),600))
        s.handle('ACK')
        self.assertTrue(s.active)
        self.assertEqual(s.slots.mapping,{})
        self.assertEqual(unpack(s.observe(scene(),650))[2],0)

    def test_runtime_previews_without_mode4_and_waits_for_complete_ok(self):
        with work_directory() as folder:
            port=FakePort()
            v=Vision(fake_sdk(),'track_ok',str(Path(folder)/'calibration.json'),FakeDetector,lambda _:port)
            try:
                v.open();self.assertEqual(port.tx,[qr_frame()])
                for t in range(0,501,50):
                    v.process(v.cam.img,t)
                    v.draw(v.cam.img,scene())
                self.assertEqual(port.tx,[qr_frame()])
                port.rx=b'\xa5\x04\x00\x5a';v.poll_uart()
                self.assertFalse(v.session.active)
                port.rx=b'O';v.poll_uart();self.assertFalse(v.session.active)
                port.rx=b'K';v.poll_uart()
                self.assertTrue(v.session.active);self.assertEqual(v.warmup,20)
                for t in range(550,1101,50):v.process(v.cam.img,t)
                self.assertEqual(unpack(port.tx[-1])[1:3],(2,1))
                mapping=dict(v.session.slots.mapping)
                v.warmup=0;port.rx=b'OK';v.poll_uart()
                self.assertEqual(v.warmup,0)
                self.assertEqual(v.session.slots.mapping,mapping)
                port.rx=b'\xa5\x00\x00\x5a';v.poll_uart()
                count=len(port.tx);v.process(v.cam.img,1200)
                self.assertFalse(v.session.active);self.assertEqual(len(port.tx),count)
            finally:v.close()


if __name__=='__main__':unittest.main()
