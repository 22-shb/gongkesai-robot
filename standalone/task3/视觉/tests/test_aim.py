import json
import unittest
from pathlib import Path
from unittest.mock import patch
from aim import load_point, save_point
from config import defaults
from protocol import RecognitionSession
from runtime import Vision
from test_task3 import work_directory, det, unpack, fake_sdk, FakeDetector, FakePort


class AimTests(unittest.TestCase):
    def test_manual_point_roundtrip_and_atomic_failure(self):
        with work_directory() as folder:
            path = str(Path(folder)/'aim.json')
            self.assertEqual(load_point(path),(160,120))
            save_point((223,84),path)
            self.assertEqual(load_point(path),(223,84))
            with patch('aim.os.replace',side_effect=OSError('disk full')):
                with self.assertRaises(OSError): save_point((200,100),path)
            self.assertEqual(load_point(path),(223,84))
            self.assertFalse(Path(path+'.tmp').exists())

    def test_invalid_points_and_image_size_rejected(self):
        for point in ((320,120),(-1,0),(160,240),(1.5,2),(True,1)):
            with self.assertRaises(ValueError): RecognitionSession(defaults(),reference=point)
        with work_directory() as folder:
            path=Path(folder)/'aim.json'
            path.write_text(json.dumps({'schema':1,'size':[640,480],'point':[223,84]}))
            with self.assertRaises(ValueError):load_point(str(path))

    def test_pixel_errors_serialize_signs_and_zero_correctly(self):
        for center,expected in (((230,80),(7,-4)),((220,90),(-3,6)),((223,84),(0,0))):
            session=RecognitionSession(defaults(),reference=(223,84))
            session.handle('ACK')
            for stamp in (0,50,100): packet=session.observe([det(2,*center)],stamp)
            self.assertEqual(unpack(packet)[4:6],expected)
            self.assertEqual(unpack(packet)[2],1)
            self.assertEqual(unpack(session.observe([],150))[2:],(0,0,0,0,0))

    def test_point_editor_no_uart_and_tracking_loads_same_saved_point(self):
        with work_directory() as folder:
            config_path=str(Path(folder)/'calibration.json')
            def forbidden(_):raise AssertionError('Point editor must not open UART')
            editor=Vision(fake_sdk(),'aim',config_path,FakeDetector,forbidden)
            try:
                editor.open()
                editor.edit_point(223,84)
                editor.edit_point(65,10) # RIGHT one pixel.
                self.assertEqual(editor.candidate_point,(224,84))
                editor.edit_point(10,220) # SAVE.
                self.assertEqual(editor.saved_point,(224,84))
                editor.edit_point(100,100)
                editor.edit_point(130,220) # CANCEL restores saved point.
                self.assertEqual(editor.candidate_point,(224,84))
                editor.draw(editor.cam.img,[])
                editor.process(editor.cam.img,100)
                self.assertFalse((Path(folder)/'calibration.json').exists())
                self.assertFalse((Path(folder)/'captures').exists())
            finally:editor.close()
            port=FakePort()
            tracker=Vision(fake_sdk(),'track',config_path,FakeDetector,lambda _:port)
            try:
                tracker.open()
                self.assertEqual(tracker.session.reference,(224,35))
                tracker.session.handle('ACK')
                for stamp in range(0,501,50):
                    tracker.send(tracker.session.observe([det(1,100,80),det(2,230,80)],stamp))
                self.assertEqual(unpack(port.tx[-1])[4:6],(6,45))
                tracker.draw(tracker.cam.img,[])
            finally:tracker.close()

    def test_tracking_preserves_user_offset_in_both_phases(self):
        with work_directory() as folder:
            path=Path(folder)/'aim.json';save_point((223,84),str(path))
            port=FakePort();v=Vision(fake_sdk(),'track_ok',str(Path(folder)/'calibration.json'),FakeDetector,lambda _:port)
            try:
                v.open()
                self.assertEqual(v.session.reference,(223,35))
                v.session.handle(6);v.session.handle('ACK')
                items=[det(2,80,35),det(1,223,35)]
                for stamp in range(0,551,50):packet=v.session.observe(items,stamp)
                self.assertEqual(unpack(packet)[:3],(6,1,1))
                self.assertEqual(unpack(packet)[4:6],(0,0))
                v.session.handle(4,2)
                for stamp in range(600,851,50):packet=v.session.observe(items,stamp)
                self.assertEqual(unpack(packet)[:3],(4,2,1))
                self.assertEqual(unpack(packet)[4:6],(-143,0))
                self.assertEqual(load_point(str(path)),(223,84))
            finally:v.close()

    def test_user_offset_clamps_top_and_never_accumulates_on_restart(self):
        with work_directory() as folder:
            path=Path(folder)/'aim.json';save_point((223,10),str(path))
            for _ in range(2):
                v=Vision(fake_sdk(),'track_ok',str(Path(folder)/'calibration.json'),FakeDetector,lambda _:FakePort())
                self.assertEqual(v.session.reference,(223,0))
                self.assertEqual(load_point(str(path)),(223,10))
            save_point((223,84),str(path))
            for _ in range(2):
                v=Vision(fake_sdk(),'track_ok',str(Path(folder)/'calibration.json'),FakeDetector,lambda _:FakePort())
                self.assertEqual(v.session.reference,(223,35))
                self.assertEqual(load_point(str(path)),(223,84))
