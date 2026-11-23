import unittest
from aim_calibration import AimCalibrator
from test_task3 import det,work_directory,fake_sdk,FakeDetector,FakePort
from runtime import Vision
from aim import load_point,save_point
from pathlib import Path
from unittest.mock import patch

class AimCalibrationTests(unittest.TestCase):
    def test_waits_for_start_then_samples_actual_middle_not_desired_shape(self):
        c=AimCalibrator();items=[det(2,80,84),det(1,223,84)]
        for t in range(0,2001,50):self.assertIsNone(c.update(items,t))
        self.assertIsNone(c.point)
        c.arm()
        for t in range(2100,4201,50):c.update(items,t)
        self.assertEqual(c.point,(223,84));self.assertEqual(c.shape,1);self.assertFalse(c.armed)

    def test_loss_and_motion_restart_stable_window(self):
        c=AimCalibrator();c.arm();items=[det(2,80,84),det(1,223,84)]
        for t in range(0,901,50):c.update(items,t)
        self.assertIsNone(c.point)
        c.update([],950)
        for t in range(1000,2251,50):c.update(items,t)
        self.assertIsNone(c.point)
        for t in range(2300,2501,50):c.update(items,t)
        self.assertEqual(c.point,(223,84))
        c.arm()
        for t in range(0,401,50):c.update(items,t)
        for i in range(60):
            shift=6*(i%2)
            c.update([det(2,80+shift,84),det(1,223+shift,84)],450+i*50)
        self.assertIsNone(c.point)

    def test_single_or_identity_conflict_does_not_sample(self):
        c=AimCalibrator();c.arm()
        for t in range(0,3001,50):c.update([det(1,223,84)],t)
        self.assertIsNone(c.point)
        for t in range(3050,3501,50):c.update([det(2,80,84),det(1,223,84)],t)
        for t in range(3550,5501,50):c.update([det(2,80,84),det(3,223,84)],t)
        self.assertIsNone(c.point)

    def make_editor(self, folder):
        class Detector(FakeDetector):
            def detect(self,img):return [det(2,80,84),det(1,223,84)]
        def forbidden(_):raise AssertionError('Auto aim must not open motor UART')
        v=Vision(fake_sdk(),'aim_calibrate',str(Path(folder)/'calibration.json'),Detector,forbidden)
        v.open();self.addCleanup(v.close)
        return v

    def ready_editor(self, folder):
        v=self.make_editor(folder);v.calibration_touch(10,220)
        for t in range(0,2101,50):v.process(v.cam.img,t)
        self.assertEqual(v.aim_calibrator.point,(223,84))
        return v

    def test_runtime_start_then_save_only_and_tracking_loads_same_point(self):
        with work_directory() as folder:
            v=self.make_editor(folder)
            for t in range(0,2001,50):v.process(v.cam.img,t)
            v.calibration_touch(100,220)
            self.assertFalse(Path(v.aim_path).exists());self.assertIsNone(v.serial)
            v.calibration_touch(10,220)
            for t in range(2100,4201,50):v.process(v.cam.img,t)
            self.assertFalse(Path(v.aim_path).exists())
            v.draw(v.cam.img,[])
            v.calibration_touch(100,220)
            self.assertEqual(load_point(v.aim_path),(223,84))
            self.assertFalse((Path(folder)/'captures').exists())
            self.assertFalse((Path(folder)/'calibration.json').exists())
            port=FakePort();tracker=Vision(fake_sdk(),'track_ok',str(Path(folder)/'calibration.json'),FakeDetector,lambda _:port)
            try:
                tracker.open();self.assertEqual(tracker.session.reference,(223,35))
            finally:tracker.close()

    def test_reset_exit_and_failed_save_preserve_previous_file(self):
        with work_directory() as folder:
            path=str(Path(folder)/'aim.json');save_point((201,99),path)
            v=self.ready_editor(folder)
            with patch('runtime.save_point',side_effect=OSError('disk full')):
                v.calibration_touch(100,220)
            self.assertEqual(load_point(path),(201,99));self.assertEqual(v.saved_point,(201,99))
            self.assertEqual(v.aim_calibrator.point,(223,84))
            v.calibration_touch(100,220);self.assertEqual(load_point(path),(223,84))
            v.calibration_touch(170,220);self.assertIsNone(v.aim_calibrator.point)
            self.assertFalse(v.aim_calibrator.armed);v.calibration_touch(100,220)
            self.assertEqual(load_point(path),(223,84))
            v.calibration_touch(10,220)
            v.calibration_touch(250,220);self.assertTrue(v.quit)
            self.assertEqual(load_point(path),(223,84))

    def test_touch_display_coordinates_and_held_start_debounce(self):
        with work_directory() as folder:
            v=self.make_editor(folder)
            v.calibration_touch(150,150);self.assertFalse(v.aim_calibrator.armed)
            v.touch.read=lambda:(20,440,True)
            v.poll_touch();self.assertTrue(v.aim_calibrator.armed)
            for t in range(0,801,50):v.process(v.cam.img,t)
            count=len(v.aim_calibrator.window.frames);self.assertGreater(count,0)
            v.poll_touch();self.assertEqual(len(v.aim_calibrator.window.frames),count)
            v.touch.read=lambda:(20,440,False);v.poll_touch()
            v.touch.read=lambda:(20,440,True);v.poll_touch()
            self.assertEqual(v.aim_calibrator.window.frames,[])

    def test_ready_requires_new_start_to_resample(self):
        c=AimCalibrator();c.arm()
        for t in range(0,2101,50):c.update([det(2,80,84),det(1,223,84)],t)
        self.assertEqual(c.point,(223,84))
        for t in range(2150,4201,50):c.update([det(2,80,90),det(1,200,90)],t)
        self.assertEqual(c.point,(223,84))
        c.arm();self.assertIsNone(c.point)
        for t in range(4250,6351,50):c.update([det(2,80,90),det(1,200,90)],t)
        self.assertEqual(c.point,(200,90))

if __name__=='__main__':unittest.main()
