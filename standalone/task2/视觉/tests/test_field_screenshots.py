from pathlib import Path
import unittest
from unittest.mock import patch
import cv2
import numpy as np
import main
from detection import detect_targets
from test_target import fake_vision

ROOT=Path(__file__).resolve().parents[1]


def screenshot(index):
    path=ROOT/'验证结果'/'现场截图'/('input%d.png'%index)
    return cv2.imdecode(np.fromfile(str(path),np.uint8),cv2.IMREAD_COLOR)


class BrightFieldTests(unittest.TestCase):
    def test_both_real_screenshots_blue_small_white_face(self):
        for i,expected in ((1,(89,180)),(2,(239,185))):
            found=detect_targets(screenshot(i),3)
            self.assertEqual(len(found),1)
            self.assertEqual(found[0]['method'],'FACE')
            self.assertLessEqual(found[0]['confidence'],65)
            self.assertLess(np.linalg.norm(np.array(found[0]['center'])-expected),2)

    def test_second_screenshot_all_colors_and_ground_rejection(self):
        for c,expected in ((1,(114,178)),(2,(182,183)),(3,(239,185))):
            found=detect_targets(screenshot(2),c)
            self.assertEqual(len(found),1)
            self.assertLess(np.linalg.norm(np.array(found[0]['center'])-expected),2)
        # First screenshot green target is cut off by the image edge.
        self.assertEqual(detect_targets(screenshot(1),2),[])

    def test_brightness_variations(self):
        for scale in (.85,1.10):
            frame=np.clip(screenshot(2).astype(float)*scale,0,255).astype(np.uint8)
            self.assertEqual(len(detect_targets(frame,3)),1)

    def test_small_solid_color_black_face_broken_ring_rejected(self):
        for case in ('solid','black','broken','rectangle'):
            im=np.full((240,320,3),100,np.uint8)
            if case=='rectangle':
                cv2.rectangle(im,(100,90),(160,125),(220,0,0),-1)
                cv2.rectangle(im,(115,98),(145,117),(220,220,220),-1)
            else:
                cv2.circle(im,(160,120),23,(220,0,0),-1)
                if case!='solid':
                    cv2.circle(im,(160,120),13,(0,0,0) if case=='black' else (220,220,220),-1)
                if case=='broken':cv2.rectangle(im,(158,90),(166,120),(100,100,100),-1)
            self.assertEqual(detect_targets(im,3),[],case)

    def test_wait_ok_runs_preview_detection_without_reporting(self):
        vision,_=fake_vision()
        with patch.object(vision.model, 'detect', wraps=vision.model.detect) as detect:
            vision.step()
            detect.assert_called_once()
            self.assertEqual(detect.call_args.kwargs, {'conf_th': .50, 'iou_th': .45})
        self.assertEqual(vision.serial.tx,[])
        self.assertEqual(vision.session.state,'WAIT_OK')

    def test_live_auto_exposure_remains_active_after_warmup(self):
        vision,_=fake_vision()
        vision.serial.rx=[b'ok']
        for _ in range(main.LOCK_WARMUP_FRAMES+3):vision.step()
        self.assertFalse(main.LOCK_EXPOSURE)
        self.assertEqual(vision.cam.locks,[])
        self.assertEqual(vision.serial.tx[-1][4],1)
