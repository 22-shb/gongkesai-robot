from pathlib import Path
import unittest
from unittest.mock import patch
import cv2
import numpy as np
import detector
from detection import detect_targets
from test_field_screenshots import screenshot


def blue_target(h=120,s=220,v=220,radius=23,gap=0):
    im=np.full((240,320,3),100,np.uint8)
    color=tuple(map(int,cv2.cvtColor(np.uint8([[[h,s,v]]]),cv2.COLOR_HSV2BGR)[0,0]))
    cv2.circle(im,(160,120),radius,color,-1)
    cv2.circle(im,(160,120),round(radius*.58),(225,225,225),-1)
    if gap:
        cv2.rectangle(im,(160-gap//2,120),(160+(gap-1)//2,120+radius+4),(100,100,100),-1)
    return im


class BlueRecallTests(unittest.TestCase):
    def test_blue_violet_desaturated_and_shadowed_rings(self):
        for hsv in ((150,180,200),(120,65,230),(120,180,25)):
            frame=blue_target(*hsv)
            ranges=dict(detector.HSV_RANGES)
            ranges[3]=(((95,85,30),(140,255,255)),)
            with patch.object(detector,'HSV_RANGES',ranges):
                self.assertEqual(detector.detect_targets(frame,3),[],hsv)
            found=detect_targets(frame,3)
            self.assertEqual(len(found),1,hsv)
            self.assertLess(np.linalg.norm(np.array(found[0]['center'])-(160,120)),1)

    def test_blue_does_not_drop_at_previous_64_pixel_boundary(self):
        for radius in (30,32,34,38,43):
            found=detect_targets(blue_target(radius=radius),3)
            self.assertEqual(len(found),1,radius)
            self.assertEqual(found[0]['method'],'FACE')
            self.assertLessEqual(found[0]['confidence'],65)

    def test_repair_narrow_gap_but_reject_wide_gap_and_clipping(self):
        frame=blue_target(gap=4)
        self.assertEqual(len(detect_targets(frame,3)),1)
        self.assertEqual(detect_targets(blue_target(gap=10),3),[])
        clipped=np.roll(blue_target(),-155,axis=1)
        self.assertEqual(detect_targets(clipped,3),[])

    def test_current_scene_blue_variants_keep_ground_rejected(self):
        source=screenshot(2)
        hsv=cv2.cvtColor(source,cv2.COLOR_BGR2HSV)
        blue=(hsv[:,:,0]>=95)&(hsv[:,:,0]<=140)&(hsv[:,:,1]>=85)
        for hue,saturation in ((150,None),(None,65)):
            varied=hsv.copy()
            if hue is not None:varied[:,:,0][blue]=hue
            if saturation is not None:varied[:,:,1][blue]=saturation
            found=detect_targets(cv2.cvtColor(varied,cv2.COLOR_HSV2BGR),3)
            self.assertEqual(len(found),1)
            self.assertLess(np.linalg.norm(np.array(found[0]['center'])-(239,185)),2)

    def test_different_colors_and_solid_or_black_face_rejected(self):
        for hue in (0,60):self.assertEqual(detect_targets(blue_target(h=hue),3),[])
        for face in ((20,20,20),(255,0,0)):
            frame=blue_target()
            cv2.circle(frame,(160,120),14,face,-1)
            self.assertEqual(detect_targets(frame,3),[])
