import sys
import struct
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from raw_yolo import BOX_NODE, SCORE_NODE, decode
from detector import Detector

NAMES = ['cylinder', 'cone', 'waist_drum', 'bucket']


def outputs():
    d = np.ones((1, 4, 1680, 1), np.float32)
    p = np.zeros((1, 4, 1680), np.float32)
    return d, p


class RawYoloTests(unittest.TestCase):
    def test_reproduce_exact_sdk_unassigned_index_from_real_model_metadata(self):
        root = Path(__file__).resolve().parents[1]
        for filename in ('model_11135_npu.axmodel', 'model_11135_vnpu.axmodel'):
            data = (root/'models'/filename).read_bytes()
            self.assertIn(b'"FP32", [1, 4, 1680, 1]', data)
            self.assertIn(b'"FP32", [1, 4, 1680]', data)
        # Replays the SDK's mode-2 CHW matcher; both outputs match score rule.
        box_index = struct.unpack('<i', bytes([999 & 255])*4)[0]
        for idx, shape in enumerate(((1, 4, 1680, 1), (1, 4, 1680))):
            if shape[1] == 4 and shape[2] == 1680:
                score_index = idx
            else:
                box_index = idx
        self.assertEqual(box_index, -404232217)

    def test_decodes_four_class_two_node_export_and_removes_letterbox(self):
        d, p = outputs()
        idx = 10*40+10
        d[0, :, idx, 0] = [2, 3, 2, 3]
        p[0, 1, idx] = .9
        result = decode(d, p, NAMES)
        self.assertEqual(len(result), 1)
        self.assertEqual(result[0]['shape'], 2)
        self.assertEqual(result[0]['rect'], [68, 52, 32, 48])
        self.assertEqual(result[0]['center'], [84, 76])
        self.assertAlmostEqual(result[0]['score'], .9)

    def test_stride16_and_stride32_offsets(self):
        for offset, nw, stride in ((1280,20,16),(1600,10,32)):
            d, p = outputs()
            p[0, 2, offset+3*nw+3] = .95
            result = decode(d, p, NAMES)
            self.assertEqual(result[0]['center'], [3.5*stride, 3.5*stride-8])

    def test_empty_bucket_and_nms(self):
        d, p = outputs()
        self.assertEqual(decode(d, p, NAMES), [])
        p[0,3,410] = .9
        self.assertEqual(decode(d, p, NAMES), [])
        p.fill(0)
        d[0,:,410,0] = [2,3,2,3]
        d[0,:,411,0] = [3,3,1,3]  # Same rectangle, adjacent grid point.
        p[0,1,410], p[0,1,411] = .9, .8
        self.assertEqual(len(decode(d,p,NAMES)), 1)

    def test_malformed_and_nonfinite_outputs_fail_closed(self):
        d,p = outputs()
        with self.assertRaises(ValueError): decode(d[:,:,:100],p,NAMES)
        p[0,0,0] = np.nan
        with self.assertRaises(ValueError): decode(d,p,NAMES)

    def test_adapter_uses_named_outputs_without_sdk_yolo(self):
        d,p=outputs()
        p[0,1,410]=.9
        class Model:
            def extra_info_labels(self): return NAMES
            def inputs_info(self): return [NS(shape=[1,256,320,3])]
            def outputs_info(self):
                return [NS(name=SCORE_NODE,shape=[1,4,1680]), NS(name=BOX_NODE,shape=[1,4,1680,1])]
            def forward_image(inner,img,**kw):
                self.assertEqual(kw['fit'],123)
                self.assertEqual(kw['scale'],[1/255.]*3)
                return {SCORE_NODE:p,BOX_NODE:d}
        def forbidden(**kw): raise AssertionError('Must bypass SDK YOLO decoder')
        nn=NS(NN=lambda **kw:Model(),YOLO11=forbidden)
        maix=NS(image=NS(Fit=NS(FIT_CONTAIN=123)),tensor=NS(tensor_to_numpy_float32=lambda t,copy:t))
        with patch.dict(sys.modules,{'maix':maix}):
            detector=Detector(nn)
            result=detector.detect(NS(width=lambda:320,height=lambda:240))
            self.assertEqual(result[0]['shape'],2)
            detector.close()


if __name__ == '__main__': unittest.main()
