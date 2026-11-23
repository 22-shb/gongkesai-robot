import sys
import errno
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import config
import main
import protocol
import uart0
from calibrate import Calibrator
from detection import detect_targets
from test_target import scene, detection, fake_vision


class FieldTests(unittest.TestCase):
    def test_direct_tracking_bypasses_saved_calibration(self):
        with patch.object(main,'load_config',side_effect=AssertionError('must not read calibration')):
            vision=main.Vision(SimpleNamespace())
        self.assertEqual(vision.config,config.defaults())
        self.assertIsNone(vision.config_path)
        self.assertFalse(vision.calibrated)

    def test_shared_integration_frames(self):
        fixtures = Path(__file__).resolve().parent / '联调样例.json'
        data = json.loads(fixtures.read_text(encoding='utf-8-sig'))
        for row in data['cases']:
            packet = protocol.pack_frame(3,row['color'],row['found'],row['score'],row['dx'],row['dy'],row['size'])
            self.assertEqual(packet,bytes.fromhex(row['hex']),row['name'])

    def test_312_and_retries(self):
        s = protocol.TargetSession()
        self.assertEqual(s.color, 3)
        for c in (3, 1, 2):
            s.handle(3, c)
            self.assertEqual(s.state, 'WAIT_OK')
            s.handle('ACK')
            for _ in range(3):
                packet = s.observe(detection(color=c))
            self.assertEqual(packet[4], 1)
            s.handle(3, c)
            s.handle('ACK')
            self.assertEqual(s.observe(detection(color=c))[4], 1)
            self.assertEqual(s.observe(detection(color=4-c if c!=2 else 1))[4], 0)
            s.handle(0)

    def test_parser_noise_bounded(self):
        p = protocol.CmdParser()
        self.assertEqual(p.feed(b'x'*10000+b'\xa5\x03'), [])
        self.assertLessEqual(len(p.buf), 3)
        self.assertEqual(p.feed(b'\x03\x5aokOK'), [(3,3),('ACK',0),('ACK',0)])

    def test_config_roundtrip_corrupt_resolution(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as td:
            path = Path(td)/'calibration.json'
            self.assertFalse(config.load_config(path)[1])
            cfg = config.defaults()
            cfg['source'] = 'camera-field'
            config.save_config(cfg,path)
            self.assertEqual(config.load_config(path), (cfg,True))
            cfg['resolution']=[640,480]
            with self.assertRaises(ValueError): config.save_config(cfg,path)
            self.assertEqual(config.load_config(path)[0]['resolution'],[320,240])
            cfg['resolution'] = [640,480]
            path.write_text(json.dumps(cfg))
            with self.assertRaises(ValueError): config.load_config(path)
            cfg['resolution'] = [320,240]
            config.save_config(cfg,path)
            with patch.object(config.os, 'replace', side_effect=OSError('disk error')):
                with self.assertRaises(OSError): config.save_config(cfg,path)
            self.assertEqual(config.load_config(path)[0],cfg)
            path.write_text('{broken')
            with self.assertRaises(ValueError): config.load_config(path)

    def test_inference_error_is_lost_frame_and_reconfirms(self):
        v,_=fake_vision()
        v.session.handle('ACK')
        for _ in range(3):v.step()
        self.assertEqual(v.serial.tx[-1][4],1)
        with patch.object(v.model, 'detect', side_effect=RuntimeError('inference failed')):
            v.step()
        self.assertEqual(v.serial.tx[-1],protocol.pack_frame(3,2,0))
        v.step()
        self.assertEqual(v.serial.tx[-1][4],0)

    def test_glare_and_ground_no_target(self):
        import cv2
        frame=scene()
        cv2.circle(frame,(160,110),29,(255,255,255),-1)
        self.assertEqual(detect_targets(frame,2),[])

    def test_calibration_all_colors_and_red_wrap(self):
        collector = Calibrator(samples=3)
        with self.assertRaises(ValueError): collector.result()
        for c,bgr in ((3,(220,0,0)),(1,(0,0,220)),(2,(0,220,0))):
            for _ in range(3): collector.add(scene(color=bgr))
        cfg=collector.result('photo-offline')
        config.validate(cfg)
        self.assertEqual(len(cfg['hsv']['1']),2)
        for c,bgr in ((3,(220,0,0)),(1,(0,0,220)),(2,(0,220,0))):
            self.assertEqual(len(detect_targets(scene(color=bgr),c,cfg)),1)

    def test_read_error_exits_and_cleanup(self):
        v,_=fake_vision()
        v.serial.read=lambda *a: (_ for _ in ()).throw(OSError('read error'))
        with self.assertRaises(OSError): v.step()
        serial,cam=v.serial,v.cam
        v.close()
        self.assertTrue(serial.closed and cam.closed)

    def test_uart_init_uses_pio_and_listener(self):
        comm=SimpleNamespace(rm_default_comm_listener=lambda: 0)
        with patch.object(uart0,'uart0_preflight') as pre, patch.object(uart0,'PosixUart') as port:
            self.assertIs(uart0.init_uart(comm),port.return_value)
            pre.assert_called_once()
            port.assert_called_once_with('/dev/ttyS0',115200)

    def test_posix_short_writes_and_timeout(self):
        p=uart0.PosixUart.__new__(uart0.PosixUart)
        p._fd=7;p._errno=errno;p._write_timeout=.02;p._clock=lambda:0
        writes=[]
        def write(fd,data):
            writes.append(data)
            return min(3,len(data))
        p._os=SimpleNamespace(write=write)
        self.assertEqual(p.write(b'1234567'),7)
        self.assertEqual(writes,[b'1234567',b'4567',b'7'])
        p._os.write=lambda *a:0
        with self.assertRaises(OSError):p.write(b'123')
        times=iter((0,.03));p._clock=lambda:next(times)
        with self.assertRaises(TimeoutError):p.write(b'123')
