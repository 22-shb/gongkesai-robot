import unittest,struct,json
from pathlib import Path
from unittest.mock import patch
from runtime import Vision
from recorder import Recorder
from record_protocol import Parser,encode
from test_task3 import work_directory,fake_sdk,FakeDetector,FakePort,FakeImage

class TeachingTests(unittest.TestCase):
    def open_teaching(self,folder):
        sdk=fake_sdk();sdk.image.Image=lambda w,h:FakeImage()
        port=FakePort();v=Vision(sdk,'track_ok',str(Path(folder)/'calibration.json'),FakeDetector,lambda _:port)
        v.open();self.addCleanup(v.close)
        camera,detector=v.cam,v.detector
        port.rx=b'\xa5\x07\x01\x5a'
        with patch('runtime.TEACH_DIRECTORY',folder),patch('runtime.Recorder',side_effect=lambda directory:Recorder(directory,nonce=123,durable=False)):
            v.poll_uart()
        self.assertTrue(v.teach_mode);self.assertTrue(camera.closed);self.assertTrue(detector.closed)
        self.assertIsNone(v.cam);self.assertIsNone(v.detector)
        return v,port

    def feed(self,v,port,data):
        for i in range(0,len(data),19):port.rx=data[i:i+19];v.poll_uart()

    def test_runtime_switch_records_and_saves_original_zero_without_more_inference(self):
        with work_directory() as folder:
            v,p=self.open_teaching(folder);logger=v.teach_recorder
            self.assertEqual(Parser().feed(p.tx[-1])[0][0],'R')
            base=(123456,-2222,3333)
            self.feed(v,p,encode('S',123,0,struct.pack('<qqqH',*base,50)))
            data=struct.pack('<IIIIqqqBBBBBB',0,1,2,3,base[0]+65536,base[1]+131072,base[2]+196608,0,0,0,0,0,0)
            self.feed(v,p,encode('D',123,0,data))
            # Repeated mode-switch bytes are harmless noise, never recreate the file.
            self.feed(v,p,b'\xa5\x07\x01\x5a'+encode('D',123,0,data))
            self.assertIs(v.teach_recorder,logger);self.assertEqual(logger.rows,1)
            v.step() # No camera exists: the teaching UI must not read or infer.
            self.feed(v,p,encode('E',123,1,struct.pack('<IIB',50,1,0)))
            self.assertEqual(logger.state,'SAVED')
            meta=json.loads(Path(logger.path+'.json').read_text(encoding='utf-8'))
            self.assertEqual(meta['base_units'],list(base));self.assertEqual(meta['rows'],1)
            self.assertEqual(meta['state'],'complete');self.assertEqual(logger.last_values,[360,720,1080])
            self.assertEqual(len(list(Path(folder).glob('*.csv'))),1)

    def test_real_c_record_stream_through_vision_uart_to_csv(self):
        wire=Path(__file__).resolve().parents[2]/'小车/tests/output/record-wire.bin'
        self.assertTrue(wire.exists(),'Run the car C tests first')
        with work_directory() as folder:
            v,p=self.open_teaching(folder);self.feed(v,p,wire.read_bytes())
            self.assertEqual(v.teach_recorder.state,'SAVED');self.assertEqual(v.teach_recorder.rows,10)
            meta=json.loads(Path(v.teach_recorder.path+'.json').read_text(encoding='utf-8'))
            self.assertEqual(meta['base_units'],[1000,-2000,3000])

    def test_logger_creation_error_never_offers_release_permission(self):
        with work_directory() as folder:
            sdk=fake_sdk();sdk.image.Image=lambda w,h:FakeImage();p=FakePort()
            v=Vision(sdk,'track_ok',str(Path(folder)/'calibration.json'),FakeDetector,lambda _:p)
            try:
                v.open();count=len(p.tx)
                with patch('runtime.Recorder',side_effect=OSError('disk full')):v.enter_teaching()
                self.assertTrue(v.teach_error);self.assertIsNone(v.teach_recorder)
                v.step();self.assertEqual(len(p.tx),count)
            finally:v.close()

if __name__=='__main__':unittest.main()
