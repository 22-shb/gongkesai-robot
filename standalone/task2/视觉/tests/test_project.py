import subprocess
import os
import sys
import tempfile
import unittest
from pathlib import Path
from zipfile import ZipFile

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from build_package import build

# Runs ONLY inside a temporary extracted project. No source/field config is written.
SMOKE = r'''
import os
import sys
import types
from pathlib import Path
import cv2
import numpy as np
sys.path.insert(0,str(Path.cwd()))

events=[]
class Frame:
    def __init__(self,bgr):self.bgr=bgr
    def draw_cross(self,*a):pass
    def draw_string(self,*a):pass
class Camera:
    def __init__(self,*a,**kw):self.count=0
    def hmirror(self,v):events.append(('hmirror',v))
    def vflip(self,v):events.append(('vflip',v))
    def exp_mode(self,v):events.append(('exposure',v))
    def awb_mode(self,v):events.append(('awb',v))
    def exposure(self,v=None):return 1000
    def gain(self,v=None):return 1
    def read(self,**kw):
        self.count+=1
        color=(220,0,0) if self.count<=40 else ((0,0,220) if self.count<=60 else (0,220,0))
        im=np.full((240,320,3),100,np.uint8)
        cv2.circle(im,(160,110),50,color,-1)
        cv2.circle(im,(160,110),30,(20,20,20),-1)
        cv2.circle(im,(160,110),28,(210,210,210),-1)
        for radius in (12,24):cv2.circle(im,(160,110),radius,(20,20,20),2)
        return Frame(im)
    def close(self):pass
class Light:
    def __init__(self,*a,**kw):events.append(('pwm_initial',kw['duty']))
    def duty(self,v):events.append(('light',v))
    def close(self):pass
sdk=types.ModuleType('maix')
sdk.camera=types.SimpleNamespace(Camera=Camera,AeMode=types.SimpleNamespace(Auto=1),AwbMode=types.SimpleNamespace(Auto=1,Manual=0))
sdk.image=types.SimpleNamespace(image2cv=lambda img,**kw:img.bgr,COLOR_GREEN=0,COLOR_WHITE=1)
sdk.app=types.SimpleNamespace(need_exit=lambda:False)
sdk.display=types.SimpleNamespace(Display=lambda:types.SimpleNamespace(show=lambda img:None,close=lambda:None))
sdk.err=types.SimpleNamespace(Err=types.SimpleNamespace(ERR_NONE=0))
sdk.pinmap=types.SimpleNamespace(set_pin_function=lambda *a:0)
sdk.pwm=types.SimpleNamespace(PWM=Light)
sdk.comm=types.SimpleNamespace()
sys.modules['maix']=sdk
import main
import config
assert main.APP_MODE=='track'
expected=Path(os.environ['TASK2_CALIBRATION_PATH'])
assert config.DEFAULT_PATH==expected
assert not expected.exists()
os.mkdir('different-working-directory')
os.chdir('different-working-directory')
model = expected.parent / 'model_11175.mud'
model.parent.mkdir(parents=True, exist_ok=True)
model.touch()
def open_model(*, model, dual_buff):
    assert Path(model).is_file()
    assert dual_buff is False
    return types.SimpleNamespace(labels=('target_blue', 'ball_blue', 'target_green', 'target_red'))
sdk.nn = types.SimpleNamespace(YOLO11=open_model)
# Use the actual MaixVision main.py mode dispatcher and full calibration loop.
main.launch('calibrate')
assert expected.is_file()
assert not Path('calibration.json').exists()
saved,calibrated=config.load_config()
assert calibrated and saved['samples_per_color']=={'3':20,'1':20,'2':20}
main.init_uart=lambda comm:types.SimpleNamespace(close=lambda:None)
vision=main.Vision(sdk, config_path=config.DEFAULT_PATH)
assert vision.calibrated and vision.config==saved
main.YOLO_MODEL_PATHS = (model.with_name('missing.mud'), model)
vision.open()
assert vision.target_classes == {1: 3, 2: 2, 3: 0}
vision.close()
assert events.count(('hmirror',0))==2
assert events.count(('vflip',0))==2
assert events.count(('pwm_initial',0))==2
assert all(value==0 for key,value in events if key=='light')
assert events.count(('exposure',1))==2
assert events.count(('awb',1))==2
print('PASS extracted project: real calibrate entry saved; tracking loaded SAME file; both direction/light settings identical')
'''


class ProjectTests(unittest.TestCase):
    def test_extracted_project_full_calibration_to_tracking(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as td:
            root=Path(td)
            archive=build(root/'project.zip')
            with ZipFile(archive) as package:
                names=package.namelist()
                self.assertIn('camera_setup.py',names)
                self.assertNotIn('calibration.json',names)
                package.extractall(root/'app')
            env=dict(os.environ,TASK2_CALIBRATION_PATH=str(root/'persistent'/'calibration.json'))
            result=subprocess.run([sys.executable,'-c',SMOKE],cwd=root/'app',env=env,capture_output=True,text=True)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            self.assertIn('PASS extracted project',result.stdout)

    def test_light_setup_failure_stops_startup(self):
        from types import SimpleNamespace
        from camera_setup import open_light_off
        sdk=SimpleNamespace(pinmap=SimpleNamespace(set_pin_function=lambda *a:1),
                            err=SimpleNamespace(Err=SimpleNamespace(ERR_NONE=0)))
        with self.assertRaises(RuntimeError):open_light_off(sdk)
