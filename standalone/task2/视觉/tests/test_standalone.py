import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

from build_standalone import build
from test_project import SMOKE


class StandaloneTests(unittest.TestCase):
    def test_editor_only_files_in_separate_empty_run_directories(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as td:
            root=Path(td)
            track,calibrate=build(root/'generated')
            cal_dir=root/'temporary_calibrate_run'
            track_dir=root/'temporary_tracking_run'
            cal_dir.mkdir();track_dir.mkdir()
            shutil.copy2(calibrate,cal_dir/'main.py')
            shutil.copy2(track,track_dir/'main.py')
            self.assertEqual([p.name for p in cal_dir.iterdir()],['main.py'])
            script=SMOKE.replace('import main\nimport config\n', '''import runpy
bundle=runpy.run_path('main.py')
assert bundle['MODE']=='calibrate'
main=bundle['_task2_modules']['main']
config=bundle['_task2_modules']['config']
''')
            script=script.replace('vision=main.Vision(sdk, config_path=config.DEFAULT_PATH)', '''# Simulate the next MaixVision run in another directory with only tracking main.py.
bundle=runpy.run_path(os.environ['TRACK_SCRIPT'])
assert bundle['MODE']=='track'
main=bundle['_task2_modules']['main']
main.init_uart=lambda comm:types.SimpleNamespace(close=lambda:None)
vision=main.Vision(sdk, config_path=config.DEFAULT_PATH)''')
            env=dict(os.environ,TASK2_CALIBRATION_PATH=str(root/'persistent'/'calibration.json'),
                     TRACK_SCRIPT=str(track_dir/'main.py'))
            result=subprocess.run([sys.executable,'-c',script],cwd=cal_dir,env=env,
                                  capture_output=True,text=True)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            self.assertTrue((root/'persistent'/'calibration.json').is_file())

    def test_persistent_configuration_survives_new_process_and_new_directory(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as td:
            root=Path(td)
            track,calibrate=build(root/'generated')
            save_dir=root/'save_run';load_dir=root/'load_run'
            save_dir.mkdir();load_dir.mkdir()
            shutil.copy2(calibrate,save_dir/'main.py')
            shutil.copy2(track,load_dir/'main.py')
            env=dict(os.environ,TASK2_CALIBRATION_PATH=str(root/'persistent'/'calibration.json'))
            writer="import runpy; b=runpy.run_path('main.py'); c=b['_task2_modules']['config']; d=c.defaults(); d['source']='photo-offline'; c.save_config(d); print(c.DEFAULT_PATH)"
            reader="import runpy; b=runpy.run_path('main.py'); c=b['_task2_modules']['config']; d,field=c.load_config(); assert d['source']=='photo-offline' and not field; print(c.DEFAULT_PATH)"
            a=subprocess.run([sys.executable,'-c',writer],cwd=save_dir,env=env,capture_output=True,text=True)
            b=subprocess.run([sys.executable,'-c',reader],cwd=load_dir,env=env,capture_output=True,text=True)
            self.assertEqual(a.returncode,0,a.stderr)
            self.assertEqual(b.returncode,0,b.stderr)
            self.assertEqual(a.stdout,b.stdout)
