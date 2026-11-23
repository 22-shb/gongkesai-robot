import hashlib
import importlib.util
import os
import runpy
import sys
import unittest
from pathlib import Path
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import build_package
from test_task3 import work_directory, fake_sdk, FakeDetector, scene, unpack


class DeliveryTests(unittest.TestCase):
    def test_standalones_work_without_adjacent_source_modules(self):
        with work_directory() as folder:
            entries = build_package.build_standalone(folder)
            prior_path = sys.path[:]
            try:
                sys.path[:] = [p for p in sys.path if Path(p or os.getcwd()).resolve() != ROOT]
                for entry in entries:
                    runpy.run_path(str(entry), run_name="standalone_import_check")
                    runtime = sys.modules["_task3_runtime"]
                    config = sys.modules["_task3_config"]
                    for mode in ("reference", "layout"):
                        cfg = str(Path(folder)/("test_"+entry.stem+"_"+mode+".json"))
                        def forbidden(_): raise AssertionError("Unexpected calibration UART")
                        v = runtime.Vision(fake_sdk(), mode, cfg, FakeDetector, forbidden)
                        try:
                            v.open()
                            v.collector.arm()
                            for stamp in range(0, 1001, 50):
                                v.process(v.cam.img, stamp)
                            saved = config.load_config(cfg)
                            self.assertTrue(saved["references"] if mode == "reference" else saved["layout"])
                        finally:
                            v.close()
            finally:
                sys.path[:] = prior_path
                for key in list(sys.modules):
                    if key.startswith("_task3_"):
                        del sys.modules[key]

    def test_archive_has_complete_model_and_valid_hashes(self):
        with work_directory() as folder:
            output = build_package.build(Path(folder)/"delivery.zip")
            with ZipFile(output) as archive:
                names = archive.namelist()
                self.assertEqual(len(names), len(set(names)))
                self.assertIn("app.yaml", names)
                for name in ("main.py", "采集标定.py", "任务识别标定.py", "任务三直接识别_等待OK.py", "中间人质中心标定_按键开始.py"):
                    self.assertIn(name, names)
                    self.assertIn("单文件版/" + name, names)
                self.assertIn("run('track_ok')",archive.read("任务三直接识别_等待OK.py").decode("utf-8"))
                self.assertIn("run('track_ok')",archive.read("任务三直接识别.py").decode("utf-8"))
                self.assertIn("run('aim')",archive.read("设置中心点.py").decode("utf-8"))
                self.assertIn("run('aim_calibrate')",archive.read("中间人质中心标定_按键开始.py").decode("utf-8"))
                self.assertFalse(any("calibration.json" in p or "/captures/" in p for p in names))
                for name in ("hostage_yolo11s.mud", "model_11135_npu.axmodel", "model_11135_vnpu.axmodel"):
                    self.assertEqual(archive.read("models/"+name), (ROOT/"models"/name).read_bytes())
                for line in archive.read("SHA256SUMS.txt").decode("utf-8").splitlines():
                    expected, name = line.split("  ", 1)
                    self.assertEqual(hashlib.sha256(archive.read(name)).hexdigest(), expected)
                for name in names:
                    self.assertNotIn("..", Path(name).parts)
                    if name.endswith(".py"):
                        compile(archive.read(name).decode("utf-8"), name, "exec")


if __name__ == "__main__":
    unittest.main()
