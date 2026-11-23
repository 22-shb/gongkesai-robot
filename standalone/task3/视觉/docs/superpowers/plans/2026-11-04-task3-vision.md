> 用户后续澄清已落实：正式程序直接使用已训练模型，忽略标定文件；下列标定流程仅保留为可选工具。默认误差相对画面中心，单目标可识别但槽位未知时S=0。

# Task3 vision implementation plan

**Goal:** Deliver independent task-three camera programs for stable object-center sampling, scene calibration, and recognition with fixed task code 132.

**Architecture:** Keep camera settings and UART0 transport identical to task two. Share pure Python detection, stability, persistence and protocol logic between two calibration modes and tracking. Package all three original device model files with runnable MaixVision scripts.

**Tech Stack:** MaixPy, nn.YOLO11, Python standard library, existing POSIX UART0 transport.

## Constraints

- Project directory: `D:/HAL_project/任务三视觉`.
- Cylinder=1, cone=2, waist_drum=3. Fixed QR digits=(1,3,2); task three selects cone.
- UART0 U0T/U0R, 115200 8N1. Calibration opens no serial port.
- 320x240, same orientation/light/exposure for sampling and recognition.
- Use actual bounding-box center, right+/down+; retain MODE=4, S=slot 1..3.
- No measured reference points are shipped. Missing/invalid calibration yields B=0.

### Task 1: Pure calibration and recognition logic

Files: `logic.py`, `config.py`, `protocol.py`, `tests/test_task3.py`.

Interfaces: `StableWindow.add(observations, now_ms)` returns stable means or None; `CalibrationCollector.update(detections, now_ms)` returns one completed sample record or None; `RecognitionSession.observe(detections, now_ms)` returns a 14-byte MODE=4 frame when enabled.

- [x] Implement finite/geometry checks and a complete-window stability bound: 20 frames AND 1000 ms, <=4 px full-window span, reset on misses, ambiguity, identity or size changes and long frame gaps.
- [x] Persist each reference and complete three-shape scene with schema validation and atomic replacement, retaining old data after failed writes.
- [x] Verify with `D:/ANACONDA/python.exe -m unittest discover -s tests -v` using stationary/jitter/drift/lost/duplicate sequences and packet decoding.

```python
assert len(pack_frame(1, 1, 3, 2)) == 14
assert collector.update([], 100) is None
```

### Task 2: Camera modes and UI

Files: `detector.py`, `runtime.py`, `main.py`, `采集标定.py`, `任务识别标定.py`, `camera_setup.py`, `uart0.py`.

Interfaces: `run(mode)` takes `reference`, `layout`, or `track`; all modes use `Detector.detect(img)` to obtain the same physical centers. Calibration requires explicit SNAP after verified placement; saves raw image plus metadata before acknowledging success.

- [x] Strictly check model labels and synchronous inference (`dual_buff=False`) to associate detection with its captured image.
- [x] Display object-center cross, saved/candidate reference and collection progress. Allow touch shape selection and SNAP/CANCEL; touch coordinates account for display letterboxing.
- [x] Track on command A5 04 PARAM 5A (or ok for fixed cone); stop on CMD0; CMD1/5 resend fixed QR132. Do not send unsupported ball/target commands into task-three control.
- [x] Exercise runtime with injected fake Maix camera/display/NN/touch/serial, including capture failures and recovery.

### Task 3: Deployment and delivery

Files: `build_package.py`, `app.yaml`, `使用说明.md`, `models/*`, generated `单文件版/*` and ZIP.

- [x] Generate self-contained editor scripts with internal modules namespaced; all entries share persistent config path and the original model files.
- [x] Run `D:/ANACONDA/python.exe build_package.py`, compile sources, verify ZIP paths and SHA256 of each original model.
- [x] Document exact button workflow, calibration meanings, QR third-digit semantics, wire examples, existing UART0 prerequisites and untested physical hardware limits.

Self-review: requirements map to tasks 1-3; interfaces above have matching producers/consumers; no additional agents, installations, vehicle firmware changes or physical actions are needed.
