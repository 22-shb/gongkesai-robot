"""Three camera workflows sharing geometry, field configuration and model."""
import os
import time
from config import (DEFAULT_PATH, SHAPES, load_config, save_record, FIXED_QR,
                    CAMERA_SIGNATURE, defaults)
from logic import CalibrationCollector, valid_detections, scene_order, REQUIRED_FRAMES, STABLE_MS
from protocol import RecognitionSession, CmdParser, qr_frame
from detector import Detector
from camera_setup import (CAM_W, CAM_H, CAM_FPS, LOCK_WARMUP_FRAMES,
                          CAM_READ_TIMEOUT_MS, configure_camera, open_light_off)
from uart0 import init_uart
from aim import load_point, save_point
from aim_calibration import AimCalibrator
from record_protocol import Parser as RecordParser, encode as record_encode
from recorder import Recorder

LOOP_MS = 50
DISPLAY_MS = 125
TEACH_DIRECTORY = "/root/arm_motion_records"
TRACK_AIM_Y_OFFSET = -49


def now_ms():
    return int(time.monotonic() * 1000)


def touch_to_image(tx, ty, width, height):
    scale = min(width / CAM_W, height / CAM_H)
    ox, oy = (width - CAM_W * scale) / 2, (height - CAM_H * scale) / 2
    return (tx - ox) / scale, (ty - oy) / scale


class Vision:
    def __init__(self, sdk, mode, config_path=DEFAULT_PATH, detector_factory=Detector,
                 uart_factory=init_uart, use_calibration=False):
        self.require_ok = mode == "track_ok"
        if self.require_ok:
            mode = "track"
        if mode not in ("reference", "layout", "track", "aim", "aim_calibrate"):
            raise ValueError("Mode must be reference, layout or track")
        self.sdk, self.mode, self.config_path = sdk, mode, config_path
        self.config = load_config(config_path) if mode in ("reference", "layout") or use_calibration else defaults()
        self.aim_path = os.path.join(os.path.dirname(os.path.abspath(config_path)), "aim.json")
        self.saved_point = load_point(self.aim_path)
        if mode == "track" and not use_calibration:
            self.saved_point = (self.saved_point[0], max(0, self.saved_point[1] + TRACK_AIM_Y_OFFSET))
        self.candidate_point = self.saved_point
        self.aim_editor = mode == "aim"
        self.aim_calibrator = AimCalibrator() if mode == "aim_calibrate" else None
        self.detector_factory, self.uart_factory = detector_factory, uart_factory
        self.cam = self.disp = self.light = self.detector = self.serial = self.touch = None
        self.session = RecognitionSession(self.config, use_calibration=use_calibration, reference=self.saved_point,
                                          staged_slots=mode == "track" and not use_calibration,require_ok=self.require_ok)
        self.collector = CalibrationCollector(mode) if mode in ("reference", "layout") else None
        self.parser = CmdParser()
        self.warmup = LOCK_WARMUP_FRAMES
        self.touch_down = False
        self.quit = False
        self.message = "Select shape, verify grasp position, SNAP" if mode == "reference" else "Place 3 shapes left-to-right; SNAP"
        if self.aim_editor:
            self.message = "Tap reference point; arrows fine tune; SAVE"
        if self.aim_calibrator is not None:
            self.message = "Place middle at arm aim; press START"
        self.failures = 0
        self.last_display = self.last_log = None
        self.last_packet = None
        self.teach_mode = False
        self.teach_recorder = None
        self.teach_parser = RecordParser()
        self.teach_last_ready = self.teach_last_display = None
        self.teach_error = ""

    def open(self):
        s = self.sdk
        print("TASK3-V1.7-AIM-CALIB" if self.aim_calibrator is not None else "TASK3-V1.0-CRUISE-SCAN" if self.require_ok else "TASK3-V1.4-CONTINUOUS-SCAN", self.mode, "QR=132", CAMERA_SIGNATURE, "REF", self.saved_point, flush=True)
        self.detector = self.detector_factory(s.nn)
        self.light = open_light_off(s)
        self.cam = s.camera.Camera(CAM_W, CAM_H, fps=CAM_FPS, buff_num=3)
        configure_camera(self.cam, s)
        self.disp = s.display.Display()
        if self.collector is not None or self.aim_editor or self.aim_calibrator is not None:
            self.touch = s.touchscreen.TouchScreen()
            print("AUTO AIM: START -> hold middle still -> SAVE; no UART" if self.aim_calibrator is not None else "AIM: tap point, arrows fine tune, SAVE; no UART" if self.aim_editor else "CALIBRATION: SNAP to sample", flush=True)
        else:
            self.serial = self.uart_factory(s.comm)
            self.send(qr_frame())
            print("UART0 115200; FIXED QR", FIXED_QR, "task3 default", SHAPES[FIXED_QR[2]],
                  "WAIT ASCII OK FROM CAR (CMD9 SELECTS SCAN)" if self.require_ok else "WAIT CMD4/ok", flush=True)

    def send(self, packet):
        if packet is None:
            return
        if self.serial.write(packet) != len(packet):
            raise RuntimeError("UART0 short write")
        self.last_packet = packet

    def enter_teaching(self):
        if self.teach_mode:
            return
        self.teach_mode = True
        self.session.handle(0)
        self.warmup = 0
        for name in ('cam','detector'):
            obj = getattr(self,name)
            setattr(self,name,None)
            if obj is not None and hasattr(obj,'close'):
                obj.close()
        try:
            self.teach_recorder = Recorder(TEACH_DIRECTORY)
            self.send(self.teach_recorder.ready_packet())
            self.teach_last_ready = now_ms()
            print('TASK3 TEACH MODE: inference stopped; original PA0 zero will be recorded',flush=True)
        except OSError as exc:
            self.teach_error = str(exc)
            print('TASK3 TEACH OPEN ERROR',repr(exc),flush=True)

    def poll_uart(self):
        if self.serial is None:
            return
        data = self.serial.read(256,0)
        if self.teach_mode:
            if self.teach_recorder is not None:
                for frame in self.teach_parser.feed(data):
                    self.send(self.teach_recorder.handle(frame,now_ms()))
            return
        for cmd,param in self.parser.feed(data):
            if cmd == 7 and param == 1 and self.require_ok:
                self.enter_teaching()
                return
            previous = (self.session.active,self.session.shape,self.session.center_first)
            self.send(self.session.handle(cmd,param))
            current = (self.session.active,self.session.shape,self.session.center_first)
            if current != previous:
                self.warmup = LOCK_WARMUP_FRAMES if self.session.active else 0

    def teaching_step(self):
        stamp = now_ms()
        logger = self.teach_recorder
        if logger is not None:
            try:
                logger.tick(stamp)
            except OSError as exc:
                logger.state = 'DISK ERROR'
                self.teach_error = str(exc)
                if logger.session is not None:
                    self.send(record_encode('F',logger.session,logger.rows,b'\x01'))
            if self.teach_last_ready is None or stamp-self.teach_last_ready>=500:
                self.send(logger.ready_packet())
                self.teach_last_ready = stamp
        if self.teach_last_display is None or stamp-self.teach_last_display>=200:
            img = self.sdk.image.Image(CAM_W,CAM_H)
            white = self.sdk.image.COLOR_WHITE
            img.draw_string(4,4,'TASK3 V1.0 TEACH',white)
            img.draw_string(4,30,'DISK ERROR' if self.teach_error else logger.state if logger else 'WAIT LOGGER',white)
            img.draw_string(4,56,'SUPPORT ARM / PA0 START-STOP',white)
            if logger is not None:
                img.draw_string(4,82,'ROWS=%d FLUSHED=%d' % (logger.rows,logger.flushed_rows),white)
                if logger.last_values is not None:
                    for i,value in enumerate(logger.last_values):
                        img.draw_string(4,108+i*22,'M%d: %s' % (i+1,'ERR' if value is None else '%+.2f deg' % value),white)
            img.draw_string(4,202,'CSV: /root/arm_motion_records',white)
            self.disp.show(img)
            self.teach_last_display = stamp

    def poll_touch(self):
        if self.touch is None:
            return
        tx, ty, pressed = self.touch.read()
        if pressed and not self.touch_down:
            x, y = touch_to_image(tx, ty, self.disp.width(), self.disp.height())
            if self.aim_calibrator is not None:
                self.calibration_touch(x, y)
                self.touch_down = bool(pressed)
                return
            if self.aim_editor:
                self.edit_point(x, y)
                self.touch_down = bool(pressed)
                return
            if 0 <= y < 25 and 0 <= x < 240 and self.mode == "reference":
                self.collector.select(1 + int(x // 80))
                self.message = "Selected %s; place at verified grasp position" % SHAPES[self.collector.shape]
            elif 210 <= y < CAM_H and 0 <= x < CAM_W:
                if x < 120:
                    self.collector.arm()
                    self.message = "Collecting: hold object AND camera still"
                elif x < 240:
                    self.collector.cancel()
                    self.message = "Cancelled; saved data kept"
                else:
                    self.quit = True
            # Elsewhere the detected center cross follows the object automatically.
        self.touch_down = bool(pressed)

    def calibration_touch(self, x, y):
        if not (0 <= x < CAM_W and 210 <= y < CAM_H):
            return
        action = int(x // 80)
        c = self.aim_calibrator
        if action == 0:
            c.arm()
            self.message = "Sampling S2; keep camera and scene still"
        elif action == 1:
            if c.point is None:
                self.message = "Not ready: START, then hold still"
                return
            try:
                self.saved_point = save_point(c.point, self.aim_path)
                self.candidate_point = self.saved_point
                self.session.reference = self.saved_point
                self.message = "SAVED REF=%d,%d" % self.saved_point
                print("TASK3 AUTO AIM SAVED", self.saved_point, self.aim_path, flush=True)
            except Exception as exc:
                self.message = "SAVE FAILED; old point kept; retry SAVE"
                print("TASK3 AUTO AIM SAVE ERROR", type(exc).__name__, str(exc), flush=True)
        elif action == 2:
            c.cancel()
            self.candidate_point = self.saved_point
            self.message = "Reset; saved point kept; press START"
        else:
            self.quit = True

    def edit_point(self, x, y):
        if not 0 <= x < CAM_W or not 0 <= y < CAM_H:
            return
        if y >= 210:
            if x < 120:
                try:
                    self.saved_point = save_point(self.candidate_point, self.aim_path)
                    self.session.reference = self.saved_point
                    self.message = "SAVED REF=%d,%d" % self.saved_point
                    print("TASK3 AIM SAVED", self.saved_point, self.aim_path, flush=True)
                except Exception as exc:
                    self.message = "SAVE FAILED; previous point kept"
                    print("TASK3 AIM SAVE ERROR", exc, flush=True)
            elif x < 240:
                self.candidate_point = self.saved_point
                self.message = "CANCELLED; restored saved point"
            else:
                self.quit = True
        elif y < 25 and x < 240:
            dx, dy = ((-1,0),(1,0),(0,-1),(0,1))[int(x//60)]
            px, py = self.candidate_point
            self.candidate_point = (max(0,min(319,px+dx)),max(0,min(239,py+dy)))
        else:
            self.candidate_point = (min(319,int(x+.5)),min(239,int(y+.5)))
            self.message = "Point selected; SAVE to apply"

    def capture(self, record, img):
        """Store the unannotated inference frame, then atomically commit its metadata."""
        root = os.path.join(os.path.dirname(os.path.abspath(self.config_path)), "captures")
        os.makedirs(root, exist_ok=True)
        suffix = str(self.collector.shape) if self.mode == "reference" else "all"
        name = "%s_%s_%d.jpg" % (self.mode, suffix, time.time_ns())
        final = os.path.join(root, name)
        temporary = final + ".tmp.jpg"
        try:
            img.save(temporary, quality=95)
            if not os.path.isfile(temporary) or not os.path.getsize(temporary):
                raise RuntimeError("Camera image save produced no data")
            os.replace(temporary, final)
            record["image"] = "captures/" + name
            record["saved_unix_ns"] = time.time_ns()
            self.config = save_record(self.config, self.mode, record, self.config_path)
        finally:
            if os.path.exists(temporary):
                os.remove(temporary)
        self.message = "SAVED %s; SNAP to collect again" % suffix
        print("TASK3 CALIBRATION SAVED", self.config_path, record, flush=True)

    def process(self, img, stamp):
        detections = self.detector.detect(img)
        if self.aim_calibrator is not None:
            point = self.aim_calibrator.update(detections, stamp)
            if point is not None:
                self.candidate_point = point
                self.message = "READY (%d,%d): press SAVE" % point
        elif self.collector is not None:
            record = self.collector.update(detections, stamp)
            if record is not None:
                try:
                    self.capture(record, img)
                except Exception as exc:
                    self.message = "SAVE FAILED; previous config kept; SNAP retry"
                    print("TASK3 SAVE ERROR", type(exc).__name__, str(exc), flush=True)
        elif not self.aim_editor:
            self.send(self.session.observe(detections, stamp))
        return detections

    def step(self):
        self.poll_uart()
        if self.teach_mode:
            self.teaching_step()
            return
        self.poll_touch()
        if self.quit:
            return
        img, detections = None, []
        stamp = now_ms()
        try:
            img = self.cam.read(block=True, block_ms=CAM_READ_TIMEOUT_MS)
            if img is None:
                raise RuntimeError("Camera read timed out")
            if self.warmup:
                self.warmup -= 1
                if self.collector is not None:
                    self.collector.window.reset()
                else:
                    self.send(self.session.observe([], stamp, healthy=False))
            else:
                # Use acquisition-completion time, not the timestamp before a blocked read.
                stamp = now_ms()
                detections = self.process(img, stamp)
            self.failures = 0
        except Exception as exc:
            self.failures += 1
            if self.aim_calibrator is not None:
                self.aim_calibrator.update([], now_ms())
                self.message = "CAMERA/MODEL ERROR; hold still to retry"
            elif self.collector is not None:
                self.collector.window.reset()
                self.message = "CAMERA/MODEL ERROR; sampling reset"
            else:
                self.send(self.session.observe([], now_ms(), healthy=False))
            print("TASK3 CAPTURE/INFERENCE ERROR", self.failures, type(exc).__name__, str(exc), flush=True)
            if self.failures >= 5:
                raise RuntimeError("Five consecutive camera/model failures") from exc
        stamp = now_ms()
        if img is not None and (self.last_display is None or stamp - self.last_display >= DISPLAY_MS):
            try:
                self.draw(img, detections)
                self.disp.show(img)
            except Exception as exc:
                print("TASK3 PREVIEW ERROR", type(exc).__name__, str(exc), flush=True)
            self.last_display = stamp
        if self.last_log is None or stamp - self.last_log >= 2000:
            progress = None if self.collector is None else (len(self.collector.window.frames), self.collector.window.span_ms)
            print("TASK3", self.mode, "warmup", self.warmup, "progress", progress,
                  "status", self.message if self.collector or self.aim_editor or self.aim_calibrator is not None else self.session.reason,
                  "centers", [(d["shape"], d["center"]) for d in valid_detections(detections)],
                  "TX", self.last_packet.hex(" ") if self.last_packet else "none", flush=True)
            self.last_log = stamp

    def draw(self, img, detections):
        image = self.sdk.image
        white, green, yellow = image.COLOR_WHITE, image.COLOR_GREEN, image.COLOR_YELLOW
        items = valid_detections(detections)
        wanted = self.session.slots.mapping.get(2,0) if self.session.center_first and self.session.slots else self.session.shape
        if self.aim_calibrator is not None:
            wanted = self.aim_calibrator.slots.mapping.get(2,0)
        ordered = scene_order(detections)
        for item in items:
            x, y, w, h = [int(round(v)) for v in item["rect"]]
            cx, cy = [int(round(v)) for v in item["center"]]
            color = green if (self.collector and item["shape"] == self.collector.shape) or (not self.collector and item["shape"] == wanted) else yellow
            img.draw_rect(x, y, w, h, color, 2)
            img.draw_cross(cx, cy, color, 7, 2)
            slots = self.aim_calibrator.slots if self.aim_calibrator is not None else self.session.slots
            slot = next((s for s, shape in slots.mapping.items() if shape == item['shape']),0) if slots else next((i + 1 for i, d in enumerate(ordered or []) if d is item), 0)
            img.draw_string(x, max(26, y - 12), "%d %.0f%% (%d,%d) S%d" % (item["shape"], item["score"] * 100, cx, cy, slot), color)
        selected = self.collector.shape if self.collector else self.session.shape
        ref_record = self.config["references"].get(str(selected))
        if self.collector is None and not self.session.use_calibration:
            rx, ry = self.session.reference
            img.draw_cross(rx, ry, white, 10, 1)
            ref_text = "REF=(%d,%d)" % (rx, ry)
        elif ref_record:
            rx, ry = [int(round(v)) for v in ref_record["observations"][0]["center"]]
            img.draw_cross(rx, ry, white, 10, 1)
            for item in items:
                if item["shape"] == selected:
                    cx, cy = [int(round(v)) for v in item["center"]]
                    img.draw_line(rx, ry, cx, cy, white, 1)
            ref_text = "REF%d=(%d,%d)" % (selected, rx, ry)
        else:
            ref_text = "REF%d NOT SAMPLED" % selected
        if self.aim_calibrator is not None:
            c = self.aim_calibrator
            img.draw_string(2, 2, "AIM CALIB V1.7 / MIDDLE S2", white)
            img.draw_string(2, 20, "SAVED=(%d,%d)" % self.saved_point, white)
            if c.armed:
                img.draw_string(2, 38, "HOLD %d/20 %d/1000ms" % (len(c.window.frames),c.window.span_ms), yellow)
                img.draw_string(2, 180, c.reason[:44], white)
            else:
                img.draw_string(2, 180, self.message[:44], white)
            if c.point is not None:
                img.draw_cross(c.point[0], c.point[1], green, 12, 2)
                img.draw_string(2, 56, "READY=(%d,%d)" % c.point, green)
            for i,label in enumerate(("START","SAVE","RESET","EXIT")):
                img.draw_rect(i*80,210,79,29,white,1)
                img.draw_string(i*80+4,217,label,white)
        elif self.aim_editor:
            px, py = self.candidate_point
            img.draw_cross(px, py, green, 10, 2)
            img.draw_string(2, 30, "POINT=(%d,%d)" % (px,py), white)
            img.draw_string(2, 48, "SAVED=(%d,%d)" % self.saved_point, white)
            img.draw_string(2, 180, self.message[:44], white)
            for i, label in enumerate(("LEFT", "RIGHT", "UP", "DOWN")):
                img.draw_rect(i*60,0,59,24,white,1)
                img.draw_string(i*60+2,4,label,white)
            for x, width, label in ((0,120,"SAVE"),(120,120,"CANCEL"),(240,80,"EXIT")):
                img.draw_rect(x,210,width-1,29,white,1)
                img.draw_string(x+8,217,label,white)
        elif self.collector:
            if self.mode == "reference":
                for index, label in enumerate(("1 CYL", "2 CONE", "3 DRUM")):
                    color = green if selected == index + 1 else white
                    img.draw_rect(index * 80, 0, 79, 24, color, 1)
                    img.draw_string(index * 80 + 4, 4, label, color)
            else:
                img.draw_string(2, 2, "LAYOUT: 3 shapes, left -> right", white)
            n, duration = len(self.collector.window.frames), self.collector.window.span_ms
            status = "ARMED" if self.collector.armed else "PAUSED"
            img.draw_string(2, 30, "%s %d/%df %d/%dms" % (status, n, REQUIRED_FRAMES, duration, STABLE_MS), white)
            img.draw_string(2, 48, ref_text if self.mode == "reference" else "All centers must stay still", white)
            img.draw_string(2, 180, self.message[:44], white)
            for x, width, label in ((0, 120, "SNAP"), (120, 120, "CANCEL"), (240, 80, "EXIT")):
                img.draw_rect(x, 210, width - 1, 29, white, 1)
                img.draw_string(x + 8, 217, label, white)
        else:
            img.draw_string(2, 2, ("CENTER S2 XY / WANT%d" % selected) if self.session.center_first else "QR132 TASK3=%d %s" % (selected, SHAPES[selected]), white)
            img.draw_string(2, 20, self.session.reason, white)
            img.draw_string(2, 38, ref_text, white)
            if self.session.slots is not None:
                img.draw_string(2, 56, "GLOBAL "+str(self.session.slots.mapping), white)
            img.draw_string(2, 219, "UART0 / DX right+ DY down+ / MODE4", white)
        if self.warmup:
            img.draw_string(2, 68, "CAMERA WARMUP %d" % self.warmup, yellow)

    def run(self):
        while not self.quit and not self.sdk.app.need_exit():
            start = now_ms()
            self.step()
            delay = LOOP_MS - (now_ms() - start)
            if delay > 0:
                self.sdk.time.sleep_ms(delay)

    def close(self):
        if self.teach_recorder is not None:
            try:
                self.teach_recorder.close(now_ms())
            except OSError as exc:
                print('TASK3 TEACH CLOSE ERROR',repr(exc),flush=True)
        if self.light is not None:
            try:
                self.light.duty(0)
            except Exception as exc:
                print("TASK3 LIGHT CLOSE ERROR", exc, flush=True)
        for name in ("serial", "cam", "light", "disp", "touch", "detector"):
            resource = getattr(self, name)
            setattr(self, name, None)
            if resource is not None and hasattr(resource, "close"):
                try:
                    resource.close()
                except Exception as exc:
                    print("TASK3 CLOSE ERROR", name, exc, flush=True)


def run(mode):
    import maix
    from maix import app, camera, comm, display, err, image, nn, pinmap, pwm, time as maix_time
    modules = {"app": app, "camera": camera, "comm": comm, "display": display,
               "err": err, "image": image, "nn": nn, "pinmap": pinmap,
               "pwm": pwm, "time": maix_time}
    if mode not in ("track", "track_ok"):
        from maix import touchscreen
        modules["touchscreen"] = touchscreen
    for name, module in modules.items():
        setattr(maix, name, module)
    vision = Vision(maix, mode)
    try:
        vision.open()
        vision.run()
    finally:
        vision.close()
