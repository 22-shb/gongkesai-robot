"""Task2 UART0 camera entry; screen center reference, right+/down+."""
import struct
from pathlib import Path
from detector import choose_target, COLOR_NAME
from protocol import pack_frame, CmdParser, TargetSession, CONFIRM_FRAMES, REF_TARGET
from config import defaults, load_config, DEFAULT_PATH
from uart0 import init_uart
from camera_setup import (CAM_W, CAM_H, CAM_FPS, CAM_HMIRROR, CAM_VFLIP,
                          FILL_LIGHT_DUTY, LOCK_WARMUP_FRAMES,
                          CAM_READ_TIMEOUT_MS, LOCK_EXPOSURE, configure_camera, open_light_off)
# MaixVision: keep this single project/app ID and change only this mode line.
APP_MODE = "track"
USE_CALIBRATION = False  # Direct tracking: ignore saved calibration unless explicitly enabled.
BUILD="T2-R4"
UART_BAUD=115200
LOOP_INTERVAL_MS=50
DISPLAY_INTERVAL_MS=125
CAM_EXPOSURE=CAM_GAIN=None
ALIGN_TOL_X=ALIGN_TOL_Y=1
DY_UP_POSITIVE=False
YOLO_MODEL_PATHS = tuple(Path("/root") / folder / "model_11175.mud"
                         for folder in ("Model", "models", "model", "Models"))
YOLO_TARGET_CONF = 0.50
YOLO_IOU = 0.45

class Vision:
    """单路相机；实时部分通过SDK依赖注入，PC测试可使用替身。"""

    def __init__(self, sdk, config_path=None):
        self.config_path = config_path if config_path is not None else (DEFAULT_PATH if USE_CALIBRATION else None)
        if self.config_path is None:
            self.config, self.calibrated = defaults(), False
        else:
            self.config, self.calibrated = load_config(self.config_path)
        self.sdk = sdk
        self.cam = self.serial = self.disp = self.light = None
        self.model = None
        self.target_classes = {}
        self.session = TargetSession()
        self.parser = CmdParser()
        self.lock_wait = 0
        self.last_display = self.last_log = None
        self.camera_errors = self.display_errors = 0
        self.last_packet = None

    def log(self, *args):
        print(*args, flush=True)

    def open(self):
        s = self.sdk
        path = next((path for path in YOLO_MODEL_PATHS if path.is_file()), None)
        if path is None:
            raise FileNotFoundError("YOLO model not found: " + ", ".join(map(str, YOLO_MODEL_PATHS)))
        self.model = s.nn.YOLO11(model=str(path), dual_buff=False)
        labels = [label.strip().lower() for label in self.model.labels]
        for color, name in COLOR_NAME.items():
            label = "target_" + name.lower()
            if label not in labels:
                raise ValueError("YOLO model %s is missing label %s" % (path, label))
            self.target_classes[color] = labels.index(label)
        self.log("YOLO loaded:", path)
        self.serial = init_uart(s.comm)
        self.light = open_light_off(s)
        self.cam = s.camera.Camera(CAM_W, CAM_H, fps=CAM_FPS, buff_num=3)
        configure_camera(self.cam, s)
        self.disp = s.display.Display()
        self.log("CONFIG", "FIELD CALIBRATED" if self.calibrated else "UNCALIBRATED DEFAULTS")
        self.log("CALIBRATION PATH", self.config_path if self.config_path is not None else "BYPASSED")
        self.log("VISION", BUILD, COLOR_NAME[self.session.color], "WAIT_OK; REF", REF_TARGET)
        self.log("UART0 PIO U0T=TX U0R=RX", UART_BAUD, "MODE=3; DX right+, DY", "up+" if DY_UP_POSITIVE else "down+")

    def send(self, packet):
        sent = self.serial.write(packet)
        if sent != len(packet):
            raise RuntimeError("UART short write: %s/%d" % (sent, len(packet)))
        self.last_packet = packet

    def report(self, detection):
        packet = self.session.observe(detection)
        if packet is not None:
            self.send(packet)

    def detect_target(self, img):
        # YOLO11 maps boxes back to the original 320x240 camera image.
        color = self.session.color
        target_class = self.target_classes[color]
        candidates = []
        for obj in self.model.detect(img, conf_th=YOLO_TARGET_CONF, iou_th=YOLO_IOU):
            if obj.class_id != target_class or obj.w <= 0 or obj.h <= 0:
                continue
            x, y, w, h = obj.x, obj.y, obj.w, obj.h
            candidates.append({"color": color, "center": (x + w / 2, y + h / 2),
                               "size": max(w, h), "rect": (x, y, w, h),
                               "confidence": int(round(100 * obj.score)),
                               "area": w * h, "method": "YOLO"})
        candidates.sort(key=lambda item: (item["confidence"], item["area"]), reverse=True)
        return choose_target(candidates, self.session.last_center)

    def poll_uart(self):
        changed = False
        for cmd, param in self.parser.feed(self.serial.read(256, 0)):
            previous = (self.session.state, self.session.color)
            self.session.handle(cmd, param)
            changed |= previous != (self.session.state, self.session.color)
        current = (self.session.state, self.session.color)
        # 停止+ok可能粘在同一次读取中：即使最终仍为TRACK，也要重新预热。
        if changed:
            self.last_packet = None
            self.log("TARGET", current)
            if current[0] == "TRACK":
                self.lock_wait = LOCK_WARMUP_FRAMES
            else:
                self.lock_wait = 0
            self.cam.exp_mode(self.sdk.camera.AeMode.Auto)
            self.cam.awb_mode(self.sdk.camera.AwbMode.Auto)

    def lock_camera(self):
        exposure = self.cam.exposure() if CAM_EXPOSURE is None else CAM_EXPOSURE
        gain = self.cam.gain() if CAM_GAIN is None else CAM_GAIN
        self.cam.exposure(int(exposure))
        self.cam.gain(int(gain))
        self.cam.awb_mode(self.sdk.camera.AwbMode.Manual)
        self.log("exposure locked:", exposure, "gain:", gain)

    def draw(self, img, detection):
        image = self.sdk.image
        img.draw_cross(REF_TARGET[0], REF_TARGET[1], image.COLOR_WHITE, 8, 1)
        color = image.COLOR_YELLOW
        if self.session.state == "WAIT_OK":
            text = "%s WAIT ok %s" % (COLOR_NAME[self.session.color], "SEEN" if detection else "NO TARGET")
        elif self.lock_wait:
            text = "WARMUP %d" % self.lock_wait
        elif detection is None:
            text = "%s NOT FOUND" % COLOR_NAME[self.session.color]
            color = image.COLOR_RED
        elif self.last_packet is None or self.last_packet[4] == 0:
            text = "CONFIRM %d/%d" % (self.session.hits, CONFIRM_FRAMES)
        else:
            dx, dy = struct.unpack_from("<hh", self.last_packet, 6)
            aligned = abs(dx) <= ALIGN_TOL_X and abs(dy) <= ALIGN_TOL_Y
            text = "dx=%d dy=%d %s" % (dx, dy, "ALIGNED" if aligned else "TRACK")
            color = image.COLOR_GREEN
        if detection is not None:
            text += " " + detection.get("method", "RINGS")
            x, y, w, h = detection["rect"]
            cx, cy = (int(round(v)) for v in detection["center"])
            img.draw_rect(x, y, w, h, color, 2)
            img.draw_cross(cx, cy, color, 3, 1)
            img.draw_line(REF_TARGET[0], REF_TARGET[1], cx, cy, color, 1)
            img.draw_string(2, 20, "CENTER x=%d y=%d %s" %
                            (cx, cy, detection.get("method", "RINGS")), color)
        if not self.calibrated:
            text = "DEFAULT " + text
        img.draw_string(2, 2, text, color, scale=1.0)
        img.draw_string(2, CAM_H - 18, "%s %s REF=%d,%d" %
                        (BUILD, self.session.state, *REF_TARGET), image.COLOR_WHITE)

    def step(self):
        self.poll_uart()
        img = None
        try:
            img = self.cam.read(block=True, block_ms=CAM_READ_TIMEOUT_MS)
            if img is None:
                raise RuntimeError("camera returned None")
        except Exception as exc:
            self.session.reset_observation()
            if self.session.state == "TRACK":
                self.send(self.session.observe(None))
            self.camera_errors += 1
            if self.camera_errors == 1 or self.camera_errors % 20 == 0:
                self.log("CAM_RETRY", self.camera_errors, exc)
            return
        self.camera_errors = 0
        detection = None
        if self.session.state in ("TRACK", "WAIT_OK"):
            if self.lock_wait:
                self.lock_wait -= 1
                self.session.reset_observation()
                if not self.lock_wait and LOCK_EXPOSURE:
                    self.lock_camera()
                self.report(None)
            else:
                try:
                    detection = self.detect_target(img)
                except Exception as exc:
                    self.log("DETECTION ERROR", exc)
                    detection = None
                self.report(detection)
        now = self.sdk.time.ticks_ms()
        if self.last_display is None or now - self.last_display >= DISPLAY_INTERVAL_MS:
            try:
                self.draw(img, detection)
                self.disp.show(img)
                self.display_errors = 0
            except Exception as exc:
                self.display_errors += 1
                if self.display_errors == 1 or self.display_errors % 20 == 0:
                    self.log("preview failed; UART continues:", exc)
            self.last_display = now
        if self.last_log is None or now - self.last_log >= 2000:
            report = self.last_packet.hex(" ") if self.last_packet else "none"
            self.log(BUILD, self.session.state, COLOR_NAME[self.session.color], "TX", report)
            self.last_log = now

    def run(self):
        while not self.sdk.app.need_exit():
            start = self.sdk.time.ticks_ms()
            self.step()
            delay = LOOP_INTERVAL_MS - (self.sdk.time.ticks_ms() - start)
            if delay > 0:
                self.sdk.time.sleep_ms(delay)

    def close(self):
        if self.light is not None:
            try:
                self.light.duty(0)
            except Exception as exc:
                self.log("light off failed:", exc)
        for name in ("light", "cam", "serial", "disp"):
            resource = getattr(self, name, None)
            if resource is not None:
                try:
                    resource.close()
                except Exception as exc:
                    self.log("close failed:", name, exc)
                setattr(self, name, None)
        self.model = None


def main():
    import maix
    # 显式载入各模块，兼容maix包不自动导出子模块的环境。
    from maix import app, camera, comm, display, err, image, nn, pinmap, pwm, time, uart
    for name, module in (("comm", comm), ("app", app), ("camera", camera), ("display", display),
                         ("err", err), ("image", image), ("nn", nn), ("pinmap", pinmap),
                         ("pwm", pwm), ("time", time), ("uart", uart)):
        setattr(maix, name, module)
    vision = Vision(maix)
    try:
        vision.open()
        vision.run()
    finally:
        vision.close()


def launch(mode=APP_MODE):
    if mode == "calibrate":
        import calibrate
        calibrate.main([])
    elif mode == "track":
        main()
    else:
        raise ValueError('APP_MODE must be calibrate or track')


if __name__ == "__main__":
    launch()
