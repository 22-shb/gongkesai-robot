"""Run on camera AFTER placement: collect complete targets, save only all three colors.
No UART opened; never moves hardware. Automatically collects 20 stable frames/color.
"""
import argparse
import math
import time
from config import defaults, save_config, DEFAULT_PATH
from detection import detect_targets
from detector import COLOR_NAME
from camera_setup import (CAM_W, CAM_H, CAM_FPS, LOCK_WARMUP_FRAMES,
                          CAM_READ_TIMEOUT_MS, LOCK_EXPOSURE, configure_camera, open_light_off)

SAMPLES_PER_COLOR = 20
MAX_STEP = 8


class Calibrator:
    def __init__(self, samples=SAMPLES_PER_COLOR):
        self.required = samples
        self.samples = {c: [] for c in (3, 1, 2)}
        self.last = {}

    def add(self, bgr):
        """Only sample color inside verified complete annulus, excluding white/highlights."""
        import cv2
        import numpy as np

        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        observations = {}
        for c in (3, 1, 2):
            targets = detect_targets(bgr, c)
            if len(targets) != 1:
                self.last.pop(c, None)
                if len(self.samples[c]) < self.required:
                    self.samples[c].clear()
                continue
            target = targets[0]
            observations[c] = target
            if len(self.samples[c]) >= self.required:
                continue
            center = target['center']
            if c in self.last and math.dist(center, self.last[c]) > MAX_STEP:
                self.samples[c].clear()
            self.last[c] = center
            x, y, w, h = target['rect']
            yy, xx = np.ogrid[:240, :320]
            radius = ((xx - center[0]) / (w / 2)) ** 2 + ((yy - center[1]) / (h / 2)) ** 2
            ring = (radius > .72**2) & (radius < .88**2)
            allowed = np.zeros((240, 320), np.uint8)
            for lo, hi in defaults()['hsv'][str(c)]:
                allowed |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
            pixels = hsv[ring & (allowed > 0)]
            if len(pixels) >= 30:
                self.samples[c].append(pixels[::max(1, len(pixels)//200)][:200].copy())
        return observations

    @property
    def complete(self):
        return all(len(v) >= self.required for v in self.samples.values())

    def result(self, source='camera-field'):
        import numpy as np

        if not self.complete:
            raise ValueError('Incomplete calibration; previous file retained')
        config = defaults()
        config['source'] = source
        config['samples_per_color'] = {str(c): len(v) for c, v in self.samples.items()}
        config['captured_unix'] = int(time.time())
        for c, arrays in self.samples.items():
            pixels = np.concatenate(arrays)
            hues = pixels[:, 0].astype(float)
            # Red straddles 179/0. Unwrap before robust quantiles.
            if c == 1:
                hues = (hues + 90) % 180 - 90
            lo, hi = np.percentile(hues, (2, 98))
            lo, hi = int(math.floor(lo - 8)), int(math.ceil(hi + 8))
            smin = max(45, int(np.percentile(pixels[:, 1], 2)) - 45)
            vmin = max(20, int(np.percentile(pixels[:, 2], 2)) - 55)
            segments = [(lo, hi)]
            if lo < 0:
                segments = [(0, hi), (180 + lo, 179)]
            elif hi > 179:
                segments = [(lo, 179), (0, hi - 180)]
            config['hsv'][str(c)] = [[[a, smin, vmin], [b, 255, 255]] for a, b in segments]
        return config


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', default=str(DEFAULT_PATH))
    parser.add_argument('--max-seconds', type=int, default=180)
    args = parser.parse_args(argv)
    import maix
    from maix import app, camera, display, err, image, pinmap, pwm
    for name, module in (("camera", camera), ("err", err), ("pinmap", pinmap), ("pwm", pwm)):
        setattr(maix, name, module)
    cam = disp = light = None
    collector = Calibrator()
    try:
        light = open_light_off(maix)
        cam = camera.Camera(CAM_W, CAM_H, fps=CAM_FPS, buff_num=3)
        configure_camera(cam, maix)
        disp = display.Display()
        start = time.monotonic()
        warmup = LOCK_WARMUP_FRAMES
        while not app.need_exit() and time.monotonic() - start < args.max_seconds:
            img = cam.read(block=True, block_ms=CAM_READ_TIMEOUT_MS)
            if img is None:
                continue
            if warmup:
                warmup -= 1
                if not warmup and LOCK_EXPOSURE:
                    cam.exposure(int(cam.exposure()))
                    cam.gain(int(cam.gain()))
                    cam.awb_mode(camera.AwbMode.Manual)
            else:
                detections = collector.add(image.image2cv(img, ensure_bgr=True, copy=True))
                for target in detections.values():
                    cx, cy = map(round, target['center'])
                    img.draw_cross(cx, cy, image.COLOR_GREEN, 6, 2)
            img.draw_cross(160, 120, image.COLOR_WHITE, 8, 1)
            status = ' '.join('%s:%d/%d' % (COLOR_NAME[c], len(collector.samples[c]), collector.required) for c in (3,1,2))
            img.draw_string(2, 2, status, image.COLOR_WHITE)
            disp.show(img)
            if collector.complete:
                save_config(collector.result(), args.output)
                print('FIELD CALIBRATION SAVED', args.output, flush=True)
                return
        raise RuntimeError('Calibration incomplete/cancelled; old configuration retained')
    finally:
        for resource in (light, cam, disp):
            if resource is not None:
                try:
                    if resource is light:
                        resource.duty(0)
                except Exception as exc:
                    print('light off failed:', exc, flush=True)
                try:
                    resource.close()
                except Exception as exc:
                    print('resource close failed:', exc, flush=True)


if __name__ == '__main__':
    main()
