"""MaixCAM2 YOLO and UART0 for the gongkesai route."""

import json
import math
import os
import re
import struct

from maix import app, camera, comm, display, image, time


BUILD = "GONGKESAI-R41-TASK1-TASK2-TASK3-YOLO-UART0"
UART_DEV = "/dev/ttyS0"
UART_BAUD = 115200
UART_RX_MAX_BYTES = 256
CAM_W, CAM_H = 320, 240
CAM_FPS = 25
CAM_READ_TIMEOUT_MS = 150
CAM_HMIRROR = False
CAM_VFLIP = False

PREVIEW_ENABLED = True
DISPLAY_INTERVAL_MS = 100
PREVIEW_JPEG_QUALITY = 55
FRAME_MAX_AGE_MS = 250
REQUEST_TIMEOUT_MS = 1000
RUNTIME_LOG = "/root/task1_yolo_sweep.log"
HANG_DUMP_SECONDS = 5

LOCK_EXPOSURE = True
CAM_EXPOSURE = None
CAM_GAIN = None
BALL_EXPOSURE_SCALE = 0.75
LOCK_WARMUP_FRAMES = 20

QR_CAM_SIZE = (640, 480)
QR_READ_TIMEOUT_MS = 500
QR_CV_FALLBACK_EVERY = 15
QR_PATTERN = re.compile(r"^[1-3]{3}$")
QR_CONFIRM_FRAMES = 2
QR_TX_INTERVAL_MS = 500
QR_DIGIT_SEGMENTS = {1: (2, 4), 2: (0, 2, 3, 5, 6), 3: (0, 2, 3, 4, 6)}
REF_BALL = (200, 70)
SINGLE_BALL_X_TOL = 3
SINGLE_BALL_Y_TOL = 3
SINGLE_BALL_STABLE_FRAMES = 5
SINGLE_BALL_INDEX_X_DIRECTION = 1
ROW_MAX_DY = 50
COLOR_NAME = {1: "RED", 2: "GREEN", 3: "BLUE"}
TARGET_REFERENCE = (138, 112)
TARGET_CONFIRM_FRAMES = 3
TARGET_MAX_CENTER_STEP = 25
TASK3_FRAME_MAX_AGE_MS = 150

BIN_REFERENCE_PATH = "/root/task1_yolo_bucket_reference.json"
BIN_SCENE_BOTTOM_Y = 150
BIN_TOLERANCE_PX = 2
BIN_CENTERED_FRAMES = 3
BIN_CALIBRATION_FRAMES = 20
BIN_MODEL = "hostage_yolo11s.mud"
BIN_REFERENCE_SCHEMA = "11135-box-center-v1"


def log(*args):
    print(*args, flush=True)


def pack_frame(mode, a=0, b=0, c=0, dx=0, dy=0, size=0):
    dx = max(-32768, min(32767, int(dx)))
    dy = max(-32768, min(32767, int(dy)))
    size = max(0, min(65535, int(size)))
    body = struct.pack("<BBBBhhH", mode & 0xFF, a & 0xFF, b & 0xFF, c & 0xFF, dx, dy, size)
    return bytes([0xA3, 0xB3]) + body + bytes([sum(body) & 0xFF, 0xC3])


class CmdParser:
    """Read framed commands and the ASCII QR acknowledgement."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf.extend(data)
        commands = []
        while self.buf:
            if self.buf[0] in b"oO":
                if len(self.buf) < 2:
                    break
                if self.buf[1] in b"kK":
                    commands.append((None, 0))
                    del self.buf[:2]
                    continue
            if self.buf[0] != 0xA5:
                del self.buf[0]
                continue
            if len(self.buf) < 4:
                break
            if self.buf[3] != 0x5A:
                del self.buf[0]
                continue
            commands.append((self.buf[1], self.buf[2]))
            del self.buf[:4]
        return commands


class PosixUart:
    """Single-threaded Linux UART transport; no Maix UART object or callbacks.

    Only transport changes: wire format, parser, observation rate and state
    machine belong to the caller. A completed write means accepted by the OS,
    not an acknowledgement from the STM32.
    """

    def __init__(self, device, baud):
        import os as posix_os
        import termios
        import select
        import time as host_time
        import errno

        if baud != 115200:
            raise ValueError("POSIX UART diagnostic supports 115200 only")
        self._os = posix_os
        self._select = select.select
        self._clock = host_time.monotonic
        self._errno = errno
        self._fd = None
        self._write_timeout = 0.020
        fd = posix_os.open(device, posix_os.O_RDWR | posix_os.O_NOCTTY | posix_os.O_NONBLOCK)
        self._fd = fd
        try:
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0  # raw input: no software flow control or CR/LF mapping
            attrs[1] = 0  # raw output
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL  # 8N1, no RTS/CTS
            attrs[3] = 0  # no canonical buffering, echo, or terminal signals
            attrs[4] = attrs[5] = termios.B115200
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            # Discard only input left by the removed SDK listener, once at open.
            termios.tcflush(fd, termios.TCIFLUSH)
        except BaseException:
            self.close()
            raise

    def _require_open(self):
        if self._fd is None:
            raise OSError(self._errno.EBADF, "UART is closed")
        return self._fd

    def read(self, max_bytes=256, timeout_ms=0):
        fd = self._require_open()
        if timeout_ms != 0:
            raise ValueError("POSIX UART read is nonblocking; use timeout_ms=0")
        if not 1 <= max_bytes <= 256:
            raise ValueError("UART read size must be 1..256")
        try:
            return self._os.read(fd, max_bytes)
        except OSError as exc:
            if exc.errno in (self._errno.EAGAIN, self._errno.EWOULDBLOCK, self._errno.EINTR):
                return b""
            raise

    def write(self, data):
        fd = self._require_open()
        payload = bytes(data)
        if len(payload) > 256:
            raise ValueError("UART write size must be <=256")
        offset = 0
        deadline = self._clock() + self._write_timeout
        while offset < len(payload):
            remaining = deadline - self._clock()
            if remaining <= 0:
                raise TimeoutError("POSIX UART TX timeout: %d/%d bytes" % (offset, len(payload)))
            try:
                written = self._os.write(fd, payload[offset:])
            except OSError as exc:
                if exc.errno not in (self._errno.EAGAIN, self._errno.EWOULDBLOCK, self._errno.EINTR):
                    raise
                remaining = deadline - self._clock()
                if remaining <= 0:
                    raise TimeoutError("POSIX UART TX timeout: %d/%d bytes" % (offset, len(payload)))
                try:
                    _, ready, _ = self._select([], [fd], [], remaining)
                except InterruptedError:
                    continue  # Deadline is checked again; no unbounded busy retry.
                if not ready:
                    raise TimeoutError("POSIX UART TX timeout: %d/%d bytes" % (offset, len(payload)))
                continue
            if not 0 < written <= len(payload) - offset:
                raise OSError(self._errno.EIO, "POSIX UART invalid/zero write: %s" % written)
            offset += written
        return offset

    def close(self):
        fd, self._fd = self._fd, None
        if fd is not None:
            self._os.close(fd)


def uart0_preflight():
    """Reject a console, DMA-assigned, or occupied UART0 before opening it."""
    import errno
    import glob

    if UART_DEV != '/dev/ttyS0':
        raise RuntimeError('UART0 PIO variant requires /dev/ttyS0')
    with open('/proc/cmdline', 'r') as stream:
        command_line = stream.read(8192)
    with open('/proc/consoles', 'r') as stream:
        consoles = stream.read(8192)
    if re.search(r'(?:^|\s)console=ttyS0(?:,|\s|$)', command_line):
        raise RuntimeError('UART0 is the kernel console. Disable maix_system_console and reboot normally first.')
    for line in consoles.splitlines():
        if line.split() and line.split()[0] == 'ttyS0' and re.search(r'\([^)]*E[^)]*\)', line):
            raise RuntimeError('UART0 kernel console is still enabled; refusing control traffic')
    with open('/boot/configs', 'r') as stream:
        configs = stream.read(65537)
    values = re.findall(r'(?m)^[ \t]*maix_system_console[ \t]*=[ \t]*([01])[ \t]*(?:#[^\r\n]*)?\r?$', configs)
    if values != ['0']:
        raise RuntimeError('Expected one maix_system_console=0 boot setting; refusing UART0')
    node = '/sys/class/tty/ttyS0/device/of_node'
    if not os.path.isdir(node):
        raise RuntimeError('UART0 device tree unavailable; cannot verify missing DMA assignments')
    if os.path.exists(node + '/dmas') or os.path.exists(node + '/dma-names'):
        raise RuntimeError('UART0 has DMA assignments on this image; this PIO workaround does not apply')
    driver = os.path.realpath('/sys/class/tty/ttyS0/device/driver')
    if os.path.basename(driver) != 'ax-apb-uart':
        raise RuntimeError('UART0 driver is not the inspected ax-apb-uart driver: ' + driver)
    owners = set()
    for descriptor in glob.glob('/proc/[0-9]*/fd/[0-9]*'):
        try:
            target = os.readlink(descriptor)
        except OSError as exc:
            if exc.errno in (errno.ENOENT, errno.ESRCH, errno.EBADF):
                continue  # A process or descriptor disappeared during enumeration.
            raise RuntimeError('Cannot verify UART0 ownership: ' + str(exc))
        if target == '/dev/ttyS0':
            owners.add(descriptor.split('/')[2])
    if owners:
        raise RuntimeError('UART0 already opened by PID(s) ' + ','.join(sorted(owners)) +
                           '; stop its login/terminal service before testing')
    log('UART0 PRECHECK OK: no kernel console, no DT DMA channels, no existing UART0 owner; expecting PIO fallback')


def init_uart():
    uart0_preflight()
    if not hasattr(comm, "rm_default_comm_listener"):
        raise RuntimeError("UART0 diagnostic requires maix.comm.rm_default_comm_listener")
    log("UART0: releasing SDK default listener (normally UART4 on this device)")
    removed = comm.rm_default_comm_listener()
    log("SDK default listener removal returned", removed)
    port = PosixUart(UART_DEV, UART_BAUD)
    log("UART0 BACKEND=POSIX / U0T=TX U0R=RX / no pin remapping / DMA_UNASSIGNED / 115200 8N1")
    return port


class YoloDetection:
    """A named detection in camera pixel coordinates."""
    __slots__ = ("name", "score", "x", "y", "w", "h")

    def __init__(self, name, score, x, y, w, h):
        self.name, self.score = name, float(score)
        self.x, self.y, self.w, self.h = float(x), float(y), float(w), float(h)

    @property
    def cx(self):
        return self.x + self.w / 2.0

    @property
    def cy(self):
        return self.y + self.h / 2.0

    def rect(self):
        return (self.x, self.y, self.w, self.h)


def yolo_box_iou(a, b):
    """两个 (x, y, w, h) 的交并比"""
    ax2, ay2, bx2, by2 = a[0] + a[2], a[1] + a[3], b[0] + b[2], b[1] + b[3]
    iw = min(ax2, bx2) - max(a[0], b[0])
    ih = min(ay2, by2) - max(a[1], b[1])
    if iw <= 0 or ih <= 0:
        return 0.0
    inter = iw * ih
    return inter / float(a[2] * a[3] + b[2] * b[3] - inter + 1e-9)


BALL_LABELS = ("ball_red", "ball_green", "ball_blue")
BALL_MODEL_LABELS = BALL_LABELS + ("target_red", "target_green", "target_blue")


def yolo_ball_candidates(detections):
    """Return the original task-one candidate schema, or None on inference failure."""
    if detections is None:
        return None
    targets = [d for d in detections if d.name.startswith("target_")]
    balls = []
    for det in detections:
        if det.name not in BALL_LABELS or det.score < 0.50:
            continue
        if min(det.w, det.h) < 10 or max(det.w, det.h) > 110:
            continue
        aspect = det.w / max(1.0, det.h)
        if not 0.55 <= aspect <= 1.80:
            continue
        if not (0 <= det.cx < CAM_W and 0 <= det.cy < CAM_H):
            continue
        if any(t.score > det.score and yolo_box_iou(det.rect(), t.rect()) >= 0.50 for t in targets):
            continue
        balls.append(det)
    balls.sort(key=lambda d: -d.score)
    kept = []
    for det in balls:
        if any(yolo_box_iou(det.rect(), old.rect()) >= (0.30 if old.name == det.name else 0.40)
               for old in kept):
            continue
        kept.append(det)
    out = {1: [], 2: [], 3: []}
    for det in kept:
        cid = BALL_LABELS.index(det.name) + 1
        rect = (int(round(det.x)), int(round(det.y)),
                int(round(det.w)), int(round(det.h)))
        score = int(max(1, det.w * det.h * 0.785 * det.score))
        out[cid].append((cid, int(round(det.cx)), int(round(det.cy)),
                         int(round(max(det.w, det.h))), score, rect, False))
    for cid in out:
        out[cid] = out[cid][:3]
    return out


TASK_MODEL_DIR = "/root/models"
BUCKET_MODEL_LABELS = ("cylinder", "cone", "waist_drum", "bucket")


def resolve_task_model(filename):
    from configparser import ConfigParser

    local_models = os.path.join(os.path.dirname(os.path.abspath(__file__)), "models")
    problems = []
    for directory in (local_models, TASK_MODEL_DIR):
        path = os.path.join(directory, filename)
        if not os.path.isfile(path):
            problems.append("missing " + path)
            continue
        config = ConfigParser(interpolation=None)
        try:
            with open(path, encoding="utf-8-sig") as stream:
                config.read_file(stream)
            weights = [config["basic"][key].strip() for key in ("model_npu", "model_vnpu")]
        except Exception as exc:
            problems.append("%s: invalid .mud: %s" % (path, exc))
            continue
        if not all(weights):
            problems.append("%s: missing NPU or VNPU weight filename" % path)
            continue
        missing = [os.path.join(directory, weight) for weight in weights
                   if not os.path.isfile(os.path.join(directory, weight))]
        if not missing:
            return path
        problems.extend("missing " + weight for weight in missing)
    raise RuntimeError("%s unavailable; %s" % (filename, "; ".join(problems)))


class BucketTensorModel:
    """11135 has two four-channel outputs. Select them by name, not shape."""

    def __init__(self, nn, path):
        self.model = nn.NN(path, dual_buff=False)
        self.labels = self.model.extra_info_labels()
        config = self.model.extra_info()
        self.mean = [float(v) for v in config["mean"].split(",")]
        self.scale = [float(v) for v in config["scale"].split(",")]
        shape = tuple(self.model.inputs_info()[0].shape)
        if shape not in ((1, 3, 256, 320), (1, 256, 320, 3)):
            raise ValueError("unexpected 11135 input shape %s" % (shape,))

    def detect(self, img, labels):
        import numpy as np
        from maix import tensor

        output = self.model.forward_image(img, self.mean, self.scale,
                                          fit=image.Fit.FIT_CONTAIN, copy_result=False)
        scores = tensor.tensor_to_numpy_float32(output["/model.23/Sigmoid_output_0"], copy=False)
        distances = tensor.tensor_to_numpy_float32(output["/model.23/dfl/conv/Conv_output_0"], copy=False)
        if scores.shape != (1, 4, 1680) or distances.shape != (1, 4, 1680, 1):
            raise ValueError("unexpected 11135 outputs: scores=%s distances=%s" %
                             (scores.shape, distances.shape))
        scores, distances = scores[0], distances[0, :, :, 0]
        classes = scores.argmax(axis=0)
        best_scores = scores[classes, np.arange(scores.shape[1])]
        boxes = []
        for index in np.flatnonzero(best_scores > 0.30):
            cell = int(index)
            for stride in (8, 16, 32):
                columns, rows = 320 // stride, 256 // stride
                if cell < columns * rows:
                    break
                cell -= columns * rows
            left, top, right, bottom = distances[:, index]
            if not np.isfinite(distances[:, index]).all():
                continue
            # The 320x240 camera frame is padded by 8 pixels at top and bottom.
            cx = (cell % columns + 0.5) * stride
            cy = (cell // columns + 0.5) * stride - (256 - CAM_H) / 2
            x1, y1 = max(0, cx - left * stride), max(0, cy - top * stride)
            x2, y2 = min(CAM_W, cx + right * stride), min(CAM_H, cy + bottom * stride)
            if x2 > x1 and y2 > y1:
                boxes.append(YoloDetection(labels[classes[index]], best_scores[index],
                                           x1, y1, x2 - x1, y2 - y1))
        kept = []
        for box in sorted(boxes, key=lambda item: -item.score):
            if not any(other.name == box.name and yolo_box_iou(other.rect(), box.rect()) > 0.45
                       for other in kept):
                kept.append(box)
        return kept


class TaskYoloDetector:
    def __init__(self, filename, expected_labels):
        path = resolve_task_model(filename)
        try:
            from maix import nn

            self.bucket_tensors = expected_labels == BUCKET_MODEL_LABELS
            self.model = (BucketTensorModel(nn, path) if self.bucket_tensors
                          else nn.YOLO11(model=path, dual_buff=False))
            aliases = {"圆柱": "cylinder", "cyl": "cylinder", "圆台": "cone",
                       "圆锥": "cone", "frustum": "cone", "drum": "waist_drum",
                       "waistdrum": "waist_drum", "腰鼓": "waist_drum",
                       "bin": "bucket", "排爆桶": "bucket", "桶": "bucket"}
            names = [str(label).strip().lower().replace(" ", "_").replace("-", "_")
                     for label in self.model.labels]
            self.labels = [aliases.get(name, name) for name in names]
        except Exception as exc:
            raise RuntimeError("%s model load failed: %s" % (path, exc)) from exc
        if not all(label in self.labels for label in expected_labels):
            raise RuntimeError("%s unexpected labels: %r" % (path, self.labels))
        self.failures = 0
        self.retry_at = 0
        log("YOLO loaded:", path, self.labels, "named tensors" if self.bucket_tensors else "YOLO11")

    def detect(self, img):
        if time.ticks_ms() < self.retry_at:
            return None
        try:
            if self.bucket_tensors:
                boxes = self.model.detect(img, self.labels)
            else:
                boxes = []
                for box in self.model.detect(img, conf_th=0.30, iou_th=0.45):
                    class_id = int(box.class_id)
                    if 0 <= class_id < len(self.labels):
                        boxes.append(YoloDetection(self.labels[class_id], box.score,
                                                   box.x, box.y, box.w, box.h))
        except Exception as exc:
            self.failures += 1
            if self.failures in (1, 5):
                log("YOLO inference failed (%d/5): %s" % (self.failures, exc))
            if self.failures >= 5:
                self.retry_at = time.ticks_ms() + 250
            return None
        self.failures = 0
        return boxes


def yolo_bucket_candidates(detections):
    shapes = [d for d in detections if d.name in BUCKET_MODEL_LABELS[:3]]
    boxes = []
    for det in detections:
        if det.name != "bucket" or det.score < 0.60:
            continue
        if min(det.w, det.h) < 24 or max(det.w, det.h) > 280:
            continue
        if not 0.55 <= det.w / det.h <= 1.85:
            continue
        if not (0 <= det.cx <= CAM_W - 1 and 0 <= det.cy <= BIN_SCENE_BOTTOM_Y - 1):
            continue
        rect = det.rect()
        if any(other.score > det.score and yolo_box_iou(rect, other.rect()) >= 0.50
               for other in shapes):
            continue
        boxes.append(det)
    return boxes


class SingleBallScan:
    """One ID per distinct color, assigned once during a sweep from the left end."""

    SWEEP_SLOW = 2
    SWEEP_FAST = 3

    def __init__(self):
        self.reset()

    def reset(self):
        self.order = []
        self.ball_seen = False
        self.armed = False
        self.pending = None
        self.pending_count = 0
        self.last_row_tick = None
        self.token = None
        self.committed_color = None
        self.return_seen = False
        self.request(None)

    def request(self, token):
        self.token = token
        self.count = 0
        self.last = None
        self.committed = False

    def observe(self, candidates, now, learn=True):
        """Return current unambiguous boxes and whether the chassis may keep scanning."""
        if (self.last_row_tick is None or now - self.last_row_tick >= 300
                or candidates is None):
            self.pending = None
            self.pending_count = 0
        self.last_row_tick = now
        if candidates is None or any(len(balls) > 1 for balls in candidates.values()):
            self.pending = None
            self.pending_count = 0
            return {}, False

        visible = {color: balls[0] for color, balls in candidates.items() if balls}
        ordered = sorted(visible, key=lambda color: visible[color][1] * SINGLE_BALL_INDEX_X_DIRECTION)
        if any(abs(visible[a][1] - visible[b][1]) < 12
               or abs(visible[a][2] - visible[b][2]) > ROW_MAX_DY
               for a, b in zip(ordered, ordered[1:])):
            self.pending = None
            self.pending_count = 0
            return {}, False
        known = [c for c in ordered if c in self.order]
        unknown = [c for c in ordered if c not in self.order]
        if known != [c for c in self.order if c in visible] or ordered != known + unknown:
            self.pending = None
            self.pending_count = 0
            return {}, False

        if not learn or not unknown:
            self.pending = None
            self.pending_count = 0
            return visible, True

        color = unknown[0]
        self.pending_count = self.pending_count + 1 if color == self.pending else 1
        self.pending = color
        if self.pending_count >= 3:
            self.order.append(color)
            self.pending = None
            self.pending_count = 0
            log("BALL ID", len(self.order), COLOR_NAME[color])
        return visible, False

    def update(self, candidates, target, now):
        if candidates and any(candidates.values()):
            self.ball_seen = True
        visible, seek = self.observe(candidates, now)
        ball = visible.get(target) if target in self.order else None
        if ball is None:
            self.count = 0
            self.last = None
            self.committed = False
            if ((seek or (visible and target not in visible))
                    and target in COLOR_NAME and target not in self.order):
                speed = self.SWEEP_SLOW if self.ball_seen else self.SWEEP_FAST
                return (12, 2, target, self.token, speed, 0, 0)
            return (7, 2, 0, self.token, 0, 0, 0)

        slot = self.order.index(target) + 1
        rx, ry = REF_BALL
        dx, dy = ball[1] - rx, ry - ball[2]
        self.last = (slot, target, dx, dy, ball[3])
        if abs(dx) <= SINGLE_BALL_X_TOL and abs(dy) <= SINGLE_BALL_Y_TOL:
            self.count = min(self.count + 1, SINGLE_BALL_STABLE_FRAMES)
        else:
            self.count = 0
            self.committed = False
        mode = 9 if self.committed else 8 if self.count >= SINGLE_BALL_STABLE_FRAMES else 7
        return (mode, slot, target, self.token, dx, dy, ball[3])

    def commit(self, token):
        if self.token != token or self.count < SINGLE_BALL_STABLE_FRAMES or self.last is None:
            return
        self.committed = True
        self.committed_color = self.last[1]

    def return_report(self, candidates, now, token):
        if self.committed_color not in self.order:
            return (13, 2, 0, token, 0, 0, 0)
        from_left = self.order[0] == self.committed_color
        if candidates is not None:
            # The held ball can still be visible to the camera.
            candidates = {c: values for c, values in candidates.items() if c != self.committed_color}
        visible, seek = self.observe(candidates, now, learn=from_left and len(self.order) < 2)
        middle = visible.get(self.order[1]) if len(self.order) >= 2 else None
        if middle is not None:
            self.return_seen = True
            rx, ry = REF_BALL
            return (13, 2, 1, token, middle[1] - rx, ry - middle[2], middle[3])
        status = 2 if seek and (not from_left or not self.return_seen) else 0
        return (13, 2, status, token, 0, 0, 0)


class FrameUnavailable(RuntimeError):
    """A camera call returned/raised instead of providing a fresh frame."""


def runtime_note(message):
    """Bounded offline evidence; never used for per-frame logging."""
    try:
        if os.path.exists(RUNTIME_LOG) and os.stat(RUNTIME_LOG).st_size > 65536:
            os.replace(RUNTIME_LOG, RUNTIME_LOG + ".previous")
        with open(RUNTIME_LOG, "a", encoding="utf-8") as f:
            f.write(str(message) + "\n")
            f.flush()
            os.fsync(f.fileno())
    except OSError as e:
        log("runtime log unavailable:", e)


def runtime_identity():
    values = []
    for name, path in (("boot_id", "/proc/sys/kernel/random/boot_id"),
                       ("uptime", "/proc/uptime")):
        try:
            with open(path) as f:
                values.append(name + "=" + f.read(100).strip())
        except OSError:
            pass
    return " ".join(values)


class RuntimeProbe:
    """Capture one stack on a stalled loop, without terminating or resetting it."""
    def __init__(self):
        self.file = None
        self.handler = None
        self.last_arm = None
        self.owns_handler = False
        try:
            import faulthandler
            path = RUNTIME_LOG + ".stack"
            if os.path.exists(path) and os.stat(path).st_size > 65536:
                os.replace(path, path + ".previous")
            self.file = open(path, "a", encoding="utf-8")
            self.file.write("START " + BUILD + " " + runtime_identity() + "\n")
            self.file.flush()
            os.fsync(self.file.fileno())
            self.handler = faulthandler
            # Keep an existing host application's signal handlers intact.
            if not faulthandler.is_enabled():
                faulthandler.enable(file=self.file, all_threads=True)
                self.owns_handler = True
            self.heartbeat()
        except Exception as e:
            self.close()
            log("stack diagnostics unavailable:", e)

    def heartbeat(self):
        now = time.ticks_ms()
        if self.handler is not None and (self.last_arm is None or now - self.last_arm >= 1000):
            self.handler.dump_traceback_later(HANG_DUMP_SECONDS, repeat=False,
                                              file=self.file, exit=False)
            self.last_arm = now

    def close(self):
        if self.handler is not None:
            self.handler.cancel_dump_traceback_later()
            if self.owns_handler:
                self.handler.disable()
            self.handler = None
        if self.file is not None:
            self.file.close()
            self.file = None




class BucketReference:
    """Calibration for the 11135 detection-box center at the rear release pose."""

    def __init__(self, path):
        self.path = path
        self.reference = None
        self.samples = []
        self.saved = False
        if not path:
            return
        try:
            with open(path, encoding="utf-8") as stream:
                record = json.load(stream)
            if (isinstance(record, dict) and record.get("schema") == BIN_REFERENCE_SCHEMA
                    and record.get("camera_size") == [CAM_W, CAM_H]
                    and self.valid(record.get("point"))):
                self.reference = record["point"]
            else:
                log("Bucket calibration is incompatible:", path)
        except FileNotFoundError:
            pass
        except (OSError, ValueError) as exc:
            log("Bucket calibration unreadable:", exc)

    @staticmethod
    def valid(point):
        return (isinstance(point, dict)
                and all(type(point.get(key)) is int for key in ("cx", "cy", "size"))
                and 0 <= point["cx"] < CAM_W and 0 <= point["cy"] < BIN_SCENE_BOTTOM_Y
                and 24 <= point["size"] <= 280)

    def choose(self, boxes):
        if self.reference is not None:
            size = self.reference["size"]
            boxes = [box for box in boxes if 0.60 <= max(box.w, box.h) / size <= 1.60]
        return boxes[0] if len(boxes) == 1 else None

    @staticmethod
    def point(box):
        return dict(cx=int(round(box.cx)), cy=int(round(box.cy)), size=int(round(max(box.w, box.h))))

    def teach(self, box):
        if self.saved:
            return
        if box is None:
            self.samples.clear()
            return
        point = self.point(box)
        if not self.valid(point):
            self.samples.clear()
            return
        if self.samples:
            first = self.samples[0]
            if (abs(point["cx"] - first["cx"]) > 3 or abs(point["cy"] - first["cy"]) > 3
                    or abs(point["size"] - first["size"]) > max(4, 0.08 * first["size"])):
                self.samples.clear()
        self.samples.append(point)
        if len(self.samples) < BIN_CALIBRATION_FRAMES:
            return
        reference = {key: sorted(p[key] for p in self.samples)[len(self.samples) // 2]
                     for key in ("cx", "cy", "size")}
        temporary = self.path + ".tmp"
        with open(temporary, "w", encoding="utf-8") as stream:
            json.dump(dict(schema=BIN_REFERENCE_SCHEMA, camera_size=[CAM_W, CAM_H],
                           point=reference), stream)
        os.replace(temporary, self.path)
        self.reference, self.saved = reference, True
        log("BUCKET YOLO CAL SAVED:", self.path, reference)


class Vision:
    def __init__(self, purpose="task"):
        self.purpose = purpose
        self.serial = init_uart() if purpose == "task" else None
        self.parser = CmdParser()
        self.cam = camera.Camera(CAM_W, CAM_H, fps=CAM_FPS, buff_num=3)
        self.qr_cam = self.qr_detector = None
        self.qr_cv_detector = None
        self.qr_cv_available = True
        self.qr_frames = 0
        self.qr_digits = self.qr_candidate = self.qr_last_tx = None
        self.qr_count = 0
        self.qr_acked = False
        try:
            self.cam.hmirror(int(CAM_HMIRROR))
            self.cam.vflip(int(CAM_VFLIP))
        except Exception as exc:
            log("Camera orientation:", exc)
        if purpose == "task":
            try:
                self.qr_cam = self.cam.add_channel(*QR_CAM_SIZE, fps=CAM_FPS, buff_num=3)
                if self.qr_cam is not None:
                    log("QR CAMERA %dx%d" % QR_CAM_SIZE)
            except Exception as exc:
                log("QR main camera fallback:", exc)
            if hasattr(image, "QRCodeDetector"):
                try:
                    self.qr_detector = image.QRCodeDetector()
                except Exception as exc:
                    log("QR software fallback:", exc)
        self.disp = display.Display() if PREVIEW_ENABLED or purpose != "task" else None
        if self.disp is not None and hasattr(display, "set_trans_image_quality"):
            try:
                display.set_trans_image_quality(PREVIEW_JPEG_QUALITY)
            except Exception as exc:
                log("Preview quality:", exc)

        self.single_ball = SingleBallScan()
        self.ball_engine = self.bin_engine = None
        self.target_color = None
        self.hostage_session = self.hostage_engine = None
        self.target_center = None
        self.target_hits = self.target_warmup = 0
        self.ball_model_error = self.bin_model_error = None
        self.ball_sample_tick = None
        self.return_token = self.bin_token = None
        self.return_request_tick = self.bin_request_tick = None
        self.bucket_mode = purpose != "task"
        self.bucket_reference = BucketReference(BIN_REFERENCE_PATH)
        self.bin_detection = None
        self.bucket_status = ""
        self.bin_centered = self.bin_tx_count = 0
        self.bin_sample_tick = None
        self.lock_wait = 0
        self.ball_base_exposure = None
        self.request_lock()
        self.preview_due = False
        self.stage = "WAIT"
        self.frames_inferred = self.frames_sent = self.frames_shown = 0
        self.infer_ms = self.display_ms = 0

    def close(self):
        for name in ("hostage_engine", "qr_cam", "cam", "serial", "disp"):
            resource = getattr(self, name, None)
            if resource is not None:
                try:
                    resource.close()
                except Exception as exc:
                    log("Close", name, exc)

    def request_lock(self):
        if LOCK_EXPOSURE:
            self.lock_wait = 1 if CAM_EXPOSURE is not None and CAM_GAIN is not None else LOCK_WARMUP_FRAMES

    def read_camera(self, channel, name, timeout_ms):
        try:
            frame = channel.read(block=True, block_ms=timeout_ms)
        except Exception as exc:
            raise FrameUnavailable("%s: %s" % (name, exc)) from exc
        if frame is None:
            raise FrameUnavailable("%s: camera read timed out" % name)
        return frame

    def read_frame(self):
        if self.qr_cam is not None:
            self.read_camera(self.qr_cam, "QR drain", CAM_READ_TIMEOUT_MS)
        return self.read_camera(self.cam, "main", CAM_READ_TIMEOUT_MS)

    def decode_qr(self, frame):
        self.qr_frames += 1
        if self.qr_detector is not None:
            try:
                payloads = {q.payload().strip() for q in self.qr_detector.detect(frame)}
                valid = {p for p in payloads if QR_PATTERN.fullmatch(p)}
                if valid:
                    return valid
            except Exception as exc:
                self.qr_detector = None
                log("QR software fallback:", exc)
        try:
            payloads = {q.payload().strip() for q in frame.find_qrcodes()}
            valid = {p for p in payloads if QR_PATTERN.fullmatch(p)}
            if valid:
                return valid
        except Exception:
            pass
        if self.qr_cv_available and self.qr_frames % QR_CV_FALLBACK_EVERY == 0:
            if self.qr_cv_detector is None:
                try:
                    import cv2
                    self.qr_cv_detector = cv2.QRCodeDetector()
                    log("QR OpenCV fallback ready")
                except Exception as exc:
                    self.qr_cv_available = False
                    log("QR OpenCV fallback unavailable:", exc)
            if self.qr_cv_detector is not None:
                try:
                    pixels = image.image2cv(frame, ensure_bgr=True, copy=False)
                    payload, _, _ = self.qr_cv_detector.detectAndDecode(pixels)
                    payload = payload.strip()
                    if QR_PATTERN.fullmatch(payload):
                        return {payload}
                except Exception:
                    pass
        return set()

    def step_qr(self):
        self.stage = "QR ACK" if self.qr_digits else "QR SCAN"
        now = time.ticks_ms()
        if self.qr_digits and (self.qr_last_tx is None or now - self.qr_last_tx >= QR_TX_INTERVAL_MS):
            self.send((1, *self.qr_digits, 0, 0, 0))
            if self.qr_last_tx is None:
                log("QR TX WAIT OK", self.qr_digits)
            self.qr_last_tx = time.ticks_ms()
        if self.qr_cam is not None:
            frame = self.read_camera(self.qr_cam, "QR high-res", QR_READ_TIMEOUT_MS)
            self.read_camera(self.cam, "QR main drain", QR_READ_TIMEOUT_MS)
        else:
            frame = self.read_camera(self.cam, "QR main", QR_READ_TIMEOUT_MS)
        if self.qr_digits is None:
            valid = self.decode_qr(frame)
            if len(valid) == 1:
                candidate = next(iter(valid))
                self.qr_count = self.qr_count + 1 if candidate == self.qr_candidate else 1
                self.qr_candidate = candidate
                if self.qr_count >= QR_CONFIRM_FRAMES:
                    self.qr_digits = tuple(map(int, candidate))
                    log("QR CONFIRMED", candidate)
            elif valid:
                self.qr_candidate, self.qr_count = None, 0
        return frame

    def draw_qr_preview(self, frame):
        if self.qr_digits is None:
            frame.draw_string(4, 4, "QR SCANNING", image.COLOR_WHITE)
            return
        width, height = frame.width(), frame.height()
        band_top = height // 2
        margin = max(4, height // 40)
        digit_y = band_top + max(17, height // 12)
        digit_h = height - digit_y - margin
        digit_w = min(digit_h * 2 // 3, (width - 4 * margin) // 3)
        stroke = max(3, digit_w // 6)
        middle = (digit_h - stroke) // 2
        segments = (
            (stroke, 0, digit_w - 2 * stroke, stroke),
            (0, stroke, stroke, middle - stroke),
            (digit_w - stroke, stroke, stroke, middle - stroke),
            (stroke, middle, digit_w - 2 * stroke, stroke),
            (digit_w - stroke, middle + stroke, stroke, middle - stroke),
            (0, middle + stroke, stroke, middle - stroke),
            (stroke, digit_h - stroke, digit_w - 2 * stroke, stroke),
        )
        frame.draw_rect(0, band_top, width, height - band_top, image.COLOR_BLACK, -1)
        status = "QR ACK OK" if self.qr_acked else "QR WAIT OK"
        frame.draw_string(margin, band_top + 2, status, image.COLOR_WHITE)
        left = (width - 3 * digit_w - 2 * margin) // 2
        for index, digit in enumerate(self.qr_digits):
            digit_x = left + index * (digit_w + margin)
            for segment in QR_DIGIT_SEGMENTS[digit]:
                x, y, w, h = segments[segment]
                frame.draw_rect(digit_x + x, digit_y + y, w, h, image.COLOR_RED, -1)

    def step_lock(self):
        frame = self.read_frame()
        self.lock_wait -= 1
        if self.lock_wait == 0:
            try:
                metered = self.cam.exposure() if CAM_EXPOSURE is None else CAM_EXPOSURE
                gain = self.cam.gain() if CAM_GAIN is None else CAM_GAIN
                exposure = metered
                if not self.bucket_mode and CAM_EXPOSURE is None:
                    exposure = max(1, int(round(metered * BALL_EXPOSURE_SCALE)))
                self.cam.exposure(int(exposure))
                self.cam.gain(int(gain))
                self.cam.awb_mode(camera.AwbMode.Manual)
                if exposure != metered:
                    self.ball_base_exposure = metered
                log("BUCKET EXPOSURE" if self.bucket_mode else "BALL EXPOSURE",
                    "metered", metered, "us; locked", exposure, "us; gain", gain)
            except Exception as exc:
                log("Exposure lock failed:", exc)
            self.read_frame()
            self.read_frame()
        if self.preview_due:
            frame.draw_string(4, 4, "CAMERA EXPOSURE %d" % self.lock_wait, image.COLOR_WHITE)
        return frame

    def poll_uart(self):
        if self.serial is None:
            return
        for command, token in self.parser.feed(self.serial.read(UART_RX_MAX_BYTES, 0)):
            now = time.ticks_ms()
            if not self.qr_acked:
                if command is None and self.qr_digits is not None and self.qr_last_tx is not None:
                    self.qr_acked = True
                    self.request_lock()
                    log("QR ACK OK", self.qr_digits,
                        "keep high-res channel" if self.qr_cam is not None else "main channel")
                continue
            if command == 9 and token in (1, 2, 3) and self.purpose == "task":
                self.start_hostages(token)
            elif self.hostage_session is not None:
                if command is None:
                    self.hostage_session.handle("ACK")
                elif command == 0:
                    self.hostage_session = None
                    if self.hostage_engine is not None:
                        self.hostage_engine.close()
                        self.hostage_engine = None
                    log("TASK3 STOP")
            elif command == 3 and token in COLOR_NAME:
                if self.target_color == token:
                    continue
                self.target_color = token
                self.target_center = None
                self.target_hits = 0
                self.target_warmup = LOCK_WARMUP_FRAMES
                self.single_ball.request(None)
                self.return_token = self.bin_token = self.ball_sample_tick = None
                self.bucket_mode = False
                self.bin_engine = None
                self.ball_model_error = None
                self.cam.exp_mode(camera.AeMode.Auto)
                self.cam.awb_mode(camera.AwbMode.Auto)
                log("TASK2 TARGET", COLOR_NAME[token], "REF", TARGET_REFERENCE)
            elif command == 0 and self.target_color is not None:
                self.target_color = self.target_center = None
                self.target_hits = self.target_warmup = 0
                log("TASK2 STOP")
            elif command == 0x76:
                was_bucket = self.bucket_mode
                self.single_ball.reset()
                self.single_ball.armed = True
                self.bucket_mode = False
                self.return_token = self.bin_token = self.ball_sample_tick = None
                self.ball_model_error = self.bin_model_error = self.bin_engine = None
                self.bin_detection = self.bin_sample_tick = None
                self.bin_centered = 0
                if was_bucket and LOCK_EXPOSURE:
                    try:
                        self.cam.exp_mode(camera.AeMode.Auto)
                        self.cam.awb_mode(camera.AwbMode.Auto)
                    except Exception as exc:
                        log("Auto exposure restore failed:", exc)
                    self.ball_base_exposure = None
                    self.request_lock()
                self.send((7, 2, 0, token, 0, 0, 0))
            elif command == 0x78 and self.single_ball.armed:
                self.bucket_mode = False
                self.return_token = self.bin_token = None
                if self.single_ball.token != token:
                    self.single_ball.request(token)
                    self.ball_sample_tick = None
            elif command == 0x88:
                if (not self.bucket_mode and self.return_token is None and self.ball_sample_tick is not None
                        and now - self.ball_sample_tick < FRAME_MAX_AGE_MS):
                    self.single_ball.commit(token)
            elif command == 0x74:
                self.bucket_mode = False
                self.bin_token = None
                self.return_token, self.return_request_tick = token, now
            elif command == 0x75:
                if self.bin_token != token:
                    self.bin_centered = 0
                    self.bin_sample_tick = None
                self.bucket_mode = True
                self.return_token = None
                self.ball_engine = None
                self.bin_token, self.bin_request_tick = token, now
            elif command == 0x70:
                self.single_ball.request(None)
                self.return_token = self.bin_token = self.ball_sample_tick = None
                self.bin_centered = 0

    def send(self, report):
        packet = pack_frame(*report)
        if self.serial.write(packet) != len(packet):
            raise RuntimeError("Short UART0 report")
        self.frames_sent += 1

    def ball_candidates(self, frame):
        if self.ball_model_error is not None:
            return None
        if self.ball_engine is None:
            try:
                self.ball_engine = TaskYoloDetector("model_11175.mud", BALL_MODEL_LABELS)
            except RuntimeError as exc:
                self.ball_model_error = str(exc)
                log("BALL YOLO unavailable:", exc)
                return None
        return yolo_ball_candidates(self.ball_engine.detect(frame))

    def bucket_candidates(self, frame):
        if self.bin_model_error is not None:
            return None
        if self.bin_engine is None:
            try:
                self.bin_engine = TaskYoloDetector(BIN_MODEL, BUCKET_MODEL_LABELS)
            except RuntimeError as exc:
                self.bin_model_error = str(exc)
                log("BIN YOLO unavailable:", exc)
                return None
        detections = self.bin_engine.detect(frame)
        return None if detections is None else yolo_bucket_candidates(detections)

    def start_hostages(self, shape):
        from task3_vision.aim import load_point
        from task3_vision.config import defaults
        from task3_vision.detector import Detector
        from task3_vision.protocol import RecognitionSession

        self.target_color = None
        self.single_ball.reset()
        self.return_token = self.bin_token = None
        self.bucket_mode = False
        self.lock_wait = 0
        self.ball_engine = self.bin_engine = None
        if self.hostage_engine is not None:
            self.hostage_engine.close()
        self.hostage_engine = self.hostage_session = None
        try:
            from maix import nn

            # The V2 aim file is shared with its calibration program.
            x, y = load_point()
            reference = (x, max(0, y - 49))
            self.cam.exp_mode(camera.AeMode.Auto)
            self.cam.awb_mode(camera.AwbMode.Auto)
            self.hostage_engine = Detector(nn)
            self.hostage_session = RecognitionSession(defaults(), reference=reference,
                                                      staged_slots=True, require_ok=True)
            self.hostage_session.handle(9, shape)
            log("TASK3 SHAPE", shape, "REF", reference)
        except Exception as exc:
            log("TASK3 unavailable:", exc)

    def send_hostages(self, packet):
        if packet is not None and self.serial is not None:
            if self.serial.write(packet) == len(packet):
                self.frames_sent += 1
            else:
                log("TASK3 UART short write")

    def step_hostages(self):
        session = self.hostage_session
        frame = self.read_frame()
        if not session.active:
            return frame
        started = time.ticks_ms()
        healthy = False
        detections = []
        try:
            detections = self.hostage_engine.detect(frame)
            healthy = time.ticks_ms() - started <= TASK3_FRAME_MAX_AGE_MS
            self.frames_inferred += 1
        except Exception as exc:
            log("TASK3 inference failed:", exc)
        self.infer_ms = time.ticks_ms() - started
        self.send_hostages(session.observe(detections, time.ticks_ms(), healthy=healthy))
        self.stage = "TASK3 " + session.reason
        if self.preview_due:
            x, y = session.reference
            frame.draw_cross(x, y, image.COLOR_WHITE, 8, 1)
            if session.target is not None:
                cx, cy = session.target["center"]
                frame.draw_cross(round(cx), round(cy), image.COLOR_GREEN, 4, 1)
            frame.draw_string(4, 4, self.stage, image.COLOR_WHITE)
        return frame

    def invalidate_observation(self):
        if self.hostage_session is not None:
            self.send_hostages(self.hostage_session.observe([], time.ticks_ms(), healthy=False))
        self.target_hits = 0
        self.target_center = None
        self.single_ball.count = 0
        self.single_ball.last = None
        self.single_ball.committed = False
        self.ball_sample_tick = None
        self.bin_detection = self.bin_sample_tick = None
        self.bin_centered = 0
        self.bucket_reference.samples.clear()

    def step_target(self):
        self.stage = "TASK2 AIM"
        frame = self.read_frame()
        report = (3, self.target_color, 0, 0, 0, 0, 0)
        selected = None
        if self.target_warmup:
            self.target_warmup -= 1
        else:
            if self.ball_engine is None and self.ball_model_error is None:
                try:
                    self.ball_engine = TaskYoloDetector("model_11175.mud", BALL_MODEL_LABELS)
                except RuntimeError as exc:
                    self.ball_model_error = str(exc)
                    log("TASK2 YOLO unavailable:", exc)
            detections = self.ball_engine.detect(frame) if self.ball_engine else None
            if detections is None:
                self.target_hits = 0
                self.target_center = None
                return frame  # No valid observation, including no search permission.
            name = "target_" + COLOR_NAME[self.target_color].lower()
            candidates = [box for box in detections
                          if box.name == name and box.score >= .50 and box.w > 0 and box.h > 0]
            if candidates:
                if self.target_center is None:
                    selected = max(candidates, key=lambda box: (round(100 * box.score), box.w * box.h))
                else:
                    x, y = self.target_center
                    selected = min(candidates, key=lambda box: math.hypot(box.cx - x, box.cy - y))
                    if math.hypot(selected.cx - x, selected.cy - y) > TARGET_MAX_CENTER_STEP:
                        self.target_hits = 0
                self.target_center = selected.cx, selected.cy
                self.target_hits = min(TARGET_CONFIRM_FRAMES, self.target_hits + 1)
                if self.target_hits == TARGET_CONFIRM_FRAMES:
                    dx = round(selected.cx - TARGET_REFERENCE[0])
                    dy = round(selected.cy - TARGET_REFERENCE[1])
                    report = (3, self.target_color, 1, round(100 * selected.score), dx, dy,
                              int(max(selected.w, selected.h)))
            else:
                self.target_hits = 0
                self.target_center = None
        self.send(report)
        if self.preview_due:
            frame.draw_cross(*TARGET_REFERENCE, image.COLOR_WHITE, 8, 1)
            if selected is not None:
                frame.draw_cross(round(selected.cx), round(selected.cy), image.COLOR_GREEN, 4, 1)
            frame.draw_string(4, 4, "TASK2 X%+d Y%+d" % (report[4], report[5]) if report[2]
                              else "TASK2 WAIT TARGET", image.COLOR_WHITE)
        return frame

    def step_ball(self):
        if self.purpose == "task" and not self.qr_acked:
            return self.step_qr()
        if self.hostage_session is not None:
            return self.step_hostages()
        if self.target_color is not None:
            return self.step_target()
        if self.lock_wait:
            return self.step_lock()
        if self.bucket_mode:
            if self.ball_base_exposure is not None:
                self.cam.exposure(self.ball_base_exposure)
                self.read_frame()
                self.read_frame()
                self.ball_base_exposure = None
            self.stage = "BUCKET"
            return self.step_bucket()

        token = self.return_token if self.return_token is not None else self.single_ball.token
        returning = self.return_token is not None
        frame = self.read_frame()
        if token is None:
            self.stage = "WAIT SWEEP"
            if self.preview_due:
                frame.draw_string(4, 4, "WAIT FOR STM32", image.COLOR_WHITE)
            return frame
        self.stage = "RETURN 2" if returning else "BALL"
        captured = time.ticks_ms()
        candidates = self.ball_candidates(frame)
        self.infer_ms = time.ticks_ms() - captured
        self.frames_inferred += int(candidates is not None)
        self.poll_uart()
        if (self.bucket_mode or self.lock_wait
                or (returning and self.return_token != token)
                or (not returning and (self.return_token is not None or self.single_ball.token != token))):
            return frame
        now = time.ticks_ms()
        if now - captured >= FRAME_MAX_AGE_MS:
            candidates = None
        if candidates is None:
            # An inference error or stale frame cannot authorize search or
            # stand in for a fresh empty scene. The MCU's RX timer stops motion.
            self.invalidate_observation()
            self.single_ball.observe(None, captured)
            return frame
        if returning:
            if now - self.return_request_tick >= REQUEST_TIMEOUT_MS:
                self.return_token = None
                return frame
            report = self.single_ball.return_report(candidates, captured, token)
        else:
            if self.ball_sample_tick is None or captured - self.ball_sample_tick >= FRAME_MAX_AGE_MS:
                self.single_ball.count = 0
                self.single_ball.committed = False
            self.ball_sample_tick = captured if candidates is not None else None
            report = self.single_ball.update(candidates, self.qr_digits[0], captured)
        self.send(report)
        if self.preview_due:
            self.draw_balls(frame, candidates, report)
        return frame

    def step_bucket(self):
        token = self.bin_token
        frame = self.read_frame()
        captured = time.ticks_ms()
        boxes = self.bucket_candidates(frame)
        self.infer_ms = time.ticks_ms() - captured
        self.frames_inferred += int(boxes is not None)
        self.poll_uart()
        now = time.ticks_ms()
        if now - captured >= FRAME_MAX_AGE_MS:
            boxes = None
        reference = self.bucket_reference
        # During calibration the operator sets a new pose, so old scale gates do not apply.
        if self.purpose == "calibration":
            match = boxes[0] if boxes is not None and len(boxes) == 1 else None
            reference.teach(match)
        else:
            match = reference.choose(boxes or [])
        self.bin_detection = match
        dx = dy = None
        status = "YOLO ERROR" if boxes is None else "NO BUCKET"
        if boxes:
            status = "AMBIGUOUS / SIZE GATE" if match is None else "BUCKET DETECTED"
        point = reference.point(match) if match is not None else None
        if point is not None and reference.reference is not None:
            dx = point["cx"] - reference.reference["cx"]
            dy = reference.reference["cy"] - point["cy"]
        elif point is not None:
            status = "CALIBRATE BUCKET"
        if (self.purpose == "task" and self.bucket_mode and token is not None and token == self.bin_token
                and now - self.bin_request_tick < REQUEST_TIMEOUT_MS):
            # Require consecutive centered boxes before allowing the STM32 to open.
            if self.bin_sample_tick is None or now - self.bin_sample_tick >= FRAME_MAX_AGE_MS:
                self.bin_centered = 0
            self.bin_sample_tick = captured
            report = (18, 0, 0, token, 0, 0, 0)
            centered = dx is not None and abs(dx) <= BIN_TOLERANCE_PX and abs(dy) <= BIN_TOLERANCE_PX
            self.bin_centered = min(self.bin_centered + 1, BIN_CENTERED_FRAMES) if centered else 0
            if dx is not None and (not centered or self.bin_centered >= BIN_CENTERED_FRAMES):
                ratio = round(1000 * point["size"] / reference.reference["size"])
                report = (18, 1, round(100 * match.score), token, dx, dy, ratio)
            self.send(report)
            self.bin_tx_count += 1
        self.bucket_status = status if dx is None else "dx=%+d dy=%+d" % (dx, dy)
        if self.preview_due:
            for box in boxes or []:
                frame.draw_rect(*(int(round(v)) for v in box.rect()), image.COLOR_WHITE, 1)
            if point is not None:
                frame.draw_cross(point["cx"], point["cy"], image.COLOR_YELLOW, 8, 2)
            if self.purpose == "calibration":
                status = ("CAL SAVED" if reference.saved
                          else "HOLD STILL %d/%d" % (len(reference.samples), BIN_CALIBRATION_FRAMES))
            elif dx is not None:
                status = "X%+d Y%+d" % (dx, dy)
            frame.draw_string(4, 4, "YOLO BUCKET / " + status, image.COLOR_WHITE)
        return frame

    def draw_balls(self, frame, candidates, report):
        order = self.single_ball.order
        for color, balls in (candidates or {}).items():
            slot = order.index(color) + 1 if color in order and len(balls) == 1 else "?"
            for ball in balls:
                x, y, w, h = ball[5]
                frame.draw_rect(x, y, w, h, image.COLOR_YELLOW, 1)
                frame.draw_string(x, max(18, y - 14), "%s %s" % (slot, COLOR_NAME[color]), image.COLOR_YELLOW)
        if report[0] == 12:
            status = "SWEEP 50 RPM" if report[4] == self.single_ball.SWEEP_FAST else "SWEEP 30 RPM"
        else:
            status = "X%+d Y%+d" % (report[4], report[5]) if report[2] else "WAIT TARGET"
        frame.draw_string(4, 4, self.stage + " / " + status, image.COLOR_WHITE)

    def draw_reference(self, frame):
        if self.bucket_mode:
            point = self.bucket_reference.reference
            if point is None:
                return
            x, y = point["cx"], point["cy"]
            label = "BUCKET REF"
        else:
            x, y = REF_BALL
            label = "GRAB REF"
        frame.draw_cross(x, y, image.COLOR_BLACK, 12, 4)
        frame.draw_cross(x, y, image.COLOR_GREEN, 12, 2)
        caption_bottom = CAM_H // 2 if self.purpose == "task" and self.qr_digits else CAM_H
        frame.draw_rect(0, caption_bottom - 21, CAM_W, 21, image.COLOR_BLACK, -1)
        frame.draw_string(4, caption_bottom - 18, "%s X=%d Y=%d" % (label, x, y), image.COLOR_GREEN)

    def run(self):
        last_stats = time.ticks_ms()
        preview_at = 0
        read_failures = 0
        while not app.need_exit():
            now = time.ticks_ms()
            probe = getattr(self, "runtime_probe", None)
            if probe is not None:
                probe.heartbeat()
            self.preview_due = self.disp is not None and now >= preview_at
            self.poll_uart()
            try:
                frame = self.step_ball()
            except FrameUnavailable as exc:
                read_failures += 1
                self.invalidate_observation()
                self.qr_candidate, self.qr_count = None, 0
                if read_failures == 1 or read_failures % 10 == 0:
                    log("CAMERA RETRY:", exc)
                time.sleep_ms(20)
                continue
            read_failures = 0
            if self.preview_due:
                before = time.ticks_ms()
                try:
                    if self.hostage_session is None and self.target_color is None and (self.purpose != "task" or self.qr_acked):
                        self.draw_reference(frame)
                    if self.purpose == "task":
                        self.draw_qr_preview(frame)
                    self.disp.show(frame)
                    self.frames_shown += 1
                    preview_at = before + DISPLAY_INTERVAL_MS
                except Exception as exc:
                    log("PREVIEW RETRY:", exc)
                    preview_at = before + 1000
                self.display_ms = time.ticks_ms() - before
            del frame
            now = time.ticks_ms()
            if now - last_stats >= 2000:
                scale = 1000 / (now - last_stats)
                log("%s YOLO=%.1ffps infer=%dms UART=%.1fHz preview=%.1ffps show=%dms %s" %
                    (self.stage, self.frames_inferred * scale, self.infer_ms, self.frames_sent * scale,
                     self.frames_shown * scale, self.display_ms,
                     self.bucket_status if self.bucket_mode else "order=%s" % self.single_ball.order))
                last_stats = now
                self.frames_inferred = self.frames_sent = self.frames_shown = 0


def run_vision(purpose="task"):
    log("VISION", BUILD, purpose, "ball 11175 / bucket 11135")
    probe = RuntimeProbe() if purpose == "task" else None
    vision = Vision.__new__(Vision)
    try:
        vision.__init__(purpose)
        vision.runtime_probe = probe
        vision.run()
    finally:
        vision.close()
        if probe is not None:
            probe.close()


if __name__ == "__main__":
    run_vision()

