import math
import struct
from detector import COLOR_NAME, MODE_TARGET
REF_TARGET=(160,120)
DY_UP_POSITIVE=False
CONFIRM_FRAMES=3
MAX_CENTER_STEP=25
def pack_frame(mode, a=0, b=0, c=0, dx=0, dy=0, size=0):
    """既有14字节协议；有符号小端像素误差，不发送ASCII坐标。"""
    dx = max(-32768, min(32767, int(dx)))
    dy = max(-32768, min(32767, int(dy)))
    size = max(0, min(65535, int(size)))
    body = struct.pack("<BBBBhhH", mode & 255, a & 255, b & 255, c & 255,
                       dx, dy, size)
    return b"\xa3\xb3" + body + bytes((sum(body) & 255, 0xC3))


class CmdParser:
    """支持分包/粘包的 ok/OK 与 A5 CMD PARAM 5A；帧内字节不作ACK。"""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        events = []
        if data:
            self.buf.extend(data)
        while self.buf:
            first = self.buf[0]
            if first == 0xA5:
                if len(self.buf) < 4:
                    break
                if self.buf[3] == 0x5A:
                    events.append((self.buf[1], self.buf[2]))
                    del self.buf[:4]
                    continue
            elif first in (ord("o"), ord("O")):
                if len(self.buf) < 2:
                    break
                if self.buf[1] in (ord("k"), ord("K")):
                    events.append(("ACK", 0))
                    del self.buf[:2]
                    continue
            del self.buf[0]
        # 每次串口读取最多256字节；解析后最多保留未完成的3字节前缀。
        return events


class TargetSession:
    """WAIT_OK -> TRACK；控制器停止后需再次ok，不因对准而自动结束。"""

    def __init__(self, color=3, allow_override=True):
        if color not in COLOR_NAME:
            raise ValueError("TARGET_COLOR must be 1, 2 or 3")
        self.color = color
        self.allow_override = allow_override
        self.state = "WAIT_OK"
        self.reset_observation()

    def reset_observation(self):
        self.hits = 0
        self.last_center = None

    def handle(self, cmd, param=0):
        if cmd == 0:             # A5 00 00 5A：停止回传，等待新ok
            self.state = "WAIT_OK"
            self.reset_observation()
        elif cmd == MODE_TARGET and param in COLOR_NAME:
            if self.allow_override and param != self.color:
                self.color = param
                self.state = "WAIT_OK"
                self.reset_observation()
            # 同色重复命令不打断运行；CMD=3本身不能绕过ok。
        elif cmd == "ACK" and self.state == "WAIT_OK":
            self.state = "TRACK"
            self.reset_observation()
        # QR、旧找球字符8、无效颜色与重复ACK均忽略。

    def observe(self, detection):
        if self.state != "TRACK":
            return None
        if detection is None or detection["color"] != self.color:
            self.reset_observation()
            return pack_frame(MODE_TARGET, self.color, 0)
        center = detection["center"]
        if self.last_center is not None:
            distance = math.hypot(center[0] - self.last_center[0], center[1] - self.last_center[1])
            if distance > MAX_CENTER_STEP:
                self.hits = 0
        self.last_center = center
        self.hits = min(CONFIRM_FRAMES, self.hits + 1)
        if self.hits < CONFIRM_FRAMES:
            return pack_frame(MODE_TARGET, self.color, 0)
        dx = int(round(center[0] - REF_TARGET[0]))
        dy = int(round(center[1] - REF_TARGET[1]))
        if DY_UP_POSITIVE:
            dy = -dy
        return pack_frame(MODE_TARGET, self.color, 1, detection["confidence"],
                          dx, dy, detection["size"])


