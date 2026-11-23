"""Existing 14-byte frame; task-three DX/DY use the actual object center."""
import struct
import math
from .config import FIXED_QR, SHAPES
from .logic import select_target, valid_detections, scene_order, overlap
from .aim import validate_point
from .slot_views import SlotViews, ForwardSlots

FORWARD_MODE = 9


def pack_frame(mode, a=0, b=0, c=0, dx=0, dy=0, size=0):
    body = struct.pack("<BBBBhhH", mode, a, b, c,
                       max(-32768, min(32767, int(round(dx)))),
                       max(-32768, min(32767, int(round(dy)))),
                       max(0, min(65535, int(size))))
    return b"\xa3\xb3" + body + bytes((sum(body) & 255, 0xC3))


def qr_frame():
    return pack_frame(1, *FIXED_QR)


class CmdParser:
    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        if data:
            self.buf.extend(data)
        events = []
        while self.buf:
            if self.buf[0] == 0xA5:
                if len(self.buf) < 4:
                    break
                if self.buf[3] == 0x5A:
                    events.append((self.buf[1], self.buf[2]))
                    del self.buf[:4]
                    continue
            elif self.buf[0] in (ord("o"), ord("O")):
                if len(self.buf) < 2:
                    break
                if self.buf[1] in (ord("k"), ord("K")):
                    events.append(("ACK", 0))
                    del self.buf[:2]
                    continue
            del self.buf[0]
        return events


class RecognitionSession:
    def __init__(self, config, use_calibration=False, reference=(160, 120), staged_slots=False, require_ok=False):
        self.config = config
        self.reference = validate_point(reference)
        self.use_calibration = use_calibration
        self.slots = SlotViews() if staged_slots else None
        self.shape = FIXED_QR[2]
        self.active = False
        self.center_first = False
        self.center_workflow = False
        self.forward_scan = False
        self.require_ok = require_ok
        self.reason = "WAIT ASCII OK FROM CAR" if require_ok else "WAIT CMD4 / ok"
        self.reset()

    def reset(self):
        self.hits = 0
        self.last = self.started = None
        self.target = None

    def handle(self, cmd, param=0):
        if cmd in (1, 5):
            return qr_frame()
        if cmd == 0:
            self.active = False
            self.reset()
            self.reason = "WAIT ASCII OK FROM CAR" if self.require_ok else "STOPPED"
        elif cmd == FORWARD_MODE and param in (1, 2, 3) and self.require_ok and self.slots is not None:
            self.active = False
            self.forward_scan = True
            self.center_first = self.center_workflow = False
            self.shape = param
            self.slots = ForwardSlots()
            self.reset()
            self.reason = "FORWARD: WAIT ASCII OK"
        elif self.forward_scan and cmd != "ACK":
            return None
        elif cmd == 6 and param == 0 and self.slots is not None and not self.use_calibration:
            # Select actual global slot2, independent of the desired shape.
            self.center_workflow = True
            if not self.center_first:
                self.reset()
            self.center_first = True
            if not self.active and not self.require_ok:
                self.slots = SlotViews()
                self.active = True
            self.reason = "WAIT ASCII OK FROM CAR" if not self.active else "CENTER S2 XY"
        elif cmd == 4 and param in (0, 1, 2, 3):
            shape = param or FIXED_QR[2]
            if self.require_ok and not self.active:
                # Selecting a shape is not permission to arm the control stream.
                self.shape = shape
                self.center_first = False
                self.reset()
                self.reason = "WAIT ASCII OK FROM CAR"
                return None
            if not self.active or self.shape != shape or self.center_first:
                if not self.active and self.slots is not None:
                    self.slots = SlotViews()
                self.reset()
                self.shape, self.active = shape, True
            self.center_first = False
        elif cmd == "ACK" and not self.active:
            if self.slots is not None:
                self.slots = ForwardSlots() if self.forward_scan else SlotViews()
            self.shape = self.shape if self.require_ok else FIXED_QR[2]
            self.active = True
            self.reset()
        return None

    def absent_frame(self, healthy=True):
        if self.forward_scan:
            return pack_frame(FORWARD_MODE, self.shape, size=int(healthy and self.slots.ready))
        if self.center_first:
            return pack_frame(6)
        # S is only a confirmed map hint when B=0; no stale errors are sent.
        hint = 0
        if self.center_workflow and self.slots is not None:
            hint = next((slot for slot,shape in self.slots.mapping.items() if shape==self.shape),0)
        return pack_frame(4, self.shape, size=hint)

    def observe(self, detections, now_ms, healthy=True):
        if not self.active:
            return None
        ref_record = self.config["references"].get(str(self.shape))
        if self.forward_scan and not healthy:
            self.reset()
            self.slots.pending = None
            self.reason = "CAMERA NOT READY"
            return self.absent_frame(healthy=False)
        if self.slots is not None:
            tracked_edge_shape = self.shape if self.center_workflow and not self.center_first else None
            if self.forward_scan:
                labelled = self.slots.observe(detections, now_ms)
                if not self.slots.ready:
                    # A numbering conflict among unrelated shapes must not brake the car.
                    self.slots.ready = all(d["shape"] != self.shape for d in valid_detections(detections))
            else:
                labelled = self.slots.observe(detections, now_ms, tracked_edge_shape)
            target = next((d for d in labelled if (d['slot']==2 if self.center_first else d['shape']==self.shape)),None)
        elif self.use_calibration:
            target = select_target(detections, self.shape, self.config["layout"])
        else:
            items = valid_detections(detections)
            hits = [d for d in items if d["shape"] == self.shape]
            target = None
            if len(hits) == 1 and not any(overlap(hits[0], d) > .4 for d in items if d["shape"] != self.shape):
                ordered = scene_order(items)
                slot = next((i + 1 for i, d in enumerate(ordered or []) if d is hits[0]), 0)
                target = dict(hits[0], slot=slot)
        if (self.use_calibration and ref_record is None) or target is None:
            self.reset()
            self.reason = "LOST / AMBIGUOUS"
            if self.slots is not None:
                self.reason = self.slots.reason + " / WANT%d" % self.shape
            if self.use_calibration:
                self.reason = "NEED REF %d" % self.shape if ref_record is None else ("NEED LAYOUT" if self.config["layout"] is None else self.reason)
            return self.absent_frame()
        if self.last is not None:
            previous, stamp = self.last
            if (now_ms < stamp or now_ms - stamp > 300 or (previous["slot"] != target["slot"] and
                        (not self.forward_scan or (previous["slot"] and target["slot"])))
                    or math.hypot(target["center"][0] - previous["center"][0], target["center"][1] - previous["center"][1]) > 25):
                self.reset()
        if self.started is None:
            self.started = now_ms
        self.last = (target, now_ms)
        self.hits = min(3, self.hits + 1)
        if self.hits < 3 or now_ms - self.started < 100:
            self.target = None
            self.reason = "CONFIRM %d/3" % self.hits
            return self.absent_frame()
        self.target = target
        ref = ref_record["observations"][0]["center"] if self.use_calibration else self.reference
        dx, dy = target["center"][0] - ref[0], target["center"][1] - ref[1]
        self.reason = ("CENTER " if self.center_first else "") + "S%d DX%+.0f DY%+.0f" % (target["slot"], dx, dy)
        return pack_frame(FORWARD_MODE if self.forward_scan else (6 if self.center_first else 4), target["shape"] if self.center_first else self.shape, 1, int(round(target["score"] * 100)), dx, dy, target["slot"])
