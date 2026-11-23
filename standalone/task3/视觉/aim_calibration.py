"""Button-armed sampling of actual global slot2 into the shared aim point."""
from aim import validate_point
from logic import StableWindow
from slot_views import SlotViews


class AimCalibrator:
    def __init__(self):
        self.cancel()

    def cancel(self):
        self.armed = False
        self.point = None
        self.shape = None
        self.slots = SlotViews()
        self.window = StableWindow()
        self.reason = "WAIT START"

    def arm(self):
        self.cancel()
        self.armed = True
        self.reason = "SAMPLING MIDDLE S2"

    def update(self, detections, stamp):
        if not self.armed:
            return None
        labelled = self.slots.observe(detections, stamp)
        middle = next((d for d in labelled if d['slot']==2),None)
        stable = self.window.add([middle] if middle else None, stamp)
        self.reason = self.slots.reason if middle is None else "HOLD MIDDLE STILL"
        if stable is None:
            return None
        item = stable[0]
        self.point = validate_point(tuple(int(round(x)) for x in item['center']))
        self.shape = item['shape']
        self.armed = False
        self.reason = "READY - PRESS SAVE"
        return self.point
