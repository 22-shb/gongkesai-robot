"""Global slots across overlapping views: LEFT=(1,2), RIGHT=(2,3)."""
import math
from .logic import valid_detections, scene_order


class SlotViews:
    def __init__(self):
        self.view = 1
        self.mapping = {}
        self.clear_pending()
        self.reason = "LEFT: waiting for slots 1,2"

    def clear_pending(self):
        self.pending = None
        self.hits = 0
        self.started = self.last = None
        self.centers = None
        self.origin = None

    def observe(self, detections, stamp, tracked_edge_shape=None):
        items = sorted(valid_detections(detections), key=lambda d: d['center'][0])
        edge_slot = None
        if tracked_edge_shape is not None:
            edge_slot = next(
                (slot for slot in (1, 3) if self.mapping.get(slot) == tracked_edge_shape), None
            )
        if edge_slot is not None and len(items) == 1 and items[0]['shape'] == tracked_edge_shape:
            # Yaw can clip the neighbor while the mapped target is still visible.
            self.clear_pending()
            self.reason = "TRACK MAPPED S%d" % edge_slot
            return [dict(items[0], slot=edge_slot)]

        full = scene_order(items)
        proposal = None
        if full:
            proposal = {i+1: d['shape'] for i,d in enumerate(full)}
        elif len(items) == 2 and items[0]['shape'] != items[1]['shape']:
            left,right = items
            if (left['rect'][0]+left['rect'][2]+4 <= right['rect'][0]
                    and abs(left['center'][1]-right['center'][1]) <= max(left['rect'][3],right['rect'][3])*.8):
                if not self.mapping:
                    proposal = {1:left['shape'],2:right['shape']}
                elif self.mapping.get(1) == left['shape'] and self.mapping.get(2) == right['shape']:
                    proposal = {1:left['shape'],2:right['shape']}
                elif self.mapping.get(2) == left['shape'] and right['shape'] not in (self.mapping.get(1),self.mapping.get(2)):
                    proposal = {2:left['shape'],3:right['shape']}
        if proposal is None or any(slot in self.mapping and self.mapping[slot] != shape for slot,shape in (proposal or {}).items()):
            self.clear_pending()
            self.reason = "WAIT PAIR / IDENTITY CONFLICT"
            return []
        centers = [d['center'] for d in items]
        changed = (proposal != self.pending or self.last is None or stamp < self.last or stamp-self.last > 300
                   or len(centers) != len(self.centers or []))
        if not changed:
            if not self.mapping:
                # The first view must be the stationary LEFT pair (1,2).
                changed = any(math.dist(a,b)>4 for a,b in zip(centers,self.origin))
            else:
                # A slow continuous camera yaw translates the whole pair.
                # Confirm identity/order, without requiring fixed screen pixels.
                shifts = [(a[0]-b[0],a[1]-b[1]) for a,b in zip(centers,self.centers)]
                changed = (any(math.hypot(*shift)>25 for shift in shifts)
                           or any(math.dist(shift,shifts[0])>4 for shift in shifts[1:]))
        if changed:
            self.clear_pending()
            self.pending, self.started = proposal,stamp
            self.origin = centers
        self.last,self.centers = stamp,centers
        self.hits += 1
        if self.hits < 5 or stamp-self.started < 300:
            self.reason = "CONFIRM PAIR %d/5 %d/300ms" % (self.hits,stamp-self.started)
            # Keep the established target through a compatible neighbor's reentry.
            if edge_slot is not None and proposal.get(edge_slot) == tracked_edge_shape:
                return [dict(d, slot=edge_slot) for d in items if d['shape'] == tracked_edge_shape]
            return []
        self.mapping.update(proposal)
        self.view = 2 if set(proposal) == {2,3} else 1
        self.reason = "VIEW%d MAP=%s" % (self.view,self.mapping)
        # Only return objects seen in this frame. Never fabricate unseen slot3.
        return [dict(d,slot=slot) for d in items for slot,shape in proposal.items() if d['shape']==shape]


class ForwardSlots:
    """Number a unique-shape row observed while driving from the left."""
    def __init__(self):
        self.mapping = {}
        self.pending = None
        self.last = None
        self.started = 0
        self.hits = 0
        self.ready = False
        self.reason = "SCAN FROM LEFT"

    def observe(self, detections, stamp):
        items = sorted(valid_detections(detections), key=lambda d: d["center"][0])
        shapes = tuple(d["shape"] for d in items)
        self.ready = False
        if (len(shapes) != len(set(shapes)) or len(shapes) > 3
                or (len(shapes) == 3 and not scene_order(items))
                or (len(shapes) == 2 and
                    (items[0]["rect"][0] + items[0]["rect"][2] + 4 > items[1]["rect"][0]
                     or abs(items[0]["center"][1] - items[1]["center"][1]) >
                     max(d["rect"][3] for d in items) * .8))):
            self.pending = None
            self.reason = "AMBIGUOUS ROW"
            return []

        proposal = {}
        if not self.mapping or len(shapes) == 3:
            proposal = dict(enumerate(shapes, 1))
        elif len(shapes) == 2 and self.mapping.get(1) == shapes[0]:
            # The anchored left pair establishes its adjacent middle neighbor.
            if len(self.mapping) == 1 or self.mapping.get(2) == shapes[1]:
                proposal = {1: shapes[0], 2: shapes[1]}
        elif len(shapes) == 2 and self.mapping.get(1) not in shapes:
            proposal = {2: shapes[0], 3: shapes[1]}
        by_shape = {shape: slot for slot, shape in self.mapping.items()}
        known = [by_shape[shape] for shape in shapes if shape in by_shape]
        if (known != sorted(known) or any(self.mapping.get(slot, shape) != shape
                                         or by_shape.get(shape, slot) != slot
                                         for slot, shape in proposal.items())):
            self.pending = None
            self.reason = "SLOT CONFLICT"
            return []

        if proposal and any(slot not in self.mapping for slot in proposal):
            centers = [d["center"] for d in items]
            moved = (self.last is None or stamp < self.last or stamp - self.last > 300
                     or self.pending != proposal)
            if not moved:
                moved = any(math.dist(a, b) > 25 for a, b in zip(centers, self.centers))
            if moved:
                self.pending, self.started, self.hits = proposal, stamp, 0
            self.last, self.centers = stamp, centers
            self.hits += 1
            if self.hits >= 5 and stamp - self.started >= 300:
                self.mapping.update(proposal)
                if len(self.mapping) == 2:
                    # The course has exactly one of each shape.
                    self.mapping[3] = ({1, 2, 3} - set(self.mapping.values())).pop()
                by_shape = {shape: slot for slot, shape in self.mapping.items()}
        else:
            self.pending = None

        self.ready = True
        self.reason = "FORWARD MAP=%s" % self.mapping if self.mapping else "SCAN / MAPPING"
        return [dict(d, slot=by_shape.get(d["shape"], 0)) for d in items]
