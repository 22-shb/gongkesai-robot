"""Decode the original two-node YOLO11 export without SDK shape guessing.

The four-class score output and four-distance output have the same channel
count. Bind by exact names, validate shapes, then decode stride-8/16/32 grids.
"""
import numpy as np

BOX_NODE = "/model.23/dfl/conv/Conv_output_0"
SCORE_NODE = "/model.23/Sigmoid_output_0"


def decode(distances, scores, names, source_size=(320, 240), input_size=(320, 256), conf=.30, iou=.45):
    iw, ih = input_size
    sw, sh = source_size
    count = sum((iw // s) * (ih // s) for s in (8, 16, 32))
    distances, scores = np.asarray(distances), np.asarray(scores)
    if distances.shape != (1, 4, count, 1) or scores.shape != (1, len(names), count):
        raise ValueError("Unexpected YOLO outputs: %s %s; expected (1,4,%d,1)/(1,%d,%d)" %
                         (distances.shape, scores.shape, count, len(names), count))
    d, p = distances.reshape(4, count), scores.reshape(len(names), count)
    if not np.isfinite(d).all() or not np.isfinite(p).all() or (d < 0).any() or (p < 0).any() or (p > 1).any():
        raise ValueError("Invalid DFL distances or sigmoid probabilities")
    # Output is already DFL-integrated and sigmoid-transformed: no second sigmoid.
    classes = p.argmax(axis=0)
    probabilities = p[classes, np.arange(count)]
    candidates = []
    offset = 0
    ratio = min(iw / sw, ih / sh)
    pad_x, pad_y = (iw - sw * ratio) / 2, (ih - sh * ratio) / 2
    for stride in (8, 16, 32):
        nw, nh = iw // stride, ih // stride
        for local in np.flatnonzero(probabilities[offset:offset + nw * nh] >= conf):
            idx = offset + int(local)
            cid = int(classes[idx])
            if names[cid] == "bucket":
                continue
            ax, ay = int(local) % nw + .5, int(local) // nw + .5
            left, top, right, bottom = d[:, idx]
            x1 = max(0., (float(ax - left) * stride - pad_x) / ratio)
            y1 = max(0., (float(ay - top) * stride - pad_y) / ratio)
            x2 = min(float(sw), (float(ax + right) * stride - pad_x) / ratio)
            y2 = min(float(sh), (float(ay + bottom) * stride - pad_y) / ratio)
            if x2 > x1 and y2 > y1:
                candidates.append((float(probabilities[idx]), cid, x1, y1, x2, y2))
        offset += nw * nh
    kept = []
    for item in sorted(candidates, reverse=True):
        score, cid, x1, y1, x2, y2 = item
        suppress = False
        for previous in kept:
            if cid != previous[1]:
                continue
            _, _, px1, py1, px2, py2 = previous
            inter = max(0, min(x2, px2) - max(x1, px1)) * max(0, min(y2, py2) - max(y1, py1))
            union = (x2-x1)*(y2-y1) + (px2-px1)*(py2-py1) - inter
            if inter / max(union, 1e-9) > iou:
                suppress = True
                break
        if not suppress:
            kept.append(item)
        if len(kept) >= 100:
            break
    from .config import SHAPES
    ids = {name: sid for sid, name in SHAPES.items()}
    return [{"shape": ids[names[cid]], "score": score, "rect": [x1, y1, x2-x1, y2-y1],
             "center": [(x1+x2)/2, (y1+y2)/2]} for score, cid, x1, y1, x2, y2 in kept]


class RawModel:
    def __init__(self, nn, path):
        self.model = nn.NN(model=path, dual_buff=False)
        self.labels = list(self.model.extra_info_labels())
        inputs = self.model.inputs_info()
        shape = list(inputs[0].shape)
        if shape not in ([1, 3, 256, 320], [1, 256, 320, 3]):
            raise ValueError("Unexpected model input shape: %s" % shape)
        outputs = {item.name: list(item.shape) for item in self.model.outputs_info()}
        expected = {BOX_NODE: [1, 4, 1680, 1], SCORE_NODE: [1, 4, 1680]}
        if outputs != expected:
            raise ValueError("Unexpected model output nodes: %s" % outputs)
        print("TASK3 RAW-NPU output nodes", outputs, flush=True)

    def detect(self, img, names):
        from maix import image, tensor
        if img.width() != 320 or img.height() != 240:
            raise ValueError("Expected camera image 320x240")
        outputs = self.model.forward_image(img, mean=[0., 0., 0.],
                                          scale=[1/255., 1/255., 1/255.],
                                          fit=image.Fit.FIT_CONTAIN, copy_result=True)
        if outputs is None:
            raise RuntimeError("Synchronous NPU returned no outputs")
        distances = tensor.tensor_to_numpy_float32(outputs[BOX_NODE], copy=True)
        scores = tensor.tensor_to_numpy_float32(outputs[SCORE_NODE], copy=True)
        return decode(distances, scores, names)

    def close(self):
        self.model = None
