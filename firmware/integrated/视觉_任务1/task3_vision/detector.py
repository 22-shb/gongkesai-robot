"""Synchronous NPU inference; named-node decoding for this four-class YOLO11."""
import os
from .config import SHAPES
from .raw_yolo import RawModel

ALIASES = {"圆柱": "cylinder", "圆锥": "cone", "腰鼓": "waist_drum",
           "waistdrum": "waist_drum", "drum": "waist_drum", "桶": "bucket", "排爆桶": "bucket"}
MODEL_NAME = "hostage_yolo11s.mud"
MODEL_FILES = (MODEL_NAME, "model_11135_npu.axmodel", "model_11135_vnpu.axmodel")


def find_model(base_dir=None):
    base_dir = base_dir or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    folders = (os.path.join(base_dir, "models"), base_dir, "/root/models",
               "/maixapp/apps/task3_vision/models")
    for folder in folders:
        if all(os.path.isfile(os.path.join(folder, name)) for name in MODEL_FILES):
            return os.path.join(folder, MODEL_NAME)
    raise FileNotFoundError("Copy all three original model files together into models/ or /root/models: "
                            + ", ".join(MODEL_FILES))


class Detector:
    def __init__(self, nn, model_path=None, backend="raw"):
        self.path = model_path or find_model()
        self.backend = backend
        # A synchronous result belongs to this exact captured image, including saved photos.
        self.model = RawModel(nn, self.path) if backend == "raw" else nn.YOLO11(model=self.path, dual_buff=False)
        self.names = []
        for label in self.model.labels:
            name = str(label).strip().lower().replace("-", "_").replace(" ", "_")
            self.names.append(ALIASES.get(name, name))
        if (len(self.names) != 4 or set(self.names) != set(SHAPES.values()) | {"bucket"}):
            self.close()
            raise ValueError("Model labels must be cylinder, cone, waist_drum, bucket; got %r" % self.names)
        print("TASK3 MODEL", self.path, "labels", self.names, "backend="+backend, "dual_buff=False", flush=True)

    def detect(self, img):
        if self.backend == "raw":
            return self.model.detect(img, self.names)
        shapes = {name: sid for sid, name in SHAPES.items()}
        result = []
        for obj in self.model.detect(img, conf_th=.30, iou_th=.45):
            cid = int(obj.class_id)
            if not 0 <= cid < len(self.names):
                raise ValueError("Model returned invalid class_id")
            shape = shapes.get(self.names[cid])
            if shape is None:
                continue
            x, y, w, h = map(float, (obj.x, obj.y, obj.w, obj.h))
            result.append({"shape": shape, "score": float(obj.score), "rect": [x, y, w, h],
                           "center": [x + w / 2, y + h / 2]})
        return result

    def close(self):
        model, self.model = getattr(self, "model", None), None
        if model is not None and hasattr(model, "close"):
            model.close()
