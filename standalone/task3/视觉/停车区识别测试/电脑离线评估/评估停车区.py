"""Run boundary checks against two reference photos and generated stress cases."""
import argparse
from pathlib import Path
import sys

vision_dir = Path(__file__).resolve().parent.parent
if not (vision_dir / "停车区识别.py").is_file():
    print("电脑离线评估脚本。请在 MaixVision 打开并运行 停车区识别.py。", flush=True)
    raise SystemExit(0)
sys.path.insert(0, str(vision_dir))

import cv2
import numpy as np

from 停车区识别 import detect_parking, load_photo

# Border annotations in the two supplied 1024x1820 photos, expressed as fractions.
BORDERS = (
    (((.367, 0), (.362, .523)), ((.362, .523), (1, .525))),
    (((.526, 0), (.556, 1)),),
)


def project(lines, matrix):
    homogeneous = np.concatenate((lines, np.ones((*lines.shape[:-1], 1))), axis=-1)
    projected = homogeneous @ matrix.T
    return projected[..., :2] / projected[..., 2:3]


def matches(result, truth, shape):
    if not result:
        return False
    tolerance = .027 * min(shape[:2])

    def matched(line):
        for ref in truth:
            direction = ref[1] - ref[0]
            length = np.linalg.norm(direction)
            unit = direction / length
            offsets = np.asarray(line) - ref[0]
            distances = np.abs(offsets @ np.array([-unit[1], unit[0]]))
            projections = offsets @ unit
            lo, hi = sorted(projections)
            overlap = min(hi, length) - max(lo, 0)
            # Rotation with replicated borders can extend a genuine line.
            if np.max(distances) <= tolerance and overlap >= .75 * (hi - lo):
                return True
        return False

    return all(matched(edge[:2]) for edge in result["edges"])


def variants(photo, truth):
    h, w = photo.shape[:2]
    data = photo.astype(np.float32)

    def clip(bgr):
        return np.clip(bgr, 0, 255).astype(np.uint8)

    xx, yy = np.meshgrid(np.linspace(0, 1, w), np.linspace(0, 1, h))
    shadow = np.where(xx + yy * .42 < .64, .47, 1.0)[..., None]
    soft_shadow = np.clip((yy - .12) * 1.5, .48, 1)[..., None]
    rng = np.random.default_rng(335)
    _, compressed = cv2.imencode(".jpg", photo, [cv2.IMWRITE_JPEG_QUALITY, 24])
    fixed = (
        ("dim_65", clip(data * .65)), ("dim_45", clip(data * .45)),
        ("dim_35", clip(data * .35)),
        ("bright", clip(data * 1.35)),
        ("warm", clip(data * [.88, 1.02, 1.12])),
        ("cool", clip(data * [1.15, 1.00, .88])),
        ("shadow", clip(data * shadow)), ("soft_shadow", clip(data * soft_shadow)),
        ("noise", clip(data + rng.normal(0, 7, data.shape))),
        ("motion_blur", cv2.blur(photo, (13, 1))),
        ("jpeg24", cv2.imdecode(compressed, cv2.IMREAD_COLOR)),
        ("dim_warm_shadow", clip(data * .78 * [.9, 1.02, 1.1] * soft_shadow)),
    )
    for name, frame in fixed:
        yield name, frame, truth
    for angle in (-25, -12, 12, 25):
        transform = cv2.getRotationMatrix2D((w / 2, h / 2), angle, 1)
        frame = cv2.warpAffine(photo, transform, (w, h), borderMode=cv2.BORDER_REPLICATE)
        yield "rotate_%d" % angle, frame, project(truth, np.vstack((transform, [0, 0, 1])))
    yield "landscape", cv2.rotate(photo, cv2.ROTATE_90_CLOCKWISE), project(
        truth, np.array([[0, -1, h - 1], [1, 0, 0], [0, 0, 1]]))
    crop_top = int(.18 * h)
    crop = photo[crop_top:int(.82*h), int(.06*w):int(.94*w)]
    yield "crop", crop, truth - [int(.06*w), crop_top]
    low = cv2.resize(photo, (90, 160), interpolation=cv2.INTER_AREA)
    yield "low_90x160", low, truth * [90/w, 160/h]
    source = np.float32([[0, 0], [w-1, 0], [w-1, h-1], [0, h-1]])
    dest = np.float32([[.07*w, 0], [.93*w, .04*h], [w-1, h-1], [.01*w, .95*h]])
    warp = cv2.getPerspectiveTransform(source, dest)
    yield "perspective", cv2.warpPerspective(photo, warp, (w, h), borderMode=cv2.BORDER_REPLICATE), project(truth, warp)


def negative_controls(photo, index):
    h, w = photo.shape[:2]
    boxes = ((.02, .15, .30, .88), (.48, .18, .92, .48)) if index == 0 else (
        (.66, .06, .91, .90), (.07, .07, .46, .90))
    crops = []
    for x1, y1, x2, y2 in boxes:
        crops.append(cv2.resize(photo[int(y1*h):int(y2*h), int(x1*w):int(x2*w)], (320, 240)))
    light, purple = crops
    # Purple without a light edge, light without purple, and small colored clutter.
    patch = light.copy()
    patch[55:99, 80:128] = purple[55:99, 80:128]
    grayscale = cv2.cvtColor(cv2.cvtColor(photo, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR)
    for name, frame in (("light_only", light), ("purple_only", purple),
                        ("small_purple_clutter", patch), ("grayscale", grayscale)):
        yield name, frame
        yield name + "_shadow", (frame * .60).astype(np.uint8)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("corner_photo")
    parser.add_argument("edge_photo")
    args = parser.parse_args()
    correct, total, false_hits, negatives, originals, lookalikes = 0, 0, 0, 0, 0, 0
    for i, path in enumerate((args.corner_photo, args.edge_photo)):
        image = load_photo(path)
        truth = np.asarray(BORDERS[i]) * [image.shape[1], image.shape[0]]
        result = detect_parking(image)
        kind = ("CORNER", "EDGE")[i]
        original_ok = matches(result, truth, image.shape) and result["kind"] == kind
        originals += original_ok
        print("PHOTO", i+1, "PASS" if original_ok else "FAIL", result)
        photo = cv2.resize(image, (360, 640), interpolation=cv2.INTER_AREA)
        truth = np.asarray(BORDERS[i]) * [photo.shape[1], photo.shape[0]]
        for name, sample, reference in variants(photo, truth):
            total += 1
            if matches(detect_parking(sample), reference, sample.shape):
                correct += 1
            else:
                print("MISS OR WRONG EDGE", i+1, name)
        for name, sample in negative_controls(photo, i):
            negatives += 1
            if detect_parking(sample):
                false_hits += 1
                print("FALSE POSITIVE", i+1, name)
        # A separate stress case with a large flat purple strip next to light ground.
        distractor = np.full((240, 320, 3), 180, dtype=np.uint8)
        distractor[:, :150] = (151, 60, 120) if i == 0 else (104, 39, 91)
        if detect_parking(distractor):
            lookalikes += 1
    print("Originals %d/2 | Modified %d/%d | Negative false positives %d/%d | Lookalike false positives %d/2" %
          (originals, correct, total, false_hits, negatives, lookalikes))
    if originals != 2:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
