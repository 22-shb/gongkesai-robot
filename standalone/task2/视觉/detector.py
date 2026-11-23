import math
TARGET_COLOR=3
# OpenCV HSV：H=0..179，S/V=0..255。现场光线不同可调。
HSV_RANGES = {
    1: (((0, 90, 40), (12, 255, 255)), ((165, 90, 40), (179, 255, 255))),
    2: (((35, 75, 40), (90, 255, 255)),),
    # Allow the blue-violet shift and lower saturation seen under bright AE/AWB.
    # Geometry/white-face checks still gate every candidate.
    3: (((94, 55, 20), (155, 255, 255)),),
}
MIN_OUTER_AREA = 150
MIN_OUTER_SIZE = 22
MIN_CIRCULARITY = 0.58
MIN_ELLIPSE_AXIS_RATIO = 0.50    # 允许斜拍椭圆，过侧的靶不输出
FACE_AREA_RATIO = (0.18, 0.65)  # 白面（包含黑圈）面积 / 外圈面积
MIN_WHITE_FRACTION = 0.48
MIN_DISTINCT_RINGS = 2
SMALL_TARGET_MAX_SIZE = 64  # At 320x240 the thin black rings can be subpixel.
BLUE_FACE_MAX_SIZE = 96  # Avoid losing blue at the previous hard 64px fallback boundary.
COLOR_NAME = {1: "RED", 2: "GREEN", 3: "BLUE"}
MODE_TARGET = 3


def _ellipse(contour):
    import cv2

    if len(contour) < 5:
        return None
    ellipse = cv2.fitEllipse(contour)
    minor, major = sorted(ellipse[1])
    if minor <= 0 or major <= 0 or minor / major < MIN_ELLIPSE_AXIS_RATIO:
        return None
    area = cv2.contourArea(contour)
    if not 0.72 <= area / (math.pi * minor * major / 4) <= 1.20:
        return None
    return ellipse


def _ring_center(bgr, hsv, face_contour, face_ellipse):
    """白面内找至少两种半径的同心黑圈，返回真正圈心而非色环质心。"""
    import cv2
    import numpy as np

    x, y, w, h = cv2.boundingRect(face_contour)
    crop = bgr[y:y + h, x:x + w]
    face_mask = np.zeros((h, w), np.uint8)
    cv2.drawContours(face_mask, [face_contour - np.array([[[x, y]]])], -1, 255, -1)
    # 去掉白面外边界附近，避免彩色圈/黑色外边框被当作瞄准圆圈。
    face_mask = cv2.erode(face_mask, np.ones((3, 3), np.uint8))
    inside = face_mask > 0
    count = int(np.count_nonzero(inside))
    if count < 50:
        return None
    hc = hsv[y:y + h, x:x + w]
    white = (hc[:, :, 1] < 85) & (hc[:, :, 2] > 65) & inside
    white_fraction = float(np.count_nonzero(white)) / count
    if white_fraction < MIN_WHITE_FRACTION:
        return None
    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    samples = gray[inside]
    if float(np.percentile(samples, 80)) - float(np.percentile(samples, 8)) < 25:
        return None
    threshold, _ = cv2.threshold(samples.reshape(-1, 1), 0, 255,
                                 cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    # Otsu can drop the thin outer black ring under low illumination.
    # Keep a relative white-level threshold, still requiring two distinct rings.
    threshold = max(float(threshold), float(np.percentile(samples, 80)) * 0.80)
    black = ((gray <= threshold) & inside).astype(np.uint8) * 255
    contours, _ = cv2.findContours(black, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    face_size = max(face_ellipse[1])
    fx, fy = face_ellipse[0][0] - x, face_ellipse[0][1] - y
    rings = []
    for contour in contours:
        if cv2.contourArea(contour) < 8:
            continue
        ellipse = _ellipse(contour)
        if ellipse is None:
            continue
        (cx, cy), axes, _ = ellipse
        diameter = max(axes)
        if not 0.14 <= diameter / face_size <= 0.78:
            continue
        if math.hypot(cx - fx, cy - fy) > face_size * 0.15:
            continue
        rings.append((diameter, cx, cy))
    rings.sort()
    distinct = []
    for ring in rings:
        # 同一笔黑圈的内外两边不算两种圆环。
        if not distinct or ring[0] - distinct[-1][0] > face_size * 0.10:
            distinct.append(ring)
    if len(distinct) < MIN_DISTINCT_RINGS:
        return None
    centers = np.array([(r[1], r[2]) for r in rings])
    cx, cy = np.median(centers, axis=0)
    if np.max(np.linalg.norm(centers - (cx, cy), axis=1)) > max(2.5, face_size * 0.07):
        return None
    return (float(cx + x), float(cy + y)), len(distinct), white_fraction


def _small_face_center(hsv, face, face_ellipse, outer, outer_ellipse, size, size_limit=SMALL_TARGET_MAX_SIZE):
    """Coarse estimate for small complete targets only; never invent missing black rings."""
    import cv2
    import numpy as np

    if size > size_limit:
        return None
    # Area/circularity alone can accept a small rectangle with a white hole.
    # Require the actual color boundary to follow the fitted ellipse.
    (ox,oy),(a,b),angle = outer_ellipse
    points = outer[:,0,:] - np.array([ox,oy])
    radians = math.radians(angle)
    u = points[:,0]*math.cos(radians) + points[:,1]*math.sin(radians)
    v = -points[:,0]*math.sin(radians) + points[:,1]*math.cos(radians)
    residual = np.abs(np.sqrt((2*u/a)**2 + (2*v/b)**2)-1)
    if float(np.mean(residual)) > 0.065 or float(np.percentile(residual,90)) > 0.13:
        return None
    if math.dist(face_ellipse[0], outer_ellipse[0]) > size * 0.16:
        return None
    fa = sorted(face_ellipse[1])
    oa = sorted(outer_ellipse[1])
    if abs(fa[0]/fa[1] - oa[0]/oa[1]) > 0.20:
        return None
    x,y,w,h = cv2.boundingRect(face)
    mask = np.zeros((h,w),np.uint8)
    cv2.drawContours(mask,[face-np.array([[[x,y]]])],-1,255,-1)
    mask = cv2.erode(mask,np.ones((3,3),np.uint8)) > 0
    pixels = hsv[y:y+h,x:x+w][mask]
    if len(pixels) < 50:
        return None
    white = (pixels[:,1] < 85) & (pixels[:,2] > 90)
    fraction = float(np.mean(white))
    if fraction < 0.75 or float(np.median(pixels[:,1])) > 65:
        return None
    return tuple(map(float, face_ellipse[0])), 0, fraction


def detect_targets(bgr, color=TARGET_COLOR, ranges=None):
    """输入BGR图，返回按形状得分排序的有效靶；没有完整圆环就返回空列表。"""
    import cv2
    import numpy as np

    if color not in HSV_RANGES:
        return []
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lower, upper in (HSV_RANGES[color] if ranges is None else ranges):
        mask |= cv2.inRange(hsv, np.array(lower, np.uint8), np.array(upper, np.uint8))
    if color == 3:
        # The black stand acquires weak blue tint from the target. Allow pale blue
        # in bright pixels, or dark blue with strong saturation, but not both weak.
        mask[(hsv[:,:,1] < 85) & (hsv[:,:,2] < 90)] = 0
    # A second, bounded blue-only pass repairs narrow glare gaps. Never hold stale hits.
    for kernel in ((3, 5) if color == 3 else (3,)):
        repaired = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((kernel, kernel), np.uint8))
        found = _detect_mask(bgr, hsv, repaired, color)
        if found:
            return found
    return []


def _detect_mask(bgr, hsv, mask, color):
    import cv2

    contours, hierarchy = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    if hierarchy is None:
        return []
    height, width = mask.shape
    found = []
    for index, outer in enumerate(contours):
        if hierarchy[0, index, 3] != -1:
            continue
        area = cv2.contourArea(outer)
        if area < MIN_OUTER_AREA:
            continue
        x, y, w, h = cv2.boundingRect(outer)
        if min(w, h) < MIN_OUTER_SIZE or x <= 0 or y <= 0 or x + w >= width or y + h >= height:
            continue                      # 画面边缘残缺靶不输出误差
        perimeter = cv2.arcLength(outer, True)
        circularity = 4 * math.pi * area / max(perimeter * perimeter, 1)
        ellipse = _ellipse(outer)
        if circularity < MIN_CIRCULARITY or ellipse is None:
            continue
        child = hierarchy[0, index, 2]
        holes = []
        while child != -1:
            holes.append(contours[child])
            child = hierarchy[0, child, 0]
        if not holes:
            continue
        face = max(holes, key=cv2.contourArea)
        ratio = cv2.contourArea(face) / area
        if not FACE_AREA_RATIO[0] <= ratio <= FACE_AREA_RATIO[1]:
            continue
        face_ellipse = _ellipse(face)
        if face_ellipse is None:
            continue
        if math.dist(ellipse[0], face_ellipse[0]) > max(w, h) * 0.20:
            continue
        result = _ring_center(bgr, hsv, face, face_ellipse)
        method = "RINGS"
        if result is None:
            result = _small_face_center(hsv, face, face_ellipse, outer, ellipse, max(w,h),
                                        BLUE_FACE_MAX_SIZE if color == 3 else SMALL_TARGET_MAX_SIZE)
            method = "FACE"
        if result is None:
            continue
        center, rings, white_fraction = result
        # 形状评分供调试，不是统计意义的成功概率。
        confidence = min(100, int(45 * min(1.0, circularity) + 35 * white_fraction + 10 * min(rings, 2)))
        if method == "FACE":
            confidence = min(65, confidence)  # White-face estimate is less precise.
        found.append({"color": color, "center": center, "size": max(w, h),
                      "rect": (x, y, w, h), "confidence": confidence,
                      "rings": rings, "area": area, "method": method})
    found.sort(key=lambda item: (item["confidence"], item["area"]), reverse=True)
    return found


def choose_target(detections, last_center=None):
    if not detections:
        return None
    if last_center is None:
        return detections[0]
    return min(detections, key=lambda item: math.dist(item["center"], last_center))


