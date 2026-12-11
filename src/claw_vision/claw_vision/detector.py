"""Snack-bag detector (OpenCV only, no ROS) - shared by the ROS node and tools/live_test.py.

Idea: the play floor is one plain colour. Anything whose colour differs enough from the floor,
inside the region not covered by the jaws, and roughly the size of a 10 x 10 cm bag, is a snack.
"""
from dataclasses import dataclass, field

import math

import cv2
import numpy as np


@dataclass
class Params:
    diff_thresh: float = 28.0         # colour distance (Lab) from the floor to count as "not floor"
    l_weight: float = 0.4             # weight of lightness differences
    shadow_margin: float = 70.0       # darker than the floor by up to this much (L, 0-255) = shadow, ignored
    roi: tuple = (0.25, 0.0, 0.75, 1.0)  # x0, y0, x1, y1 as image fractions (jaws cover left/right)
    min_area_frac: float = 0.25       # bag area accepted from 0.25x ...
    max_area_frac: float = 2.5        # ... to 2.5x the expected 10 x 10 cm area
    bag_size_m: float = 0.10
    blur: int = 5
    morph: int = 7
    floor_lab: list = field(default_factory=lambda: [])   # [] = estimate from the image
    bag_area_px: float = 0.0          # >0: learned area of ONE bag (overrides bag_size_m / height)
    split_touching: bool = True       # split blobs that hold 2+ bags (bags placed side by side)


@dataclass
class Detection:
    u: float              # centroid, pixels
    v: float
    area_px: float
    box: tuple            # cv2.minAreaRect
    contour: np.ndarray


def estimate_floor_lab(bgr, roi=(0.0, 0.0, 1.0, 1.0)):
    """Floor colour = the most common Lab colour inside the ROI (jaws excluded).
    Mode, not median: bags right under the camera can cover half the ROI, which drags a
    median towards the bag colour; the plain floor is still the single most common colour."""
    h, w = bgr.shape[:2]
    x0, y0, x1, y1 = roi
    crop = bgr[int(y0 * h):int(y1 * h), int(x0 * w):int(x1 * w)]
    lab = cv2.cvtColor(cv2.GaussianBlur(crop, (5, 5), 0), cv2.COLOR_BGR2LAB).reshape(-1, 3)
    ok = lab[:, 0] < 245                       # skip blown-out pixels (glossy bag highlights)
    if ok.sum() > 0.2 * len(lab):
        lab = lab[ok]
    q = (lab // 12).astype(np.int32)
    key = (q[:, 0] * 32 + q[:, 1]) * 32 + q[:, 2]
    best = np.bincount(key).argmax()
    return np.median(lab[key == best], axis=0).astype(np.float32)


def roi_mask(shape, roi):
    h, w = shape[:2]
    m = np.zeros((h, w), np.uint8)
    x0, y0, x1, y1 = roi
    m[int(y0 * h):int(y1 * h), int(x0 * w):int(x1 * w)] = 255
    return m


def detect(bgr, p: Params, fx: float, height_m: float):
    """Return (detections sorted by distance to image centre, mask, floor_lab).
    fx: focal length in pixels; height_m: lens to top of the bags (sets the expected bag size)."""
    img = cv2.GaussianBlur(bgr, (p.blur | 1, p.blur | 1), 0)
    lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB).astype(np.float32)
    floor = np.array(p.floor_lab, np.float32) if len(p.floor_lab) == 3 else estimate_floor_lab(img, p.roi)
    d = lab - floor
    dl = d[..., 0]
    # brighter than the floor counts fully; darker counts only beyond shadow_margin (shadows have
    # the floor's colour, just less light)
    dl_eff = np.where(dl > 0, dl, np.minimum(dl + p.shadow_margin, 0))
    dist = np.sqrt((p.l_weight * dl_eff) ** 2 + d[..., 1] ** 2 + d[..., 2] ** 2)
    mask = (dist > p.diff_thresh).astype(np.uint8) * 255
    mask &= roi_mask(mask.shape, p.roi)
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (p.morph, p.morph))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)

    a_exp = expected_area(p, fx, height_m)
    h, w = mask.shape
    contours = []
    side = math.sqrt(a_exp)
    r = max(3, int(0.12 * side))
    for c in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        if cv2.contourArea(c) < p.min_area_frac * a_exp:
            continue
        # cut thin bridges (the edge of a neighbouring bag, a strip between two bags): erode by
        # ~1/8 bag; if that splits the blob, use each part (grown back inside the blob).
        # Done in the blob's bounding box with distance transforms (cost does not grow with r).
        bx, by, bw, bh = cv2.boundingRect(c)
        blob = np.zeros((bh + 2, bw + 2), np.uint8)
        cv2.drawContours(blob, [c], -1, 255, -1, offset=(1 - bx, 1 - by))
        core = (cv2.distanceTransform(blob, cv2.DIST_L2, 3) > r).astype(np.uint8)
        ncomp, lbl = cv2.connectedComponents(core)
        if ncomp < 2:                    # thinner than 2r everywhere: a sliver, not a bag
            continue
        # also when it stays in one piece: growing the core back drops slivers narrower than 2r
        # (the edge of a neighbouring bag at the ROI border), which would pull the centre over
        for k in range(1, ncomp):
            far = cv2.distanceTransform(np.where(lbl == k, 0, 255).astype(np.uint8), cv2.DIST_L2, 3)
            part = ((far <= r) & (blob > 0)).astype(np.uint8) * 255
            contours += cv2.findContours(part, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE,
                                         offset=(bx - 1, by - 1))[0]
    dets = []
    for c in contours:
        a = cv2.contourArea(c)
        if a < p.min_area_frac * a_exp:
            continue
        n = 1
        if p.split_touching:
            # count bags by area AND by length: a neighbour that is only partly in view adds
            # little area but makes the blob clearly longer than one bag
            (_, _), (rw, rh), _ = cv2.minAreaRect(c)
            lng, sht = max(rw, rh), min(rw, rh)
            if sht > 1.4 * side:
                # wider than one bag in BOTH directions: not a row of bags we can split -
                # the drop chute, a pile, or the floor itself (wrong floor colour). Skip it.
                continue
            n = int(round(a / a_exp))
            if lng > 1.25 * side and sht < 1.6 * side:
                n = max(n, 2, int(round(lng / side)))
        if n >= 2 and n <= 4:
            dets.extend(split_blob(c, lab, n, a_exp * p.min_area_frac))
            continue
        if a > p.max_area_frac * a_exp:
            continue
        m = cv2.moments(c)
        dets.append(Detection(m["m10"] / m["m00"], m["m01"] / m["m00"], a, cv2.minAreaRect(c), c))
    dets.sort(key=lambda t: (t.u - w / 2) ** 2 + (t.v - h / 2) ** 2)
    return dets, mask, floor


def expected_area(p: Params, fx, height_m):
    if p.bag_area_px > 0:
        return p.bag_area_px
    side_px = p.bag_size_m * fx / max(height_m, 1e-3)
    return side_px * side_px


def split_blob(contour, lab, n, min_area):
    """Split one blob holding n bags lying in a row: cut across its long axis where the colour
    changes most, near the evenly spaced positions k/n."""
    x, y, bw, bh = cv2.boundingRect(contour)
    blob = np.zeros((bh, bw), np.uint8)
    cv2.drawContours(blob, [contour - [x, y]], -1, 255, -1)
    ys, xs = np.nonzero(blob)
    pts = np.stack([xs + x, ys + y], 1).astype(np.float32)
    col = lab[ys + y, xs + x]
    (cx, cy), (rw, rh), ang = cv2.minAreaRect(contour)
    a = np.radians(ang if rw >= rh else ang + 90)
    e = np.array([np.cos(a), np.sin(a)], np.float32)          # long axis
    t = (pts - [cx, cy]) @ e
    t0 = t.min()
    ti = (t - t0).astype(int)
    L = ti.max() + 1
    cnt = np.bincount(ti, minlength=L).astype(np.float32) + 1e-6
    prof = np.stack([np.bincount(ti, col[:, k], L) / cnt for k in range(3)], 1)   # mean Lab per slice
    wmed = float(np.median(cnt))
    cuts = []
    for k in range(1, n):
        nom = L * k / n
        best, best_s = int(nom), -1.0
        for c in range(int(nom - 0.5 * L / n), int(nom + 0.5 * L / n) + 1):
            if c < 25 or c > L - 25:
                continue
            s = np.linalg.norm(prof[c + 3:c + 25].mean(0) - prof[c - 25:c - 3].mean(0))
            s += 40.0 * max(0.0, 1.0 - cnt[c - 2:c + 3].mean() / wmed)    # narrow neck = gap
            s -= 12.0 * abs(c - nom) / (L / n)       # same score -> prefer the even split
            if s > best_s:
                best, best_s = c, s
        cuts.append(best)
    edges = [0] + cuts + [L + 1]
    out = []
    for lo, hi in zip(edges[:-1], edges[1:]):
        sel = (ti >= lo) & (ti < hi)
        if sel.sum() < min_area:
            continue
        sp = pts[sel]
        box = cv2.minAreaRect(sp)
        hull = cv2.convexHull(sp.astype(np.int32))
        out.append(Detection(float(sp[:, 0].mean()), float(sp[:, 1].mean()), float(sel.sum()), box, hull))
    return out


def pixel_to_gripper(det, w, h, fx, fy, height_m, K=None, D=None, bias=(0.0, 0.0)):
    """Offset of the bag from the cup centre, metres, in the gripper frame.
    Camera mounting: image right = +X, image up = +Y (see claw_description).
    With a calibration (K, D) the lens distortion is removed and the principal point is used.
    bias: taught offset of the cup centre from the optical axis (mounting error), subtracted."""
    if K is not None:
        pt = cv2.undistortPoints(np.array([[[det.u, det.v]]], np.float64), K, D)[0, 0]
        dx, dy = pt[0] * height_m, -pt[1] * height_m
    else:
        dx = (det.u - w / 2) * height_m / fx
        dy = -(det.v - h / 2) * height_m / fy
    return dx - bias[0], dy - bias[1]


def load_calib(path):
    """Read K, D, (w, h) from a ROS camera_info YAML (as written by tools/calibrate_camera.py)."""
    vals, key, size = {}, None, {}
    for line in open(path):
        s = line.strip()
        if s.startswith(("image_width:", "image_height:")):
            k, v = s.split(":"); size[k] = int(v)
        elif s.endswith(":") and not s.startswith("data"):
            key = s[:-1]
        elif s.startswith("data:") and key:
            vals[key] = [float(x) for x in s[5:].strip(" []").split(",")]
    K = np.array(vals["camera_matrix"], np.float64).reshape(3, 3)
    D = np.array(vals["distortion_coefficients"], np.float64)
    return K, D, (size.get("image_width"), size.get("image_height"))


def draw(bgr, dets, p: Params, offset=None, aligned=False):
    out = bgr.copy()
    h, w = out.shape[:2]
    x0, y0, x1, y1 = p.roi
    cv2.rectangle(out, (int(x0 * w), int(y0 * h)), (int(x1 * w) - 1, int(y1 * h) - 1), (200, 200, 200), 1)
    cv2.drawMarker(out, (w // 2, h // 2), (0, 255, 255), cv2.MARKER_CROSS, 30, 2)
    for i, d in enumerate(dets):
        col = (0, 255, 0) if i == 0 else (0, 140, 255)
        box = cv2.boxPoints(d.box).astype(np.int32)
        cv2.drawContours(out, [box], 0, col, 2)
        cv2.circle(out, (int(d.u), int(d.v)), 5, col, -1)
        if i == 0:
            cv2.line(out, (w // 2, h // 2), (int(d.u), int(d.v)), col, 2)
    if offset is not None:
        txt = f"dx {offset[0]*1000:+.1f} mm  dy {offset[1]*1000:+.1f} mm  {'ALIGNED' if aligned else ''}"
        cv2.putText(out, txt, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
        cv2.putText(out, txt, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0) if aligned else (255, 255, 255), 2)
    elif not dets:
        cv2.putText(out, "no snack", (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
    return out
