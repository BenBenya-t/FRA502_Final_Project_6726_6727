#!/usr/bin/env python3
"""Live test of the snack detector with the USB webcam - no ROS needed.

  python3 live_test.py                # /dev/video0
  python3 live_test.py --cam 1 --height 0.23 --hfov 69

Keys:  t = teach the cup centre: put a bag EXACTLY in the cup, press t (stores the mounting offset)
       b = learn the size of ONE bag (only one bag in view, detected alone) -> touching bags get split
       n = forget the learned bag size
       f = learn floor colour (point the camera at EMPTY floor first)
       a = auto floor colour (median of the image)
       s = save a snapshot (raw + annotated) to send back for tuning
       q / ESC = quit
Sliders: thresh  = colour difference from the floor to count as snack
         roi     = left/right edges of the search area (jaws)
         min area= smallest blob kept (share of one bag)
         shadow  = darker than the floor by up to this = shadow / dim floor, ignored
         light w = how much brightness differences count (raise for pale bags on a grey floor)
"""
import argparse
import math
import os
import sys
import time

import cv2

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "claw_vision"))
from detector import Params, detect, draw, estimate_floor_lab, load_calib, pixel_to_gripper  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--cam", default="0", help="camera index or /dev/videoX")
ap.add_argument("--width", type=int, default=1280)
ap.add_argument("--height-px", type=int, default=720)
ap.add_argument("--height", type=float, default=0.23, help="lens to top of the bags (m)")
ap.add_argument("--hfov", type=float, default=69.0, help="horizontal field of view (deg)")
ap.add_argument("--tol", type=float, default=0.005, help="aligned when |dx|,|dy| < tol (m)")
ap.add_argument("--calib", help="camera.yaml from calibrate_camera.py (replaces --hfov)")
a = ap.parse_args()
K = D = None
if a.calib:
    K, D, csize = load_calib(a.calib)
    print(f"calibration {a.calib}: fx={K[0,0]:.1f} fy={K[1,1]:.1f}, made at {csize}")
bias = [0.0, 0.0]

cap = cv2.VideoCapture(int(a.cam) if a.cam.isdigit() else a.cam)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height_px)
if not cap.isOpened():
    sys.exit(f"cannot open camera {a.cam}")

p = Params()
win = "snack detector"
cv2.namedWindow(win, cv2.WINDOW_NORMAL)
cv2.namedWindow("mask", cv2.WINDOW_NORMAL)
cv2.createTrackbar("thresh", win, int(p.diff_thresh), 100, lambda v: None)
cv2.createTrackbar("roi x0 %", win, int(p.roi[0] * 100), 50, lambda v: None)
cv2.createTrackbar("roi x1 %", win, int(p.roi[2] * 100), 100, lambda v: None)
cv2.createTrackbar("min area %", win, int(p.min_area_frac * 100), 100, lambda v: None)
cv2.createTrackbar("shadow", win, int(p.shadow_margin), 160, lambda v: None)
cv2.createTrackbar("light w %", win, int(p.l_weight * 100), 100, lambda v: None)

while True:
    ok, frame = cap.read()
    if not ok:
        print("frame grab failed"); break
    h, w = frame.shape[:2]
    if K is not None:
        if (w, h) != csize:
            sys.exit(f"camera gives {w}x{h} but calibration was made at {csize[0]}x{csize[1]}")
        fx, fy = K[0, 0], K[1, 1]
    else:
        fx = fy = (w / 2) / math.tan(math.radians(a.hfov) / 2)
    p.diff_thresh = max(1, cv2.getTrackbarPos("thresh", win))
    p.roi = (cv2.getTrackbarPos("roi x0 %", win) / 100, 0.0,
             max(cv2.getTrackbarPos("roi x1 %", win), 51) / 100, 1.0)
    p.min_area_frac = max(1, cv2.getTrackbarPos("min area %", win)) / 100
    p.shadow_margin = float(cv2.getTrackbarPos("shadow", win))
    p.l_weight = max(1, cv2.getTrackbarPos("light w %", win)) / 100

    dets, mask, floor = detect(frame, p, fx, a.height)
    off, aligned = None, False
    if dets:
        off = pixel_to_gripper(dets[0], w, h, fx, fy, a.height, K, D, bias)
        aligned = abs(off[0]) < a.tol and abs(off[1]) < a.tol
    vis = draw(frame, dets, p, off, aligned)
    cv2.putText(vis, f"floor Lab {floor.astype(int).tolist()}  {'(learned)' if p.floor_lab else '(auto)'}"
                     f"   bag {'%.0f px (learned)' % p.bag_area_px if p.bag_area_px else '(from height)'}   bags: {len(dets)}",
                (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
    cv2.imshow(win, vis)
    cv2.imshow("mask", mask)

    k = cv2.waitKey(1) & 0xFF
    if k in (ord("q"), 27):
        break
    if k == ord("t"):
        if dets:
            raw = pixel_to_gripper(dets[0], w, h, fx, fy, a.height, K, D)
            bias[:] = raw; print(f"cup centre taught: bias_x={raw[0]:.4f} bias_y={raw[1]:.4f} m (put in snack_aligner.yaml)")
    if k == ord("b"):
        if len(dets) == 1:
            p.bag_area_px = dets[0].area_px; print(f"bag size learned: {p.bag_area_px:.0f} px")
        else:
            print(f"need exactly ONE bag in view (now {len(dets)})")
    if k == ord("n"):
        p.bag_area_px = 0.0; print("bag size: from --height / --hfov")
    if k == ord("f"):
        p.floor_lab = estimate_floor_lab(frame, p.roi).tolist(); print("floor learned:", p.floor_lab)
    if k == ord("a"):
        p.floor_lab = []; print("floor: auto")
    if k == ord("s"):
        t = time.strftime("%Y%m%d_%H%M%S")
        cv2.imwrite(f"snap_{t}_raw.png", frame); cv2.imwrite(f"snap_{t}_det.png", vis)
        print(f"saved snap_{t}_raw.png / _det.png  (thresh={p.diff_thresh}, roi={p.roi}, floor={p.floor_lab}, "
              f"bag_area_px={p.bag_area_px:.0f}, shadow={p.shadow_margin}, l_weight={p.l_weight})")

cap.release()
cv2.destroyAllWindows()
