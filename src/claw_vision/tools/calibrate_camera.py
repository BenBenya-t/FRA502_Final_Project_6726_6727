#!/usr/bin/env python3
"""Camera calibration with a printed chessboard (OpenCV, no ROS needed, works on Windows).

  py tools\\calibrate_camera.py                      # live: webcam 0, board 9x6 inner corners, 25 mm squares
  py tools\\calibrate_camera.py --cam 1 --square 24.8  # measure your printed square with the caliper!
  py tools\\calibrate_camera.py --folder calib_imgs --square 20   # again from the saved images

Live keys:  SPACE = take this view (only when the board is found - corners drawn in colour)
            c     = calibrate with the views taken so far (need >= 12, best 20-25)
            q/ESC = quit
Take views with the board at different positions (centre, corners, edges of the image),
tilted (up to ~40 deg) and at different distances. Keep it flat and still.

Output: camera.yaml (ROS camera_info format: usb_cam camera_info_url / snack_aligner / live_test --calib)
"""
import argparse
import glob
import math
import os
import sys
import time

import cv2
import numpy as np


def find_corners(gray, pattern):
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
    ok, corners = cv2.findChessboardCorners(gray, pattern, flags)
    if not ok:
        return None
    term = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.001)
    return cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), term)


FULL_MODEL = False   # set by --full-model
FIX_CENTER = False   # set by --fix-center


def calibrate(corner_list, image_size, pattern, square_m):
    objp = np.zeros((pattern[0] * pattern[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:pattern[0], 0:pattern[1]].T.reshape(-1, 2) * square_m
    obj = [objp] * len(corner_list)
    # k3 off by default: with few views near the image corners it over-fits and wrecks the edges
    # webcams: no lens tilt (tangential ~ 0); k3 only with views in every image corner
    flags = 0 if FULL_MODEL else (cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST)
    K0 = None
    if FIX_CENTER:   # principal point pinned to the image centre
        w, h = image_size
        K0 = np.array([[w, 0, w / 2], [0, w, h / 2], [0, 0, 1]], np.float64)
        flags |= cv2.CALIB_FIX_PRINCIPAL_POINT | cv2.CALIB_USE_INTRINSIC_GUESS
    rms, K, D, rv, tv = cv2.calibrateCamera(obj, corner_list, image_size, K0, None, flags=flags)
    errs = []
    for o, c, r, t in zip(obj, corner_list, rv, tv):
        proj, _ = cv2.projectPoints(o, r, t, K, D)
        errs.append(float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - c.reshape(-1, 2)) ** 2, axis=1)))))
    worst = np.argsort(errs)[::-1][:3]
    print("worst views (index: rms px):", ", ".join(f"{i}: {errs[i]:.2f}" for i in worst))
    return rms, K, D.reshape(-1)[:5]


def coverage(corner_list, size):
    """Share of the image (in a 4x4 grid) that had board corners - edges matter for distortion."""
    w, h = size
    grid = np.zeros((4, 4), bool)
    for c in corner_list:
        for x, y in c.reshape(-1, 2):
            grid[min(int(y / h * 4), 3), min(int(x / w * 4), 3)] = True
    return grid


def write_yaml(path, K, D, size, name="claw_camera"):
    w, h = size
    P = np.hstack([K, np.zeros((3, 1))])
    fmt = lambda a: "[" + ", ".join(f"{v:.6f}" for v in np.asarray(a).reshape(-1)) + "]"
    with open(path, "w") as f:
        f.write(f"image_width: {w}\nimage_height: {h}\ncamera_name: {name}\n"
                f"camera_matrix:\n  rows: 3\n  cols: 3\n  data: {fmt(K)}\n"
                f"distortion_model: plumb_bob\n"
                f"distortion_coefficients:\n  rows: 1\n  cols: 5\n  data: {fmt(D)}\n"
                f"rectification_matrix:\n  rows: 3\n  cols: 3\n  data: {fmt(np.eye(3))}\n"
                f"projection_matrix:\n  rows: 3\n  cols: 4\n  data: {fmt(P)}\n")


def report(rms, K, D, size, out):
    w, h = size
    hfov = math.degrees(2 * math.atan(w / 2 / K[0, 0]))
    vfov = math.degrees(2 * math.atan(h / 2 / K[1, 1]))
    print(f"\nRMS reprojection error: {rms:.3f} px   (good < 0.5, ok < 1.0)")
    print(f"fx={K[0,0]:.1f} fy={K[1,1]:.1f} cx={K[0,2]:.1f} cy={K[1,2]:.1f}  (image {w}x{h})")
    print(f"horizontal FOV {hfov:.1f} deg, vertical FOV {vfov:.1f} deg")
    print(f"distortion k1 k2 p1 p2 k3 = {np.round(D, 4).tolist()}")
    off = math.hypot(K[0, 2] - w / 2, K[1, 2] - h / 2)
    if off > 0.08 * w:
        print(f"WARNING: principal point is {off:.0f} px from the image centre - add views near the image "
              f"edges/corners, or run again with --fix-center")
    print(f"saved {out}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cam", default="0")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height-px", type=int, default=720)
    ap.add_argument("--cols", type=int, default=9, help="inner corners per row")
    ap.add_argument("--rows", type=int, default=6, help="inner corners per column")
    ap.add_argument("--square", type=float, default=25.0, help="square size in mm (measure the print)")
    ap.add_argument("--folder", help="calibrate from the images in this folder")
    ap.add_argument("--out", default="camera.yaml")
    ap.add_argument("--full-model", action="store_true", help="also fit k3 + tangential (only with views in all image corners)")
    ap.add_argument("--fix-center", action="store_true", help="pin the principal point to the image centre")
    a = ap.parse_args()
    global FULL_MODEL, FIX_CENTER
    FULL_MODEL, FIX_CENTER = a.full_model, a.fix_center
    pattern = (a.cols, a.rows)

    if a.folder:
        corners, size = [], None
        for fn in sorted(glob.glob(os.path.join(a.folder, "*.png")) + glob.glob(os.path.join(a.folder, "*.jpg"))):
            g = cv2.imread(fn, cv2.IMREAD_GRAYSCALE)
            c = find_corners(g, pattern)
            print(f"{os.path.basename(fn)}: {'ok' if c is not None else 'board not found'}")
            if c is not None:
                corners.append(c); size = g.shape[::-1]
        if len(corners) < 8:
            sys.exit(f"only {len(corners)} usable images - need at least 8 (best 20+)")
        rms, K, D = calibrate(corners, size, pattern, a.square / 1000)
        write_yaml(a.out, K, D, size); report(rms, K, D, size, a.out)
        g = coverage(corners, size)
        print(f"coverage of the image (4x4 cells with corners): {g.sum()}/16")
        print("\n".join("  " + " ".join("#" if v else "." for v in row) for row in g))
        last = cv2.imread(fn)
        if last is not None:
            cv2.imwrite("undistorted_check.png", cv2.undistort(last, K, D))
            print("saved undistorted_check.png (straight lines should look straight)")
        return

    cap = cv2.VideoCapture(int(a.cam) if a.cam.isdigit() else a.cam)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height_px)
    if not cap.isOpened():
        sys.exit(f"cannot open camera {a.cam}")
    os.makedirs("calib_imgs", exist_ok=True)
    corners_all, size = [], None
    cover = None
    while True:
        ok, frame = cap.read()
        if not ok:
            print("frame grab failed"); break
        size = frame.shape[1::-1]
        if cover is None:
            cover = np.zeros(frame.shape[:2], np.uint8)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        small = cv2.resize(gray, None, fx=0.5, fy=0.5)          # fast detection preview
        c = find_corners(small, pattern)
        vis = frame.copy()
        tint = np.zeros_like(vis); tint[cover > 0] = (0, 90, 0)     # areas already covered
        vis = cv2.addWeighted(vis, 1.0, tint, 0.5, 0)
        if c is not None:
            cv2.drawChessboardCorners(vis, pattern, c * 2, True)
        cv2.putText(vis, f"views: {len(corners_all)}   SPACE take  c calibrate  q quit", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4)
        cv2.putText(vis, f"views: {len(corners_all)}   SPACE take  c calibrate  q quit", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        cv2.imshow("calibrate", vis)
        k = cv2.waitKey(1) & 0xFF
        if k in (ord("q"), 27):
            break
        if k == ord(" "):
            full = find_corners(gray, pattern)
            if full is None:
                print("board not found in full-res image - hold still and try again")
                continue
            corners_all.append(full)
            cv2.fillConvexPoly(cover, cv2.convexHull(full.astype(np.int32)), 255)
            fn = f"calib_imgs/view_{time.strftime('%H%M%S')}_{len(corners_all):02d}.png"
            cv2.imwrite(fn, frame)
            print(f"view {len(corners_all)} saved ({fn})")
        if k == ord("c"):
            if len(corners_all) < 12:
                print(f"need >= 12 views (have {len(corners_all)})"); continue
            rms, K, D = calibrate(corners_all, size, pattern, a.square / 1000)
            write_yaml(a.out, K, D, size); report(rms, K, D, size, a.out)
            g = coverage(corners_all, size)
            print(f"coverage of the image (4x4 cells with corners): {g.sum()}/16")
            print("\n".join("  " + " ".join("#" if v else "." for v in row) for row in g))
            und = cv2.undistort(frame, K, D)
            cv2.imshow("undistorted (straight lines should look straight)", und)
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
