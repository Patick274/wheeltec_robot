#!/usr/bin/env python3
"""鱼眼离线标定: 读 ~/camera_calib_images/*.png 棋盘格图(9x6 内角点),
跑 cv2.fisheye.calibrate, 输出 usb_cam/config/fisheye_cam.yaml + 重投影误差。
用法: rosrun usb_cam calibrate_fisheye.py [rows cols]
默认 9x6 内角点; 格子边长不重要(只算内参), 但需统一。"""
import os
import sys
import glob
import cv2
import numpy as np
import yaml

CALIB_DIR = os.path.expanduser('~/camera_calib_images')
OUT_YAML = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        '..', 'config', 'fisheye_cam.yaml')

rows, cols = 6, 9
if len(sys.argv) >= 3:
    rows, cols = int(sys.argv[1]), int(sys.argv[2])

pattern = (cols, rows)
objp = np.zeros((rows * cols, 3), np.float32)
objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)

objpoints, imgpoints = [], []
img_size = None
files = sorted(glob.glob(os.path.join(CALIB_DIR, '*.png')))
print('found %d images' % len(files))
for f in files:
    img = cv2.imread(f)
    if img is None:
        continue
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    if img_size is None:
        img_size = (gray.shape[1], gray.shape[0])
    ok, corners = cv2.findChessboardCorners(gray, pattern,
                                            cv2.CALIB_CB_ADAPTIVE_THRESH |
                                            cv2.CALIB_CB_FAST_CHECK)
    if not ok:
        print('  skip (no board):', os.path.basename(f))
        continue
    cv2.cornerSubPix(gray, corners, (3, 3), (-1, -1),
                     (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, 0.1))
    objpoints.append(objp)
    imgpoints.append(corners)
    print('  ok:', os.path.basename(f))

if len(objpoints) < 10:
    raise SystemExit('only %d valid images, need >=10' % len(objpoints))

objpoints = np.array(objpoints, dtype=np.float64).reshape(-1, 1, rows * cols, 3)
imgpoints = np.array(imgpoints, dtype=np.float64).reshape(-1, 1, rows * cols, 2)

K = np.eye(3, dtype=np.float64)
D = np.zeros((4, 1), dtype=np.float64)
flags = (cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC)
rms, K, D, rvecs, tvecs = cv2.fisheye.calibrate(
    objpoints, imgpoints, img_size, K, D, None, None,
    flags, (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-6))

print('\nRMS reprojection error: %.3f px (合格 <1.5)' % rms)
print('K =\n', K)
print('D =\n', D.ravel())

data = {
    'image_width': img_size[0],
    'image_height': img_size[1],
    'camera_matrix': K.ravel().tolist(),
    'distortion_coefficients': D.ravel().tolist(),
}
with open(OUT_YAML, 'w') as f:
    f.write('# cv2.fisheye.calibrate 输出, 图像 %dx%d\n' % img_size)
    yaml.safe_dump(data, f)
print('\nwrote', OUT_YAML)
