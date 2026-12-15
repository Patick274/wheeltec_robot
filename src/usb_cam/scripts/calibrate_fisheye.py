#!/usr/bin/env python3
"""离线鱼眼标定。默认输出候选文件，绝不覆盖原标定。"""
import argparse
from pathlib import Path
import math

import cv2
import numpy as np
import yaml


def grid(rows, cols, square):
    if min(rows, cols) < 3 or not 0 < square < math.inf:
        raise ValueError('Invalid board or square size')
    obj = np.zeros((rows*cols, 1, 3), np.float64)
    obj[:, 0, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square
    return obj


def pose(obj, pixels, k, d):
    """T_parent_optical from surveyed 3D points and raw fisheye pixel pairs."""
    rays = cv2.fisheye.undistortPoints(pixels, k, d)
    ok, rv, tv = cv2.solvePnP(obj, rays, np.eye(3), None)
    if not ok:
        raise ValueError('Pose solve failed')
    rot = cv2.Rodrigues(rv)[0]
    if np.any((obj.reshape(-1, 3) @ rot.T + tv.reshape(3))[:, 2] <= 0):
        raise ValueError('Points behind camera')
    reproj = cv2.fisheye.projectPoints(obj, rv, tv, k, d)[0]
    error = np.sqrt(np.mean(np.sum((reproj-pixels)**2, axis=-1)))
    result = np.eye(4)
    result[:3, :3] = rot.T
    result[:3, 3] = (-rot.T @ tv).ravel()
    if not np.isfinite(result).all() or not np.isfinite(error):
        raise ValueError('Invalid pose')
    return result, float(error)


def solve(board, observations, size):
    if len(observations) < 15:
        raise ValueError('Need at least 15 distinct usable views')
    train = [pts for i, pts in enumerate(observations) if i % 5]
    flags = (cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW |
             cv2.fisheye.CALIB_CHECK_COND)
    # 以短边覆盖约 180° 的等距模型作迭代初值，不固定焦距和主点。
    f = min(size) / math.pi
    seed = np.array([[f, 0., size[0]/2], [0., f, size[1]/2], [0., 0., 1.]])
    flags |= cv2.fisheye.CALIB_USE_INTRINSIC_GUESS
    rms, k, d, _, _ = cv2.fisheye.calibrate(
        [board]*len(train), train, size, seed, np.zeros((4, 1)), flags=flags,
        criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-7))
    if (not np.isfinite(k).all() or not np.isfinite(d).all() or not math.isfinite(rms)
            or min(k[0,0], k[1,1]) <= 0 or not 0 < k[0,2] < size[0] or not 0 < k[1,2] < size[1]):
        raise ValueError('Invalid intrinsics')
    validation = [pose(board, pts, k, d)[1] for pts in observations[::5]]
    return dict(image_width=size[0], image_height=size[1], camera_matrix=k.ravel().tolist(),
                distortion_coefficients=d.ravel().tolist(), train_rms_px=float(rms),
                train_count=len(train), validation_px=validation)


def mount(pairs, cfg):
    # 3D 以安装件为参考，单位 m。2D 必须来自同一张未缩放的鱼眼原图。
    obj = np.asarray(pairs['xyz_m'], np.float64).reshape(-1, 1, 3)
    pixels = np.asarray(pairs['uv_px'], np.float64).reshape(-1, 1, 2)
    size = [cfg['image_width'], cfg['image_height']]
    if (pairs['size'] != size or len(obj) != len(pixels) or len(obj) < 6
            or not np.isfinite(obj).all() or not np.isfinite(pixels).all()
            or np.any(pixels < 0) or np.any(pixels >= size)
            or np.linalg.matrix_rank(obj[:, 0] - obj[0, 0]) < 2):
        raise ValueError('Check measured points and native image size')
    frame = pairs['parent']
    if not frame or frame in ('map', 'odom', 'usb_cam') or not frame.replace('_','').isalnum():
        raise ValueError('Expected a rigid parent link')
    k = np.array(cfg['camera_matrix'], np.float64).reshape(3,3)
    d = np.array(cfg['distortion_coefficients'], np.float64)
    tf, rms = pose(obj, pixels, k, d)
    rv = cv2.Rodrigues(tf[:3,:3])[0].ravel()
    angle = np.linalg.norm(rv)
    xyz = rv * (math.sin(angle/2)/angle if angle else 0.5)
    values = [*tf[:3,3], *xyz, math.cos(angle/2)]
    return dict(parent=frame, T_parent_optical=tf.tolist(), reprojection_px=rms,
                mount_tf=' '.join('%.10g'%v for v in values)+' '+frame)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('rows', type=int, nargs='?', default=6)
    parser.add_argument('cols', type=int, nargs='?', default=9)
    parser.add_argument('--images', type=Path, default=Path.home()/'camera_calib_images')
    parser.add_argument('--out', type=Path)
    parser.add_argument('--pairs', type=Path, help='Surveyed XYZ and raw pixels YAML')
    parser.add_argument('--intrinsics', type=Path, help='Reviewed intrinsic YAML for --pairs')
    args = parser.parse_args()
    if args.pairs:
        if not args.intrinsics:
            parser.error('--pairs needs --intrinsics')
        report = mount(yaml.safe_load(args.pairs.read_bytes()), yaml.safe_load(args.intrinsics.read_bytes()))
        target = args.out or args.pairs.with_suffix('.pose.yaml')
    else:
        board = grid(args.rows, args.cols, 1.0)
        size = None
        views, names = [], []
        for path in sorted(args.images.glob('*.png')):
            gray = cv2.imdecode(np.fromfile(str(path), np.uint8), cv2.IMREAD_GRAYSCALE)
            if gray is None:
                raise ValueError('Unreadable image: '+str(path))
            if size is None:
                size = gray.shape[::-1]
            if gray.shape[::-1] != size:
                raise ValueError('Mixed resolutions: '+str(path))
            found, points = cv2.findChessboardCorners(gray, (args.cols, args.rows))
            if not found:
                print('Skipped: no board', path.name)
                continue
            cv2.cornerSubPix(gray, points, (5,5), (-1,-1),
                             (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 40, 0.01))
            if any(np.mean(np.linalg.norm(points-v, axis=2)) < 2 for v in views):
                print('Skipped: duplicate view', path.name)
                continue
            views.append(points.astype(np.float64))
            names.append(path.name)
        report = solve(board, views, size)
        report.update(views=names, validation_files=names[::5])
        target = args.out or args.images/'candidate.yaml'
    with target.open('x', encoding='utf8') as f:
        yaml.safe_dump(report, f, sort_keys=False)
    print(target, report)


if __name__ == '__main__':
    main()