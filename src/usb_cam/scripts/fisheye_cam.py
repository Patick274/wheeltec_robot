#!/usr/bin/env python3
"""鱼眼采集+去畸变一体节点: cv2.VideoCapture 替代 usb_cam_node.
实测对比(8MP MJPG): usb_cam_node(ffmpeg软解+raw序列化) ~2.2fps,
cv2.VideoCapture 直采可达 ~10.2fps(相机档位上限).
发布: image_rect(去畸变) + image_raw(可选, 默认开, rviz对比用)."""
import os
import threading
from collections import deque
import rospy
import cv2
import numpy as np
import yaml
from sensor_msgs.msg import CameraInfo, Image
from cv_bridge import CvBridge


class FisheyeCam:
    def __init__(self):
        rospy.init_node('fisheye_cam')
        device = rospy.get_param('~device', '/dev/wheeltec_camera')
        self.w = rospy.get_param('~width', 3264)
        self.h = rospy.get_param('~height', 2448)
        self.out_w = rospy.get_param('~out_width', 1440)
        self.out_h = rospy.get_param('~out_height', 1080)
        self.fov_deg = rospy.get_param('~fov_deg', 110.0)
        self.publish_raw = rospy.get_param('~publish_raw', True)
        self.raw_w = rospy.get_param('~raw_width', 960)
        calib_file = rospy.get_param('~calib_file', '')

        if min(self.w, self.h, self.out_w, self.out_h) <= 0 or not 0 < self.fov_deg < 180:
            raise ValueError('Invalid capture size, output size or horizontal field of view.')
        with open(calib_file, encoding='utf-8') as f:
            d = yaml.safe_load(f)
        K = np.array(d['camera_matrix'], dtype=np.float64).reshape(3, 3)
        self.D = np.array(d['distortion_coefficients'], dtype=np.float64).reshape(4, 1)
        sx = self.w / float(d['image_width'])
        sy = self.h / float(d['image_height'])
        K[0, 0] *= sx
        K[1, 1] *= sy
        K[0, 2] *= sx
        K[1, 2] *= sy
        self.K = K

        fxy = self.out_w / (2.0 * np.tan(np.deg2rad(self.fov_deg) / 2.0))
        new_K = np.array([[fxy, 0.0, self.out_w / 2.0],
                          [0.0, fxy, self.out_h / 2.0],
                          [0.0, 0.0, 1.0]])
        self.map1, self.map2 = cv2.fisheye.initUndistortRectifyMap(
            self.K, self.D, np.eye(3), new_K,
            (self.out_w, self.out_h), cv2.CV_16SC2)

        self.cap = cv2.VideoCapture(device)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter.fourcc('M', 'J', 'P', 'G'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.h)
        if not self.cap.isOpened():
            raise RuntimeError('cannot open %s (busy or missing)' % device)
        aw = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        ah = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        rospy.loginfo('fisheye_cam: capture %dx%d, rect out %dx%d fov=%.0f',
                      aw, ah, self.out_w, self.out_h, self.fov_deg)

        self.bridge = CvBridge()
        self.pub_rect = rospy.Publisher('image_rect', Image, queue_size=2)
        self.pub_info = rospy.Publisher('camera_info', CameraInfo, queue_size=2)
        self.rect_K = new_K.ravel().tolist()
        self.rect_P = np.column_stack((new_K, np.zeros(3))).ravel().tolist()
        self.pub_raw = None
        if self.publish_raw:
            self.pub_raw = rospy.Publisher('image_raw', Image, queue_size=1)
        self.dq = deque(maxlen=1)
        self.stop_ev = threading.Event()
        self.th = threading.Thread(target=self._capture_loop, daemon=True)
        self.th.start()
        rospy.on_shutdown(self._shutdown)

    def _capture_loop(self):
        try:
            while not self.stop_ev.is_set():
                ok, img = self.cap.read()
                if not ok or img is None:
                    rospy.logwarn_throttle(2, 'fisheye_cam: no new frame')
                    self.stop_ev.wait(0.05)
                    continue
                stamp = rospy.Time.now()
                if img.shape[:2] != (self.h, self.w):
                    reason = 'fisheye_cam: received %dx%d, expected %dx%d; check capture mode' % (
                        img.shape[1], img.shape[0], self.w, self.h)
                    rospy.logerr(reason)
                    self.dq.clear()
                    rospy.signal_shutdown(reason)
                    return
                self.dq.append((stamp, img))
        except (cv2.error, OSError) as exc:
            self.dq.clear()
            rospy.signal_shutdown('fisheye_cam: capture failed: %s' % exc)
        finally:
            self.cap.release()

    def _shutdown(self):
        self.stop_ev.set()
        if threading.current_thread() is not self.th:
            self.th.join(timeout=2)

    def run(self):
        while not rospy.is_shutdown():
            try:
                stamp, img = self.dq.pop()
            except IndexError:
                rospy.sleep(0.001)
                continue
            rect = cv2.remap(img, self.map1, self.map2, cv2.INTER_CUBIC,
                             borderMode=cv2.BORDER_CONSTANT)
            msg = self.bridge.cv2_to_imgmsg(rect, encoding='bgr8')
            msg.header.stamp = stamp
            msg.header.frame_id = 'usb_cam'
            self.pub_rect.publish(msg)
            # 仅描述去畸变后的虚拟针孔相机，不能用于原始鱼眼图。
            info = CameraInfo()
            info.header = msg.header
            info.width, info.height = self.out_w, self.out_h
            info.distortion_model = 'plumb_bob'
            info.D = [0.0] * 5
            info.K, info.P = self.rect_K, self.rect_P
            info.R = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
            self.pub_info.publish(info)
            if self.pub_raw is not None:
                if self.raw_w > 0 and self.raw_w < img.shape[1]:
                    raw_h = max(1, int(self.raw_w * img.shape[0] / img.shape[1]))
                    small = cv2.resize(img, (self.raw_w, raw_h), interpolation=cv2.INTER_AREA)
                else:
                    small = img
                raw = self.bridge.cv2_to_imgmsg(small, encoding='bgr8')
                raw.header.stamp = stamp
                raw.header.frame_id = 'usb_cam'
                self.pub_raw.publish(raw)


if __name__ == '__main__':
    FisheyeCam().run()
