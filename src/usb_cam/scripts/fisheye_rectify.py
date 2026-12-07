#!/usr/bin/env python3
import os
import rospy
import cv2
import numpy as np
import yaml
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class FisheyeRectify:
    def __init__(self):
        rospy.init_node('fisheye_rectify')
        self.calib_file = rospy.get_param('~calib_file', '')
        self.out_w = rospy.get_param('~out_width', 1600)
        self.out_h = rospy.get_param('~out_height', 1200)
        self.balance = None
        self.fov_deg = rospy.get_param('~fov_deg', 110.0)
        self.output_topic = rospy.get_param('~output_topic', 'image_rect')

        K, D, self.calib_w, self.calib_h = self._load_calib(self.calib_file)
        self.K, self.D = K, D
        self.map1 = None
        self.map2 = None
        self.frame_size = None

        self.bridge = CvBridge()
        self.pub = rospy.Publisher(self.output_topic, Image, queue_size=2)
        self.sub = rospy.Subscriber('image_raw', Image, self.cb, queue_size=1,
                                    buff_size=2 ** 26)
        rospy.loginfo('fisheye_rectify ready, out=%dx%d fov_deg=%.0f',
                      self.out_w, self.out_h, self.fov_deg)

    @staticmethod
    def _load_calib(path):
        if not path or not os.path.exists(path):
            raise RuntimeError('calib_file not found: %s' % path)
        with open(path) as f:
            d = yaml.safe_load(f)
        K = np.array(d['camera_matrix'], dtype=np.float64).reshape(3, 3)
        D = np.array(d['distortion_coefficients'], dtype=np.float64).reshape(4, 1)
        return K, D, int(d['image_width']), int(d['image_height'])

    def _build_maps(self, in_w, in_h):
        sx = in_w / float(self.calib_w)
        sy = in_h / float(self.calib_h)
        K = self.K.copy()
        K[0, 0] *= sx
        K[1, 1] *= sy
        K[0, 2] *= sx
        K[1, 2] *= sy
        # 手动构造输出针孔相机: 水平视野角 fov_deg 限制边缘无限拉伸
        fxy = self.out_w / (2.0 * np.tan(np.deg2rad(self.fov_deg) / 2.0))
        new_K = np.array([[fxy, 0.0, self.out_w / 2.0],
                          [0.0, fxy, self.out_h / 2.0],
                          [0.0, 0.0, 1.0]])
        self.map1, self.map2 = cv2.fisheye.initUndistortRectifyMap(
            K, self.D, np.eye(3), new_K,
            (self.out_w, self.out_h), cv2.CV_16SC2)

    def cb(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        h, w = img.shape[:2]
        if self.frame_size != (w, h):
            self._build_maps(w, h)
            self.frame_size = (w, h)
            rospy.loginfo('maps built for input %dx%d', w, h)
        rect = cv2.remap(img, self.map1, self.map2, cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_CONSTANT)
        out = self.bridge.cv2_to_imgmsg(rect, encoding='bgr8')
        out.header = msg.header
        self.pub.publish(out)


if __name__ == '__main__':
    FisheyeRectify()
    rospy.spin()
