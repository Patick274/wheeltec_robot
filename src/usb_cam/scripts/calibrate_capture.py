#!/usr/bin/env python3
"""棋盘格标定图像采集: 空格保存当前帧到 ~/camera_calib_images/, q 退出。
采集建议: 15-30 张, 棋盘覆盖画面中心+四角+四边(鱼眼边缘畸变最强),
每张都倾斜/旋转不同角度。"""
import os
import rospy
import cv2
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

OUT_DIR = os.path.expanduser('~/camera_calib_images')


class Capture:
    def __init__(self):
        rospy.init_node('calibrate_capture')
        os.makedirs(OUT_DIR, exist_ok=True)
        self.bridge = CvBridge()
        self.frame = None
        self.count = len([f for f in os.listdir(OUT_DIR) if f.endswith('.png')])
        self.sub = rospy.Subscriber('image_raw', Image, self.cb, queue_size=1,
                                    buff_size=2 ** 26)

    def cb(self, msg):
        self.frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def run(self):
        cv2.namedWindow('capture', cv2.WINDOW_NORMAL)
        rate = rospy.Rate(20)
        while not rospy.is_shutdown():
            if self.frame is not None:
                disp = cv2.resize(self.frame, (1024, 768))
                cv2.putText(disp, 'saved: %d  [space]=save [q]=quit' % self.count,
                            (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
                cv2.imshow('capture', disp)
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            if key == ord(' ') and self.frame is not None:
                path = os.path.join(OUT_DIR, 'calib_%04d.png' % self.count)
                cv2.imwrite(path, self.frame)
                self.count += 1
                print('saved', path)
            rate.sleep()
        cv2.destroyAllWindows()
        print('total %d images in %s' % (self.count, OUT_DIR))


if __name__ == '__main__':
    Capture().run()
