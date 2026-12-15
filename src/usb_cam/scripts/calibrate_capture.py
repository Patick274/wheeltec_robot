#!/usr/bin/env python3
"""棋盘格标定图像采集: 空格保存当前帧到 ~/camera_calib_images/, q 退出。
采集建议: 15-30 张, 棋盘覆盖画面中心+四角+四边(鱼眼边缘畸变最强),
每张都倾斜/旋转不同角度。"""
import os
import time
import rospy
import cv2
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

OUT_DIR = os.path.expanduser('~/camera_calib_images')


class Capture:
    def __init__(self):
        rospy.init_node('calibrate_capture')
        self.directory = rospy.get_param('~directory', OUT_DIR)
        os.makedirs(self.directory, exist_ok=True)
        self.saved_stamp = None
        self.bridge = CvBridge()
        self.frame = None
        self.count = 0
        self.sub = rospy.Subscriber('image_raw', Image, self.cb, queue_size=1,
                                    buff_size=2 ** 26)

    def cb(self, msg):
        if (msg.width, msg.height) != (3264, 2448) or msg.header.stamp.is_zero():
            rospy.logerr_throttle(2, 'Expected stamped native 3264x2448 image, raw_width:=0')
            return
        stamp = msg.header.stamp.to_nsec()
        if (not 0 <= rospy.Time.now().to_nsec() - stamp <= 500_000_000
                or (self.frame is not None and stamp <= self.frame[0])):
            rospy.logwarn_throttle(2, 'Stale, future or out-of-order capture, skipped')
            return
        self.frame = (stamp, time.monotonic(),
                      self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8'))

    def run(self):
        cv2.namedWindow('capture', cv2.WINDOW_NORMAL)
        rate = rospy.Rate(20)
        while not rospy.is_shutdown():
            sample = self.frame
            if sample is not None:
                stamp, received, image = sample
                disp = cv2.resize(image, (1024, 768))
                cv2.putText(disp, 'saved: %d  [space]=save [q]=quit' % self.count,
                            (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
                cv2.imshow('capture', disp)
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            if key == ord(' ') and sample is not None:
                if (stamp == self.saved_stamp or time.monotonic() - received > 0.5
                        or not 0 <= rospy.Time.now().to_nsec() - stamp <= 500_000_000):
                    rospy.logwarn('Repeated or stale frame, skipped')
                    continue
                path = os.path.join(self.directory, 'calib_%019d.png' % stamp)
                ok, buf = cv2.imencode('.png', image)
                if not ok:
                    raise RuntimeError('PNG encoding failed')
                with open(path, 'xb') as handle:
                    handle.write(buf.tobytes())
                self.saved_stamp = stamp
                self.count += 1
                print('saved', path)
            rate.sleep()
        cv2.destroyAllWindows()
        print('total %d images in %s' % (self.count, self.directory))


if __name__ == '__main__':
    Capture().run()
