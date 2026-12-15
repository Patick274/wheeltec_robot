"""Exercise actual capture and remap loops without camera or ROS."""
import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np


class CameraTests(unittest.TestCase):
    def setUp(self):
        package = Path(__file__).resolve().parents[1]
        self.ros = Mock()
        self.params = {'~width': 64, '~height': 48, '~out_width': 32, '~out_height': 24,
                       '~calib_file': str(package / 'config/fisheye_cam.yaml')}
        self.ros.get_param.side_effect = lambda key, default: self.params.get(key, default)
        self.ros.Publisher.side_effect = lambda *a, **kw: Mock()
        modules = {'rospy': self.ros, 'sensor_msgs.msg': Mock(), 'cv_bridge': Mock()}
        spec = importlib.util.spec_from_file_location('camera', package / 'scripts/fisheye_cam.py')
        self.module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, modules):
            spec.loader.exec_module(self.module)
        self.cap = Mock()
        self.cap.get.side_effect = lambda key: 64 if key == cv2.CAP_PROP_FRAME_WIDTH else 48
        with patch.object(cv2, 'VideoCapture', return_value=self.cap), patch.object(
                self.module.threading, 'Thread'):
            self.node = self.module.FisheyeCam()
        self.node.bridge.cv2_to_imgmsg.side_effect = lambda *a, **kw: types.SimpleNamespace(
            header=types.SimpleNamespace())

    def capture_one(self, width):
        def read():
            self.node.stop_ev.set()
            return True, np.zeros((48, width, 3), dtype=np.uint8)
        self.cap.read.side_effect = read
        self.ros.Time.now.return_value = 17
        self.node._capture_loop()
        self.ros.Time.now.return_value = 23
        self.ros.is_shutdown.side_effect = [False, False, False, True]
        self.node.run()

    def test_one_frame_one_publish_with_capture_stamp(self):
        self.capture_one(64)
        for pub in (self.node.pub_rect, self.node.pub_raw):
            pub.publish.assert_called_once()
            self.assertEqual(pub.publish.call_args.args[0].header.stamp, 17)
        self.cap.release.assert_called_once()

    def test_rect_info_matches_image_and_projection(self):
        self.capture_one(64)
        info = self.node.pub_info.publish.call_args.args[0]
        self.assertEqual((info.width, info.height, info.header.stamp), (32, 24, 17))
        self.assertEqual(info.header.frame_id, 'usb_cam')
        self.assertAlmostEqual(info.P[0], 11.20332, places=4)
        self.assertEqual(info.P[2], 16)
        self.assertEqual(info.P[6], 12)
        self.assertEqual(sum(abs(v) for v in info.D), 0)

    def test_capture_error_shuts_down_instead_of_leaving_an_idle_node(self):
        self.cap.read.side_effect = cv2.error('read failed')
        self.node._capture_loop()
        self.ros.signal_shutdown.assert_called_once()
        self.cap.release.assert_called_once()

    def test_unexpected_capture_size_not_remapped(self):
        self.capture_one(80)
        self.node.pub_rect.publish.assert_not_called()
        self.node.pub_raw.publish.assert_not_called()
        self.ros.signal_shutdown.assert_called_once()
