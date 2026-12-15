import unittest
import sys
from pathlib import Path
import numpy as np
import cv2

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))


class CalibrationTests(unittest.TestCase):
    def test_capture_rejects_old_replayed_and_scaled_input(self):
        import importlib.util
        from types import SimpleNamespace as NS
        from unittest.mock import Mock, patch
        spec = importlib.util.spec_from_file_location('capture', ROOT / 'scripts/calibrate_capture.py')
        module = importlib.util.module_from_spec(spec)
        ros = Mock()
        ros.Time.now.return_value.to_nsec.return_value = 2_000_000_000
        with patch.dict(sys.modules, {'rospy': ros, 'sensor_msgs.msg': Mock(), 'cv_bridge': Mock()}):
            spec.loader.exec_module(module)
        node = module.Capture.__new__(module.Capture)
        node.bridge, node.frame = Mock(), None
        stamp = Mock()
        stamp.is_zero.return_value = False
        msg = NS(width=3264, height=2448, header=NS(stamp=stamp))
        for ns in [1_000_000_000, 2_000_000_001, 1_900_000_000, 1_900_000_000, 1_800_000_000]:
            stamp.to_nsec.return_value = ns
            node.cb(msg)
        msg.width = 960
        stamp.to_nsec.return_value = 2_000_000_000
        node.cb(msg)
        node.bridge.imgmsg_to_cv2.assert_called_once()
        self.assertEqual(node.frame[0], 1_900_000_000)

    def test_no_implicit_map_pose(self):
        import xml.etree.ElementTree as ET
        for path in ['wheeltec_cam.launch','fisheye_rectify.launch']:
            launch = ET.parse(ROOT / 'launch' / path)
            self.assertFalse(any('map usb_cam' in n.get('args','') for n in launch.iter('node')))

    def test_native_capture_launch(self):
        import xml.etree.ElementTree as ET
        src = ROOT / 'launch' / 'calibration_capture.launch'
        self.assertTrue(src.exists())
        tree = ET.parse(src)
        self.assertEqual(tree.find("include/arg[@name='raw_width']").get("value"), "0")
        self.assertEqual(tree.find('node').get('ns'), 'usb_cam')

    def test_known_fisheye_and_measured_frame(self):
        import calibrate_fisheye as fit
        k = np.array([[400.,0,640.],[0,400.,480.],[0,0,1.]])
        d = np.array([0.01,-0.002,0.,0.])
        board = fit.grid(6,9,0.04)
        observations = []
        rng = np.random.default_rng(2)
        for _ in range(20):
            r = rng.uniform(-0.5,0.5,3)
            t = rng.uniform([-.55,-.35,.45],[.18,.12,.88])
            pts = cv2.fisheye.projectPoints(board,r,t,k,d)[0]
            observations.append(pts)
        report = fit.solve(board, observations, (1280,960))
        self.assertEqual(len(report['validation_px']), 4)
        self.assertLess(max(report['validation_px']), 0.1)
        self.assertAlmostEqual(report['camera_matrix'][0], 400., places=1)
        pose, error = fit.pose(board, observations[-1], k, d)
        R = cv2.Rodrigues(r)[0]
        self.assertLess(error, 0.001)
        np.testing.assert_allclose(pose[:3,:3], R.T, atol=1e-5)
        np.testing.assert_allclose(pose[:3,3], -R.T@t, atol=1e-5)
        pairs = dict(xyz_m=board.reshape(-1,3).tolist(), uv_px=observations[-1].reshape(-1,2).tolist(),
                     size=[1280,960], parent='camera_mount')
        measured = fit.mount(pairs, report)
        self.assertLess(measured['reprojection_px'], 0.1)
        self.assertEqual(measured['mount_tf'].split()[-1], 'camera_mount')
        with self.assertRaises(ValueError):
            fit.mount(dict(pairs, parent='map'), report)
        with self.assertRaises(ValueError):
            fit.solve(board, observations[:5], (1280,960))
