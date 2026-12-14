import os
from pathlib import Path
import shutil
import tempfile
import unittest
import xml.etree.ElementTree as ET
from test_chassis_gate import run_compiler_process


class GamepadTests(unittest.TestCase):
    def test_driver_and_preflight_use_same_gamepad(self):
        src = Path(__file__).resolve().parents[2]
        launch = ET.parse(src / 'wheeltec_joy_control/launch/joy_data.launch')
        params = {p.get('name'): p.get('value') for p in launch.findall('.//param')}
        check = (src / 'all_control_command/scripts/robot_preflight.sh').read_text(encoding='utf8')
        self.assertIn(params['dev'], check)
        self.assertNotIn('/dev/input/js*', check)
        self.assertEqual(params.get('default_trig_val'), 'true')

    def test_disconnect_preserves_layout_for_other_joy_consumers(self):
        src = Path(__file__).resolve().parents[2]
        code = (src / 'wheeltec_joy_control/src/joy_node.cpp').read_text(encoding='utf8')
        disconnect = code.split('End of joystick open loop.', 1)[1]
        self.assertNotIn('pub_.publish(sensor_msgs::Joy());', disconnect)
        self.assertIn('joy_msg.header.stamp = ros::Time(0)', disconnect)
        self.assertIn('joy_msg.axes.begin()', disconnect)
        self.assertIn('joy_msg.buttons.begin()', disconnect)

    def test_production_callbacks(self):
        compiler = shutil.which('g++')
        folder = Path(__file__).resolve().parents[2] / 'wheeltec_joy_control/test'
        if not compiler or not folder.exists():
            self.skipTest('Needs g++ and wheeltec_joy.')
        with tempfile.TemporaryDirectory() as tmp:
            for header in ('ros/ros.h', 'geometry_msgs/Twist.h', 'sensor_msgs/Joy.h',
                           'std_msgs/Int8.h', 'std_srvs/SetBool.h', 'std_srvs/Trigger.h'):
                path = Path(tmp) / header
                path.parent.mkdir(exist_ok=True)
                path.touch()
            exe = str(Path(tmp) / 'joy_test.exe')
            env = os.environ.copy()
            env['PATH'] = str(Path(compiler).parent) + os.pathsep + env['PATH']
            result = run_compiler_process([compiler, '-std=c++11', '-I', tmp,
                                           'joy_callbacks.cpp', '-o', exe], cwd=folder,
                                          capture_output=True, env=env)
            self.assertEqual(result.returncode, 0, result.stderr)
            for case in ('edge', 'short', 'nan', 'late', 'reconnect', 'startup', 'halt', 'neutral',
                         'enable_neutral', 'held_enable', 'release', 'conflicting', 'disconnect'):
                with self.subTest(case=case):
                    result = run_compiler_process([exe, case], env=env)
                    self.assertEqual(result.returncode, 0)
