import os
from pathlib import Path
import shutil
import tempfile
import unittest
import xml.etree.ElementTree as ET
from test_chassis_gate import run_compiler_process


class GamepadTests(unittest.TestCase):
    def test_standby_reuses_one_controller_and_home_excludes_both(self):
        launch = Path(__file__).resolve().parents[2] / 'all_control_command/launch'
        main = ET.parse(launch / 'start_all.launch')
        group = main.find("group[@if='$(arg keyboard)']")
        self.assertEqual([Path(i.get('file')).name for i in group.findall('include')],
                         ['joy_control.launch', 'keyboard_standby.launch'])
        standby = ET.parse(launch / 'keyboard_standby.launch')
        self.assertEqual([n.get('type') for n in standby.iter('node')], ['combined_keyboard.py'])
        self.assertFalse(list(standby.iter('include')))

    def test_autostart_exposes_only_one_tablet_console(self):
        pkg = Path(__file__).resolve().parents[2] / 'all_control_command'
        wrapper = (pkg / 'scripts/start_joy_robot.sh').read_text(encoding='utf8')
        self.assertIn('exec roslaunch all_control_command start_all_joy.launch web:=true', wrapper)
        for name, default in [('start_all_joy', 'true'), ('start_all', '$(arg keyboard)')]:
            launch = ET.parse(pkg / 'launch' / (name + '.launch'))
            self.assertEqual(launch.find("arg[@name='web']").get('default'), default)
            nodes = launch.findall("node[@type='web_param_server.py']")
            self.assertEqual(len(nodes), 1)
            self.assertEqual(nodes[0].get('if'), '$(arg web)')
            self.assertEqual(nodes[0].get('respawn'), 'true')
            self.assertEqual(nodes[0].find("param[@name='port']").get('value'), '8088')

    def test_gamepad_is_optional_for_robot_preflight(self):
        src = Path(__file__).resolve().parents[2]
        launch = ET.parse(src / 'wheeltec_joy_control/launch/joy_data.launch')
        params = {p.get('name'): p.get('value') for p in launch.findall('.//param')}
        check = (src / 'all_control_command/scripts/robot_preflight.sh').read_text(encoding='utf8')
        self.assertEqual(params['dev'], '/dev/input/wheeltec_gamepad')
        self.assertNotIn(params['dev'], check)
        for required in ('ip link show can0', '/dev/wheeltec_controller', 'devel/setup.bash', 'rosmaster|roslaunch'):
            self.assertIn(required, check)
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
                           'std_msgs/Int8.h', 'std_msgs/Time.h', 'std_msgs/String.h',
                           'std_srvs/SetBool.h', 'std_srvs/Trigger.h'):
                path = Path(tmp) / header
                path.parent.mkdir(exist_ok=True)
                path.touch()
            exe = str(Path(tmp) / 'joy_test.exe')
            env = os.environ.copy()
            env['PATH'] = str(Path(compiler).parent) + os.pathsep + env['PATH']
            result = run_compiler_process([compiler, '-std=c++11', '-pthread', '-I', tmp,
                                           'joy_callbacks.cpp', '-o', exe], cwd=folder,
                                          capture_output=True, env=env)
            self.assertEqual(result.returncode, 0, result.stderr)
            for case in ('ownership', 'nav_takeover', 'edge', 'short', 'nan', 'late', 'reconnect', 'startup',
                         'disable', 'neutral', 'enable_neutral', 'held_enable', 'release',
                         'conflicting', 'disconnect', 'continuous', 'base_disarmed',
                         'both_triggers', 'unused_buttons', 'fixed_diff',
                         'confirm_rejected', 'lb_result', 'lb_link', 'rb_retry',
                         'lb_home', 'home_held', 'home_armed', 'home_interrupt',
                         'home_interrupt_rejected', 'home_interrupt_held', 'home_lost', 'lb_held',
                         'lb_disable_rejected', 'lb_confirm_rejected', 'home_no_zero',
                         'lb_fast', 'lb_cancel', 'lb_wait_loss', 'session', 'feedback_lost',
                         'external_home', 'home_done', 'lb_settling', 'slow_rpc', 'slow_rpc_loss',
                         'slow_rpc_lb'):
                with self.subTest(case=case):
                    result = run_compiler_process([exe, case], env=env)
                    self.assertEqual(result.returncode, 0)
