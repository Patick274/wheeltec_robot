"""Compile/run the actual chassis C++ policy, not a Python reimplementation."""
import pathlib
import os
import shutil
import subprocess
import tempfile
import unittest

BASE = pathlib.Path(__file__).resolve().parents[2] / 'turn_on_wheeltec_robot'


def run_compiler_process(args, **kwargs):
    """保持编译器运行库路径并抑制Windows加载错误弹窗;失败仍明确报错."""
    previous_mode = None
    if os.name == 'nt':
        import ctypes
        kernel = ctypes.WinDLL('kernel32', use_last_error=True)
        kernel.SetErrorMode.argtypes = [ctypes.c_uint]
        kernel.SetErrorMode.restype = ctypes.c_uint
        previous_mode = kernel.SetErrorMode(0x8003)
    try:
        return subprocess.run(args, timeout=20, **kwargs)
    finally:
        if previous_mode is not None:
            kernel.SetErrorMode(previous_mode)


class ChassisGateTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which('g++')
        if not compiler or not (BASE / 'include/lift_motion_gate.h').exists():
            raise unittest.SkipTest('Needs g++ and the sibling turn_on_wheeltec_robot package.')
        cls.temp = tempfile.TemporaryDirectory(dir=os.environ.get('KINCO_TEST_TMPDIR'))
        cls.addClassCleanup(cls.temp.cleanup)
        cls.binary = str(pathlib.Path(cls.temp.name) / 'lift_gate_test.exe')
        cls.process_env = os.environ.copy()
        cls.process_env['PATH'] = str(pathlib.Path(compiler).parent) + os.pathsep + cls.process_env.get('PATH', '')
        # MinGW on Windows cannot reliably open non-ASCII absolute source paths.
        result = run_compiler_process([compiler, '-std=c++11', '-Wall', '-Wextra', '-Werror',
                                 '-I', '../include', 'lift_motion_gate_test.cpp', '-o', cls.binary],
                                cwd=BASE / 'test', capture_output=True, text=True, env=cls.process_env)
        if result.returncode:
            raise RuntimeError('C++ compilation failed (exit={}):\n{}{}'.format(
                result.returncode, result.stdout, result.stderr))

    def run_case(self, name):
        result = run_compiler_process([self.binary, name], capture_output=True, text=True, env=self.process_env)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_wait_for_permit(self): self.run_case('wait_for_permit')
    def test_permit_timeout(self): self.run_case('permit_timeout')
    def test_command_timeout(self): self.run_case('command_timeout')
    def test_feedback_timeout(self): self.run_case('feedback_timeout')
    def test_zero_and_cooldown(self): self.run_case('zero_and_cooldown')
    def test_tiny_command(self): self.run_case('tiny_command')
    def test_invalid_command(self): self.run_case('invalid_command')
    def test_old_process(self): self.run_case('old_process')
    def test_overspeed(self): self.run_case('overspeed')

    def test_short_read_does_not_feed_serial_parser(self):
        cpp = (BASE / 'src/wheeltec_robot.cpp').read_text(encoding='utf-8')
        body = cpp.split('bool turn_on_robot::Get_Sensor_Data_New()', 1)[1]
        before_frame = body.split('Receive_Data.rx[count]', 1)[0]
        self.assertRegex(before_frame, r'if\s*\(Stm32_Serial.read\(.*?\)\s*!=\s*1\)')
        self.assertIn('return false;', before_frame)
    def test_uncommanded_motion(self): self.run_case('uncommanded_motion')

    def test_real_serial_entry_uses_gate_and_independent_queue(self):
        cpp = (BASE / 'src/wheeltec_robot.cpp').read_text(encoding='utf-8')
        callback = cpp.split('void turn_on_robot::Cmd_Vel_Callback', 1)[1].split('void turn_on_robot::Lift_Permit_Callback', 1)[0]
        self.assertIn('lift_gate.command', callback)
        self.assertNotIn('Stm32_Serial.write', callback)
        self.assertIn('lift_gate.output(now)', cpp)
        self.assertIn('new ros::AsyncSpinner(1, &lift_callback_queue)', cpp)
