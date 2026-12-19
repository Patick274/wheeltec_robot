"""Exercise child traces without importing rospy, CAN or the robot launch file."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

import test_ros_wiring as wiring


class ExitEvidence(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.log = Path(folder.name) / 'phm_lift' / 'exit.jsonl'
        self.env = dict(os.environ, ROS_LOG_DIR=folder.name, PYTHONPATH=str(wiring.ROOT / 'src'))
        self.wrapper = wiring.ROOT / 'scripts/lift_watch.py'
        self.prefix = 'from kinco_lift.exit_trace import run_traced\ndef main():\n    '

    def rows(self):
        return [json.loads(line) for line in self.log.read_text(encoding='utf8').splitlines()]

    def test_child_exception_system_exit_and_normal_return(self):
        for instruction, code in [('pass', 0), ('raise ValueError("runtime")', 1), ('raise SystemExit(9)', 9)]:
            with self.subTest(instruction=instruction):
                result = subprocess.run([sys.executable, '-c', self.prefix + instruction + '\nrun_traced(main)'],
                                        env=self.env, capture_output=True, timeout=10)
                self.assertEqual(result.returncode, code, result.stderr)
                row = self.rows()[-1]
                self.assertEqual(row['code'], code)
                if code:
                    self.assertIn(instruction.split()[1].split('(')[0], row['traceback'])
                else:
                    self.assertEqual(row['event'], 'python_return')

    def test_required_launch_prefix_and_install(self):
        node = ET.parse(wiring.ROOT / 'launch/lift.launch').find('node')
        self.assertEqual(node.get('required'), 'true')
        self.assertEqual(node.get('type'), 'lift_node.py')
        self.assertIn('scripts/lift_watch.py', node.get('launch-prefix'))
        self.assertIn('install(FILES scripts/lift_watch.py', (wiring.ROOT/'CMakeLists.txt').read_text(encoding='utf8'))

    def test_waitpid_exit_and_signal_encoding_with_stub(self):
        watch = wiring.load_script('lift_watch')
        for status, sig, code in ((256, None, 1), (9, 9, None)):
            child = Mock(pid=123)
            with patch.object(watch, 'signal') as signals, patch.object(watch, 'os') as system, \
                    patch.object(watch.subprocess, 'Popen', return_value=child), patch.object(watch, 'record') as log:
                signals.SIGKILL = 9
                system.waitpid.return_value = (123, status)
                system.WIFSIGNALED.return_value = sig is not None
                system.WTERMSIG.return_value = sig
                system.WEXITSTATUS.return_value = code
                self.assertEqual(watch.watch(['fake']), code)
                log.assert_called_with('waitpid', child=123, wstatus=status, signal=sig, code=code)
                self.assertEqual(system.kill.called, bool(sig))

    @unittest.skipUnless(os.name == 'posix', 'Requires POSIX waitpid and signals')
    def test_linux_wrapper_observes_direct_exit_and_sigkill(self):
        for cmd, code in [('os._exit(1)', 1), ('os.kill(os.getpid(), 9)', -9)]:
            result = subprocess.run([sys.executable, str(self.wrapper), sys.executable, '-c', 'import os; '+cmd],
                                    env=self.env, capture_output=True, timeout=10)
            self.assertEqual(result.returncode, code, result.stderr)
            row = self.rows()[-1]
            self.assertEqual(row['event'], 'waitpid')
            self.assertEqual(row['signal'], 9 if code < 0 else None)
            self.assertEqual(row['code'], None if code < 0 else 1)
