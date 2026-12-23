"""CAN异常恢复回归：内存CAN、ROS桩、socket桩，不接真实总线。"""
import errno
import time
import unittest
from unittest.mock import Mock, patch

import test_ros_wiring as wiring
from kinco_lift.canopen import CanError, SdoAbort, SocketCan


def motion_writes(frames):
    return [(int.from_bytes(data[1:3], 'little'), int.from_bytes(data[4:], 'little', signed=True))
            for can_id, data, rtr in frames if can_id == 0x601 and not rtr and data[0] in (0x23, 0x2b, 0x2f)]


class CanRecoveryTests(unittest.TestCase):
    setUp = wiring.NodeWiringTests.setUp
    tearDown = wiring.NodeWiringTests.tearDown

    def trigger_loss(self):
        n = self.node
        old = n.axis.sdo
        bus = old.transport
        original = bus.send
        # 直接注入USB TX失败，此时旧驱动可能保留上次目标。
        bus.send = Mock(side_effect=OSError(errno.EPIPE, 'Tx URB aborted'))
        n.poll_once()
        self.assertTrue(old.poisoned and old.reconnectable)
        self.assertIn('Tx URB aborted', old.poison_reason)
        return old, bus, original

    def reconnect(self, bus, original):
        bus.send = original
        self.node.can_retry_at = time.monotonic() - .1
        self.node.poll_once()

    def test_link_loss_retries_and_rebinds_without_replaying_motion(self):
        n = self.node
        self.assertTrue(n.prepare_manual(None).success)
        n.keyboard_cb(wiring.Message(0))
        n.keyboard_cb(wiring.Message(1))
        self.assertTrue(n.axis.sdo.transport.enabled)
        # 模拟实际驱动未及时响应节点保护，验证恢复通信后的停车策略。
        n.axis.sdo.transport.od[(0x6007, 0)][2] = 0
        old_session = n.session_id
        with patch.dict(n.poll_once.__func__.__globals__, {'record': Mock()}):
            old, bus, original = self.trigger_loss()
            self.assertFalse(n.axis.status()['connected'])
            self.assertIsNone(n.axis.status()['drive_enabled'])
            self.assertFalse(n.axis.status()['feedback_valid'])
            self.assertTrue(n.axis.latched)
            self.assertFalse(n.axis.armed)
            self.assertFalse(n.axis.frame_confirmed)
            calls = bus.send.call_count
            for _ in range(5):
                n.poll_once()
            self.assertEqual(bus.send.call_count, calls)
            self.assertEqual(n.can_recovery_attempts, 0)
            n.can_retry_at = time.monotonic() - .1
            n.poll_once()
            self.assertEqual(n.can_recovery_attempts, 1)
            self.assertGreater(n.can_retry_at, time.monotonic())
            self.assertTrue(old.poisoned)
            self.assertFalse(n.prepare_manual(None).success)
            # 现场物理链路恢复之后，新socket重新探测并停止旧任务。
            sent_before = len(bus.sent)
            bus.position = bus.lower_counts + 5000
            self.reconnect(bus, original)
        self.assertNotEqual(n.session_id, old_session)
        self.assertIsNot(n.axis.sdo, old)
        self.assertTrue(old.poisoned)
        before_old_request = len(bus.sent)
        with self.assertRaises(CanError):
            old.write(0x6040, 0x000F, size=2)
        self.assertEqual(len(bus.sent), before_old_request)
        self.assertTrue(n.axis.connected and n.axis.can_reconnect_pending)
        self.assertTrue(n.axis.latched)
        self.assertFalse(bus.enabled or n.axis.frame_confirmed)
        self.assertEqual(n.axis.command_rpm, 0)
        self.assertEqual(motion_writes(bus.sent[sent_before:]), [(0x6040, 0x0B)])
        self.assertFalse(n.prepare_manual(None).success)  # 悬空不能自动重锚
        bus.position = bus.lower_counts
        self.assertTrue(n.prepare_manual(None).success)
        self.assertTrue(bus.enabled and n.axis.frame_confirmed)
        self.assertEqual(n.axis.command_rpm, 0)
        self.assertFalse(n.axis.can_reconnect_pending)

    def test_readonly_loss_never_writes_foreign_enabled_drive(self):
        n = self.node
        n.axis.poll()
        bus = n.axis.sdo.transport
        bus.enabled = True
        bus.od[(0x6041, 0)][2] = 0x37
        n.axis.poll()
        n.base_motion_requested = True
        self.assertFalse(n.base_permission(n.axis.status()))
        with patch.dict(n.poll_once.__func__.__globals__, {'record': Mock()}):
            _, bus, original = self.trigger_loss()
            before = len(bus.sent)
            self.reconnect(bus, original)
        self.assertTrue(n.axis.connected and n.axis.can_reconnect_pending)
        self.assertTrue(n.axis.status()['drive_enabled'])
        self.assertFalse(motion_writes(bus.sent[before:]))
        self.assertFalse(n.prepare_manual(None).success)
        self.assertFalse(n.reset(None).success)
        self.assertTrue(bus.enabled)

    def test_real_drive_fault_keeps_latch_and_no_automatic_reset(self):
        n = self.node
        n.axis.poll()
        with patch.dict(n.poll_once.__func__.__globals__, {'record': Mock()}):
            _, bus, original = self.trigger_loss()
            bus.od[(0x2602, 0)][2] = 0x1000
            bus.od[(0x6041, 0)][2] = 0x38
            before = len(bus.sent)
            self.reconnect(bus, original)
            n.poll_once()
        self.assertTrue(n.axis.connected)
        self.assertTrue(n.axis.latched)
        self.assertEqual(n.axis.error_status2, 0x1000)
        self.assertFalse(n.prepare_manual(None).success)
        self.assertFalse(motion_writes(bus.sent[before:]))
        self.assertFalse(bus.enabled)
        self.assertTrue(n.reset(None).success)
        self.assertTrue(n.prepare_manual(None).success)

    def test_sdo_abort_is_not_automatically_reconnected(self):
        n = self.node
        with self.assertRaises(SdoAbort):
            n.axis.sdo.read(0xFFFF)
        old = n.axis.sdo
        with patch.dict(n.poll_once.__func__.__globals__, {'record': Mock()}):
            for _ in range(3):
                n.poll_once()
        self.assertTrue(old.poisoned)
        self.assertFalse(old.reconnectable)
        self.assertEqual(n.can_recovery_state, 'protocol_blocked')
        self.assertIsNone(n.can_retry_at)
        self.assertEqual(n.can_recovery_attempts, 0)

    def test_can_guard_send_failure_invalidates_first_reason(self):
        n = self.node
        old = n.axis.sdo
        with patch.object(old.transport, 'send', side_effect=OSError(errno.ENODEV, 'USB removed')) as send:
            with self.assertRaises(OSError):
                old.guard()
            with self.assertRaises(CanError):
                old.guard()
            self.assertEqual(send.call_count, 1)
        self.assertTrue(old.poisoned and old.reconnectable)
        self.assertIn('USB removed', old.poison_reason)

    def test_timeout_candidate_does_not_release_ownership(self):
        n = self.node
        old = n.axis.sdo
        bus = old.transport
        bus.drop_replies = True
        with patch.dict(n.poll_once.__func__.__globals__, {'record': Mock()}):
            n.poll_once()
            n.can_retry_at = time.monotonic() - .1
            n.poll_once()
        self.assertIs(n.axis.sdo, old)
        self.assertTrue(old.poisoned and n.axis.latched)
        self.assertFalse(n.axis.connected)
        self.assertFalse(bus.enabled)


class SocketRebindTests(unittest.TestCase):
    def test_reopen_keeps_claim_and_discards_old_socket(self):
        import kinco_lift.canopen as canopen
        claim, original, replacement = Mock(), Mock(), Mock()
        with patch.object(canopen.socket, 'AF_CAN', 29, create=True), \
                patch.object(canopen.socket, 'AF_UNIX', 1, create=True), \
                patch.object(canopen.socket, 'CAN_RAW', 1, create=True), \
                patch.object(canopen.socket, 'SOL_CAN_RAW', 101, create=True), \
                patch.object(canopen.socket, 'socket', side_effect=[claim, original, replacement]):
            can = SocketCan('can0', exclusive_node=1)
            can.reopen()
            original.close.assert_called_once()
            claim.close.assert_not_called()
            replacement.bind.assert_called_once_with(('can0',))
            self.assertIs(can.claim, claim)
            can.close()
            claim.close.assert_called_once()

    def test_failed_rebind_keeps_exclusive_claim_for_later_hotplug(self):
        import kinco_lift.canopen as canopen
        claim, original, failed, recovered = Mock(), Mock(), Mock(), Mock()
        failed.bind.side_effect = OSError(errno.ENODEV, 'adapter absent')
        with patch.object(canopen.socket, 'AF_CAN', 29, create=True), \
                patch.object(canopen.socket, 'AF_UNIX', 1, create=True), \
                patch.object(canopen.socket, 'CAN_RAW', 1, create=True), \
                patch.object(canopen.socket, 'SOL_CAN_RAW', 101, create=True), \
                patch.object(canopen.socket, 'socket', side_effect=[claim, original, failed, recovered]):
            can = SocketCan('can0', exclusive_node=1)
            with self.assertRaises(OSError):
                can.reopen()
            self.assertIsNone(can.sock)
            failed.close.assert_called_once()
            claim.close.assert_not_called()
            with self.assertRaises(CanError):
                can.send(0x601, b'')
            can.reopen()
            recovered.bind.assert_called_once_with(('can0',))
            can.close()
            claim.close.assert_called_once()
