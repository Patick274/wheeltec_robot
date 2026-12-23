"""FD1X5 expedited SDO and node guarding, manual 2025-11 sections 9.3/9.4.

Classical 11-bit CAN only. A timeout invalidates the session; never retry
a motion transaction with ambiguous outcome. KS3 must not control this axis
concurrently.
"""
import socket
import struct
import threading
import time

EFF, RTR, ERR = 0x80000000, 0x40000000, 0x20000000
FRAME = struct.Struct('=IB3x8s')


class CanError(RuntimeError):
    pass


class CanTransportError(CanError):
    """Transport failure or response timeout; a different, quiescent session may be probed."""


class SdoAbort(CanError):
    def __init__(self, index, sub, code):
        self.code = code
        super().__init__('SDO abort {:04X}:{:02X}: 0x{:08X}'.format(index, sub, code))


class SocketCan:
    """通用SocketCAN接口,不绑定Kvaser,candleLight等品牌/固件.

    先在Linux生成并配置can0等接口;Windows或厂商CANlib API不能替代此接口.
    驱动问题先运行scripts/diagnose_can.py,不由运动程序自动加载驱动或改网卡.
    """
    def __init__(self, interface, exclusive_node=None):
        if not hasattr(socket, 'AF_CAN'):
            raise CanError('SocketCAN requires Linux, not Windows.')
        # Linux 抽象套接字与进程同寿命，覆盖不同 ROS master 下的两个控制入口。
        self.claim = None
        self.sock = None
        self.interface = interface
        self.send_lock = threading.Lock()
        try:
            if exclusive_node is not None:
                self.claim = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
                self.claim.bind('\0kinco-lift:{}:{}'.format(interface, exclusive_node))
            self._open_socket()
        except OSError as exc:
            self.close()
            raise CanError('Cannot open SocketCAN interface {}: {}. '
                           'Check competing axis controllers and run diagnose_can.py --interface {}.'.format(
                               interface, exc, interface)) from exc

    def _open_socket(self):
        sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            sock.setsockopt(socket.SOL_CAN_RAW, 2, struct.pack('=I', 0x1FFFFFFF))
            sock.bind((self.interface,))
            sock.settimeout(0.15)
        except OSError:
            sock.close()
            raise
        self.sock = sock

    def reopen(self):
        """重新绑定当前接口，不释放独占轴的抽象套接字，不改Linux网卡/USB状态。"""
        with self.send_lock:
            if self.sock is not None:
                self.sock.close()
                self.sock = None
            self._open_socket()

    def send(self, can_id, data=b'', remote=False):
        if not 0 <= can_id <= 0x7FF or len(data) > 8:
            raise ValueError('Only classical 11-bit CAN, up to 8 bytes.')
        packet = FRAME.pack(can_id | (RTR if remote else 0), len(data), data.ljust(8, b'\0'))
        with self.send_lock:
            if self.sock is None:
                raise CanTransportError('SocketCAN interface is not currently bound.')
            if self.sock.send(packet) != FRAME.size:
                raise CanTransportError('Incomplete CAN write.')

    def recv(self, timeout):
        if self.sock is None:
            raise CanTransportError('SocketCAN interface is not currently bound.')
        self.sock.settimeout(max(0.001, timeout))
        try:
            raw = self.sock.recv(FRAME.size)
        except socket.timeout:
            return None
        if len(raw) != FRAME.size:
            raise CanError('Unexpected CAN frame length.')
        can_id, dlc, data = FRAME.unpack(raw)
        if can_id & ERR:
            raise CanTransportError('SocketCAN error frame: 0x{:08X}'.format(can_id))
        if dlc > 8:
            raise CanError('CAN FD is not supported by this implementation.')
        return can_id, data[:dlc]

    def close(self):
        if self.sock is not None:
            self.sock.close()
            self.sock = None
        if self.claim is not None:
            self.claim.close()
            self.claim = None


class SdoClient:
    def __init__(self, transport, node_id=1, timeout=0.15):
        if not 1 <= node_id <= 127 or not 0.02 <= timeout <= 0.3:
            raise ValueError('Invalid node ID or SDO timeout.')
        self.transport, self.node_id, self.timeout = transport, node_id, timeout
        self.lock = threading.RLock()
        self.poisoned = False
        self.poison_reason = ''
        self.reconnectable = False
        self.last_io = time.monotonic()
        self.guard_time = None
        self.guard_toggle = None
        self.boot_count = 0
        self.emcy = 0

    def invalidate(self, reason):
        """保存最早的原始异常；协议不匹配/SDO中止不可自动恢复。"""
        with self.lock:
            if not self.poisoned:
                self.poisoned = True
                self.poison_reason = str(reason)
                self.reconnectable = isinstance(reason, (OSError, CanTransportError))

    def _assert_valid(self):
        if self.poisoned:
            raise CanError('CAN session invalid; ' + (self.poison_reason or 'inspect hardware and restart node.'))

    def fresh_candidate(self):
        """旧会话始终失效。新内核socket独立收包，等待旧SDO应答静默后才允许探测。"""
        with self.lock:
            if not self.poisoned or not self.reconnectable:
                raise CanError('CAN session requires explicit protocol inspection.')
            self.transport.reopen()
            candidate = SdoClient(self.transport, self.node_id, self.timeout)
            deadline = time.monotonic() + 1.0
            quiet_since = time.monotonic()
            while time.monotonic() < deadline:
                event = self.transport.recv(.02)
                if event is not None:
                    candidate._event(*event)
                    if event[0] == 0x580 + self.node_id:
                        quiet_since = time.monotonic()
                if time.monotonic() - quiet_since >= .3:
                    return candidate
            raise CanTransportError('Old SDO traffic has not become quiet; candidate discarded.')

    def _event(self, can_id, data):
        if can_id & (EFF | RTR):
            return
        if can_id == 0x700 + self.node_id and len(data) == 1:
            if data[0] == 0:
                self.boot_count += 1
                self.guard_time = None
            else:
                toggle = data[0] >> 7
                if toggle != self.guard_toggle:
                    self.guard_time = time.monotonic()
                    self.guard_toggle = toggle
        elif can_id == 0x80 + self.node_id and len(data) >= 2:
            self.emcy = int.from_bytes(data[:2], 'little')

    def _exchange(self, request, index, sub):
        with self.lock:
            self._assert_valid()
            try:
                # Consume old traffic before a request; no blind retry after timeout.
                for unused in range(128):
                    event = self.transport.recv(0.001)
                    if event is None:
                        break
                    self._event(*event)
                self.transport.send(0x600 + self.node_id, request)
                deadline = time.monotonic() + self.timeout
                while time.monotonic() < deadline:
                    reply = self.transport.recv(deadline - time.monotonic())
                    if reply is None:
                        continue
                    can_id, data = reply
                    self._event(can_id, data)
                    if can_id != 0x580 + self.node_id:
                        continue
                    if len(data) != 8:
                        raise CanError('SDO response must contain 8 bytes.')
                    if int.from_bytes(data[1:3], 'little') != index or data[3] != sub:
                        raise CanError('Mismatched SDO response: another master may be active.')
                    if data[0] == 0x80:
                        raise SdoAbort(index, sub, int.from_bytes(data[4:8], 'little'))
                    self.last_io = time.monotonic()
                    return data
                raise CanTransportError('SDO timeout {:04X}:{:02X}; command outcome unknown.'.format(index, sub))
            except (OSError, CanError) as exc:
                self.invalidate(exc)
                raise

    def read(self, index, sub=0, size=4, signed=False):
        data = self._exchange(struct.pack('<BHB4x', 0x40, index, sub), index, sub)
        if data[0] != {1: 0x4F, 2: 0x4B, 4: 0x43}[size]:
            error = CanError('Unexpected SDO data type/size at {:04X}:{:02X}.'.format(index, sub))
            self.invalidate(error)
            raise error
        return int.from_bytes(data[4:4 + size], 'little', signed=signed)

    def write(self, index, value, sub=0, size=4, signed=False):
        payload = int(value).to_bytes(size, 'little', signed=signed)
        request = struct.pack('<BHB', {1: 0x2F, 2: 0x2B, 4: 0x23}[size], index, sub)
        data = self._exchange(request + payload.ljust(4, b'\0'), index, sub)
        if data[0] != 0x60:
            error = CanError('Invalid write acknowledgement.')
            self.invalidate(error)
            raise error

    def nmt(self, command):
        self._supervision_send(0, bytes([command, self.node_id]))

    def guard(self):
        self._supervision_send(0x700 + self.node_id, remote=True)

    def _supervision_send(self, can_id, data=b'', remote=False):
        with self.lock:
            self._assert_valid()
            try:
                self.transport.send(can_id, data, remote=remote)
            except (OSError, CanError) as exc:
                self.invalidate(exc)
                raise

    def emergency_stop_unconfirmed(self):
        try:
            self.transport.send(0x600 + self.node_id,
                                struct.pack('<BHBH2x', 0x2B, 0x6040, 0, 0x000B))
        except (OSError, CanError):
            pass

    def halt_unconfirmed(self):
        """会话失效后的最后手段:单向尽力发速度清零与关断帧,不等回执.

        故意绕过poisoned检查:普通SDO在会话失效后拒绝发送,但退出兜底仍要尝试.
        不清除poisoned,不重连;发送成功只代表帧上了总线,不代表驱动器已停稳.
        """
        for payload in (struct.pack('<BHBi', 0x23, 0x60FF, 0, 0),
                        struct.pack('<BHBH2x', 0x2B, 0x6040, 0, 0x0006)):
            try:
                self.transport.send(0x600 + self.node_id, payload)
            except (OSError, CanError):
                pass
