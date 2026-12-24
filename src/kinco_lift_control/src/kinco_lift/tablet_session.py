"""Single-tab lease. A pulse can extend an existing operation, never start one."""
import math
import secrets
import threading
import time


def stick(data, linear, angular, neutral=False):
    """Browser sends unitless fore/aft and left/right. Never trust client speeds."""
    axes = [data.get(key) for key in ('forward', 'turn')]
    if any(type(v) not in (float, int) or not -1 <= v <= 1 for v in axes):
        raise ValueError('摇杆输入缺失或超出范围')
    x, w = axes
    if not neutral and not (x or w):
        raise ValueError('摇杆已回中')
    return x * min(.15, linear), w * min(.25, angular)


class Session:
    def __init__(self, halt, pulse, permit):
        self.permit, self.grant = permit, None
        self.lock = threading.RLock()
        self.halt, self.pulse = halt, pulse
        self.lease = self.active = None
        self.last = self.beat_at = self.blocked = -math.inf
        self.epoch = secrets.token_hex(12)
        self.sequence = -1
        self.reason = ''

    def stop(self, reason, release=False, notify=True):
        with self.lock:
            op, self.active = self.active, None
            self.reason = reason
            if release:
                self.lease = None
                self.epoch = secrets.token_hex(12)
            if op and notify:
                self.halt(op)

    def manual(self):
        with self.lock:
            self.blocked = time.monotonic()
            if self.lease:
                self.stop('手柄或键盘已接管', True)

    def check(self):
        with self.lock:
            now = time.monotonic()
            grant, blocked = self.permit.snapshot()
            if self.lease and (grant is None or self.grant != grant):
                self.stop(blocked or '手柄许可中断，请重新接管', True)
            if self.lease and (now-self.last > 1.2 or (self.active and now-self.beat_at > .30)):
                self.stop('平板心跳超时，请重新接管', True)

    def accept(self, action, data):
        # Called under lock together with dispatch; stop supersedes delayed starts.
        self.check()
        now = time.monotonic()
        if action == 'claim':
            grant, blocked = self.permit.snapshot()
            if grant is None:
                raise ValueError(blocked)
            if not 0 <= now-float(data['at']) <= .55:
                raise ValueError('接管请求过期，请重试')
            if self.lease or data.get('epoch') != self.epoch or now-self.blocked < .6:
                raise ValueError('其他页面或人工控制正在占用')
            self.grant = grant
            self.lease, self.last = secrets.token_hex(20), now
            self.sequence = -1
            self.reason = ''
            return
        if not self.lease or self.lease != data.get('lease'):
            raise ValueError('请先接管平板控制')
        seq = data.get('seq')
        if type(seq) is not int:
            raise ValueError('序号无效')
        if action in ('stop', 'release'):
            # An idle heartbeat may overtake a pointer-up packet. Stopping always wins.
            self.sequence = max(self.sequence, seq)
            self.stop('平板停止请求', action == 'release')
            return
        if seq <= self.sequence:
            raise ValueError('已丢弃旧请求')
        self.sequence = seq
        if not 0 <= now-float(data['at']) <= .55:
            raise ValueError('网络延时过大，指令已过期')
        self.last = now
        if action == 'beat':
            if self.active and data.get('op') == self.active['op']:
                if self.active['kind'] == 'tablet':
                    try:
                        x, w = stick(data, self.active['linear'], self.active['angular'], neutral=True)
                    except ValueError:
                        self.stop('摇杆数据异常，已撤销行驶授权')
                        raise
                    self.active.update(x=x, w=w)
                self.beat_at = now
                self.pulse(self.active)
        elif self.active:
            raise ValueError('请先停止当前任务')

    def begin(self, op):
        self.active, self.beat_at = op, time.monotonic()
        self.reason = ''

    def view(self, lease):
        with self.lock:
            self.check()
            _, blocked = self.permit.snapshot()
            if not blocked and time.monotonic()-self.blocked < .6:
                blocked = '本机操作优先 · 平板只读'
            mine = bool(self.lease and self.lease == lease)
            op = self.active or {}
            return dict(mine=mine, control_block=blocked, occupied=bool(self.lease), epoch=self.epoch,
                        reason=self.reason, active=op.get('kind'), op=op.get('op') if mine else None,
                        clock=time.monotonic())
