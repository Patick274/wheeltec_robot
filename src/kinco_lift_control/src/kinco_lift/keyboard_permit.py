"""手柄节点 20 Hz 续发候补许可。键盘与平板只在同一段连续有效期内操作。"""
import threading
import time


class ManualPermit:
    TTL = 0.15

    def __init__(self, ros):
        from std_msgs.msg import Time
        self.ros = ros
        self.lock = threading.Lock()
        self.deadline = self.received = -float('inf')
        self.stamp = 0
        self.generation = 0
        self.sub = ros.Subscriber('/manual/keyboard_permit', Time, self.receive, queue_size=1)

    def receive(self, msg):
        with self.lock:
            now = time.monotonic()
            self.received = now
            stamp = msg.data.to_nsec()
            age = (self.ros.Time.now().to_nsec() - stamp) / 1e9
            if not stamp or stamp <= self.stamp or not 0 <= age < self.TTL:
                self.deadline = -float('inf')
                self.generation += 1
                return
            if now >= self.deadline:
                self.generation += 1
            self.stamp = stamp
            self.deadline = now + self.TTL - age

    def snapshot(self):
        """A changed generation revokes old commands even after a short outage."""
        with self.lock:
            now = time.monotonic()
            if now < self.deadline:
                return self.generation, ''
            if now - self.received < self.TTL:
                return None, '手柄优先 · 平板只读'
            return None, '手柄仲裁信号超时 · 平板只读'


class KeyboardPermit(ManualPermit):
    def __init__(self, ros, reset):
        super().__init__(ros)
        self.reset, self.owner = reset, None
        self.last_key = -float('inf')

    def allowed(self, key=False):
        with self.lock:
            now = time.monotonic()
            available = now < self.deadline
            generation = self.generation
        if self.owner is not None and (not available or self.owner != generation):
            self.owner = None
            self.reset()
            self.ros.loginfo('Keyboard suspended, old commands discarded.')
        if not available or now - self.last_key < .5:
            # 终端无 key-up。锁定期间丢弃按键，长按自动重复不能触发接管。
            if key:
                self.last_key = now
            return False
        if self.owner is None:
            self.owner = generation
            self.ros.loginfo('Keyboard available. Waiting for new input.')
        return True
