"""单轴升降控制层:单位换算,使能状态机,位置指令,限位及停止锁存.

本层不依赖ROS,既供真实节点调用,也供离线测试调用.
FD125实际位置读6063:00;CAN异常复联后保持锁存，需明确新操作并核验参考与反馈。
"""
import math
import threading
import time

from .canopen import CanError, CanTransportError
from .teleop import MotionBudget, SpeedZones


class LiftError(RuntimeError):
    pass


class HomeSupervisionStop(LiftError):
    """回位监督停车，仍须核验本会话参考与实际停稳才能由操作者重新使能。"""


class LiftReject(LiftError):
    """请求校验拒绝:什么都没写什么都没动,只回绝;不锁存不撤参考.

    2026-11-02 高位受困事件的根源:_run 把服务拒绝一律 fail(锁存+清参考).
    纯校验拒绝(未停稳建参考/busy时重复move/未使能要运动/超范围参数)不是故障.
    驱动器/通信/帧完整性/写入中途的异常仍是 LiftError,照旧锁存;
    poll 监督路径(run循环)对任何 LiftError 子类都 fail,不受影响.
    """
    pass


def finite(value, label):
    """拒绝NaN和无穷大,防止异常服务输入进入计数/速度计算."""
    value = float(value)
    if not math.isfinite(value):
        raise LiftReject(label + ' must be finite.')
    return value


class LiftConfig:
    """读取参数快照;未知标定值保持0,由validate_motion禁止运动."""
    def __init__(self, params):
        self.motion_enabled = params.get('motion_enabled') is True
        self.commissioned = params.get('commissioning_confirmed') is True
        self.limits_verified = params.get('drive_limits_verified') is True
        # counts是驱动器有效反馈精度,不一定等于编码器铭牌上的2^位数.
        self.counts = finite(params.get('encoder_counts_per_rev', 0), 'encoder counts')
        self.mm_rev = finite(params.get('mm_per_motor_rev', 0), 'mm per motor rev')
        self.direction = int(params.get('up_direction', 1))
        self.travel = finite(params.get('travel_mm', 0), 'travel')
        self.max_speed = finite(params.get('max_speed_mm_s', 5), 'max speed')
        self.max_rpm = finite(params.get('max_motor_rpm', 200), 'max motor rpm')
        self.accel = finite(params.get('acceleration_rps_s', 1), 'acceleration')
        self.quick_decel = finite(params.get('quick_stop_deceleration_rps_s', 2), 'quick deceleration')
        self.jog_max = finite(params.get('max_jog_mm', 1), 'max jog')
        self.timeout = finite(params.get('motion_timeout_s', 30), 'motion timeout')
        self.tolerance = finite(params.get('position_tolerance_mm', 0.2), 'position tolerance')
        self.keyboard_enabled = params.get('keyboard_control_enabled') is True
        self.keyboard_timeout = finite(params.get('keyboard_command_timeout_s', 0.4), 'keyboard timeout')
        self.coordinate_tolerance = finite(params.get('keyboard_reference_tolerance_mm', 1), 'reference tolerance')
        self.budget_seconds = finite(params.get('motion_budget_s', 110), 'motion budget')
        self.cooldown_seconds = finite(params.get('motion_cooldown_s', 1080), 'cooldown')
        self.moving_max_rpm = finite(params.get('base_moving_max_rpm', 100), 'moving-base cap')
        initial_height = params.get('initial_top_height_m')
        self.initial_top_height = (None if initial_height is None else
                                   finite(initial_height, 'initial top height'))
        if self.initial_top_height is not None and self.initial_top_height <= 0:
            raise LiftError('initial_top_height_m must be positive, or null until measured.')
        if not 0 < self.moving_max_rpm <= 100:
            raise LiftError('base_moving_max_rpm must be positive and cannot exceed 100 rpm.')
        self.zones = (SpeedZones(params, self.counts, self.mm_rev, self.direction)
                      if self.keyboard_enabled or params.get('speed_zones_enabled', False) else None)
        if self.direction not in (-1, 1):
            raise LiftError('up_direction must be +1 or -1.')
        if min(self.max_speed, self.max_rpm, self.accel, self.quick_decel,
               self.jog_max, self.timeout, self.tolerance) <= 0:
            raise LiftError('Speed, acceleration, jog, timeout and tolerance must be positive.')
        if not 0.1 <= self.keyboard_timeout <= 0.5 or self.coordinate_tolerance <= 0:
            raise LiftError('Keyboard timeout must be 0.1..0.5s and reference tolerance positive.')
        if self.zones and (self.zones.fast > self.max_rpm
                           or self.zones.fast * self.mm_rev / 60 > self.max_speed):
            raise LiftError('Keyboard cruise speed exceeds configured speed cap.')
        # 原始参数快照供update_speed_zones热更新;lower/upper等不动项保持原值.
        self.zone_params = dict(params)

    def validate_motion(self, require_travel=True):
        """同时确认运动许可,调试完成,驱动器限位和有效机械标定."""
        if not self.motion_enabled or not self.commissioned or not self.limits_verified:
            raise LiftReject('Motion locked: verify commissioning/drive limits and enable motion in YAML.')
        if self.counts <= 0 or self.mm_rev <= 0 or (require_travel and self.travel <= 0):
            raise LiftReject('Confirm encoder_counts_per_rev, mm_per_motor_rev and travel_mm first.')
        if self.counts != int(self.counts):
            raise LiftReject('encoder_counts_per_rev must be an integer.')

    def home_slow_boundary(self, cruise):
        # 预留 200 ms 轮询周期和理论减速距离，仍需实测。
        braking_mm = (cruise / 60) ** 2 / (2 * self.accel) * self.mm_rev
        guard_mm = cruise * self.mm_rev / 300 + braking_mm + self.coordinate_tolerance
        return self.zones.down_switch + math.ceil(guard_mm * self.counts / self.mm_rev)

    def velocity_raw(self, rpm):
        """rpm -> 驱动器内部速度DEC;不能把rpm数值直接写入6081."""
        return self._u32(round(finite(rpm, 'rpm') * 512 * self.counts / 1875))

    def acceleration_raw(self, rps_s):
        """电机转/秒² -> 驱动器内部加速度DEC,公式取自手册第7章."""
        return self._u32(round(finite(rps_s, 'acceleration') * 65536 * self.counts / 4000000))

    @staticmethod
    def _u32(value):
        if not 1 <= value <= 0xFFFFFFFF:
            raise LiftError('Converted speed/acceleration is zero or outside uint32.')
        return value


class LiftController:
    """维护一个轴的会话状态;所有命令串行执行,不排队叠加运动."""
    def __init__(self, sdo, config, interlock, speed_limit=None, recovery_interlock=None,
                 home_running_interlock=None):
        self.sdo, self.cfg, self.interlock = sdo, config, interlock
        self.speed_limit = speed_limit or (lambda: self.cfg.max_rpm)
        self.recovery_interlock = recovery_interlock or interlock
        self.home_running_interlock = home_running_interlock or self.recovery_interlock
        self.lock = threading.RLock()
        self.connected = self.armed = self.busy = False
        self.stopping = False  # 已请求停机,但尚未由反馈确认停稳.
        # reference仅存本进程内的下限位计数;重启或异常后不能沿用旧零点.
        self.reference = self.target = self.target_mm = None
        self.position = self.velocity = self.word = self.inputs = self.error_status = 0
        self.last_error = ''
        self.latched = self.guard_active = False
        self.guard_since = self.move_started = None
        self.session_boot = sdo.boot_count
        self.control_mode = 1
        self.error_status2 = 0
        self.keyboard_confirmed = False
        self.frame_confirmed = False
        self.manual_generation = 0  # 使能、方向或新停止请求均使上次待失能请求失效。
        self.position_halting = self.position_halted = False
        self.halt_started = None
        self.key_direction = 0
        self.key_time = None
        self.neutral_required = True
        self.slow_latched = False
        self.command_rpm = 0
        self.position_rpm = 0
        # 回下限位恢复是poll监督的明确状态,不是持锁的同步循环.
        self.recovering = False
        self.recover_deadline = self.recover_start = None
        self.recover_velocity = 0
        # 上端释放独立于回下限位;holding继续保持使能,直到显式disable/stop.
        self.upper_escape_phase = ''
        self.upper_escape_start = self.upper_escape_target = None
        self.upper_escape_deadline = self.upper_escape_halt_deadline = None
        self.upper_escape_rpm = 0
        self.upper_escape_released = False
        self.upper_escape_lowest = self.upper_escape_hold_position = None
        self.upper_escape_drift_since = None
        self.budget = MotionBudget(config.budget_seconds, config.cooldown_seconds)
        self.feedback_position = self.feedback_time = None
        self.startup_counts = None
        self.stop_event = threading.Event()
        self.closed = False
        # 接管标志:本会话首次试图改变驱动器状态之前置位;纯只读会话退出不得写驱动器.
        self.took_control = False
        self.home_active = False
        self.home_interrupted = False
        self.home_finish_deadline = None
        self.home_stable_since = None
        self.home_stable_last = None
        self.home_stable_samples = 0
        self.home_retryable = False
        self.can_loss_latched = False
        self.can_reconnect_pending = False
        self.last_can_error = ''
        # 只记录close路径的停机回执,不代表电机已停稳;停稳只能由反馈确认.
        self.stop_confirmed = False
        self.guard_thread = threading.Thread(target=self._guard_loop, daemon=True)
        self.guard_thread.start()

    def _guard_loop(self):
        """每100ms询问节点保护;主控制事务卡住时不继续伪装为正常主站."""
        while not self.stop_event.wait(0.1):
            sdo = self.sdo
            if self.guard_active and not sdo.poisoned and time.monotonic() - sdo.last_io < 0.4:
                try:
                    sdo.guard()
                except (CanError, OSError) as exc:
                    self.guard_active = False
                    sdo.invalidate(exc)

    def _write(self, index, value, size=2, sub=0, signed=False):
        self.sdo.write(index, value, size=size, sub=sub, signed=signed)

    def _verified_write(self, index, value, size=2, sub=0, signed=False):
        """配置后立即回读;不把CAN发送成功误认为驱动器已采用该配置."""
        self._write(index, value, size, sub, signed)
        if self.sdo.read(index, sub=sub, size=size, signed=signed) != value:
            raise LiftError('Parameter readback mismatch: {:04X}:{:02X}'.format(index, sub))

    def _wait_word(self, predicate, timeout=0.45):
        """等待状态字达到指定状态;有故障或超时就中止当前操作."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.word = self.sdo.read(0x6041, size=2)
            if self.word & 8:
                raise LiftError('Drive fault, statusword=0x{:04X}'.format(self.word))
            if predicate(self.word):
                return
            time.sleep(0.01)
        raise LiftError('Drive status/setpoint acknowledgement timed out.')

    def _check_interlock(self):
        """调用底盘停车检查器;非空字符串是当前不允许升降的原因."""
        reason = self.interlock()
        if reason:
            raise LiftError(reason)

    def _speed_cap(self):
        cap = finite(self.speed_limit(), 'base speed limit')
        if cap <= 0:
            raise LiftError('Chassis policy prohibits lift motion.')
        return min(cap, self.cfg.max_rpm)

    def _profile_rpm(self, requested_rpm, delta_up):
        rpm = min(requested_rpm, self._speed_cap())
        if self.cfg.zones:
            lower, upper = self._limits()
            directional = self.cfg.zones.rpm(self.position, 1 if delta_up > 0 else -1,
                                              lower, upper)
            if directional == 0:
                raise LiftError('Directional software endpoint/limit is active.')
            rpm = min(rpm, abs(directional))
        return rpm

    def _refresh_position_speed(self):
        """控制字3F的bit5保持1,6081在线修改立即生效,不重发位置目标."""
        if self.position_halting or self.target is None:
            return
        delta = (self.target - self.position) * self.cfg.direction
        if abs(self.target - self.position) <= self._tolerance_counts():
            return
        rpm = self._profile_rpm(self.position_rpm, delta)
        if rpm < self.position_rpm:
            self._write(0x6081, self.cfg.velocity_raw(rpm), size=4)
            self.position_rpm = rpm  # 同一任务只降不升,底盘停下不会突然加速.

    def apply_speed_limits(self):
        """底盘回调立刻请求降速,不能代替底盘侧的运动许可互锁."""
        with self.lock:
            if not self.armed:
                return
            self._check_interlock()
            if self.upper_escape_phase:
                self._check_escape_interlock()
            elif self.control_mode == 3 and not self.recovering:
                self._keyboard_poll()
            elif self.busy and not self.recovering:
                self._refresh_position_speed()

    def _height(self, counts):
        """原始计数 -> 相对会话零点的毫米高度;未建零点时返回None."""
        if self.reference is None or self.cfg.counts <= 0 or self.cfg.mm_rev <= 0:
            return None
        return (counts - self.reference) * self.cfg.mm_rev / self.cfg.counts * self.cfg.direction

    def _limits(self):
        """60FD的bit0/bit1是负/正限位,按电机方向换成物理下/上限位."""
        negative, positive = bool(self.inputs & 1), bool(self.inputs & 2)
        return (negative, positive) if self.cfg.direction == 1 else (positive, negative)

    def _tolerance_counts(self):
        return max(1, round(self.cfg.tolerance * self.cfg.counts / self.cfg.mm_rev))

    def poll(self):
        """主循环定期读取反馈,同时检查重启,故障,停车条件和定位完成."""
        with self.lock:
            self.word = self.sdo.read(0x6041, size=2)
            self.position = self.sdo.read(0x6063, signed=True)
            feedback_now = time.monotonic()
            if (self.cfg.zones and (self.frame_confirmed or self.upper_escape_phase)
                    and self.feedback_time is not None):
                elapsed = max(0.0, feedback_now - self.feedback_time)
                allowed_mm = self.cfg.max_speed * elapsed * 2 + self.cfg.coordinate_tolerance
                if abs(self.position - self.feedback_position) * self.cfg.mm_rev / self.cfg.counts > allowed_mm:
                    self.keyboard_confirmed = False
                    self.frame_confirmed = False
                    self.reference = None
                    raise LiftError('Encoder coordinate jump detected: {} -> {} in {:.3f}s, allowed {:.3f}mm.'
                                    .format(self.feedback_position, self.position, elapsed, allowed_mm))
            self.feedback_position, self.feedback_time = self.position, feedback_now
            self.inputs = self.sdo.read(0x60FD)
            self.velocity = self.sdo.read(0x606C, signed=True)
            self.error_status = self.sdo.read(0x2601, size=2)
            self.error_status2 = self.sdo.read(0x2602, size=2)
            moving = (self.busy or self.stopping or
                      (self.cfg.counts > 0 and abs(self.velocity) > self.cfg.velocity_raw(1)))
            self.budget.update(moving, time.monotonic())
            self.connected = True
            if self.sdo.boot_count != self.session_boot:
                self.reference = None
                self.keyboard_confirmed = False
                self.frame_confirmed = False
                raise LiftError('Drive reboot detected; restart and establish reference again.')
            if self.stopping and self.cfg.counts > 0:
                # 停机写入有回执后仍需等反馈;速度阈值约为电机1rpm.
                if not self.word & 4 and abs(self.velocity) <= self.cfg.velocity_raw(1):
                    self.stopping = False
            if self.word & 8 or self.error_status or self.error_status2 or self.sdo.emcy:
                raise LiftError('Drive fault: SW=0x{:04X}, error=0x{:04X}, error2=0x{:04X}, EMCY=0x{:04X}'.format(
                    self.word, self.error_status, self.error_status2, self.sdo.emcy))
            if self.startup_counts is None:
                self.startup_counts = self.position  # 诊断用，首帧绝不作为参考。
            if self.armed or self.home_active or self.home_retryable:
                if self.cfg.zones and self.frame_confirmed:
                    tolerance = self.cfg.coordinate_tolerance * self.cfg.counts / self.cfg.mm_rev
                    precision = self.sdo.read(0x6410, sub=3)
                    if (precision != self.cfg.counts or
                            not self.cfg.zones.lower - tolerance <= self.position <= self.cfg.zones.upper + tolerance):
                        self.reference = None
                        self.frame_confirmed = self.keyboard_confirmed = False
                        raise LiftError('Confirmed encoder frame/precision/limits changed: '
                                        'position={} range={}..{} precision={}/{}'.format(
                                            self.position, self.cfg.zones.lower, self.cfg.zones.upper,
                                            precision, self.cfg.counts))
                    if all(self._limits()):
                        self.reference = None
                        self.frame_confirmed = self.keyboard_confirmed = False
                        raise LiftError('Both travel limits active; inspect wiring/IO configuration.')
            if self.armed:
                self._check_interlock()
                # 2026-12-02起预算仅作状态显示,不再强制锁存(用户决定);驱动器I2t(2601 bit11)仍是热兜底
                now = time.monotonic()
                if self.guard_active and now - self.guard_since > 0.5:
                    if self.sdo.guard_time is None or now - self.sdo.guard_time > 0.5:
                        raise LiftError('No fresh toggling node-guard response.')
                if not self.word & 4:
                    raise LiftError('Drive unexpectedly left operation-enabled state.')
            if self.home_finish_deadline is not None:
                self._verify_home_finish()
            elif self.armed and self.upper_escape_phase:
                self._upper_escape_poll()
            elif self.armed and self.recovering:
                self._recover_poll()
            elif self.armed and self.control_mode == 3:
                if self.sdo.read(0x6061, size=1, signed=True) != 3:
                    raise LiftError('Keyboard operation lost profile velocity mode.')
                self._keyboard_poll()
            elif self.position_halting:
                if self.armed and self.control_mode == 1 and \
                        self.sdo.read(0x6061, size=1, signed=True) != 1:
                    raise LiftError('Position halt lost profile position mode.')
                if abs(self.velocity) <= self.cfg.velocity_raw(1):
                    self.position_halting = self.busy = False
                elif time.monotonic() - self.halt_started > 2:
                    raise LiftError('Position halt did not reach standstill within 2 seconds.')
            elif self.busy:
                if not self.armed or self.control_mode != 1 or self.target is None:
                    raise LiftError('Inconsistent position task: armed={} mode={} target={}.'.format(
                        self.armed, self.control_mode, self.target))
                if self.sdo.read(0x6061, size=1, signed=True) != 1:
                    raise LiftError('Position operation lost profile position mode.')
                self._refresh_position_speed()
                delta_up = (self.target - self.position) * self.cfg.direction
                lower, upper = self._limits()
                if (lower and delta_up < -self._tolerance_counts()) or (
                        upper and delta_up > self._tolerance_counts()):
                    raise LiftError('Directional travel limit is active.')
                height = self._height(self.position)
                if height is not None and not -self.cfg.tolerance <= height <= self.cfg.travel + self.cfg.tolerance:
                    raise LiftError('Feedback crossed software travel boundary.')
                if time.monotonic() - self.move_started > self.cfg.timeout:
                    raise LiftError('Motion timeout; no automatic retry.')
                # 到位需同时满足驱动器bit10,位置误差和低速反馈.
                if (self.word & 0x400 and abs(self.target - self.position) <= self._tolerance_counts()
                        and abs(self.velocity) <= self.cfg.velocity_raw(1)):
                    self.busy = False
                    self.target = None
                    self.position_rpm = 0
                    self.last_error = ''
            return self.status()

    def _enable_drive(self, mode):
        """6/7/F使能握手+停止策略+节点保护配置;调用方须先完成许可检查并置took_control.

        使能中途失败时驱动器状态不确定:took_control已置位,进程退出由failsafe覆盖,
        运行中由节点_run在guard_active/poisoned时转fail处理.
        """
        self.manual_generation += 1
        self.control_mode = mode
        self.home_interrupted = False
        # 先进入运行就绪,避免接管其他软件遗留的运动模式或目标.
        self._write(0x6040, 0x0006)
        self._wait_word(lambda w: w & 0x6F == 0x21)
        self._verified_write(0x60FF, 0, size=4, signed=True)
        self._verified_write(0x6060, mode, size=1, signed=True)
        # 停止策略:快停用6085减速度;禁用/关机采用曲线停止.
        self._verified_write(0x605A, 2, signed=True)
        self._verified_write(0x605B, 1, signed=True)
        self._verified_write(0x605C, 1, signed=True)
        self._verified_write(0x605D, 2, signed=True)  # bit8暂停:按6085减速,保留使能.
        self._verified_write(0x605E, 2, signed=True)
        self._verified_write(0x6083, self.cfg.acceleration_raw(self.cfg.accel), size=4)
        self._verified_write(0x6084, self.cfg.acceleration_raw(self.cfg.accel), size=4)
        self._verified_write(0x6085, self.cfg.acceleration_raw(self.cfg.quick_decel), size=4)
        # 节点保护与heartbeat互斥;200ms*3是驱动器侧监督超时设置.
        # 6007必须最后武装:驱动器的guard计时器从上次RTR起持续累计,先武装再配时间
        # 会被旧计时立即判超时(EMCY 0x8100, 2026-10-28 candump铁证);
        # 先6007=0不处理, guard流确认建立后再6007=1报错.
        self._verified_write(0x1017, 0)
        self._verified_write(0x6007, 0, signed=True)
        self._verified_write(0x100C, 200)
        self._verified_write(0x100D, 3, size=1)
        if self.sdo.read(0x100E, size=4) != 0x700 + self.sdo.node_id:
            raise LiftError('Unexpected node-guard COB-ID; restore it in KS3 first.')
        self.guard_active = True
        self.guard_since = time.monotonic()
        self.sdo.guard_time = self.sdo.guard_toggle = None
        self.sdo.nmt(0x01)
        self.sdo.guard()
        self._wait_word(lambda w: self.sdo.guard_time is not None)
        self._verified_write(0x6007, 1, signed=True)
        # 用当前反馈初始化目标,再使能;此处不触发bit4位置运动.
        self._write(0x607A, self.position, size=4, signed=True)
        self._write(0x6040, 0x0007)
        self._wait_word(lambda w: w & 0x6F == 0x23)
        self._check_interlock()
        self._write(0x6040, 0x000F)
        self._wait_word(lambda w: w & 0x6F == 0x27)
        if self.sdo.read(0x6061, size=1, signed=True) != mode:
            raise LiftError('Effective operating mode differs from requested mode.')

    def update_speed_zones(self, fast, slow, up_slow, down_slow, margin_mm):
        """热更新键盘速度区;仅在轴静止且未使能时接受,校验通过后原子替换zones."""
        with self.lock:
            if (self.armed or self.busy or self.stopping or self.recovering
                    or self.upper_escape_phase or self.latched):
                raise LiftReject('Enabled/moving; disable and stand still first.')
            if abs(self.velocity) > self.cfg.velocity_raw(1):
                raise LiftReject('Axis still moving.')
            params = dict(self.cfg.zone_params)
            params.update(keyboard_cruise_rpm=float(fast), keyboard_approach_rpm=float(slow),
                          keyboard_up_slow_counts=int(up_slow),
                          keyboard_down_slow_counts=int(down_slow),
                          keyboard_stop_margin_mm=float(margin_mm))
            zones = SpeedZones(params, self.cfg.counts, self.cfg.mm_rev, self.cfg.direction)
            if zones.fast > self.cfg.max_rpm or zones.fast * self.cfg.mm_rev / 60 > self.cfg.max_speed:
                raise LiftReject('Cruise exceeds configured caps.')
            self.cfg.zones = zones
            self.cfg.zone_params = params

    def enable(self, keyboard=False):
        """显式使能:检查条件 -> 关断旧指令 -> 配置 -> 6/7/F状态握手."""
        with self.lock:
            self.cfg.validate_motion(require_travel=not keyboard)
            if keyboard and (not self.cfg.keyboard_enabled or not self.keyboard_confirmed):
                raise LiftReject('Keyboard needs enabled configuration and session coordinate confirmation.')
            if self.armed:
                raise LiftReject('Already enabled.')
            if self.stopping:
                raise LiftReject('Stop has not yet been confirmed by feedback.')
            if self.latched or self.sdo.poisoned:
                raise LiftReject('Stop/fault latch active; inspect cause and explicitly reset.')
            self._check_interlock()
            self.poll()
            if abs(self.velocity) > self.cfg.velocity_raw(1) or self.word & 4:
                raise LiftReject('Drive must be disabled and stationary before enabling.')
            self.took_control = True
            self._enable_drive(3 if keyboard else 1)
            self.armed = True
            self.key_direction = 0
            self.key_time = None
            self.neutral_required = True
            self.command_rpm = 0
            self.position_rpm = 0
            self.last_error = ''
            self.position_halting = self.position_halted = False
            self.halt_started = None

    def reference_here(self):
        """在静止下限位处记录0mm;不移动机构,不清编码器,不写原点参数."""
        with self.lock:
            self.cfg.validate_motion()
            self._check_interlock()
            if self.busy or self.stopping or self.latched:
                raise LiftReject('Reference requires a stationary, non-faulted axis.')
            self.poll()
            self._record_checked_reference()
            self.target_mm = None

    def reference_from_frame(self):
        """应急回家锚点:帧物理完好但会话参考被fault清除时,用已标定坐标系重建参考.

        2026-11-02 实机暴露的设计空白:fail()清除 reference/frame_confirmed 后,
        机构停在高位时所有绝对运动被锁, reference_here 又要求下限位开关闭合,
        恢复流程单次限距约18mm, 4米高位实际无法回家.
        与 reference_here 的区别: 那里用下限位开关做物理地标校验; 这里信任
        已标定帧(zones)+编码器绝对位置+精度核验, 把参考直接锚到 zones.lower.
        只允许在行程中段(两限位都不触发, 不靠近端点)且静止时使用;
        不解除键盘确认; 到家后必须在下限位用 reference_here 重新物理对零.
        """
        with self.lock:
            self.cfg.validate_motion()
            if not self.cfg.zones:
                raise LiftReject('Frame re-anchor requires configured raw zones.')
            if self.frame_confirmed:
                raise LiftReject('Frame already confirmed; use reference_here at the lower limit.')
            if self.armed or self.busy or self.stopping or self.latched:
                raise LiftReject('Re-anchor requires a disabled, idle, non-faulted axis.')
            self._check_interlock()
            self.poll()
            if self.sdo.read(0x6410, sub=3) != self.cfg.counts:
                raise LiftError('Drive feedback precision differs from configured counts per revolution.')
            if abs(self.velocity) > self.cfg.velocity_raw(1):
                raise LiftReject('Axis must be stationary before re-anchoring.')
            lower, upper = self._limits()
            if lower or upper:
                raise LiftReject('At a travel limit; use reference_here (lower) or inspect (upper).')
            tolerance = self.cfg.coordinate_tolerance * self.cfg.counts / self.cfg.mm_rev
            if not (self.cfg.zones.lower + tolerance <= self.position
                    <= self.cfg.zones.upper - tolerance):
                raise LiftReject('Position outside commissioned raw frame; cannot re-anchor.')
            self.reference = self.cfg.zones.lower
            self.frame_confirmed = True
            self.target_mm = None
            self.last_error = ('Reference re-anchored from commissioned frame; '
                               'physically re-sync with reference_here at the lower limit.')

    def recover_to_lower_limit(self, rpm=50, timeout_s=10):
        """启动受监督的回下限位恢复:未使能/空闲/无故障时慢速下行至下限位触发.

        与正常运动同等待遇(复盘4.4):入口检查底盘联锁/工作制预算/限位/位置,
        使能握手与节点保护统一复用_enable_drive,运行期由poll持续监督故障/模式/
        方向/预算,不全程独占控制锁,/lift/stop可中断.
        服务返回只代表已启动;完成情况与故障看status/busy.完成后机构静止在下限位
        且未使能,需显式reference_here建立会话参考.
        不屏蔽硬限位,不清编码器,不扩大普通行程,不自动续跑旧目标.
        """
        with self.lock:
            self.cfg.validate_motion(require_travel=False)
            if self.armed or self.busy or self.stopping or self.latched or self.recovering:
                raise LiftReject('Recovery requires a disabled, idle, non-faulted axis.')
            if not self.cfg.zones:
                raise LiftReject('Recovery requires configured raw zones.')
            if not 1 <= rpm <= 100:
                raise LiftReject('Recovery speed must be within 1..100 rpm.')
            self._check_interlock()
            self.poll()
            lower, upper = self._limits()
            if lower and upper:
                raise LiftError('Both travel limits active; inspect wiring/IO configuration.')
            if lower:
                raise LiftReject('Lower limit already active; call reference_here directly.')
            if upper:
                raise LiftReject('Upper limit active; manual inspection required.')
            tolerance = self.cfg.coordinate_tolerance * self.cfg.counts / self.cfg.mm_rev
            if self.position <= self.cfg.zones.lower + tolerance:
                raise LiftReject('Position already at/below lower reference; check wiring/sensor.')
            self.took_control = True
            self._enable_drive(3)
            down_raw = self.cfg.velocity_raw(rpm)
            self.recover_velocity = -down_raw if self.cfg.direction == 1 else down_raw
            self._write(0x60FF, self.recover_velocity, size=4, signed=True)
            self.recover_start = self.position
            self.recover_deadline = time.monotonic() + timeout_s
            self.recover_halt_started = None
            self.armed = self.recovering = self.busy = True
            self.last_error = 'Recovery descending; confirm lower limit and standstill in /lift/status.'

    def home_to_lower_limit(self, cruise_rpm=100, approach_rpm=100):
        """显式全程收回，使用已核验的本会话参考；到下限位后复核物理零点。

        默认100rpm。回执只表示启动，不清编码器。
        """
        with self.lock:
            self.cfg.validate_motion()
            cruise = finite(cruise_rpm, 'home cruise speed')
            approach = finite(approach_rpm, 'home approach speed')
            cap = min(self.cfg.max_rpm, 1000, self.cfg.max_speed * 60 / self.cfg.mm_rev)
            if not 1 <= approach <= min(cruise, 100) or cruise > cap:
                raise LiftReject('Home speeds require 1 <= approach <= 100 and approach <= cruise <= cap.')
            if not self.cfg.zones or not self.frame_confirmed:
                raise LiftReject('Home requires an explicitly confirmed retained encoder frame.')
            if self.armed or self.busy or self.stopping or self.latched:
                raise LiftReject('Home requires a disabled, idle, non-faulted axis.')
            self._check_escape_interlock()
            self.poll()
            if self.word & 4:
                raise LiftReject('Drive reports operation enabled despite idle session; inspect control ownership.')
            lower, upper = self._limits()
            if upper:
                raise LiftError('Upper or both travel limits active; inspect wiring before home.')
            if abs(self.velocity) > self.cfg.velocity_raw(1):
                raise LiftReject('Axis must be stationary before home.')
            if self.sdo.read(0x6410, sub=3) != self.cfg.counts:
                raise LiftError('Home feedback precision differs from confirmed frame.')
            tolerance = self.cfg.coordinate_tolerance * self.cfg.counts / self.cfg.mm_rev
            if not self.cfg.zones.lower - tolerance <= self.position <= self.cfg.zones.upper + tolerance:
                raise LiftError('Home position outside confirmed raw frame.')
            if lower:
                if abs(self.position - self.cfg.zones.lower) > tolerance:
                    raise LiftError('Lower switch does not match confirmed raw frame.')
                self._record_checked_reference()
                self.last_error = 'Already stationary at lower switch; no motion requested.'
                return
            if self.position <= self.cfg.zones.lower:
                raise LiftReject('At/below configured lower count without lower switch; descent blocked.')
            distance = (self.position - self.cfg.zones.lower) * self.cfg.mm_rev / self.cfg.counts
            timeout = max(5, distance / (approach * self.cfg.mm_rev / 60) + 5)
            if timeout > 1800:
                raise LiftReject('Home duration exceeds 1800s; inspect speed/distance first.')
            self.took_control = True
            self._enable_drive(3)
            self.poll()
            self._check_escape_interlock()
            reason = self.home_running_interlock()
            if reason:
                raise LiftError(reason)
            if any(self._limits()):
                raise LiftError('Travel limit changed during home enable; inspect before retry.')
            self.home_cruise, self.home_approach = cruise, approach
            self.home_lowest = self.position
            self.home_progress_position, self.home_progress_time = self.position, time.monotonic()
            self.recover_start = self.position
            self.recover_deadline = time.monotonic() + timeout
            self.recover_halt_started = None
            self.home_active = self.armed = self.recovering = self.busy = True
            self.home_finish_deadline = self.home_stable_since = None
            self.home_stable_last = None
            self.home_stable_samples = 0
            self.command_rpm = 0
            self.home_speed_step_at = None
            self._set_home_speed()
            self.last_error = 'Home descending under supervision; confirm lower limit and standstill.'

    def _set_home_speed(self):
        requested = (self.home_approach if
                     self.position <= self.cfg.home_slow_boundary(self.home_cruise) else self.home_cruise)
        rpm = min(requested, self._speed_cap())
        # 起动先给50rpm，随后每100ms最多增加25rpm。超速保护值不变。
        now = time.monotonic()
        previous = abs(self.command_rpm)
        if self.home_speed_step_at is None:
            rpm = min(rpm, 50)
            self.home_speed_step_at = now
        elif rpm > previous:
            rpm = min(rpm, previous + 25) if now - self.home_speed_step_at >= .1 else previous
            if rpm > previous:
                self.home_speed_step_at = now
        self.command_rpm = -rpm
        self.recover_velocity = -self.cfg.velocity_raw(rpm)
        self._write(0x60FF, self.recover_velocity, size=4, signed=True)

    def interrupt_home(self):
        """RB 显式接管受监督收回。保留可信参考，零速后由原失能流程确认停稳。"""
        with self.lock:
            if self.latched or not self.frame_confirmed:
                raise LiftReject('Cannot resume manual control with a fault or unconfirmed frame.')
            if self.home_finish_deadline is not None:
                self.poll()
                if self.home_finish_deadline is not None:
                    raise LiftReject('Home is verifying disabled standstill; wait for completion.')
                return
            if not self.recovering:
                if (self.home_interrupted and self.armed and self.control_mode == 3
                        and not self.command_rpm and not self.key_direction and not self.stopping):
                    return  # 上次RB已取消下降，但停稳等待超时，本次仅重试失能确认。
                if self.armed or self.busy or self.stopping:
                    raise LiftReject('No supervised home to interrupt; inspect axis state.')
                return  # 收回已完成，允许同一次RB继续确认和使能。
            if not self.home_active or not self.armed or self.control_mode != 3:
                raise LiftReject('Only supervised full home can be interrupted with RB.')
            self.poll()
            self._write(0x60FF, 0, size=4, signed=True)
            self.manual_generation += 1
            self.recovering = self.home_active = False
            self.home_interrupted = True
            self.recover_velocity = self.command_rpm = self.key_direction = 0
            self.key_time = None
            self.neutral_required = True
            self.keyboard_confirmed = True
            self.busy = abs(self.velocity) > self.cfg.velocity_raw(1)
            self.last_error = 'Home interrupted by RB; waiting for measured standstill.'

    def _recover_poll(self):
        """恢复下行的周期监督:到限位后清零速度,确认停稳再撤使能.

        超时,反向,上限位触发,模式丢失都按故障处理;每拍重申下行速度,
        外部清零(如keyboard_stop)不能悄悄冻结恢复,彻底停止用/lift/stop.
        """
        if self.home_active:
            reason = self.home_running_interlock()
            if reason:
                raise LiftError(reason)
            if abs(self.velocity) > self.cfg.velocity_raw(self.home_cruise * 1.25 + 1):
                detail = 'Home feedback speed exceeds requested envelope: actual={:.2f}rpm limit={:.2f}rpm.'.format(
                    self.velocity * 1875 / (512 * self.cfg.counts), self.home_cruise * 1.25 + 1)
                # 126rpm 仍立即停车。仅小幅同向超调可在重新确认后由操作者接管。
                retry_cap = min(self.cfg.max_rpm, self.home_cruise * 1.5 + 1)
                if (self.velocity < 0 and abs(self.velocity) <= self.cfg.velocity_raw(retry_cap)
                        and not self._limits()[1]
                        and self.position <= self.home_lowest + self._tolerance_counts()):
                    raise HomeSupervisionStop(detail)
                raise LiftError(detail + ' Severe/reversed feedback: inspect drive.')
            if self.position > self.home_lowest + self._tolerance_counts():
                raise LiftError('Home reversed away from the lower limit.')
            self.home_lowest = min(self.home_lowest, self.position)
        if self.sdo.read(0x6061, size=1, signed=True) != 3:
            raise LiftError('Recovery lost profile velocity mode.')
        lower, upper = self._limits()
        if upper:
            raise LiftError('Upper limit active during recovery descent; inspect wiring/sensor.')
        if not lower and self.recover_halt_started is not None:
            raise LiftError('Lower limit released during recovery stopping; inspect before retry.')
        if self.home_active:
            tolerance = self.cfg.coordinate_tolerance * self.cfg.counts / self.cfg.mm_rev
            if lower and abs(self.position - self.cfg.zones.lower) > tolerance:
                raise LiftError('Lower switch triggered away from confirmed lower reference.')
            if self.position < self.home_progress_position - 100:
                self.home_progress_position, self.home_progress_time = self.position, time.monotonic()
            elif not lower and time.monotonic() - self.home_progress_time > 5:
                raise LiftError('Home stalled without downward progress for 5 seconds.')
        if ((self.position - self.recover_start) * self.cfg.direction
                > self._tolerance_counts()):
            raise LiftError('Recovery moved away from the lower limit; aborting.')
        if not lower:
            if time.monotonic() > self.recover_deadline:
                raise LiftError('Lower limit not reached within recovery timeout.')
            if self.home_active:
                self._set_home_speed()
            else:
                self._write(0x60FF, self.recover_velocity, size=4, signed=True)
            return
        self._write(0x60FF, 0, size=4, signed=True)
        self.command_rpm = 0
        if self.recover_halt_started is None:
            self.recover_halt_started = time.monotonic()
        if abs(self.velocity) > self.cfg.velocity_raw(1):
            if time.monotonic() > self.recover_halt_started + 2:
                raise LiftError('Recovery stop did not reach standstill within 2 seconds.')
            return
        self._write(0x6040, 0x0007)
        self._wait_word(lambda w: w & 0x6F == 0x23)
        self._write(0x6040, 0x0006)
        self._wait_word(lambda w: w & 0x6F == 0x21)
        # 进程存活期间guard帧继续流动;撤防100C会让重新使能后的运动被判通信中断.
        self.armed = False
        self.command_rpm = 0
        self.recover_velocity = 0
        if self.home_active:
            # 保持回位互锁，直到后续连续反馈证实下限位、停稳与失能。
            self.home_finish_deadline = time.monotonic() + 2
            self.home_stable_since = None
            self.home_stable_last = None
            self.home_stable_samples = 0
            self.last_error = 'Home verifying lower limit after disable.'
        else:
            self.recovering = self.busy = False
            self.last_error = 'Recovery complete at lower limit; call reference_here to establish reference.'

    def _verify_home_finish(self):
        now = time.monotonic()
        lower, upper = self._limits()
        tolerance = self.cfg.coordinate_tolerance * self.cfg.counts / self.cfg.mm_rev
        if self.word & 4 or upper or abs(self.position - self.cfg.zones.lower) > tolerance:
            raise LiftError('Unsafe home final feedback: SW=0x{:04X} counts={} limits={}/{}.'
                            .format(self.word, self.position, lower, upper))
        reason = self.home_running_interlock()
        if reason:
            raise LiftError(reason)
        if abs(self.velocity) > self.cfg.velocity_raw(self.home_cruise * 1.25 + 1):
            raise LiftError('Excessive speed after home disable.')
        if now >= self.home_finish_deadline:
            raise HomeSupervisionStop('Home final standstill/lower switch not stable in 2s: '
                                      'counts={} velocity_raw={} lower={}.'
                                      .format(self.position, self.velocity, lower))
        if lower and abs(self.velocity) <= self.cfg.velocity_raw(1):
            if self.home_stable_last is None or now - self.home_stable_last > .35:
                self.home_stable_since = now
                self.home_stable_samples = 0
            self.home_stable_last = now
            self.home_stable_samples += 1
            if self.home_stable_samples >= 3 and now - self.home_stable_since >= .2:
                self._record_checked_reference()
                self.home_finish_deadline = self.home_stable_since = None
                self.home_stable_last = None
                self.home_active = self.recovering = self.busy = False
                self.last_error = 'Recovery complete at lower limit; physical reference verified.'
                return
        else:
            self.home_stable_since = self.home_stable_last = None
            self.home_stable_samples = 0

    def acknowledge_home_stop(self):
        """RB 只确认可恢复的软件回位停止。真实驱动故障及参考丢失仍需处理。"""
        with self.lock:
            self.cfg.validate_motion()
            if not self.home_retryable or not self.frame_confirmed or self.reference is None:
                raise LiftReject('Home stop has no retained verified reference.')
            self.poll()
            if self.stopping or self.armed or self.word & 4 or abs(self.velocity) > self.cfg.velocity_raw(1):
                raise LiftReject('Home stop: wait for disabled standstill.')
            reason = self.recovery_interlock()
            if reason:
                raise LiftReject(reason)
            lower, upper = self._limits()
            if lower and not upper:
                self._record_checked_reference()
            else:
                self._confirm_midair(upper)
            self.latched = self.home_retryable = False
            self.keyboard_confirmed = True
            self.last_error = 'Operator acknowledged verified home supervision stop.'

    def _check_escape_interlock(self):
        reason = self.recovery_interlock()
        if reason:
            raise LiftError(reason)

    def escape_upper_limit(self, rpm=50, timeout_s=10):
        """显式上端释放:只下行,最多10s/20mm,回到正常边界后停稳并保持使能.

        不要求已有会话参考,但必须核对已标定原始帧和精度;不自动建参考或回到底部.
        服务回执只代表启动;holding状态确认停稳,显式disable后才可重新确认参考.
        """
        with self.lock:
            self.cfg.validate_motion()
            rpm, timeout_s = finite(rpm, 'escape rpm'), finite(timeout_s, 'escape timeout')
            if not 0 < rpm <= 100 or not 0 < timeout_s <= 10:
                raise LiftReject('Upper escape requires 0<rpm<=100 and 0<timeout<=10s.')
            if self.armed or self.busy or self.stopping or self.latched or self.recovering:
                raise LiftReject('Upper escape requires a disabled, idle, non-faulted axis.')
            if not self.cfg.zones:
                raise LiftReject('Upper escape requires commissioned raw zones.')
            self._check_escape_interlock()
            self.poll()
            lower, upper = self._limits()
            if lower or not upper:
                raise LiftReject('Upper escape requires ONLY the upper limit active.')
            if abs(self.velocity) > self.cfg.velocity_raw(1):
                raise LiftReject('Axis must be stationary before upper escape.')
            if self.sdo.read(0x6410, sub=3) != self.cfg.counts:
                raise LiftError('Drive feedback precision differs from configured counts per revolution.')
            zones = self.cfg.zones
            tolerance = self.cfg.coordinate_tolerance * self.cfg.counts / self.cfg.mm_rev
            if not zones.upper - tolerance <= self.position <= zones.upper + tolerance:
                raise LiftReject('Upper switch position is outside the commissioned raw frame.')
            target = min(zones.upper_stop,
                         zones.lower + math.floor(self.cfg.travel * self.cfg.counts / self.cfg.mm_rev))
            if not zones.lower_stop < target < self.position or (
                    (self.position - target) * self.cfg.mm_rev / self.cfg.counts > 20):
                raise LiftReject('Upper escape cannot reach normal travel within its 20mm bound.')
            rpm = min(rpm, self._speed_cap(), 100)
            self.upper_escape_start, self.upper_escape_target = self.position, target
            self.upper_escape_lowest = self.position
            self.upper_escape_hold_position = None
            self.upper_escape_rpm = rpm
            self.upper_escape_released = False
            self.upper_escape_phase = 'starting'
            self.busy = self.took_control = True  # 首次写入前即可由stop接管部分使能失败.
            try:
                self._enable_drive(3)
                self.armed = True
                self.poll()  # 握手期间反馈/底盘状态可能变化,首次非零指令前再核验.
                self._check_escape_interlock()
                self.upper_escape_deadline = time.monotonic() + timeout_s
                self.upper_escape_phase = 'descending'
                self._write(0x60FF, -self.cfg.velocity_raw(rpm), size=4, signed=True)
                self.command_rpm = -rpm
                self.key_direction = 0
                self.key_time = None
                self.neutral_required = True
                self.last_error = 'Upper escape descending; completion requires holding status.'
            except (CanError, OSError, LiftError, ValueError, OverflowError):
                self.fail('Upper escape startup failed; inspect drive before resetting.')
                raise

    def _halt_upper_escape(self, reason):
        self._write(0x60FF, 0, size=4, signed=True)
        self.command_rpm = 0
        if self.upper_escape_phase == 'holding':
            # 重复暂停/键盘中立不能重建保持锚点,也不能重置速度去抖时钟.
            self.last_error = reason
            return
        if self.upper_escape_phase != 'halting':
            self.upper_escape_halt_deadline = time.monotonic() + 2
        self.upper_escape_phase = 'halting'
        self.busy = True  # 反馈确认停稳后才进入holding,不能因写入成功提前结束.
        self.last_error = reason

    def _upper_escape_poll(self):
        """独立的下行/停车/保持状态;不进入需要键盘确认的普通速度分支."""
        self._check_escape_interlock()
        if self.sdo.read(0x6061, size=1, signed=True) != 3:
            raise LiftError('Upper escape lost profile velocity mode.')
        if abs(self.velocity) > self.cfg.velocity_raw(100):
            raise LiftError('Upper escape feedback exceeds 100rpm.')
        if self.upper_escape_phase != 'holding' and self.velocity > self.cfg.velocity_raw(1):
            raise LiftError('Upper escape feedback moved in the wrong direction.')
        if self.position > self.upper_escape_lowest + self._tolerance_counts():
            raise LiftError('Upper escape reversed away from its lowest position.')
        self.upper_escape_lowest = min(self.upper_escape_lowest, self.position)
        tolerance = self.cfg.coordinate_tolerance * self.cfg.counts / self.cfg.mm_rev
        if (self.sdo.read(0x6410, sub=3) != self.cfg.counts or
                not self.cfg.zones.lower - tolerance <= self.position <= self.cfg.zones.upper + tolerance):
            raise LiftError('Upper escape encoder frame/precision changed.')
        lower, upper = self._limits()
        if lower or (self.upper_escape_released and upper):
            raise LiftError('Unexpected travel limit during upper escape.')
        self.upper_escape_released = self.upper_escape_released or not upper
        delta_mm = (self.upper_escape_start - self.position) * self.cfg.mm_rev / self.cfg.counts
        if delta_mm < -self.cfg.tolerance or delta_mm > 20:
            raise LiftError('Upper escape exceeded direction/distance bound.')
        if self.upper_escape_phase == 'descending':
            if self.upper_escape_released and self.position <= self.upper_escape_target:
                self._halt_upper_escape('Upper limit released inside normal travel; confirming standstill.')
            elif time.monotonic() >= self.upper_escape_deadline:
                raise LiftError('Upper escape timeout; switch/normal travel not reached.')
            else:
                self.upper_escape_rpm = min(self.upper_escape_rpm, self._speed_cap(), 100)
                self.command_rpm = -self.upper_escape_rpm
                self._write(0x60FF, -self.cfg.velocity_raw(self.upper_escape_rpm), size=4, signed=True)
                return
        if self.upper_escape_phase == 'halting':
            self._write(0x60FF, 0, size=4, signed=True)
            if abs(self.velocity) > self.cfg.velocity_raw(1):
                if time.monotonic() >= self.upper_escape_halt_deadline:
                    raise LiftError('Upper escape halt failed to reach standstill.')
                return
            self.upper_escape_phase = 'holding'
            self.upper_escape_hold_position = self.position
            self.upper_escape_drift_since = None
            self.busy = False
            self.last_error += ' Holding enabled; explicitly disable before confirming coordinates.'
        elif self.upper_escape_phase == 'holding':
            # 位置漂移瞬时判;速度超阈值需持续0.5s——零速保持对抗弹簧负载时
            # 伺服速度读数在阈值附近抖动(2026-11-04实机单次-1.04rpm误报).
            if abs(self.position - self.upper_escape_hold_position) > self._tolerance_counts():
                raise LiftError('Upper escape holding lost standstill/position.')
            if abs(self.velocity) > self.cfg.velocity_raw(1):
                if self.upper_escape_drift_since is None:
                    self.upper_escape_drift_since = time.monotonic()
                elif time.monotonic() - self.upper_escape_drift_since >= 0.5:
                    raise LiftError('Upper escape holding lost standstill/position.')
            else:
                self.upper_escape_drift_since = None

    def _record_checked_reference(self):
        """位置/键盘共用核验,不能把新零点套入旧的绝对计数速度区."""
        lower, upper = self._limits()
        if not lower or upper:
            raise LiftReject('Reference requires the real lower limit only.')
        if abs(self.velocity) > self.cfg.velocity_raw(1):
            raise LiftReject('Axis must be stationary before confirming coordinates.')
        self.reference = None
        self.frame_confirmed = self.keyboard_confirmed = False
        if self.sdo.read(0x6410, sub=3) != self.cfg.counts:
            raise LiftError('Drive feedback precision differs from configured counts per revolution.')
        if self.cfg.zones:
            tolerance = self.cfg.coordinate_tolerance * self.cfg.counts / self.cfg.mm_rev
            if abs(self.position - self.cfg.zones.lower) > tolerance:
                raise LiftError('Lower position does not match configured raw frame: '
                                'actual={} expected={} delta={} tolerance={:.0f} counts.'.format(
                                    self.position, self.cfg.zones.lower,
                                    self.position - self.cfg.zones.lower, tolerance))
        self.reference = self.position
        self.frame_confirmed = True

    def move(self, value_mm, speed_mm_s, jog=False):
        """开始有限位置运动;jog为相对毫米步长,否则为从零点算起的高度."""
        with self.lock:
            self.cfg.validate_motion()
            if self.cfg.zones and not self.frame_confirmed:
                raise LiftReject('Confirm the lower raw-coordinate frame before any position move or jog.')
            if self.control_mode != 1:
                raise LiftReject('Position services require position mode; stop and explicitly re-enable first.')
            if not self.armed or self.latched or self.busy or self.stopping:
                raise LiftReject('Axis must be enabled, idle and free of stop/fault latches.')
            self._check_interlock()
            self.poll()
            value, speed = finite(value_mm, 'distance/height'), finite(speed_mm_s, 'speed')
            if not 0 < speed <= self.cfg.max_speed:
                raise LiftReject('Speed outside configured range.')
            if jog:
                # 未记录零点也可做受限调试点动,此时只能依赖已验证的硬件限位.
                if not 0 < abs(value) <= self.cfg.jog_max:
                    raise LiftReject('Jog exceeds max_jog_mm or is zero.')
                delta_mm = value
                target = self.position + round(value * self.cfg.counts / self.cfg.mm_rev) * self.cfg.direction
            else:
                # 绝对高度必须有有效会话零点,换算结果仍是电机原始inc.
                if self.reference is None:
                    raise LiftReject('No lower reference. Call reference_here at lower limit first.')
                if not 0 <= value <= self.cfg.travel:
                    raise LiftReject('Height outside configured travel.')
                delta_mm = value - self._height(self.position)
                target = self.reference + round(value * self.cfg.counts / self.cfg.mm_rev) * self.cfg.direction
            if not -0x80000000 <= target <= 0x7FFFFFFF:
                raise LiftError('Target overflows int32. Never wrap encoder counts.')
            if target == self.position:
                raise LiftReject('Move rounds to zero encoder counts.')
            if self.cfg.zones:
                zones = self.cfg.zones
                frame_tolerance = self.cfg.coordinate_tolerance * self.cfg.counts / self.cfg.mm_rev
                if not zones.lower - frame_tolerance <= self.position <= zones.upper + frame_tolerance:
                    raise LiftError('Position outside configured raw-coordinate frame.')
                if not min(self.position, zones.lower_stop) <= target <= max(self.position, zones.upper_stop):
                    raise LiftReject('Position target crosses inset normal endpoints.')
            target_height = self._height(target)
            if target_height is not None and not 0 <= target_height <= self.cfg.travel:
                raise LiftReject('Target crosses software travel boundary.')
            lower, upper = self._limits()
            if (delta_mm < 0 and lower) or (delta_mm > 0 and upper):
                raise LiftReject('Requested direction blocked by active limit.')
            rpm = speed * 60 / self.cfg.mm_rev  # mm/s -> 电机rpm.
            if rpm > self.cfg.max_rpm:
                raise LiftReject('Requested speed exceeds max_motor_rpm.')
            rpm = self._profile_rpm(rpm, delta_mm)
            effective_speed = rpm * self.cfg.mm_rev / 60
            if abs(delta_mm) / effective_speed + 2 > self.cfg.timeout:
                raise LiftReject('Move exceeds timeout; use smaller steps or verify timeout.')
            # 绝对定位握手:先2F清激活位并等bit12清零,再写速度/目标,
            # 最后3F产生bit4上升沿,等bit12确认接收.此回执不是到位信号.
            # 暂停后保持bit8清bit4,装入新目标,最后3F才解除暂停,不能恢复旧任务.
            self._write(0x6040, 0x012F if self.position_halted else 0x002F)
            self._wait_word(lambda w: not w & 0x1000)
            self._write(0x6081, self.cfg.velocity_raw(rpm), size=4)
            self._write(0x607A, target, size=4, signed=True)
            self._check_interlock()
            current_rpm = self._profile_rpm(rpm, delta_mm)
            if current_rpm < rpm:
                rpm = current_rpm
                self._write(0x6081, self.cfg.velocity_raw(rpm), size=4)
            self._write(0x6040, 0x003F)
            self._wait_word(lambda w: bool(w & 0x1000))
            self.target, self.target_mm = target, target_height
            self.position_rpm = rpm
            self.busy = True
            self.move_started = time.monotonic()
            self.position_halted = False

    def move_top_height(self, height_m):
        """目标是顶端总高度(米),不是本次增量,也不是直接编码器坐标."""
        with self.lock:
            if self.cfg.initial_top_height is None:
                raise LiftReject('Measure and fill initial_top_height_m before requesting top height.')
            height = finite(height_m, 'target top height')
            extension_mm = finite((height - self.cfg.initial_top_height) * 1000, 'extension')
            if extension_mm < 0:
                raise LiftReject('Target top height is below initial_top_height_m.')
            if self.reference is None:
                raise LiftReject('No lower reference; establish stationary lower-limit session reference first.')
            if self.cfg.zones:
                raw_target = self.reference + round(extension_mm * self.cfg.counts / self.cfg.mm_rev) * self.cfg.direction
                if not self.cfg.zones.lower_stop <= raw_target <= self.cfg.zones.upper_stop:
                    raise LiftReject('Top-height target is outside inset normal travel.')
            self.move(extension_mm, self.cfg.max_rpm * self.cfg.mm_rev / 60)

    def confirm_keyboard_coordinates(self, resume=False):
        """核验本会话计数框架。RB可复核本节点已拥有且停稳的手动轴。"""
        with self.lock:
            if not self.cfg.zones:
                raise LiftReject('Keyboard configuration is disabled.')
            if self.stopping or self.latched or self.recovering or self.upper_escape_phase:
                raise LiftReject('Stopping, latched or in recovery: ' + self.last_error)
            if self.armed and not (resume and self.control_mode == 3 and self.keyboard_confirmed
                                   and self.frame_confirmed and not self.command_rpm and not self.key_direction):
                raise LiftReject('Confirm coordinates before enabling, while stationary and unlatched.')
            self._check_interlock()
            self.poll()
            if self.busy or abs(self.velocity) > self.cfg.velocity_raw(1):
                raise LiftReject('Wait for measured standstill before confirming coordinates.')
            if not self.armed and self.word & 4:
                raise LiftReject('Drive enabled outside this session; cannot acquire control.')
            lower, upper = self._limits()
            if lower and not upper:
                self._record_checked_reference()
            else:
                self._confirm_midair(upper)
            self.keyboard_confirmed = True

    def _confirm_midair(self, upper):
        """悬空恢复键盘会话:信任本会话reference_from_frame重锚的标定帧.

        比下限位确认弱的核验只能用于恢复,不能用于建立:帧必须本会话已重锚
        (重锚时已做过精度/行程/静止/联锁核验),驱动器未重启由poll的boot_count监督.
        """
        if upper:
            raise LiftReject('Upper limit active; manual inspection required before resuming.')
        if not self.frame_confirmed or self.reference is None:
            raise LiftReject('No verified reference in this session, lower limit inactive; '
                             'reference_from_frame cannot be inferred from raw counts.')
        if abs(self.velocity) > self.cfg.velocity_raw(1):
            raise LiftReject('Axis must be stationary before confirming coordinates.')
        if self.sdo.read(0x6410, sub=3) != self.cfg.counts:
            raise LiftError('Drive feedback precision differs from configured counts per revolution.')
        tolerance = self.cfg.coordinate_tolerance * self.cfg.counts / self.cfg.mm_rev
        # 已有连续反馈的同一帧可以恢复下端内侧的手动控制。建新帧的边距不变，
        # 仍由SpeedZones阻止向下越过内缩边界。上端未经复核，保留原边距。
        if not (self.cfg.zones.lower < self.position
                <= self.cfg.zones.upper - tolerance):
            raise LiftReject('Position outside commissioned raw frame; cannot resume mid-air.')
        self.last_error = 'Mid-air keyboard session resumed on verified frame.'

    def operator_halt(self):
        """跨模式普通停车;位置模式用bit8暂停,不取消使能,也不恢复旧任务."""
        with self.lock:
            self.manual_generation += 1
            if self.upper_escape_phase:
                self._halt_upper_escape('Upper escape cancelled by operator; confirming standstill.')
            elif self.recovering:
                self.stop('Recovery cancelled by operator halt.')
            elif self.armed and self.control_mode == 1:
                if not self.position_halted:
                    self._write(0x6040, 0x012F)
                    self.halt_started = time.monotonic()
                    self.position_halting = self.position_halted = True
                    self.target = self.target_mm = None
                    self.position_rpm = 0
                    self.busy = True  # 下一次真实反馈确认停稳前保持busy.
                self.last_error = 'Position halt requested; confirm standstill in feedback.'
            else:
                self.keyboard_halt()

    def _set_keyboard_rpm(self, rpm):
        if rpm != self.command_rpm:
            raw = 0 if rpm == 0 else self.cfg.velocity_raw(abs(rpm)) * (1 if rpm > 0 else -1)
            if not -0x80000000 <= raw <= 0x7fffffff:
                raise LiftError('Signed velocity target overflows int32.')
            self._write(0x60FF, raw, size=4, signed=True)
            self.command_rpm = rpm

    def keyboard_halt(self, reason='Keyboard stop', require_neutral=True):
        """正常松键/端点停止:带减速度写速度0,保留使能保持力.

        与全局stop的故障锁存不同;不取消使能,不自动复位故障.
        """
        with self.lock:
            if self.upper_escape_phase:
                self._halt_upper_escape('Upper escape cancelled by keyboard; confirming standstill.')
                return
            if self.recovering:
                self.stop('Recovery cancelled by keyboard halt.')
                return
            if self.armed and self.control_mode == 3:
                self._set_keyboard_rpm(0)
            self.key_direction = 0
            self.key_time = None
            self.neutral_required = require_neutral
            self.slow_latched = False
            # 失能后仍可能收到手柄补发的零。实测转速属于反馈，不能凭它创建定位任务。
            if self.armed and self.control_mode == 3:
                self.busy = abs(self.velocity) > self.cfg.velocity_raw(1) if self.cfg.counts else False
            if not self.latched:
                self.last_error = reason

    def keyboard_command(self, direction):
        """方向心跳(-1/0/+1),无队列,无自动使能,换向先停稳并松键."""
        with self.lock:
            if isinstance(direction, bool) or direction not in (-1, 0, 1):
                raise LiftError('Keyboard direction must be -1, 0 or +1.')  # 话题通道异常值,按外部异常锁存.
            if self.upper_escape_phase or self.recovering:
                if direction == 0:
                    self.operator_halt()
                    return
                raise LiftReject('Keyboard motion is blocked during recovery/upper escape.')
            if direction == 0:
                if self.armed and self.control_mode == 3:
                    self.poll()
                stationary = not self.cfg.counts or abs(self.velocity) <= self.cfg.velocity_raw(1)
                self.keyboard_halt('Keyboard neutral', require_neutral=not stationary)
                return
            self.manual_generation += 1
            self.cfg.validate_motion(require_travel=False)
            if not self.cfg.keyboard_enabled or not self.keyboard_confirmed:
                raise LiftReject('Keyboard configuration/session is not confirmed.')
            if not self.armed or self.control_mode != 3 or self.latched or self.stopping:
                raise LiftReject('Explicitly enable keyboard mode first.')
            self.poll()
            if self.neutral_required:
                return  # 长按到限位后不会因为传感器抖动而恢复运动.
            if self.key_direction and direction != self.key_direction:
                self.keyboard_halt('Release arrows and stop before reversing.')
                return
            if self.key_direction == 0:
                if abs(self.velocity) > self.cfg.velocity_raw(1):
                    self.keyboard_halt('Axis must stop before accepting a new direction.')
                    return
                self.slow_latched = False
            self.key_direction, self.key_time = direction, time.monotonic()
            self._keyboard_poll()

    def _keyboard_poll(self):
        if not self.keyboard_confirmed:
            raise LiftError('Keyboard coordinate confirmation lost.')
        zones = self.cfg.zones
        tolerance = self.cfg.coordinate_tolerance * self.cfg.counts / self.cfg.mm_rev
        if not zones.lower - tolerance <= self.position <= zones.upper + tolerance:
            raise LiftError('Feedback outside confirmed raw-coordinate frame.')
        lower, upper = self._limits()
        if lower and upper:
            raise LiftError('Both travel limits active; inspect wiring/IO configuration.')
        if self.key_direction and (self.key_time is None or
                time.monotonic() - self.key_time > self.cfg.keyboard_timeout):
            self.keyboard_halt('Keyboard heartbeat expired; release arrows before resuming.')
        if self.key_direction and not self.neutral_required:
            zone_rpm = zones.rpm(self.position, self.key_direction, lower, upper)
            if zone_rpm == 0:
                self.keyboard_halt('Directional endpoint/limit reached; release arrows.')
            else:
                # 慢速锁存只看位置分区(接近端点),不能看底盘限速后的rpm——
                # moving_max_rpm与approach同为100,底盘抖动会误锁慢速直到松键.
                self.slow_latched = self.slow_latched or abs(zone_rpm) <= zones.slow
                rpm = min(abs(zone_rpm), self._speed_cap()) * self.key_direction
                if self.slow_latched:
                    rpm = min(abs(rpm), zones.slow) * self.key_direction
                self._set_keyboard_rpm(rpm)
        self.busy = self.command_rpm != 0 or abs(self.velocity) > self.cfg.velocity_raw(1)

    def stop(self, reason='Operator stop'):
        """锁住后续运动并下发000B;返回True只表示停机写入得到SDO回执."""
        with self.lock:
            was_writing = self.armed or self.guard_active or self.busy
            self.stopping = self.stopping or was_writing
            self.busy = self.armed = False
            self.target = self.target_mm = None
            self.latched = True
            self.home_retryable = False
            self.last_error = reason
            self.key_direction = 0
            self.key_time = None
            self.neutral_required = True
            self.command_rpm = 0
            self.position_rpm = 0
            self.recovering = False
            self.home_active = False
            self.home_finish_deadline = self.home_stable_since = None
            self.home_stable_last = None
            self.home_stable_samples = 0
            self.recover_velocity = 0
            self.upper_escape_phase = ''
            confirmed = False
            self.position_halting = self.position_halted = False
            self.halt_started = None
            if was_writing:
                try:
                    self._write(0x6040, 0x000B)
                    confirmed = True
                except (CanError, OSError):
                    self.sdo.emergency_stop_unconfirmed()
                    self.guard_active = False
            return confirmed

    def disable(self):
        """确认定位结束/停稳后取消使能;取消后电机可能失去保持力.

        进程存活期间guard帧继续流动(不撤防):实机验证disable时撤防100C
        会让下次重新使能后的运动被驱动器判"CAN总线中断"(EMCY 0x8100, 2026-10-28).
        """
        with self.lock:
            self.poll()
            if self.busy or self.stopping or (self.cfg.counts and abs(self.velocity) > self.cfg.velocity_raw(1)):
                raise LiftReject('Stop first, then confirm stationary before disabling.')
            if self.word & 4 and not self.armed:
                raise LiftReject('Drive enabled outside this session; disable not confirmed.')
            if self.armed or self.guard_active:
                self._write(0x6040, 0x0006)
                self._wait_word(lambda w: not w & 4)
            self.armed = False
            self.upper_escape_phase = ''

    def reset(self):
        """人工故障复位;保持不使能,撤销旧参考,不恢复被中断的目标."""
        with self.lock:
            self.cfg.validate_motion(require_travel=False)
            self._check_interlock()
            if self.sdo.poisoned:
                raise LiftReject('Invalid CAN session. Wait for communication recovery: ' + self.last_can_error)
            # 即使故障字非零也可直接读状态/速度，必须确认轴未使能且停稳才允许人工复位。
            self.word = self.sdo.read(0x6041, size=2)
            self.velocity = self.sdo.read(0x606C, signed=True)
            if self.word & 4 or abs(self.velocity) > self.cfg.velocity_raw(1):
                raise LiftReject('Drive must report disabled standstill before reset.')
            if self.stopping:
                self.word = self.sdo.read(0x6041, size=2)
                self.velocity = self.sdo.read(0x606C, signed=True)
                if not self.word & 4 and abs(self.velocity) <= self.cfg.velocity_raw(1):
                    self.stopping = False
            if self.armed or self.busy or self.stopping:
                raise LiftReject('Disable axis before resetting.')
            self._write(0x6040, 0x0086)
            self._write(0x6040, 0x0006)
            self.sdo.emcy = 0
            self.latched = False
            self.home_retryable = False
            self.can_reconnect_pending = False
            self.reference = None
            self.keyboard_confirmed = False
            self.frame_confirmed = False
            self.last_error = ''
            self.poll()

    def status(self):
        """供ROS发布的快照;busy也包含尚未确认停稳的stopping阶段."""
        lower, upper = self._limits()
        height_mm = self._height(self.position)
        initial = self.cfg.initial_top_height
        valid = self.connected and not self.sdo.poisoned
        return dict(connected=valid, feedback_valid=valid,
                    can_poisoned=self.sdo.poisoned, can_reconnect_pending=self.can_reconnect_pending,
                    last_can_error=self.last_can_error or self.sdo.poison_reason,
                    startup_counts=self.startup_counts,
                    drive_enabled=(bool(self.word & 4) if not self.sdo.poisoned else None),
                    last_drive_enabled=bool(self.word & 4),
                    velocity_rpm=(self.velocity * 1875 / (512 * self.cfg.counts)
                                  if self.cfg.counts and not self.sdo.poisoned else None),
                    enabled=self.armed, busy=self.busy or self.stopping or bool(
                        not self.armed and self.cfg.counts and abs(self.velocity) > self.cfg.velocity_raw(1)),
                    stopping=self.stopping,
                    referenced=self.reference is not None, reference_counts=self.reference,
                    home_active=self.home_active, home_interrupted=self.home_interrupted,
                    home_verifying=self.home_finish_deadline is not None,
                    home_retryable=self.home_retryable,
                    position_counts=self.position, position_mm=self._height(self.position),
                    target_mm=self.target_mm, velocity_raw=self.velocity,
                    statusword=self.word, digital_inputs=self.inputs,
                    lower_limit=lower, upper_limit=upper, error_status=self.error_status,
                    emcy=self.sdo.emcy, stop_latched=self.latched, message=self.last_error,
                    error_status2=self.error_status2, control_mode=self.control_mode,
                    keyboard_confirmed=self.keyboard_confirmed,
                    frame_confirmed=self.frame_confirmed,
                    position_halting=self.position_halting, position_halted=self.position_halted,
                    keyboard_neutral_required=self.neutral_required,
                    commanded_rpm=self.command_rpm,
                    profile_rpm=self.position_rpm,
                    recovering=self.recovering,
                    upper_escape_phase=self.upper_escape_phase,
                    upper_escape_target_counts=self.upper_escape_target,
                    upper_escape_complete=bool(self.upper_escape_phase == 'holding' and not upper
                                               and self.upper_escape_target is not None
                                               and self.position <= self.upper_escape_target),
                    initial_top_height_m=initial,
                    top_height_m=(initial + height_mm / 1000 if initial is not None and height_mm is not None else None),
                    target_top_height_m=(initial + self.target_mm / 1000
                                         if initial is not None and self.target_mm is not None else None),
                    motion_budget_remaining_s=self.budget.remaining,
                    cooldown_remaining_s=self.budget.cooldown_remaining(time.monotonic()))

    def fail(self, reason):
        """异常统一入口:撤销零点,记录原因,并尽力请求停机."""
        if self.sdo.poisoned:
            if self.can_loss_latched:
                return False
            self.can_loss_latched = True
            self.can_reconnect_pending = False
            self.last_can_error = self.sdo.poison_reason or str(reason)
            self.connected = False
            self.reference = None
            self.keyboard_confirmed = self.frame_confirmed = False
            self.manual_generation += 1
            was_writing = self.armed or self.guard_active or self.busy
            result = self.stop('CAN disconnected: ' + self.last_can_error)
            if self.took_control and not was_writing:
                self.sdo.emergency_stop_unconfirmed()
                self.stopping = True
            self.guard_active = False
            return result
        if isinstance(reason, HomeSupervisionStop) and self.frame_confirmed and self.reference is not None:
            if self.stop(str(reason)):
                self.home_retryable = True
                return True
        # 升降故障与CAN链路是不同状态，完整SDO反馈仍可用于报告驱动故障。
        if not isinstance(reason, LiftError):
            self.connected = False
        self.reference = None
        self.keyboard_confirmed = False
        self.frame_confirmed = False
        return self.stop(str(reason))

    @staticmethod
    def _reconnect_feedback(candidate):
        """只读已知对象，不清错误、不发NMT、不设置模式或目标。"""
        return (candidate.read(0x6041, size=2), candidate.read(0x6063, signed=True),
                candidate.read(0x60FD), candidate.read(0x606C, signed=True),
                candidate.read(0x2601, size=2), candidate.read(0x2602, size=2))

    def reconnect_can(self):
        """在独占锁和旧会话失效条件下重建通信；永远不重新执行旧目标。"""
        with self.lock:
            if not self.can_loss_latched or not self.sdo.poisoned:
                raise LiftReject('No invalid transport session to recover.')
            self.guard_active = False
            candidate = self.sdo.fresh_candidate()
            first = self._reconnect_feedback(candidate)
            if self.took_control and (first[0] & 4 or abs(first[3]) > self.cfg.velocity_raw(1)):
                # 只有本进程曾实际接管的轴，才允许在复联后补发原有停止策略。
                candidate.write(0x6040, 0x000B, size=2)
            time.sleep(.1)
            second = self._reconnect_feedback(candidate)
            if self.took_control and (second[0] & 4 or abs(second[3]) > self.cfg.velocity_raw(1)):
                raise CanTransportError('Communication returned but disabled standstill is not confirmed; retrying.')
            if self.took_control:
                time.sleep(.1)
                second = self._reconnect_feedback(candidate)
                if second[0] & 4 or abs(second[3]) > self.cfg.velocity_raw(1):
                    raise CanTransportError('Communication returned but disabled standstill is not stable; retrying.')
            precision = candidate.read(0x6410, sub=3)
            self.sdo = candidate
            self.session_boot = candidate.boot_count
            self.word, self.position, self.inputs, self.velocity, self.error_status, self.error_status2 = second
            self.feedback_position, self.feedback_time = self.position, time.monotonic()
            self.startup_counts = self.position
            self.connected = True
            self.armed = self.busy = False
            self.stopping = bool(self.word & 4 or abs(self.velocity) > self.cfg.velocity_raw(1))
            self.latched = True
            self.can_loss_latched = False
            self.can_reconnect_pending = True
            self.reference = None
            self.frame_confirmed = self.keyboard_confirmed = False
            self.manual_generation += 1
            self.last_error = ('CAN communication recovered; new session requires disabled standstill, '
                               'healthy drive and verified reference. SW=0x{:04X} errors=0x{:04X}/0x{:04X} '
                               'precision={}/{}.'.format(self.word, self.error_status, self.error_status2,
                                                         precision, self.cfg.counts))

    def acknowledge_can_reconnect(self):
        """明确新操作仅解除本地CAN恢复锁；不执行驱动故障复位或旧目标。"""
        with self.lock:
            if not self.can_reconnect_pending or self.sdo.poisoned:
                raise LiftReject('No recovered CAN session awaiting verification.')
            self.cfg.validate_motion(require_travel=False)
            self.poll()
            if self.armed or self.stopping or self.word & 4 or abs(self.velocity) > self.cfg.velocity_raw(1):
                raise LiftReject('CAN recovered: drive must be disabled and stationary.')
            reason = self.recovery_interlock()
            if reason:
                raise LiftReject(reason)
            if self._limits() != (True, False):
                raise LiftReject('CAN recovered: lower switch inactive or ambiguous; establish physical reference first.')
            self._record_checked_reference()
            self.latched = self.can_reconnect_pending = False
            self.keyboard_confirmed = True
            self.last_error = 'CAN recovered; lower physical reference verified by new operator request.'

    def failsafe_halt(self):
        """进程崩溃退出的兜底:本会话接管过驱动器才尽力清零速度指令并关断.

        2026-10-27事故:节点异常退出没走close,驱动器残留mode3+60FF,机构上漂60mm.
        纯只读且未接管的会话退出时不写——另一会话可能正在控制该轴(复盘4.2).
        SDO会话已失效时降级为单向尽力发送;发送成功不代表驱动器已停稳.
        覆盖不到SIGKILL/os._exit/断电/致命信号,那些路径只能靠驱动器自身
        节点保护(名义200ms x 3,未经实测)与独立机械保持.
        """
        if not self.took_control or (self.closed and self.stop_confirmed):
            return
        try:
            with self.lock:
                try:
                    self._write(0x60FF, 0, size=4, signed=True)
                    self._write(0x6040, 0x0006)
                except (CanError, OSError):
                    self.sdo.halt_unconfirmed()
        except Exception:
            pass  # 解释器退出阶段任何异常都不能阻碍进程结束.

    def close(self):
        """退出时请求停止,结束节点保护线程并关闭适配器,不自动再次连接.

        停机得到回执后撤防节点保护(100C=0):干净退出不应在驱动器侧留下
        "CAN总线中断"故障(2026-10-27/28两次重启均复现2602=0x1000);
        停机未确认或崩溃路径绝不撤防,监督超时是它们唯一的驱动器侧兜底.
        """
        self.stop_confirmed = self.stop('Node shutdown')
        if self.stop_confirmed:
            try:
                self._write(0x100C, 0)
            except (CanError, OSError):
                pass
        self.guard_active = False
        self.stop_event.set()
        self.guard_thread.join(timeout=0.5)
        self.sdo.transport.close()
        self.closed = True
