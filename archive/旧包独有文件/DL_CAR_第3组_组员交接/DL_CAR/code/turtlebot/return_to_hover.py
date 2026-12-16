"""Group 3. Attended release and empty retreat at the taught release point."""
import fcntl
import hashlib
import signal
import sys
import time

import arm_control as c
import bottle_pick as p


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def load_plan(arm):
    mac, port = c.identity(), c.port()
    require(mac == '02:00:00:00:00:03' and
            port.name == 'usb-FTDI_FT232R_USB_UART_GROUP003-if00-port0', '设备身份不符')
    for path, expected in [
        (c.CONFIG, '62089a7b4a8a3e66d04f0bcb67205a36957cc336f243752ab65e98c4cefaf9b7'),
        (p.PROFILE, '3692fd15e10c767a4344779dcdce88b809e55895f1d594811abf8506458a1080'),
        (p.DRAFT, '09e4c3a69dc69174db958b13f7b1bc863a966345118357ca8e26a6478d52e2c7'),
    ]:
        require(hashlib.sha256(path.read_bytes()).hexdigest() == expected, '原始配置或示教文件变化')
    binding = p.binding_for(c.load_config(mac, port, arm))
    record = p.read_record(p.PROFILE, binding)
    require({**p.read_record(p.DRAFT, binding), 'sealed': True} == record, '示教记录不一致')
    plan = p.validate_profile(record, p.arm_bounds(arm))
    route, moves, opening, closed, direction = plan
    require(moves == [(14, v) for v in (1676,1702,1728,1753,1779,1812)] and
            route[0][3] == 1651 and (opening,closed,direction) == (5213,6297,1)
            and arm.operating_modes[15] == 5, '手腕路径、开爪参数或模式变化')
    return record, plan


def empty(state, opening):
    jaw = state[15]
    require(jaw['goal'] == opening and abs(jaw['pos']-opening) <= 10
            and abs(jaw['current_ticks']) < 10, '夹爪仍受力或未在示教开位，禁止带瓶回撤')


class ReturnStation(c.Station):
    """Keep the base interlock intact and expose its actual stop condition."""
    def verify(self):
        try:
            super().verify()
        except RuntimeError as exc:
            if not str(exc).startswith('底盘未确认静止'):
                raise
            now = time.monotonic()
            reasons = []
            if self.odom is None:
                reasons.append('缺少有效里程计或时间戳异常')
            else:
                age = now-self.odom[0]
                if age > .6:
                    reasons.append(f'里程计中断 {age:.3f} 秒')
                if self.odom[1] > .008:
                    reasons.append(f'线速度或角速度读数 {self.odom[1]:.5f} 超过 0.008')
            if now-self.commanded < 1.:
                reasons.append('最近一秒收到非零行驶指令')
            raise RuntimeError('底盘检查停止。'+('，'.join(reasons) or str(exc))) from exc


class SupportedRelease(p.PlaceBack):
    """Separate, one-use on-site qualification. Never carry over a terminal answer."""
    session = '00000000-0000-0000-0000-49d0200b52a0'
    marker = c.ROOT/'supported_b54e47de_once.lock'
    previous = c.ROOT/'supported_8e464772_1525.lock'
    contact_window = range(5727,5735)

    def unused(self):
        require(p.boot_id() == self.session, '本次放置现场已失效，禁止跨重启松爪')
        require(not self.marker.exists() and not self.previous.exists(), '松爪已启动过，禁止重复执行')

    def verify(self):
        self.unused()
        st = self.check_pose(self.route[-1])
        for i, goal, pos in zip(p.AXES,(2307,2186,2093,1812),self.route[-1]):
            m = st[i]
            require(m['goal'] == goal and abs(m['pos']-pos) <= 8, f'{i} 号偏离原放置点')
        jaw = st[15]
        require(jaw['goal'] == self.contact.closed and 18 <= jaw['current_ticks'] <= 68
                and jaw['pos'] in self.contact_window and self.arm.read(15,140,4) == self.contact.closed,
                '持瓶状态和本次现场读数不符，停止')
        require(abs(jaw['pos']-self.contact.contact) <= 4, '夹持位置正在变化')
        return st

    @classmethod
    def qualify(cls, arm, station, record, plan):
        contact = p.ContactCheck(*plan[2:])
        readings = []
        for _ in range(15):
            station.verify()
            st = arm.sample(require_torque=True)
            p.check_supply(st)
            require(arm.read(15,102,2) == p.HOLD_CURRENT, '夹爪限流设置变化')
            require(arm.read(15,140,4) == contact.closed, '夹爪轨迹变化')
            jaw = st[15]
            require(jaw['pos'] in cls.contact_window and 18 <= jaw['current_ticks'] <= 68
                    and jaw['goal'] == contact.closed, '夹持状态与本次复测不符')
            contact.observe(jaw)
            readings.append([st[i]['pos'] for i in p.IDS])
            time.sleep(.07)
        require(contact.contact is not None and all(max(v)-min(v)<=3 for v in zip(*readings)),
                '关节或夹爪正在移动')
        task = cls(arm, station, contact, record, plan)
        task.verify()
        return task

    def release(self, operator):
        self.verify()
        if not operator:
            self.wait_for_depth()
            p.emit('【只读通过】持瓶位与示教位置匹配，瓶底承重须从侧面目视核实')
            return False
        require(isinstance(self.station, p.TrialStation) and p.live_console(), '仅限现场前台终端')
        if not self.confirmed_at_origin('SUPPORTED',
                '仅限现场指导下。确认机械臂独立供电未中断、同一瓶子已在原处独立站稳、瓶底完全承重、两指净空且所有人的手已移开。将松爪。'):
            return False
        self.verify()
        require(p.live_console(), '现场终端已断开')
        with self.marker.open('x') as f:
            f.write(str(time.time_ns()))
        self.open_supported()
        require(not self.carrying, '松爪未完成')
        empty(self.check_pose(self.route[-1]), self.opening)
        return True


class TrialRelease(SupportedRelease):
    """Only for the later 16:07 trial. Separate identity, measurement and one-shot."""
    source_stamp = 1797322044255028369
    marker = c.ROOT / f'supported_trial_{source_stamp}.lock'
    contact_window = range(5720,5725)

    def unused(self):
        super().unused()
        require(SupportedRelease.marker.is_file()
                and SupportedRelease.marker.read_text() == '1797321726140824124',
                '上一轮松爪记录不匹配')
        require(0 < time.time_ns()-self.source_stamp < 3600*10**9,
                '本次接续已过期，保持原位')

    def bottle_at_origin(self):
        current = p.observe(self,timeout=5.)
        require(current.get('method')=='aligned_depth' and current.get('frames')==3
                and current.get('stamp_ns',0)>self.source_stamp
                and p.same_target(current,self.target)
                and p.same_target(current,dict(x=.32094027,y=.03364779,z=.11575618)),
                '瓶身与刚才试夹的放置位置不符')
        self.verify()


class EmptyReturn(p.PlaceBack):
    def __init__(self, arm, station, record, plan):
        super().__init__(arm, station, p.ContactCheck(*plan[2:]), record, plan)
        self.carrying = False
        self.taught_opening = self.opening

    def recognize_hold(self):
        # A stop inside slow_axis holds the measured encoder value. Only this
        # recorded release stopped one count on the closed side of its target.
        state = super().sample()
        if state[15]['goal'] == self.taught_opening:
            empty(state, self.taught_opening)
            return
        require(self.taught_opening == 5213 and state[15]['goal'] == 5214
                and not TrialRelease.marker.exists()
                and p.boot_id() == SupportedRelease.session
                and SupportedRelease.marker.is_file()
                and SupportedRelease.marker.read_text() == '1797321726140824124',
                '夹爪仍受力或保持目标不属于本次松爪记录')
        self.opening = 5214
        self.verify()
        p.emit('【松爪后接续】已找到此次停止记录。等待空爪复核，禁止重复松爪。')

    def sample(self):
        state = super().sample()
        empty(state, self.opening)
        if self.opening != self.taught_opening:
            require(abs(state[15]['pos']-5214) <= 2 and abs(state[15]['current_ticks']) <= 2
                    and self.arm.read(15,140,4) == 5214, '停止后夹爪开位、轨迹或受力发生变化')
        return state

    def restore_setpoint(self):
        # Keep the exact accepted high-pose goal for subsequent recheck.
        self.verify()
        require(self.opening == 5214 and self.taught_opening == 5213, '目标变化')
        with p.slow_axis(self.arm, 15) as write:
            self.verify()
            write(15, self.taught_opening)
            self.opening = self.taught_opening
            for _ in range(8):
                time.sleep(.06)
                st = self.check_pose(self.route[-1])
                require(abs(st[15]['pos']-self.opening)<=4, '开位微调反馈变化')
            require(self.arm.read(15,140,4)==self.opening, '开位轨迹未到位')

    def retreat(self, operator):
        self.recognize_hold()
        for _ in range(5):
            self.verify()
            time.sleep(.07)
        self.wait_for_depth()
        if not operator:
            p.emit('【只读通过】空爪位于撤回起点，瓶身位置通过')
            return
        require(isinstance(self.station, p.TrialStation) and p.live_console(), '仅限现场前台终端')
        prompt = '确认瓶子独立站稳、两指已与瓶子完全分离、原路净空，手已移开。'
        if self.opening != self.taught_opening:
            prompt += '先向开爪方向校正 1 刻度，再按原路撤回。'
        else:
            prompt += '空爪沿原路撤回。'
        if not self.confirmed_at_origin('CLEAR', prompt):
            return
        if self.opening != self.taught_opening:
            self.restore_setpoint()
        for k in reversed(range(len(self.moves))):
            self.travel(k+1, k)
        for _ in range(5):
            self.check_pose(self.route[0])
            time.sleep(.07)
        p.emit('【已回到示教开爪高位】')


def main(operator, release=False, trial=False):
    require(not operator or p.live_console(), '请使用现场前台终端')
    c.rclpy.init(signal_handler_options=c.SignalHandlerOptions.NO)
    s = ReturnStation()
    try:
        s.require_off_dock()
        with (c.ROOT/'keyboard.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX|fcntl.LOCK_NB)
            require(c.identity() == '02:00:00:00:00:03' and
                    c.port().name == 'usb-FTDI_FT232R_USB_UART_GROUP003-if00-port0', '设备身份不符')
            arm = c.Arm(c.port())
            try:
                record, plan = load_plan(arm)
                state = arm.sample(require_torque=True)
                p.check_supply(state)
                jaw = state[15]
                p.emit('【只读】', wrist=state[14]['pos'], jaw=jaw['pos'], goal=jaw['goal'],
                       jaw_current=jaw['current_ticks'], wrist_path=[r[3] for r in plan[0][-2::-1]])
                handler = TrialRelease if trial else SupportedRelease
                if release and handler.marker.exists():
                    raise RuntimeError('本次松爪已经启动过，勿重复松爪。若瓶子已独立站稳且两指分离，使用不带 -Release 的空爪回撤。')
                s.ready()
                monitor = p.TrialStation(s) if operator else s
                if operator:
                    monitor.ready()
                if release:
                    task = handler.qualify(arm, monitor, record, plan)
                    if not task.release(operator):
                        return
                EmptyReturn(arm, monitor, record, plan).retreat(operator)
            finally:
                arm.port.closePort()
    finally:
        s.node.destroy_node()
        c.rclpy.try_shutdown()


if __name__ == '__main__':
    if sys.argv[1:] not in (['--check'], ['--operator'], ['--check-release'], ['--operator-release'],
                            ['--check-trial'], ['--operator-trial']):
        sys.exit(2)
    def stop(*_):
        raise KeyboardInterrupt
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    try:
        main(sys.argv[1].startswith('--operator'), sys.argv[1].endswith(('-release','-trial')),
             sys.argv[1].endswith('-trial'))
    except (Exception, KeyboardInterrupt) as exc:
        print('【停止】', str(exc) or '已取消', flush=True)
        sys.exit(2)
