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
    require(mac == 'e4:5f:01:cf:19:d6' and
            port.name == 'usb-FTDI_FT232R_USB_UART_AL02B9AW-if00-port0', '设备身份不符')
    for path, expected in [
        (c.CONFIG, 'a66a3b004bafcfb4898baa0aeef25c75a8179e6975fea50f091c1636450a23e5'),
        (p.PROFILE, 'd5bdcbf1860b71bd13e3321a95502f46926669c467fa884cccde48448da271b0'),
        (p.DRAFT, 'e5621302de3b8362644cfd768cc939647e62de34d799dd25ed3ead47d8276ebd'),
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


class SupportedRelease(p.PlaceBack):
    """Separate, one-use on-site qualification. Never carry over a terminal answer."""
    session = 'b54e47de-da53-4a38-905a-6aaf26284319'
    marker = c.ROOT/'supported_b54e47de_once.lock'
    previous = c.ROOT/'supported_8e464772_1525.lock'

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
                and 5727 <= jaw['pos'] <= 5734 and self.arm.read(15,140,4) == self.contact.closed,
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
            require(5727 <= jaw['pos'] <= 5734 and 18 <= jaw['current_ticks'] <= 68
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


class EmptyReturn(p.PlaceBack):
    def __init__(self, arm, station, record, plan):
        super().__init__(arm, station, p.ContactCheck(*plan[2:]), record, plan)
        self.carrying = False

    def sample(self):
        state = super().sample()
        empty(state, self.opening)
        return state

    def retreat(self, operator):
        for _ in range(5):
            self.verify()
            time.sleep(.07)
        self.wait_for_depth()
        if not operator:
            p.emit('【只读通过】空爪位于撤回起点，瓶身位置通过')
            return
        require(isinstance(self.station, p.TrialStation) and p.live_console(), '仅限现场前台终端')
        if not self.confirmed_at_origin('CLEAR', '确认瓶子独立站稳、两指已完全分离、原路净空，手已移开。空爪沿原路撤回。'):
            return
        for k in reversed(range(len(self.moves))):
            self.travel(k+1, k)
        for _ in range(5):
            self.check_pose(self.route[0])
            time.sleep(.07)
        p.emit('【已回到示教开爪高位】')


def main(operator, release=False):
    require(not operator or p.live_console(), '请使用现场前台终端')
    c.rclpy.init(signal_handler_options=c.SignalHandlerOptions.NO)
    s = c.Station()
    try:
        s.require_off_dock()
        with (c.ROOT/'keyboard.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX|fcntl.LOCK_NB)
            require(c.identity() == 'e4:5f:01:cf:19:d6' and
                    c.port().name == 'usb-FTDI_FT232R_USB_UART_AL02B9AW-if00-port0', '设备身份不符')
            arm = c.Arm(c.port())
            try:
                record, plan = load_plan(arm)
                state = arm.sample(require_torque=True)
                p.check_supply(state)
                jaw = state[15]
                p.emit('【只读】', wrist=state[14]['pos'], jaw=jaw['pos'], goal=jaw['goal'],
                       jaw_current=jaw['current_ticks'], wrist_path=[r[3] for r in plan[0][-2::-1]])
                s.ready()
                monitor = p.TrialStation(s) if operator else s
                if operator:
                    monitor.ready()
                if release:
                    task = SupportedRelease.qualify(arm, monitor, record, plan)
                    if not task.release(operator):
                        return
                else:
                    empty(state, plan[2])
                EmptyReturn(arm, monitor, record, plan).retreat(operator)
            finally:
                arm.port.closePort()
    finally:
        s.node.destroy_node()
        c.rclpy.try_shutdown()


if __name__ == '__main__':
    if sys.argv[1:] not in (['--check'], ['--operator'], ['--check-release'], ['--operator-release']):
        sys.exit(2)
    def stop(*_):
        raise KeyboardInterrupt
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    try:
        main(sys.argv[1].startswith('--operator'), sys.argv[1].endswith('-release'))
    except (Exception, KeyboardInterrupt) as exc:
        print('【停止】', str(exc) or '已取消', flush=True)
        sys.exit(2)
