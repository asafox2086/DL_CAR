"""Group 3. Recover an interrupted empty retreat at the taught release point."""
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


def main(operator):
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
                try:
                    s.ready()
                except RuntimeError as exc:
                    try:
                        empty(state, plan[2])
                    except RuntimeError as other:
                        raise RuntimeError(f'{exc}。{other}') from exc
                    raise
                empty(state, plan[2])
                monitor = p.TrialStation(s) if operator else s
                if operator:
                    monitor.ready()
                EmptyReturn(arm, monitor, record, plan).retreat(operator)
            finally:
                arm.port.closePort()
    finally:
        s.node.destroy_node()
        c.rclpy.try_shutdown()


if __name__ == '__main__':
    if sys.argv[1:] not in (['--check'], ['--operator']):
        sys.exit(2)
    def stop(*_):
        raise KeyboardInterrupt
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    try:
        main(sys.argv[1] == '--operator')
    except (Exception, KeyboardInterrupt) as exc:
        print('【停止】', str(exc) or '已取消', flush=True)
        sys.exit(2)
