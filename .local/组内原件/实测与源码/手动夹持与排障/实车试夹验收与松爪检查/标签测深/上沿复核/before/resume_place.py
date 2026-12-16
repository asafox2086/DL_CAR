"""Attended one-time continuation for Group 3, 15:25 supported-depth stop."""
import fcntl
import hashlib
import signal
import sys
import time
import arm_control as c
import bottle_pick as p

USED=c.ROOT/'supported_8e464772_1525.lock'


def require(ok,message):
    if not ok:
        raise RuntimeError(message)


def identity():
    require(c.identity()=='e4:5f:01:cf:19:d6' and c.port().name==
            'usb-FTDI_FT232R_USB_UART_AL02B9AW-if00-port0','设备不一致')
    require(p.boot_id()=='8e464772-cb3d-47c4-b6ec-7db899d2c4a4','车载系统已重启')
    require(not USED.exists(),'本次松爪已经启动过，保持现场状态')
    for path,sha in [(p.PROFILE,'d5bdcbf1860b71bd13e3321a95502f46926669c467fa884cccde48448da271b0'),
                     (c.CONFIG,'a66a3b004bafcfb4898baa0aeef25c75a8179e6975fea50f091c1636450a23e5')]:
        require(hashlib.sha256(path.read_bytes()).hexdigest()==sha,'配置发生变化')


def supported_pose(st):
    p.check_supply(st)
    for i,g,v in zip(p.AXES,(2307,2186,2093,1812),(2306,2200,2100,1812)):
        m=st[i]
        require(m['goal']==g and abs(m['pos']-g)<=16 and abs(m['pos']-v)<=8,
                f'{i} 号偏离放置点')
    jaw=st[15]
    require(jaw['goal']==6297 and abs(jaw['pos']-5714)<=12 and 18<=jaw['current_ticks']<=68,
            '当前夹持与本次记录不同')


class Resume(p.PlaceBack):
    def check_pose(self,pose):
        state=super().check_pose(pose)
        if self.carrying:
            require(pose==self.route[-1],'只能在原放置点操作')
            supported_pose(state)
        return state

    def open_supported(self):
        self.verify()
        identity()
        with USED.open('x') as stamp:
            stamp.write(str(time.time_ns()))
        super().open_supported()

    def run(self):
        require(p.live_console() and isinstance(self.station,p.TrialStation),'请使用前台终端')
        self.verify()
        self.finish_at_origin()


def prepare(arm,station):
    cfg=c.load_config(c.identity(),c.port(),arm)
    record=p.read_record(p.PROFILE,p.binding_for(cfg))
    plan=p.validate_profile(record,p.arm_bounds(arm))
    route,moves,opening,closed,direction=plan
    require(moves==[(14,k) for k in (1676,1702,1728,1753,1779,1812)]
            and (opening,closed,direction)==(5213,6297,1) and arm.operating_modes[15]==5,
            '路径或模式变化')
    contact=p.ContactCheck(opening,closed,direction)
    for _ in range(5):
        station.verify()
        st=arm.sample(require_torque=True)
        supported_pose(st)
        require(arm.read(15,102,2)==p.HOLD_CURRENT and arm.read(15,140,4)==closed,'夹持目标变化')
        contact.observe(st[15])
        time.sleep(.07)
    require(contact.contact is not None,'夹持不稳定')
    task=Resume(arm,station,contact,record,plan)
    task.verify()
    return task


def main(operator):
    identity()
    require(not operator or p.live_console(),'请从现场终端启动')
    c.rclpy.init(signal_handler_options=c.SignalHandlerOptions.NO)
    s=c.Station()
    monitor=None
    try:
        s.require_off_dock()
        s.ready()
        with (c.ROOT/'keyboard.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            if operator:
                monitor=p.TrialStation(s)
                monitor.ready()
            arm=c.Arm(c.port())
            try:
                task=prepare(arm,monitor or s)
                if operator:
                    task.run()
                else:
                    task.wait_for_depth()
                    p.emit('【放置点复核通过】')
            finally:
                arm.port.closePort()
    finally:
        if monitor:
            s.node.destroy_subscription(monitor.sub)
        s.node.destroy_node()
        c.rclpy.try_shutdown()


if __name__=='__main__':
    if sys.argv[1:] not in (['--check'],['--operator']):
        sys.exit(2)
    def stop(*args):
        raise KeyboardInterrupt
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,stop)
    try:
        main(sys.argv[1]=='--operator')
    except (Exception,KeyboardInterrupt) as exc:
        print('【停止】',str(exc) or '已取消',flush=True)
        sys.exit(2)
