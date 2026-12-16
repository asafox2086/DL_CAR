"""Attended completion of the specific interrupted supported release on group 3."""
import fcntl
import hashlib
import signal
import sys
import time
import arm_control as c
import bottle_pick as p

USED=c.ROOT/'release_1797318690378196569.lock'


def require(ok,message):
    if not ok:
        raise RuntimeError(message)


def identity():
    require(c.identity()=='e4:5f:01:cf:19:d6' and c.port().name==
            'usb-FTDI_FT232R_USB_UART_AL02B9AW-if00-port0','设备不一致')
    require(not USED.exists(),'这次松爪已启动过，保持现场状态')
    for file,digest in [(p.PROFILE,'d5bdcbf1860b71bd13e3321a95502f46926669c467fa884cccde48448da271b0'),
                        (c.CONFIG,'a66a3b004bafcfb4898baa0aeef25c75a8179e6975fea50f091c1636450a23e5'),
                        (c.ROOT/'placed_1797318146750437254.lock','870807c6d37eb8e82c67efd816eada894bca11b348552ed5c2483a0fbbafdc42')]:
        require(hashlib.sha256(file.read_bytes()).hexdigest()==digest,'放置记录或设备配置变化')


class SupportedRelease(p.PlaceBack):
    def check_pose(self,pose):
        if not self.carrying:
            return super().check_pose(pose)
        require(pose==self.route[-1],'只能在已示教的放置点松爪')
        state=self.sample()
        for i,goal,expected in zip(p.AXES,(2307,2186,2093,1812),pose):
            m=state[i]
            require(m['goal']==goal and abs(m['pos']-goal)<=16 and abs(m['pos']-expected)<=8,
                    f"{i} 号偏离放置点，目标 {m['goal']}，实际 {m['pos']}")
        jaw=state[15]
        require(jaw['goal']==5675 and abs(jaw['pos']-5675)<=5 and abs(jaw['current_ticks'])<10,
                f"夹爪状态变化，目标 {jaw['goal']}，实际 {jaw['pos']}，电流 {jaw['current_ticks']}")
        require(self.arm.read(15,140,4)==5675 and self.arm.read(15,122,1)==0,'夹爪轨迹未停稳')
        return state

    def run(self):
        require(p.live_console() and isinstance(self.station,p.TrialStation),'需现场前台终端')
        if not self.ask('SUPPORTED','从侧面看清瓶底已在原处落稳、桌面独立承重、两指能自由张开，手已移开。仅松爪。',self.route[-1]):
            return
        self.bottle_at_origin()
        identity()
        self.verify()
        with USED.open('x') as marker:
            marker.write(str(time.time_ns()))
        self.open_supported()
        if not self.ask('CLEAR','瓶子独立站稳、两指已脱离瓶身、手移开且上方净空后，空爪沿原路撤回。',self.route[-1]):
            return
        self.bottle_at_origin()
        for k in reversed(range(len(self.moves))):
            self.travel(k+1,k)
        p.emit('【原位放回完成】空爪已回到示教高位')


def prepare(arm,station):
    cfg=c.load_config(c.identity(),c.port(),arm)
    record=p.read_record(p.PROFILE,p.binding_for(cfg))
    require(record['boot_id']==p.boot_id(),'车辆已重启')
    plan=p.validate_profile(record,p.arm_bounds(arm))
    route,moves,opening,closed,direction=plan
    require(moves==[(14,k) for k in (1676,1702,1728,1753,1779,1812)]
            and (opening,closed,direction)==(5213,6297,1) and arm.operating_modes[15]==5,
            '本次路径或夹爪模式不一致')
    task=SupportedRelease(arm,station,p.ContactCheck(opening,closed,direction),record,plan)
    for _ in range(5):
        task.verify()
        time.sleep(.06)
    task.bottle_at_origin()
    p.emit('【放置点检查通过】',state=p.state_ticks(task.check_pose(route[-1])))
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
