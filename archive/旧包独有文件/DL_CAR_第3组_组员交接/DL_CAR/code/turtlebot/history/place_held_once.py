"""Group 3, one attended return of the bottle held after the 15:02 pick."""
import fcntl
import hashlib
import signal
import sys
import time
import arm_control as c
import bottle_pick as p

PROFILE='3692fd15e10c767a4344779dcdce88b809e55895f1d594811abf8506458a1080'
USED=c.ROOT/'placed_1797318146750437254.lock'
HIGH=dict(x=.34494,y=.03228,z=.12150)
# Fixed-axis goals from arm_trace_20261215T063509073738Z. The wrist was
# commanded back to route[0][3] by BottlePick. Recorded poses are feedback.
FIXED_GOALS={11:2307,12:2186,13:2093}


def require(ok,msg):
    if not ok:
        raise RuntimeError(msg)


def check_files():
    require(c.identity()=='02:00:00:00:00:03' and
            c.port().name=='usb-FTDI_FT232R_USB_UART_GROUP003-if00-port0','车身或串口不一致')
    require(not USED.exists(),'本次放回已启动过，请核对现场')
    for path,expected in [
            (p.PROFILE,PROFILE),
            (c.CONFIG,'62089a7b4a8a3e66d04f0bcb67205a36957cc336f243752ab65e98c4cefaf9b7'),
            (c.ROOT/'bottle_pick.py','eb5e4b2937d887788e8a4bb3bcb04e8d37810ca69d50b6355970ba75c763be9a')]:
        require(hashlib.sha256(path.read_bytes()).hexdigest()==expected,'配置或程序已变化')


def grip(state,high):
    p.check_supply(state)
    require(all(m['torque'] and not m['error'] for m in state.values()),'关节状态异常')
    for i,v in zip(p.AXES,high):
        m=state[i]
        expected=FIXED_GOALS.get(i,v)
        require(m['goal']==expected and abs(m['pos']-v)<=8 and abs(m['pos']-m['goal'])<=16,
                f"{i} 号高位不符，目标 {m['goal']}（应为 {expected}），实际 {m['pos']}（示教 {v}）")
    jaw=state[15]
    require(jaw['goal']==6297 and 5648<=jaw['pos']<=5688 and
            18<=jaw['current_ticks']<=75,'夹持反馈已变化')


class HighView:
    def __init__(self,task):
        self.task=task
        self.node=task.node

    def verify(self):
        grip(self.task.check_pose(self.task.route[0]),self.task.route[0])


class HeldReturn(p.PlaceBack):
    def ask(self,word,prompt,pose):
        if word!='PLACE':
            return super().ask(word,prompt,pose)
        view=HighView(self)
        view.verify()
        if not p.fresh_answer('PLACE','仅限刚才同一瓶。仅在现场人员核实已恢复抓取时的车位、相同高度的原平面和落点，瓶仍夹稳，充电座和其他物体均已远离下方，手已移开时继续。将沿示教原路放下。',view.verify):
            return False
        view.verify()
        check_files()
        with USED.open('x') as marker:
            marker.write(str(time.time_ns()))
        return True


def prepare(arm,station):
    cfg=c.load_config(c.identity(),c.port(),arm)
    record=p.read_record(p.PROFILE,p.binding_for(cfg))
    require(record['boot_id']==p.boot_id(),'小车已经重启')
    plan=p.validate_profile(record,p.arm_bounds(arm))
    route,moves,opening,closed,direction=plan
    require(moves==[(14,k) for k in (1676,1702,1728,1753,1779,1812)]
            and (opening,closed,direction)==(5213,6297,1),'示教路径不同')
    contact=p.ContactCheck(opening,closed,direction)
    for _ in range(5):
        station.verify()
        state=arm.sample(require_torque=True)
        grip(state,route[0])
        require(arm.read(15,102,2)==p.HOLD_CURRENT,'夹爪限流变化')
        contact.observe(state[15])
        time.sleep(.065)
    require(contact.contact is not None,'持瓶反馈不稳定')
    task=HeldReturn(arm,station,contact,record,plan)
    view=HighView(task)
    target=p.observe(view,timeout=10.)
    require(target.get('frames')==3 and target.get('method')=='aligned_depth'
            and p.same_target(target,HIGH),'高位瓶身与实测快照不符')
    view.verify()
    print('【持瓶高位通过】',p.state_ticks(state),flush=True)
    return task


def main(operator):
    check_files()
    require(not operator or p.live_console(),'只接受现场前台终端')
    c.rclpy.init(signal_handler_options=c.SignalHandlerOptions.NO)
    station=c.Station()
    monitor=None
    try:
        station.require_off_dock()
        station.ready()
        with (c.ROOT/'keyboard.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            if operator:
                monitor=p.TrialStation(station)
                monitor.ready()
            arm=c.Arm(c.port())
            try:
                task=prepare(arm,monitor or station)
                if operator:
                    task.contact.return_session=monitor
                    try:
                        task.run()
                    finally:
                        task.contact.return_session=None
            finally:
                arm.port.closePort()
    finally:
        if monitor:
            station.node.destroy_subscription(monitor.sub)
        station.node.destroy_node()
        c.rclpy.try_shutdown()


if __name__=='__main__':
    if sys.argv[1:] not in (['--check'],['--operator']):
        sys.exit(2)
    def stop(*args):
        raise KeyboardInterrupt
    for sig in (signal.SIGINT,signal.SIGHUP,signal.SIGTERM):
        signal.signal(sig,stop)
    try:
        main(sys.argv[1]=='--operator')
    except (Exception,KeyboardInterrupt) as exc:
        print('【停止】',str(exc) or '已取消',flush=True)
        sys.exit(2)
