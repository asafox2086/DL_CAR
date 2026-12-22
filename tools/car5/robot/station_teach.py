"""Group 3 live teaching. Only the foreground operator can jog, via arm_control.manual_jog."""
if __name__ == '__main__': raise SystemExit('历史示教仅用于 3 号车原工位。5 号车请使用 BottleGuide。')
import copy
import fcntl
import json
import os
import select
import signal
import sys
import time
from pathlib import Path

import arm_control as c
import bottle_pick as p
from arm_route_capture import Recorder, ObservedBus
from wrist_capture import extract

MAC='02:00:00:00:00:03'
PORT='usb-FTDI_FT232R_USB_UART_GROUP003-if00-port0'
# Session envelope only. The operator teaches fresh references in the current boot.
END=(2308,2198,2100,1947,5213)
LO=1645
HI=1947
OPEN=5213
CLOSED=6302
NOTES={
 'up':'1/6 空爪无缠挂，手和瓶子离开。按住 8 抬腕，看到足够开合和抬瓶的空间就松开。Q 记录高位开爪。',
 'close':'2/6 保证两指之间完全空。按住 9 空爪合拢，防滑垫刚接近就松开，勿顶紧。Q 记录空爪闭位。',
 'open':'3/6 按住 0 重新开爪，到刚才的开位松开。Q 核对开位。',
 'locate':'4/6 键控暂停。保持车不动，在臂外侧将空瓶直立对准两指下方，标签朝相机。手离开后 Q 定位。',
 'down':'5/6 全程侧看。按住 7 下探，瓶颈进入两指间且仍有间隙就松开，避免接触。Q 保存路径。',
 'back':'6/6 保持开爪，按住 8 原路抬腕至记录高位，松开。Q 核对并预检。'
}
ALLOW={'up':'8','close':'9','open':'0','locate':'','down':'7','back':'8'}
def say(text):
    print(text,flush=True)

def limiter(phase,high):
    key=ALLOW[phase]
    axis,direction=c.KEYS[key]
    bound={'up':LO,'close':CLOSED,'open':OPEN,'down':HI,'back':high}[phase]
    def limit(i,position,proposed):
        if i!=axis or (proposed-position)*direction<=0:
            return None,'仅允许本步提示的按键'
        distance=min(direction*(bound-position),abs(proposed-position),24)
        if distance<6:
            return None,'到记录边界，请松键，目视核对再按 Q'
        return position+direction*distance,''
    return limit

def gate(station,watch):
    from irobot_create_msgs.msg import DockStatus
    from rclpy.qos import qos_profile_sensor_data
    from undock_observe import Gate
    d=Gate()
    station.node.create_subscription(DockStatus,'/dock_status',
        lambda m:d.update(time.monotonic(),m.is_docked),qos_profile_sensor_data)
    last=None
    since=None
    start=time.monotonic()
    while c.rclpy.ok() and time.monotonic()-start<7200:
        c.rclpy.spin_once(station.node,timeout_sec=.08)
        try:
            station.verify()
            if not d.ready(time.monotonic()):
                raise RuntimeError('等待连续离座信号')
            since=since or time.monotonic()
            if time.monotonic()-since>=1:
                say('【离座停稳】')
                return
            reason='核对静止状态'
        except RuntimeError as exc:
            since=None
            reason=str(exc)
        if reason!=last and time.monotonic()-start>1:
            say('【只读等待】'+reason)
            last=reason
        if not watch and time.monotonic()-start>4:
            say('【检查】'+reason)
            return
        if watch and select.select([sys.stdin],[],[],0)[0]:
            raise RuntimeError('等待已取消')
    raise RuntimeError('等待超时')

def ensure(state,origin,active):
    p.check_supply(state)
    for i,m in state.items():
        if not m['torque'] or m['error']:
            raise RuntimeError('关节状态异常')
        if i!=active and abs(m['pos']-origin[i-11])>8:
            raise RuntimeError('其他关节偏移 '+str(i))
    if not LO-6<=state[14]['pos']<=HI+6 or not OPEN-12<=state[15]['pos']<=CLOSED+8:
        raise RuntimeError('腕部或开度已越出本次记录区间')

def pose(state):
    return tuple(state[i]['pos'] for i in p.IDS)

def preflight(arm,resume=False):
    state=arm.sample(require_torque=True)
    if resume:
        ensure(state,(2306,2194,2098,1651,OPEN),15)
    else:
        ensure(state,END,14)
    if any(abs(m['goal']-m['pos'])>16 for m in state.values()):
        raise RuntimeError('已有目标未稳定')
    say('【实测】五轴 '+str(pose(state))+' 最低电压 '+str(min(m['voltage'] for m in state.values()))+' V')
    return state

def read_cmd(station,timeout):
    until=time.monotonic()+timeout
    while time.monotonic()<until:
        station.verify()
        if select.select([sys.stdin],[],[],.06)[0]:
            return os.read(sys.stdin.fileno(),256)
    return b''

def mark(station):
    say('【等待本步确认】')
    # Only wait after manual_jog has stopped and settled. No motion input
    # is accepted here. Leave the original motion heartbeat unchanged.
    if read_cmd(station,15)!=b'!':
        raise RuntimeError('本步取消，保留已写入的记录')

def jog(phase,arm,station,bounds,high,raw):
    trace=Recorder()
    origin=pose(p.teach_sample(arm,station,bounds))
    key=ALLOW[phase]
    axis=c.KEYS[key][0]
    class Bus(ObservedBus):
        def sample(self,*args,**kwargs):
            data=super().sample(require_torque=True)
            ensure(data,origin,axis)
            if trace.full: raise RuntimeError('已达记录上限')
            return data
        def write(self,i,addr,size,val):
            if addr not in (108,112) and not (addr==116 and i==axis):
                raise RuntimeError('仅允许本步单轴键控')
            return self.bus.write(i,addr,size,val)
    bus=Bus(arm,trace)
    def settle():
        for _ in range(8):
            station.verify()
            bus.sample()
            time.sleep(.04)
        if any(max(x)-min(x)>3 for x in zip(*(r['ticks'] for r in trace.rows[-8:]))):
            raise RuntimeError('关节不稳定')
    status='interrupted'
    try:
        settle()
        say('【本步】'+key+' '+NOTES[phase])
        c.manual_jog(bus,station,return_limiter=limiter(phase,high))
        settle()
        mark(station)
        status='completed'
        return trace.rows
    finally:
        if trace.rows:
            path,_=trace.save(c.ROOT/'reports',raw,arm.operating_modes,status)
            say('【实测留档】'+path.name)

def run(arm,station,cfg,raw):
    binding=p.binding_for(cfg)
    bounds=p.arm_bounds(arm)
    if p.PROFILE.exists():raise RuntimeError('已有正式配置，请先复核')
    old=p.DRAFT.read_bytes() if p.DRAFT.exists() else None
    resume=bool(old and json.loads(old).get('boot_id')==p.boot_id())
    st=preflight(arm,resume)
    high=LO
    phase='up'
    if resume:
        draft=p.read_draft(binding)
        if (p.boot_id()!='00000000-0000-0000-0000-8ed9cabcbba1'
                or draft.get('poses') or draft.get('target') or draft.get('sealed')
                or p.validate_jaw(draft,bounds)!=(5213,6297,1)
                or not OPEN-8<=st[15]['pos']<=6297+5):
            raise RuntimeError('草稿与本次断点不一致，保留进度，检查 BottleGuide 的 progress')
        phase='open'
        high=st[14]['pos']
        say('【断点续接】空爪开闭位已保存，从第 3 步继续。请先确认空爪开合范围净空。')
    elif abs(st[15]['pos']-OPEN)>4:raise RuntimeError('需先复核开位')
    anchor=pose(st)
    while True:
        state=p.teach_sample(arm,station,bounds)
        ensure(state,anchor,None)
        if (p.DRAFT.read_bytes() if p.DRAFT.exists() else None)!=old or p.PROFILE.exists() or c.CONFIG.read_bytes()!=raw:
            raise RuntimeError('文件变化，保留现场数据')
        if phase=='locate':
            say('【本步】- '+NOTES[phase])
            say('【就绪】定位')
            if read_cmd(station,600)!=b'q':raise RuntimeError('结束定位')
            mark(station)
            try:
                p.teach('hover',binding,arm,station,bounds)
            except RuntimeError as exc:
                if not any(t in str(exc) for t in ('连续三帧','抓取范围外的瓶子')):raise
                say('【重试】'+str(exc)+'。调整可见标签，手移开后再按 Q。')
                continue
            record=p.read_draft(binding)
            high=p.pose_from(record['poses'][0])[3]
            anchor=p.pose_from(record['poses'][0])
            old=p.DRAFT.read_bytes()
            phase='down'
            continue
        rows=jog(phase,arm,station,bounds,high,raw)
        state=p.teach_sample(arm,station,bounds)
        anchor=pose(state)
        ensure(state,rows[-1]['ticks'],None)
        if (p.DRAFT.read_bytes() if p.DRAFT.exists() else None)!=old or p.PROFILE.exists() or c.CONFIG.read_bytes()!=raw:
            raise RuntimeError('文件变化，停止保存')
        if phase=='up':
            if HI-anchor[3]<12:
                say('【继续】请先抬至空爪可以自由开合的高位。')
                continue
            p.teach('jaw-open',binding,arm,station,bounds)
            high=anchor[3]
            phase='close'
        elif phase=='close':
            if anchor[4]-p.read_draft(binding)['jaw_open']<65:
                say('【继续】空爪开闭跨度不足。')
                continue
            p.teach('jaw-closed',binding,arm,station,bounds)
            phase='open'
        elif phase=='open':
            if abs(anchor[4]-p.read_draft(binding)['jaw_open'])>12:
                say('【继续】尚未回到开位。')
                continue
            phase='locate'
        elif phase=='down':
            record=p.read_draft(binding)
            origin=p.pose_from(record['poses'][0])
            if max(abs(a-b) for a,b in zip(anchor,origin))<6:
                say('【继续】位置无明显变化。')
                continue
            points=extract(rows,origin)
            updated=copy.deepcopy(record)
            updated['poses'].extend(dict(zip(map(str,p.IDS),pt)) for pt in points)
            _,moves,_,_,_=p.validate_route(updated,bounds)
            if any(i!=14 for i,_ in moves):raise RuntimeError('轨迹不是单腕路径')
            p.backup(p.DRAFT)
            p.save_record(p.DRAFT,updated)
            say('【已保存下探】'+str(len(points))+' 段。目标高位 '+str(high))
            p.preview(updated,bounds)
            phase='back'
        else:
            if abs(anchor[3]-high)>8:
                say('【继续】尚未回到高位 '+str(high))
                continue
            try:
                p.trial_check(binding,arm,station,bounds)
            except (ValueError,RuntimeError) as exc:
                say('【请复核】'+str(exc)+'。草稿保留，进入现场终端后用 check 复测。')
            say('【进入现场终端】')
            return
        old=p.DRAFT.read_bytes()

def main(mode):
    if c.identity()!=MAC or c.port().name!=PORT:raise RuntimeError('设备身份不一致')
    c.rclpy.init(signal_handler_options=c.SignalHandlerOptions.NO)
    class SessionStation(c.Station):
        def __init__(self):
            super().__init__()
            from sensor_msgs.msg import BatteryState
            from rclpy.qos import qos_profile_sensor_data
            self.last_battery=None
            self.announced=None
            self.last_report=time.monotonic()
            def battery(msg):
                age=self.node.get_clock().now().nanoseconds/1e9-msg.header.stamp.sec-msg.header.stamp.nanosec/1e9
                if -.5<=age<12 and 0<=msg.percentage<=1:
                    self.last_battery=(time.monotonic(),round(100*msg.percentage,1))
            self.node.create_subscription(BatteryState,'/battery_state',battery,qos_profile_sensor_data)
        def verify(self):
            super().verify()
            now=time.monotonic()
            if mode=='--manual' and now-self.last_report>=2:
                self.last_report=now
                value=self.last_battery[1] if self.last_battery and now-self.last_battery[0]<12 else None
                if value!=self.announced:
                    say('【底盘电量】'+(str(value)+'%' if value is not None else '遥测暂不可用'))
                    self.announced=value
                else:say('【在线】')
    s=SessionStation()
    try:
        s.require_off_dock()
        if mode!='--manual':
            gate(s,mode=='--wait')
            if mode=='--wait':return
        else:
            s.ready()
            if select.select([sys.stdin],[],[],0)[0]:raise RuntimeError('检测到预输入')
        with (c.ROOT/'keyboard.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            arm=c.Arm(c.port())
            try:
                cfg=c.load_config(MAC,c.port(),arm)
                raw=c.CONFIG.read_bytes()
                if mode=='--check':
                    preflight(arm,p.DRAFT.exists() and json.loads(p.DRAFT.read_bytes()).get('boot_id')==p.boot_id())
                    print('【检查】本次开机草稿',p.DRAFT.exists() and json.loads(p.DRAFT.read_bytes()).get('boot_id')==p.boot_id(),'正式配置',p.PROFILE.exists())
                else:run(arm,s,cfg,raw)
            finally:arm.port.closePort()
    finally:
        s.node.destroy_node()
        c.rclpy.try_shutdown()

if __name__=='__main__':
    if sys.argv[1:] not in (['--check'],['--wait'],['--manual']):sys.exit(2)
    def cancel(*args): raise KeyboardInterrupt
    for sig in (signal.SIGINT,signal.SIGHUP,signal.SIGTERM):signal.signal(sig,cancel)
    try:main(sys.argv[1])
    except (Exception,KeyboardInterrupt) as exc:
        reason='【停止】'+(str(exc) or '已取消')
        try:
            with (c.ROOT/'reports'/'station_teach_events.log').open('a',encoding='utf8') as fp:
                print(time.time(),type(exc).__name__,reason,file=fp)
        except OSError:pass
        say(reason)
        sys.exit(2)
