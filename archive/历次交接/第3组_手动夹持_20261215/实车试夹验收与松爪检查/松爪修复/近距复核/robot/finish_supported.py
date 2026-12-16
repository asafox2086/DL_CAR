"""Local human-operated finish for the specific supported release interrupted on group 3."""
import fcntl
import hashlib
import select
import signal
import sys
import time

import station_link as keys
import arm_control as c
import bottle_pick as p

PROFILE_HASH='d5bdcbf1860b71bd13e3321a95502f46926669c467fa884cccde48448da271b0'


def verify_target(station,record):
    for attempt in range(3):
        station.verify()
        try:
            result=p.observe(station,timeout=8.)
            break
        except RuntimeError as exc:
            if attempt==2 or not str(exc).startswith('未取得连续三帧稳定瓶身深度'):
                raise
            print('【等待视觉恢复】',str(exc),'仅重新采集新帧，保持原位。',flush=True)
    if (result.get('method')!='aligned_depth' or result.get('frames')!=3 or
            not p.same_target(result,record['target'])):
        raise RuntimeError('瓶身偏离原放置点，保持当前位置')


def check(state,route,opening,retreat):
    p.check_supply(state)
    for i in p.IDS:
        m=state[i]
        if not m['torque'] or m['error']:
            raise RuntimeError('关节状态异常')
        if i in (11,12,13) and abs(m['pos']-route[-1][i-11])>8:
            raise RuntimeError('底座或肩肘偏离本次实测位置')
    jaw=state[15]
    wrist=state[14]['pos']
    if not opening-10<=jaw['pos']<=5454:
        raise RuntimeError('夹爪位置已变化，请重新读取现场状态')
    if retreat:
        if not route[0][3]-8<=wrist<=route[-1][3]+8:
            raise RuntimeError('手腕超出本次示教范围')
        if abs(jaw['pos']-opening)>10 or abs(jaw['goal']-opening)>10 or abs(jaw['current_ticks'])>=10:
            raise RuntimeError('夹爪未稳定张开，保持手腕位置')
    elif abs(wrist-route[-1][3])>8:
        raise RuntimeError('手腕离开放置点，禁止开爪')


def run(arm,station,cfg,manual):
    raw=c.CONFIG.read_bytes()
    if hashlib.sha256(p.PROFILE.read_bytes()).hexdigest()!=PROFILE_HASH:
        raise RuntimeError('正式配置已变化')
    record=p.read_record(p.PROFILE,p.binding_for(cfg))
    if record['boot_id']!=p.boot_id():
        raise RuntimeError('车端已重启，请复核开度')
    bounds=p.arm_bounds(arm)
    route,moves,opening,closed,direction=p.validate_profile(record,bounds)
    if (len(moves)!=6 or any(m!=14 for m,_ in moves) or (opening,closed,direction)!=(5213,6297,1)
        or (route[0][3],route[-1][3])!=(1651,1812)):
        raise RuntimeError('非本次示教配置')
    class Guarded:
        retreat=False
        def __getattr__(self,name):
            return getattr(arm,name)
        def sample(self,*args,**kwargs):
            state=arm.sample(require_torque=True)
            check(state,route,opening,self.retreat)
            if arm.read(15,102,2)!=p.HOLD_CURRENT:
                raise RuntimeError('夹爪限流设置变化')
            return state
    bus=Guarded()
    def steady():
        state=p.teach_sample(bus,station,bounds)
        if abs(state[15]['current_ticks'])>=10:
            raise RuntimeError('夹爪仍有负载，保持当前位置')
        return state
    state=p.teach_sample(arm,station,bounds)
    if (abs(state[15]['pos']-opening)<=10 and abs(state[15]['goal']-opening)<=10):
        bus.retreat=True
    state=steady()
    print('【收尾检查】',keys.pose(state),flush=True)
    verify_target(station,record)
    steady()
    if not manual:return
    keys.NOTES['open']='松爪。瓶底独立承重、手已移开才按住 0。仅张开至 5213，松键停稳后 Q 核对。'
    keys.NOTES['back']='空爪。两指已脱离瓶子且上方净空才按住 8。手腕回到高位后松键，Q 结束。'
    if not bus.retreat:
        while True:
            keys.jog('open',bus,station,bounds,route[0][3],raw)
            jaw=steady()[15]
            if max(abs(jaw[k]-opening) for k in ('pos','goal'))<=10:
                break
            print('【继续松爪】开度未达到记录值。若有干涉，按 Ctrl+C 退出。',flush=True)
        bus.retreat=True
    steady()
    print('【本步】- 目视确认瓶子独立站稳、两指完全脱离、撤回路线净空、手已移开。满足时按 Q，其他情况 Ctrl+C 退出。',flush=True)
    print('【就绪】现场核对',flush=True)
    if keys.read_cmd(station,90)!=b'q':raise RuntimeError('退出保持')
    keys.mark(station)
    steady()
    verify_target(station,record)
    while abs(steady()[14]['pos']-route[0][3])>8:
        keys.jog('back',bus,station,bounds,route[0][3],raw)
    final=steady()
    p.require_open_pose(final,route[0],opening)
    print('【手动收尾完成】',keys.pose(final),flush=True)


def main(manual):
    if c.identity()!=keys.MAC or c.port().name!=keys.PORT:raise RuntimeError('设备身份不符')
    c.rclpy.init(signal_handler_options=c.SignalHandlerOptions.NO)
    s=c.Station()
    try:
        s.require_off_dock()
        s.ready()
        if manual and select.select([sys.stdin],[],[],0)[0]:raise RuntimeError('检测到预输入')
        with (c.ROOT/'keyboard.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            arm=c.Arm(c.port())
            try:run(arm,s,c.load_config(keys.MAC,c.port(),arm),manual)
            finally:arm.port.closePort()
    finally:
        s.node.destroy_node()
        c.rclpy.try_shutdown()


if __name__=='__main__':
    if sys.argv[1:] not in (['--manual'],['--check']):sys.exit(2)
    def stop(*args):raise KeyboardInterrupt
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):signal.signal(sig,stop)
    try:main(sys.argv[1]=='--manual')
    except (Exception,KeyboardInterrupt) as exc:
        print('【停止】',str(exc) or '已取消',flush=True)
        sys.exit(2)
