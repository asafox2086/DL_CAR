from bottle_pick import *
from arm_control import lock_positions
import datetime
def require(ok,why):
    if not ok:raise RuntimeError(why)
def operate(arm,station,bounds):
    reference=[3075,2177,2144,2633,4007]
    def read(enabled,expected,max_difference=4):
        station.verify()
        v=arm.sample(require_torque=enabled)
        check_supply(v)
        for i,ref in zip(IDS,expected):
            m=v[i]
            require(m["torque"]==int(enabled) and bounds[i][0]<=m["pos"]<=bounds[i][1],("state",i,m))
            require(abs(m["pos"]-ref)<=max_difference and abs(m["goal"]-m["pos"])<=12,("drift",i,m))
        return v
    for j in range(8):
        v=read(True,reference)
        time.sleep(.08)
    print("before",json.dumps(v))
    require(arm.read(15,102,2)==65,'jaw current')
    require(abs(v[15]['current_ticks'])<=5 and v[15]['goal']==4007 and abs(v[15]['pos']-4007)<=1,"initial state")
    initial=v[15]['pos']
    base_sample=arm.sample
    samples=[]
    def sampling(*args,**kw):
        data=base_sample(*args,**kw)
        check_supply(data)
        m=data[15]
        samples.append([m['pos'],m['current_ticks']])
        require(abs(m['current_ticks'])<26 and initial-30<=m['pos']<=initial+3,'stop jaw')
        require(all(abs(data[i]['pos']-reference[i-11])<=5 for i in range(11,15)),'arm changed')
        return data
    try:
        arm.sample=sampling
        guided_jog(arm,station,bounds,15,-24)
        reference[-1]=initial-24
        for j in range(5):
            v=read(True,reference,6)
            time.sleep(.07)
    finally:
        arm.sample=base_sample
        print('jaw_samples',json.dumps(samples))
    print("end",json.dumps(arm.sample()))
mac=identity()
dev=port()
require(mac=='e4:5f:01:cf:19:d6' and 'AL02B9AW' in dev.name, "identity")
print(datetime.datetime.now(datetime.timezone.utc).isoformat(),mac,dev)
rclpy.init()
s=Station()
try:
    s.require_off_dock()
    s.ready()
    with (ROOT/'keyboard.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        arm=Arm(dev)
        try:
            config=load_config(mac,dev,arm)
            bounds={i:(arm.read(i,52,4)+8,arm.read(i,48,4)-8) for i in IDS}
            operate(arm,s,bounds)
        except BaseException:
            if arm.motion_started:lock_positions(arm)
            print("last",json.dumps(arm.sample()))
            raise
        finally:arm.port.closePort()
finally:
    s.node.destroy_node()
    rclpy.try_shutdown()
