from bottle_pick import *
from arm_control import lock_positions
import datetime
def require(ok,why):
    if not ok:raise RuntimeError(why)
def operate(arm,station,bounds):
    reference=[3075,2178,2144,2633,4031]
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
    require(abs(v[15]['current_ticks'])<=5,"initial load")
    initial=v[15]['pos']
    guided_jog(arm,station,bounds,15,-24)
    reference[-1]=initial-24
    for j in range(5):
        v=read(True,reference,8)
        time.sleep(.07)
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
