"""新车键盘控制的纯逻辑：不连接设备、不发速度。"""
import math,time

LIMITS={'scan':.7,'odom':.7,'wheels':2.5,'dock':2.5,'hazards':1.,'battery':12.}
MIN_BATTERY_PERCENT = 0.0
BATTERY_LOW_HINT = '电量数据无效'

class SourceFreshness:
    def __init__(self):self.data={}
    def observe(self,name,stamp,now):
        old=self.data.get(name)
        if not math.isfinite(stamp) or stamp<=0:return
        if old is None:
            self.data[name]=dict(stamp=stamp,arrival=now,progress=now,count=1,offset=now-stamp)
            return
        ds=stamp-old['stamp'];dt=now-old['arrival']
        # Constant clock offsets are permitted for manual control. Repeated
        # cached headers, clock steps and accelerated backlog replay are not.
        if ds<0:
            self.data[name]=dict(stamp=stamp,arrival=now,progress=now,count=1,offset=now-stamp)
            return
        if ds==0:return
        if abs(ds-dt)>max(.4,dt*.5):
            self.data[name]=dict(stamp=stamp,arrival=now,progress=now,count=1,offset=now-stamp)
            return
        self.data[name]=dict(stamp=stamp,arrival=now,progress=now,count=old['count']+1,offset=old['offset'])
    def problem(self,name,now,maximum,clock_offset_check=True):
        d=self.data.get(name)
        if not d or d['count']<2:return name+'尚未收到连续的新消息'
        if not 0<=now-d['progress']<maximum:return name+'数据停止更新'
        # A delayed stream that gradually becomes older is not live telemetry.
        if clock_offset_check and abs(now-d['stamp']-d['offset'])>maximum:return name+'消息时间推进与实时流不一致'
        return None

# irobot_create_msgs/msg/HazardDetection: BACKUP_LIMIT = 0.
BACKUP_LIMIT = 0
BACKUP_LIMIT_HINT = '后退受底盘保护限制，仍可前进或原地转向。确认前方有余量后，前行一小段可恢复后退。'

def backup_limit_only(hazards):
    types = hazards.get('types', [])
    return bool(types) and len(types) == hazards.get('count') and all(
        kind == BACKUP_LIMIT for kind in types
    )

def base_problem(values,freshness,now,command=None,*,require_scan=True,allow_front_retreat=False):
    for name,maximum in LIMITS.items():
        if name == 'scan' and not require_scan:
            continue
        # The scan originates on this Pi. Its absolute ROS-clock age is checked
        # by the driver, avoiding an offset estimated from an early queued scan.
        issue=freshness.problem(name,now,maximum,clock_offset_check=name!='scan')
        if issue:return issue
    if values['dock']['docked']:return '仍在充电座上，请先手动离座'
    if not values['wheels']['enabled']:return '底盘轮子未使能'
    hazards = values['hazards']
    if hazards['count']:
        front_bump_only = (allow_front_retreat and all(
            e.get('type') == 1 and e.get('sensor') in ('bump_left', 'bump_right', 'bump_center')
            for e in hazards.get('events', [])
        ) and len(hazards.get('events', [])) == hazards['count']
            and (command is None or (command[0] < 0 and command[1] == 0.)))
        if front_bump_only:
            pass
        elif not backup_limit_only(hazards):
            return '底盘正在报告危险事件'
        elif command is not None:
            linear, _ = command
            if linear < 0:
                return BACKUP_LIMIT_HINT
    p=values['battery']['percent']
    if p is None or not math.isfinite(p) or p<MIN_BATTERY_PERCENT:return BATTERY_LOW_HINT
    if require_scan and values['scan']['valid_returns']<10:return '有效雷达回波不足'
    return None

def key_velocity(key,last_key,now):
    if not 0<=now-last_key<.28:return 0.,0.
    return {'w':(.05,0.),'s':(-.05,0.),'a':(0.,.2),'d':(0.,-.2)}.get(key,(0.,0.))

def obstacle_problem(points,linear,angular,radius=.18,clearance=.10):
    m=radius+clearance
    if angular and any(math.hypot(x,y)<m for x,y in points):return '转向周围余量不足'
    if linear>0 and any(0<x<m+.04 and abs(y)<m for x,y in points):return '前方余量不足'
    if linear<0 and any(-m-.04<x<0 and abs(y)<m for x,y in points):return '后方余量不足'
    return None
