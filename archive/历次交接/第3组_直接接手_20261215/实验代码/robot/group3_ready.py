"""Group 3 commissioning inventory. Reading status never opens a motion channel."""
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import sys
import time

MAC = 'e4:5f:01:cf:19:d6'
SERIAL = 'usb-FTDI_FT232R_USB_UART_AL02B9AW-if00-port0'
ROOT = Path(__file__).resolve().parent
IDS = range(11, 16)


def make_limiter(cfg):
    """Clip an existing physical key request toward a measured reference only."""
    if (cfg['mac'], cfg['serial']) != (MAC, SERIAL):
        raise ValueError('辅助归位的车辆身份不匹配')
    home = {}
    for i in range(11, 15):
        key = str(i)
        v = cfg['home'][key]
        a, b = cfg['limits'][key]
        if type(v) is not int or not 0 <= a < v < b <= 4095:
            raise ValueError('登记初始位无效')
        home[i] = v

    def limit(i, pos, request):
        if i not in home:
            return None, '15 号保持，夹爪开闭须独立标定'
        gap = home[i] - pos
        if abs(gap) <= 3:
            return None, '该轴已在原位附近，松开按键'
        if gap * (request - pos) <= 0:
            return None, '此方向会远离原位或已达行程边界，请松键'
        step = min(abs(request - pos), abs(gap), 24)
        return pos + (step if gap > 0 else -step), ''
    return limit


def summarize_arm(cfg, rows):
    if not rows:
        raise ValueError('缺少有效采样')
    make_limiter(cfg)
    settled = len(rows) >= 5 and all(max(v)-min(v) <= 2 for v in
        zip(*[[r[i]['pos'] for i in IDS] for r in rows[-5:]]))
    vals = [r[i]['voltage'] for r in rows for i in IDS]
    if any(not math.isfinite(v) for v in vals):
        raise ValueError('无效供电读数')
    active = all(m['torque'] == 1 and m['error'] == 0 for r in rows for m in r.values())
    within = all(abs(m['pos']-m['goal']) <= 24 for m in rows[-1].values())
    axes = []
    for i in IDS:
        key = str(i)
        pos = rows[-1][i]['pos']
        lo, hi = cfg['limits'][key]
        target = cfg['home'][key]
        axes.append(dict(id=i, actual=pos, home=target, in_range=lo <= pos <= hi,
                         remaining_deg=round((target-pos)*360/4096, 2) if i < 15 else None))
    return dict(samples=len(rows), axes=axes, V=[min(vals),max(vals)], settled=settled,
                enabled_and_clear=active, within_hold=within, recorded_window=all(x['in_range'] for x in axes),
                jaw_reference_gap=abs(axes[-1]['actual']-axes[-1]['home']) >= 4096,
                jog_sample_ok=active and within and settled and min(vals)>=11.0 and max(vals)<=13.5)


def files(root, cfg, bounds, map_gid):
    import bottle_pick as pick
    from mission_plan import rectangle, inside
    from mission_arm import route_record
    binding = pick.binding_for(cfg)
    out = {}
    def load(name):
        return json.loads((root/name).read_bytes())
    def sha(name):
        return hashlib.sha256((root/name).read_bytes()).hexdigest()
    def assess(label, needed, fn):
        pending=[name for name in needed if not (root/name).is_file()]
        if pending:
            out[label] = dict(status='needed', files=pending)
            return None
        try:
            v = fn()
            out[label] = dict(status='validated')
            return v
        except (RuntimeError,ValueError,TypeError,KeyError,OSError,IndexError,OverflowError) as exc:
            out[label] = dict(status='review',reason=str(exc))
            return None

    def zones():
        z=load('mission_zones.json')
        area,drop=rectangle(z['area']),rectangle(z['drop'])
        if not map_gid or map_gid != z['map_source'] or not all(inside(area,p) for p in (drop[:2],drop[2:])):
            raise ValueError('须匹配实时建图会话并核对区域范围')
    assess('zones',['mission_zones.json'],zones)
    profile='bottle_pick_profile.json'
    route='mission_arm.json'
    def pick_check():
        p=pick.read_record(root/profile,binding)
        path,_,opening,_,_=pick.validate_profile(p,bounds)
        target=p['target']
        out['mission_target_ok']=.275<=target['x']<=.325 and abs(target['y'])<=.075
        return path[0],opening
    check=assess('pick',[profile],pick_check)
    def path_check():
        if not check:
            raise ValueError('先核实夹取标定')
        r=pick.read_record(root/route,binding)
        if r['pick_sha']!=sha(profile):
            raise ValueError('任务路径与抓取标定版本不一致')
        route_record(r,bounds,*check)
        return True
    path=assess('carry',[route],path_check)
    def approval_check():
        if not path or load('mission_accepted.json') != dict(version=1,binding=binding,
                                         pick_sha=sha(profile),route_sha=sha(route)):
            raise ValueError('验收与当前路径不匹配')
    assess('trial',['mission_accepted.json'],approval_check)
    out['draft_present']=(root/'bottle_pick_draft.json').is_file()
    out['arm_route_draft_present']=(root/'mission_arm_draft.json').is_file()
    return out


def live():
    import fcntl
    import arm_control as c
    from sensor_msgs.msg import BatteryState, LaserScan
    from irobot_create_msgs.msg import DockStatus, HazardDetectionVector
    from rclpy.qos import qos_profile_sensor_data
    from rgbd_check import TOPICS
    from std_msgs.msg import String
    mac,device=c.identity(),c.port()
    if (mac,device.name)!=(MAC,SERIAL):
        raise RuntimeError('车辆或转接板与第 3 组不匹配')
    manifest=json.loads((ROOT/'SHA256.json').read_bytes())
    mismatch=[n for n,h in manifest.items() if not (ROOT/n).is_file()
              or hashlib.sha256((ROOT/n).read_bytes()).hexdigest()!=h]
    data=dict(utc=datetime.now(timezone.utc).isoformat(),mac=mac,serial=device.name,
              manifest_count=len(manifest),mismatch=mismatch)
    c.rclpy.init()
    station=c.Station()
    node=station.node
    readings={}
    times={}
    def add(name,value):
        times[name]=time.monotonic()
        readings[name]=value
    def source(kind,topic,label,transform):
        node.create_subscription(kind,topic,lambda msg:add(label,transform(msg)),qos_profile_sensor_data)
    try:
        try:
            from moveit_msgs.srv import GetPlanningScene, GetStateValidity
            from moveit_msgs.msg import PlanningSceneComponents
            from rclpy.type_support import check_for_type_support
            for cls in (GetPlanningScene, GetStateValidity, PlanningSceneComponents):
                check_for_type_support(cls)
            data['moveit_messages']=True
        except (ImportError,RuntimeError,AttributeError,OSError) as exc:
            data['moveit_messages']=False
            data['import_issue']=str(exc)
        source(DockStatus,'/dock_status','dock',lambda m:m.is_docked)
        source(HazardDetectionVector,'/hazard_detection','events',
               lambda m:[(int(x.type),x.header.frame_id) for x in m.detections])
        source(BatteryState,'/battery_state','battery',
               lambda m:dict(percent=round(100*m.percentage,1),V=round(m.voltage,2),status=int(m.power_supply_status)))
        source(LaserScan,'/scan','scan',lambda m:sum(math.isfinite(x) and m.range_min<=x<=m.range_max for x in m.ranges))
        for k in ('rgb','depth'):
            source(*TOPICS[k],k,lambda m:[m.width,m.height])
        def atlas(m):
            try:
                d=json.loads(m.data)
                return d.get('status')=='ok'
            except (ValueError,TypeError,AttributeError):
                return False
        source(String,'/atlas/yolo/detections','atlas',atlas)
        station.ready()
        until=time.monotonic()+6.
        while time.monotonic()<until and not {'battery','events','dock','scan'} <= readings.keys():
            c.rclpy.spin_once(node,timeout_sec=.08)
        station.verify()
        maps=node.get_publishers_info_by_topic('/map')
        gid=bytes(maps[0].endpoint_gid).hex() if len(maps)==1 and any(bytes(maps[0].endpoint_gid)) else None
        data.update(map_gid=gid,home_model_present=(ROOT/'arm_planning_calibration.json').is_file())
        offered={k for _,lst in node.get_service_names_and_types() for k in lst}
        data['scene_interfaces']={k:k in offered for k in ('moveit_msgs/srv/GetPlanningScene','moveit_msgs/srv/GetStateValidity')}
        with (ROOT/'keyboard.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            bus=c.Arm(device)
            try:
                cfg=c.load_config(mac,device,bus)
                bounds={i:((-1048575,1048575) if getattr(bus,'operating_modes',{}).get(i,3)==5
                           else (bus.read(i,52,4)+8,bus.read(i,48,4)-8)) for i in IDS}
                rows=[]
                for _ in range(8):
                    station.verify()
                    rows.append(bus.sample())
                    time.sleep(.055)
                data['arm']=summarize_arm(cfg,rows)
                data['arm']['modes']=bus.operating_modes
                data['arm']['feedback']=rows[-1]
                data['config_sha256']=hashlib.sha256(c.CONFIG.read_bytes()).hexdigest()
                data['recovery_present']=bool(cfg.get('recovery'))
                data['artifacts']=files(ROOT,cfg,bounds,gid)
            finally:
                bus.port.closePort()
        station.verify()
        data['live']=readings
        age=data['age_s']={k:round(time.monotonic()-v,3) for k,v in times.items()}
        data['stationary']=True
        data['jog_preconditions']=bool(not mismatch and data['arm']['jog_sample_ok'] and
                readings.get('dock') is False and readings.get('events')==[] and
                age['dock']<3 and age['events']<1.2)
        return data
    finally:
        node.destroy_node()
        c.rclpy.try_shutdown()


def show(data):
    live_data=data['live']
    print('【底盘】在座',live_data.get('dock'),'电池',live_data.get('battery'),'触边等事件',live_data.get('events'))
    print('【实时数据】雷达有效点',live_data.get('scan'),'彩色',live_data.get('rgb'),'深度',live_data.get('depth'),
          'Atlas',live_data.get('atlas'),'建图',bool(data['map_gid']))
    print('【舵机】电压范围',data['arm']['V'],'五轴稳定',data['arm']['settled'],'键控前置读数',data['jog_preconditions'])
    print('【归位条件】MoveIt 消息',data['moveit_messages'],'场景接口',all(data['scene_interfaces'].values()),
          '安装标定文件',data['home_model_present'],'回程路径',data['recovery_present'],'原位区间',data['arm']['recorded_window'])
    if live_data.get('dock') and not live_data.get('rgb'):
        print('【充电】相机处于停靠省电状态，离座后复查新画面。')
    print('【初始位】','  '.join('%d 号 %d → %d (%+.2f°)'%(x['id'],x['actual'],x['home'],x['remaining_deg'])
                              for x in data['arm']['axes'][:4]))
    jaw=data['arm']['axes'][4]
    print('【夹爪】有符号位置',jaw['actual'],'原记录',jaw['home'],'原区间内',jaw['in_range'])
    if data['arm']['jaw_reference_gap']:
        print('【夹爪】参考相差超过一圈，保持当前读数，需在本车核定开闭。')
    for key,desc in [('pick','空爪开闭及下探'),('carry','收拢及投放路径'),('zones','实时地图选区'),('trial','首次任务验收')]:
        r=data['artifacts'][key]
        print('【'+desc+'】',{'needed':'待采集','validated':'文件核对通过','review':'待复核'}[r['status']],
              r.get('reason',' '.join(r.get('files',[]))))
    print('【程序】校验数量',data['manifest_count'],'差异',data['mismatch'])
    print('GROUP3_JSON '+json.dumps(data,ensure_ascii=False,allow_nan=False))


if __name__=='__main__':
    try:
        report=live()
        show(report)
        if report['mismatch']:
            sys.exit(2)
    except Exception as exc:
        print('【检查中断】',type(exc).__name__,str(exc),file=sys.stderr)
        sys.exit(2)
