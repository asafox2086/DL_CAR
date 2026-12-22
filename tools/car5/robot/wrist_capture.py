"""Group 3: record a human-guided, open-jaw wrist descent. Never replay."""
if __name__ == '__main__': raise SystemExit('历史示教仅用于 3 号车原工位。5 号车请使用 BottleGuide。')
import copy
import os
import select
import signal
import sys
import time


def limit(axis, position, proposed):
    if axis != 14 or proposed <= position:
        return None, '本次仅支持 7 键下探'
    # Historical wrist envelope caps travel. It cannot establish clearance.
    goal = min(proposed, position + 24, 2089)
    if goal-position < 6:
        return None, '已到本次示教边界，请松键'
    return goal, ''


def check_row(row, origin):
    ticks=row['ticks']
    if any(row['errors']) or not all(row['enabled']):
        raise RuntimeError('舵机故障或卸力')
    if not all(11.0 <= v <= 13.5 for v in row['voltage']):
        raise RuntimeError('机械臂供电异常')
    if any(abs(ticks[k]-origin[k])>8 for k in (0,1,2,4)):
        raise RuntimeError('其他轴偏移，停止记录')
    if not origin[3]-5 <= ticks[3] <= 2089+4:
        raise RuntimeError('腕关节超出本次记录区间')


def extract(rows, origin):
    """Use measured samples only. No interpolation or old-record import."""
    if len(rows)<10:
        raise ValueError('采样不足')
    if any(abs(a-b)>5 for a,b in zip(rows[0]['ticks'],origin)):
        raise ValueError('起点与草稿末点不一致')
    last=rows[-1]['ticks']
    if last[3]-origin[3]<6 or last[3]>2089:
        raise ValueError('有效位移不足或超出区间')
    if any(max(col)-min(col)>3 for col in zip(*(r['ticks'] for r in rows[-6:]))):
        raise ValueError('终点尚未稳定')
    peak=origin[3]
    prev=rows[0]
    points=[]
    anchor=origin
    for row in rows:
        check_row(row,origin)
        pose=row['ticks']
        if not 0 <= row['t']-prev['t'] <= .50 or abs(pose[3]-prev['ticks'][3])>24:
            raise ValueError('记录间断或位置跳变')
        if pose[3]<peak-5:
            raise ValueError('腕关节反向偏移')
        peak=max(peak,pose[3])
        if pose[3]-anchor[3]>=24 and last[3]-pose[3]>=12:
            points.append(pose[:])
            anchor=pose
        prev=row
    points.append(last[:])
    for point,prior in zip(points,[origin]+points[:-1]):
        if not 6<=point[3]-prior[3]<=64 or any(abs(point[k]-prior[k])>8 for k in (0,1,2,4)):
            raise ValueError('采样点不满足单轴示教要求')
    return points


def run(check_only):
    import fcntl
    import arm_control as c
    import bottle_pick as p
    from arm_route_capture import ObservedBus, Recorder

    mac,device=c.identity(),c.port()
    if mac!='02:00:00:00:00:03' or device.name!='usb-FTDI_FT232R_USB_UART_GROUP003-if00-port0':
        raise RuntimeError('设备身份不一致')
    c.rclpy.init(signal_handler_options=c.SignalHandlerOptions.NO)
    station=c.Station()
    arm=None
    try:
        station.require_off_dock()
        station.ready()
        with (c.ROOT/'keyboard.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            arm=c.Arm(device)
            cfg=c.load_config(mac,device,arm)
            binding=p.binding_for(cfg)
            bounds=p.arm_bounds(arm)
            draft=p.read_draft(binding)
            route,moves,opening,closed,_=p.validate_route(draft,bounds)
            if ((opening,closed)!=(5213,6302) or route[0]!=(2303,2203,1993,1645,5213)
                    or p.PROFILE.exists() or draft.get('sealed')
                    or not p.mission_window(draft['target'])
                    or any(axis!=14 or goal<=route[i][3] for i,(axis,goal) in enumerate(moves))):
                raise ValueError('当前草稿与本次示教条件不符')
            origin=route[-1]
            state=p.teach_sample(arm,station,bounds)
            p.check_supply(state)
            p.require_open_pose(state,origin,opening)
            if not p.same_target(p.observe(station,timeout=8),draft['target']):
                raise ValueError('瓶子与高位记录不一致')
            trace=Recorder()

            class WristBus(ObservedBus):
                def sample(self,*args,**kw):
                    data=super().sample(require_torque=True)
                    check_row(trace.rows[-1],origin)
                    if trace.full or abs(data[15]['pos']-opening)>12:
                        raise RuntimeError('记录已满或偏离开位')
                    return data

                def write(self,i,addr,size,val):
                    if addr not in (108,112) and not (i==14 and addr==116):
                        raise RuntimeError('只允许手腕单轴点动')
                    return self.bus.write(i,addr,size,val)

            observed=WristBus(arm,trace)
            def settle():
                for _ in range(8):
                    station.verify()
                    observed.sample()
                    time.sleep(.04)
                if any(max(col)-min(col)>3 for col in zip(*(r['ticks'] for r in trace.rows[-8:]))):
                    raise RuntimeError('关节不稳定')
            settle()
            if any(abs(a-b)>5 for a,b in zip(trace.rows[-1]['ticks'],origin)):
                raise ValueError('请先核对实际起点')
            p.emit('【检查通过】',position=origin,steps=len(moves))
            if check_only:
                return
            if select.select([sys.stdin],[],[],0)[0]:
                raise RuntimeError('检测到预输入，请清空后重试')
            # Standard physical key relay owns motion and stops on key release.
            c.manual_jog(observed,station,return_limiter=limit)
            settle()
            points=extract(trace.rows,origin)
            updated=copy.deepcopy(draft)
            for ticks in points:
                updated['poses'].append(dict(zip(map(str,p.IDS),ticks)))
            p.validate_route(updated,bounds)
            p.emit('【记录待保存】',count=len(points),wrist=[v[3] for v in points])
            # Q must be explicit. EOF, Ctrl+C and a disconnected client never commit.
            if not select.select([sys.stdin],[],[],3)[0] or os.read(sys.stdin.fileno(),16)!=b'!':
                raise RuntimeError('会话中断，原草稿保留')
            end=p.teach_sample(arm,station,bounds)
            p.check_supply(end)
            p.require_open_pose(end,points[-1],opening)
            if p.read_draft(binding)!=draft or p.PROFILE.exists():
                raise RuntimeError('草稿或正式配置已发生变化')
            trace.save(c.ROOT/'reports',c.CONFIG.read_bytes(),arm.operating_modes,'completed')
            p.backup(p.DRAFT)
            p.save_record(p.DRAFT,updated)
            p.emit('【下探记录已保存】',steps=len(updated['poses'])-1,position=points[-1])
    finally:
        if arm is not None:
            arm.port.closePort()
        station.node.destroy_node()
        c.rclpy.try_shutdown()


if __name__=='__main__':
    if sys.argv[1:] not in (['--check'],['--operator']):
        sys.exit('Use --check or --operator')
    def stop(*_):
        raise KeyboardInterrupt
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,stop)
    try:
        run(sys.argv[1]=='--check')
    except (KeyboardInterrupt,RuntimeError,OSError,ValueError,TypeError,KeyError) as exc:
        print('【停止】',str(exc) or '会话已退出',flush=True)
        raise SystemExit(2)
