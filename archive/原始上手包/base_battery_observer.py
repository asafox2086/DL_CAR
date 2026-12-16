"""Read-only telemetry for group 3. Separate from control commands and the servo bus."""
from datetime import datetime
from pathlib import Path
from threading import Thread
import json
import math
import subprocess
import sys

# Sent over an independent SSH stdin stream. Never issues a ROS command.
PROBE = r"""
import json, math, time
from pathlib import Path
from arm_control import identity
if identity()!='e4:5f:01:cf:19:d6':
    raise RuntimeError('Identity mismatch')
import rclpy
from sensor_msgs.msg import BatteryState
from irobot_create_msgs.msg import DockStatus
from rclpy.qos import qos_profile_sensor_data
rclpy.init()
node=rclpy.create_node('group3_battery_observer')
samples=[]
dock=[]
def dock_cb(m):
    dock[:]=[(time.monotonic(),bool(m.is_docked))]
def battery_cb(m):
    ts=m.header.stamp.sec+m.header.stamp.nanosec/1e9
    if not -.5<time.time()-ts<12 or (samples and ts<=samples[-1][1]):
        return
    if not (0<=m.percentage<=1 and math.isfinite(m.voltage) and m.voltage>0):
        return
    samples.append((time.monotonic(),ts))
    if len(samples)>2:
        del samples[0]
    if len(samples)==2 and samples[-1][1]-samples[-2][1]<12:
        data=dict(time=ts,percent=100*m.percentage,voltage=m.voltage,status=int(m.power_supply_status),
                  docked=dock[-1][1] if dock and time.monotonic()-dock[-1][0]<3 else None)
        print(json.dumps(data,allow_nan=False),flush=True)
node.create_subscription(DockStatus,'/dock_status',dock_cb,qos_profile_sensor_data)
node.create_subscription(BatteryState,'/battery_state',battery_cb,qos_profile_sensor_data)
start=time.monotonic()
last=None
try:
    while rclpy.ok() and time.monotonic()-start<7200:
        rclpy.spin_once(node,timeout_sec=.5)
        if samples and len(samples)==2:
            last=samples[-1][0]
        if time.monotonic()-(last or start)>(14 if last else 25):
            raise RuntimeError('Battery feed unavailable')
finally:
    node.destroy_node()
    rclpy.try_shutdown()
"""

def format_reading(row):
    pct,volts=row['percent'],row['voltage']
    if not (0<=pct<=100 and math.isfinite(volts) and volts>0):
        raise ValueError('无效的底盘电量')
    state={1:'充电',2:'放电',3:'未充电',4:'满电'}.get(row.get('status'),'电源状态未知')
    dock={True:'在座',False:'离座'}.get(row.get('docked'),'停靠状态待更新')
    alert='  【低电提醒】' if pct<25-1e-5 else ''
    return f'【底盘电池】{pct:.1f}%   {volts:.2f} V   {state}   {dock}'+alert

def command():
    return ['ssh','-T','-i',str(Path.home()/'.ssh/id_ed25519_tb4_start'),
            '-o','IdentitiesOnly=yes','-o','StrictHostKeyChecking=yes','-o','BatchMode=yes',
            '-o','ConnectTimeout=6','-o','ServerAliveInterval=4','-o','ServerAliveCountMax=2',
            'ubuntu@192.168.1.109',
            'cd ~/tb4_start && source /opt/ros/humble/setup.bash && source /etc/turtlebot4/setup.bash && OPENBLAS_NUM_THREADS=1 python3 -u -']

class BatteryMonitor:
    def __init__(self):
        self.proc=None
        self.stopping=False
        self.thread=Thread(target=self.watch,daemon=True)

    def watch(self):
        try:
            with subprocess.Popen(command(),stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                  stderr=subprocess.DEVNULL) as proc:
                self.proc=proc
                try:
                    if self.stopping:
                        return
                    proc.stdin.write(PROBE.encode('ascii'))
                    proc.stdin.close()
                    prev=None
                    folder=Path(__file__).resolve().parent/'arm_observations'
                    folder.mkdir(exist_ok=True)
                    path=folder/('base_battery_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.jsonl')
                    with path.open('x',encoding='utf-8') as log:
                        for line in proc.stdout:
                            if self.stopping:
                                break
                            row=json.loads(line)
                            msg=format_reading(row)
                            key=(round(row['percent'],1),row['status'],row['docked'])
                            if key!=prev:
                                print(msg,flush=True)
                                prev=key
                            log.write(json.dumps(row,allow_nan=False)+'\n')
                            log.flush()
                finally:
                    if proc.poll() is None:
                        proc.terminate()
        except (OSError,ValueError,KeyError,TypeError,subprocess.SubprocessError):
            pass
        finally:
            if not self.stopping:
                print('【底盘电池】实时数据中断，之前的读数已过期。',flush=True)

    def start(self):
        self.thread.start()

    def stop(self):
        self.stopping=True
        if self.proc and self.proc.poll() is None:
            try:
                self.proc.terminate()
            except OSError:
                pass
        self.thread.join(timeout=2)

def read_once():
    code=PROBE.replace("while rclpy.ok() and", "while len(samples)<2 and rclpy.ok() and")
    r=subprocess.run(command(),input=code.encode('ascii'),stdout=subprocess.PIPE,
                     timeout=42,check=True)
    readings=[json.loads(x) for x in r.stdout.splitlines() if x.strip()]
    if not readings:
        raise RuntimeError('底盘电量数据暂不可用')
    return format_reading(readings[-1])

if __name__=='__main__':
    sys.stdout.reconfigure(encoding='utf8')
    try:
        print(read_once())
    except (RuntimeError,OSError,ValueError,subprocess.SubprocessError) as error:
        print('【底盘电池】实时数据不可用',type(error).__name__)
        raise SystemExit(2)
