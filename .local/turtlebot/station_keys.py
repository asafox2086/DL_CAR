"""One foreground console for group 3. Manual keys only. No motion on undock."""
import ctypes
from ctypes import wintypes
from pathlib import Path
import queue
import json
import traceback
import subprocess
import sys
import threading
import time
from datetime import datetime
import arm_wide_keys as k

ROOT=Path(__file__).resolve().parent
def log_event(line):
    folder=ROOT/'arm_observations'
    try:
        folder.mkdir(exist_ok=True)
        with (folder/'station_teach.log').open('a',encoding='utf8') as fp:
            print(datetime.now().isoformat(timespec='seconds'),line,file=fp)
    except OSError:
        pass
SSH=['ssh','-i',str(Path.home()/'.ssh/id_ed25519_tb4_start'),'-o','IdentitiesOnly=yes',
     '-o','BatchMode=yes','-o','ConnectTimeout=5','-o','StrictHostKeyChecking=yes',
     '-o','ServerAliveInterval=4','-o','ServerAliveCountMax=3']
HOST='ubuntu@192.168.1.109'
SETUP=('cd ~/tb4_start && grep -Fxq e4:5f:01:cf:19:d6 /sys/class/net/wlan0/address && '
       'source /opt/ros/humble/setup.bash && source /etc/turtlebot4/setup.bash && '
       'export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 && ')
def command(mode):
    return SSH+['-T',HOST,SETUP+'python3 -B -u station_teach.py '+mode]

class Stage:
    def __init__(self):
        self.key=None
        self.ready=False
        self.pending=False
        self.done=False
        self.q_down=False
        self.keys=k.KeyState()
    def notice(self,line):
        if line=='【在线】':return None
        if line.startswith('【本步】'):
            code,_,self.note=line[len('【本步】'):].partition(' ')
            if code not in ('7','8','9','0','-'):raise RuntimeError('无法识别该步')
            self.key=code.encode()
            self.ready=False
            self.keys=k.KeyState()
            return None
        if line.startswith('【就绪】'):
            if not self.key or self.pending:raise RuntimeError('收到异常步骤')
            self.ready=True
            print('\n【就绪】'+self.note,flush=True)
            if self.key==b'0':print('开位 5213。到边界松开，等松键反馈再按 Q。',flush=True)
            return None
        if self.key==b'0' and line.startswith('【松键反馈】'):
            try:
                pos=json.loads(line[line.index('{'):])['position']
                print('【开爪】当前位置',pos,'，'+('已接近开位，停稳后 Q 核对' if abs(pos-5213)<=12 else '距开位还差 '+str(abs(pos-5213))+' 刻度，请先目视检查'),flush=True)
            except (KeyError,TypeError,ValueError):pass
        if line.startswith('【等待本步确认】'):
            if not self.pending:raise RuntimeError('未收到现场 Q')
            self.pending=False
            self.key=None
            return b'!'
        if line.startswith(('【进入现场终端】','【手动收尾完成】')):self.done=True
        if line.startswith('【示教进度】'):return None
        print(line.replace('【辅助归位】','【本步】'),flush=True)
    def handle(self,event,window,physical):
        result=self.keys.update(event,window)
        if result==b'x':return b'x'
        if result==b'q':
            if self.q_down:return None
            self.q_down=True
            if not self.ready or not window or not physical(0x51):return None
            if any(physical(key) for key in k.DIGITS):
                print('先松开数字键，停稳再按 Q。',flush=True)
                self.keys.active=None
                return None
            self.ready=False
            self.pending=True
            self.keys.active=None
            return b'q'
        if not self.ready:self.keys.active=None
        return None
    def desired(self,window,physical):
        if not physical(0x51):self.q_down=False
        key=self.keys.current(window,physical)
        if not self.ready or self.key==b'-':return None
        return self.key if key==self.key else b's'

def watch():
    print('【在座准备】仅监听离座和停车。先让空瓶与夹爪分开。离座前按手册安置机械臂。',flush=True)
    while True:
        with subprocess.Popen(command('--wait'),stdin=subprocess.PIPE,stdout=subprocess.PIPE) as proc:
            seen=False
            for line in proc.stdout:
                line=line.decode('utf8','replace').strip()
                log_event(line)
                print(line,flush=True)
                if line=='【离座停稳】':seen=True
            rc=proc.wait()
        if rc==0 and seen:return True
        if rc!=255:return False
        print('【等待】SSH 中断，正在只读重连。')
        time.sleep(3)

def send_checked(proc,value):
    try:
        if proc.poll() is not None:raise BrokenPipeError('SSH 进程已退出')
        k.send(proc,value)
    except (OSError,ValueError) as exc:
        log_event('SSH write failed: '+repr(exc)+' rc='+str(proc.poll()))
        raise RuntimeError('键控连接已关闭，松开按键。本次输入不会重发。请看上方车端日志。') from exc

def keyboard(proc):
    kernel,user=k.api()
    handle=kernel.GetStdHandle(-10)
    mode=wintypes.DWORD()
    if not kernel.GetConsoleMode(handle,ctypes.byref(mode)):
        raise RuntimeError('请用前台 Windows 终端')
    physical=lambda vk:bool(user.GetAsyncKeyState(vk)&0x8000)
    messages=queue.Queue()
    def reader():
        try:
            for raw in proc.stdout:
                line=raw.decode('utf8','replace').rstrip()
                messages.put(line)
                if line and line!='【在线】':log_event(line)
        except OSError as exc:
            log_event('SSH read failed: '+repr(exc))
            messages.put('【连接关闭】读取 SSH 输出失败，松开按键。')
        finally:messages.put(None)
    threading.Thread(target=reader,daemon=True).start()
    state=Stage()
    pending,count=wintypes.DWORD(),wintypes.DWORD()
    events=(k.ConsoleEvent*32)()
    last=0.
    prev=None
    try:
        if not kernel.SetConsoleMode(handle,mode.value & ~(1|2|4|0x0200|0x0040)|0x0080):
            raise ctypes.WinError(ctypes.get_last_error())
        while True:
            while not messages.empty():
                line=messages.get()
                if line is None:
                    rc=proc.wait(timeout=5)
                    log_event('SSH exit '+str(rc))
                    if rc==255:print('【SSH 已断开】请松开按键，保留上次保存的步骤。')
                    return rc==0 and state.done
                response=state.notice(line)
                if response:send_checked(proc,response)
                if line.startswith('【就绪】'):
                    state.keys.pressed.update(v for v in k.DIGITS if physical(v))
                    prev=None
            if not kernel.GetNumberOfConsoleInputEvents(handle,ctypes.byref(pending)):
                raise ctypes.WinError(ctypes.get_last_error())
            window=user.GetForegroundWindow()
            if pending.value:
                if not kernel.ReadConsoleInputW(handle,events,min(len(events),pending.value),ctypes.byref(count)):
                    raise ctypes.WinError(ctypes.get_last_error())
                for i in range(count.value):
                    if events[i].kind!=1:continue
                    event=events[i].event.key
                    if event.down and event.vk in k.DIGITS and not physical(event.vk):continue
                    result=state.handle(event,window,physical)
                    if result==b'x':
                        send_checked(proc,b'sx')
                        return False
                    if result==b'q':
                        send_checked(proc,b'q')
                        log_event('本机 Q 已发送，等待车端应答')
                        print('【核对中】请松键，等待下一条就绪提示。',flush=True)
            value=state.desired(window,physical)
            now=time.monotonic()
            if value is not None and (prev!=value or value!=b's' and now-last>=k.HEARTBEAT):
                send_checked(proc,value)
                prev,last=value,now
            time.sleep(.012)
    finally:
        kernel.SetConsoleMode(handle,mode)
        if proc.poll() is None:
            try:k.send(proc,b'sx')
            except (OSError,ValueError):pass
            try:proc.stdin.close()
            except OSError:pass
            try:proc.wait(timeout=6)
            except subprocess.TimeoutExpired:proc.terminate()

def main():
    if not watch():return 2
    print('手臂空载，指尖与瓶子分开，底盘停稳。现场全程观察，手移开。')
    print('仅按本步数字，松键或空格停。方向异常、将碰到物体或看不清就松键，Ctrl+C 退出。')
    if input('输入大写 GO 开始手动示教 > ').strip()!='GO':return 0
    with subprocess.Popen(command('--manual'),stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT,bufsize=0) as proc:
        if not keyboard(proc):return 2
    print('【现场试夹】下面是 BottleGuide。先输入 check，预检通过后现场核对路径，再输入 trial。')
    print('trial 将沿刚才的记录下探。按屏幕提示确认夹持和提起。q 退出。',flush=True)
    return subprocess.call(SSH+['-tt',HOST,SETUP+'exec python3 -B -u bottle_pick.py --guide'])

if __name__=='__main__':
    sys.stdout.reconfigure(encoding='utf8',errors='replace')
    try:raise SystemExit(main())
    except (OSError,ValueError,RuntimeError,KeyboardInterrupt,EOFError,subprocess.TimeoutExpired) as exc:
        log_event(traceback.format_exc())
        print('【结束】',str(exc) or '操作取消')
        raise SystemExit(2)
