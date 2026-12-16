"""Relay real Windows console key-down and key-up events to the robot."""
import argparse
import ctypes
from ctypes import wintypes
from ipaddress import IPv4Address
from pathlib import Path
import subprocess
import sys
from threading import Event, Thread
import time


class KeyEvent(ctypes.Structure):
    _fields_ = [
        ('down', wintypes.BOOL), ('repeat', wintypes.WORD),
        ('vk', wintypes.WORD), ('scan', wintypes.WORD),
        ('character', wintypes.WCHAR), ('modifiers', wintypes.DWORD),
    ]


class EventData(ctypes.Union):
    _fields_ = [('key', KeyEvent), ('padding', wintypes.DWORD * 4)]


class ConsoleEvent(ctypes.Structure):
    _fields_ = [('kind', wintypes.WORD), ('event', EventData)]


DIGITS = {base+key: str(key).encode() for base in (0x30, 0x60) for key in range(10)}
HEARTBEAT = .060


class KeyState:
    def __init__(self):
        self.active = None
        self.pressed = set()
        self.focus = None

    def update(self, event, window):
        key = event.vk
        if not event.down:
            # ConPTY may synthesize release records. The physical poll decides when to stop.
            return None
        if key == 0x43 and event.modifiers & 0x0c:
            return b'x'
        if key == 0x51 and not event.modifiers & 0x0f:
            return b'q'
        if key == 0x20:
            self.active = None
        if key in DIGITS and key not in self.pressed:
            self.pressed.add(key)
            if window and not event.modifiers & 0x0f:
                self.active = key
                self.focus = window
        return None

    def current(self, window, physical):
        self.pressed.intersection_update(key for key in tuple(self.pressed) if physical(key))
        if (self.focus != window or self.active not in self.pressed
                or any(physical(key) for key in (0x11,0x12,0x5b,0x5c))):
            self.active = None
        return DIGITS.get(self.active,b's')


def api():
    kernel=ctypes.WinDLL('kernel32',use_last_error=True)
    user=ctypes.WinDLL('user32',use_last_error=True)
    kernel.GetStdHandle.argtypes=[wintypes.DWORD]
    kernel.GetStdHandle.restype=wintypes.HANDLE
    kernel.GetConsoleMode.argtypes=[wintypes.HANDLE,ctypes.POINTER(wintypes.DWORD)]
    kernel.SetConsoleMode.argtypes=[wintypes.HANDLE,wintypes.DWORD]
    kernel.GetNumberOfConsoleInputEvents.argtypes=[wintypes.HANDLE,ctypes.POINTER(wintypes.DWORD)]
    kernel.ReadConsoleInputW.argtypes=[wintypes.HANDLE,ctypes.POINTER(ConsoleEvent),
                                      wintypes.DWORD,ctypes.POINTER(wintypes.DWORD)]
    user.GetForegroundWindow.restype=wintypes.HWND
    user.GetAsyncKeyState.argtypes=[ctypes.c_int]
    user.GetAsyncKeyState.restype=ctypes.c_short
    return kernel,user


def send(process, value):
    process.stdin.write(value)


def relay(address, teach=False, record_route=False, return_guide=False, wrist=False):
    if wrist and (str(address)!='192.168.1.109' or teach or return_guide or record_route):
        raise RuntimeError('手腕记录仅限第 3 组本车单独使用')
    if return_guide and str(address)!='192.168.1.109':
        raise RuntimeError('辅助归位仅用于第 3 组登记的车辆')
    kernel,user=api()
    handle=kernel.GetStdHandle(-10)
    mode=wintypes.DWORD()
    if not kernel.GetConsoleMode(handle,ctypes.byref(mode)):
        raise RuntimeError('请在前台 Windows PowerShell 或 Windows Terminal 内启动')
    # The group 3 recorder uses manual_jog with an independent station guard.
    if str(address)=='192.168.1.109' and not teach:
        record_route=True
    command=['ssh','-T','-i',str(Path.home()/'.ssh/id_ed25519_tb4_start'),'-o','IdentitiesOnly=yes','-o','BatchMode=yes','-o','ConnectTimeout=8','-o',
             'StrictHostKeyChecking=yes','-o','ServerAliveInterval=2','-o','ServerAliveCountMax=2',
             f'ubuntu@{address}','bash ~/tb4_start/run.sh '+('arm-return-guide' if return_guide else 'arm-route-record' if record_route else 'arm-teach' if teach else 'arm-wide')]
    if wrist:
        command[-1]=('cd ~/tb4_start && source /opt/ros/humble/setup.bash && '
                     'source /etc/turtlebot4/setup.bash && OPENBLAS_NUM_THREADS=1 '
                     'python3 -B -u wrist_capture.py --operator')
    ready=Event()
    save_requested=Event()
    # Reporting uses existing stdout only. It cannot send a key or choose a goal.
    display=None
    power=None
    if record_route and str(address)=='192.168.1.109' and not wrist:
        from arm_angle_review import AngleDisplay
        display=AngleDisplay()
    if str(address)=='192.168.1.109':
        from base_battery_observer import BatteryMonitor
        power=BatteryMonitor()
    process=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT,bufsize=0)

    def output():
        for line in process.stdout:
            message=line.decode('utf-8',errors='replace')
            if wrist and message.startswith('【就绪】'):
                message='【就绪】只启用 7 键控制手腕下探。松键或空格停，Q 保存草稿退出，Ctrl+C 取消。\n'
            if wrist and message.startswith('【辅助归位】'):
                message=message.replace('【辅助归位】','【手腕示教】',1)
            print(message,end='',flush=True)
            if wrist and message.startswith('【记录待保存】') and save_requested.is_set():
                send(process,b'!')
            if message.startswith('【就绪】'):
                ready.set()
            if display:
                display.observe(message)

    thread=Thread(target=output,daemon=True)
    thread.start()
    state=KeyState()
    pending=wintypes.DWORD()
    count=wintypes.DWORD()
    events=(ConsoleEvent*32)()
    previous=None
    last=0.
    accepting_until=None
    # Console event mode delivers both press and release, including Ctrl+C.
    try:
        if power:
            power.start()
        if not kernel.SetConsoleMode(handle,mode.value & ~(1|2|4|0x0200)):
            raise ctypes.WinError(ctypes.get_last_error())
        while process.poll() is None:
            if not kernel.GetNumberOfConsoleInputEvents(handle,ctypes.byref(pending)):
                raise ctypes.WinError(ctypes.get_last_error())
            window=user.GetForegroundWindow()
            if pending.value:
                if not kernel.ReadConsoleInputW(handle,events,min(len(events),pending.value),ctypes.byref(count)):
                    raise ctypes.WinError(ctypes.get_last_error())
                for index in range(count.value):
                    event=events[index]
                    if event.kind==1:
                        result=state.update(event.event.key,window)
                        if result==b'x' or (accepting_until and event.event.key.vk==0x20 and event.event.key.down):
                            send(process,b'sx')
                            return process.wait(timeout=6)
                        if result==b'q' and not accepting_until:
                            if wrist:
                                if not ready.is_set():
                                    send(process,b'sx')
                                    return process.wait(timeout=6)
                                save_requested.set()
                            if teach and not ready.is_set():
                                send(process,b'sx')
                                return process.wait(timeout=6)
                            send(process,b'q')
                            if not teach:
                                return process.wait(timeout=6)
                            accepting_until=time.monotonic()+60
                            print('【首次验收】正在核对五轴。空格或 Ctrl+C 中止。',flush=True)
                        if not ready.is_set():
                            state.active=None
            if accepting_until is not None:
                if time.monotonic()>=accepting_until:
                    send(process,b'sx')
                    return process.wait(timeout=6)
                time.sleep(.012)
                continue
            desired=state.current(window,lambda vk:bool(user.GetAsyncKeyState(vk)&0x8000))
            if wrist and desired!=b'7':
                desired=b's'
            now=time.monotonic()
            if ready.is_set() and (desired!=previous or desired!=b's' and now-last>=HEARTBEAT):
                send(process,desired)
                previous=desired
                last=now
            time.sleep(.012)
        return process.returncode
    except KeyboardInterrupt:
        return 0
    finally:
        kernel.SetConsoleMode(handle,mode)
        if process.poll() is None:
            try:
                send(process,b'sx')
            except OSError:
                pass
            process.stdin.close()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.terminate()
                process.wait(timeout=2)
        thread.join(timeout=1)
        if power:
            power.stop()
        if display and not thread.is_alive():
            display.finish()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('robot_address',type=IPv4Address)
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--teach',action='store_true')
    mode.add_argument('--record-route',action='store_true')
    mode.add_argument('--return-guide',action='store_true')
    mode.add_argument('--wrist',action='store_true')
    args=parser.parse_args()
    if sys.platform!='win32':
        parser.error('连续按键客户端在 Windows PowerShell 终端运行')
    for stream in (sys.stdout,sys.stderr):
        stream.reconfigure(encoding='utf-8',errors='replace')
    try:
        return relay(args.robot_address,args.teach,args.record_route,args.return_guide,args.wrist)
    except (OSError,RuntimeError,subprocess.TimeoutExpired) as error:
        print(f'【已结束】{error}',flush=True)
        return 2


if __name__=='__main__':
    raise SystemExit(main())
