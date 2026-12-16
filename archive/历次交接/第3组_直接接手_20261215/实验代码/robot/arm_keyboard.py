#!/usr/bin/env python3
"""Bounded joint jog for a commissioned XM430 serial arm."""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import termios
import time
import tty

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncRead

ROOT = Path(__file__).resolve().parent
IDS = range(11, 16)
KEYS = {str(2*j+k+1 if 2*j+k+1<10 else 0): (11+j, 1 if k==0 else -1)
        for j in range(5) for k in range(2)}
STEP = 12
MAX_CURRENT = {11: 170, 12: 220, 13: 160, 14: 130, 15: 105}
COMMAND_STALE = .72


class Arm:
    def __init__(self, port):
        busy = subprocess.run(['fuser', str(port)],capture_output=True)
        if busy.returncode != 1:
            raise RuntimeError('机械臂串口已被占用，或无法确认独占使用')
        self.port = PortHandler(str(port))
        self.packet = PacketHandler(2.0)
        if not self.port.setBaudRate(1000000):
            raise RuntimeError('串口打不开。检查 dialout 权限和 USB。')
        self.reader = GroupSyncRead(self.port,self.packet,64,83)
        self.drive_modes={}
        self.operating_modes={}
        self.motion_started=False
        try:
            # The same OS-level lock is held by the application's base driver.
            fcntl.flock(self.port.ser.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            for i in IDS:
                model=result=err=None
                for attempt in range(3):
                    model,result,err=self.packet.ping(self.port,i)
                    if (model,result,err)==(1020,0,0):
                        break
                    # A single missed status packet should not abort an otherwise
                    # healthy half-duplex bus. Retry only transport timeouts.
                    if result == -3001 and attempt < 2:
                        time.sleep(.10)
                        continue
                    raise RuntimeError(f'舵机 {i} 型号或通信异常：{model}/{result}/{err}')
                self.drive_modes[i]=self.read(i,10,1)
                self.operating_modes[i]=self.read(i,11,1)
                if self.operating_modes[i] != (5 if i==15 else 3) or self.drive_modes[i] not in (0,1,4,5):
                    raise RuntimeError(f'舵机 {i} 的模式与此控制器不匹配')
                self.reader.addParam(i)
        except BaseException:
            self.port.closePort()
            raise

    def read(self, motor, addr, size):
        value, rc, err = getattr(self.packet,f'read{size}ByteTxRx')(self.port,motor,addr)
        if rc or err:
            raise RuntimeError(f'舵机 {motor} 读取地址 {addr} 失败：{rc}/{err}')
        if size == 4 and addr in (116, 132) and value >= 0x80000000:
            value -= 0x100000000
        return value

    def write(self, motor, addr, size, val):
        if size == 4:
            val &= 0xffffffff
        rc, err = getattr(self.packet,f'write{size}ByteTxRx')(self.port,motor,addr,val)
        if rc or err:
            raise RuntimeError(f'舵机 {motor} 写入地址 {addr} 失败：{rc}/{err}')
        if addr==116 or (addr==64 and val==1):
            self.motion_started=True

    def sample(self, require_torque=False):
        if self.reader.txRxPacket():
            raise RuntimeError('舵机状态通信失败')
        data={}
        for i in IDS:
            if not self.reader.isAvailable(i,64,83):
                raise RuntimeError(f'舵机 {i} 未返回完整状态')
            rd=lambda a,s: self.reader.getData(i,a,s)
            raw_i=rd(126,2)
            current=raw_i-65536 if raw_i>=32768 else raw_i
            goal=rd(116,4)
            position=rd(132,4)
            # XM430 reports Present Position as signed 32-bit while torque is
            # off. Goal Position is signed in Current-based Position mode.
            # Keep those values signed for all comparisons and diagnostics.
            if goal >= 0x80000000:
                goal -= 0x100000000
            if position >= 0x80000000:
                position -= 0x100000000
            data[i]={'torque':rd(64,1),'error':rd(70,1),'goal':goal,'pos':position,
                     'current_ticks':current,'voltage':rd(144,2)/10,'temp':rd(146,1)}
            m=data[i]
            if m['error'] or not 10.8<=m['voltage']<=13.5 or m['temp']>=65 or abs(current)>MAX_CURRENT[i]:
                raise RuntimeError(f'舵机 {i} 保护停机：{m}')
            if require_torque and not m['torque']:
                raise RuntimeError(f'舵机 {i} 未使能，已停止操作')
        return data


class Base:
    def __init__(self):
        self.node=rclpy.create_node('arm_jog_guard')
        self.odom=None
        self.commanded=0.
        self.node.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
        self.node.create_subscription(Twist,'/cmd_vel',self.on_command,qos_profile_sensor_data)

    def on_odom(self,msg):
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        age=self.node.get_clock().now().nanoseconds/1e9-stamp
        vel=max(abs(msg.twist.twist.linear.x),abs(msg.twist.twist.angular.z))
        self.odom=(time.monotonic(),vel) if -.3<age<.65 and math.isfinite(vel) else None

    def on_command(self,msg):
        if abs(msg.linear.x)>.001 or abs(msg.angular.z)>.001:
            self.commanded=time.monotonic()

    def verify(self):
        for _ in range(5):
            rclpy.spin_once(self.node,timeout_sec=0)
        now=time.monotonic()
        if not self.odom or now-self.odom[0]>.6 or self.odom[1]>.008 or now-self.commanded<1.:
            raise RuntimeError('底盘未确认静止，或有其他控制正在发送行驶指令')



if __name__ == "__main__":
    from arm_control import entry
    entry("check" if "--check" in sys.argv else "keyboard")
