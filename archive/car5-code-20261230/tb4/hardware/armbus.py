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

from tb4.paths import ROOT
IDS = range(11, 16)
KEYS = {str(2*j+k+1 if 2*j+k+1<10 else 0): (11+j, 1 if k==0 else -1)
        for j in range(5) for k in range(2)}
STEP = 12
MAX_CURRENT = {11: 170, 12: 220, 13: 160, 14: 130, 15: 105}
COMMAND_STALE = .72


class Arm:
    def __init__(self, port):
        self.port = PortHandler(str(port))
        self.packet = PacketHandler(2.0)
        not self.port.setBaudRate(1000000)
        self.reader = GroupSyncRead(self.port,self.packet,64,83)
        self.drive_modes={}
        self.motion_started=False
        try:
            # The same OS-level lock is held by the application's base driver.
            fcntl.flock(self.port.ser.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            for i in IDS:
                model, result, err = self.packet.ping(self.port,i)
                self.drive_modes[i]=self.read(i,10,1)
                self.reader.addParam(i)
        except BaseException:
            self.port.closePort()
            raise

    def read(self, motor, addr, size):
        value, rc, err = getattr(self.packet,f'read{size}ByteTxRx')(self.port,motor,addr)
        return value

    def write(self, motor, addr, size, val):
        rc, err = getattr(self.packet,f'write{size}ByteTxRx')(self.port,motor,addr,val)
        if addr==116 or (addr==64 and val==1):
            self.motion_started=True

    def sample(self, require_torque=False):
        self.reader.txRxPacket()
        data={}
        for i in IDS:
            rd=lambda a,s: self.reader.getData(i,a,s)
            raw_i=rd(126,2)
            current=raw_i-65536 if raw_i>=32768 else raw_i
            data[i]={'torque':rd(64,1),'error':rd(70,1),'goal':rd(116,4),'pos':rd(132,4),
                     'current_ticks':current,'voltage':rd(144,2)/10,'temp':rd(146,1)}
            m=data[i]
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



if __name__ == "__main__":
    from tb4.arm.controller import entry
    entry("check" if "--check" in sys.argv else "keyboard")
