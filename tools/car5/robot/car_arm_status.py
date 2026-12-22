#!/usr/bin/env python3
"""Read the five arm motors and check setup margins without enabling torque."""
from pathlib import Path
import json, time
from arm_keyboard import Arm,IDS,MAX_CURRENT

def main():
    root=Path(__file__).resolve().parent
    mac=Path('/sys/class/net/wlan0/address').read_text().strip()
    if mac!=json.loads((root/'identity.json').read_text())['wlan_mac'] or mac!='02:00:00:00:00:03':
        raise RuntimeError("车辆身份与本机登记不一致")
    port=Path('/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_GROUP003-if00-port0')
    if not port.is_char_device():
        raise RuntimeError("机械臂串口与本车登记不一致")
    arm=Arm(port)
    try:
        data=[]
        for n in range(3):
            row={}
            for i in IDS:
                pos=arm.read(i,132,4)
                if pos>=2**31:pos-=2**32
                current=(arm.read(i,126,2)+32768)%65536-32768
                row[i]=(arm.read(i,144,2),arm.read(i,64,1),arm.read(i,70,1),arm.read(i,146,1),current,pos)
            data.append(row)
            time.sleep(.12)
        flags=[]
        print('舵机   电压范围        扭矩  错误   温度   位置')
        for i in IDS:
            samples=[r[i] for r in data]
            low=min(v[0] for v in samples)
            high=max(v[0] for v in samples)
            _,torque,err,temp,_,pos=samples[-1]
            print(f'{i:>3}    {low/10:.1f}～{high/10:.1f} V      {torque}     {err}     {temp}℃    {pos}')
            if low<108 or high>135:flags.append(f'{i} 号电压超出程序范围 10.8～13.5 V')
            if any(r[2] or r[3]>=65 or abs(r[4])>MAX_CURRENT[i] for r in samples):flags.append(f'{i} 号温度、电流或错误码需检查')
            if not (root/'arm_config.json').exists() and arm.operating_modes[i]==3 and not 36<=pos%4096<=4059:
                flags.append(f'{i} 号在首次标定范围边缘，当前姿态不适合 ArmSetup')
        if flags:
            print('【机械臂待处理】'+'。'.join(flags))
            return 2
        print('【通过】五轴静态读数符合程序范围。')
        return 0
    finally:
        arm.port.closePort()

if __name__=='__main__':
    try:raise SystemExit(main())
    except Exception as exc:
        print('【静态检查停止】',exc)
        raise SystemExit(2)
