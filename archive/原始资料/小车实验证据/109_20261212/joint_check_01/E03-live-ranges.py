"""Group 3, .109 only. Read-only comparison with its commissioned pose."""
import datetime
import fcntl
import json
import time
from arm_control import ROOT, Arm, Station, identity, port, load_config, rclpy
from rclpy.signals import SignalHandlerOptions

def main():
    mac = identity()
    device = port()
    if mac != 'e4:5f:01:cf:19:d6' or device.name != 'usb-FTDI_FT232R_USB_UART_AL02B9AW-if00-port0':
        raise RuntimeError('Device identity mismatch')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    s = Station()
    try:
        s.ready()
        with (ROOT/'keyboard.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            a = Arm(device)
            try:
                cfg = load_config(mac, device, a)
                readings = []
                for _ in range(15):
                    s.verify()
                    readings.append(a.sample())
                    time.sleep(.08)
                axes=[]
                for i in range(11,16):
                    k = str(i)
                    lo,hi = cfg['limits'][k]
                    values = [m[i]['pos'] for m in readings]
                    axis = dict(id=i, mode=a.operating_modes[i],
                                range=[min(values),max(values)],accepted=[lo,hi],
                                home=cfg['home'][k],
                                inside=all(lo <= v <= hi for v in values),
                                torque=readings[-1][i]['torque'],
                                hardware_error=readings[-1][i]['error'])
                    axes.append(axis)
                print(json.dumps(dict(
                    checked_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
                    mac=mac,serial=device.name,axes=axes,
                    stationary_range_check=all(row['inside'] for row in axes),
                    stable_readings=all(row['range'][1]-row['range'][0]<=2 for row in axes),
                    min_supply=min(m['voltage'] for r in readings for m in r.values()),
                    recorded_return_path=bool(cfg.get('recovery')),
                    has_scene_file=(ROOT/'arm_planning_calibration.json').is_file(),
                    caution='Raw signed counts only. Never use modulo to force a match. Check-only, no motion.'
                ),indent=2))
            finally:
                a.port.closePort()
    finally:
        s.node.destroy_node()
        rclpy.try_shutdown()

if __name__=='__main__':
    main()
