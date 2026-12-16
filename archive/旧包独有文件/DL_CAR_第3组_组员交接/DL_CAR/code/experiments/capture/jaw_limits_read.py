from arm_control import *
import datetime
m=identity()
p=port()
if m!='02:00:00:00:00:03' or 'GROUP003' not in p.name: raise SystemExit('binding')
with (ROOT/'keyboard.lock').open('a') as lock:
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    a=Arm(p)
    try:
        cfg=load_config(m,p,a)
        print(datetime.datetime.now(datetime.timezone.utc).isoformat(),m,p.name)
        print("jaw mode",a.operating_modes[15],"bounds",a.read(15,52,4)+8,a.read(15,48,4)-8,"offset",a.read(15,20,4))
        print("draft/profile",[(n,(ROOT/n).is_file()) for n in ['bottle_pick_draft.json','bottle_pick_profile.json','arm_planning_calibration.json']])
        print(json.dumps(a.sample()))
    finally:a.port.closePort()
