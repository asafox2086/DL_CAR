from arm_control import *
import datetime
mac=identity()
dev=port()
if mac!="02:00:00:00:00:03" or "GROUP003" not in dev.name:raise SystemExit("wrong group")
with (ROOT/"keyboard.lock").open("a") as lock:
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    a=Arm(dev)
    try:
        cfg=load_config(mac,dev,a)
        print(datetime.datetime.now(datetime.timezone.utc).isoformat(),mac,dev)
        print("bounds",[(i,a.read(i,52,4)+8,a.read(i,48,4)-8) for i in IDS],"jaw limit/current",a.read(15,38,2),a.read(15,102,2))
        values=[]
        for _ in range(15):
            d=a.sample()
            values.append([d[i]["pos"] for i in IDS])
            time.sleep(.08)
        print("ranges",[(min(x),max(x)) for x in zip(*values)])
        print(json.dumps(d))
    finally:
        a.port.closePort()
