"""Wait for separately powered arm, then execute the recorded home once."""
import time
import json
from pathlib import Path
from tb4.paths import ROOT
from tb4.arm.controller import main, emit

deadline=time.monotonic()+180
last=''
report=ROOT/'reports'/'arm_home_boot.json'
report.parent.mkdir(exist_ok=True)
while True:
    try:
        main('boot')
        report.write_text(json.dumps(dict(outcome='ready',at=time.time()))+'\n')
        break
    except (OSError,RuntimeError,ValueError) as exc:
        message=str(exc)
        if not any(word in message for word in ('串口','FTDI','通信','未返回','电压','型号或通信','静止')):
            report.write_text(json.dumps(dict(outcome='blocked',reason=message,at=time.time()),ensure_ascii=False)+'\n')
            emit('【归位未完成】',reason=message)
            raise SystemExit(2)
        if message!=last:
            emit('【等待机械臂电源或底盘数据】',reason=message)
            last=message
        if time.monotonic()>=deadline:
            report.write_text(json.dumps(dict(outcome='timeout',reason=message,at=time.time()),ensure_ascii=False)+'\n')
            raise SystemExit('等待超时，请在机械臂供电后运行 ArmHome')
        time.sleep(3)
