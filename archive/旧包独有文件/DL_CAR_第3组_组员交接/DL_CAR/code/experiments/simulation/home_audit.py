from pathlib import Path
import json, hashlib, re
from math import copysign
p=Path(__file__).resolve().parent
home=p/'inputs'/'reference.json'
config=json.loads(home.read_bytes())
raw=(p/'inputs'/'home_current.txt').read_text(encoding='utf-8-sig')
snapshot=json.loads(next(s[s.index('{'):] for s in raw.splitlines() if '"start":' in s))
motors=json.loads(next(s[s.index('{'):] for s in raw.splitlines() if '"motors":' in s))
assert config["mac"] in raw and config["serial"]==motors["serial"]
assert snapshot["home"] == [config["home"][str(i)] for i in range(11,16)]
rows=[]
for axis in range(11,16):
 key=str(axis)
 orig=config['home'][key]
 plus,minus,back=config['tests'][key]
 lo,hi=config['limits'][key]
 assert lo<minus<back<plus<hi and abs(back-orig)<=12
 value=snapshot['start'][axis-11]
 rows.append(dict(id=axis,original_bidirectional_test=[plus,minus,back],home=orig,return_difference_ticks=abs(back-orig),current=value,commissioned_range=[lo,hi],inside=(lo<=value<=hi),direct_delta_degrees=None if axis==15 else round((orig-value)*360/4096,2)))
rec=dict(mac=config['mac'],serial=config['serial'],old_measurement_source='arm_config.json / tests',new_measurement_source='E03-home-current.txt / ArmHomeCheck',recorded_route=bool(config.get('recovery')),current_in_ranges=all(x['inside'] for x in rows),axes=rows)
print(json.dumps(rec,ensure_ascii=False,indent=2))
