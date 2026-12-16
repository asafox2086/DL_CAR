"""Read measured encoder-to-model samples for a single referenced arm session.
Reports interpolation residuals and static model coordinates, never commands.
"""
import argparse
from bisect import bisect_left
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
URDF = HERE/'combined_checked_unverified.urdf'
NAMES = {str(i):('omx_joint'+str(i-10) if i!=15 else 'omx_gripper') for i in range(11,16)}


def need(value, reason):
    if not value:
        raise ValueError(reason)


def template(trace):
    return dict(source_digest=hashlib.sha256(URDF.read_bytes()).hexdigest(),
                mac=trace['mac'],serial=trace['serial'],config_sha256=trace['config_sha256'],
                reference_session=trace['finished_utc'], measured_by='',
                axes={key:dict(joint=name,unit='mm' if key=='15' else 'deg',samples=[],holdout=[])
                      for key,name in NAMES.items()})


def pair(row):
    need(isinstance(row,list) and len(row)==2 and type(row[0]) is int and
         type(row[1]) in (float,int) and math.isfinite(row[1]), 'expected [signed integer ticks, finite measured value]')
    return row


def fit_axis(data, joint, unit):
    name=joint.get('name')
    need(data['joint']==name and data['unit']==unit, 'axis or unit mismatch')
    samples=sorted(pair(p) for p in data['samples'])
    need(len(samples)>=2, 'two measured endpoints required')
    lo,hi=samples[0][0],samples[-1][0]
    need(0 < hi-lo < 4096, 'mixed encoder reference or degenerate samples')
    if unit=='deg':
        need(0<=lo<hi<=4095,'single-turn revolute axis expected')
    else:
        need(-1048575<=lo<hi<=1048575,'signed position out of range')
    direction=1 if samples[0][1]<samples[-1][1] else -1
    need(all(a<c and direction*(d-b)>0 for (a,b),(c,d) in zip(samples,samples[1:])),
         'ticks and observed model displacement must be strictly monotonic')
    limit=joint.find('limit')
    def metric(value):
        result=math.radians(value) if unit=='deg' else value*.001
        need(float(limit.get('lower'))<=result<=float(limit.get('upper')), 'measurement outside URDF joint bounds')
        return result
    for tick,value in samples:
        metric(value)
    def estimate(tick):
        need(type(tick) is int and lo<=tick<=hi,'raw position outside measured interval')
        n=max(1,bisect_left([a for a,b in samples],tick))
        a,b=samples[n-1]
        c,d=samples[n]
        return b+(tick-a)*(d-b)/(c-a)
    residuals=[]
    for row in data['holdout']:
        t,value=pair(row)
        need(all(t!=a for a,b in samples), 'holdout must be independent')
        metric(value)
        residuals.append(estimate(t)-value)
    need(residuals,'independent holdout required')
    return (lambda t:metric(estimate(t))),dict(interval=[lo,hi],unit=unit,
        holdout_max_abs=max(map(abs,residuals)),holdout_count=len(residuals))


def project(trace,data):
    expected=template(trace)
    for key in ('source_digest','mac','serial','config_sha256','reference_session'):
        need(expected[key]==data[key],key+' mismatch')
    need(isinstance(data['measured_by'],str) and data['measured_by'].strip(),'enter source of measurements')
    need(set(data['axes'])==set(NAMES),'five channels required')
    need(trace['operating_modes']=={'11':3,'12':3,'13':3,'14':3,'15':5}, 'operating mode mismatch')
    joints={j.get('name'):j for j in ET.parse(URDF).findall('joint')}
    funcs={}
    summary={}
    for k,name in NAMES.items():
        funcs[k],summary[k]=fit_axis(data['axes'][k],joints[name],expected['axes'][k]['unit'])
    mapped=[]
    for sample in trace['samples']:
        ticks=sample['ticks']
        need(len(ticks)==5 and not any(sample['errors']),'invalid measured frame')
        mapped.append(dict(t=sample['t'],q={name:funcs[k](ticks[i]) for i,(k,name) in enumerate(NAMES.items())}))
    need(mapped,'empty trace')
    return dict(scope='offline_model_coordinates',reference_session=trace['finished_utc'],
                unit='rad, m',axes=summary,frames=mapped)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace',type=Path)
    parser.add_argument('measurements',nargs='?',type=Path)
    args=parser.parse_args()
    trace=json.loads(args.trace.read_bytes())
    result=project(trace,json.loads(args.measurements.read_bytes())) if args.measurements else template(trace)
    print(json.dumps(result,indent=2,allow_nan=False))
