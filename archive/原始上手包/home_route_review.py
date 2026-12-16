"""Offline analysis of group 3 arm traces. The output is evidence, never a motion profile.

    python home_route_review.py --config arm_config.json --trace a.json b.json --output review.json

--trace may be repeated. Optional power_session_id is a recorder-supplied
identifier for uninterrupted arm power, not the host boot ID. Even identical
identifiers cannot prove what happened between files. No inferred transitions
are exported. Indices are inclusive and zero-based within each source file.
"""
import argparse
from datetime import datetime, timedelta
import hashlib
import json
import math
import os
from pathlib import Path
from statistics import median
import sys
import tempfile


KIND = 'group3_home_observations_v1'
MAC = 'e4:5f:01:cf:19:d6'
SERIAL = 'usb-FTDI_FT232R_USB_UART_AL02B9AW-if00-port0'
ORIGINAL = 'a66a3b004bafcfb4898baa0aeef25c75a8179e6975fea50f091c1636450a23e5'
# Existing archived captures have known byte hashes. Future files get a
# reproducibility digest only, never an assertion of source authenticity.
ARCHIVED = {
    'arm_trace_20261212T081547784570Z.json': 'e2c10576932a53a1e9565e10592305ec748a2ef3bd0f9dbaa4dc685e1f9fb32b',
    'arm_trace_20261212T090133031216Z.json': '47329f7242222a1dc58d57d677feaa372b3248876b9a5d9a6db26f0c86e45432',
    'arm_trace_20261212T090700729827Z.json': 'f9b1704b4e746ce30cc01e7f4d156a4dbcbbe3e45e8390b532d5c8d1bf742f4f',
}
MODES = {'11': 3, '12': 3, '13': 3, '14': 3, '15': 5}
# Correspond to manual_jog, arm_keyboard.MAX_CURRENT and the schema-1 recorder.
STEP = (36, 44, 36, 36, 24)
CURRENT = (170, 220, 160, 130, 105)
COLUMNS = ('ticks', 'goal', 'current', 'voltage', 'enabled', 'errors')
AXES = range(5)


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def unique_fields(pairs):
    obj = dict(pairs)
    require(len(obj) == len(pairs), 'JSON 属性重名')
    return obj


def load(path):
    raw = path.read_bytes()
    data = json.loads(raw.decode('utf-8-sig'), object_pairs_hook=unique_fields)
    require(isinstance(data, dict), '文档根节点应为对象')
    return data, hashlib.sha256(raw).hexdigest()


def number(x):
    return type(x) in (int, float) and math.isfinite(x)


def validate(doc, cfg):
    require(type(doc['schema']) is int and doc['schema'] == 1, '记录版本错误')
    require(doc['mac'] == MAC and doc['serial'] == SERIAL, '车身或转接板身份不符')
    require(doc['config_sha256'] == ORIGINAL, '记录与原始归位配置散列不符')
    require(doc['operating_modes'] == MODES, '五轴工作模式不符')
    sid = doc.get('power_session_id')
    require(sid is None or (isinstance(sid, str) and sid.strip() and len(sid) <= 128),
            '上电会话标识无效')
    require(type(doc['finished_utc']) is str, '结束时间须为 UTC 字符串')
    stamp = datetime.fromisoformat(doc['finished_utc'].replace('Z', '+00:00'))
    require(stamp.utcoffset() == timedelta(0), '结束时间须使用 UTC')
    rows = doc['samples']
    require(isinstance(rows, list) and 1 <= len(rows) <= 16000, '采样数异常')
    last = -1
    for i, r in enumerate(rows):
        t = r['t']
        require(number(t) and 0 <= t and t > last, f'第 {i} 条时间戳无效或倒退')
        last = t
        for key in COLUMNS:
            v = r[key]
            require(type(v) is list and len(v) == 5, f'第 {i} 条 {key} 缺少五轴数据')
            require(all(number(x) if key == 'voltage' else type(x) is int for x in v),
                    f'第 {i} 条 {key} 数值无效')
        for key in ('ticks', 'goal'):
            require(all(0 <= v <= 4095 for v in r[key][:4]) and
                    -1048575 <= r[key][4] <= 1048575, f'第 {i} 条 {key} 越界')
    s = doc['summary']
    require(s['usage'] == 'observation_only' and s['count'] == len(rows) and
            s['origin'] == rows[0]['ticks'] and s['last'] == rows[-1]['ticks'], '摘要与原始采样不符')
    require(isinstance(s['review'], list) and all(type(x) is str for x in s['review']),
            '记录状态无效')
    require(len(s['end_check']) == 5, '末端摘要缺失')
    for j, val in enumerate(s['end_check']):
        axis = str(j+11)
        require(val['id'] == j+11 and val['actual'] == rows[-1]['ticks'][j] and
                val['home'] == cfg['home'][axis] and val['limits'] == cfg['limits'][axis]
                and val['in_range'] is (val['limits'][0] <= val['actual'] <= val['limits'][1])
                and val['reference'] == ('signed_gripper' if j == 4 else 'joint'),
                '末端摘要与配置或实测不符')
    return stamp


def defects(row):
    issues = []
    if row['enabled'] != [1]*5 or any(row['errors']):
        issues.append('servo_state')
    if any(not 11.0 <= x <= 13.5 for x in row['voltage']):
        issues.append('supply')
    if any(abs(x) > lim for x, lim in zip(row['current'], CURRENT)):
        issues.append('overcurrent')
    return issues


def stable(window):
    return (len(window) == 5 and not any(map(defects, window))
            and all(b['t']-a['t'] <= .5 for a, b in zip(window, window[1:]))
            and all(max(col)-min(col) <= 2 for col in zip(*(r['ticks'] for r in window)))
            and all(r['goal'] == window[0]['goal'] for r in window))


def distances(window, cfg, first=False):
    """Absolute deviations only. Signed gripper samples stay in the recorded reference."""
    out = []
    settled = stable(window)
    for j in AXES:
        key = str(j+11)
        obs = median(r['ticks'][j] for r in window) if settled else window[0 if first else -1]['ticks'][j]
        lo, hi = cfg['limits'][key]
        ref = cfg['home'][key]
        raw_diff = abs(obs-ref)
        out.append(dict(axis=j+11, measured_ticks=obs, registered_ticks=ref,
                        raw_difference_ticks=raw_diff, inside_raw_interval=lo <= obs <= hi,
                        stable_window=settled, registered_interval=[lo,hi],
                        distance_to_interval_ticks=max(lo-obs,obs-hi,0) if j < 4 else None,
                        distance_deg=round(raw_diff*360/4096,4) if j < 4 else None,
                        reference='joint' if j < 4 else 'signed_gripper_reference_unverified'))
    return out


def partition(rows):
    """Keep discontinuities explicit. A change of goal never implies a completed step."""
    start = None
    transition = False
    segments, gaps = [], []

    def close(end):
        if start is not None:
            segments.append(analyze_span(rows, start, end, transition))

    for i, r in enumerate(rows):
        bad = defects(r)
        if bad:
            close(i-1)
            start = None
            gaps.append(dict(first_index=i, last_index=i, reasons=bad))
            continue
        if start is None:
            start = i
            transition = False
            continue
        prev = rows[i-1]
        reasons = []
        if r['t'] - prev['t'] > .5:
            reasons.append('sample_gap')
        if any(abs(x-y) > (24 if j == 4 else 44)
               for j,(x,y) in enumerate(zip(r['ticks'],prev['ticks']))):
            reasons.append('sample_jump')
        if sum(abs(x-y)>=4 for x,y in zip(r['ticks'],prev['ticks'])) > 1:
            reasons.append('multiple_axes')
        changed = [j for j in AXES if r['goal'][j] != prev['goal'][j]]
        if len(changed) > 1:
            reasons.append('multiple_goal_changes')
        if changed or reasons:
            close(i-1)
            if reasons:
                gaps.append(dict(first_index=i-1, last_index=i, reasons=reasons))
            start = i
            transition = not reasons
    close(len(rows)-1)
    return segments, gaps


def analyze_span(rows, start, end, transition):
    block = rows[start:end+1]
    before = rows[start-1] if transition else block[0]
    goal = block[0]['goal']
    changed = [j for j in AXES if goal[j] != before['goal'][j]]
    drift = [max(abs(r['ticks'][j]-before['ticks'][j]) for r in block) for j in AXES]
    flags = []
    span = dict(first_index=start, last_index=end, count=len(block),
                duration_s=round(block[-1]['t']-block[0]['t'],4),
                kind='baseline' if start == 0 else 'after_gap',
                issues=flags, max_drift_ticks=drift, stable_tail=stable(block[-5:]),
                end_error_ticks=[abs(x-y) for x,y in zip(block[-1]['ticks'],goal)])
    if not changed:
        if not span['stable_tail']:
            flags.append('unstable_baseline')
        if max(span['end_error_ticks']) > 24:
            flags.append('baseline_tracking')
        if max(drift) >= 4:
            flags.append('movement_without_observed_command')
        return span

    j, = changed
    if any(drift[k] >= 4 for k in AXES if k != j):
        flags.append('other_axis_drift')
    if any(span['end_error_ticks'][k] > 24 for k in AXES if k != j):
        flags.append('other_axis_tracking')
    first, final = before['ticks'][j], block[-1]['ticks'][j]
    delta = goal[j]-first
    span.update(axis=j+11, before_ticks=first, recorded_goal_ticks=goal[j],
                final_ticks=final, final_error_ticks=abs(final-goal[j]),
                peak_abs_current_ticks=max(abs(r['current'][j]) for r in block))
    if abs(delta) <= 3:
        # Only a register transition near the observed position is knowable.
        span['kind'] = 'hold_observed'
        if not span['stable_tail']:
            flags.append('unsettled_hold')
        if drift[j] > 12 or abs(final-goal[j]) > 12:
            flags.append('hold_drift')
        return span

    span['kind'] = 'step_observed'
    if abs(delta) > STEP[j]:
        flags.append('goal_jump')
    sign = 1 if delta > 0 else -1
    progress = [(r['ticks'][j]-first)*sign for r in block]
    if min(progress) < -12 or max(progress) > abs(delta)+12:
        flags.append('direction_or_overshoot')
    # Lower bound on elapsed time uses the first row actually reading this goal.
    seen = any(r['t']-block[0]['t'] >= .30 and p >= max(3,round(abs(delta)*.60))
               and abs(goal[j]-r['ticks'][j]) <= 14 for r,p in zip(block,progress))
    span['progress_criterion_seen'] = seen
    if not seen:
        flags.append('step_following_unconfirmed')
    elif abs(final-goal[j]) > 14:
        flags.append('tracking_lost')
    return span


def audit_one(path, digest, doc, cfg):
    stamp = validate(doc, cfg)
    rows = doc['samples']
    segments, gaps = partition(rows)
    start_ok, end_ok = stable(rows[:5]), stable(rows[-5:])
    issues = set(doc['summary']['review']) - {'outside_recorded_home', 'stationary', 'snapshot'}
    if not start_ok:
        issues.add('unstable_origin')
    if not end_ok:
        issues.add('unstable_endpoint')
    for gap in gaps:
        issues.update(gap['reasons'])
    for segment in segments:
        issues.update(segment['issues'])
    steps = [s for s in segments if s['kind'] == 'step_observed']
    start = distances(rows[:5], cfg, first=True)
    end = distances(rows[-5:], cfg)
    # A new segment is any change of goal. Missing feedback, unsafe values
    # and unresolved following are explicit boundaries, never interpolated.
    portions, unresolved = [], []
    for index, segment in enumerate(segments):
        a, b = segment['first_index'], segment['last_index']
        if segment['issues']:
            unresolved.append(dict(first_index=a, last_index=b, reasons=segment['issues']))
            continue
        if portions and portions[-1]['last_index'] == a-1 and segment['kind'] != 'after_gap':
            portions[-1].update(last_index=b, last_segment=index)
        else:
            portions.append(dict(first_index=a, last_index=b, first_segment=index, last_segment=index))
    return stamp, dict(
        filename=path.name, sha256=digest, finished_utc=stamp.isoformat(),
        hash_status='archive_match' if ARCHIVED.get(path.name) == digest else 'computed_only',
        power_session_id=doc.get('power_session_id'), sample_count=len(rows),
        duration_s=round(rows[-1]['t']-rows[0]['t'],4),
        min_voltage=min(min(r['voltage']) for r in rows),
        peak_abs_current_ticks=[max(abs(r['current'][j]) for r in rows) for j in AXES],
        source_review=doc['summary']['review'], issues=sorted(issues),
        origin_stable=start_ok, end_stable=end_ok, distance_start=start, distance_end=end,
        step_count=len(steps), steps_followed=sum(not s['issues'] for s in steps),
        segments=segments, gaps=gaps, observed_ranges=portions, unresolved_ranges=unresolved)


def boundary(prev, curr):
    left_stamp, a = prev
    right_stamp, b = curr
    one, two = a['power_session_id'], b['power_session_id']
    relation = 'unknown'
    if one and two:
        relation = 'same_declared_session' if one == two else 'different_declared_session'
    estimate = (right_stamp-left_stamp).total_seconds() - b['duration_s']
    return dict(left_sha256=a['sha256'], right_sha256=b['sha256'],
                power_relation=relation, estimated_gap_s=round(estimate,4),
                continuity_proven=False,
                reason='possible_time_overlap' if estimate <= 0 else 'between_recordings')


def review(config_path, trace_paths):
    cfg, sha = load(Path(config_path))
    require(sha == ORIGINAL and cfg['version'] == 1 and cfg['mac'] == MAC and
            cfg['serial'] == SERIAL, '需要 109 车原始归位配置及其原始字节')
    seen, records = set(), []
    duplicates = 0
    for path in map(Path,trace_paths):
        doc, digest = load(path)
        require(path.name not in ARCHIVED or ARCHIVED[path.name] == digest,
                f'{path.name} 与已归档的原始记录散列不符')
        if digest in seen:
            duplicates += 1
            continue
        seen.add(digest)
        records.append(audit_one(path,digest,doc,cfg))
    require(records, '需要至少一个采样文件')
    records.sort(key=lambda r:r[0])
    require(all(a[0] != b[0] for a,b in zip(records, records[1:])), '同一结束时刻有冲突的记录')
    traces = [r for _,r in records]
    boundaries = [boundary(a,b) for a,b in zip(records, records[1:])]
    latest = traces[-1]
    joint = latest['distance_end']
    angles = '、'.join(f"{r['distance_deg']:.2f}°" for r in joint[:4])
    grip = joint[4]
    desc = '末端五帧中位数' if latest['end_stable'] else '末帧原始值（稳定性待复核）'
    summary = (f"共 {len(traces)} 份独立记录，跨文件间隙 {len(boundaries)} 处。"
               f"最新 {latest['sample_count']} 帧，{latest['step_count']} 段点动，"
               f"{latest['steps_followed']} 段符合跟随与单轴判据，采样断点 {len(latest['gaps'])} 处。"
               f"按{desc}，11～14 号距登记位置分别为 {angles}。"
               f"15 号原始读数 {grip['measured_ticks']}，登记值 {grip['registered_ticks']}，"
               "上电参考待核对。仅供离线复核。")
    return dict(kind=KIND, usage='observation_only', motion_authorized=False,
                config_sha256=sha, mac=MAC, serial=SERIAL,
                trace_count=len(traces), duplicate_count=duplicates,
                file_boundaries=boundaries, traces=traces, latest_distance=joint,
                summary_zh=summary)


def write_report(output, report, inputs):
    output = Path(output)
    name = output.name.lower()
    require(output.suffix.lower() == '.json' and not output.is_symlink() and
            not name.startswith(('arm_', 'mission_', 'profile', 'calibration')) and
            output.resolve() not in {Path(p).resolve() for p in inputs}, '请另选独立的复核 JSON 文件')
    if output.exists():
        old, _ = load(output)
        require(old.get('kind') == KIND and old.get('usage') == 'observation_only',
                '已有文件属于其他用途，已保留')
    text = json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False)+'\n'
    tmp = tempfile.NamedTemporaryFile(mode='w', encoding='utf8', dir=output.parent, delete=False)
    try:
        with tmp:
            tmp.write(text)
        os.replace(tmp.name, output)
    finally:
        Path(tmp.name).unlink(missing_ok=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description='离线复核 109 车分段归位实测证据')
    parser.add_argument('--config', required=True, type=Path)
    parser.add_argument('--trace', nargs='+', action='append', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args(argv)
    paths = [p for group in args.trace for p in group]
    try:
        report = review(args.config, paths)
        write_report(args.output, report, paths+[args.config])
    except (KeyError, TypeError, ValueError, OverflowError, OSError, IndexError) as exc:
        print('复核失败，检查原始采样和配置文件。', exc, file=sys.stderr)
        return 2
    print(report['summary_zh'])
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
