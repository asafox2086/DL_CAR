"""用三段现场采样和连续反馈离线复现两段肘关节视频。"""
import argparse
import bisect
import csv
import datetime
import functools
import json
import math
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory
import imageio_ffmpeg
from PIL import Image, ImageDraw, ImageFont
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
src = HERE / 'elbow-rgb'
exe = imageio_ffmpeg.get_ffmpeg_exe()
tz = datetime.timezone(datetime.timedelta(hours=8))

def clock(t):
    return datetime.datetime.fromtimestamp(t, tz).strftime('%H:%M:%S.%f')[:-3]

def continuous(out, meta, ms, bold):
    trace = HERE.parent / 'turtlebot/arm_observations/arm_trace_20261212T090700729827Z.json'
    a = json.loads(trace.read_text(encoding='utf-8-sig'))['samples']
    t = [v['t'] for v in a]
    pos = [v['ticks'][2] for v in a]
    y = [(pos[0] - v) * 360 / 4096 for v in pos]
    if len(t) != 253 or sorted(set(t)) != t or round(max(y), 2) != 16.26 or (round(y[-1], 2) != 15.91):
        raise ValueError('连续反馈与记录不一致')
    k = y.index(max(y))
    blue = red = ink = teal = '#212121'
    pale = '#dddddd'
    grey = '#666666'
    pre, post = (clock(meta['before']), clock(meta['after']))
    fps = 20
    W = 1600
    H = 960
    cmd = [exe, '-hide_banner', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pixel_format', 'rgb24', '-video_size', '1600x960', '-framerate', str(fps), '-i', '-', '-i', str(src / 'before.jpg'), '-i', str(src / 'after.jpg'), '-filter_complex', '[1:v]scale=520:390:flags=lanczos[a];[2:v]scale=520:390:flags=lanczos[b];[0:v][a]overlay=50:150[r];[r][b]overlay=594:150,format=yuv420p[v]', '-map', '[v]', '-an', '-c:v', 'libx264', '-preset', 'veryfast', '-threads', '4', '-crf', '16', '-movflags', '+faststart', str(out.with_suffix('.mp4'))]
    img = Image.new('RGB', (W, H), 'white')
    d = ImageDraw.Draw(img)

    @functools.lru_cache(32)
    def pf(size, b):
        return ImageFont.truetype(bold if b else ms, size)

    def txt(x, y, s, n, col=ink, b=False, anchor='lm'):
        d.text((x, y), s, font=pf(n, b), fill=col, anchor=anchor)
    txt(50, 51, '13 号肘关节连续键控', 39, ink, True)
    txt(1550, 54, '第 3 组     2026 年 12 月 12 日     253 帧实测反馈', 23, grey, False, 'rm')
    d.line((50, 94, 1550, 94), pale, 2)
    txt(50, 122, '键控前    ' + pre, 22, grey)
    txt(594, 122, '键控后    ' + post, 22, grey)
    txt(1114, 122, '实车静帧对照', 21, teal, True, 'rm')
    d.rectangle([1140, 150, 1550, 540], fill='#f8f8f8')
    txt(1172, 195, '13 号编码器反馈', 25, ink, True)
    txt(1172, 368, '最大偏转', 24, grey)
    txt(1515, 368, '16.26°', 31, red, True, 'rm')
    txt(1172, 423, '稳定偏转', 24, grey)
    txt(1515, 423, '15.91°', 31, teal, True, 'rm')
    txt(1172, 494, '保持目标 2096     实测 2100', 22, ink)
    txt(50, 592, '相对起点的偏转角（°）', 26, ink, True)
    txt(1550, 592, '实测反馈回放     1 倍速', 22, grey, False, 'rm')
    X = lambda v: round(98 + 1440 * v / 23)
    Y = lambda v: round(856 - v * 11.8)
    for v in range(0, 20, 5):
        d.line((98, Y(v), 1538, Y(v)), pale, 2)
        txt(78, Y(v), str(v), 21, grey, False, 'rm')
    for v in range(0, 23, 2):
        txt(X(v), 882, str(v), 21, grey, False, 'mm')
    txt(1538, 924, '记录时间（秒）', 20, grey, False, 'rm')
    txt(50, 924, '起点 2281 刻度     每圈 4096 刻度     五轴电压 12.0～12.4 V', 21, grey)
    pts = [(X(u), Y(v)) for u, v in zip(t, y)]
    d.line(pts, '#cdcdcd', 2)
    master = img
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as p:
        for frame in range(math.ceil(t[-1] * fps) + 1):
            sec = min(t[-1], frame / fps)
            i = max(0, bisect.bisect_right(t, sec) - 1)
            img = master.copy()
            d = ImageDraw.Draw(img)
            txt(1172, 263, f'{y[i]:.2f}°', 56, teal, True)
            txt(1172, 322, f'{pos[i]} 刻度     {t[i]:.2f} 秒', 22, grey)
            x1, y1 = pts[i]
            if i > 0:
                d.line(pts[:i + 1], blue, 2)
            if i >= k:
                px, py = pts[k]
                d.ellipse((px - 7, py - 7, px + 7, py + 7), red)
                txt(px, 638, '16.26°', 24, red, True, 'mm')
            d.line((x1, y1, x1, 856), teal, 1)
            d.ellipse((x1 - 8, y1 - 8, x1 + 8, y1 + 8), teal)
            p.stdin.write(img.tobytes())
        p.stdin.close()
        if p.wait() != 0:
            raise RuntimeError('连续视频生成失败')

def segments(out, tmp, meta, ms, bold_font):
    clips = []
    with (ROOT / 'data/robot/E03-elbow-samples.csv').open(encoding='utf-8-sig', newline='') as f:
        rows = list(csv.DictReader(f))
    for idx, clip in enumerate(meta['clips'], 1):
        group = [r for r in rows if int(r['片段']) == idx]
        samples = [(float(r['段内采样时刻 s']), int(r['13号实测刻度']), int(r['原始电流刻度']), float(r['五轴最低电压 V'])) for r in group]
        if (samples[0][1], samples[-1][1]) != [(2297, 2288), (2288, 2283), (2283, 2280)][idx - 1]:
            raise ValueError('片段首尾读数不符')
        t = dict(samples=samples, time_origin=clip['time_origin'], requested=int(group[0]['本段点动目标']))
        clips.append((idx, t, clip['frames']))
    W, H = (1600, 900)
    ink = '#181818'
    muted = '#5a5a5a'
    teal = '#262626'
    orange = '#808080'
    grid = '#dedede'
    bg = '#ffffff'

    @functools.lru_cache(None)
    def font(size, bold):
        return ImageFont.truetype(bold_font if bold else ms, size)

    def txt(p, x, y, s, size=24, col=ink, b=False, an='lm'):
        p.text((x, y), str(s), font=font(size, b), anchor=an, fill=col)

    def graph(p, i, x0, y0, x1, y1, rel=None, labels=True):
        t = clips[i][1]
        s = t['samples']
        z0 = s[0][0]
        span = s[-1][0] - z0
        xx = lambda t: x0 + (x1 - x0) * (t - z0) / span
        yy = lambda v: y1 - (y1 - y0) * (v - 2274) / 26
        for y in [2300, 2290, 2280]:
            p.line((x0, yy(y), x1, yy(y)), fill=grid, width=2)
            if labels:
                txt(p, x0 - 11, yy(y), y, 19, muted, False, 'rm')
        for x in range(x0, x1, 15):
            p.line((x, yy(t['requested']), min(x + 8, x1), yy(t['requested'])), fill=orange, width=2)
        vals = [(xx(r[0]), yy(r[1])) for r in s if rel is None or r[0] <= rel + 1e-05]
        if vals:
            if len(vals) > 1:
                p.line(vals, fill=teal, width=2, joint='curve')
            for x, y in vals:
                p.ellipse((x - 1, y - 1, x + 1, y + 1), fill=teal)
            x, y = vals[-1]
            p.ellipse((x - 7, y - 7, x + 7, y + 7), fill=teal, outline='#ffffff', width=2)
        txt(p, x0, y1 + 18, '0 s', 18, muted)
        txt(p, x1, y1 + 18, '%.2f s' % span, 18, muted, False, 'rm')

    def sheet():
        img = Image.new('RGB', (W, H), bg)
        p = ImageDraw.Draw(img)
        txt(p, 55, 54, '第 3 组     /     E03     /     2026.12.12', 22, teal, True)
        txt(p, 55, 123, '三段点动后，肘关节位置从 2297 变为 2280', 45, ink, True)
        txt(p, 55, 185, '13 号舵机的净变化为 17 刻度（约 1.49°）。其余四轴在各段内的最大偏移为 1 刻度。', 27, muted)
        for i, (name, t, frames) in enumerate(clips):
            x = 52 + i * 505
            p.rounded_rectangle((x, 240, x + 483, 655), 18, fill='white')
            txt(p, x + 26, 285, '第 ' + str(i + 1) + ' 段', 26, ink, True)
            txt(p, x + 449, 285, clock(t['time_origin'] + t['samples'][0][0])[:5], 24, muted, False, 'rm')
            graph(p, i, x + 86, 335, x + 450, 495)
            s = t['samples']
            txt(p, x + 24, 560, '点动目标  ' + str(t['requested']) + '      段末  ' + str(s[-1][1]), 24, ink, True)
            txt(p, x + 24, 608, '电流绝对值峰值  ' + str(max((abs(r[2]) for r in s))) + ' 刻度', 22, muted)
        txt(p, 55, 702, '实线为编码器实测值，虚线为该段点动目标。横轴从每段首次采样开始计时。', 23, muted)
        txt(p, 55, 772, '第三段点动目标 2276，实测 2278。转入保持后目标为 2279，实测 2280。', 29, ink, True)
        txt(p, 55, 835, '原复查把两个阶段的读数相减，得到 4 刻度并触发暂停。分段核对后，误差分别为 2 和 1 刻度。', 25, teal)
        return img
    summary = sheet()
    fps = 12
    raw = tmp / 'real.mjpeg'
    layout = tmp / 'layout.mkv'
    count = 0
    anim = subprocess.Popen([exe, '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pixel_format', 'rgb24', '-video_size', '1600x900', '-framerate', str(fps), '-i', 'pipe:0', '-c:v', 'libx264rgb', '-preset', 'ultrafast', '-crf', '0', str(layout)], stdin=subprocess.PIPE)
    with raw.open('wb') as f:
        for i, (name, t, frames) in enumerate(clips):
            s = t['samples']
            t0 = s[0][0]
            t1 = s[-1][0]
            nf = round((t1 - t0) * fps) + 1
            for j in range(nf):
                rel = min(t1, t0 + j / fps)
                frame = min(frames, key=lambda r: abs(r[0] - t['time_origin'] - rel))
                seq = min(range(len(s)), key=lambda k: abs(s[k][0] - rel))
                a = s[seq]
                if abs(frame[0] - t['time_origin'] - rel) >= 0.16:
                    raise ValueError('相机时间与采样时间偏差过大')
                f.write((src / f'{name}_{frame[1]:04d}.jpg').read_bytes())
                img = Image.new('RGB', (W, H), bg)
                p = ImageDraw.Draw(img)
                txt(p, 48, 53, '肘关节分段点动', 40, ink, True)
                txt(p, 428, 55, '13 号舵机     /     空爪     /     底盘静止', 24, muted)
                txt(p, 1536, 53, '第 3 组      E03        %02d   /   03' % (i + 1), 26, teal, True, 'rm')
                txt(p, 48, 111, '车载相机   ·   原速', 21, muted)
                txt(p, 688, 111, clock(frame[0]) + '  北京时间', 20, muted, False, 'rm')
                txt(p, 720, 111, '夹爪边缘   ·   固定区域放大 8 倍', 21, muted)
                txt(p, 1536, 111, '灰色虚线为固定参照', 20, muted, False, 'rm')
                txt(p, 49, 665, '13 号实测刻度', 22, muted)
                txt(p, 49, 726, a[1], 52, teal, True)
                txt(p, 315, 665, '本段点动目标', 22, muted)
                txt(p, 315, 726, t['requested'], 45, orange, True)
                txt(p, 49, 793, '电流原始值   %d     /     最低电压   %.1f V' % (a[2], a[3]), 23, ink)
                txt(p, 49, 856, '以图像时间匹配最近采样，片段间等待已剪去。', 20, muted)
                txt(p, 735, 661, '位置随时间变化   /   刻度', 21, muted)
                txt(p, 1536, 661, '实线为实测值，虚线为点动目标', 20, muted, False, 'rm')
                graph(p, i, 798, 704, 1534, 840, a[0])
                anim.stdin.write(img.tobytes())
                count += 1
        for n in range(fps * 6):
            anim.stdin.write(summary.tobytes())
            count += 1
    anim.stdin.close()
    if anim.wait() != 0:
        raise RuntimeError('分段视频生成失败')
    print('video frames, total', count, 'segments', count - 6 * fps)
    lim = count - 6 * fps - 1
    filtergraph = "[1:v]split=2[full][area];[area]crop=102:60:92:250,scale=816:480:flags=bicubic[mag];[0:v][full]overlay=48:142:eof_action=pass:repeatlast=0[panel];[panel][mag]overlay=720:142:eof_action=pass:repeatlast=0[b];[b]drawbox=x=138:y=388:w=108:h=66:color=white:t=1:enable='lte(n,%d)'[c];" % lim
    for sy in range(144, 612, 24):
        filtergraph += "[c]drawbox=x=1320:y=%d:w=2:h=12:color=0xaaaaaa:t=fill:enable='lte(n,%d)'[c];" % (sy, lim)
    filtergraph += '[c]format=yuv420p[out]'
    subprocess.run([exe, '-loglevel', 'error', '-y', '-i', str(layout), '-framerate', str(fps), '-f', 'mjpeg', '-i', str(raw), '-filter_complex', filtergraph, '-map', '[out]', '-an', '-c:v', 'libx264', '-preset', 'fast', '-crf', '16', '-movflags', '+faststart', str(out)], check=True)

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--font', default='C:/Windows/Fonts/msyh.ttc')
    parser.add_argument('--bold', default='C:/Windows/Fonts/msyhbd.ttc')
    args = parser.parse_args()
    meta = json.loads((HERE / 'elbow-frames.json').read_text(encoding='utf8'))
    args.output.mkdir(parents=True, exist_ok=True)
    names = ['elbow.mp4', 'elbow-trace.mp4']
    if any(((args.output / n).exists() for n in names)):
        parser.error('同名文件已经存在，请改用新目录')
    ImageFont.truetype(args.font, 22)
    ImageFont.truetype(args.bold, 22)
    with TemporaryDirectory(dir=args.output) as work:
        tmp = Path(work)
        segments(tmp / names[0], tmp, meta, args.font, args.bold)
        continuous(tmp / names[1], meta, args.font, args.bold)
        for name in names:
            (tmp / name).rename(args.output / name)
            print(args.output / name)
if __name__ == '__main__':
    main()
