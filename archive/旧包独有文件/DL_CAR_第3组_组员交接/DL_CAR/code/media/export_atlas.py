"""按已保存的 Atlas 原图和识别结果重建两段标注视频，全程离线。"""
import argparse
import csv
import json
import os
import subprocess
from datetime import datetime, timedelta, timezone
from pathlib import Path
from tempfile import TemporaryDirectory

import imageio_ffmpeg
from PIL import Image, ImageDraw, ImageFont

DATA = Path(__file__).resolve().parents[2] / "data"
UTC8 = timezone(timedelta(hours=8))
FPS = 10


def source_rows():
    trial = DATA / "trial"
    events = (trial / "detections.jsonl").read_text(encoding="utf-8").splitlines()
    with (trial / "frames.csv").open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    if len(events) != 376 or len(rows) != len(events):
        raise ValueError("请检查 376 条抓放记录和 CSV 行数")
    trial_frames = []
    for n, (line, row) in enumerate(zip(events, rows), 1):
        event = json.loads(line)
        name = f"rgb/{n:06d}.jpg"
        stamp = event["source_ns"]
        if (event["seq"], event["image"]) != (n, name) or (
            int(row["seq"]), row["image"], int(row["source_ns"])
        ) != (n, name, stamp):
            raise ValueError(f"第 {n} 帧编号、路径或时间戳不一致")
        data = event["atlas"]
        trial_frames.append((stamp, trial / name, data["detections"], data,
                             row["time_utc8"][:23].replace("T", " ")))
    rec = DATA / "recognition"
    live = json.loads((rec / "live-45.json").read_text(encoding="utf-8"))
    if len(live) != 45:
        raise ValueError("请检查 45 帧桌面识别记录")
    live_frames = []
    for n, data in enumerate(live, 1):
        stamp = data["ns"]
        local = datetime.fromtimestamp(stamp / 1e9, UTC8)
        live_frames.append((stamp, rec / "live-rgb" / f"src{n:03d}.jpg", data["bottles"],
                            data, local.strftime("%Y-%m-%d %H:%M:%S.%f")[:23]))
    return {"atlas-trial.mp4": (trial_frames, 960), "bottle-live.mp4": (live_frames, 116)}


def font(size, mono=False):
    windows = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts"
    for name in (windows / ("consola.ttf" if mono else "arial.ttf"),
                 "DejaVuSansMono.ttf" if mono else "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(str(name), size)
        except OSError:
            continue
    return ImageFont.load_default(size=size)


def annotate(item, number, total, fonts):
    _, path, boxes, data, clock = item
    body, label, digits = fonts
    frame = Image.new("RGB", (640, 536), "white")
    with Image.open(path) as raw:
        if raw.size != (640, 480):
            raise ValueError(f"源图尺寸不符 {path.name}")
        frame.paste(raw)
    d = ImageDraw.Draw(frame)
    for obj in boxes:
        x, y, u, v = obj["bbox"]
        d.rectangle((x-1, y-1, u+1, v+1), outline="#353535")
        d.rectangle((x, y, u, v), outline="white")
        text = f"{obj['label']}   {obj['confidence']:.4f}"
        width = d.textlength(text, font=label)
        tx, ty = min(x, 627-width), max(0, y-21)
        d.rectangle((tx, ty, tx+width+12, ty+18), fill="white")
        d.text((tx+6, ty+9), text, font=label, fill="#151515", anchor="lm")
    title = f"Atlas    /    {data['model']}    /    {data['backend']}"
    d.text((12, 495), title, font=body, fill="#202020", anchor="lm")
    d.text((627, 495), clock, font=digits, fill="#333333", anchor="rm")
    timing = (f"{number:03} / {total}      Inference   {data['latency_ms']:.2f} ms"
              f"      Round trip   {data['round_trip_ms']:.1f} ms")
    d.text((12, 518), timing, font=digits, fill="#454545", anchor="lm")
    return frame.tobytes()


def export(path, records, expected):
    # 以源图时间戳控制显示帧数，末张原图保留 0.3 秒。
    start = records[0][0]
    count = 0
    repeats = []
    for i, (stamp, source, *_) in enumerate(records):
        if not source.is_file():
            raise FileNotFoundError(source)
        end = records[i+1][0] if i+1 < len(records) else stamp+300_000_000
        if end <= stamp:
            raise ValueError("源时间戳应严格递增")
        copies = max(1, round((end-start) / 1e8)-count)
        repeats.append(copies)
        count += copies
    if count != expected:
        raise ValueError(f"{path.name} 回放帧数应为 {expected}，实际为 {count}")
    fonts = font(14), font(13), font(13, mono=True)
    command = [imageio_ffmpeg.get_ffmpeg_exe(), "-loglevel", "error", "-n",
               "-f", "rawvideo", "-pixel_format", "rgb24", "-video_size", "640x536",
               "-framerate", str(FPS), "-i", "-", "-an", "-c:v", "libx264",
               "-preset", "veryfast", "-threads", "4", "-pix_fmt", "yuv420p",
               "-crf", "16", "-movflags", "+faststart", str(path)]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as proc:
        for n, (record, copies) in enumerate(zip(records, repeats), 1):
            proc.stdin.write(annotate(record, n, len(records), fonts) * copies)
        proc.stdin.close()
        if proc.wait() != 0:
            raise RuntimeError(f"FFmpeg 导出失败 {path.name}")
    print(f"{path.name}  {len(records)} 张原图  {count} 帧  {count/FPS:.1f} 秒")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="输出目录（请选用空目录）")
    directory = parser.parse_args().output
    directory.mkdir(parents=True, exist_ok=True)
    jobs = source_rows()
    if any((directory / file).exists() for file in jobs):
        parser.error("存在同名文件，请选择新目录")
    with TemporaryDirectory(dir=directory) as scratch:
        for name, (rows, expected) in jobs.items():
            export(Path(scratch) / name, rows, expected)
        for name in jobs:
            (Path(scratch) / name).rename(directory / name)


if __name__ == "__main__":
    main()
