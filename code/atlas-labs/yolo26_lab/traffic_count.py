"""用 YOLO26n 跟踪视频中的汽车，记录向下穿过水平计数线的轨迹。"""

import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import torch

from train_compare import load_ultralytics


def write_counting_video(model, video, output, gate):
    capture = cv2.VideoCapture(str(video))
    try:
        if not capture.isOpened():
            raise ValueError(f'无法打开视频 {video}')
        width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
        height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
        fps = capture.get(cv2.CAP_PROP_FPS)
    finally:
        capture.release()
    if width < 1 or height < 1 or not fps > 0:
        raise ValueError(f'无法读取视频尺寸或帧率 {video}')

    x1, x2, y = gate
    left, right, line_y = round(x1 * (width - 1)), round(x2 * (width - 1)), round(y * (height - 1))
    previous = {}
    counted = set()
    events = []
    frames = 0
    writer = cv2.VideoWriter(str(output / 'counted.mp4'), cv2.VideoWriter_fourcc(*'mp4v'),
                             fps, (width, height))
    try:
        if not writer.isOpened():
            raise ValueError('无法创建标注视频 counted.mp4')
        results = model.track(source=str(video), stream=True, tracker='bytetrack.yaml',
                              classes=[2], conf=0.25, imgsz=640, device='cpu', verbose=False)
        for frame_index, result in enumerate(results):
            frame = result.plot()
            current = {}
            if result.boxes is not None and result.boxes.id is not None:
                ids = result.boxes.id.int().cpu().tolist()
                for track_id, (cx, cy, _, _) in zip(ids, result.boxes.xywh.cpu().tolist(), strict=True):
                    current[track_id] = (cx, cy)
                    earlier = previous.get(track_id)
                    if track_id in counted or earlier is None or not earlier[1] < line_y <= cy:
                        continue
                    old_x, old_y = earlier
                    crossing_x = old_x + (cx - old_x) * (line_y - old_y) / (cy - old_y)
                    if left <= crossing_x <= right:
                        counted.add(track_id)
                        events.append({'track_id': track_id, 'frame_index': frame_index,
                                       'time_s': round(frame_index / fps, 2)})
            previous = current
            cv2.line(frame, (left, line_y), (right, line_y), (0, 255, 255), 3)
            cv2.rectangle(frame, (8, 8), (260, 45), (20, 20, 20), -1)
            cv2.putText(frame, f'Cars crossing down: {len(events)}', (16, 33),
                        cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 2)
            writer.write(frame)
            frames += 1
    finally:
        writer.release()
    if frames == 0:
        raise ValueError('视频中没有读到帧')

    summary = {'video': video.name, 'model': 'yolo26n.pt', 'tracker': 'bytetrack.yaml',
               'frames': frames, 'fps': fps, 'gate': {'x1': x1, 'x2': x2, 'y': y},
               'count': len(events), 'events': events}
    (output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gate', type=float, nargs=3, metavar=('X1', 'X2', 'Y'),
                        default=(.03, .52, .66), help='水平线起点、终点和高度，坐标范围为 0 至 1')
    parser.add_argument('--out', type=Path, default=Path('runs/traffic/default'), help='输出目录')
    args = parser.parse_args()
    x1, x2, y = args.gate
    if not (0 <= x1 < x2 <= 1 and 0 < y < 1):
        parser.error('--gate 要求 0 <= X1 < X2 <= 1 且 0 < Y < 1')

    try:
        import lap  # Ensure the tracker will not attempt to install a missing dependency.
    except ImportError:
        parser.error('请在当前环境执行 uv pip install "lap==0.5.14"')

    try:
        weights = Path('yolo26n.pt').resolve(strict=True)
        video = Path(__file__).resolve().with_name('video_samples') / 'traffic.mp4'
        output = args.out.resolve()
        if output.exists():
            parser.error(f'已有结果目录 {output}，请用 --out 指定新目录')
        load_ultralytics()
        from ultralytics import YOLO

        torch.set_num_threads(min(torch.get_num_threads(), 4))
        output.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=output.parent) as temporary:
            staged = Path(temporary) / output.name
            staged.mkdir()
            summary = write_counting_video(YOLO(weights), video, staged, args.gate)
            staged.rename(output)
    except (OSError, ValueError, RuntimeError) as error:
        parser.exit(1, f'{error}\n')
    print(f'处理 {summary["frames"]} 帧，记录 {summary["count"]} 次越线，结果在 {output}')


if __name__ == '__main__':
    main()
