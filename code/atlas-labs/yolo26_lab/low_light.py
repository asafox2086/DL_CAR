"""固定 ONNX 与验证图，比较原图、模拟低照度和学生修复后的检测结果。"""

import argparse
from collections import Counter
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np
import torch

from low_light_task import repair_low_light
from predict_compare import CONFIDENCE, training_checkpoint, validation_images
from train_compare import load_ultralytics


MATCH_IOU = .50


def read_targets(path, width, height):
    targets = []
    for row in path.read_text(encoding='utf-8').splitlines():
        category, cx, cy, w, h = map(float, row.split())
        targets.append([(cx - w / 2) * width, (cy - h / 2) * height,
                        (cx + w / 2) * width, (cy + h / 2) * height, category])
    return torch.tensor(targets, dtype=torch.float32).reshape(-1, 5)


def counts(predictions, targets, box_iou):
    matched = set()
    if len(predictions) and len(targets):
        # Match each prediction to at most one same-class label, in confidence order.
        scores = box_iou(predictions[:, :4], targets[:, :4])
        scores *= predictions[:, 5, None] == targets[None, :, 4]
        for index in predictions[:, 4].argsort(descending=True, stable=True):
            candidates = scores[index]
            target = int(candidates.argmax())
            if candidates[target] >= MATCH_IOU:
                matched.add(target)
                scores[:, target] = 0
    tp = len(matched)
    return dict(tp=tp, fp=len(predictions) - tp, fn=len(targets) - tp)


def image_panel(result, targets, name):
    canvas = result.plot()
    for x1, y1, x2, y2, _ in targets.int().tolist():
        cv2.rectangle(canvas, (x1, y1), (x2, y2), (0, 255, 0), 1)
    canvas = cv2.copyMakeBorder(canvas, 27, 0, 0, 0, cv2.BORDER_CONSTANT, value=(30, 30, 30))
    cv2.putText(canvas, name, (8, 19), cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 255), 1, cv2.LINE_AA)
    return canvas


def compare(model, images, labels, output, repair, box_iou, confidence, gamma):
    names = ('original', 'dark', 'repaired') if repair else ('original', 'dark')
    rng = np.random.default_rng(42)
    totals = {name: Counter(tp=0, fp=0, fn=0) for name in names}
    examples = []
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as temporary:
        folder = Path(temporary) / output.name
        gallery = folder / 'images'
        gallery.mkdir(parents=True)
        for path in images:
            image = cv2.imread(str(path))
            if image is None:
                raise ValueError(f'无法读取 {path.name}')
            height, width = image.shape[:2]
            targets = read_targets(labels / path.with_suffix('.txt').name, width, height)
            dark = np.clip(image.astype(np.float32) * .22 + rng.normal(0, 3, image.shape), 0, 255).astype(np.uint8)
            inputs = [image, dark]
            if repair:
                enhanced = repair_low_light(dark.copy(), gamma=gamma)
                if not isinstance(enhanced, np.ndarray) or enhanced.shape != dark.shape or enhanced.dtype != np.uint8:
                    raise ValueError('修复图应与暗图尺寸一致，类型为 uint8')
                inputs.append(enhanced)
            observations = dict(file=path.name)
            panels = []
            for name, sample in zip(names, inputs, strict=True):
                result, = model.predict(source=sample, imgsz=640, conf=confidence,
                                        rect=False, device='cpu', verbose=False)
                detected = counts(result.boxes.data.cpu(), targets, box_iou)
                observations[name] = detected
                totals[name].update(detected)
                panels.append(image_panel(result, targets, name))
            if not cv2.imwrite(str(gallery / path.name), np.concatenate(panels, axis=1)):
                raise OSError(f'无法保存 {path.name} 的并排图')
            examples.append(observations)
        for values in totals.values():
            tp, fp, fn = (values[k] for k in ('tp', 'fp', 'fn'))
            values['precision'] = tp / max(1, tp + fp)
            values['recall'] = tp / max(1, tp + fn)
        report = dict(confidence=confidence, match_iou=MATCH_IOU, totals=totals, images=examples)
        (folder / 'summary.json').write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
        folder.rename(output)
    print(json.dumps(totals))
    print(f'低照度对照完成，共 {len(images)} 张，结果在 {output}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repair', action='store_true', help='加入学生编写的修复')
    parser.add_argument('--gamma', type=float, default=0.45, help='提亮 Gamma，0 到 1 之间')
    parser.add_argument('--conf', type=float, default=CONFIDENCE, help='最低检测置信度，默认 0.25')
    parser.add_argument('--out', type=Path, help='重跑时使用的结果目录')
    args = parser.parse_args()
    if not 0 < args.conf <= 1 or not 0 < args.gamma <= 1:
        parser.error('--conf 和 --gamma 必须大于 0 且不超过 1')
    phase = 'after' if args.repair else 'before'
    output = (args.out or Path('runs/low-light') / phase).resolve()
    if output.exists():
        parser.error(f'已有结果目录 {output}，请用 --out 指定新目录')
    load_ultralytics()
    from ultralytics import YOLO
    from ultralytics.utils.metrics import box_iou

    torch.set_num_threads(min(torch.get_num_threads(), 4))
    try:
        data = Path('../../data/yolo26-coco/data.yaml').resolve(strict=True)
        checkpoint = training_checkpoint(Path('runs/yolo26-compare/relu').resolve(), 'relu', data)
        model_file = checkpoint.with_suffix('.onnx')
        if not model_file.is_file():
            raise ValueError('请先按指导书步骤五导出 ReLU ONNX')
        images = validation_images(data)
        labels = images[0].parents[2] / 'labels' / 'val'
        compare(YOLO(model_file, task='detect'), images, labels, output, args.repair, box_iou,
                args.conf, args.gamma)
    except (OSError, ValueError, KeyError, RuntimeError) as error:
        parser.exit(1, f'{error}\n')


if __name__ == '__main__':
    main()
