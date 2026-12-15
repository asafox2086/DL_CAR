"""在同一批验证图片上预测，保存可逐图对照的检测框和数值。"""

import argparse
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory

from train_compare import ACTIVATIONS, ULTRALYTICS_VERSION, activation_name, load_ultralytics


CONFIDENCE = 0.25


def training_checkpoint(directory, variant, data):
    summary_path = directory / 'summary.json'
    summary = json.loads(summary_path.read_text(encoding='utf-8'))
    if summary['variant'] != variant or summary['ultralytics_version'] != ULTRALYTICS_VERSION:
        raise ValueError(f'{summary_path} 与训练版本不一致。')
    if summary['data_yaml_sha256'] != hashlib.sha256(data.read_bytes()).hexdigest():
        raise ValueError(f'{data} 与训练记录中的数据配置不一致。')
    relative = summary['checkpoint']
    if relative not in ('weights/best.pt', 'weights/last.pt'):
        raise ValueError(f'{summary_path} 的权重位置不符合课程结构。')
    checkpoint = (directory / relative).resolve(strict=True)
    if not checkpoint.is_file() or not checkpoint.is_relative_to(directory):
        raise ValueError(f'{checkpoint} 不是该版本目录下的权重文件。')
    return checkpoint


def validation_images(data):
    from ultralytics.utils import YAML

    config = YAML.load(data)
    directory = data.parent / config['path'] / config['val']
    images = sorted(
        path for path in directory.iterdir()
        if path.is_file() and path.suffix.lower() in {'.jpg', '.jpeg'}
    )
    if not images or len({path.stem for path in images}) != len(images):
        raise ValueError(f'{directory} 应为验证 JPEG 目录，且图片名称须唯一。')
    return images


def inspection_onnx(model, checkpoint):
    import onnx

    path = checkpoint.with_suffix('.onnx')
    if not path.exists():
        path = Path(model.export(
            format='onnx', imgsz=640, batch=1, dynamic=False, nms=False,
            opset=17, simplify=True, device='cpu',
        ))
    graph = onnx.load(path)

    def dimensions(value):
        return [dim.dim_value for dim in value.type.tensor_type.shape.dim]

    inputs, outputs = graph.graph.input, graph.graph.output
    if (len(inputs) != 1 or inputs[0].name != 'images' or dimensions(inputs[0]) != [1, 3, 640, 640]
            or len(outputs) != 1 or dimensions(outputs[0]) != [1, 300, 6]
            or any(item.type.tensor_type.elem_type != onnx.TensorProto.FLOAT for item in (*inputs, *outputs))
            or {entry.version for entry in graph.opset_import if entry.domain in {'', 'ai.onnx'}} != {17}):
        raise ValueError(f'{path} 不是课程要求的静态 YOLO26n ONNX。')
    print(f'ONNX: {path}')
    print(f'输入 {inputs[0].name} {dimensions(inputs[0])}；输出 {outputs[0].name} {dimensions(outputs[0])}')
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--variant', required=True, choices=['baseline', 'relu', 'onnx'])
    parser.add_argument('--data', type=Path, default=Path('../../data/yolo26-coco/data.yaml'))
    parser.add_argument('--run-dir', type=Path, default=Path('runs/yolo26-compare'))
    parser.add_argument('--out', type=Path, default=Path('runs/inspection'))
    args = parser.parse_args()
    output_dir = args.out.resolve() / args.variant
    if output_dir.exists():
        parser.error(f'已有结果目录 {output_dir}。复跑时可指定新的 --out。')

    import torch
    ultralytics = load_ultralytics()
    from ultralytics import YOLO
    from ultralytics.nn.modules import SPPF

    if ultralytics.__version__ != ULTRALYTICS_VERSION:
        parser.error(f'需要 Ultralytics {ULTRALYTICS_VERSION}，当前为 {ultralytics.__version__}。')
    torch.set_num_threads(min(torch.get_num_threads(), 4))
    source_variant = 'relu' if args.variant == 'onnx' else args.variant
    try:
        data = args.data.resolve(strict=True)
        checkpoint = training_checkpoint(args.run_dir.resolve() / source_variant, source_variant, data)
        images = validation_images(data)
        model = YOLO(checkpoint)
        activation = activation_name(model.model, SPPF)
        if activation != ACTIVATIONS[source_variant]:
            raise ValueError(f'{checkpoint} 的 SPPF 激活函数为 {activation}，与训练版本不一致。')
        model_path, image_size = checkpoint, 320
        if args.variant == 'onnx':
            model_path = inspection_onnx(model, checkpoint)
            model = YOLO(model_path, task='detect')
            image_size = 640

        report = dict(
            variant=args.variant, sppf_activation=activation, imgsz=image_size,
            score_threshold=CONFIDENCE, checkpoint=str(checkpoint), model_file=str(model_path), images=[],
        )
        output_dir.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=output_dir.parent) as staging:
            results = Path(staging) / args.variant
            rendered = results / 'images'
            rendered.mkdir(parents=True)
            for image in images:
                result, = model.predict(
                    source=str(image), imgsz=image_size, conf=CONFIDENCE,
                    rect=False, device='cpu', verbose=False,
                )
                result.save(filename=str(rendered / f'{image.stem}.jpg'))
                detections = [
                    dict(box_xyxy=[x1, y1, x2, y2], score=score,
                         class_index=int(category), label=result.names[int(category)])
                    for x1, y1, x2, y2, score, category in result.boxes.data.cpu().tolist()
                ]
                height, width = result.orig_shape
                report['images'].append(dict(
                    file=image.name, image_size=[width, height], count=len(detections), detections=detections,
                ))
            (results / 'predictions.json').write_text(
                json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n',
                encoding='utf-8',
            )
            results.rename(output_dir)
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        parser.exit(1, f'{exc}\n')
    print(f'{args.variant} 共处理 {len(images)} 张。图片和检测数据位于 {output_dir}')


if __name__ == '__main__':
    main()
