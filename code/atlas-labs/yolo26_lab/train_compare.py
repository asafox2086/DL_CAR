"""微调一个 YOLO26n 版本并记录可对照的验证结果。"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import time


ULTRALYTICS_VERSION = '8.4.215'
ACTIVATIONS = {'baseline': 'SiLU', 'relu': 'ReLU'}
METRIC_NAMES = {
    'precision': 'metrics/precision(B)',
    'recall': 'metrics/recall(B)',
    'mAP50': 'metrics/mAP50(B)',
    'mAP50_95': 'metrics/mAP50-95(B)',
}


def load_ultralytics():
    # Running ../train_compare.py puts the parent of the clone first on sys.path.
    # Resolve the package inside the clone before the outer namespace directory.
    checkout = Path(__file__).resolve().with_name('ultralytics')
    if (checkout / 'ultralytics' / '__init__.py').is_file():
        sys.path.insert(0, str(checkout))
    import ultralytics

    return ultralytics


def activation_name(model, sppf_type):
    layers = [module for module in model.modules() if isinstance(module, sppf_type)]
    if len(layers) != 1:
        raise SystemExit('当前模型应有一个 SPPF。请核对 YOLO26n 源码版本。')
    return type(layers[0].cv2.act).__name__


def state_digest(model):
    digest = hashlib.sha256()
    for name, tensor in sorted(model.state_dict().items()):
        digest.update((name + '\n').encode())
        digest.update(tensor.detach().cpu().numpy().tobytes())
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--variant', choices=ACTIVATIONS, required=True,
                        help='baseline 需要原始 SiLU，relu 需要已修改的 SPPF')
    parser.add_argument('--data', type=Path, default=Path('../../data/yolo26-coco/data.yaml'),
                        help='课堂数据 YAML')
    parser.add_argument('--weights', type=Path, default=Path('yolo26n.pt'),
                        help='两次共用的初始权重')
    parser.add_argument('--out', type=Path, default=Path('runs/yolo26-compare'), help='存放两个版本的目录')
    parser.add_argument('--epochs', type=int, default=2, help='两个版本使用相同的轮数')
    parser.add_argument('--imgsz', type=int, default=320, help='训练与验证的输入尺寸')
    parser.add_argument('--batch', type=int, default=4, help='两个版本使用相同的批大小')
    parser.add_argument('--device', default='cpu', help='默认 CPU，也可统一指定可用的设备')
    args = parser.parse_args()
    if args.epochs < 1 or args.batch < 1 or args.imgsz < 64 or args.imgsz % 32:
        parser.error('轮数和批大小必须为正数，输入尺寸须为至少 64 的 32 倍数。')
    data, weights = args.data.resolve(), args.weights.resolve()
    if not data.is_file() or not weights.is_file():
        parser.error('请指向已经准备好的数据 YAML 与初始权重文件。')
    run_dir = args.out.resolve() / args.variant
    if run_dir.exists():
        parser.error(f'已有结果目录 {run_dir}。复跑时请给两个版本换一个共同的 --out。')

    import torch
    ultralytics = load_ultralytics()
    from ultralytics import YOLO
    from ultralytics.nn.modules import SPPF

    if ultralytics.__version__ != ULTRALYTICS_VERSION:
        parser.error(f'需要 Ultralytics {ULTRALYTICS_VERSION}，当前为 {ultralytics.__version__}。')
    if args.device == 'cpu':
        torch.set_num_threads(min(torch.get_num_threads(), 4))
    # 先按当前源码搭建网络，再迁移相同初始权重。
    model = YOLO('yolo26n.yaml').load(weights)
    wanted = ACTIVATIONS[args.variant]
    found = activation_name(model.model, SPPF)
    if found != wanted:
        parser.error(f'{args.variant} 应使用 {wanted}，实际为 {found}。'
                     '请核对 SPPF 修改和 editable 安装路径。'
                     f' 当前源码入口 {ultralytics.__file__}')

    initial_state = {}

    def verify_training_model(trainer):
        # Trainer 会重新建模。在第一次更新前再次验证，避免误用了原始结构。
        if activation_name(trainer.model, SPPF) != wanted:
            raise RuntimeError('训练器没有使用指定的 SPPF 激活函数。')
        initial_state['sha256'] = state_digest(trainer.model)

    model.add_callback('on_train_start', verify_training_model)
    run_dir.mkdir(parents=True, exist_ok=False)
    started = time.perf_counter()
    metrics = model.train(
        data=str(data), project=str(run_dir.parent), name=run_dir.name, exist_ok=True,
        epochs=args.epochs, imgsz=args.imgsz, batch=args.batch, device=args.device,
        workers=0, seed=42, deterministic=True, amp=False, optimizer='AdamW', lr0=0.001,
        warmup_epochs=0, mosaic=0, mixup=0, copy_paste=0, plots=False, val=True,
    )
    if activation_name(model.model, SPPF) != wanted:
        raise RuntimeError('输出权重的 SPPF 激活函数与训练版本不符。')
    if metrics is None:
        raise RuntimeError('训练未返回验证指标。请检查运行目录中的日志。')
    metric_values = metrics.results_dict
    report = {
        'variant': args.variant,
        'sppf_activation': found,
        'ultralytics_version': ultralytics.__version__,
        'ultralytics_source': str(ultralytics.__file__),
        'weights_sha256': hashlib.sha256(weights.read_bytes()).hexdigest(),
        'initial_model_state_sha256': initial_state['sha256'],
        'data_yaml_sha256': hashlib.sha256(data.read_bytes()).hexdigest(),
        'train_images': len(model.trainer.train_loader.dataset),
        'val_images': len(model.trainer.test_loader.dataset),
        'epochs': args.epochs, 'imgsz': args.imgsz, 'batch': args.batch,
        'seed': 42, 'device': args.device,
        'metrics': {short: float(metric_values[key]) for short, key in METRIC_NAMES.items()},
        'elapsed_seconds': round(time.perf_counter() - started, 2),
        'checkpoint': 'weights/best.pt' if model.trainer.best.exists() else 'weights/last.pt',
    }
    (run_dir / 'summary.json').write_text(
        json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8',
    )
    print(f'{wanted}: {run_dir / "summary.json"}')


if __name__ == '__main__':
    main()
