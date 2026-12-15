"""在电脑终端查询 Atlas 模型、运行课堂样例并保存结果。"""
import argparse
from contextlib import closing, nullcontext
from datetime import datetime
import json
import os
from pathlib import Path
import sys

from atlas_direct import DIRECT_MODELS, DIRECT_SAMPLES, run_direct


ASSETS = Path(__file__).resolve().parent / 'assets'
DEFAULT_REMOTE = 'tcp://127.0.0.1:15560'
TASKS = {
    'cnn': ('classification', ('json',)),
    'detection': ('detection', ('json', 'png')),
    **{name: (spec[0], spec[3]) for name, spec in DIRECT_MODELS.items()},
}
SAMPLES = {
    'cnn': ('cnn.png', 'cnn/glass.jpg'),
    **DIRECT_SAMPLES,
    # Group 3 public package: use the two actual classroom images.
    'detection': ('yolo26/000000343466.jpg', 'yolo26/000000192047.jpg'),
}


def save_outputs(buffers, formats, name, directory=Path('results')):
    """按服务声明的类型保存 JSON 或 PNG，返回文件路径。"""
    directory.mkdir(exist_ok=True)
    paths = []
    for index, (data, extension) in enumerate(zip(buffers, formats)):
        path = directory / f'{name}-{index}.{extension}'
        path.write_bytes(data)
        paths.append(path)
    return paths


def personal_results(experiment):
    directory = Path.home() / 'Atlas课程'
    for folder in (directory, directory / experiment, directory / experiment / 'results'):
        folder.mkdir(mode=0o700, exist_ok=True)
        if os.name == 'posix':
            folder.chmod(0o700)
    return directory / experiment / 'results'


def print_predictions(record):
    """显示分类结果与前三类概率。"""
    for prediction in record['predictions']:
        print('预测：', prediction['label'])
        for item in prediction['top_k']:
            print(f"  {item['label']:12s} {item['score']:.1%}")


def print_detections(record):
    """显示返回的目标类别、概率与坐标。"""
    print('目标数量：', record['count'])
    for item in record['detections']:
        coordinates = ', '.join(f'{value:.1f}' for value in item['box_xyxy'])
        print(f"{item['label']:12s} {item['score']:.1%}  [{coordinates}]")


def print_info(info, expected_model, query_only):
    if expected_model and expected_model.lower() not in info['model_id'].lower():
        raise ValueError(f'当前模型为 {info["model_id"]}，本实验需要 {expected_model}。')
    for key in ('task', 'model_id', 'version', 'backend'):
        if key in info:
            print(f'{key} = {info[key]}')
    if query_only:
        print(f'response_formats = {json.dumps(info["response_formats"])}')


def save_result(experiment, sample_name, buffers, formats, personal):
    if len(buffers) != len(formats):
        raise ValueError(f'板端返回了 {len(buffers)} 份数据，本实验需要 {len(formats)} 份。')
    record = json.loads(buffers[formats.index('json')])
    prefix = f'{experiment}-{sample_name}-{datetime.now():%Y%m%d-%H%M%S-%f}'
    directory = personal_results(experiment) if personal else Path('results')
    paths = save_outputs(buffers, formats, prefix, directory)
    if experiment in ('cnn', 'transformer'):
        print_predictions(record)
    elif experiment == 'detection':
        print_detections(record)
    else:
        for key in ('seed', 'steps'):
            print(f'{key} = {record[key]}')
    for path in paths:
        print(f'output = {path}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    connection = parser.add_mutually_exclusive_group()
    connection.add_argument('--remote', help='使用现有 AIRemote 地址，默认 tcp://127.0.0.1:15560')
    connection.add_argument('--board', metavar='USER@IP', help='用 SSH 自动连接分配到的 Atlas')
    parser.add_argument('--image', type=Path, help='发送一张自己的目标检测图像')
    parser.add_argument('--expect-model', help='要求板端模型 ID 包含给定名称')
    parser.add_argument('--all', action='store_true', help='SSH 直跑一次执行扩散或 Transformer 的全部样例')
    parser.add_argument('experiment', choices=TASKS)
    parser.add_argument('sample', type=int, nargs='?', default=0,
                        help='样例从 1 开始。省略样例时只查询服务。')
    args = parser.parse_args()
    samples = SAMPLES[args.experiment]
    if args.image is not None and (args.experiment != 'detection' or args.sample):
        parser.error('--image 适用于 detection，请省略样例编号。')
    if not 0 <= args.sample <= len(samples):
        parser.error(f'本实验有 {len(samples)} 个样例，省略样例编号可以查询服务。')
    direct = args.board and args.experiment in DIRECT_MODELS
    if args.all and (not direct or args.sample):
        parser.error('--all 需要 --board 和扩散或 Transformer 实验，并省略样例编号。')
    if direct:
        selection = 'all' if args.all else str(args.sample) if args.sample else 'info'
        try:
            info, outputs = run_direct(args.board, args.experiment, selection)
            print_info(info, args.expect_model, not outputs)
            formats = TASKS[args.experiment][1]
            for number, buffers in outputs:
                print(f'input = {json.dumps(samples[number - 1])}')
                save_result(args.experiment, number, buffers, formats, personal=True)
        except (KeyError, OSError, RuntimeError, ValueError) as error:
            parser.exit(1, f'{error}\n')
        return

    sys.path.insert(0, str(Path(__file__).resolve().parent / 'client_src'))
    from inferemote.protocol import unpack_buffers
    from inferemote.tcp_remote import TcpRemote

    task, formats = TASKS[args.experiment]
    send_request = bool(args.sample or args.image)
    expected_model = args.expect_model
    personal = False
    if args.board:
        from atlas_ssh import atlas_forward, classroom_account

        personal = classroom_account(args.board)
        is_yolo = args.experiment == 'detection'
        address = atlas_forward(args.board, 5564 if is_yolo else 5560)
        if is_yolo and not expected_model:
            expected_model = 'yolo26n'
    else:
        address = nullcontext(args.remote or DEFAULT_REMOTE)
    try:
        with address as endpoint, closing(TcpRemote(endpoint, timeout=7000)) as remote:
            info = json.loads(remote.get_info())
            if info.get('task') != task or tuple(info.get('response_formats', ())) != formats:
                raise ValueError(f'这块板当前任务为 {info.get("task")}，本实验需要 {task}。')
            print_info(info, expected_model, not send_request)
            if not send_request:
                return

            sample = args.image if args.image is not None else samples[args.sample - 1]
            if isinstance(sample, Path):
                print(f'input = {sample}')
                payload = sample.read_bytes()
                sample_name = sample.stem
            else:
                print(f'input = {sample if isinstance(sample, str) else json.dumps(sample)}')
                payload = ((ASSETS / sample).read_bytes() if isinstance(sample, str)
                           else json.dumps(sample).encode('utf-8'))
                sample_name = args.sample
            remote.timeout = 120000
            buffers = unpack_buffers(remote.run(payload))
            save_result(args.experiment, sample_name, buffers, formats, personal)
    except (KeyError, OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f'{error}\n请核对板地址、账号和当前实验。\n')


if __name__ == '__main__':
    main()
