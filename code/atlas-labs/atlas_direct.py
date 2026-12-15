"""Fixed classroom requests and their result stream over an SSH command session."""

from base64 import b64decode
import json
import re
import subprocess
import sys


DIRECT_MODELS = {
    'diffusion': ('diffusion', 'course.emoji.diffusion.20261015', '2026.10.15-cann91.1', ('png', 'json')),
    'transformer': ('text_classification', 'course.financial.transformer.20261001',
                    '2026.10.01-cann91.1', ('json',)),
}
DIRECT_SAMPLES = {
    'diffusion': ({'seed': 42, 'steps': 32}, {'seed': 42, 'steps': 8}, {'seed': 43, 'steps': 32}),
    'transformer': (
        {'text': 'The company reported higher revenue.'},
        {'texts': ['The company reported lower revenue.', 'The company held a board meeting.']},
    ),
}


def sample_numbers(profile, selection):
    if profile not in DIRECT_SAMPLES:
        raise ValueError('实验必须是 diffusion 或 transformer。')
    count = len(DIRECT_SAMPLES[profile])
    if selection == 'info':
        return ()
    if selection == 'all':
        return tuple(range(1, count + 1))
    for number in range(1, count + 1):
        if selection == str(number):
            return (number,)
    raise ValueError(f'请输入 info、all 或 1 到 {count} 的样例编号。')


def run_direct(board, profile, selection):
    numbers = sample_numbers(profile, selection)
    if not re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_.-]*@[A-Za-z0-9][A-Za-z0-9.-]*', board):
        raise ValueError('板地址格式为 SSH用户名@板卡IP。')
    ssh = ['ssh', '-T', '-o', 'ClearAllForwardings=yes', '-o', 'ForwardAgent=no',
           '-o', 'ForwardX11=no', '-o', 'StrictHostKeyChecking=ask', '-o', 'ControlPath=none',
           '-o', 'ConnectTimeout=8']
    if board.partition('@')[0].startswith('lab_'):
        ssh += ['-o', 'PreferredAuthentications=password', '-o', 'PubkeyAuthentication=no',
                '-o', 'BatchMode=no', '-o', 'NumberOfPasswordPrompts=1',
                '-o', 'HostKeyAlgorithms=ssh-ed25519']
    print(f'正在通过 SSH 执行 Atlas 实验。首次连接请核对教师提供的指纹。({board})', file=sys.stderr)
    try:
        result = subprocess.run([*ssh, board, 'atlas-lab', profile, selection],
                                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                timeout=90 + 120 * len(numbers))
    except subprocess.TimeoutExpired as error:
        raise RuntimeError('SSH 命令等待超时，请核对板端实验状态。') from error
    if result.returncode:
        raise RuntimeError(f'SSH 直跑失败（退出码 {result.returncode}）。请核对课堂账号和板端直跑入口。')

    try:
        reply = json.loads(result.stdout)
        info = reply['info']
        task, model_id, version, formats = DIRECT_MODELS[profile]
        if (info['task'], info['model_id'], info['version'], tuple(info['response_formats'])) != (
                task, model_id, version, formats):
            raise ValueError('实验模型或版本与课堂配置不一致')
        outputs = []
        for expected, entry in zip(numbers, reply['results'], strict=True):
            if entry['sample'] != expected or len(entry['files']) != len(formats):
                raise ValueError('样例编号或产物数量不匹配')
            outputs.append((expected, [b64decode(blob, validate=True) for blob in entry['files']]))
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f'板端 SSH 返回的数据不符合实验协议（{error}）。') from error
    return info, outputs
