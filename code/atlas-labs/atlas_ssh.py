"""Open an SSH local forward for a single Atlas classroom request."""

from contextlib import contextmanager
import re
import socket
import subprocess
import sys
from tempfile import TemporaryDirectory
import time


def classroom_account(board):
    return bool(board and board.partition('@')[0].startswith('lab_'))


@contextmanager
def atlas_forward(board, target_port):
    if not re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_.-]*@[A-Za-z0-9][A-Za-z0-9.-]*', board):
        raise ValueError('板地址格式为 SSH用户名@板卡IP。')

    with socket.socket() as local:
        local.bind(('127.0.0.1', 0))
        local_port = local.getsockname()[1]

    with TemporaryDirectory(prefix='atlas-ssh-'):
        authentication = []
        if classroom_account(board):
            authentication = ['-o', 'PreferredAuthentications=password', '-o', 'PubkeyAuthentication=no',
                              '-o', 'BatchMode=no', '-o', 'NumberOfPasswordPrompts=1',
                              '-o', 'HostKeyAlgorithms=ssh-ed25519']
        try:
            ssh = subprocess.Popen([
                'ssh', '-NT',
                '-o', 'ExitOnForwardFailure=yes',
                '-o', 'StrictHostKeyChecking=ask',
                '-o', 'ConnectTimeout=8',
                '-o', 'ControlPath=none',
                *authentication,
                '-L', f'127.0.0.1:{local_port}:127.0.0.1:{target_port}',
                board,
            ])
        except FileNotFoundError as error:
            raise RuntimeError('找不到 ssh，请安装 OpenSSH 客户端。') from error

        try:
            print(f'正在连接 Atlas {board}。首次连接请核对教师提供的指纹。', file=sys.stderr)
            deadline = time.monotonic() + 90
            while time.monotonic() < deadline:
                if ssh.poll() is not None:
                    raise RuntimeError('SSH 转发进程已退出，请检查网络、主机指纹与认证提示。')
                # A successful local connection confirms that the SSH forward is ready.
                with socket.socket() as probe:
                    probe.settimeout(0.2)
                    if probe.connect_ex(('127.0.0.1', local_port)) == 0:
                        probe.close()
                        break
                time.sleep(0.08)
            else:
                raise TimeoutError('SSH 连接等待超时，请检查学院网或认证提示。')
            if ssh.poll() is not None:
                raise RuntimeError('SSH 转发在准备完成后退出，请核对连接。')
            yield f'tcp://127.0.0.1:{local_port}'
        finally:
            if ssh.poll() is None:
                ssh.terminate()
                try:
                    ssh.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    ssh.kill()
                    ssh.wait()
