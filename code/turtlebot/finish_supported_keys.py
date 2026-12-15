"""Foreground physical keys for the interrupted group 3 bottle release."""
import subprocess
import sys
import station_keys as k

def main():
    print('本次放回中断。瓶口仍在爪内时不要移车、拉瓶或掰爪。在座时保持原位，请现场指导人员处理。')
    print('只读等待离座、底盘停稳和现场条件恢复。若瓶子、姿态或场地改变，Ctrl+C 退出。')
    with subprocess.Popen(k.command('--wait'),stdin=subprocess.PIPE,stdout=subprocess.PIPE) as proc:
        ready=False
        for line in proc.stdout:
            msg=line.decode('utf8','replace').strip()
            print(msg,flush=True)
            if msg=='【离座停稳】':ready=True
        if proc.wait()!=0 or not ready:return
    print('【只读复核】等待彩色图、深度图与 Atlas 三帧定位，期间保持原位。',flush=True)
    probe=k.SSH+['-T',k.HOST,k.SETUP+'python3 -B -u finish_supported.py --check']
    if subprocess.call(probe,stdin=subprocess.DEVNULL)!=0:
        print('【停止】请查看上方复核结果。')
        return
    print('先从侧面确认瓶底已经落稳、放置面独立承重、手已移开。')
    print('只按当前提示的数字，松键或空格停。瓶子歪斜、阻挡或看不清就松键，Ctrl+C 退出。')
    if input('满足上述条件后输入 SUPPORTED 并回车 > ').strip()!='SUPPORTED':return
    command=k.SSH+['-T',k.HOST,k.SETUP+'python3 -B -u finish_supported.py --manual']
    with subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT,bufsize=0) as proc:
        if not k.keyboard(proc):raise SystemExit(2)

if __name__=='__main__':
    sys.stdout.reconfigure(encoding='utf8',errors='replace')
    try:main()
    except (KeyboardInterrupt,EOFError,OSError,RuntimeError,subprocess.TimeoutExpired) as exc:
        print('【结束】',str(exc) or '操作取消')
        raise SystemExit(2)
