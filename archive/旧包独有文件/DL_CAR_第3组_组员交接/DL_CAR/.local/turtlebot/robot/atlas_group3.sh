#!/usr/bin/env bash
# Started by run.sh inside the ROS environment and under atlas.lock.
set -euo pipefail
umask 077
if [[ $(cat /sys/class/net/wlan0/address) != e4:5f:01:cf:19:d6 ]]; then
    echo '【停止】当前车辆与第 3 组登记的无线网卡不符。' >&2
    exit 2
fi
board=lab_c1g03@10.254.30.107
work=$(mktemp -d /tmp/tb4-g03.XXXXXXXX)
config="$HOME/.config/tb4-atlas"
token="$config/127.0.0.1.token"
cleanup() {
    if [[ -S "$work/control" ]]; then
        ssh -S "$work/control" -O exit -p 2222 "$board" >/dev/null 2>&1 || true
    fi
    rm -f "$work/hosts" "$work/control"
    rmdir "$work" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP
# Public archive. The verified ED25519 host key belongs in a private deployment.
echo '10.254.30.107 ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIJbS3o1Qog4821mlG+QvpT37OBuomugLpNyCxY0jIzrq' > "$work/hosts"
opts=(-o HostKeyAlias=10.254.30.107 -o HostKeyAlgorithms=ssh-ed25519
      -o "UserKnownHostsFile=$work/hosts" -o GlobalKnownHostsFile=/dev/null
      -o StrictHostKeyChecking=yes -o ConnectTimeout=8 -o NumberOfPasswordPrompts=1
      -o ServerAliveInterval=10 -o ServerAliveCountMax=3)
mkdir -p "$config"
if [[ ! -s "$token" || "${1:-}" == --refresh-token ]]; then
    if [[ "${1:-}" == --refresh-token ]]; then shift; fi
    echo '【授权】从第 3 组板卡获取推理令牌，请输入课堂密码。'
    value=$(ssh "${opts[@]}" -T "$board" atlas-yolo token)
    if [[ -z "$value" || "$value" =~ [[:space:]] ]]; then
        echo '【停止】板卡未返回有效令牌。' >&2
        exit 2
    fi
    pending=$(mktemp "$config/.group3.XXXXXXXX")
    printf '%s' "$value" > "$pending"
    unset value
    mv -f "$pending" "$token"
fi
chmod 600 "$token"
echo '【直连】小车正在连接 Atlas 2222，请输入课堂密码。'
ssh "${opts[@]}" -M -S "$work/control" -fNT -p 2222 -o ExitOnForwardFailure=yes \
    -L 127.0.0.1:8765:127.0.0.1:8765 "$board"
curl --noproxy '*' -fsS --max-time 8 http://127.0.0.1:8765/health |
    python3 -c 'import json,sys
if json.load(sys.stdin).get("status") != "ready":
    sys.exit("Atlas 服务未就绪")
print("【通过】Atlas 服务已就绪，小车直接传输图像。")'
python3 -u atlas_bridge.py 127.0.0.1 "$@"
