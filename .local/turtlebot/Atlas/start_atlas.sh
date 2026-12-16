#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source ./atlas_env.sh
atlas_python || { echo '【待处理】请先运行 Atlas 环境准备'; exit 2; }
address=${1:?请输入 Atlas 当前 IPv4 地址}
ip -o -4 addr show | awk '{print $4}' | cut -d/ -f1 | grep -qxF "$address" || {
    echo '该地址没有配置在这台 Atlas 上'
    exit 2
}
exec 9> "$PWD/detector.lock"
flock -n 9 || { echo '已有另一个启动检查正在运行'; exit 2; }

ready() {
    curl --noproxy '*' -fsS --max-time 2 "http://$address:8765/health" |
        "$ATLAS_PYTHON" -c 'import json,sys; d=json.load(sys.stdin); sys.exit(not (d.get("status")=="ready" and d.get("backend")=="AscendCL" and d.get("model")=="YOLOv5s-COCO"))' 2>/dev/null
}

if ready 2>/dev/null; then
    echo "【就绪】Atlas NPU 推理服务 $address:8765"
    exit 0
fi
"$ATLAS_PYTHON" -c 'import acl,cv2,numpy'
test -r "$HOME/.config/tb4-atlas/token"
test -r "$HOME/samples/notebooks/01-yolov5/yolov5s_bs1.om"
nohup "$ATLAS_PYTHON" -u atlas_detector.py --bind "$address" </dev/null > detector.log 2>&1 9>&- &
pid=$!
for _ in {1..14}; do
    if ready 2>/dev/null; then
        echo "【就绪】Atlas NPU 推理服务 $address:8765"
        exit 0
    fi
    kill -0 "$pid" 2>/dev/null || break
    sleep 1
done
tail -n 15 detector.log
echo '【停止】未得到正确的 Atlas 健康响应'
exit 2
