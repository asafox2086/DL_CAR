#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source ./atlas_env.sh
mode=${1:---check}
case "$mode" in
    --check|--install|--deploy-check) ;;
    *) echo '用法：bash prepare_atlas.sh --check 或 --install [华为原始样例ZIP]'; exit 2 ;;
esac
sample="$HOME/samples/notebooks/01-yolov5"
vendor_url='https://ascend-repo.obs.cn-east-2.myhuaweicloud.com/Atlas%20200I%20DK%20A2/DevKit/models/sdk_cal_samples/yolo_acl_sample.zip'
missing=0

printf '【系统】%s\n' "$(uname -m)"
if [[ -r /etc/os-release ]]; then grep -m 1 '^PRETTY_NAME=' /etc/os-release || true; fi
npu=''
if [[ "$mode" != '--deploy-check' ]]; then
    if npu=$(npu-smi info 2>&1); then
        printf '%s\n' "$npu"
        if ! grep -Eqi '\|[[:space:]]+OK[[:space:]]+\|' <<< "$npu"; then
            echo '【待处理】NPU 报告中未找到 Health OK，请检查板卡驱动及镜像。'
            missing=1
        fi
    else
        echo '【待处理】npu-smi info 失败。先检查 Atlas 镜像、NPU 驱动和当前用户权限。'
        printf '%s\n' "$npu"
        missing=1
    fi
fi

modules_ok() {
    [[ -n "$ATLAS_PYTHON" ]] && "$ATLAS_PYTHON" -c 'import cv2,numpy' >/dev/null 2>&1
}

atlas_python || true
if [[ "$mode" == '--install' ]] && { ! modules_ok || ! command -v curl >/dev/null || ! command -v flock >/dev/null; }; then
    if ! command -v apt-get >/dev/null || ! command -v sudo >/dev/null; then
        echo '【待处理】此一键安装适用于 Atlas Ubuntu 镜像，需要 apt-get 和 sudo。'
        exit 2
    fi
    echo '【安装】从系统软件源补齐 Python、OpenCV、NumPy、curl 和 flock。'
    sudo apt-get -o Acquire::Retries=2 update
    sudo apt-get -o DPkg::Lock::Timeout=180 --no-remove install -y python3 python3-opencv python3-numpy curl util-linux
    atlas_python || true
fi

if [[ "$mode" == '--install' && ( ! -s "$sample/yolov5s_bs1.om" || ! -s "$sample/coco_names.txt" ) ]]; then
    if ! grep -Eqi '\b310B[0-9]*\b' <<< "$npu"; then
        echo '【待处理】未识别到 Atlas 200I DK A2 的 310B NPU。请先确认板卡型号及驱动。'
        exit 2
    fi
    if [[ -z "$ATLAS_PYTHON" ]]; then echo '【待处理】请先补齐 python3'; exit 2; fi
    if [[ $# -ge 2 ]]; then
        "$ATLAS_PYTHON" ./install_atlas_sample.py "$2" "$sample"
    else
        temp=$(mktemp -d)
        trap 'rm -f -- "$temp/yolo_acl_sample.zip"; rmdir -- "$temp"' EXIT
        echo '【下载】华为 Atlas 200I DK A2 官方 YOLOv5s 样例。'
        curl --proto '=https' --proto-redir '=https' --location --fail --silent --show-error \
             --max-filesize 67108864 --connect-timeout 10 --max-time 160 \
             --output "$temp/yolo_acl_sample.zip" "$vendor_url"
        "$ATLAS_PYTHON" ./install_atlas_sample.py "$temp/yolo_acl_sample.zip" "$sample"
    fi
fi

if [[ -n "$ATLAS_PYTHON" ]]; then
    printf '【通过】Python %s，路径 %s\n' "$("$ATLAS_PYTHON" -c 'import platform; print(platform.python_version())')" "$ATLAS_PYTHON"
    for module in acl cv2 numpy; do
        if version=$("$ATLAS_PYTHON" -c "import $module as m; print(getattr(m,'__version__','可导入'))" 2>&1); then
            printf '【通过】%s %s\n' "$module" "$version"
        else
            printf '【待处理】%s 未能导入\n%s\n' "$module" "$version"
            missing=1
        fi
    done
else
    echo '【待处理】缺少 Python 3，运行带 -Install 的准备命令。'
    missing=1
fi
for tool in curl flock; do
    if command -v "$tool" >/dev/null; then printf '【通过】%s\n' "$tool"; else printf '【待处理】缺少 %s\n' "$tool"; missing=1; fi
done
if [[ -r "$sample/yolov5s_bs1.om" && -s "$sample/yolov5s_bs1.om" ]]; then
    printf '【通过】YOLOv5s 模型文件存在，%s 字节\n' "$(wc -c < "$sample/yolov5s_bs1.om")"
else
    echo '【待处理】缺少可读的非空 yolov5s_bs1.om'; missing=1
fi
if [[ -n "$ATLAS_PYTHON" ]] && "$ATLAS_PYTHON" -c 'import sys; x=open(sys.argv[1],encoding="utf-8").read().splitlines(); sys.exit(not(len(x)==80 and x[39].strip()=="bottle"))' "$sample/coco_names.txt" 2>/dev/null; then
    echo '【通过】COCO 80 类标签含 bottle'
else
    echo '【待处理】coco_names.txt 缺失、标签顺序不匹配，或 Python 不可用'; missing=1
fi
if (( missing )); then echo '【未就绪】按第二十一章处理待处理项再检查。'; exit 2; fi
echo '【环境检查通过】下一步 DeployAtlas。/health 返回 ready 后再用 AtlasCheck 验证真实识别。'
