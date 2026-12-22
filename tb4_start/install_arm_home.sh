#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
test -s arm_config.json || { echo '先执行 ArmSetup 并验收本车归位路径'; exit 2; }
arm_user=$(id -un)
arm_dir=$PWD
unit=$(mktemp)
trap 'rm -f "$unit"' EXIT
cat >"$unit" <<EOF
[Unit]
Description=TurtleBot4 recorded arm home
After=turtlebot4.service discovery.service
Wants=turtlebot4.service discovery.service
ConditionPathExists=$arm_dir/arm_config.json

[Service]
Type=oneshot
User=$arm_user
WorkingDirectory=$arm_dir
ExecStart=/bin/bash $arm_dir/run.sh arm-home-wait
RemainAfterExit=yes
TimeoutStartSec=240
TimeoutStopSec=8

[Install]
WantedBy=multi-user.target
EOF
sudo install -m 644 "$unit" /etc/systemd/system/tb4-arm-home.service
sudo systemctl daemon-reload
sudo systemctl enable tb4-arm-home.service
echo '开机归位已安装。运行 ArmHome 可立即归位；重启后会等待机械臂供电。'
