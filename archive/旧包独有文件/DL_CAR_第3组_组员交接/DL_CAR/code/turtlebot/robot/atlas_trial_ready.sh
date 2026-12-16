#!/usr/bin/env bash
set -eu
cd "$HOME/tb4_start"
grep -Fxq 02:00:00:00:00:03 /sys/class/net/wlan0/address
sha256sum atlas_trial_record.py | grep -q '^3a96f9358dad300df83cca06c20fcfd67b6adb77733252b195266a4c5cb0738c '
if ! tmux has-session -t '=g03_atlas_rec' 2>/dev/null; then
    tmux new-session -d -s g03_atlas_rec 'source /opt/ros/humble/setup.bash && source /etc/turtlebot4/setup.bash && exec env OPENBLAS_NUM_THREADS=1 python3 -B -u atlas_trial_record.py'
fi
for i in {1..45}; do
    if ! flock -n atlas_record.lock true && tmux has-session -t '=g03_atlas_rec' 2>/dev/null; then
        if ! pgrep -f '^python3 .*atlas_bridge[.]py' >/dev/null; then echo NO_BRIDGE; fi
        TZ=Asia/Shanghai date +%Y%m%d_%H%M%S_%6N
        exit 0
    fi
    sleep .3
done
exit 2
