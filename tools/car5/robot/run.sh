#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
test -r /opt/ros/humble/setup.bash || { echo '【停止】请先安装 TurtleBot4 Humble 镜像'; exit 2; }
source /opt/ros/humble/setup.bash
source /etc/turtlebot4/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mode=${1:-doctor}
# Project-local message bindings only. No controller is launched.
case "$mode" in
    arm-home|arm-home-plan|arm-home-check|group3-check)
        msg_prefix="$HOME/arm_safety_ws/msg_overlay"
        if [ -r "$msg_prefix/local/lib/python3.10/dist-packages/moveit_msgs/__init__.py" ]; then
            export AMENT_PREFIX_PATH="$msg_prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
            export LD_LIBRARY_PATH="$msg_prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
            export PYTHONPATH="$msg_prefix/local/lib/python3.10/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
        fi ;;
esac
if [ $# -gt 0 ]; then shift; fi
case "$mode" in
    arm-status) exec python3 -B -u car_arm_status.py ;;
    doctor) exec python3 -u health.py "$@" ;;
    keyboard) exec python3 -u keyboard.py drive --arm-stowed "$@" ;;
    keyboard-check) exec python3 -u keyboard.py check "$@" ;;
    arm-teach) exec python3 -u arm_control.py teach ;;
    arm-route-check) exec python3 -u arm_route_capture.py ;;
    arm-route-record) exec python3 -u arm_route_capture.py --record-keys ;;
    arm-return-guide) exec python3 -u arm_route_capture.py --return-guide ;;
    group3-check) exec python3 -u group3_ready.py ;;
    group3-watch) exec python3 -u undock_observe.py ;;
    arm-setup) exec python3 -u arm_control.py setup ;;
    arm-home-install) exec bash install_arm_home.sh ;;
    arm-home-wait) exec python3 -u arm_boot_wait.py ;;
    arm-home-plan) exec python3 -u arm_control.py home-plan ;;
    arm-home) exec python3 -u arm_control.py home ;;
    arm-check) exec python3 -u arm_keyboard.py --check ;;
    arm) exec python3 -u arm_keyboard.py --jog ;;
    arm-wide) exec python3 -u arm_wide.py ;;
    arm-unfold-check) exec python3 -u unfold106.py all ;;
    arm-unfold) exec python3 -u unfold106.py all --apply ;;
    arm-home-check) exec python3 -u arm_boot_home.py check ;;
    arm-home-boot) exec python3 -u arm_boot_home.py boot ;;
    arm-home-status)
        systemctl show tb4-arm-home.service -p UnitFileState -p ActiveState -p Result
        if [ -r reports/arm_home_boot.json ]; then
            cat reports/arm_home_boot.json
        else
            echo '【状态】没有开机归位记录'
        fi
        ;;
    dashboard) exec python3 -u dashboard.py "$@" ;;
    slam) exec python3 -u slam_session.py "$@" ;;
    explore-check) exec python3 -u auto_survey.py "$@" ;;
    explore) exec python3 -u auto_survey.py --apply "$@" ;;
    save-map) exec bash save_map.sh ;;
    atlas-start)
        if [[ "${1:-}" == 198.51.100.107 ]]; then
            shift
            exec flock -n -o "$PWD/atlas.lock" bash atlas_group3.sh "$@"
        fi
        exec flock -n "$PWD/atlas.lock" python3 -u atlas_bridge.py "$@"
        ;;
    atlas-check) exec python3 -u atlas_check.py ;;
    bottle-locate) exec python3 -u bottle_localize.py ;;
    bottle-3d) exec python3 -u bottle_localize.py --strict-depth ;;
    bottle-pick-check) exec python3 -u bottle_pick.py ;;
    bottle-pick-prepare) exec python3 -u bottle_pick.py --prepare ;;
    bottle-pick) exec python3 -u bottle_pick.py --apply ;;
    bottle-guide) exec python3 -u bottle_pick.py --guide ;;
    bottle-teach) exec python3 -u bottle_pick.py --teach "$@" ;;
    bottle-approach) exec python3 -u bottle_approach.py --apply ;;
    mission-trial-video|mission-run-video)
        # Invoked only by an explicit, supervised mission. Never on undocking.
        mkdir -p reports
        marker=$(mktemp "$PWD/reports/.video-ready-XXXXXXXX")
        recorder=''
        finish_video() {
            rm -f -- "$marker"
            if [ -n "$recorder" ]; then
                for _ in {1..30}; do
                    kill -0 "$recorder" 2>/dev/null || break
                    sleep .10
                done
                kill -TERM "$recorder" 2>/dev/null || true
                wait "$recorder" || echo '【录像】请核对录像索引和本轮状态。'
            fi
        }
        trap finish_video EXIT
        trap 'exit 130' INT TERM HUP
        flock -n -F "$PWD/video.lock" python3 -u mission_video.py --record --ready-file "$marker" </dev/null &
        recorder=$!
        for _ in {1..220}; do
            if ! kill -0 "$recorder" 2>/dev/null; then
                echo '【停止】请先核对相机、离座状态、录制进程及剩余空间。'
                exit 2
            fi
            if [ "$(cat "$marker")" = READY ]; then break; fi
            sleep .10
        done
        if [ "$(cat "$marker")" != READY ] || ! kill -0 "$recorder" 2>/dev/null; then
            echo '【停止】等待录像就绪超时。'
            exit 2
        fi
        job=${mode#mission-}
        python3 -u bottle_mission.py "${job%-video}" ;;
    mission-zones|mission-teach|mission-check|mission-trial|mission-run) exec python3 -u bottle_mission.py "${mode#mission-}" ;;
    rgbd-check) exec python3 -u rgbd_check.py "$@" ;;
    rgbd-near)
        python3 -u rgbd_enable.py
        exec python3 -u rgbd_check.py "$@"
        ;;
    *) echo '用法：bash run.sh doctor | keyboard-check | keyboard | arm-check | arm | arm-wide | arm-unfold-check | arm-unfold | arm-home-check | arm-home-status | dashboard | slam | explore-check | explore | save-map | atlas-start | atlas-check | bottle-locate | bottle-3d | bottle-pick-check | bottle-pick | bottle-guide | bottle-teach | bottle-approach | mission-zones | mission-teach | mission-check | mission-trial | mission-run | rgbd-check | rgbd-near'; exit 2 ;;
esac
