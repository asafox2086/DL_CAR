#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
test -r /opt/ros/humble/setup.bash || { echo '【停止】请先安装 TurtleBot4 Humble 镜像'; exit 2; }
source /opt/ros/humble/setup.bash
source /etc/turtlebot4/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mode=${1:-doctor}
if [ $# -gt 0 ]; then shift; fi
case "$mode" in
    doctor) exec python3 -u -m tb4.hardware.health "$@" ;;
    keyboard) exec python3 -u -m tb4.hardware.keyboard drive --arm-stowed "$@" ;;
    keyboard-check) exec python3 -u -m tb4.hardware.keyboard check "$@" ;;
    arm-teach) exec python3 -u -m tb4.arm.controller teach ;;
    arm-setup) exec python3 -u -m tb4.arm.controller setup ;;
    arm-home-install) exec bash install_arm_home.sh ;;
    arm-home-wait) exec python3 -u -m tb4.arm.boot_wait ;;
    arm-home-plan) exec python3 -u -m tb4.arm.controller home-plan ;;
    arm-home) exec python3 -u -m tb4.arm.controller home ;;
    arm-check) exec python3 -u -m tb4.arm.controller check ;;
    arm-key-test) exec python3 -B -u -m tb4.arm.controller key-test ;;
    arm) exec python3 -u -m tb4.arm.controller keyboard ;;
    arm-wide) exec python3 -u -m tb4.arm.controller continuous ;;
    arm-unfold-check) exec python3 -u -m tb4.arm.controller home-check ;;
    arm-unfold) exec python3 -u -m tb4.arm.controller home ;;
    arm-home-check) exec python3 -u -m tb4.arm.controller home-check ;;
    arm-home-boot) exec python3 -u -m tb4.arm.controller boot ;;
    arm-home-status)
        systemctl show tb4-arm-home.service -p UnitFileState -p ActiveState -p Result
        if [ -r reports/arm_home_boot.json ]; then
            cat reports/arm_home_boot.json
        else
            echo '【状态】没有开机归位记录'
        fi
        ;;
    dashboard) exec python3 -u -m tb4.apps.dashboard "$@" ;;
    slam) exec python3 -u -m tb4.hardware.slam "$@" ;;
    explore-check) exec python3 -u -m tb4.nav.explore "$@" ;;
    explore) exec python3 -u -m tb4.nav.explore --apply "$@" ;;
    save-map) exec bash save_map.sh ;;
    atlas-start) exec flock -n "$PWD/atlas.lock" python3 -u -m tb4.hardware.atlas_bridge "$@" ;;
    atlas-check) exec python3 -u -m tb4.hardware.atlas_check ;;
    bottle-locate) exec python3 -u -m tb4.perception.bottle ;;
    bottle-3d) exec python3 -u -m tb4.perception.bottle --strict-depth ;;
    bottle-pick-check) exec python3 -u -m tb4.arm.pick ;;
    bottle-pick) exec python3 -u -m tb4.arm.pick --apply ;;
    bottle-guide) exec python3 -u -m tb4.arm.pick --guide ;;
    bottle-teach) exec python3 -u -m tb4.arm.pick --teach "$@" ;;
    bottle-approach) exec python3 -u -m tb4.nav.approach --apply ;;
    mission-once) exec python3 -u -m tb4.mission.runner once ;;
    mission-zones|mission-teach|mission-check|mission-trial|mission-run)
        exec python3 -u -m tb4.mission.runner "${mode#mission-}" ;;
    rgbd-check) exec python3 -u -m tb4.hardware.rgbd "$@" ;;
    rgbd-near)
        python3 -u -m tb4.hardware.rgbd_enable
        exec python3 -u -m tb4.hardware.rgbd "$@"
        ;;
    *) echo '用法：bash run.sh doctor | keyboard-check | keyboard | arm-check | arm-key-test | arm | arm-wide | arm-unfold-check | arm-unfold | arm-home-check | arm-home-status | dashboard | slam | explore-check | explore | save-map | atlas-start | atlas-check | bottle-locate | bottle-3d | bottle-pick-check | bottle-pick | bottle-guide | bottle-teach | bottle-approach | mission-zones | mission-teach | mission-check | mission-trial | mission-once | mission-run | rgbd-check | rgbd-near'; exit 2 ;;
esac
