#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")"
source /opt/ros/humble/setup.bash
out="$HOME/come_on1_build"
export PYTHONDONTWRITEBYTECODE=1
export AUTOAIM_DOMAIN_ID="${AUTOAIM_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}"
export AUTOAIM_LOCALHOST_ONLY="${AUTOAIM_LOCALHOST_ONLY:-${ROS_LOCALHOST_ONLY:-0}}"
export ROS_DOMAIN_ID=84 ROS_LOCALHOST_ONLY=1
mkdir -p "$out"
case "$1" in
    build)
        # ROS 的安装目录不能含空格，源码仍保留在 come on1。
        cp -Rp src "$out/"
        cd "$out"
        export MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2
        exec colcon build --base-paths src --executor sequential --cmake-args \
            -DROS_EDITION=ROS2 -DHUMBLE_ROS=humble -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF ;;
    stop) exec python3 -u left2.py stop ;;
    start|test|observe|drive) ;;
    *) echo "用法：bash run.sh build | test | start | stop 或 bash run.sh {observe|drive} [左/右/前 距离(米)]"; exit 2 ;;
esac
source "$out/install/local_setup.bash"
for pkg in livox_ros_driver2 small_point_lio path_planning go_go_go nav_bringup; do
    if [[ "$(ros2 pkg prefix "$pkg")" != "$out/install/$pkg" ]]; then
        echo "工作空间不匹配，请先 bash run.sh build"
        exit 1
    fi
done
case "$1" in
    test)
        export ROS_DOMAIN_ID=85 FIELD_FIXTURE=1 PYTHONPATH="$PWD:$PYTHONPATH"
        python3 tests/test_denoise.py "$out/install/small_point_lio"
        exec python3 -u tests/test_nav.py "$out/install" ;;
    start) exec flock -n -F "$out/stack.lock" ros2 launch nav_bringup start.launch.py ;;
    observe|drive)
        exec 9>"$out/session.lock"
        flock -n 9 || { echo "已有测试在运行，请先停止"; exit 1; }
        exec python3 -u left2.py "$@" ;;
esac
