#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")"
export PYTHONDONTWRITEBYTECODE=1
mode=${1:-observe}
if (( $# )); then shift; fi
case "$mode" in
  build|check|verify|verify-left|bench|link|sim|observe|drive|forward5) ;;
  *) echo '用法  bash run.sh build | check | verify-left | verify | bench | link | sim | observe | drive | forward5' >&2; exit 2 ;;
esac
source /opt/ros/humble/setup.bash
export AUTOAIM_DOMAIN_ID="${AUTOAIM_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}"
export AUTOAIM_LOCALHOST_ONLY="${AUTOAIM_LOCALHOST_ONLY:-${ROS_LOCALHOST_ONLY:-0}}"
if [[ "$mode" == link ]]; then
  export ROS_DOMAIN_ID="$AUTOAIM_DOMAIN_ID" ROS_LOCALHOST_ONLY="$AUTOAIM_LOCALHOST_ONLY"
  exec python3 -u link_check.py
fi
out="$HOME/rmul_dynamic_build"
if [[ "$mode" == build ]]; then
  export CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2
  exec colcon --log-base "$out/log" build --base-paths go_go_go path_planning \
    --build-base "$out/build" --install-base "$out/install" --executor sequential \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
fi
if [[ ! -f "$HOME/rmul_nav_2027_build/install/local_setup.bash" ]]; then
  echo '缺少原雷达及定位工作空间 ~/rmul_nav_2027_build/install/local_setup.bash，见 README.md' >&2
  exit 1
fi
if [[ ! -f "$out/install/local_setup.bash" ]]; then
  echo '请先在本目录执行 bash run.sh build' >&2
  exit 1
fi
source "$HOME/rmul_nav_2027_build/install/local_setup.bash"
source "$out/install/local_setup.bash"
for pkg in path_planning go_go_go; do
  if [[ "$(ros2 pkg prefix "$pkg")" != "$out/install/$pkg" ]]; then
    echo "独立节点 $pkg 加载失败，请重新执行 bash run.sh build" >&2
    exit 1
  fi
done
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=94
case "$mode" in
  bench) unset PYTHONOPTIMIZE; exec python3 -u test_loopback.py "$@" ;;
  check|verify|verify-left)
    export ROS_DOMAIN_ID=95
    unset PYTHONOPTIMIZE
    echo '仅仿真与隔离自检。下方的使能、停机与转发均为测试。'
    python3 -m unittest test_forward_guard test_forward_origin test_forward_start test_dynamic test_left
    python3 test_forward5.py
    python3 test_guard.py
    python3 test_relay.py
    python3 -u test_planner.py
    if [[ "$mode" == verify-left ]]; then exec python3 -u verify.py --left; fi
    if [[ "$mode" == verify ]]; then exec python3 -u verify.py; fi
    exec python3 -u forward5.py --sim --headless ;;
  sim|observe|drive) exec python3 -u forward5.py "--$mode" "$@" ;;
  forward5) exec python3 -u forward5.py "$@" ;;
esac
