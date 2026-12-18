#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")"
out="$HOME/rmul_nav_2027_build"
mode=${1:-help}
shift || true
case "$mode" in
  build|all|denoise|compare|control|test|sim|check|rviz|start) ;;
  *) echo "用法：bash nav.sh {build|all|compare|denoise|control|test [--auto|--match]|sim|check|rviz|start}"; exit 2 ;;
esac
source /opt/ros/humble/setup.bash
if [[ $mode == build || $mode == all ]]; then
  export MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2
  if [[ $mode == build ]]; then set -- --packages-select path_planning "$@"; fi
  exec colcon --log-base "$out/log" build --base-paths src \
    --build-base "$out/build" --install-base "$out/install" \
    --executor sequential "$@" --cmake-args -DROS_EDITION=ROS2 -DHUMBLE_ROS=humble
fi

[[ -f "$out/install/local_setup.bash" ]] || { echo '请先运行 bash nav.sh build'; exit 1; }
source "$out/install/local_setup.bash"
packages=(path_planning)
if [[ $mode == start || $mode == check ]]; then
  packages+=(go_go_go nav_bringup livox_ros_driver2 small_point_lio)
elif [[ $mode == control ]]; then
  packages+=(go_go_go)
elif [[ $mode == denoise || $mode == compare ]]; then
  packages=(livox_ros_driver2 small_point_lio)
fi
for pkg in "${packages[@]}"; do
  if [[ $(ros2 pkg prefix "$pkg") != "$out/install/$pkg" ]]; then
    echo "未找到 RMUL 的 $pkg，请在新终端中运行 bash nav.sh all" >&2
    exit 1
  fi
done
if [[ $mode == start || $mode == check || $mode == denoise || $mode == compare ]]; then
  lio="$out/install/small_point_lio"
  cmp src/small_point_lio/config/mid360.yaml "$lio/share/small_point_lio/config/mid360.yaml" ||
    { echo '雷达配置已更新，请运行 bash nav.sh all'; exit 1; }
fi
if [[ $mode == compare ]]; then
  export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91
  demo=src/small_point_lio/test
  if [[ ! -x "$out/read_scene" || "$demo/read_scene.cpp" -nt "$out/read_scene" ]]; then
    pcl=(/usr/include/pcl-*)
    g++ -std=c++17 -I"${pcl[0]}" -I/usr/include/eigen3 "$demo/read_scene.cpp" -lpcl_io -lpcl_common -o "$out/read_scene"
  fi
  exec python3 "$demo/compare.py" "$out"
fi
if [[ $mode == denoise ]]; then
  export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=90
  exec python3 src/small_point_lio/test/test_denoise.py "$lio"
fi
planner="$out/install/path_planning"
cmp src/path_planning/maps/RMUL2026.pcd "$planner/share/path_planning/maps/RMUL2026.pcd" ||
  { echo '点云缺失或已更新，请运行 bash nav.sh build'; exit 1; }

if [[ -z $DISPLAY ]]; then
  while IFS= read -r entry; do
    case "$entry" in DISPLAY=*|XAUTHORITY=*) export "$entry" ;; esac
  done < <(systemctl --user show-environment 2>/dev/null)
fi
case "$mode" in
  start|check)
    for cfg in path_planning go_go_go; do
      cmp "src/$cfg/config/$cfg.params.yaml" "$out/install/$cfg/share/$cfg/config/$cfg.params.yaml" ||
        { echo '配置已更新，请运行 bash nav.sh all'; exit 1; }
    done
    if [[ $mode == check ]]; then set -- --show-args; fi
    exec ros2 launch nav_bringup start.launch.py "$@" ;;
esac

# 与原工程和硬件话题隔离，批量测试和交互界面也可同时运行。
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87
export RMUL_PLANNER="$planner/lib/path_planning/path_planning_node"
run_test() { python3 src/path_planning/scripts/test_replan.py "$@"; }
case "$mode" in
  control)
    export ROS_DOMAIN_ID=89 RMUL_CONTROL="$out/install/go_go_go/lib/go_go_go/go_go_go_node"
    run_test --control ;;
  sim) run_test --rviz "$@" ;;
  rviz) exec rviz2 -d "$PWD/src/path_planning/config/test_replan.rviz" ;;
  test)
    export ROS_DOMAIN_ID=88
    if (( $# )); then run_test "$@"; else run_test --auto; run_test --match; fi ;;
esac
