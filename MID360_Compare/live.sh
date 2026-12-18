#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
case "${PROFILE:-rmul}" in
 rmul) out="$HOME/rmul_nav_2027_build"; repo=../RMUL_nav_2027 ;;
 nav) out="$HOME/nav2027_build"; repo=../Nav-2027 ;;
 *) echo 'PROFILE=rmul 或 PROFILE=nav'; exit 2 ;;
esac
source "$out/install/local_setup.bash"
for pkg in livox_ros_driver2 small_point_lio; do
  [[ $(ros2 pkg prefix "$pkg") == "$out/install/$pkg" ]] || { echo "请先编译 $repo"; exit 1; }
done
cmp "$repo/src/small_point_lio/config/mid360.yaml" "$out/install/small_point_lio/share/small_point_lio/config/mid360.yaml" || { echo "请先在 $repo 运行 bash nav.sh all"; exit 1; }
if [[ " $* " != *" --external "* ]]; then
  export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=92
  export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/local.xml"
fi
exec python3 live.py "$out/install" "$@"
