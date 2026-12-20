#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
out="$HOME/rmul_fixed_build"
source /opt/ros/humble/setup.bash
if [[ $1 == build ]]; then
  export CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2
  exec colcon --log-base "$out/log" build --base-paths go_go_go path_planning --build-base "$out/build" --install-base "$out/install" --executor sequential
fi
source "$HOME/rmul_nav_2027_build/install/local_setup.bash"
source "$out/install/local_setup.bash"
[[ $(ros2 pkg prefix path_planning) == "$out/install/path_planning" ]] || exit 1
[[ $(ros2 pkg prefix go_go_go) == "$out/install/go_go_go" ]] || exit 1
# Capture the receiver domain before isolating navigation and all raw MPC topics.
export AUTOAIM_DOMAIN_ID="${AUTOAIM_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}"
export AUTOAIM_LOCALHOST_ONLY="${AUTOAIM_LOCALHOST_ONLY:-${ROS_LOCALHOST_ONLY:-0}}"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=94
if [[ ${FIELD_FIXTURE:-0} == 1 ]]; then export ROS_DOMAIN_ID=96; fi
case "$1" in
  forward5) shift; exec python3 -u forward5.py "$@" ;;
  mapping|save) exec python3 -u field.py "$@" ;;
  field_test) export ROS_DOMAIN_ID=96 FIELD_FIXTURE=1; shift; exec python3 -u field_test.py "$@" ;;
esac
if [[ $1 == test ]]; then
  export ROS_DOMAIN_ID=95
  python3 test_relay.py
  python3 test_usb.py
  python3 test_guard.py
fi
exec python3 -u trial.py "$@"
