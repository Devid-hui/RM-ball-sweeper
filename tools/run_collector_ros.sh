#!/usr/bin/env bash
set -eo pipefail

project_dir=$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)
ros_setup=${BALL_COLLECTOR_ROS_SETUP:-/opt/ros/${ROS_DISTRO:-lyrical}/setup.bash}
if [[ ! -r "$ros_setup" ]]; then
    printf 'Cannot read ROS 2 setup: %s\n' "$ros_setup" >&2
    exit 1
fi
source "$ros_setup"

collector_home=$HOME
if [[ -n ${SUDO_USER:-} ]]; then
    collector_home=$(getent passwd "$SUDO_USER" | cut -d: -f6)
fi
collector_python=${BALL_COLLECTOR_PYTHON:-"$collector_home/.venvs/ball-yolo-bench/bin/python3"}
build_dir=${BALL_COLLECTOR_BUILD_DIR:-"$project_dir/build-hik"}
export PYTHONPATH="$build_dir:$project_dir:$project_dir/build-keyboard-c26${PYTHONPATH:+:$PYTHONPATH}"
export LD_LIBRARY_PATH="$project_dir/io/hikrobot/lib/arm64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONDONTWRITEBYTECODE=1

system_sites=$(/usr/bin/python3 -c 'import os, site; print(os.pathsep.join(site.getsitepackages()))')
cd "$project_dir"
exec "$collector_python" -c '
import os
import runpy
import sys

system_sites = sys.argv.pop(1).split(os.pathsep)
sys.path.extend(path for path in system_sites if path and path not in sys.path)
sys.argv.insert(1, "--ros-debug")
runpy.run_module("tasks.ball_collect.run", run_name="__main__", alter_sys=True)
' "$system_sites" "$@"
