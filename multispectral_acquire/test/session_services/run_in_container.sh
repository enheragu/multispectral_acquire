#!/usr/bin/env bash
# Inside the test container (see run_docker.sh): ROS environment, the
# "disk not mounted" folder, then every test module in its own process
# (each starts its own private rosmaster).
set -u
source /opt/ros/noetic/setup.bash
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
PKG=$(cd "$HERE/../.." && pwd)
export ROS_PACKAGE_PATH=$PKG:$ROS_PACKAGE_PATH
export PYTHONPATH=$PKG/src:$PYTHONPATH   # what catkin_python_setup() provides in a workspace
export ROS_HOME=$(mktemp -d)
mkdir -p /mnt/disk_none
cd "$HERE"
if [ $# -gt 0 ]; then
    exec python3 -W ignore::ResourceWarning -m unittest -v "$@"
fi
rc=0
for t in test_*.py; do
    echo "===== $t"
    python3 -W ignore::ResourceWarning -m unittest -v "${t%.py}" || rc=1
done
echo "===== overall: $([ $rc = 0 ] && echo PASS || echo FAIL)"
exit $rc
