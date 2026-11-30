#!/usr/bin/env bash
# Bag replay validation of the Multiespectral buffer handlers on a PRIVATE master.
#   replay_validate.sh <workspace> <bag> [out_dir] [port]
# e.g. replay_validate.sh ~/catkin_ws ~/bags/raw_sensors.bag
# Sources <workspace>/devel/setup.bash and runs replay_validate.py (see its --help).
set -eu
WS=${1:?usage: $0 <workspace> <bag> [out_dir] [port]}
BAG=${2:?usage: $0 <workspace> <bag> [out_dir] [port]}
OUT=${3:-${TMPDIR:-/tmp}/multiespectral_acquire_tests/replay_$(date +%Y%m%d_%H%M%S)}
PORT=${4:-11413}
[ "$PORT" = 11311 ] && { echo "refusing to use port 11311 (main master)"; exit 1; }
set +u
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1090
source "$WS/devel/setup.bash"
set -u
export ROS_MASTER_URI=http://localhost:$PORT ROS_HOSTNAME=localhost
mkdir -p "$(dirname "${OUT%/}")"
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
python3 "$HERE/replay_validate.py" --bag "$BAG" --out "$OUT" --port "$PORT" 2>&1 | tee "${OUT%/}.log"
exit "${PIPESTATUS[0]}"
