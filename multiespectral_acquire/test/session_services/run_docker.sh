#!/usr/bin/env bash
# Run the session services tests in a network-isolated ROS Noetic container
# (private rosmaster on localhost, nothing reaches the robot or the network).
#
#   run_docker.sh [unittest targets, e.g. test_storage_monitor.TestProbe]
#
# Mounts:  this repo (read-only)
#          /mnt/disk_ok  tmpfs 64 MB         (writable data disk)
#          /mnt/disk_ro  read-only bind      (READ_ONLY)
#          /mnt/disk_none plain folder       (disk not mounted)
#          the host's git (if any, read-only: the image has none)
# Env: IMAGE (default ros:noetic-perception).
set -eu
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=$(git -C "$HERE" rev-parse --show-toplevel 2>/dev/null || (cd "$HERE/../../.." && pwd))
PKG_REL=${HERE#"$REPO"/}
IMAGE=${IMAGE:-ros:noetic-perception}

RO_SRC=$(mktemp -d)
trap 'rm -rf "$RO_SRC"' EXIT
echo "read-only test disk" > "$RO_SRC/README"

args=(--rm --network none
      -v "$REPO:/ws/src/ma:ro"
      --tmpfs /mnt/disk_ok:size=64m
      -v "$RO_SRC:/mnt/disk_ro:ro"
      -e PYTHONDONTWRITEBYTECODE=1)
if [ -x /usr/bin/git ] && [ -d /usr/lib/git-core ]; then
    args+=(-v /usr/bin/git:/usr/bin/git:ro -v /usr/lib/git-core:/usr/lib/git-core:ro)
fi
exec docker run "${args[@]}" "$IMAGE" bash "/ws/src/ma/$PKG_REL/run_in_container.sh" "$@"
