#!/bin/bash
# Launch one capture rig in a new session folder named after the start time.
#
#   launch_with_timestamp.sh multispectral|fisheye [name:=value ...]
#
# The extra arguments go to roslaunch (e.g. dataset_output_path:=/data/x).
# Session folder: <dataset_output_path>/<prefix>_<dd-mm-YYYY_HHhMMm>, prefix
# mult (multispectral_launch.launch), calib (the same with
# calibration_mode:=true, see the launch file) or pr (fisheye_launch.launch).
#
# - Never an existing folder: a restart within the same minute would write into
#   the previous session and overwrite its frames, so _2, _3, ... is appended.
# - _CLOCK-INVALID is appended when test_utils' clock_state.sh says the clock
#   is earlier than the last time it was known good (the OBC's RTC is reset by
#   a power loss), so a mis-dated session is visible in its name.
# - Stale ROS master registrations of the rig are removed first
#   (cleanup_stale_nodes.py).
# - roslaunch is exec'd: systemd signals it directly (KillSignal=SIGINT), so it
#   stops the nodes cleanly and the buffer handlers flush their files.
#   --sigint-timeout 35: roslaunch escalates to SIGTERM 15 s after SIGINT by
#   default, which can cut a buffer handler's drain (up to 10 s) or the
#   session summary; 35 s (+2 s SIGTERM) stays within the units'
#   TimeoutStopSec=45.

case "${1:-}" in
    multispectral) LAUNCH=multispectral_launch.launch; PREFIX=mult; NS=/Multispectral ;;
    fisheye)        LAUNCH=fisheye_launch.launch;        PREFIX=pr;   NS=/Fisheye ;;
    *) echo "usage: $(basename "$0") multispectral|fisheye [name:=value ...]" >&2; exit 2 ;;
esac
RIG=$1
shift

# calibration_mode:=true -> calib_ folder (the launch file names it the same way)
for arg in "$@"; do
    case "$arg" in
        calibration_mode:=*)
            case "$(echo "${arg#calibration_mode:=}" | tr '[:upper:]' '[:lower:]')" in
                true|1)
                    if [ "$RIG" != multispectral ]; then
                        echo "calibration_mode exists for the multispectral rig only" >&2; exit 2
                    fi
                    PREFIX=calib ;;
                false|0) ;;
                *) echo "calibration_mode must be true or false: $arg" >&2; exit 2 ;;
            esac ;;
    esac
done

SESSION_FOLDER=$(date +'%d-%m-%Y_%Hh%Mm')

# HUSKY_SETUP_SCRIPT_PATH: test_utils' scripts folder, exported by husky_setup.sh
CLOCK_STATE_SH=${HUSKY_CLOCK_STATE_SH:-${HUSKY_SETUP_SCRIPT_PATH:-/home/administrator/eeha/test_utils/scripts}/ptp/clock_state.sh}
if [ -x "$CLOCK_STATE_SH" ]; then
    CLOCK_STATE=$("$CLOCK_STATE_SH")
else
    CLOCK_STATE=unknown
    echo "WARNING: $CLOCK_STATE_SH not found: the system clock was not checked."
fi
case "$CLOCK_STATE" in
    invalid)
        SESSION_FOLDER="${SESSION_FOLDER}_CLOCK-INVALID"
        echo "WARNING: system clock is $(date -Is), earlier than the last known-good time. Session folder flagged as CLOCK-INVALID." ;;
    rtc_plausible|unknown)
        echo "WARNING: NTP not synchronised; session date/time comes from the RTC only." ;;
esac

# dataset_output_path: the launch file's default, or the one given on the command line
DATASET_ROOT=/media/administrator/data/images_eeha
for arg in "$@"; do
    case "$arg" in
        dataset_output_path:=*) DATASET_ROOT="${arg#dataset_output_path:=}" ;;
    esac
done
BASE_SESSION_FOLDER="$SESSION_FOLDER"
N=2
while [ -e "$DATASET_ROOT/${PREFIX}_$SESSION_FOLDER" ]; do
    SESSION_FOLDER="${BASE_SESSION_FOLDER}_$N"
    N=$((N + 1))
done
if [ "$SESSION_FOLDER" != "$BASE_SESSION_FOLDER" ]; then
    echo "NOTE: $DATASET_ROOT/${PREFIX}_$BASE_SESSION_FOLDER already exists, using $SESSION_FOLDER"
fi

echo "Launching $RIG acquisition system..."
echo "Session folder: $SESSION_FOLDER"
echo ""

# Purge stale master registrations left by unclean stops: otherwise the master
# can shut down the wrong node when a new one reuses a dead node's port.
python3 "$(dirname "${BASH_SOURCE[0]}")/cleanup_stale_nodes.py" "$NS" || true

exec roslaunch --sigint-timeout 35 multispectral_acquire "$LAUNCH" \
    session_folder:="$SESSION_FOLDER" \
    "$@" --wait
