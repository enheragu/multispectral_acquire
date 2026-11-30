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
# - Capture mode file (multispectral rig only), written by the web manager's
#   Mode button: $HUSKY_CAPTURE_MODE_FILE, default /tmp/husky_capture_mode.env
#   (emptied at boot: normal mode after a reboot). Lines HUSKY_CALIB=0|1 and
#   HUSKY_CALIB_VISIBLE_HZ=<0.5..5>; HUSKY_CALIB=1 adds calibration_mode:=true
#   output_frame_rate:=<Hz>. Read, never sourced: other lines and invalid
#   values are ignored (an invalid HUSKY_CALIB = normal mode). Arguments on
#   the command line win: calibration_mode:=false forces normal mode,
#   output_frame_rate:=N replaces the file's rate.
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

# Capture mode file (see the header)
MODE_FILE=${HUSKY_CAPTURE_MODE_FILE:-/tmp/husky_capture_mode.env}
if [ "$RIG" = multispectral ]; then
    CLI_CALIB=0; CLI_RATE=0
    for arg in "$@"; do
        case "$arg" in
            calibration_mode:=*) CLI_CALIB=1 ;;
            output_frame_rate:=*) CLI_RATE=1 ;;
        esac
    done
    FILE_CALIB=""; FILE_HZ=""
    if [ -f "$MODE_FILE" ] && [ -r "$MODE_FILE" ]; then
        while IFS= read -r line || [ -n "$line" ]; do
            line=${line%$'\r'}
            case "$line" in
                HUSKY_CALIB=*)
                    v=${line#HUSKY_CALIB=}
                    case "$v" in
                        0|1) FILE_CALIB=$v ;;
                        *) FILE_CALIB=invalid ;;
                    esac ;;
                HUSKY_CALIB_VISIBLE_HZ=*)
                    v=${line#HUSKY_CALIB_VISIBLE_HZ=}
                    if [[ "$v" =~ ^[0-9]+([.][0-9]+)?$ ]] && awk -v h="$v" 'BEGIN { exit !(h >= 0.5 && h <= 5) }'; then
                        FILE_HZ=$v
                    else
                        FILE_HZ=invalid
                    fi ;;
            esac
        done < "$MODE_FILE"
    fi
    if [ $CLI_CALIB = 1 ]; then
        echo "Capture mode: set on the command line${FILE_CALIB:+ ($MODE_FILE not used)}"
    elif [ "$FILE_CALIB" = 1 ]; then
        set -- "$@" calibration_mode:=true
        if [ $CLI_RATE = 1 ]; then
            echo "Capture mode: calibration ($MODE_FILE; visible rate from the command line)"
        elif [ -n "$FILE_HZ" ] && [ "$FILE_HZ" != invalid ]; then
            set -- "$@" output_frame_rate:="$FILE_HZ"
            echo "Capture mode: calibration ($MODE_FILE; visible camera $FILE_HZ Hz)"
        else
            [ "$FILE_HZ" = invalid ] && echo "WARNING: $MODE_FILE: HUSKY_CALIB_VISIBLE_HZ must be 0.5 to 5, ignored"
            echo "Capture mode: calibration ($MODE_FILE; visible camera at the launch file's rate)"
        fi
    elif [ "$FILE_CALIB" = invalid ]; then
        echo "WARNING: $MODE_FILE: HUSKY_CALIB must be 0 or 1, ignored. Capture mode: normal"
    elif [ "$FILE_CALIB" = 0 ]; then
        echo "Capture mode: normal ($MODE_FILE)"
    else
        echo "Capture mode: normal"
    fi
fi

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
