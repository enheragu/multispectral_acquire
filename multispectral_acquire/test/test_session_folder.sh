#!/usr/bin/env bash
# scripts/launch_with_timestamp.sh: session folder name and roslaunch command.
#   test/test_session_folder.sh
# Runs the script with stubbed date (fixed minute), roslaunch (prints its
# arguments), python3 (the stale node cleanup) and clock_state.sh, in a
# temporary dataset root. No ROS needed. Checks: a session folder is never
# reused (_2, _3, ... per rig and per prefix, calib_ in calibration mode),
# _CLOCK-INVALID when the clock is not trustworthy, the launch file and
# arguments given to roslaunch, the capture mode file (HUSKY_CAPTURE_MODE_FILE:
# calib_ and output_frame_rate, invalid values ignored, the command line wins,
# multispectral only), the usage errors.
set -u
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
SCRIPT="$HERE/../scripts/launch_with_timestamp.sh"
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT
mkdir -p "$TMP/bin" "$TMP/data"
cat > "$TMP/bin/date" <<'STUB'
#!/bin/bash
[ "$1" = "+%d-%m-%Y_%Hh%Mm" ] && { echo "27-11-2026_19h00m"; exit 0; }
exec /bin/date "$@"
STUB
cat > "$TMP/bin/roslaunch" <<'STUB'
#!/bin/bash
echo "$*" > "$ROSLAUNCH_ARGS"
for a in "$@"; do case "$a" in session_folder:=*) echo "${a#session_folder:=}";; esac; done
STUB
printf '#!/bin/bash\nexit 0\n' > "$TMP/bin/python3"
printf '#!/bin/bash\necho ${CLOCK:-ntp_synced}\n' > "$TMP/clock_state.sh"
chmod +x "$TMP/bin/"* "$TMP/clock_state.sh"
export ROSLAUNCH_ARGS="$TMP/roslaunch_args"
fails=0
say() {   # say <ok> <text>
    if [ "$1" = 0 ]; then echo "PASS  $2"; else echo "FAIL  $2"; fails=$((fails+1)); fi
}
MODE="$TMP/husky_capture_mode.env"   # absent unless a check writes it
run() {   # run <rig> [args...]: prints the session folder roslaunch got
    PATH="$TMP/bin:$PATH" HUSKY_CLOCK_STATE_SH="$TMP/clock_state.sh" HUSKY_CAPTURE_MODE_FILE="$MODE" \
        bash "$SCRIPT" "$@" dataset_output_path:="$TMP/data" 2>/dev/null | tail -1
}
for s in multispectral:mult_:multispectral_launch.launch fisheye:pr_:fisheye_launch.launch; do
    IFS=: read -r rig prefix launch <<< "$s"
    for want in 27-11-2026_19h00m 27-11-2026_19h00m_2 27-11-2026_19h00m_3; do
        got=$(run "$rig")
        [ "$got" = "$want" ]; say $? "$rig -> $got (expected $want)"
        mkdir -p "$TMP/data/$prefix$got"
    done
    args=$(cat "$ROSLAUNCH_ARGS")
    [ "$args" = "--sigint-timeout 35 multispectral_acquire $launch session_folder:=27-11-2026_19h00m_3 dataset_output_path:=$TMP/data --wait" ]
    say $? "$rig roslaunch arguments: $args"
done
rm -rf "$TMP/data/"*
got=$(CLOCK=invalid run multispectral)
[ "$got" = 27-11-2026_19h00m_CLOCK-INVALID ]; say $? "clock earlier than the last known-good time -> $got"
# calibration mode: calib_<session>, its own never-reuse sequence (mult_ folders
# of the same minute do not count, and calib_ ones do not count for mult_)
rm -rf "$TMP/data/"*
mkdir -p "$TMP/data/mult_27-11-2026_19h00m"
for want in 27-11-2026_19h00m 27-11-2026_19h00m_2; do
    got=$(run multispectral calibration_mode:=true)
    [ "$got" = "$want" ]; say $? "multispectral calibration_mode:=true -> calib_$got (expected calib_$want)"
    mkdir -p "$TMP/data/calib_$got"
done
args=$(cat "$ROSLAUNCH_ARGS")
[ "$args" = "--sigint-timeout 35 multispectral_acquire multispectral_launch.launch session_folder:=27-11-2026_19h00m_2 calibration_mode:=true dataset_output_path:=$TMP/data --wait" ]
say $? "calibration roslaunch arguments: $args"
got=$(run multispectral calibration_mode:=False)
[ "$got" = 27-11-2026_19h00m_2 ]; say $? "calibration_mode:=False -> mult_$got (expected mult_27-11-2026_19h00m_2)"
got=$(CLOCK=invalid run multispectral calibration_mode:=1)
[ "$got" = 27-11-2026_19h00m_CLOCK-INVALID ]; say $? "calibration with an invalid clock -> calib_$got"
# capture mode file (web manager's Mode button)
rm -rf "$TMP/data/"*
A="session_folder:=27-11-2026_19h00m"; D=" dataset_output_path:=$TMP/data"
mode_case() {   # mode_case <file content> <expected prefix> <expected args after A> <text> [run args...]
    local content=$1 prefix=$2 extra=$3 text=$4; shift 4
    printf '%b' "$content" > "$MODE"
    got=$(run multispectral "$@")
    args=$(cat "$ROSLAUNCH_ARGS")
    want="--sigint-timeout 35 multispectral_acquire multispectral_launch.launch $A$extra --wait"
    [ "$got" = 27-11-2026_19h00m ] && [ "$args" = "$want" ] && [ -z "$(ls -A "$TMP/data")" ]
    say $? "mode file: $text -> ${prefix}_$got, $args"
}
mode_case 'HUSKY_CALIB=1\nHUSKY_CALIB_VISIBLE_HZ=2\n' calib "$D calibration_mode:=true output_frame_rate:=2" 'HUSKY_CALIB=1, 2 Hz'
mode_case '# comment\r\nHUSKY_CALIB_VISIBLE_HZ=0.5\r\nHUSKY_CALIB=1' calib "$D calibration_mode:=true output_frame_rate:=0.5" 'CRLF, no final newline, 0.5 Hz'
mode_case 'HUSKY_CALIB=0\nHUSKY_CALIB_VISIBLE_HZ=2\n' mult "$D" 'HUSKY_CALIB=0'
for bad in 'HUSKY_CALIB=yes' 'HUSKY_CALIB=1; touch $TMP/pwned' 'HUSKY_CALIB=$(touch $TMP/pwned)' 'HUSKY_CALIB= 1' 'export HUSKY_CALIB=1'; do
    mode_case "$bad\nHUSKY_CALIB_VISIBLE_HZ=2\n" mult "$D" "invalid '$bad' (normal)"
done
for bad in 10 0 0.4 abc '1;reboot' '$(touch $TMP/pwned)' -1 '2 '; do
    mode_case "HUSKY_CALIB=1\nHUSKY_CALIB_VISIBLE_HZ=$bad\n" calib "$D calibration_mode:=true" "HUSKY_CALIB=1, invalid rate '$bad' (launch default)"
done
[ ! -e "$TMP/pwned" ]; say $? "mode file never executed"
mode_case 'HUSKY_CALIB=1\nHUSKY_CALIB_VISIBLE_HZ=2\n' mult " calibration_mode:=false$D" 'calibration_mode:=false on the command line wins' calibration_mode:=false
mode_case 'HUSKY_CALIB=1\nHUSKY_CALIB_VISIBLE_HZ=2\n' calib " output_frame_rate:=3$D calibration_mode:=true" 'output_frame_rate:=3 on the command line wins' output_frame_rate:=3
mode_case 'HUSKY_CALIB=0\n' calib " calibration_mode:=true$D" 'calibration_mode:=true on the command line wins' calibration_mode:=true
printf 'HUSKY_CALIB=1\nHUSKY_CALIB_VISIBLE_HZ=2\n' > "$MODE"
mkdir -p "$TMP/data/calib_27-11-2026_19h00m"
got=$(run multispectral)
[ "$got" = 27-11-2026_19h00m_2 ]; say $? "mode file: calib_ never-reuse sequence -> calib_$got"
got=$(run fisheye)
args=$(cat "$ROSLAUNCH_ARGS")
[ "$args" = "--sigint-timeout 35 multispectral_acquire fisheye_launch.launch $A$D --wait" ]
say $? "mode file ignored by the fisheye rig: $args"
log=$(PATH="$TMP/bin:$PATH" HUSKY_CLOCK_STATE_SH="$TMP/clock_state.sh" HUSKY_CAPTURE_MODE_FILE="$MODE" \
      bash "$SCRIPT" multispectral dataset_output_path:="$TMP/data" 2>&1)
echo "$log" | grep -q "^Capture mode: calibration ($MODE; visible camera 2 Hz)$"; say $? "mode logged"
rm -f "$MODE"
PATH="$TMP/bin:$PATH" bash "$SCRIPT" fisheye calibration_mode:=true >/dev/null 2>&1
[ $? = 2 ]; say $? "fisheye calibration_mode:=true: error (exit 2), calibration mode is multispectral only"
PATH="$TMP/bin:$PATH" bash "$SCRIPT" multispectral calibration_mode:=yes >/dev/null 2>&1
[ $? = 2 ]; say $? "calibration_mode:=yes: error (exit 2)"
PATH="$TMP/bin:$PATH" bash "$SCRIPT" >/dev/null 2>&1
[ $? = 2 ]; say $? "no rig: usage error (exit 2)"
[ $fails -eq 0 ] && echo "RESULT: PASS" || echo "RESULT: FAIL ($fails)"
exit $fails
