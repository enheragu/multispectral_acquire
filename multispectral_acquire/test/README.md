# Tests

Everything here runs off the robot: no camera, no LiDAR, no camera SDK. The camera handlers for pylon and Spinnaker are only built where those SDKs are installed; the dummy camera handler, the crop nodes, the messages and all the Python nodes build anywhere (see `CMakeLists.txt`). Every test that needs ROS starts its own private master on a port other than 11311, so it never talks to a running capture.

| Test | What it checks | How to run |
|---|---|---|
| `test_sync_core.py` | Pairing logic of `scripts/buffer_handler_node.py`, no ROS master: bounded wait, time source tracking, raw stamps, crop box and scan offset, lossless clouds, atomic writes, store worker, frame record gate, GNSS yaml, IMU/NMEA CSV logs (disk flap, respawn), storage folder, calibration intermediates and caps, `.npy` pixels | `python3 test/test_sync_core.py` |
| `test_cleanup_stale_nodes.py` | `scripts/cleanup_stale_nodes.py` tells a node from another rig's node with the same base name | `python3 test/test_cleanup_stale_nodes.py` |
| `test_check_capture.py` | `check_capture.py` on small synthetic sessions, no ROS: a slow sensor beyond its bound is a sensor gap only if no closer sample is known (its CSV log, the stored frames), partial LiDAR scans | `python3 test/test_check_capture.py` |
| `test_trigger_aligner.cpp` | `TriggerAligner` (phase-aligned visible trigger), simulated camera incl. clock steps | `catkin_make run_tests_multispectral_acquire_gtest_test_trigger_aligner` |
| `test_timestamp_calibration.cpp` | `TimestampCalibration` (software camera clock calibration): host clock steps, late samples, slope clamp | `catkin_make run_tests_multispectral_acquire_gtest_test_timestamp_calibration` |
| `test_session_folder.sh` | `scripts/launch_with_timestamp.sh`: session folder never reused, `_CLOCK-INVALID`, `calib_` in calibration mode, capture mode file, roslaunch command (stubs, no ROS) | `bash test/test_session_folder.sh` |
| `session_services/` | recording_control, session_metadata, storage_monitor, `session_services.launch` and the version helper, against real mounts (tmpfs, read-only, absent disk) | `test/session_services/run_docker.sh` (see below) |
| `run_sync_tests.py` | End to end: synthetic sensors (`sim_sensors.py`) through the production buffer handler and crop launch files, one scenario per fault (invalid clocks, late streams, LiDAR gaps, recording edges, disk gate, handler respawn, GNSS time, Fisheye, GUI) and the calibration mode; `check_capture.py` on every result | `python3 test/run_sync_tests.py [--only nominal,respawn,...]` |
| `replay_validate.py` / `.sh` | A recorded bag of raw sensor topics replayed through the buffer handlers with simulated time, checked against the bag itself | `test/replay_validate.sh <ws> <bag> [out]` |
| `check_capture.py` | Checks any stored session (synthetic, replayed or real): provenance, complete-or-absent frames, lossless clouds, GNSS/IMU files, calibration sessions (`--calibration`: whole clouds, `.npy`, intermediates, caps), and that a normal session has PNG pixels and paired frames only (C13); prints PASS/FAIL per check. Sensor gaps of slow sensors and up to 1 % partial LiDAR scans are reported, not failed (rules in its docstring) | `python3 test/check_capture.py <session folder> [--calibration]` |
| `test_gui_recording_topic.py` | The GUI back end switches recording only through its rig's `recording_control` service | run by `run_sync_tests.py --only gui_topic` |

`catkin_make run_tests` runs the gtests and the three Python unit tests. The other tests need a built and sourced workspace (`source devel/setup.bash`) with this repository's three packages; `run_sync_tests.py` scenario `gnss_time` also needs `nmea_msgs` (`ros-noetic-nmea-msgs`).

## Session services in Docker

`session_services/run_docker.sh [unittest targets]` runs the session services tests in a network-isolated `ros:noetic-perception` container: this repository read-only, a tmpfs as the data disk, a read-only bind mount and a plain folder as the absent disk, and the host's `git` (the image has none). Each test module starts its own rosmaster.

## Everything in Docker

The image needs no SDK and no network:

```bash
docker run --rm -it --network none -v <repo>:/ws/src/multispectral_acquire:ro \
    ros:noetic-perception bash
# inside: build in a writable copy, then run
mkdir -p /tmp/ws && cp -r /ws/src /tmp/ws/ && cd /tmp/ws && catkin_make && source devel/setup.bash
catkin_make run_tests && catkin_test_results
python3 src/multispectral_acquire/multispectral_acquire/test/run_sync_tests.py
```

`run_sync_tests.py` takes about 15 minutes for all scenarios; its results (session folders, logs, ground truth) stay in `<tmp>/multispectral_acquire_tests/sync` unless `--out` says otherwise.
