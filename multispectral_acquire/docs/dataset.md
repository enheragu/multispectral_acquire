# Dataset format and integrity

What a session folder contains and the rules that keep it consistent: which frames exist, how files reach the disk, and what each sensor stores. The per-folder file contents are listed in [../README.md](../README.md#sensor-specific-storage) and the session files in [../README_session_services.md](../README_session_services.md#session-metadata-files); this file explains why they are the way they are.

## Session folder

```
<dataset_output_path>/mult_<dd-mm-YYYY_HHhMMm>[_CLOCK-INVALID][_<n>]/     (calibration: calib_..., Fisheye: pr_...)
├── session_info.yaml       one entry per recording start: clock, PTP, time domains, versions, launch, rosparam
├── session_summary.yaml    recording intervals, per-folder counts, incomplete frames
├── tf_static.yaml          static transforms seen on /tf_static
├── ouster_metadata.json    sensor metadata exactly as ouster-ros returns it
├── visible/                master camera: <img_name>.png + <img_name>.yaml
├── lwir/ lidar_range/ lidar_reflec/ lidar_signal/ lidar_nearir/
├── lidar_pointcloud/       <img_name>.bin + <img_name>.yaml
├── gnss/ odom/ dht22/      <img_name>.yaml
├── imu_um7/ imu_ouster/    <img_name>.yaml + samples.csv
└── gnss_nmea/              sentences.csv
```

- Every file of a frame, in every folder, is named after the master camera's `img_name`, a 7-digit counter starting at `0000000`. The counter survives a camera node respawn ([camera_drivers.md](camera_drivers.md#self-recovery)).
- The four session files are written by `session_metadata` ([session_services.md](session_services.md)); the sensor folders by the buffer handlers. The `.csv` files are continuous logs, not frames, and do not follow the frame rules below.
- Dot files are never dataset files: `.<name>.<random>.tmp` while a file is being written, `.storage_probe_<node>` of the storage monitor; `session_summary.yaml` counts them separately.

**The folder is never reused.** It is named after the start minute, so a restart within the same minute (a crash and systemd restart, or a quick stop/start) wrote into the previous session's folder and, with `img_name` back at 0, overwrote its frames. `scripts/launch_with_timestamp.sh` appends `_2`, `_3`, … while `<dataset_output_path>/<prefix><session>` exists (the `dataset_output_path` given on the command line is honoured). The `_CLOCK-INVALID` flag, set when test_utils `clock_state.sh` reports an invalid clock (the onboard computer boots at 2024-06-17 when its RTC was reset, until chrony reaches NTP), comes before the suffix. A plain `roslaunch` uses `session_folder` as given and has no such protection.

Before launching, the script also unregisters stale ROS master entries under the rig namespace (`cleanup_stale_nodes.py`): the master keeps the name and URI of nodes that did not shut down cleanly, and when a new process reused such a port, the master's "new node registered with same name" shutdown hit the wrong process. In one acceptance capture this killed `buffer_range_store`, and the whole `lidar_range` folder was lost.

## Frames are complete or absent

A frame exists in the dataset if and only if the master handler (`buffer_visible`, Fisheye `buffer_frontal`) wrote it. Every other storing handler writes its files for that frame if and only if the master did. Inside a recorded stretch a follower may still lack a frame when its sensor had no sample within the window; that is a sensor gap (logged by the handler with counts, reported but not failed by `check_capture.py`), not an inconsistency.

How this was reached:
1. A follower used to check the recording switch when its pairing was decided, up to `max_wait_sec` after the master frame (1.3 s for GNSS/DHT22, 0.5 s plus crop and store for the LiDAR). Around a start, the followers of the frame just before it were stored without its visible image; around a stop, the last visible frames lost their followers. First fix: each pairing request carries the switch state at the moment the master frame arrived.
2. That was not enough: every process receives the switch at its own moment. In a live 300 s capture on the robot (November 2026) the first and last frames still differed per folder: visible 27–329, LWIR with 26 but without 330, `lidar_reflec` without 26, GNSS and odometry without 330.

Design: the master handler is the single source of truth.
- For every master frame it publishes on `~frame_record` (JSON `{img_name, stamp_ns, recorded, reason}`) whether it wrote it. `recorded` is true only if recording was on when the frame arrived and its files were written; `reason` is `written`, `recording_off`, `disk_not_writable`, `write_failed` or `store_backlog`.
- Every other storing handler, including the store handlers behind the LiDAR crop nodes, hands its files for frame `<img_name>` to a `FrameRecordGate`, which writes them as soon as the decision is known, or drops them.
- Decoupled: the master does not know its followers, and no handler needs another's switch timing. A handler without `~frame_record_topic` falls back to the switch state at master arrival.

Test scenario `rec_jitter`: the simulator toggles the switch right after master frames 3, 6, 9, 12, 15 and 18, so every process sees frame and toggle in its own order. Every follower folder holds exactly the visible frames (3 of 3 runs). With the gate disabled the same scenario reproduces the live failure (orphans and missing frames in LWIR, odometry, IMU, GNSS, DHT22 and all LiDAR folders). `check_capture.py` check C10 fails on a follower file without its master frame and on a frame missing at the edge of a recorded stretch.

**Slow master disk.** The master decides only after its PNG is encoded, written and fsynced. Followers originally waited at most 5 s and ignored later decisions, so a disk stall over 5 s, or a deep master backlog, left master frames without their LWIR, LiDAR, GNSS, … files. Now:
- the master announces a frame on `~frame_queued` (`{img_name, stamp_ns}`) as soon as its files are queued, and still decides on `~frame_record` after writing;
- follower files of an announced frame wait up to `~frame_record_queued_wait_sec` (300 s, longer than the master's 100-frame backlog at 1 Hz); those of a frame the master never announced (master not running) `~frame_record_wait_sec` (5 s); at most `~frame_record_max_waiting` (150) frames wait, the oldest is dropped beyond that;
- a timed-out announced frame is reported as a stalled master disk or a dead master.

Deciding at enqueue and correcting failures afterwards was rejected: followers would have to delete files they had already written, on a disk that is failing, and a master that died between enqueue and write would leave orphans. Waiting keeps the rule exact with bounded memory, and `frame_record` keeps its meaning (final decisions only) for its other consumers, such as the GUI's frame counter.

## Writing files

Files used to be written in place (`cv2.imwrite`, `open(..., 'w')`) by the subscriber and pairing threads. An unclean stop or a power loss could leave truncated PNG, bin or yaml files that looked like valid frames, and PNG encoding (~55 ms for the 1600×1200 visible image) and disk time blocked reception.

- **Atomic:** every file is written to a hidden `.<name>.<random>.tmp` next to it, flushed, fsynced (`~fsync_files`, default true) and renamed over the final name. A failed write removes the temp file.
- **Order:** a frame's data file (PNG or bin) is written before its yaml, and the folder is fsynced once after the yaml. A yaml on disk therefore means the frame's files are complete and durable.
- **Off the reception threads:** each handler writes through one store thread (FIFO). At most `~store_backlog_max` (100) frames wait; beyond that frames are dropped, counted and logged (for the master with reason `store_backlog`, so followers drop them too). On shutdown the queue is drained for up to 10 s. The thread gets its own copy of the message header, because a buffered message can be republished (frame_id changed) while it is being written.

Cost of durability, measured in the test container (ext4 on NVMe, November 2026), write + rename without / with fsync of the file and its folder:

| File size | Without fsync | With fsync |
|---|---|---|
| 3.8 MB | 1.8 ms | 6.0 ms |
| 330 kB | 0.7 ms | 2.6 ms |
| 60 kB | 0.1 ms | 2.2 ms |
| 2 kB yaml | 0.05 ms | 2.1 ms |

Encoding the visible PNG takes 54 ms. A rotating disk would add roughly 10–30 ms per fsync (estimate, not measured); with 2–3 fsyncs per handler and frame at 1 Hz that is far within one frame period, and it runs in the store thread.

The CSV logs (IMU samples, NMEA sentences) are flushed every second, fsynced every 10 s (bounding what a power loss can take) and fsynced and closed when recording stops, when the disk becomes not writable and on shutdown. `session_metadata` writes its files the same way (temp file, fsync, rename, folder fsync).

## Disk gate

Handlers used to create their folder with `mkdir(parents=True)` when recording was enabled and to write whatever the disk state. With the data disk not mounted, the mount point is a plain folder of `/`, and a capture silently filled the root filesystem; a read-only or full disk produced a write error per file; and a failed `mkdir` switched recording off for good.

Every storing handler now follows the rig's storage monitor (`~disk_writable_topic`, default `storage_monitor/disk_writable`; contract in [../README_session_services.md](../README_session_services.md#storage-monitor-topic-contract), design in [session_services.md](session_services.md#storage-monitor)):
- While it says false, the store thread writes nothing and creates no folder; skipped frames are counted in a throttled WARN, the CSV logs are closed, and data is still republished (the GUIs keep working). A master frame skipped this way is recorded as `disk_not_writable`, so followers skip it too.
- **Nothing is written before the monitor's first message.** The handlers first assumed the disk writable until then. With the data disk absent at launch and recording already on, or a handler respawning before the monitor's message, they created the whole session path on the root filesystem; once the disk was mounted over it, every write went to a folder that no longer existed on the disk while the monitor reported OK, and the whole session was lost. `~disk_writable_topic: ''` disables the gate for a capture without a monitor.
- The storage folder is checked before every write instead of being remembered, and a handler creates at most the session folder and its own folder: below a dataset root that does not exist (disk not mounted) it creates nothing, like `session_metadata`. A failed `mkdir` is retried with the next frame.
- **CSV logs resume.** A `disk_writable` flap during a recording (a storage probe blocked for more than 10 s on a busy USB disk, or free space crossing `min_free_gb`) used to leave `imu_*/samples.csv` and `gnss_nmea/sentences.csv` closed for the rest of the recording, and later rows were refused without a word. When the disk is writable again and recording is on, the log carries on in the same file (`Resuming <file>`); the switch and gate callbacks are serialized, and a row refused while recording on a writable disk is reported.

Test scenario `disk_gate`: a silent monitor at start, then `disk_writable` flapping between false and true during the recording. No session folder exists while the disk is not writable, only frames of writable periods are written, both changes and the skipped frames are logged, the IMU logs have no rows while not writable and rows again after, and no temp file is left. The silent-monitor start and the second flap each fail on the handler version before the corresponding fix.

## Handler respawn

Every buffer handler and crop node respawns 3 s after it dies. Their state is only in memory, every file is named after the master `img_name`, and the switch and the disk gate are latched, so a respawned handler carries on: the frames that pass while it is down lack its files, all of them while the master handler is down (the followers get no decision). A frame the master had written but whose decision it had not yet published when it died stays master-only: the followers waited for it as a queued frame and drop it after the long wait. The per-session CSV logs are the only state on disk; a row cut short by the kill is removed before the new process appends, so rows stay whole.

Test scenario `respawn`: `buffer_imu_um7`, `buffer_visible` and `pointcloud_crop` are killed with SIGKILL while recording. Each comes back after ~3.5 s, no follower file exists without its master frame, the followers have every master frame away from the kills, and `samples.csv` has one header and complete rows.

## Point clouds

`lidar_pointcloud/<frame>.bin` used to hold `float32` rows from `read_points(skip_nans=True)` while the yaml listed the original field layout. The `uint32` per-point `t`, the `uint16` ring, reflectivity and ambient and the `uint32` range were cast to `float32` (`t` above 2^24 ns loses precision), NaN points were dropped so the organized layout was lost, the file did not match the layout its yaml described, and `read_points` took ~0.5 s per full cloud in Python.

The `.bin` is now the message's `data` buffer verbatim (height × row_step bytes: every field and the padding), as in the ROS2 version. The yaml has `storage: raw_pointcloud2_data`, `num_points`, `data_bytes`, the `fields` layout, `point_step`, `row_step` and `is_bigendian`; `pointcloud_dtype()` in `buffer_handler_node.py` turns it into a numpy dtype (reading snippet in [../README.md](../README.md#sensor-specific-storage)). Readers of the old `float32` files must switch to the yaml layout. Check C11 of `check_capture.py` verifies that the file size equals `data_bytes` and that the file decodes with its yaml.

## GNSS

**No NaN positions.** Without a fix (indoors, start-up) `nmea_navsat_driver` publishes status −1 with NaN latitude, longitude, altitude and covariance, and those NaNs used to be stored as a position. A `NavSatFix` yaml now has `fix_valid`:
- `true` when `status.status >= 0` and latitude and longitude are finite; everything is stored as before, except that a NaN altitude or covariance of a valid fix is left out the same way;
- `false` otherwise: header, `status` and the `sync` block are stored, the position fields are left out. Every frame still says when and in which state the receiver was.

**GNSS time.** The fix is stamped by the host at reception, so nothing related host time to GNSS time, and the raw sentences were not recorded.
- With `~time_reference_topic` (`/time_reference`, `sensor_msgs/TimeReference`) the handler keeps the recent samples and stores the one closest to each fix as `gnss_time: {utc_ns, host_ns, host_minus_gnss_ns, source, sample_minus_fix_ns}`. The store thread waits up to 0.3 s for a sample at or after the fix, because an epoch's time reference can arrive just after its fix.
- `~fix_quality_topic` (any message type; the launch files pass `/gnss/fix_quality` of the NMEA driver) is attached the same way as `fix_quality`.
- `buffer_nmea` (`handler_type: csv_log`) logs every sentence of `/gnss/nmea_sentence` received while recording to `gnss_nmea/sentences.csv`: `header_stamp_ns`, `arrival_ns`, `time_source` and the message fields flattened, with proper CSV quoting. `csv_log` works for any stamped topic. It checks `~message_type` at start-up and, if the type is not installed, logs a WARN and idles (creates nothing), so the rig still runs on a system without `nmea_msgs`.

## IMU

Neither IMU used to be part of the dataset. Two `handler_type: imu` followers run in both rigs:

| Handler | Topic | Rate, stamps | Window | Max wait |
|---|---|---|---|---|
| `buffer_imu_um7` → `imu_um7/` | `/imu/data` | 20 Hz, stamped at reception | 0.1 s | 0.3 s |
| `buffer_imu_ouster` → `imu_ouster/` | `/ouster/imu` | 100 Hz, PTP stamps, ~2 ms lag | 0.05 s | 0.3 s |

- Per frame, `<img_name>.yaml` holds the closest sample (header, orientation, angular velocity, linear acceleration, covariances) and the `sync` block, like the other slow sensors.
- Every sample received while recording is also appended to `samples.csv`: `header_stamp_ns`, `arrival_ns`, `time_source`, `seq`, orientation xyzw, angular velocity xyz, linear acceleration xyz and the three 3×3 covariances. The file is opened in append mode on the first row, so a session recorded in several stretches ends up in one file with one header row. Rows are written only between recording start and stop, under a lock: the data thread used to check the flag, lose the race with the close and reopen the file after the "Closed" log.
- The stored `seq` is the sensor's sequence number (see [pairing.md](pairing.md#provenance)), so per-frame yaml and CSV rows can be matched.

Synthetic check: a per-frame yaml for every visible frame with |delta| ≤ 24 ms (UM7) and ≤ 4.4 ms (Ouster IMU), the closest sample each time; the CSV holds every sample published while recording, with non-decreasing stamps.

## Calibration mode

`launch_with_timestamp.sh multispectral calibration_mode:=true` records a session for the LiDAR/camera calibration, as HITOS does.

**From the web manager** (header button *Mode*, with recording off): it writes the capture mode file and restarts `multispectral_cameras.service` if it is running, which starts `launch_with_timestamp.sh multispectral` with no arguments. The script reads the file (path `$HUSKY_CAPTURE_MODE_FILE`, default `/tmp/husky_capture_mode.env`, emptied at boot so the robot always starts in normal mode): `HUSKY_CALIB=1` adds `calibration_mode:=true`, `HUSKY_CALIB_VISIBLE_HZ=<0.5..5>` adds `output_frame_rate:=<Hz>`. The file is parsed, never sourced: other lines and invalid values are ignored (an invalid `HUSKY_CALIB` means normal mode), and arguments on the command line win (`calibration_mode:=false` forces normal mode). The chosen mode is the `Capture mode:` line of the unit's log.

What calibration mode changes, and why:

- **Folder `calib_<date>`** instead of `mult_<date>`, so calibration and dataset sessions never mix; never reused (`_2`, ...) and `_CLOCK-INVALID` as for `mult_`. `session_info.yaml` starts with `capture_mode: calibration` and the settings used (`calibration`: `lidar_crop`, `visible_hz`, `lidar_store_max_hz`, `lwir_store_max_hz`, `pixels`); other sessions say `capture_mode: normal`.
- **Whole LiDAR.** The crop nodes are not launched; the store handlers take the uncropped `ouster/*_sync` and write the whole cloud (the same lossless `.bin` + yaml as normal mode) and the whole range, reflectivity, signal and near-IR images, so a target outside the camera crop is in the data too. The camera GUI's LiDAR preview shows them uncropped.
- **Paired frames as in normal mode**: same visible trigger, pairing rule, scan offset (still measured over the camera crop box), names and provenance. Calibration and datasets share one time base.
- **Samples between paired frames.** The LWIR (30 Hz) and the LiDAR (10 Hz, the five products of a scan together) also store samples between two paired frames, named after the earlier frame `<img_name>_<n>` (HITOS naming): n counts every sample since the paired one, so it tells how far it is (LiDAR `_5` = 0.5 s). They belong to that frame: written iff it was recorded. Their `sync` block has `role: intermediate`, `frame_name`, `intermediate_index`, `delta_ns` (time after the frame's target) and the sample's own stamp, arrival and time source (LiDAR: scan stamp and offset). They are written when the next frame is paired (recorded or not), from the samples still buffered (3 s LWIR, 2 s LiDAR), so the last frame before the capture stops has none.
- **Storage caps by time**, `calib_lidar_store_max_hz` and `calib_lwir_store_max_hz` (2 Hz, 0 = every sample): only the samples closest to paired time + k / cap are stored (up to half a step before the next paired one). With the visible at 1 Hz that is the paired frame plus the sample closest to the middle of the interval: the LiDAR scan crossing the camera FOV at the half second (phase lock) and the LWIR frame within ±17 ms of it, so the two intermediates are near-pairs too. Every LWIR frame would be 30 near-identical frames per second (9 MB/s, 30 file writes and fsyncs per second from a Python process), every scan 37 MB/s. The cap follows the samples' time, not a 1-in-N count, so a sensor that slows down is stored at its own rate. HITOS stores a sample once 1/cap has passed since the last stored one; with an interval that is not a multiple of the step (31 LWIR frames between two paired ones) that also stores one right before the next paired frame.
- **Visible: no cap.** Every visible frame is a paired frame; a cap would only drop whole frames. Denser paired sets: `output_frame_rate:=2` (the phase-aligned trigger and the Ouster phase lock still meet at .0 and .5 s).
- **Pixels as `.npy`** (`calib_store_raw`, default true; false = PNG): PNG encoding takes ~55 ms per visible frame (above) and the store threads now write several images per second, `np.save` is a copy. The `.npy` header has shape and dtype; the channel order is in the yaml (`image.encoding` of camera frames, `encoding` of LiDAR images, which also say `storage: npy`). `scripts/npy_to_png.py <session>` converts them to the PNG normal mode writes (lossless: each PNG is read back and compared with its array before `--delete-npy` removes the .npy; the yaml then says `storage: png`); it needs numpy and OpenCV, not ROS, so it runs on a copy of the dataset. By hand:
  ```python
  import numpy as np, cv2
  a = np.load('visible/0000012.npy')        # (1200, 1600, 3) uint8, BGR (image.encoding: bgr8)
  cv2.imwrite('0000012.png', a)              # the PNG normal mode writes
  r = np.load('lidar_range/0000012_5.npy')   # (64, 1024) uint16
  ```
- **Everything else as in normal mode**: GNSS, odometry, DHT22 and IMU yaml per paired frame, IMU and NMEA CSV logs, session files. `session_summary.yaml` counts the `<frame>_<n>` files per folder as `intermediates`.
- **Data rate** with the defaults (OS-1-64 at 1024 columns, 48 B per point): visible 5.8 MB/s (.npy), LiDAR cloud 2 × 3.1 MB/s and images 2 × 4 × 131 kB/s, LWIR 2 × 307 kB/s: ~14 MB/s, ~50 GB per hour. Calibration sessions are meant to last minutes.

Calibration mode exists for the Multispectral rig only (`launch_with_timestamp.sh fisheye calibration_mode:=true` refuses to start); the Fisheye rig stores its full cloud anyway. Checked by the `calibration` scenario of `run_sync_tests.py` and `check_capture.py --calibration` (C11 whole clouds, C12 `.npy` files, intermediates and caps). A normal session must have PNG pixels and paired frames only (`check_capture.py` C13): on 2026-11-30 the parameters a calibration launch set were still on the ROS parameter server for the next, normal launch, which then stored `.npy` and intermediates under a `mult_` name with `capture_mode: normal` (session `mult_30-11-2026_18h24m`; convert it with `npy_to_png.py`). The launch now sets those parameters in both modes, and `cleanup_stale_nodes.py` deletes the rig's parameters of the previous launch before each one (the GUI's are kept).
