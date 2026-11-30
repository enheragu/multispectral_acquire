# multispectral_acquire

Generic ROS package for synchronized multi-sensor data acquisition: camera drivers, timestamp calibration, buffer-based synchronization and disk storage.

The package is **hardware-agnostic**: any combination of cameras and sensors can be configured through launch files. Two example configurations are provided:

| Configuration | Master | Followers | LiDAR pipeline |
|---|---|---|---|
| **Multispectral** | Basler RGB (1 Hz) | FLIR LWIR (PTP), Ouster (cropped), GNSS, odometry, IMUs, DHT22 | Two stages: sync → FOV crop → store |
| **Fisheye** | Basler frontal (1 Hz) | Basler rear (4 Hz), Ouster (whole cloud), GNSS, odometry, IMUs | Direct: sync → store |

## Driver Architecture (two-layer design)

The C++ code is split into two layers so the core logic is **completely ROS-independent**:

```
src/
├── camera_handler_node.cpp          ← ROS1 thin layer (pub/sub, timers, params)
├── image_crop_node.cpp
├── pointcloud_crop_node.cpp
├── core/                            ← Layer 1: no ROS dependencies
│   ├── camera_drivers/
│   │   ├── camera_adapter.h/.cpp    ← Abstract base + free-function API
│   │   ├── basler_adapter.cpp       ← Pylon SDK implementation
│   │   ├── flir_adapter.cpp         ← Spinnaker SDK implementation
│   │   └── dummy_adapter.cpp        ← Test stub (no hardware)
│   └── utils/
│       ├── logging_utils.h          ← Abstract Logger interface
│       ├── image_metadata.h/.cpp    ← ImageMetadata struct + YAML serialization
│       ├── timestamp_calibration.h  ← software calibration of a camera clock to host time
│       └── trigger_aligner.h        ← phase-aligned trigger planner
├── ros_utils/
│   ├── ros_logger.h                 ← RosLogger : Logger → ROS_INFO/WARN/etc.
│   └── package_version.h            ← version line of the running package
└── multispectral_acquire/          ← Python package shared by the scripts (no ROS nodes)
    ├── version_info.py              ← version, path and git state of a package
    ├── storage.py                   ← atomic durable writes, mount table
    └── lidar_scan.py                ← LiDAR crop box, sweep-centre offset
```

**Key design decisions:**

- **Compile-time vendor selection**: CMake links exactly one of `basler_adapter.cpp`, `flir_adapter.cpp`, or `dummy_adapter.cpp` per executable. Each provides the same free-function set (`initCamera()`, `acquireImage()`, `beginAcquisition()`, etc.). The Basler and FLIR handlers are built only where their SDK is installed; everything else builds anywhere.
- **`Logger` abstraction**: `core/utils/logging_utils.h` defines a pure-virtual `Logger` class. The ROS layer injects a `RosLogger` via `CameraAdapter::setLogger()`; the adapter functions send their errors and warnings through it (`adapterLog()`), so they reach `/rosout` at their level. The core never includes any ROS header.
- **`ImageMetadata` bridge**: a plain C++ struct that carries timestamps, exposure, gain, etc. It has a `ROSTimeNowCallback` slot so the ROS layer can inject `ros::Time::now()` without the core depending on ROS.
- **`CameraHandlerNode`** inherits `CameraAdapter` and adds only ROS plumbing: parameter reads, `image_transport` publishers, a `ros::Timer` callback that calls `grabImage()` and publishes.

**Migration path (ROS1 → ROS2):** only `camera_handler_node.cpp` and `ros_logger.h` need to be rewritten. The entire `core/` layer remains unchanged.

## Nodes

### C++ Camera Drivers

| Executable | Source | Camera | SDK |
|------------|--------|--------|-----|
| `basler_camera_handler` | `src/core/camera_drivers/basler_adapter.cpp` | Basler acA1600-60gc (RGB) | Pylon |
| `flir_camera_handler` | `src/core/camera_drivers/flir_adapter.cpp` | FLIR A68 (LWIR thermal) | Spinnaker |
| `dummy_camera_handler` | `src/core/camera_drivers/dummy_adapter.cpp` | Test pattern | — |

Each driver publishes `ImageWithMetadata` (`image` + `metadata` with hardware timestamp, exposure, gain, etc.) at a configurable frame rate via software trigger. After the camera init it sets `~device/{model,serial,firmware,sdk}` (camera identity and SDK version, collected by the session metadata node, see [README_session_services.md](README_session_services.md)).

### C++ Crop Nodes

| Executable | Purpose |
|------------|---------|
| `pointcloud_crop_node` | Crops 3D point cloud by configurable FOV (angular or pixel-based) |
| `image_crop_node` | Crops the LiDAR 2D images (range, reflec, signal, nearir) by FOV |

### Python nodes and tools

| Script | Purpose |
|--------|---------|
| `buffer_handler_node.py` | Pairs one stream with the master camera and stores it (below) |
| `recording_control_node.py` | The rig's recording switch: only publisher of `/<rig>/recording_enabled`, service `~set_recording` ([README_session_services.md](README_session_services.md)) |
| `session_metadata_node.py` | Session files (`session_info.yaml`, `session_summary.yaml`, `tf_static.yaml`, `ouster_metadata.json`) and the software/device versions ([README_session_services.md](README_session_services.md)) |
| `storage_monitor_node.py` | Dataset disk health, `disk_writable` gate of the buffer handlers ([README_session_services.md](README_session_services.md)) |
| `cleanup_stale_nodes.py` | Run before each capture launch: removes stale ROS master registrations under the rig namespace and deletes the rig's parameters of the previous launch (the GUI's are kept), so no setting of one launch leaks into the next ([docs/dataset.md](docs/dataset.md#session-folder)) |
| `launch_with_timestamp.sh` | `launch_with_timestamp.sh multispectral\|fisheye [name:=value ...]`: starts a rig in a new session folder named after the start time (never reused, `_CLOCK-INVALID` when the clock is not trustworthy; `calib_` instead of `mult_` with `calibration_mode:=true`, or with `HUSKY_CALIB=1` in the [capture mode file](docs/dataset.md#calibration-mode) the web manager writes) |
| `npy_to_png.py` | `npy_to_png.py <session> [--delete-npy] [--jobs N] [--dry-run]`: converts the `.npy` pixels of a calibration session to the PNG of normal mode, losslessly (each PNG is read back and compared before a `.npy` is deleted); needs numpy and OpenCV, not ROS ([docs/dataset.md](docs/dataset.md#calibration-mode)) |

### Python Buffer Handler

`scripts/buffer_handler_node.py` is generic and type-agnostic (`rospy.AnyMsg`). `~handler_type` selects how a message is stored (`image` = ImageWithMetadata PNG + YAML, `simple_image`, `pointcloud`, `imu`, anything else = YAML of the message) or, with `ouster_scan`, the LiDAR scan handler described below.

Modes:
1. **store_all** (no `~main_topic`): republishes and stores every incoming message: the master camera, and the store handlers behind the LiDAR crop nodes.
2. **follower** (with `~main_topic`): pairs the follower stream with each master frame.

#### Pairing rule (followers)

- **Target** of a master frame = master `header.stamp` (exposure start) + master `exposure_time` / 2, for every follower.
- **Bounded wait**: the pairing is decided once the follower buffer holds a sample at or after the target (samples arrive in time order, so nothing later can be closer), at the latest `~max_wait_sec` after the master frame arrived. The closest sample is paired if `|sample time - target| <= window`, otherwise the frame gets no file of that follower (the reason is logged, throttled with counts).
- A sample is paired by its stamp, except: a camera follower whose stamp is its exposure start can be paired at its own mid-exposure (`~sample_exposure_centre`, used for the Fisheye rear Basler), `~sample_time_offset_sec` adds a constant, and LiDAR clouds use the scan-center offset (below). The LWIR is paired by its stamp (the A68 reports no real exposure).
- The follower buffer keeps `~buffer_window_sec` (3 s) of samples by arrival time, at least the last two, at most `~buffer_max_size`.
- **Frames are complete or absent.** The master handler (the camera every file is named after) decides which frames belong to the recording: for every master frame it publishes on `~frame_record` (`std_msgs/String`, JSON `{img_name, stamp_ns, recorded, reason}`) whether it wrote it (recording on when the frame arrived, disk writable, files written). Every other storing handler has `~frame_record_topic` (`buffer_visible/frame_record`, Fisheye `buffer_frontal/frame_record`) and writes a frame's files iff the master wrote that frame. So it does not matter in which order the recording switch reaches the processes. The master decides only after writing, so a slow disk delays the decision: when it accepts a frame it announces it at once on `~frame_queued` (JSON `{img_name, stamp_ns}`), and the files of an announced frame wait for the decision up to `~frame_record_queued_wait_sec` (300 s), those of a frame the master never announced (master not running) `~frame_record_wait_sec` (5 s); at most `~frame_record_max_waiting` (150) frames wait. Without a decision in time the handler writes nothing for that frame. The IMU and NMEA CSV logs (not frames) follow each handler's own switch.
- Every 60 s each follower logs how many frames it paired and the median/max `|delta|`.

#### Time source

Samples are paired by `header.stamp` while it is plausible, i.e. within `~stamp_tolerance_sec` (1 s) of the host clock at reception (offsets well below that but above the pairing window are not caught, see [docs/pairing.md](docs/pairing.md#time-source-header-stamp-or-arrival-time)); otherwise by arrival time minus `~arrival_latency_sec`, with the window `~max_time_diff_arrival`. The state changes after `~time_source_switch_count` (3) consecutive samples disagree. Every change is a WARN (throttled), the current state is published latched as `std_msgs/String` `header`/`arrival` on `~time_source` (e.g. `/Multispectral/buffer_lwir/time_source`, shown by the web manager) and every stored yaml says `time_source:`. The same check is applied to the master stamps (`master_time_source`). Under `use_sim_time` (bag replay with `rosbag play --clock`) the recorded reception time is used.

#### LiDAR (`handler_type: ouster_scan`, `buffer_ouster_sync`)

One handler pairs all five Ouster products (cloud, range/reflec/signal/nearir images) as one unit, so every stored `lidar_*` file of a frame comes from the same scan:
- products are grouped into scans by `header.stamp` (the driver stamps them all with the scan start);
- scan pairing time = scan stamp + scan-center offset: `(t_min + t_max) / 2` of the cloud's per-point `t` over the returns inside the camera crop box (the box the crop nodes cut, from the same `fov_*` parameters), i.e. when the sweep crossed the camera FOV; images use their scan's cloud offset;
- the chosen scan's products are republished on `ouster/*_sync` (frame_id = master img_name), crop nodes cut them, `buffer_*_store` stores them with the provenance of `buffer_ouster_sync/sync_info`. A product still missing `~scan_complete_wait_sec` after the scan's first product is left out (`products_missing`), never taken from another scan. A crop box on the scan seam is reported once.
- window 0.06 s with valid stamps (scan times are 100 ms apart), 0.3 s in arrival mode.

The Fisheye rig pairs its full cloud with the generic handler and `~lidar_scan_offset: true` (offset over the whole cloud, ~50 ms).

#### Stored provenance (`sync:` block in every yaml)

| Key | Meaning |
|-----|---------|
| `role` | `master`, `follower`, or `store` without upstream info (`status: sync_info_missing`) |
| `master_img_name` | dataset frame (file base name) |
| `target_ns` | master stamp + master exposure/2 |
| `matched_stamp_ns`, `delta_ns` | pairing time of this sample and `matched - target` (master: target, 0) |
| `header_stamp_ns`, `arrival_ns` | raw `header.stamp` and host time at reception |
| `time_source`, `master_time_source` | `header` or `arrival` |
| `time_domain`, `master_time_domain` | camera `~time_domain` (`ptp_utc`, `sw_calibrated`, ..., `unknown`) |
| `master_stamp_ns`, `master_exposure_ns` | master frame |
| `max_time_diff_ns`, `resolved_by`, `wait_ms` | window used; `bracketed` or `timeout`; wait after the master frame arrived |
| `sensor_frame_id` | the sensor's own `header.frame_id` (directly stored files also keep their own `header.frame_id`/`seq`) |
| `sample_offset_ns`, `sample_offset_source` | camera follower paired at its own mid-exposure (`own_exposure`) and/or a constant |
| LiDAR only: `scan_stamp_ns`, `scan_offset_ns` (+`scan_offset_source`: offset the pairing used), `scan_offset_measured_ns` (this scan's own), `fov_t_min_ns`, `fov_t_max_ns`, `fov_points`, `products`, `products_missing`, `stamp_mismatch_ns` | scan used and how its pairing time was obtained |
| Calibration intermediates only: `role: intermediate`, `frame_name`, `intermediate_index` | file `<master_img_name>_<n>`, a sample between two paired ones; `delta_ns` = its time after the frame's target ([calibration mode](docs/dataset.md#calibration-mode)) |

`img_pair_name` of camera yaml files = master img_name (the paired LWIR/rear image keeps its own counter in `img_name`).

#### Writing to disk

- **Atomic and durable:** every file is written to a hidden temp file next to it (`.<name>.<random>.tmp`), fsynced (`~fsync_files`, default true) and renamed; a frame's data file (PNG/bin) is written before its yaml and the folder is fsynced once per frame. A yaml on disk therefore means the frame's files are complete (costs: [docs/dataset.md](docs/dataset.md#writing-files)).
- **Off the reception threads:** each handler writes in its own store thread (FIFO, at most `~store_backlog_max` = 100 frames queued, beyond that frames are dropped and counted) and finishes the queue (up to 10 s) on shutdown.
- **Disk gate:** writes follow the rig's storage monitor (`~disk_writable_topic`, default `storage_monitor/disk_writable`, see [README_session_services.md](README_session_services.md)). While it says false, and until its first message, nothing is written and no folder is created (an unmounted disk is a plain folder of `/`); skipped frames are counted in a throttled WARN, and data is still republished. `~disk_writable_topic: ''` disables the gate (a capture without a storage monitor). The storage folder is checked before every write, and a handler creates at most the session folder and its own folder: below a dataset root that does not exist (data disk not mounted) it creates nothing.

#### Sensor-specific storage

- **LiDAR clouds** (`handler_type: pointcloud`): `<frame>.bin` is the `PointCloud2.data` buffer verbatim (every field: x, y, z, intensity, per-point `t`, reflectivity, ring, ambient, range, padding), `<frame>.yaml` has `storage: raw_pointcloud2_data`, `fields` (name/offset/datatype/count), `point_step`, `row_step`, `width`, `height`, `num_points`, `data_bytes`, `is_bigendian`. Reading it back:
  ```python
  y = yaml.safe_load(open('0000012.yaml'))
  T = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}
  dt = np.dtype({'names': [f['name'] for f in y['fields']], 'offsets': [f['offset'] for f in y['fields']],
                 'formats': [('>' if y['is_bigendian'] else '<') + T[f['datatype']] for f in y['fields']],
                 'itemsize': y['point_step']})
  pts = np.fromfile('0000012.bin', dtype=dt).reshape(y['height'], y['width'])   # pts['t'], pts['range'], ...
  ```
  (`pointcloud_dtype()` in `buffer_handler_node.py` does the same.) Sessions recorded before version 0.9.0 stored float32 rows of `read_points` instead ([docs/dataset.md](docs/dataset.md#point-clouds)).
- **GNSS** (`sensor_msgs/NavSatFix`): `fix_valid: true` and the position when `status >= 0` and latitude/longitude are finite; otherwise `fix_valid: false` with header, status and `sync` only (no NaN position fields). With `~time_reference_topic` (`/time_reference`, `sensor_msgs/TimeReference`) the closest sample is stored as `gnss_time: {utc_ns, host_ns, host_minus_gnss_ns, source, sample_minus_fix_ns}`; with `~fix_quality_topic` (any message; the launch files pass `/gnss/fix_quality`, `''` = off) as `fix_quality`.
- **CSV logger** (`handler_type: csv_log`): every message of `~data_topic` received while recording in `<output_path>/<~csv_name>`: `header_stamp_ns, arrival_ns, time_source` and the message fields flattened (lists as JSON). Used for the raw NMEA sentences (`buffer_nmea`: `/gnss/nmea_sentence`, `nmea_msgs/Sentence` -> `gnss_nmea/sentences.csv`). If `~message_type` is not installed it logs a WARN and idles.
- **IMU** (`handler_type: imu`, `imu_um7/`, `imu_ouster/`): per-frame yaml of the closest sample plus `samples.csv` with every sample received while recording (`header_stamp_ns, arrival_ns, time_source, seq`, orientation, angular velocity, linear acceleration, the three covariances). Appended across recording stretches of a session (rows only between start and stop), flushed every second, fsynced and closed when recording stops, when the disk becomes not writable and on shutdown. When the disk is writable again during a recording, the log carries on in the same file (`Resuming <file>`).

#### Calibration mode

Set by `multispectral_launch.launch calibration_mode:=true` ([docs/dataset.md](docs/dataset.md#calibration-mode)); every parameter below is set only in that mode:
- `~calibration_mode` (follower, `ouster_scan`): the samples between two paired ones are stored too, as `<frame>_<n>` (frame = the earlier paired one, n = index among all samples since it), when the next frame is paired. `~store_max_hz` caps them by time: only the samples closest to paired time + k / cap are kept (0 = all). The `ouster_scan` handler publishes such scans to the store handlers with all five products.
- `~store_raw`: pixels as `.npy` (`np.save`) instead of PNG; the yaml records the encoding (`image:` block of camera frames, `storage: npy` of LiDAR images).
- `~sync_topic`: republish topic (default `<data_topic>_sync`); the LiDAR store handlers, which then take the uncropped `ouster/*_sync`, keep the normal-mode names so the GUI preview still works.

#### Recording control

Each rig has its own switch, `~recording_control_topic`: `/Multispectral/recording_enabled` and `/Fisheye/recording_enabled` (`std_msgs/Bool`, latched). Its only publisher is the rig's `recording_control` node; clients switch recording through its service `/<rig>/recording_control/set_recording` (`std_srvs/SetBool`) and must never publish on the topic (contract in [README_session_services.md](README_session_services.md#recording-switch-contract)).

#### Tests

All tests run off the robot (no camera SDK needed); see [test/README.md](test/README.md).

## Timestamp Synchronization

All sensors synchronize to the **visible camera (Basler)** as main reference. The sync point accounts for exposure:

$$t_{sync} = t_{camera} + \frac{t_{exposure}}{2}$$

### PTP Mode (preferred)

When a camera supports IEEE 1588 PTP and a PTP grandmaster is running on the network, the camera's hardware clock is synchronized directly. Timestamps are then in the time domain of the host, with no software correction.

**Lock verification (FLIR)**: PTP stamps are used only with evidence that they are right. `initCamera()` requires `ptpServoStatus=Locked` (polled up to 20 s); then `beginAcquisition()` takes the median of the frame latency `host receive time - camera stamp` over 15 frames: in [-20, 250] ms the camera clock is UTC, in the same window after adding 37 s it is TAI (−37 s applied), otherwise the driver uses the software calibration. The decision is logged as `TIME DOMAIN = <domain>: <reason>`. During acquisition the median is re-checked every 30 frames; two failed windows in a row switch to software calibration (`TIME DOMAIN CHANGE: ...`). Details and measurements: [docs/camera_drivers.md](docs/camera_drivers.md#flir-ptp-only-with-a-verified-lock).

**Time domain topic**: every camera node publishes the chosen domain latched on `~time_domain` (`std_msgs/String`, e.g. `/Multispectral/lwir_camera/time_domain`): `ptp_utc`, `ptp_tai_corrected`, `sw_calibrated` or `uncalibrated` (dummy). A Basler with GevIEEE1588 (not the acA1600-60gc) gets a single-frame check (it is triggered, so its stamp is within ms of the trigger) and falls back to `sw_calibrated` if its clock is more than 0.5 s from the host clock. It is decided at start-up and only changes if the FLIR runtime PTP check fails (the topic is then republished).

**Runtime guard**: a frame whose stamp is more than `~max_stamp_host_diff` (default 1 s) away from the host clock is dropped instead of published, whatever the domain.

### Software Calibration (fallback)

For cameras without PTP (the Basler acA1600-60gc always; the FLIR without a verified lock) `src/core/utils/timestamp_calibration.h` maps the camera clock to the host clock:

$$t_{PC} = t_{PC,ref} + \text{offset} + \text{slope} \times (t_{camera} - t_{camera,ref})$$

- **Initial calibration**: 30 samples, slope 1 through their centroid (the reference point).
- **Online**: offset by EMA (α = 0.05), slope by regression over ~100 s of samples, clamped to ±200 ppm; a sample counts only if its error is within the threshold of the earlier accepted samples.
- **Host clock steps** (chrony `makestep`, GNSS time arriving late, `date -s`): seen as a change of `CLOCK_REALTIME - CLOCK_MONOTONIC`, followed at once (`Host clock stepped by ...`). Other jumps (e.g. of the camera clock) are corrected after 3 same-sign anomalies.

Model, thresholds and the offline tests: [docs/camera_drivers.md](docs/camera_drivers.md#software-timestamp-calibration).

### Host clock and PTP

The host side (chrony with GNSS time, `phc2sys` pushing the host clock to the NICs' PHCs, one `ptp4l` grandmaster per camera/LiDAR NIC, the clock-state check) is installed and documented by test_utils: `docs/time_base.md`.

## Launch Files

| Launch | Description |
|--------|-------------|
| `multispectral_launch.launch` | Multispectral rig: cameras + LiDAR crop + buffer handlers + session services; the only place the LiDAR crop (`fov_*`) and the calibration mode settings are set |
| `multispectral_buffer_handlers.launch` | All buffer handler instances (included by the main launch) |
| `multispectral_lidar_crop.launch` | LiDAR FOV crop nodes (included by the main launch, not in calibration mode) |
| `fisheye_launch.launch` | Fisheye rig: cameras + buffer handlers + session services |
| `fisheye_buffer_handlers.launch` | Buffer handlers of the Fisheye rig (included by its launch) |
| `session_services.launch` | recording_control, session_metadata and storage_monitor of one rig (included by both rig launches, [README_session_services.md](README_session_services.md)) |

`scripts/launch_with_timestamp.sh multispectral|fisheye` starts a rig in a new session folder (what the systemd units run).

### Key Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `session_folder` | `test_session` | Name for the output folder |
| `dataset_output_path` | `/media/administrator/data/images_eeha` | Base storage path |
| `output_frame_rate` | `1` | Acquisition rate (Hz) |
| `visible_use_ptp` | `false` | Enable PTP for Basler (needs hardware support) |
| `lwir_use_ptp` | `true` | Enable PTP for the FLIR (used only with a verified lock, see above) |
| `visible_software_trigger` | `true` | Basler exposes one frame per timer tick; `false` = pylon default free-run |
| `visible_trigger_align_period` / `visible_trigger_align_phase` | `1/output_frame_rate` / `0.0` | Phase-aligned trigger: visible mid-exposure at k·period + phase of the host clock; period `0` = free timer |
| `visible_gev_max_throughput_mbps` / `lwir_gev_max_throughput_mbps` | `450` / `-1` | Peak GigE stream rate; sets `GevSCPD` from the effective packet size (FLIR unpaced by default, see the launch file) |
| `visible_gev_packet_size` / `lwir_gev_packet_size` | `-1` / `8192` | `GevSCPSPacketSize`; Basler `-1` keeps pylon's probed size, FLIR is capped to the path maximum |
| `visible_gev_packet_delay` / `lwir_gev_packet_delay` | `-1` | Raw `GevSCPD` in the camera's unit (Basler ticks, A68 µs), overrides the rate |
| `lwir_stream_packet_resend` / `lwir_stream_buffer_count` | `1` / `10` | Spinnaker packet resend and host buffer count |
| `recording_control_topic` | `/Multispectral/recording_enabled` (`/Fisheye/recording_enabled` in `fisheye_launch.launch`) | Recording switch of the rig (published only by its `recording_control`) |
| Buffer `max_time_diff` | LWIR `0.025`, LiDAR `0.06`, odometry `0.5`, GNSS/DHT22 `1.5`, UM7 `0.1`, Ouster IMU `0.05` | Pairing window with valid stamps (s); `max_time_diff_arrival` in arrival mode (LWIR `0.1`, LiDAR `0.3`) |
| Buffer `max_wait_sec` | LWIR/IMU `0.3`, LiDAR/odometry `0.5`, GNSS/DHT22 `1.3` | Bounded wait for a sample at/after the target |
| Buffer `stamp_tolerance_sec` | `1.0` | Stamp plausibility vs host time; beyond it the stream is paired by arrival |
| Buffer `frame_record_topic` | `buffer_visible/frame_record` (Fisheye `buffer_frontal/frame_record`) | Master's per-frame decision; a frame's files are written iff the master wrote it |
| Buffer `fsync_files` / `store_backlog_max` | `true` / `100` | fsync every file before its rename; frames queued per handler before dropping |
| Buffer `disk_writable_topic` | `storage_monitor/disk_writable` | Storage monitor gate (no writes, no folders while false or before its first message; `''` = no gate) |
| `gnss_time_reference_topic` / `gnss_fix_quality_topic` | `/time_reference` / `/gnss/fix_quality` | Attached to each gnss yaml as `gnss_time` / `fix_quality` (`''` = off) |
| `nmea_topic` / `nmea_type` | `/gnss/nmea_sentence` / `nmea_msgs/Sentence` | Raw NMEA log `gnss_nmea/sentences.csv` |
| `calibration_mode` | `false` | Calibration session ([docs/dataset.md](docs/dataset.md#calibration-mode)): folder `calib_<session>`, no LiDAR crop, LWIR frames and LiDAR scans between paired frames stored as `<frame>_<n>`, pixels as `.npy`; paired frames as in normal mode. Multispectral rig only |
| `calib_lidar_store_max_hz` / `calib_lwir_store_max_hz` | `2.0` / `2.0` | Calibration storage caps by time (paired frame + the sample closest to mid-interval at 1 Hz; `0` = every sample). The visible camera stores every frame at `output_frame_rate` |
| `calib_store_raw` | `true` | Calibration pixels as `.npy` (`false` = PNG) |

### GigE stream tuning

The Basler and the FLIR share one 1 GbE port (`enp1s0`) through a switch. The Basler stream is paced with the inter-packet delay (≤ 450 Mbit/s) so that its 3.84 MB burst does not saturate the link while FLIR frames arrive; the FLIR can be paced too (`lwir_gev_max_throughput_mbps`, for example 250), but unpaced it had no incomplete frame in the acceptance run. The arithmetic is in `src/core/camera_drivers/camera_adapter.h` (namespace `gige`), the reasoning and measurements in [docs/camera_drivers.md](docs/camera_drivers.md#gige-stream-pacing). At start-up each driver logs the effective `Stream channel: GevSCPSPacketSize=… GevSCPD=… -> peak … Mbit/s … ms per frame`, and every 60 s (and on shutdown) a `[STREAM-STATS]` line with the SDK packet/frame loss counters.

### Camera self-recovery

The camera nodes are `respawn="true"` (Basler `respawn_delay` 15 s, FLIR 10 s; both longer than the cameras' heartbeat timeouts of 10 s / 3 s) instead of `required="true"`, so a camera failure does not stop the whole capture. A node exits with code 1 when camera init fails (enumeration/open/calibration retries exhausted) or after `~max_consecutive_errors` frames in a row could not be published (launch: 10 for the visible camera, 30 for the LWIR camera; with broken frames that is 10 s / ~1 s, if the camera stops sending each attempt waits for the 1 s grab timeout), and roslaunch restarts it.

`img_name` numbering survives a respawn: the launch file sets `~next_img_index` to 0 when the session starts, the node keeps the parameter ahead of the indices it hands out (blocks of ~1 s of frames) and a respawned process continues from there. roslaunch does not re-apply launch params on respawn, so files of the same session are never overwritten; a respawn may leave a gap of up to one block in the numbering.

### Buffer handler and crop node self-recovery

Every buffer handler and LiDAR crop node is `respawn="true"` with `respawn_delay` 3 s. Their state is only in memory and every file is named after the master `img_name` (the camera's numbering, which survives its own respawns), so a respawned process simply carries on:
- the frames that pass while a follower or crop node is down lack its files; while the master handler (`buffer_visible`, `buffer_frontal`) is down, the frames are absent in every folder (the followers get no decision and write nothing). A frame the master had written but not yet decided on when it died stays master-only;
- nothing is overwritten (atomic writes, files of later frames have new names);
- the IMU and NMEA CSV logs continue in the same file; a row cut short by the kill is removed first, so every row is complete;
- the recording state and the disk gate are latched topics, so the new process starts in the state of the rig.

### Phase-aligned trigger (visible camera)

With `~trigger_align_period` > 0 (s) the camera node does not trigger from a free `ros::Timer`; it plans every trigger so that the frame's published mid-exposure (`header.stamp` + `exposure_time`/2, the pairing target of all followers) lands on `k * period + ~trigger_align_phase` of the host wall clock: trigger = target − expected exposure/2 − latency, where the expected exposure is the previous frame's and the latency (stamp − host time of the trigger call) is learned online (EMA with outlier gate). A frame after a large auto-exposure jump is off by half the change; an overrun skips to the next grid point; a wall clock step re-synchronizes the grid. Every 60 s it logs `[TRIGGER-ALIGN] last 60 s: N frames, mid-exposure phase error median …, max |e| …`. The planner is `src/core/utils/trigger_aligner.h` (ROS-free, `test/test_trigger_aligner.cpp`). Enabled for the Multispectral visible camera (period 1/output_frame_rate, phase 0); off for the FLIR and the fisheye cameras. Relation with the LiDAR: the Ouster is phase-locked to PTP time so that its sweep crosses the center of the camera crop at .000/.100/.200… s of UTC (test_utils `docs/time_base.md`, "Ouster phase lock"), so with phase 0 the paired scan crosses the FOV at the camera's mid-exposure; the camera code knows nothing about the Ouster. Simulation results: [docs/camera_drivers.md](docs/camera_drivers.md#phase-aligned-trigger-of-the-visible-camera).

## Messages

| Message | Fields |
|---------|--------|
| `ImageWithMetadata` | `sensor_msgs/Image image` + `ImageMetadata metadata` |
| `ImageMetadata` | `camera_timestamp`, `exposure_time`, `half_exposure_timestamp`, `frame_counter`, `gain`, `width`, `height`, `pixel_format`, `timetag`, `img_name`, `img_pair_name`, `dataset_name` |
| `TriggerStamp` | Trigger synchronization stamp |

## Ouster LiDAR images

The Ouster driver (`ouster_ros`, started by husky_manager's `sensors_manager.launch`) publishes four images per scan:

| Type | Topic | Content |
|------|-------|---------|
| Range | `/ouster/range_image` | Depth map (distance per point) |
| Reflectivity | `/ouster/reflec_image` | Laser return intensity |
| Signal | `/ouster/signal_image` | Photon count / signal strength |
| Near-IR | `/ouster/nearir_image` | Ambient infrared light |

All are cropped by `image_crop_node` to match the cameras' FOV before storage (stored whole in calibration mode).

## Documentation

Design notes, measurements and the reasons behind the behavior described above:

| Document | Content |
|---|---|
| [docs/camera_drivers.md](docs/camera_drivers.md) | Basler software trigger, FLIR lock-aware PTP, time domains, software timestamp calibration, GigE pacing, self-recovery, phase-aligned trigger |
| [docs/pairing.md](docs/pairing.md) | Mid-exposure target, bounded wait, time source, LiDAR scan pairing and its link to the Ouster phase lock, provenance, bag replay |
| [docs/dataset.md](docs/dataset.md) | Session folder, complete-or-absent frames, atomic writes, disk gate, handler respawn, point clouds, GNSS, IMU, calibration mode |
| [docs/session_services.md](docs/session_services.md) | Recording switch owner, session metadata, storage monitor, software and device versions |
| [README_session_services.md](README_session_services.md) | Contract of the session services (topics, service, files) |
| [test/README.md](test/README.md) | Tests and how to run them |
