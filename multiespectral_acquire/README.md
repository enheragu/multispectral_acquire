# multiespectral_acquire

ROS 2 package for the synchronized capture of HITOS: GigE camera drivers, synchronization of every sensor to the visible camera, FOV crop of the LiDAR data and storage of the dataset.

The buffer handler is generic (any message type, configured per handler); the set of handlers in `buffer_compositor_node.py` and the launch files form the HITOS configuration:

| Trigger | Followers | LiDAR path |
|---|---|---|
| Basler visible camera (1 Hz; calibration mode: `HITOS_CALIB_VISIBLE_HZ`) | FLIR LWIR (30 Hz, software calibration), Ouster cloud and reflectivity, signal and near-IR images (internal oscillator, clock and scan offsets), GNSS, odometry, DHT22 | sync (`ouster_sync_node`) → FOV crop → store |

The system around it (network, power, systemd units) is described in [`hitos_setup`](https://github.com/enheragu/hitos_setup).

**Contents:** [Nodes](#nodes) · [Timestamp synchronization](#timestamp-synchronization) · [Calibration mode](#calibration-mode) · [Launch files](#launch-files) · [Messages](#messages) · [Ouster LiDAR images](#ouster-lidar-images) · [Driver architecture](#driver-architecture)

---

## Nodes

All nodes run in the namespace `/Multiespectral`.

### Camera drivers (C++)

| Executable | Camera | SDK | Node name |
|------------|--------|-----|-----------|
| `basler_camera_handler` | Basler acA1600-60gc (RGB, 1600 × 1200) | Pylon | `visible_camera` |
| `flir_camera_handler` | FLIR A68 (LWIR, 640 × 480) | Spinnaker | `lwir_camera` |
| `dummy_camera_handler` | none: black 640 × 480 frames stamped with host time | — | — |

A wall timer in `camera_handler_node.cpp` grabs one frame per period of `output_frame_rate` (visible: the trigger rate of the pipeline, 1 Hz in normal mode; LWIR: 30 Hz). Each frame is published as `<image_topic>/image_with_metadata` (`ImageWithMetadata`); `<image_topic>` (image_transport) and `<image_topic>/camera_info` (from `camera_info_url`, `conf/*_params.yaml`) are published only when they have subscribers. Frames are numbered with a seven-digit counter (`0000000`, `0000001`, ...), and the files of every sensor take the number of the visible frame they matched. After ten consecutive failed grabs the node exits and the launch respawns it.

| Parameter | Default | Description |
|-----------|---------|-------------|
| `image_topic` | `<type>_image` | topic prefix (`visible_camera`, `lwir_camera` in the launch files) |
| `output_frame_rate` | `1.0` | trigger rate (Hz) |
| `camera_ip` | `""` | Basler: address of the camera to open (`MULTIESPECTRAL_VISIBLE_IP`; start-up fails if no camera has it). The FLIR adapter only logs it and opens the camera with serial `M0000726`. |
| `camera_info_url` | `""` | intrinsic calibration (`package://multiespectral_acquire/conf/visible_params.yaml`, `lwir_params.yaml`) |
| `use_ptp` | `true` | `false` forces software calibration ([timestamp synchronization](#timestamp-synchronization)) |
| `dataset_name` | time tag | session name, copied into the metadata |

The FLIR runs in software-trigger mode (`TriggerMode` On, source Software): each grab triggers one exposure, and the camera keeps only the newest frame in its stream buffer. The Basler driver also sends a software trigger before each grab, but it does not put the camera in trigger mode. It registers no pylon configuration, so the default one that pylon applies at `Open()` (`CAcquireContinuousConfiguration`) leaves the triggers off, and `setAsMaster()`, which holds the trigger settings, is never called (it also returns before applying them). The Basler therefore free-runs, and each grab returns its newest frame (`GrabStrategy_LatestImageOnly`).

The Basler runs continuous auto exposure (capped at 200 ms) and auto gain. Its streaming packets are fixed at 1500 bytes, because a jumbo size left in the camera's flash would be dropped by a switch without jumbo frames. An inter-packet delay of 4500 ticks (about 36 µs) spreads each frame over about 60 ms, so it does not burst through the switch together with the FLIR stream.

### Crop nodes (C++)

| Executable | Output | Crop |
|------------|--------|------|
| `pointcloud_crop_node` | `<input_topic>_cropped` | keeps the points whose `ring` (beam index) falls inside the vertical field `fov_v_min_deg`–`fov_v_max_deg`, out of `sensor_v_fov_deg` = 90°. It does not crop in azimuth: the Ouster azimuth window already limits the cloud. |
| `image_crop_node` | `<input_topic>_cropped` | crops a rectangle, from angles (`fov_use_angular`, the image is taken to span 360° × `sensor_v_fov_deg`) or from pixels (`fov_col_start`/`_end`, `fov_row_start`/`_end`) |

`multiespectral_lidar_crop.launch.py` starts one `pointcloud_crop_node` on `ouster/points_sync` and three `image_crop_node` on the reflectivity, signal and near-IR `_sync` images. The cloud is dense (`organized: false` in `hitos_setup`), so the crop filters by `ring` instead of cutting rows of a grid.

### Ouster sync node (C++)

`ouster_sync_node` buffers the Ouster cloud and the reflectivity, signal and near-IR images. For each visible trigger it takes the nearest frame of each stream within `max_time_diff` = 0.06 s and republishes it on `ouster/<stream>_sync`, with the frame name of the trigger as `frame_id` and the corrected stamp ([Ouster stamps](#ouster-stamps)). A trigger whose frame has not arrived yet waits and is matched as later frames come in, since the cloud arrives about 50 ms after the trigger. The node replaces the Python Ouster handlers of the compositor (`disable_ouster_sync:=true`, the default of `multiespectral_buffer_handlers.launch.py`): bound by the Python GIL, they dropped images under the load of the Ouster streams. If no `/ouster/clock_offset` arrives within 5 s of the first trigger, it logs an error, because the LiDAR would then be matched on the wrong time base.

| Parameter | Default | Description |
|-----------|---------|-------------|
| `main_trigger_topic` | `visible_camera/image_with_metadata` | trigger |
| `clock_offset_topic` | `/ouster/clock_offset` | offset added to every Ouster stamp |
| `output_suffix` | `_sync` | suffix of the output topics |
| `max_time_diff` | `0.06` | matching tolerance (s) |
| `calibration_mode`, `store_max_hz` | `false`, `0.0` | [calibration mode](#calibration-mode) |

It subscribes reliably with a depth equal to its buffer (40 frames per image stream, 30 for the cloud) and publishes reliably.

### Buffer compositor (Python)

`scripts/buffer_compositor_node.py` runs every buffer handler as a node of one Python process, instead of one process per handler. When recording starts, it writes `tf_static.yaml` (from `/tf_static`) and `ouster_metadata.json` (from `/ouster/metadata`) to the session folder. Handlers in normal mode, with the default `disable_ouster_sync:=true`:

| Handler | Input (relative to `/Multiespectral`) | Mode | `max_time_diff` | Buffer cap | Folder |
|---------|-------|------|-----------------|------------|--------|
| `buffer_visible` | `visible_camera/image_with_metadata` | store all (trigger) | — | — | `visible/` |
| `buffer_lwir` | `lwir_camera/image_with_metadata` (30 Hz) | sync | 0.1 s | 90 | `lwir/` |
| `buffer_reflec_store`, `buffer_signal_store`, `buffer_nearir_store` | `ouster/<image>_sync_cropped` | store all | — | — | `lidar_reflec/`, `lidar_signal/`, `lidar_nearir/` |
| `buffer_pointcloud_store` | `ouster/points_sync_cropped` | store all | — | — | `lidar_pointcloud/` |
| `buffer_gnss` | `gnss_topic` (`/gnss/fix`; `hitos_sync` uses `/gnss/fix_smoothed`) | sync | 1.5 s | 60 | `gnss/` |
| `buffer_odom` | `odom_topic` (`/odometry/combined`) | sync | 1.5 s | 120 | `odom/` |
| `buffer_dht22` | `/dht22/data` | sync | 1.5 s | 60 | `dht22/` |

With `disable_ouster_sync:=false` the compositor runs the Python handlers `buffer_reflec_sync`, `buffer_signal_sync`, `buffer_nearir_sync` and `buffer_pointcloud_sync` instead of `ouster_sync_node` (same topics, 0.06 s, caps 40 and 30).

Each handler works in one of two modes:

- **Store all** (no `main_trigger_topic`): republishes each message on `<data_topic>_sync` and, while recording, stores it.
- **Sync** (with `main_trigger_topic`): buffers the input by stamp and, for each trigger, takes the nearest message within `max_time_diff` of the trigger's sync time. If no message is close enough yet and the buffer is older than the trigger, the request waits (up to ten pending) and is retried with each new message. If the buffer is already newer, the trigger is dropped for this sensor. The match is republished on `<data_topic>_sync` (a message with a header gets the trigger's frame name as `frame_id`) and stored.

The camera GUI and the web manager read the `_sync` topics, for example `visible_camera/image_with_metadata_sync` and `ouster/reflec_image_sync_cropped_sync`.

**Buffer window.** The compositor passes the trigger rate (`main_trigger_hz`, the `output_frame_rate` of the launch), and each sync buffer keeps a time window that follows the state of the trigger. The window is 1.5 trigger intervals while triggers arrive (`LIVE`, last trigger less than two intervals ago), 5 intervals when the last trigger is two to five intervals old (`STALLED`), and 1 interval after that or before the first trigger (`DEAD`); it starts at 3 intervals. The buffer cap above is a hard limit against bursts. After each match, data older than the oldest pending trigger minus `max_time_diff` are dropped. Without a trigger rate, the buffer falls back to a frame count that starts at `buffer_initial_size` (20) and grows by five up to the cap when the trigger arrives late.

**Files.** Each camera frame is stored as PNG plus a YAML file with its metadata, and each Ouster image as PNG plus a YAML file with stamp, size, encoding and `frame_id`. A cloud becomes a `.bin` file with the raw `PointCloud2` data (packed records with every field) plus a YAML file with the field layout (name, offset, datatype, count), `point_step` and the other cloud attributes. Other messages are stored as YAML with every field (stamps in nanoseconds). Writes go through a pool of four threads. Above 64 pending writes, new frames are dropped (with a warning from 32), so a slow disk sheds load instead of filling the RAM.

**Dataset disk.** The compositor probes the disk every 5 s with a real write, because the automount point exists even when the drive is absent, and publishes the result on `/Multiespectral/disk_writable` (latched). While it is `false`, the handlers keep republishing but write nothing, and they resume when the disk returns. `/Multiespectral/recording_status` (latched) gives `IDLE`, `RECORDING` or `NO_DISK` (recording requested, disk not writable); the camera GUI shows it.

**Load on the Pi.** High-rate inputs are subscribed raw (`use_raw`): the handler reads `header.stamp` at a fixed offset of the serialized message and deserializes only the matched one, at the trigger rate. The process uses rclpy's `EventsExecutor` (or the `MultiThreadedExecutor` if it is missing), the handler nodes run without parameter services or rosout, one shared timer checks the input topics, and an exception in a callback is logged without stopping the process.

### Camera crash recovery

Both camera nodes respawn (visible after 15 s, LWIR after 10 s). On open, each driver sets the GigE Vision heartbeat timeout, so the camera releases the control channel of a dead process before the new one connects. The Basler uses 10 s, below its 15 s respawn delay; a shorter timeout lets the camera drop the channel at boot under high CPU load. The FLIR uses 3 s and also re-enables its heartbeat.

The visible node numbers its frames from `0000000` again after a respawn, so the new files can overwrite older ones of the same session.

#### Permanent control-channel lock (FLIR)

If Spinnaker's debug mode was active in an earlier session, it sets `GevGVCPHeartbeatDisable = true` on the FLIR A68, which disables the heartbeat. The camera then stays bound to the dead session: every `Init()` fails with `[-1005] ACCESS_DENIED`, however long the respawn loop waits.

**The only recovery is a power cycle of the FLIR** (cut its PoE or cycle the switch port). The next driver start re-enables the heartbeat with the 3 s timeout.

---

## Timestamp synchronization

The visible camera is the trigger. The sync time of a trigger is the middle of its exposure:

$$t_\text{sync} = t_\text{camera} + \frac{t_\text{exposure}}{2}$$

Each follower is matched against $t_\text{sync}$, so all of them must be on the host time base (`CLOCK_REALTIME`).

### PTP, lock-aware

`use_ptp` selects PTP time stamps; the launch files set `visible_use_ptp:=false` and `lwir_use_ptp:=true`, so the Basler always uses software calibration. The FLIR adapter enables PTP (`ptpMode` Automatic) but trusts the camera clock only with evidence of a lock: it polls `ptpServoStatus` up to ten times, 2 s apart, and requires `Locked`. A probe frame then decides the time scale: within 5 s of the host time it is UTC (no correction), within 5 s of 37 s ahead it is TAI (−37 s), and anything else means no real lock. In every other case the adapter falls back to software calibration. The A68 steps its clock only when it locks at start, which usually requires it to boot with the grandmaster already running. On HITOS it does not lock behind the switch ([`hitos_setup`](https://github.com/enheragu/hitos_setup#ptp-master-and-why-the-sensors-do-not-use-it)), so it runs on software calibration.

### Software calibration (Basler and FLIR)

`TimestampCalibration` (`src/core/utils/timestamp_calibration.h`) maps the camera clock to the host clock:

1. **Initial calibration:** 30 trigger–grab pairs. The Basler takes one every 250 ms and pairs it with the host time read just before its trigger command, which the code takes as the start of the exposure. That holds for a triggered exposure; with the Basler free-running ([camera drivers](#camera-drivers-c)), the returned frame can start before or after that time. The FLIR takes one every 100 ms and uses the middle of trigger and arrival. The slope is set to 1, since a crystal drifts far less than the regression error over a few seconds, and the offset is the mean difference. The Basler retries the calibration up to three times and otherwise fails start-up (the node respawns); with fewer than three samples, the FLIR continues with offset 0 and its stamps stay on the camera clock.
2. **Online refinement:** each frame's error against the host reference updates the offset with an EMA (α = 0.05) when the error is below an adaptive threshold, max(100 ms, |mean| + 3σ) of the last 100 errors. The slope is re-estimated by regression over the last 50 accepted samples (every 10 samples during the first 100, every 25 after that), smoothed with α = max(0.01, 4/(n + 25)) and clamped to 1 ± 0.001.
3. **Clock steps:** three or more consecutive rejected samples with the same sign (for example, an NTP step) correct 80 % of the error at once.
4. **Drift:** if the error trend over the last 20 samples exceeds 2 ms per sample, samples are accepted above the threshold and the slope is re-estimated every 10 samples with α = 0.15. Twenty consecutive rejections force the same re-estimation.

### Ouster stamps

The Ouster runs on its internal oscillator (`TIME_FROM_INTERNAL_OSC`, set in `hitos_setup`). `ouster_sync_node` applies two corrections, to the buffered stamps and to the republished and stored ones:

- **Clock offset:** it adds `/ouster/clock_offset` (`std_msgs/Float64`, seconds), which `ouster_recal_node` in `hitos_setup` estimates from the 100 Hz IMU.
- **FOV-scan-center offset:** the Ouster stamps each scan at its start (encoder 0°), but it sweeps the camera field partway through the 100 ms rotation. For each matched cloud the node takes (t_min + t_max)/2 of the per-point `t` field of the valid points, which is the time at which the sweep crossed the middle of the window. It adds this offset to the stamps of the cloud and of the three images. This is the LiDAR counterpart of the half exposure of the cameras; the 10 Hz rate still leaves up to ±50 ms between a trigger and the nearest scan.

The Python handler applies the same corrections when its `clock_offset_topic` and `apply_lidar_scan_offset` are set.

### Buffer handler parameters

`GenericBufferHandler` (`scripts/buffer_handler_node.py`) takes its parameters from the compositor as a dictionary:

| Parameter | Default | Description |
|-----------|---------|-------------|
| `handler_type` | `generic` | `image` (`ImageWithMetadata`), `simple_image` (`Image`), `pointcloud` or `generic` (YAML); selects the storage format |
| `message_type`, `data_topic` | — | input type and topic (required) |
| `main_trigger_topic` | `""` | trigger; empty means store all |
| `max_time_diff` | `0.1` | matching tolerance (s) |
| `output_path`, `sync_topic` | `""`, `<data_topic>_sync` | storage folder and republish topic |
| `store_data` | `true` | `false`: republish only |
| `use_raw` | `false` | buffer serialized messages and deserialize only the match (types whose first field is a header) |
| `stamp_from_arrival` | `false` | buffer by arrival time instead of `header.stamp`, for a source whose stamp is unusable |
| `clock_offset_topic` | `""` | `std_msgs/Float64` offset (s) added to every stamp |
| `apply_lidar_scan_offset` | `false` | add the FOV-scan-center offset (computed by the `pointcloud` handler, shared with the others) |
| `expected_trigger_hz` | `0.0` | trigger rate for the buffer window; 0 means frame-count buffer |
| `buffer_initial_size`, `buffer_max_size` | `20`, `30` | frame-count buffer start and hard cap |
| `use_reliable_qos`, `qos_depth` | `false`, `10` | input QoS |
| `calibration_mode`, `store_raw`, `store_max_hz` | `false`, `false`, `0.0` | [calibration mode](#calibration-mode) |

---

## Calibration mode

`capture_sync.launch.py calibration_mode:=true` (with `session_prefix:=calib_`) records data for the LiDAR–camera calibration. `hitos_sync.service` sets both from `/tmp/hitos_mode.env` ([capture modes in `hitos_setup`](https://github.com/enheragu/hitos_setup#capture-modes)). Compared with normal mode:

- The crop nodes are not launched, and the LiDAR store handlers read the uncropped `ouster/<stream>_sync` topics (reliable, depth 40).
- The sync handlers (LWIR, GNSS, odometry, DHT22) also store the messages received between two triggers, named `<previous frame>_<n>`. The LWIR stores at most one every 0.5 s after the previous stored frame, the matched one included (`store_max_hz` = 2.0): one per interval at a 1 Hz trigger, none above 2 Hz. For the LiDAR, `ouster_sync_node` publishes those frames with the same limit and the store handlers write them. `<n>` counts every message received, so the stored numbers have gaps. The visible camera stores every frame at its trigger rate.
- Images are stored as `.npy` (`np.save`, with dtype and shape in the file header; the YAML file records the encoding and the size), so the Pi does no PNG encoding.
- The LiDAR and the LWIR keep their full rate and the visible camera runs at the calibration rate; the matching works as in normal mode.

`multiespectral_launch.py` has no calibration mode.

---

## Launch files

| Launch file | Used by | Content |
|-------------|---------|---------|
| `cameras_only.launch.py` | `hitos_cameras.service` | visible and LWIR camera nodes |
| `capture_sync.launch.py` | `hitos_sync.service` | crop nodes (not in calibration mode) and the buffer handlers launch |
| `multiespectral_launch.py` | F8 and F9 of `hitos_setup`, manual tests | cameras, crop nodes and buffer handlers in one launch, normal mode only |
| `multiespectral_buffer_handlers.launch.py` | included | buffer compositor and `ouster_sync_node` |
| `multiespectral_lidar_crop.launch.py` | included | point cloud crop and three image crops |

`cameras_only.launch.py` and `multiespectral_buffer_handlers.launch.py` give their processes the Fast DDS profile `config/fastdds_shm_profile.xml` of `hitos_setup`, so `hitos_setup` must be installed in the same workspace. The profile currently keeps the default transports, but the path is still required.

### Key arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `session_folder` | `test_session` | session name; on HITOS it comes from `/tmp/hitos_session.env` |
| `dataset_output_path` | `/tmp/multiespectral_data` | base path; `hitos_sync.service` passes `/media/arvc/DATASETS/images_eeha` |
| `session_prefix` | `mult_` | `capture_sync.launch.py` only; `calib_` in calibration mode |
| `output_path` | `<dataset_output_path>/<session_prefix><session_folder>` | session folder. `multiespectral_launch.py` builds `<dataset_output_path>/mult_/<session_folder>` instead. |
| `output_frame_rate` | `1` | visible trigger rate (Hz), also the compositor's `main_trigger_hz`; the LWIR always runs at 30 Hz |
| `calibration_mode` | `false` | `capture_sync.launch.py` only ([calibration mode](#calibration-mode)) |
| `visible_use_ptp`, `lwir_use_ptp` | `false`, `true` | `use_ptp` of each camera |
| `gnss_topic`, `odom_topic` | `/gnss/fix`, `/odometry/combined` | inputs of `buffer_gnss` and `buffer_odom`; `hitos_sync.service` sets `/gnss/fix_smoothed` |
| `main_trigger_topic` | `visible_camera/image_with_metadata` | trigger of every sync handler |
| `fov_enabled`, `fov_use_angular` | `true`, `true` | FOV crop on, from angles |
| `fov_h_min_deg`, `fov_h_max_deg` | −13.5, 17.0 (`capture_sync`); −13.5, 14.0 (`multiespectral_launch`) | horizontal bounds of the image crops |
| `fov_v_min_deg`, `fov_v_max_deg` | −16.0, 10.0 (`capture_sync`); −16.0, 7.0 (`multiespectral_launch`) | vertical bounds of the cloud and image crops |
| `disable_ouster_sync` | `true` | buffer handlers launch; `false` runs the Python Ouster handlers instead of `ouster_sync_node` |
| `ouster_exposure_ns` | `30000` | passed to the compositor, not used by the current handlers |

The horizontal bounds keep the image crops inside the region of the destaggered images that has no stripes (about −13° to +19° with the current azimuth window). They were adjusted against the live image; a measured LiDAR–camera extrinsic would replace them.

---

## Messages

| Message | Fields |
|---------|--------|
| `ImageWithMetadata` | `sensor_msgs/Image image` + `ImageMetadata metadata` |
| `ImageMetadata` | `header` (stamp = camera time), `camera_timestamp`, `exposure_time`, `half_exposure_timestamp` (nanoseconds), `frame_counter`, `gain`, `width`, `height`, `pixel_format`, `timetag`, `img_name`, `img_pair_name`, `dataset_name` |
| `TriggerStamp` | `header`, `sync_timestamp`, `img_name`; not used by the current nodes |

---

## Ouster LiDAR images

The Ouster driver publishes four 2D images per scan:

| Type | Driver topic | Content | Use |
|------|--------------|---------|-----|
| Range | `/ouster/range_image` | distance per point | not used: it can be rebuilt exactly from the `range` field of the cloud |
| Reflectivity | `/ouster/reflec_image` | laser return intensity | synced, cropped, stored in `lidar_reflec/` |
| Signal | `/ouster/signal_image` | photon count | synced, cropped, stored in `lidar_signal/` |
| Near-IR | `/ouster/nearir_image` | ambient infrared | synced, cropped, stored in `lidar_nearir/` |

---

## Driver architecture

<details>
<summary>Core/ROS separation (design notes)</summary>

The C++ camera code is split into a core without ROS dependencies and a thin ROS 2 layer, so the vendor SDK logic can be tested without a ROS environment:

```
src/
├── camera_handler_node.cpp     ← ROS 2 thin layer (params, publishers, timer)
├── image_crop_node.cpp
├── pointcloud_crop_node.cpp
├── ouster_sync_node.cpp
├── core/                       ← No ROS dependencies
│   ├── camera_drivers/
│   │   ├── camera_adapter.h/.cpp   ← Base class + free-function driver API
│   │   ├── basler_adapter.cpp      ← Pylon SDK
│   │   ├── flir_adapter.cpp        ← Spinnaker SDK
│   │   └── dummy_adapter.cpp       ← Test stub
│   └── utils/
│       ├── logging_utils.h         ← Pure-virtual Logger
│       ├── image_metadata.h/.cpp   ← ImageMetadata + YAML serialization
│       ├── timed_frame_buffer.h    ← Ring buffer (not used by the current nodes)
│       └── timestamp_calibration.h ← Software timestamp calibration
└── ros_utils/
    └── ros_logger.h            ← RosLogger : Logger → RCLCPP_INFO/WARN/etc.
```

- **Vendor selection at compile time**: CMake links exactly one of `basler_adapter.cpp`, `flir_adapter.cpp` or `dummy_adapter.cpp` into each executable.
- **Logger abstraction**: `core/utils/logging_utils.h` defines a pure-virtual `Logger`; the ROS layer injects `RosLogger` through `CameraAdapter::setLogger()`.
- **`ImageMetadata` bridge**: a plain C++ struct with a `ROSTimeNowCallback` slot, so the ROS layer can inject `rclcpp::Clock::now()` without the core including any ROS header.

</details>
