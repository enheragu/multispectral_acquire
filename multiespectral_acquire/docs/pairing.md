# Pairing followers with the master frame

How the buffer handlers assign follower samples (LWIR, LiDAR, GNSS, odometry, DHT22, IMUs, Fisheye rear camera) to the frames of the master camera, and why. The rules and parameters are summarised in [../README.md](../README.md#python-buffer-handler); this file gives the reasoning and the measurements behind them. How the master stamps are produced is in [camera_drivers.md](camera_drivers.md).

## Target: the master's mid-exposure

For every follower, the target of a master frame is

    target = master header.stamp + master metadata.exposure_time / 2

The master stamp is the exposure start; the mid-exposure is the instant the image represents. The target used to be the master stamp plus half the *follower's* exposure: the LWIR handler read it from its first buffered frame, the Ouster handlers used a fixed 30 µs, and GNSS, odometry and DHT22 used none. Every follower was therefore aligned with the start of the visible exposure, up to 65 ms before its middle with the 130 ms exposure cap. The target now follows the ROS2 version; the follower-exposure parameters (`~exposure_time_ns`, launch `ouster_exposure_ns`) are gone.

If the master stamps are not plausible (see [Time source](#time-source-header-stamp-or-arrival-time)), the exposure start is estimated as arrival − `~master_arrival_latency_sec` (0.13 s: exposure plus paced transfer of the visible frame) before adding exposure/2.

## Bounded wait

Each master frame used to take the closest buffered sample within the window immediately, and waited only when there was none. A sample that arrived after the master frame but was closer to its target never had a chance: the 1 Hz GNSS and DHT22 got the previous sample (0.3–0.9 s stale), and the Ouster products, which reach the handlers ~130 ms after their stamp, could get the previous scan while a better one was still in flight.

Now each master frame becomes a pairing request decided by `decide_match()`:
- The decision is final once the follower buffer holds a sample at or after the target: samples arrive in time order, so no later sample can be closer. The closest sample is paired if it is within `~max_time_diff`; otherwise the frame gets no file from that follower (logged, throttled, with counts).
- Until then the request waits, at most `~max_wait_sec` after the master frame arrived, and is then decided with what the buffer holds (`resolved_by: timeout` in the provenance).
- Requests are re-evaluated on every follower sample and by a 20 Hz wall timer, so they also expire when the follower stops publishing. At most 10 requests wait; beyond that the oldest is dropped and counted.

This one rule replaced the immediate match, the pending retry and the "buffer moved ahead" drop, which were special cases of it.

The follower buffer keeps samples by arrival time: `~buffer_window_sec` (3 s), always at least the last two, hard cap `~buffer_max_size` (300). The previous buffer (100 samples plus reactive growth) held 10 s of Ouster clouds at 10 Hz.

Values set in the launch files:

| Follower | Rate | Window (arrival mode) | Max wait | Reason |
|---|---|---|---|---|
| LWIR | 30 Hz | 25 ms (100 ms) | 0.3 s | with valid stamps the closest frame is within 16.7 ms; the margin covers the LWIR/visible clock residual (measured median −4 ms); a dropped frame is not replaced by one 33 ms off |
| Ouster scan | 10 Hz | 60 ms (300 ms) | 0.5 s | scan pairing times are 100 ms apart, so the right scan is within 50 ms; a missing scan is not replaced by one 100 ms off; the best scan can reach the handler ~0.12 s after the visible frame |
| Odometry | 20 Hz | 0.5 s | 0.5 s | the closest pose is normally within 25 ms; room for the EKF output lagging its inputs |
| GNSS, DHT22 | 1 Hz | 1.5 s | 1.3 s | one period plus margin for the first sample after the target |
| UM7 IMU | 20 Hz | 0.1 s | 0.3 s | closest sample within 25 ms |
| Ouster IMU | 100 Hz | 50 ms | 0.3 s | closest sample within 5 ms |
| Fisheye rear camera | 4 Hz | 0.15 s (0.5 s) | 0.5 s | closest frame within 125 ms |
| Fisheye cloud | 10 Hz | 60 ms (300 ms) | 0.5 s | as the Ouster scan |

Real sensors miss their nominal period: in the first robot validation (a recorded bag and a live 300 s capture, November 2026) the DHT22 had gaps up to 1.10 s, and one frame was paired 535.6 ms off although that sample was the closest. `check_capture.py` therefore bounds slow sensors by half the largest real gap + 20 ms when it has the samples.

Checked on a private master with synthetic publishers (12 s, 11 frames): LWIR deltas within ±16.6 ms, odometry within ±25 ms, GNSS and DHT22 always the closest 1 Hz sample. In operation every follower logs, every 60 s, how many frames it paired and the median/max |delta|.

## Time source: header stamp or arrival time

The handlers used to read `header.stamp` and, when it was outside 2020–2040, silently use `rospy.Time.now()` instead. Nothing in the logs or the dataset said so, and plausible-looking wrong clocks (a PHC stuck at its 2024 boot time, a TAI clock 37 s ahead) passed the check and were paired by a wrong stamp.

Each handler now runs a `TimeSourceTracker` on its input and one on the master:
- A stamp is plausible if |stamp − host time at reception| ≤ `~stamp_tolerance_sec` (1 s). That is more than 7× the largest real delivery delay (the Ouster cloud, ~0.13 s after its scan-start stamp), equal to the camera nodes' own 1 s guard, and far below real clock faults (uptime clocks and unset RTCs are off by hours to years, TAI by 37 s).
- While plausible, the stream is paired by stamp; otherwise by arrival time − `~arrival_latency_sec`, with the wider `~max_time_diff_arrival` window.
- The state changes only after `~time_source_switch_count` (3) consecutive samples disagree, so one late delivery does not flip a healthy stream; the first sample decides the initial state.
- Every change is a WARN (at most one per 10 s, with the number of changes in between), is published latched on `~time_source` (`header` / `arrival`, shown by the web manager) and is stored as `time_source` / `master_time_source` in every yaml. Nothing falls back silently.
- Message types without a leading `std_msgs/Header` are paired by arrival, and the handler says so once.

Arrival latencies, i.e. the typical delay from the instant a sample stands for to its reception:

| Stream | `arrival_latency_sec` | Basis |
|---|---|---|
| Ouster products | 0.13 s | median wall − stamp measured on `/ouster/points` |
| LWIR | 0.03 s | FLIR frames reach the host 22–40 ms after their stamp |
| Ouster IMU | 0.002 s | ~2 ms lag of the PTP-stamped samples |
| Fisheye rear camera | 0.13 s | exposure start to reception, as for the visible camera |

The LiDAR handler feeds its tracker once per scan (with the first product to arrive). Fed with all five products, a single scan delivered more than 1 s late was five late messages, passed the 3-sample hysteresis on its own and switched the LiDAR to arrival time until three scans later. The `late_scan` test scenario (one scan 1.25 s late) checks that no stream switches.

**Known limitation.** The check tells "stamp usable" from "clock broken" with a 1 s tolerance, but pairing needs stamps correct to within the window (60 ms for the LiDAR, 25 ms for the LWIR). Offsets between the two, roughly 0.06 to 1 s, fall through: the stream is not switched to arrival time, yet pairing by its stamps does not find the right sample. Depending on the stream's rate the frame gets a sample that is off by that offset, or none. `delta_ns` does not show it; `arrival_ns − header_stamp_ns` in the provenance does. For the cameras the drivers' own checks narrow the band (FLIR runtime PTP check: median latency within [−20, +250] ms).

## Camera followers at their own mid-exposure

With the target at the master's mid-exposure, a follower camera whose stamp is its exposure start is compared at the wrong instant. The Fisheye rear Basler (4 Hz, auto exposure up to 130 ms) was biased by up to 65 ms and could get the neighbouring frame when the target fell near the middle between two rear frames.

- `~sample_exposure_centre`: an `ImageWithMetadata` follower is paired at its stamp + its own `exposure_time` / 2. The exposure is read from the serialized message (`raw_image_metadata_exposure_ns()`) without deserializing the image. Enabled for `buffer_rear`.
- `~sample_time_offset_sec`: a constant added to the sample time, for an offset that is measured rather than known (0 by default).
- The provenance records `sample_offset_ns` and `sample_offset_source` (`own_exposure`, `constant`, `none`).

The LWIR keeps pairing by its stamp: the A68 reports no exposure, and its `metadata.exposure_time` is the frame-period fallback (33.3 ms).

Test: the fisheye scenario uses rear exposures of 10–120 ms and compares each candidate at its own mid-exposure; 10 of 10 frames got the right rear frame.

## LiDAR: all products of one scan

The five Ouster products (cloud and range, reflectivity, signal and near-IR images) used to be paired by five independent handlers, each with a 0.3 s window, against the scan start stamp. Two problems:
- the handlers decided independently, so one frame could store the cloud of one scan and an image of the next, e.g. when a product of the better scan had not arrived yet at decision time;
- the camera FOV is not swept at the scan start. With the 1024×10 mode and the Multiespectral crop box it is swept ~51 ms later, so pairing by scan start picked the wrong scan for roughly half of the frames.

One handler (`handler_type: ouster_scan`, `buffer_ouster_sync`) now pairs whole scans:
- Products are grouped into scans by `header.stamp`; the driver stamps all products of a scan with the scan start. Stamps within 5 ms are grouped, and a difference is logged once.
- Scan pairing time = scan stamp + scan-centre offset. The offset is measured on every cloud from its per-point `t` (ns since the scan stamp) over the returns inside the camera crop box: (t_min + t_max) / 2, when the sweep crossed the camera FOV, the LiDAR analogue of a mid-exposure. A return is valid if its `range` is > 0 (or, without `range`, if x/y/z are finite and non-zero). Images carry no per-point time and use their scan's cloud offset; until the cloud arrives, the last measured one (`previous_scan`), and before any measurement a 50 ms fallback.
- The offset is measured rather than derived from azimuths and the rotation rate because the column/time layout depends on the driver's destaggering and the lidar mode.
- If the box straddles the scan seam (its t span exceeds half a scan period) a WARN says that the cropped products mix the start and the end of the scan.
- One scan is chosen per master frame with the bounded-wait rule, and every product of *that* scan is republished on `ouster/*_sync` with `frame_id` = master `img_name`. Products of the chosen scan still in flight are waited for up to `~scan_complete_wait_sec` (0.25 s) after its first product (a product type not seen for 1 s is not waited for); the frame is then published without them (`products_missing`, WARN), never with another scan's.
- The crop nodes cut the products, and the store handlers behind them take the provenance from `buffer_ouster_sync/sync_info`, recording `stamp_mismatch_ns` if a stored product's stamp is not the scan's. The stored header stamps stay the scan start, so the per-point `t` in the stored clouds keeps its meaning.

Checked on a private master with synthetic Ouster data (1024×32, 10 Hz, per-point `t`, published 129 ms after the scan start): measured offset 51.37 ms, the expected (47.56 + 55.18) / 2 for crop columns 487–565; every frame got the scan whose crop-box sweep centre is closest to the visible mid-exposure, which for 7 of 16 frames differs from the scan with the closest start; all five products of each frame share the scan stamp. Images published before their cloud, a product missing for 4 s and a 2.5 s scan gap behave as described. The dataset check `check_capture.py` also verifies that the `t` range of each stored cropped cloud equals the sweep interval in its provenance, i.e. that the crop nodes cut the box the offset was measured on.

## Crop box and Ouster phase lock

The crop box comes from the `fov_*` arguments of `multiespectral_launch.launch` (angular, horizontal −8.5 to 19 deg, vertical −11.5 to 11 deg). They are passed both to the crop nodes and to the buffer handlers, and `fov_crop_box()` mirrors the crop nodes' pixel mapping (a 360 × 45 deg image, integer truncation, clamping). For 1024 columns the box is columns 487–565.

The Ouster is phase-locked to PTP time with `phase_lock_offset` 174600 mdeg = (100 ms − scan_offset) × 3600 mdeg/ms, with scan_offset = 51.5 ms. This package provides the measurement behind it: every scan's own offset is stored as `scan_offset_measured_ns`; measured on the Husky with this crop it is 51.36 ms. The configured 51.5 ms was not refined because the 0.14 ms difference is below the 0.2 ms spread of the crossing phase. The 51.37 ms of the synthetic tests is the centre of columns 487–565 in the simulated layout, a test value, not a measurement. The phase lock itself, its effect and how it is installed are described in test_utils `docs/time_base.md` ("Ouster phase lock").

With the phase lock and the phase-aligned visible trigger (phase 0, [camera_drivers.md](camera_drivers.md#phase-aligned-trigger-of-the-visible-camera)), the paired scan crosses the crop centre at the camera's mid-exposure. Nothing in the code couples the two; both follow the synchronised clock.

**Changing the `fov_*` parameters** changes the scan offset. The pairing stays correct, since it measures the offset per scan, but the phase lock no longer puts the crop centre at the camera's mid-exposure: take the median `scan_offset_measured_ns` of a capture with the new crop and recompute `phase_lock_offset` as described in test_utils `docs/time_base.md`.

## Fisheye: full cloud at its sweep centre

The Fisheye rig stores the whole 360 deg cloud from a generic follower (no crop nodes). It used to be paired by its scan-start stamp with a 0.25 s window, so its points were between 0 and 100 ms after the instant the camera frame was paired to.

With `~lidar_scan_offset: true` the generic handler measures the scan-centre offset of every `PointCloud2` with the same function, over the optional `fov_*` box or, as here, the whole cloud: (t_min + t_max) / 2 = 49.95 ms for 1024 columns at 10 Hz. It pairs the cloud at stamp + offset and stores the same `scan_*` and `fov_*` provenance keys; the cloud deserialized for the measurement is kept for republishing and storing. Window 60 ms (300 ms in arrival mode), max wait 0.5 s.

Synthetic check: offset 49.95 ms; every frame got the scan whose sweep centre is closest to the frontal mid-exposure (6 of 13 differ from the scan with the closest start); the 4 Hz rear camera was paired within ±120 ms.

## Provenance

A stored frame used to say nothing about how it was paired, and `img_pair_name` was always `UNSET`. Every yaml written by a buffer handler now has a `sync:` block; its keys are listed in [../README.md](../README.md#stored-provenance-sync-block-in-every-yaml). Design points:
- A follower records the master side (img_name, target, master stamp and exposure, master time source and time domain), its own side (pairing time, delta, raw `header.stamp`, arrival, time source, window, `bracketed`/`timeout`, wait), and the scan or sample offset that moved its pairing time.
- Store handlers behind the crop nodes pair nothing. The pairing handler publishes each provenance as JSON on `~sync_info` *before* republishing the message, so it is there when the cropped product arrives; a store handler waits up to `~sync_info_wait_sec` (1 s) for it and otherwise stores `status: sync_info_missing`.
- Camera time domains come from the latched `~time_domain` topics of the camera nodes, `unknown` until received.
- `img_pair_name` is the dataset frame the image belongs to (the master `img_name`); a paired LWIR or rear image keeps its own counter in `img_name`.
- The republished `_sync` message carries the master `img_name` in `header.frame_id`, which is how the name travels through the crop nodes. The stored file keeps the sensor's own `frame_id` and `seq` (restored right after `publish()`, which serializes the message and overwrites `seq` with rospy's counter), and the provenance adds `sensor_frame_id`. For cropped LiDAR products, whose stored `frame_id` stays the `img_name`, `sensor_frame_id` is the cloud's (`os_sensor`).
- The recording flag that travels with `sync_info` decides storage and is not part of the stored provenance ([dataset.md](dataset.md#frames-are-complete-or-absent)).

## Bag replay under simulated time

The plausibility check compares stamps with the host time at reception. With plain `rosbag play` every recorded stamp looks hours or days old, so a replay runs with `use_sim_time` and `rosbag play --clock`: `rospy.Time.now()` is then the recorded time and the check behaves as on the robot. Two things needed changes:
- Before the first `/clock` message `rospy.Time.now()` is 0, which made the first samples implausible and started streams in arrival mode; messages received before it are ignored.
- `rospy.Timer` follows `/clock` and stops when the bag ends, so frames still waiting at the end were never decided and the CSV logs were not flushed. The deadline, `sync_info` and flush timers are wall-clock daemon threads, and deadlines are measured with `time.monotonic()`.

Live operation is unchanged. `test/replay_validate.sh` replays a robot bag this way and checks the stored session against the bag's own samples ([../test/README.md](../test/README.md)).
