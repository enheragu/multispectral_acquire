# Camera drivers and time base

Why the Basler and FLIR drivers trigger, pace and stamp frames the way they do, and how they recover from failures. Parameters and log lines are listed in [../README.md](../README.md); the host clock, PTP and the Ouster phase lock are described in test_utils `docs/time_base.md`.

Much of this design comes from HITOS, the ROS2 version of this system; where this version differs, the text says so. "Acceptance run" below is the 300 s acceptance capture on the Husky (27 November 2026), where most of the quoted measurements come from.

## Time domain of the published stamps

Every camera node publishes `header.stamp` (= `metadata.camera_timestamp`) as the exposure start, on the host `CLOCK_REALTIME` (UTC). How the camera clock is mapped onto it is the time domain, published latched on `~time_domain` and stored in the provenance of every frame:

| Domain | Meaning |
|---|---|
| `ptp_utc` | camera clock PTP-locked and on UTC, used as is |
| `ptp_tai_corrected` | PTP-locked on TAI, −37 s applied |
| `sw_calibrated` | camera clock mapped by the software `TimestampCalibration` (below) |
| `uncalibrated` | dummy adapter; a real camera in this state publishes nothing |

Rules common to both drivers:
- A stamp not tied to the host clock is never published. A failed calibration returns an uninitialized model; `beginAcquisition()` tries 3 times, 5 s apart, then fails init, and the node exits and is respawned. Publishing camera-uptime stamps instead would misplace every follower, since the Basler is the master of all pairing.
- Runtime guard: a frame whose stamp is more than `~max_stamp_host_diff` (1 s) from the host wall clock is dropped and counts as an error. It catches a PTP clock lost or stepped mid-session and a calibration still catching up with a clock step. Healthy values are tens to a few hundred ms (exposure plus transfer).
- Only frames the driver really delivered are published: non-empty image, non-zero stamp. A grab timeout is an error, never a frame; otherwise the node's pre-filled 640×480 test pattern, with stamp 0, would end up in the recording.

## Basler: one exposure per software trigger

pylon registers `CAcquireContinuousConfiguration` on every Instant Camera by default, and its `OnOpened()` turns all triggers off. `ExecuteSoftwareTrigger()` then does nothing and the camera free-runs: on the Husky it ran at about 27 fps (~830 Mbit/s of 1600×1200 YUV422, 89–95 % of the shared GigE link), the FLIR on the same link lost packets about once per second, and `GrabStrategy_LatestImageOnly` returned the newest of those frames, unrelated to the trigger.

What the driver does:
- `initCamera()` registers `CSoftwareTriggerConfiguration` before `Open()`: FrameStart trigger on with source Software, every other trigger selector off, AcquisitionMode Continuous. The trigger settings of every selector are read back and logged, with a warning if the active one is not On/Software.
- One trigger, one frame (`triggerAndRetrieve()`, used for acquisition, calibration and the PTP probe): results already queued are discarded before each trigger. A frame that arrives after its `RetrieveResult()` timed out would otherwise be returned for the next trigger, and every later frame would lag its trigger by one frame. The grab strategy stays `LatestImageOnly`, which then returns the same frame as `OneByOne` but bounds the output queue to one result.
- `RetrieveResult` waits 1000 ms and returns on timeout: exposure ≤ 100 ms + transfer (~31 ms at line rate, ~70 ms paced) + trigger latency (< 1 ms) leaves more than 4× margin. The throwing variant would stop pylon's grabbing, and with a real trigger one lost frame would then fail every later grab until the error budget respawned the node (~45 s without the master camera). Grabbing is restarted if another exception stopped it.
- `~software_trigger:=false` (launch `visible_software_trigger`) restores pylon's free run, for A/B tests only; no host reference is meaningful then.
- The fisheye Baslers use the same adapter and are triggered too. A long exposure lowers their effective rate instead of losing triggers, since each frame is received before the next timer tick. This has not been tested on the fisheye cameras yet.
- Expected trade-off, not measured: auto exposure, gain and white balance adjust once per second instead of ~27 times, so they need several seconds after a sudden light change.

**Exposure and gain limits.** Auto exposure is capped at 100 ms (`AutoExposureTimeAbsUpperLimit`, hard-coded `max_exposure_time`) to limit motion blur; the timing budgets here and in [pairing.md](pairing.md) assume it. HITOS has no such cap. With the camera's `GainMinimum` auto-function profile, the auto functions raise the exposure first and the gain only once the exposure is at its cap, so the cap sets the blur and the gain ceiling (`AutoGainRawUpperLimit`, hard-coded `max_gain_raw`) sets the noise; beyond both the image gets darker. `max_gain_raw` is 95, the maximum of the acA1600-60gc, so the gain is not limited (95, the camera's maximum): in the night images a lower ceiling would only darken what the street lights illuminate, because the unlit areas hold no signal to amplify. Measured on the outdoor capture of 30 November 2026 (focal length 3558 px from the intrinsic calibration, `conf/visible_params.yaml`; per-frame estimate with test_utils `scripts/acceptance/blur_estimate.py`): by day the exposure stays around 5 ms and the blur is a few pixels; at night, at the cap, steering corrections at 0.5 m/s blur ~6–8 px and turns tens of pixels.

The gain of every frame is stored in its yaml (`gain`): on the acA1600-60gc it is the raw value of GainSelector All (0..95, analog 1..3 plus digital), read from the frame's `ChunkGainAll`, an integer node.

## Basler: exposure start as calibration reference

The acA1600-60gc has no PTP, so its stamps always come from the software calibration. With the real trigger the camera latches its timestamp at FrameStart, right after `ExecuteSoftwareTrigger()`, so the host reference of each sample is the host time right before the trigger call. The online updates use the same estimator. A reference at the midpoint between trigger call and frame reception would be biased late by half of exposure + readout + transfer, up to ~85 ms at the exposure cap, varying with scene brightness.

Calibration: 2 s settle, then 30 samples 250 ms apart, each waiting for its frame before the next trigger. A timeout skips the sample; any other exception aborts the attempt without leaving `CameraAdapter::init()`. The FLIR fallback calibration uses the midpoint of trigger call and reception (30 samples 100 ms apart).

A Basler with `GevIEEE1588` (not the acA1600-60gc; possibly the fisheye ace 2 cameras when a launch leaves `use_ptp` at its default `true`) gets one probe frame. Being triggered, its stamp must be within ms of the trigger: within 500 ms of host time gives `ptp_utc`, within 500 ms after subtracting 37 s gives `ptp_tai_corrected`, anything else the software calibration. Without the probe an unlocked clock would hit the 1 s guard on every frame and the node would respawn forever.

## GigE stream pacing

The Basler and the FLIR share one 1 GbE port (`enp1s0`) through a switch. With the Basler triggered, the average load is small; the problem is burstiness:

| Camera | Frame | Rate | Average | Unpaced burst |
|---|---|---|---|---|
| Basler acA1600-60gc, 1600×1200 YUV422 | 3 840 000 B | 1 Hz | 3.84 MB/s | ~31 ms at line rate, once per second |
| FLIR A68, 640×480 Mono8 | 307 200 B | 30 Hz | 9.2 MB/s | ~2.6 ms every 33 ms |

Together ~13 MB/s, about 11 % of the link. But about one FLIR frame per second overlaps the Basler burst: the switch port towards the host is then offered 2 Gbit/s, up to a whole FLIR frame (~0.3 MB) waits in the switch buffer, and what does not fit is dropped ("Image incomplete … status 3"). The inter-packet delay `GevSCPD` spreads each burst so that both together stay below the link rate.

Arithmetic (implemented in `camera_adapter.h`, namespace `gige`): `GevSCPSPacketSize` P counts the IP datagram (20 B IP + 8 B UDP + 8 B GVSP header + payload); on the wire each packet adds 38 B (Ethernet header 14, FCS 4, preamble/SFD 8, inter-frame gap 12), and at 1 Gbit/s a byte takes 8 ns. Capping a stream at T Mbit/s:

    period = (P + 38) · 8 / T  [µs]          gap = period − (P + 38) · 8 / 1000  [µs]

Budget: Basler ≤ 450 Mbit/s plus FLIR ≤ 250 Mbit/s is at most 70 % of the link even when both bursts overlap.

| Stream | Packet | Period | Gap | Frame on the wire |
|---|---|---|---|---|
| Basler @ 450 Mbit/s | 1500 B (1464 B payload, 2623 packets) | 27.34 µs | 15.04 µs = 1880 ticks @ 125 MHz | 71.7 ms |
| Basler @ 450 Mbit/s | 8192 B (8156 B payload, 471 packets) | 146.3 µs | 80.47 µs = 10059 ticks | 68.9 ms |
| FLIR @ 250 Mbit/s | 1500 B | 49.22 µs | 36.91 µs | 10.3 ms (31 % of 33 ms) |
| FLIR @ 250 Mbit/s | 8192 B | 263.4 µs | 197.5 µs | 10.0 ms |

A paced Basler frame (≤ 100 ms exposure + ~70 ms) stays far inside its 1 s period and the 1 s grab timeout.

The parameter is a rate (`gev_max_throughput_mbps`), not a fixed `GevSCPD`, because the right delay depends on the packet size actually used (1500 and 8192 B differ 5× in wire time per packet), and that is negotiated at run time. `gev_packet_delay` sets a raw value when needed.

Jumbo frames do not pass end to end: `enp1s0` received 1511 B per packet on average (`/proc/net/dev`) although both SDKs probe the packet size, and in the acceptance run Spinnaker's discovery reported a path maximum of 1440 B. Forcing 8192 B on such a path would lose every frame, so:
- Basler: `-1` keeps the size pylon probes at `Open()`. pylon's `AutoPacketSize` may renegotiate it at `StartGrabbing()`; the driver then recomputes `GevSCPD` for the new size. A positive value forces the size and disables `AutoPacketSize`.
- FLIR: 8192 B is requested and capped to `GevDeviceMaximumPacketSize` after `GevDeviceDiscoverMaximumPacketSize`.

The A68 does not count `GevSCPD` in timestamp ticks: its GenICam XML defines it in microseconds (range 0–200) and has no `GevTimestampTickFrequency`. The driver reads the node's unit (µs, ns and ms act as a 1 MHz, 1 GHz and 1 kHz tick) and falls back to `GevTimestampTickFrequency` only without one. Assuming 1 GHz ticks would saturate at 200 µs per packet, ~45 ms per frame, too slow for 30 Hz.

Configuration in use: Basler paced at 450 Mbit/s, FLIR unpaced (`lwir_gev_max_throughput_mbps -1`). It gave 0 incomplete FLIR frames in 300 s in the acceptance run; FLIR pacing at 250 Mbit/s remains available. The host NIC (ring and socket buffers) is tuned by test_utils' `nic_tuning` service; the fisheye launch sets no stream parameters.

## Stream statistics

Every 60 s and at `endAcquisition()` each driver logs `[STREAM-STATS]`: its own counters first (frames ok, incomplete, timeouts, errors), which are authoritative, then the SDK counters for reference. The Spinnaker 3.1 data-stream counters are not reliable on the A68 although their names match the XML in `FLIR_GenTL.cti`: in the acceptance run `StreamReceivedFrameCount` stayed 0 while frames flowed and `StreamLostFrameCount` (unsigned) read back as minus the packet count. Unreadable counters print `n/a`, negative ones `invalid`; `StreamPacketResendRequestSuccessCount` is not printed because the producer XML maps it onto the request-count register.

## FLIR: PTP only with a verified lock

An unlocked A68 free-runs on its uptime clock, and it steps its clock only when it achieves lock, typically when it boots with the grandmaster already running; a power cycle with the PTP master running usually locks it. A writable `ptpMode` therefore proves nothing: without a lock check, `header.stamp` would be device uptime (`camera_timestamp` ≈ 3650 s). The driver uses PTP only with evidence that the stamps are right.

Init:
- `ptpMode=Automatic`, written only if different, so a respawn does not restart a servo that is already locked. A missing or unwritable `ptpMode` falls back to the software calibration instead of failing init.
- `ptpServoStatus` (after `ptpDataSetLatch`) is polled up to 10 × 2 s; only `Locked` keeps PTP.
- `[PTP-DIAG]`: a read-only dump of the PTP registers the A68 has (`ptpTimescale`, `ptpUtcAvailable`, `ptpMasterOffsetNs`, `ptpClockAccuracy`, …), names from its GenICam XML (`~/.config/spinnaker/xml/A68_M0000726_GenICam.xml` on the robot).
- Heartbeat enabled with a 3 s timeout, so a crashed process releases the camera well before the 10 s respawn delay. Spinnaker 3.1 has these nodes in the camera node map; HITOS only looks in the TL device node map. Both are tried.

Timescale probe, once acquisition starts with a lock. The quantity is the frame latency L = host time when `GetNextImage()` returned − camera stamp, i.e. the age of the published stamps. For a camera clock on host time, L is integration and readout (< 33 ms) + transfer (2.6 ms unpaced) + delivery, plus up to a few frame periods of `NewestOnly` buffering: tens of ms. In the acceptance run the software fit found host − camera = 22 ms, and a driver measurement gave a 40 ms median.
- 5 warm-up frames are discarded, L is collected over 15 frames (at least 10 required), and the median is classified: within [−20, +250] ms → `ptp_utc`; within it after adding 37 s → `ptp_tai_corrected`; otherwise not trusted → software calibration.
- The lower bound leaves room for host clock slewing and phc2sys transients. 250 ms is ~7 frame periods and far inside the node's 1 s guard, so an accepted clock never makes the node drop frames and respawn in a loop.
- One frame is not enough. The first frame after `BeginAcquisition()` can arrive ~640 ms after its trigger: in the acceptance run a single-frame probe compared its stamp with the host time before the trigger, reported "camera − host = 641.5 ms" and rejected a correctly locked clock.
- For diagnosis only, the probe also logs the clock offset read directly with `TimestampLatch`/`TimestampLatchValue` (best of 5 GVCP round trips), which separates clock offset from delivery latency.

While PTP is used:
- The same median over every 30 frames (~1 s) must stay in the window. Two failed windows in a row switch to the software calibration before the next grab (`TIME DOMAIN CHANGE: ptp_utc -> sw_calibrated: <reason>`, ~5 s without frames while it calibrates). If that calibration fails, frames are refused and the error budget respawns the node. There is no automatic way back to PTP; a respawn probes again.
- `ptpServoStatus` is re-read every ~10 s and changes are logged.
- The node compares the time domain after every grab and republishes `~time_domain` on a change.

## FLIR: frame timeouts and FPN calibration pauses

- The frame wait is 1000 ms. At 30 Hz a frame is due every 33 ms, and a longer wait (5 s) would stall the single-threaded node; 1 s still covers the pauses below. Init and calibration keep their 5 s waits.
- After a timeout the late frame may still arrive; with `NewestOnly` it would be returned for the next trigger, and every later trigger would get the previous trigger's frame (a one-frame lag that also biases the software calibration by ~33 ms). The next acquisition discards what is buffered once before triggering; the normal path is unchanged.
- Each image is released exactly once, so an exception in the release cannot escape `acquireImage()` and bypass the error budget.

In the acceptance run two consecutive 1 s timeouts occurred 34 s after start with a continuous `frame_counter`: a pause, not frame loss, probably due to the A68's automatic flat-field (FPN) recalibration closing its internal shutter. The driver logs this read-only; nothing is enabled or changed:
- at init, `[NUC] autoShutterMode=… autoShutterMinDelay/MaxDelay … autoShutterMaxTempDiff … flatfieldCalibrationStatus=… shutterState=…`;
- on a timeout, whether `flatfieldCalibrationStatus=InProgress` or `shutterState=Closed` explain it (NoCache registers, so the reads are live), and on the first frame after such a pause how long it lasted.

A ~2 s NUC costs 2 of the 30 errors of the LWIR budget. The camera also offers GigE events `EventFPNCalibrationStart/End` (they need event notification) and the `flatfieldCalibrationFPN` command for a manual NUC; neither is used.

## Self-recovery

The camera nodes are `respawn="true"`, not `required="true"`, so a camera failure does not end the whole capture. Init failures exit the node with code 1 (no exception escapes the constructor), grab failures count against an error budget, and the close paths do not throw from destructors.

- Respawn delays: Basler 15 s, FLIR 10 s. Each delay exceeds the camera's heartbeat timeout (Basler 10 s, FLIR 3 s), so a crashed predecessor has released the control channel when the new process opens the camera. The Basler timeout is set through pylon's TL `HeartbeatTimeout`, which also programs the camera; HITOS found 3 s too tight under start-up CPU load. It must stay below the respawn delay, or the new process collides with the old GVCP session (error 0xE1018006).
- Error budget `~max_consecutive_errors`: every frame not published (grab failure, zero stamp, stamp beyond the 1 s guard, unsupported image type) counts, a published frame resets the count. At the limit the node stops its timer and exits with code 1; the respawn re-opens and re-calibrates the camera and, on the FLIR, re-checks PTP. Init exceptions are caught in `main()` (exit 1), and a shutdown requested during the long init returns before advertising.

| Camera | Budget | Broken frames | Camera silent (1 s grab timeout each) |
|---|---|---|---|
| Visible, 1 Hz | 10 | ~10 s | 10–20 s |
| LWIR, 30 Hz | 30 | ~1 s | ~30 s |

The code default is 10 (used by the fisheye cameras); `<= 0` disables it.

Init retries on the Basler: enumeration 5 × 3 s until the configured IP is present (four cameras share this NIC), `CreateDevice` + `Open()` 5 × 3 s (the XML download fails right after a power cycle; `Open()` fails while a dead predecessor holds the channel). The FLIR close path copes with a partial init.

`img_name` across respawns. The buffer handlers name every file of a frame after the visible camera's `img_name`, so a counter restarting at 0 in a respawned process would overwrite that session's files.
- The launch file sets `~next_img_index` to 0 for each camera node. roslaunch applies parameters once, at launch start; a respawn only restarts the process.
- The node starts at `~next_img_index` (`Resuming img_name at N`) and before each grab keeps the parameter ahead of the next index, reserving blocks of `ceil(frame_rate)` indices (~1 parameter write per second). Every index handed out is below the stored value, so a successor never reuses one.
- A respawn leaves a gap of up to one block (none for the 1 Hz visible camera, up to 29 for the LWIR). Gaps are harmless, overwrites are not.
- A new roslaunch starts at 0 again, in a new session folder ([dataset.md](dataset.md#session-folder)). A node started without the parameter (rosrun) starts at 0, and a later rosrun of the same name continues its numbering. XmlRpc integers are 32 bit: ~2.27 years of frames at 30 Hz.

## Software timestamp calibration

`src/core/utils/timestamp_calibration.h` maps a camera clock to host `CLOCK_REALTIME`; the Basler always uses it, the FLIR when PTP is not verified. Model:

    host = ref_host + offset + slope · (cam − ref_cam)

The reference point is the centroid of the initial samples and moves to the centroid of the slope window at every slope recalculation, with exact integer shifts. `offset` stays a small residual and `cam − ref_cam` a few tens of seconds, whatever the epoch of the camera clock: uptime (Basler, ~1e13 ns) or PTP/UTC (FLIR, ~1.8e18 ns). A model `host = offset + slope · cam` would be evaluated 1.8e18 ns away from its data on the FLIR, where a 1e−5 slope change moves the offset by 1.8e13 ns: small errors, meaningless parameters. The log gives interpretable values, for example "Host-camera: 22.013 ms, Slope: 1-0.28 ppm".

- Initial calibration: 30 samples, slope fixed to 1 through their centroid. Over ~7 s with up to ~30 ms of jitter the regression slope is too noisy (it is only logged); crystals are within tens of ppm of 1.
- Online: the offset follows an EMA (α 0.05) of each accepted error. The slope comes from a regression over 50 samples taken at least 1.9 s of camera time apart (~100 s for any rate ≥ 0.5 Hz); a window of consecutive samples would span 1.7 s at 30 Hz, where 0.2 ms of jitter gives tens of ppm of regression noise. The slope is recalculated every 10 window samples during the first 100 and while drift is detected, every 25 afterwards; cadence and blend factor count window samples, so they do not depend on the frame rate.
- The slope is clamped to ±200 ppm (camera and host crystals drift < 100 ppm each), which also bounds the offset lag of a wrong slope to 0.2 ms/s ÷ 0.05 = 4 ms at 1 Hz. Without a clamp the drift detector can ratchet the slope (HITOS reached 1.003, a permanent −40 ms error). The clamp keeps the model on the blended target at the window centroid; blending the clamped slope with the regression's own intercept would make the prediction jump by seconds on hour-long camera clocks (offline: 1 h clock, regression slope 1.02, −9340 ms at the centroid instead of the intended +8.5 ms).
- A sample is accepted if its error is within max(100 ms, |mean| + 3σ) of the earlier accepted errors only; anomalies are kept apart, so a jump cannot widen its own threshold. The error history is cleared after each slope recalculation, so stale errors do not re-trigger the drift detector.
- Host clock steps: every frame compares `CLOCK_REALTIME − CLOCK_MONOTONIC` with the previous frame. Slewing leaves it unchanged; a step (chrony `makestep`, GNSS time arriving late, `date -s`, a leap second) changes it by the step. A change ≥ 1 ms moves the reference point by the same amount, so the stamps follow the new host time from that frame on (`Host clock stepped by …`), and the sample taken across the step is not learned. Learning a step from the errors instead would absorb it at 5 % per frame: offline, a 0.5 s step gave ~700 frames more than 1 ms off (up to 500 ms) and a 14–16 ms bias for more than 10 minutes, enough to pair the visible master with the neighboring LWIR frame. `test/test_timestamp_calibration.cpp` (simulated 1 Hz Basler, reported and unreported steps from 5 ms up to a 2.4-year RTC correction) checks that a reported step leaves no frame more than 1 ms off and an unreported one at most 3.
- Steps the host does not report (a jump of the camera clock): 3 consecutive anomalies of the same sign correct the offset by the median of the run, which is exact for a step, and clear the slope window. A sample accepted only by the drift detector (error trend > 2 ms per sample) also clears the window: mixing samples from both sides of a jump fakes slopes of several hundred ppm. 20 consecutive anomalies force an aggressive recalculation.
- Logs are throttled by host time: summary every 60 s, trace every 300 s.

Offline check of the reference-point model alone (synthetic, without the clock-step handling and the ±200 ppm clamp): on a FLIR-like clock (UTC scale, 30 Hz, 0.17 ms jitter, 600 s) the error stayed at 0.095 ms max while the slope estimate ranged over −0.37…+0.06 ppm, against −7.98…+3.70 ppm for the model without a reference point; on a Basler-like clock (1 h uptime, +40 ppm, 1 Hz, 1800 s) both models gave the same errors and slope range (0.56 ms max; α_slope 0.01 converges slowly).

## Phase-aligned trigger of the visible camera

The master's mid-exposure (stamp + exposure/2) is the pairing target of every follower. The Ouster is phase-locked to PTP time, so its sweep crosses the camera crop at fixed phases of every 100 ms. Triggering the visible camera so that its mid-exposure lands on a grid of the same clock makes the paired scan cross the camera FOV at the camera's mid-exposure ([pairing.md](pairing.md#crop-box-and-ouster-phase-lock)). The camera code knows nothing about the Ouster; both follow the synchronized host clock.

Planner (`src/core/utils/trigger_aligner.h`, ROS-free):
- grid T_k = k · period + phase of the host wall clock; trigger = T − expected exposure / 2 − latency;
- expected exposure = the previous frame's (auto exposure moves slowly); latency = EMA (α 0.2) of published stamp − host time of the trigger call, i.e. everything between the driver call and the exposure start, in the published time domain; samples more than 10 ms off the estimate are ignored, 3 in a row reset it;
- the first target is the first grid point the trigger can still meet (≥ 5 ms ahead). A trigger time already past (overrun, or the clock stepped forward) moves the target by whole periods (counted as skipped; more than one period also counts as a resync); a target more than a period ahead (clock stepped backward) re-synchronizes the grid to now.

Node (`~trigger_align_period`, `~trigger_align_phase`): a one-shot `ros::WallTimer` wakes 20 ms before the instant, and the callback sleeps the rest with a relative (steady) sleep. ROS timers fire with ~ms jitter, and an absolute wall-clock sleep could hang as long as a backward clock step; if the instant moved more than 40 ms into the future meanwhile, the trigger is re-planned. The `~next_img_index` write happens before the fine wait, so it is not part of the measured latency. `[TRIGGER-ALIGN]` reports every 60 s.

Simulation (`test/test_trigger_aligner.cpp`; latency 0.4 ± 0.1 ms, exposure 3.5 ms, transfer 70 ms, wake-up jitter 0–0.15 ms):

| Case | Mid-exposure phase error |
|---|---|
| steady, 300 frames | median \|e\| 0.079 ms, max 0.242 ms (first frame 2.2 ms: nothing learned yet) |
| exposure 3.5 ↔ 40 ms every 20 frames | other frames ≤ 0.228 ms; the frame after a jump 18.4 ms (half the change) |
| latency 0.4 → 15 ms | 14.7 ms for 3 frames, then −0.05 ms |
| host clock +2.5 s / −1.7 s | next frames within 0.2 ms, 2 resyncs |
| one 1.2 s processing overrun | 1 skipped period, next frame aligned |
| period 0.5 s, phase 0.25 s | max \|e\| < 0.5 ms |

Enabled for the Multispectral visible camera (period 1/`output_frame_rate` = 1 s, phase 0; `visible_trigger_align_period:=0` restores the plain timer). The FLIR and the fisheye cameras keep the plain timer. For tests without hardware the dummy adapter emulates trigger latency, exposure and transfer through `DUMMY_*` environment variables.
