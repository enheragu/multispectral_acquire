# multispectral_acquire_gui

Flask + Socket.IO web page to watch and start/stop one capture rig built on `multispectral_acquire`. One code base serves both rigs; camera names, topics, port and namespace come from ROS parameters in the launch file. The GUI only **consumes** topics and parameters that the capture nodes already publish; it never reaches into them and publishes nothing. Start/Stop call the rig's recording owner (`<rig>/recording_control/set_recording`, std_srvs/SetBool), the only node that publishes `/<rig>/recording_enabled`.

## Features

Layout and look of the HITOS acquisition GUI (`ros2` branch): header with the ARVC logo, title, rig subtitle, acquisition state and Start/Stop; a stats strip (Hz, frames, saved per stream); one image card per stream; dark theme by default. Husky additions are kept small: a dataset disk badge, one sync indicator per card and a session line.

- **Live preview** of two cameras and one LiDAR image as MJPEG (`/stream/camera1|camera2|lidar`): only the newest frame is sent, a slow viewer skips frames, nothing queues on the server, and a frame is converted/encoded only when someone watches (once for all viewers). Socket.IO only carries a small stats message every second.
- **Acquisition status**: IDLE / READY (images flowing) / RECORDING / RECORDING REQUESTED (no images) / **NOT RECORDING** (recording on, but the rig's storage monitor says the dataset disk is not writable, so nothing is written). The recording state is the owner's latched topic (unknown until a value is seen); Start/Stop show the owner's answer, or that its service is not available (nothing is changed then).
- **Dataset disk** badge next to the state, from the rig's storage monitor: DISK OK / LOW SPACE / NO DISK / READ-ONLY / DISK ERROR, `DISK ?` before the first message, DISK SILENT when the monitor stops reporting; red whenever the disk is not writable (nothing is written). Free space and detail in the tooltip.
- **Stats strip**: per stream the preview rate, the messages received and the frames saved in this session (the rig's master buffer handler decides which frames are written and every stream of the rig writes the same ones, so `saved` is that count). Below it one **session line**: session folder, last recorded frame and, only when it happens, the frames not written while recording was on (reasons in the tooltip).
- **Sync indicator per image card**: one pill, the worst of `Clock` (camera time domain), `Pairing` (time source of the buffer handler), `Frame loss` (frames lost between camera and ROS, LWIR) and `Ouster PTP` (LiDAR). The camera clock is judged against the time base expected for that camera (`~<stream>_expected_time_domain`): PTP for the FLIR, `sw_calibrated` for the Basler cameras, which have no PTP by design. Green `synced`; amber when degraded (`SW clock` = a camera expected on PTP fell back to sw_calibrated, `arrival pairing`, `loss x %` at or above `~frame_loss_warn_pct`, PTP guard silent, a status not reported yet); red for `uncalibrated`, `PTP unlocked` or `no images`. Every item with its explanation is in the tooltip, and a tap shows it (phones have no tooltips).
- **LiDAR selector** in the LiDAR card header (only topics from `~lidar_topic_options`).
- Dark (default) / light theme saved per browser; on a phone the cards stack and the header keeps state and buttons on one row.

Software versions are not shown here: they are stored in the session yaml and shown by the web manager.

## Preconfigured variants

| Variant | Port | Launch | Streams |
|---------|------|--------|---------|
| Multispectral | 5051 | `multispectral_gui_launch.launch` | LWIR + Visible + cropped LiDAR images |
| Fisheye | 5052 | `fisheye_gui_launch.launch` | Frontal + Rear + LiDAR 3D projection / raw images |

```bash
roslaunch multispectral_acquire_gui multispectral_gui_launch.launch   # port 5051
roslaunch multispectral_acquire_gui fisheye_gui_launch.launch          # port 5052
```

In production they run as `multispectral_gui.service` / `fisheye_gui.service` (test_utils `systemctl_services/`).

## Status sources

All are existing topics/parameters of the capture rig (relative names resolve in the GUI's rig namespace, `/Multispectral` or `/Fisheye`):

| Shown as | Source | Type |
|----------|--------|------|
| preview, Hz, frames | `~camera1_topic`, `~camera2_topic` (`*_sync` of the buffer handlers), `~lidar_topic` | ImageWithMetadata / Image / CompressedImage |
| recording state | `~recording_control_topic` (`/<rig>/recording_enabled`) | std_msgs/Bool, latched by the recording owner |
| Start/Stop | `~recording_service` (default `recording_control/set_recording`) | std_srvs/SetBool service of the recording owner |
| dataset disk | `~storage_monitor_ns` (default `storage_monitor`): `storage_status`, `disk_writable`, `storage_info` | latched String / Bool / JSON ([contract](../multispectral_acquire/README_session_services.md)) |
| sync: Clock | `~<stream>_time_domain_topic`, default `<camera>/time_domain` next to the camera topic; expected values `~<stream>_expected_time_domain` (comma separated, default `ptp_utc,ptp_tai_corrected`; the launch files set `sw_calibrated` for the Basler cameras) | latched String: `ptp_utc`, `ptp_tai_corrected`, `sw_calibrated` (ok when expected or PTP, otherwise degraded), `uncalibrated` (bad) |
| sync: Pairing | `~<stream>_time_source_topic`, e.g. `/Multispectral/buffer_lwir/time_source` | latched String: `header` (ok), `arrival` (degraded) |
| sync: Frame loss | `~<stream>_frame_counter_topic`, full-rate topic, e.g. `/Multispectral/lwir_camera/image_with_metadata` | ImageWithMetadata: gaps in `metadata.frame_counter`, % over `~frame_loss_window_sec` (60 s), degraded from `~frame_loss_warn_pct` (0.5 %) |
| sync: Ouster PTP | `~<stream>_ptp_status_topic`, e.g. `/ouster/ptp_guard/status` | latched JSON of husky_manager `ouster_ptp_guard.py` |
| session folder | parameter `<~session_metadata_node>/output_path` (default node `session_metadata`), re-read every `~session_poll_sec` (2 s) | string |
| saved / not written | `~frame_record_topic` of the master buffer handler (`buffer_visible/frame_record`, `buffer_frontal/frame_record`) | JSON per master frame: `img_name`, `recorded`, `reason` |

`<stream>` is `camera1`, `camera2` or `lidar`; an empty topic leaves that item out. Frame loss follows the rules of test_utils `probe_sensors.py`: a counter lower than the previous one is a restart (or the 16-bit GigE block id wrapping), not loss. It is on for the LWIR only (~1 % of a core for 30 Hz x 300 KB); the visible/fisheye full-rate frames are several MB each.

The saved count comes from a topic that is not latched: it covers what this GUI saw (since the GUI started or the session changed; the session line's tooltip says since when).

Other parameters: `~gui_title` (Husky Acquisition GUI), `~gui_subtitle` (the rig: Multispectral / Fisheye Camera System — ARVC/EEHA), `~<stream>_name` (the stats labels drop a trailing ` Camera` / ` Image`), `~lidar_topic_options` (`[{topic, label}]`; a rig without LiDAR preview sets `~lidar_topic` to `''` and the options to `[]`), `~flask_host`, `~flask_port`, `~preview_max_width`/`~preview_max_height` (800/600, previews are only shrunk, keeping the aspect ratio), `~preview_jpeg_quality` (80), `~storage_stale_sec` (15).

## Structure

| File | Description |
|------|-------------|
| `multispectral_control.py` | Flask app: page, `/start` `/stop` `/toggle`, MJPEG `/stream/<name>`, Socket.IO |
| `multispectral_ros_ac.py` | ROS back end: preview streams, health topics, session, recording switch, stats loop |
| `health.py` | Health summaries (frame loss, time domain/source, PTP, sync indicator, storage, acquisition status, session); no ROS |
| `preview.py` | Latest-frame store with lazy JPEG encoding; no ROS |
| `multispectral_dummy_ac.py` | Demo back end without ROS (synthetic frames and health): `FLASK_PORT=5151 python3 -m multispectral_acquire_gui.multispectral_control` |
| `FreqCounter.py` | Message rate over a sliding window (monotonic clock) |
| `templates/index.html`, `static/` | Page; `css/theme.css` = design tokens copied from the husky_manager web manager stylesheet (same look, no run-time dependency on that package), `css/gui.css` layout (from the HITOS GUI's `local.css`), `js/gui.js` page logic, `js/ui-core.js` theme toggle, `js/socket.io.min.js` (v4 client), `arvc_logo.png` |

## Tests

```bash
# unit tests (no ROS, no Flask; numpy + OpenCV only)
python3 -m unittest discover -s multispectral_acquire_gui/test -p 'test_*.py'

# smoke test of both GUIs on a PRIVATE master (sourced workspace with multispectral_acquire
# messages and this package, Flask, Flask-SocketIO)
python3 multispectral_acquire_gui/test/smoke_test_gui.py -v
```

`smoke_test_gui.py` starts its own roscore on a free port (never 11311), `test/synthetic_rig.py` (all the status topics above in a known state, both rigs) and both GUIs with their launch files on ports 5151/5152 (`GUI_SMOKE_PORTS`), then checks the pages, MJPEG frames, the stats message, the recording buttons (through a stand-in recording owner for the Fisheye rig only; the GUIs must never publish the recording topics) and the LiDAR selector. With Chrome/Chromium installed it also checks the rendered page (dark by default, stats labels fit, no sideways scrolling); `GUI_SMOKE_SHOTS=<dir>` saves desktop (dark, light), phone and Fisheye screenshots. `synthetic_rig.py` can also be run by hand against a private master to work on the page.

## Screenshots

Multispectral rig (dark and light theme), Fisheye rig and a phone (the animation scrolls the page; click it for the full-height capture):

<p align="center">
  <img src="../media/gui_multispectral_desktop_dark.png" width="48%" alt="Multispectral GUI, desktop, dark theme"/>
  <img src="../media/gui_multispectral_desktop_light.png" width="48%" alt="Multispectral GUI, desktop, light theme"/>
  <img src="../media/gui_fisheye_desktop_dark.png" width="64%" align="top" alt="Fisheye GUI, desktop, dark theme"/>
  <a href="../media/gui_multispectral_phone_dark.png"><img src="../media/gui_multispectral_phone_dark.gif" width="30%" alt="Multispectral GUI on a phone, scrolling"/></a>
</p>

## Dependencies

`pip install -r requirements.txt` (`flask`, `flask-socketio`, `opencv-python`, `numpy`); the robot runs Flask 2.2.3, Werkzeug 2.2.3, Flask-SocketIO 5.4.1.
