# multiespectral_acquire_gui

Flask + SocketIO web GUI to control the capture of `multiespectral_acquire` and to watch its cameras. The title, the camera names, the topics, the host and the port are ROS parameters; the recording topics are fixed to the `/Multiespectral` namespace.

**Contents:** [Features](#features) · [Launch](#launch) · [Screenshots](#screenshots-hitos) · [Dependencies](#dependencies) · [Structure](#structure)

## Features

- Start, stop or toggle recording: the GUI publishes `std_msgs/Bool` on `/Multiespectral/recording_enabled` and follows the topic when another node, such as the `hitos_setup` web manager, publishes on it. On Ctrl+C (`SIGINT`) it publishes `false` before exiting.
- Live images of two cameras (`ImageWithMetadata` topics) and of one LiDAR image (`sensor_msgs/Image`), served as MJPEG streams (`/stream/camera1`, `/stream/camera2`, `/stream/lidar`). Each stream sends only the latest frame, so a slow client gets fewer frames instead of a growing queue.
- Frame rate, frames received and frames received while recording, per stream, sent over Socket.IO once per second.
- LiDAR panel shown only while its topic exists (checked again every few seconds), with a selector among `lidar_topic_names` / `lidar_topic_labels`.
- Status badge: `IDLE` (no images), `READY` (images, not recording), `RECORDING REQUESTED` (recording on, no images yet), `RECORDING` (recording on, images flowing), and the warning `⚠ NO GRABA — disco no montado` when the compositor reports `NO_DISK` on `/Multiespectral/recording_status`.
- Light and dark themes, on the stylesheet and scripts of the `hitos_setup` web manager (served from `/hitos_static/`).

## Launch

The package ships one generic launch file:

```bash
ros2 launch multiespectral_acquire_gui multiespectral_gui_launch.launch.py
```

| Argument | Default | Notes |
|----------|---------|-------|
| `gui_title` | `Camera Acquisition GUI` | page title |
| `flask_host` | `0.0.0.0` | `::` listens on IPv6 and IPv4 |
| `flask_port` | `5000` | |
| `namespace` | `camera` | namespace of the node; the recording topics stay in `/Multiespectral` |
| `camera1_topic`, `camera1_name` | `/camera1/image`, `Camera 1` | first camera (`ImageWithMetadata`) |
| `camera2_topic`, `camera2_name` | `/camera2/image`, `Camera 2` | second camera (`ImageWithMetadata`) |
| `lidar_topic`, `lidar_name` | empty, `LIDAR` | LiDAR image (`sensor_msgs/Image`); empty hides the panel |

On HITOS, `hitos_camera_gui.service` starts `hitos_setup/launch/camera_gui.launch.py` instead. It runs the node in `/Multiespectral` on `::` port **5051**, titled `HITOS Acquisition GUI`, with the LWIR and visible `_sync` topics as cameras and the cropped reflectivity, signal and near-IR images as LiDAR options. The node's own parameter defaults are also these HITOS topics.

## Screenshots (HITOS)

The layout adapts to desktop and mobile screens and has light and dark themes. On the desktop the cameras sit side by side with the status cards; on a phone they stack vertically.

### Desktop

<table>
<tr>
  <th align="center">Light theme</th>
  <th align="center">Dark theme</th>
</tr>
<tr>
  <td><img src="../media/acquisition_gui_desktop_light.png" width="420" alt="Acquisition GUI desktop — light"></td>
  <td><img src="../media/acquisition_gui_desktop_dark.png" width="420" alt="Acquisition GUI desktop — dark"></td>
</tr>
</table>

### Mobile

<table>
<tr>
  <th colspan="2" align="center">Light theme</th>
</tr>
<tr>
  <td><img src="../media/acquisition_gui_phone_light_1.png" width="160" alt="mobile light 1"></td>
  <td><img src="../media/acquisition_gui_phone_light_2.png" width="160" alt="mobile light 2"></td>
</tr>
<tr>
  <th colspan="2" align="center">Dark theme</th>
</tr>
<tr>
  <td><img src="../media/acquisition_gui_phone_dark_1.png" width="160" alt="mobile dark 1"></td>
  <td><img src="../media/acquisition_gui_phone_dark_2.png" width="160" alt="mobile dark 2"></td>
</tr>
</table>

## Dependencies

```
pip install -r requirements.txt
```

Main requirements: `flask`, `flask-socketio`, `opencv-python`, `numpy`, `pyyaml`. At run time the GUI also needs `multiespectral_acquire` (message types) and, for its stylesheet, the `hitos_setup` web manager files.

## Structure

| Module | Description |
|--------|-------------|
| `multiespectral_control.py` | Flask and Socket.IO server: page, recording routes (`/start`, `/stop`, `/toggle`), MJPEG streams |
| `multiespectral_ros_ac.py` | ROS 2 node between the GUI and ROS: publishes and follows `recording_enabled`, reads `recording_status`, subscribes to the image topics |
| `multiespectral_dummy_ac.py` | stand-in without ROS, used when the ROS 2 node cannot be imported (`rclpy`, `cv_bridge` or the `multiespectral_acquire` messages missing; host and port from `FLASK_HOST`, `FLASK_PORT`) |
| `FreqCounter.py` | rate measurement of a topic |
| `templates/`, `static/` | HTML templates and CSS/JS of the page |
