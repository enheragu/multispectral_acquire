# Multispectral Acquire

Generic metapackage for **synchronized multi-sensor data acquisition** on mobile robots. The drivers, the buffer synchronization pipeline, the storage system and the web GUI are configured through ROS parameters and launch files, so any combination of cameras and sensors can be assembled.

<p align="center">
  <img src="media/night_visible_lwir_lidar.gif" alt="Real night capture: visible, LWIR and LiDAR reflectivity frames side by side"/>
  <br/><sub>Real night capture, 30 November 2026: visible | LWIR | LiDAR reflectivity of the same synchronized frames (1 Hz, played 2.5× faster).</sub>
</p>

| Package | Description |
|---------|-------------|
| [multispectral_acquire](multispectral_acquire/) | Camera drivers (Basler, FLIR), timestamp synchronization, buffer/storage pipeline, FOV crop |
| [multispectral_acquire_gui](multispectral_acquire_gui/) | Flask + SocketIO web GUI for real-time acquisition control |
| [temperature_driver](temperature_driver/) | DHT22 temperature/humidity sensor via NodeMCU (ESP8266) |

Two ready-to-use configurations are provided as examples:

| Configuration | Launch file | Master | Followers | Namespace |
|---------------|-------------|--------|-----------|-----------|
| **Multispectral** | `multispectral_launch.launch` | Basler RGB (1 Hz) | FLIR LWIR (30 Hz, PTP), Ouster LiDAR (cropped), GNSS, odometry, IMUs, DHT22 | `/Multispectral` |
| **Fisheye** | `fisheye_launch.launch` | Basler frontal (1 Hz) | Basler rear (4 Hz), Ouster point cloud (whole), GNSS, odometry, IMUs | `/Fisheye` |

---

## Architecture: Multispectral rig

```mermaid
flowchart LR
    subgraph HW["Hardware"]
        CAM_VIS["Basler RGB<br/>(GigE)"]
        CAM_LWIR["FLIR Thermal<br/>(GigE)"]
        LIDAR["Ouster LiDAR"]
        DHT_HW["DHT22<br/>(NodeMCU · USB)"]
        GNSS_HW["GNSS receiver"]
        ODO_HW["Wheel encoders<br/>+ IMU"]
    end

    subgraph DRV["C++ Camera Drivers: core/ (ROS-independent)"]
        direction TB
        VIS_CORE["basler_adapter.cpp<br/>(Pylon SDK)"]
        LWIR_CORE["flir_adapter.cpp<br/>(Spinnaker SDK)"]
    end

    subgraph ROS_DRV["ROS Thin Layer: camera_handler_node.cpp"]
        VIS_NODE["basler_camera_handler"]
        LWIR_NODE["flir_camera_handler"]
    end

    subgraph EXT["External ROS Drivers"]
        OUSTER_DRV["Ouster driver<br/>(ouster_ros)"]
        GNSS_DRV["GNSS driver"]
        ODO_DRV["Odometry"]
        DHT_NODE["dht22_node.py<br/>(temperature_driver)"]
        IMU_DRV["UM7 driver ·<br/>Ouster IMU"]
    end

    subgraph CROP["C++ FOV Crop"]
        PC_CROP["pointcloud_crop_node"]
        IMG_CROP["image_crop_node ×4"]
    end

    subgraph BUF["Python Buffer Handlers: buffer_handler_node.py"]
        B_VIS["Buffer Visible<br/>(store_all)"]
        B_LWIR["Buffer LWIR"]
        B_LIDAR["Buffer LiDAR<br/>(1 scan pairing → crop ×5 → store ×5)"]
        B_GNSS["Buffer GNSS"]
        B_ODO["Buffer Odom"]
        B_DHT["Buffer DHT22"]
        B_IMU["Buffer IMU ×2"]
    end

    subgraph DISK["Disk: dataset_output_path / mult_session /"]
        D_VIS[("visible/")]
        D_LWIR[("lwir/")]
        D_LIDAR[("lidar_range/ · lidar_reflec/<br/>lidar_signal/ · lidar_nearir/<br/>lidar_pointcloud/")]
        D_GNSS[("gnss/")]
        D_ODO[("odom/")]
        D_DHT[("dht22/")]
        D_IMU[("imu_um7/ · imu_ouster/<br/>(+ samples.csv)")]
        D_SESS[("session_info.yaml · session_summary.yaml<br/>tf_static.yaml · ouster_metadata.json")]
    end

    subgraph CTRL["Control: GUI :5051 · session services"]
        GUI["Web GUI"]
        REC(["recording_control<br/>(set_recording)<br/>/Multispectral/recording_enabled"])
        SMETA["session_metadata"]
        SMON["storage_monitor"]
    end

    CAM_VIS --> VIS_CORE --> VIS_NODE
    CAM_LWIR --> LWIR_CORE --> LWIR_NODE
    DHT_HW --> DHT_NODE
    GNSS_HW --> GNSS_DRV
    ODO_HW --> ODO_DRV
    LIDAR --> OUSTER_DRV
    OUSTER_DRV --> PC_CROP & IMG_CROP

    VIS_NODE --> B_VIS
    LWIR_NODE --> B_LWIR
    PC_CROP & IMG_CROP --> B_LIDAR
    GNSS_DRV --> B_GNSS
    ODO_DRV --> B_ODO
    DHT_NODE --> B_DHT

    VIS_NODE -.->|master trigger| B_LWIR
    VIS_NODE -.->|master trigger| B_LIDAR
    VIS_NODE -.->|master trigger| B_GNSS
    VIS_NODE -.->|master trigger| B_ODO
    VIS_NODE -.->|master trigger| B_DHT

    B_VIS --> D_VIS
    B_LWIR --> D_LWIR
    B_LIDAR --> D_LIDAR
    B_GNSS --> D_GNSS
    B_ODO --> D_ODO
    B_DHT --> D_DHT

    GUI --> REC
    REC -.->|enable · disable| BUF

    IMU_DRV --> B_IMU
    VIS_NODE -.->|master trigger| B_IMU
    B_IMU --> D_IMU

    REC -.-> SMETA
    SMETA --> D_SESS
    SMON -.->|disk_writable| BUF

    style HW fill:#e8e8e8,stroke:#888,color:#333
    style DRV fill:#a8d5ff,stroke:#4a90d9,color:#1a3a5c
    style ROS_DRV fill:#c5e0f7,stroke:#4a90d9,color:#1a3a5c
    style EXT fill:#ddd,stroke:#999,color:#555
    style CROP fill:#a8d5ff,stroke:#4a90d9,color:#1a3a5c
    style BUF fill:#b8e6b8,stroke:#5aa55a,color:#1a3a1a
    style DISK fill:#f5deb3,stroke:#c8a050,color:#5a4010
    style CTRL fill:#ffcc99,stroke:#e6a040,color:#5a3510

    linkStyle 17,18,19,20,21,31 stroke:#e05050,stroke-width:2,stroke-dasharray:5
    linkStyle 29,33 stroke:#e6a040,stroke-width:2,stroke-dasharray:5
```

## Architecture: Fisheye rig

```mermaid
flowchart LR
    subgraph HW["Hardware"]
        CAM_FRONT["Basler Frontal<br/>(GigE)"]
        CAM_REAR["Basler Rear<br/>(GigE)"]
        LIDAR["Ouster LiDAR"]
        GNSS_HW["GNSS receiver"]
        ODO_HW["Wheel encoders<br/>+ IMU"]
    end

    subgraph DRV["C++ Camera Drivers: core/"]
        VIS_CORE_F["basler_adapter.cpp"]
        VIS_CORE_R["basler_adapter.cpp"]
    end

    subgraph ROS_DRV["ROS Thin Layer"]
        FRONT_NODE["frontal_camera_handler"]
        REAR_NODE["rear_camera_handler"]
    end

    subgraph EXT["External ROS Drivers"]
        OUSTER_DRV["Ouster driver<br/>(ouster_ros)"]
        GNSS_DRV["GNSS driver"]
        ODO_DRV["Odometry"]
        IMU_DRV["UM7 driver ·<br/>Ouster IMU"]
    end

    subgraph BUF["Python Buffer Handlers"]
        B_FRONT["Buffer Frontal<br/>(store_all)"]
        B_REAR["Buffer Rear"]
        B_PC["Buffer point cloud<br/>(sweep-center pairing)"]
        B_GNSS["Buffer GNSS"]
        B_ODO["Buffer Odom"]
        B_IMU["Buffer IMU ×2"]
    end

    subgraph DISK["Disk: dataset_output_path / pr_session /"]
        D_FRONT[("frontal/")]
        D_REAR[("rear/")]
        D_PC[("lidar_pointcloud/")]
        D_GNSS[("gnss/")]
        D_ODO[("odom/")]
        D_IMU[("imu_um7/ · imu_ouster/<br/>(+ samples.csv)")]
        D_SESS[("session_info.yaml · session_summary.yaml<br/>tf_static.yaml · ouster_metadata.json")]
    end

    subgraph CTRL["Control: GUI :5052 · session services"]
        GUI["Web GUI"]
        REC(["recording_control<br/>(set_recording)<br/>/Fisheye/recording_enabled"])
        SMETA["session_metadata"]
        SMON["storage_monitor"]
    end

    CAM_FRONT --> VIS_CORE_F --> FRONT_NODE
    CAM_REAR --> VIS_CORE_R --> REAR_NODE
    GNSS_HW --> GNSS_DRV
    ODO_HW --> ODO_DRV
    LIDAR --> OUSTER_DRV

    FRONT_NODE --> B_FRONT
    REAR_NODE --> B_REAR
    OUSTER_DRV --> B_PC
    GNSS_DRV --> B_GNSS
    ODO_DRV --> B_ODO

    FRONT_NODE -.->|master trigger| B_REAR
    FRONT_NODE -.->|master trigger| B_PC
    FRONT_NODE -.->|master trigger| B_GNSS
    FRONT_NODE -.->|master trigger| B_ODO

    B_FRONT --> D_FRONT
    B_REAR --> D_REAR
    B_PC --> D_PC
    B_GNSS --> D_GNSS
    B_ODO --> D_ODO

    GUI --> REC
    REC -.->|enable · disable| BUF

    IMU_DRV --> B_IMU
    FRONT_NODE -.->|master trigger| B_IMU
    B_IMU --> D_IMU

    REC -.-> SMETA
    SMETA --> D_SESS
    SMON -.->|disk_writable| BUF

    style HW fill:#e8e8e8,stroke:#888,color:#333
    style DRV fill:#a8d5ff,stroke:#4a90d9,color:#1a3a5c
    style ROS_DRV fill:#c5e0f7,stroke:#4a90d9,color:#1a3a5c
    style EXT fill:#ddd,stroke:#999,color:#555
    style BUF fill:#b8e6b8,stroke:#5aa55a,color:#1a3a1a
    style DISK fill:#f5deb3,stroke:#c8a050,color:#5a4010
    style CTRL fill:#ffcc99,stroke:#e6a040,color:#5a3510

    linkStyle 12,13,14,15,24 stroke:#e05050,stroke-width:2,stroke-dasharray:5
    linkStyle 22,26 stroke:#e6a040,stroke-width:2,stroke-dasharray:5
```

**Legend** (both diagrams): <span style="color:#4a90d9">blue</span> = C++ nodes (core + ROS layer) · <span style="color:#5aa55a">green</span> = Python buffers · <span style="color:#c8a050">tan</span> = disk · <span style="color:#e6a040">orange dashed</span> = recording control (the GUI calls `recording_control`, the only publisher of the switch) · <span style="color:#e05050">red dashed</span> = master trigger · gray = external drivers / hardware

**Key differences**: the Multispectral rig adds FOV crop nodes between the Ouster driver and the buffers (two-stage LiDAR pipeline), has a FLIR thermal camera on PTP as follower, and includes the DHT22 sensor. The Fisheye rig has two Basler cameras (no PTP, no crop), stores the whole point cloud, and has no temperature sensor.

---

The camera drivers use a **two-layer architecture**: `core/` (pure C++, ROS-independent) handles all SDK interaction, while `camera_handler_node.cpp` is a thin ROS wrapper ([multispectral_acquire/README.md](multispectral_acquire/README.md)). A port to ROS2 only has to replace the thin wrapper.

**The master camera (Basler) drives all synchronization**: the mid-exposure of each of its frames (stamp + exposure/2) is the target for all other sensors. Each follower handler waits, for a bounded time, until it has a sample at or after that instant, then stores the closest one if it lies within the follower's window; the LiDAR is paired as a whole scan, at the instant its sweep crossed the camera FOV. Every stored yaml records how it was paired (`sync:` block, see [multispectral_acquire/README.md](multispectral_acquire/README.md#python-buffer-handler)). Each rig has its own recording switch, `/Multispectral/recording_enabled` and `/Fisheye/recording_enabled`, owned by the rig's `recording_control` node; the GUIs, the web manager and the shell functions switch it through its service. The rig's session services also write the session files and gate every write on the dataset disk's health ([multispectral_acquire/README_session_services.md](multispectral_acquire/README_session_services.md)).

### Multispectral GUI (desktop view, with LIDAR displayed)

<p align="center">
  <img src="media/gui_multispectral_desktop_dark.png" width="700" alt="Multispectral GUI, desktop, dark theme, real night capture"/>
  <br/><sub>Real night capture, 30 November 2026.</sub>
</p>

The GUI is responsive — works on desktop and mobile. See [multispectral_acquire_gui/README.md](multispectral_acquire_gui/README.md) for all views.

## Quick Start

### Multispectral
```bash
# Auto-timestamped session (extra name:=value arguments go to roslaunch)
rosrun multispectral_acquire launch_with_timestamp.sh multispectral

# Calibration session (calib_<date>, whole LiDAR, see multispectral_acquire/docs/dataset.md)
rosrun multispectral_acquire launch_with_timestamp.sh multispectral calibration_mode:=true

# Or manual
roslaunch multispectral_acquire multispectral_launch.launch session_folder:="my_session"

# GUI (port 5051)
roslaunch multispectral_acquire_gui multispectral_gui_launch.launch
```

### Fisheye
```bash
# Auto-timestamped session
rosrun multispectral_acquire launch_with_timestamp.sh fisheye

# Or manual
roslaunch multispectral_acquire fisheye_launch.launch session_folder:="my_fisheye_session"

# GUI (port 5052)
roslaunch multispectral_acquire_gui fisheye_gui_launch.launch
```

### Recording control
```bash
# One switch per rig (<namespace> = Multispectral or Fisheye); the other rig is not
# affected. Call the rig's service, never publish on <namespace>/recording_enabled.
rosservice call /<namespace>/recording_control/set_recording "data: true"
rosservice call /<namespace>/recording_control/set_recording "data: false"

# Or use the camera GUI or the web manager
```

## Output Structure

Each session creates a folder with one subfolder per sensor type:

### Multispectral
```
<dataset_output_path>/mult_<session>/
├── session_info.yaml     # per recording start: clock and PTP state, time domains, software/device versions, launch, rosparam
├── session_summary.yaml  # recording intervals, per-folder file counts, zero-byte and incomplete frames
├── tf_static.yaml        # static transforms
├── ouster_metadata.json  # LiDAR metadata as the ouster-ros driver returns it
├── visible/           # PNG + YAML per frame (master, all stored)
├── lwir/              # PNG + YAML (paired to the master frame)
├── lidar_range/       # Cropped range images
├── lidar_reflec/      # Cropped reflectivity images
├── lidar_signal/      # Cropped signal images
├── lidar_nearir/      # Cropped near-IR images
├── lidar_pointcloud/  # BIN (raw PointCloud2 data, lossless) + YAML (its layout; cropped clouds)
├── gnss/              # YAML (GPS fix + GNSS time reference, paired to the master frame; fix_valid false = no position)
├── gnss_nmea/         # sentences.csv (every raw NMEA sentence while recording)
├── odom/              # YAML (odometry, paired to the master frame)
├── dht22/             # YAML (temperature + humidity, paired to the master frame)
├── imu_um7/           # YAML per frame (closest UM7 sample) + samples.csv (every sample)
└── imu_ouster/        # YAML per frame (closest Ouster IMU sample) + samples.csv
```

All five `lidar_*` files of a frame come from the same Ouster scan. Every yaml has a `sync:` block with the pairing provenance (target, matched time, delta, time source, camera time domains). A frame is either complete (in every folder whose sensor had a sample) or absent: the visible camera's handler decides which frames belong to the recording. Files are written atomically and fsynced, and nothing is written while the storage monitor reports the disk as not writable. Format and integrity rules: [multispectral_acquire/docs/dataset.md](multispectral_acquire/docs/dataset.md). `scripts/launch_with_timestamp.sh` never reuses a session folder: a restart within the same minute gets `_2`, `_3`, ...

A calibration session (`calib_<session>`) has the same folders with the whole LiDAR cloud and images, extra LWIR frames and LiDAR scans between the paired frames, and `.npy` pixels ([multispectral_acquire/docs/dataset.md](multispectral_acquire/docs/dataset.md#calibration-mode)).

### Fisheye
```
<dataset_output_path>/pr_<session>/
├── session_info.yaml, session_summary.yaml, tf_static.yaml, ouster_metadata.json
├── frontal/           # PNG + YAML per frame (master, all stored)
├── rear/              # PNG + YAML (paired to the master frame)
├── lidar_pointcloud/  # BIN (raw PointCloud2 data) + YAML (whole cloud, paired to the master frame at its sweep center)
├── gnss/              # YAML (paired to the master frame)
├── gnss_nmea/         # sentences.csv
├── odom/              # YAML (paired to the master frame)
├── imu_um7/           # YAML per frame + samples.csv
└── imu_ouster/        # YAML per frame + samples.csv
```

## Dependencies

| Library | Required by | Notes |
|---------|-------------|-------|
| [Pylon SDK](https://www.baslerweb.com/en/software/pylon/) | `basler_camera_handler` | Proprietary, install manually (tested with version 7.4.0 build 38864) |
| [Spinnaker SDK](https://www.flir.com/products/spinnaker-sdk/) | `flir_camera_handler` | Proprietary, install manually (tested with version Spinnaker 3.1.0.79) |
| OpenCV | All image nodes | `apt install libopencv-dev` |
| Flask + SocketIO | GUI package | `pip install -r multispectral_acquire_gui/requirements.txt` |
| `corrected_image` (not in this repository) | `fisheye_launch.launch` | Package of the two `corrected_image.py` nodes the Fisheye rig starts, one per camera |

For details on each package, see:
- [multispectral_acquire/README.md](multispectral_acquire/README.md): drivers, timestamp calibration (PTP or software), buffer synchronization, calibration mode
- [multispectral_acquire_gui/README.md](multispectral_acquire_gui/README.md): web GUI
- [temperature_driver/README.md](temperature_driver/README.md): DHT22 sensor setup

## GUI

The GUI is **generic and configurable** through ROS parameters: camera names, topics and port are set in the launch file. Two preconfigured variants are provided:

| Variant | Port | Launch | Camera 1 | Camera 2 |
|---------|------|--------|----------|----------|
| Multispectral | 5051 | `multispectral_gui_launch.launch` | LWIR thermal | Visible RGB |
| Fisheye | 5052 | `fisheye_gui_launch.launch` | Frontal | Rear |

It shows the acquisition state (IDLE, READY, RECORDING, RECORDING REQUESTED, NOT RECORDING), live previews of both cameras and a selectable LiDAR image, rates and frame counts per stream, the dataset disk state and one sync indicator per stream, and starts and stops recording through the rig's `recording_control` service. Details: [multispectral_acquire_gui/README.md](multispectral_acquire_gui/README.md).

**Note:** the GUI subscribes to the `_sync` topics. The buffer handlers republish them whether or not recording is enabled, so images (and READY) appear as soon as the acquisition launch runs; recording only controls storage.

### Custom Configuration

```bash
roslaunch multispectral_acquire_gui multispectral_gui_launch.launch \
    gui_title:="My Custom GUI" \
    camera1_topic:="/MyNamespace/thermal/image_sync" \
    camera1_name:="Thermal IR" \
    camera2_topic:="/MyNamespace/rgb/image_sync" \
    camera2_name:="RGB Camera"
```

## GUI control in python with venv

The python venv can be created inside the workspace but needs to be ignored by catkin:
```sh
    source /opt/ros/noetic/setup.bash
    python3 -m venv .venv
    touch .venv/CATKIN_IGNORE
    source .venv/bin/activate
    pip install -r multispectral_acquire_gui/requirements.txt
```

## Related Repositories

| Repository | Relation |
|------------|----------|
| [husky_manager](https://github.com/enheragu/husky_manager) | Web manager (port 5050): links to the camera GUIs, process management, sensor monitoring, storing per rig and the capture mode (normal or calibration) |
| [test_utils](https://github.com/enheragu/test_utils) | systemd units (`multispectral_cameras` and `fisheye_cameras` on demand, `multispectral_gui` and `fisheye_gui` at boot), time base and system installer, shell shortcuts (F8/F9), Conky status display |

