# Multiespectral Acquire

ROS 2 packages for the synchronized multi-sensor capture of HITOS (this is the `ros2` branch). The drivers, the synchronization pipeline and the storage are configured through ROS parameters and launch files, and those of this branch describe the HITOS rig.

| Package | Description |
|---------|-------------|
| [multiespectral_acquire](multiespectral_acquire/) | Camera drivers (Basler, FLIR), timestamp synchronization, LiDAR sync and FOV crop, buffer and storage pipeline |
| [multiespectral_acquire_gui](multiespectral_acquire_gui/) | Flask + SocketIO camera GUI: start and stop recording, live images, rates |
| [temperature_driver](temperature_driver/) | DHT22 temperature/humidity sensor on a NodeMCU (ESP8266) |

## At a glance

|  |  |
|---|---|
| **What** | Synchronized capture of cameras, LiDAR, GNSS, odometry and temperature on HITOS → one dataset folder per session |
| **Run** | systemd on HITOS (`hitos_cameras` + `hitos_sync`); manual: `ros2 launch multiespectral_acquire multiespectral_launch.py session_folder:=<name>` |
| **Record** | `/Multiespectral/recording_enabled` (`std_msgs/Bool`), or the [camera GUI](#camera-gui) |
| **Output** | `<dataset_output_path>/{mult,calib}_<session>/` under systemd (the manual launch writes `mult_/<session>`, see [quick start](#quick-start)): one folder per sensor + `tf_static.yaml` + `ouster_metadata.json` ([layout](#output-structure)) |
| **On HITOS** | hardware, network, power and units → [`hitos_setup`](https://github.com/enheragu/hitos_setup) |

## Contents

- **[HITOS deployment](#hitos-deployment)**: key settings, launch split
- **[Architecture](#architecture)**: ROS 2 dataflow
- **[Quick start](#quick-start)** · **[Camera GUI](#camera-gui)**: manual launch and recording control
- **[Output structure](#output-structure)**: dataset layout on disk
- **[Dependencies](#dependencies)**

---

## HITOS deployment

These packages run on the HITOS payload (Raspberry Pi 5). Hardware, network topology, power, time synchronization and systemd units are described in [`hitos_setup`](https://github.com/enheragu/hitos_setup).

Key settings on HITOS:

| Setting | Value | Reason |
|---------|-------|--------|
| `visible_use_ptp` | `false` | the Basler always uses software `TimestampCalibration` |
| `lwir_use_ptp` | `true` | **lock-aware**: the FLIR adapter uses PTP only with a confirmed `ptpServoStatus = Locked` and a sane time scale, and falls back to software calibration otherwise. The FLIR does not lock behind the HITOS switch ([`hitos_setup`](https://github.com/enheragu/hitos_setup#ptp-master-and-why-the-sensors-do-not-use-it)), so it runs on software calibration. |
| Ouster time base | internal oscillator + `/ouster/clock_offset` | PTP does not lock; `ouster_recal_node` (`hitos_setup`) estimates the offset from the IMU |
| `dataset_output_path` | `/media/arvc/DATASETS/images_eeha` | external disk, set by `hitos_sync.service` |
| `gnss_topic` | `/gnss/fix_smoothed` | smoothed GNSS-only fix, set by `hitos_sync.service` |

`multiespectral_launch.py` runs the whole pipeline in one launch, for manual tests. The systemd deployment splits it into `cameras_only.launch.py` (both cameras, `hitos_cameras.service`) and `capture_sync.launch.py` (LiDAR sync and crop, buffer compositor; `hitos_sync.service`). Both take the same `session_folder`, which the units share through `/tmp/hitos_session.env`. The nodes, the synchronization and the calibration mode are described in [multiespectral_acquire/README.md](multiespectral_acquire/README.md).

---

## Architecture

```mermaid
flowchart LR
    subgraph HW["Hardware"]
        CAM_VIS["Basler RGB<br/>(GigE · PoE)"]
        CAM_LWIR["FLIR A68 thermal<br/>(GigE · PoE)"]
    end

    subgraph IN["Inputs from hitos_setup and drivers"]
        OUSTER_DRV["Ouster driver<br/>(cloud + 3 images)"]
        RECAL["/ouster/clock_offset<br/>(ouster_recal_node)"]
        GNSS["/gnss/fix_smoothed<br/>(gps_smoother)"]
        ODO["/odometry/combined<br/>(EKF)"]
        DHT_NODE["/dht22/data<br/>(temperature_driver)"]
    end

    subgraph DRV["C++ camera drivers: core/ (no ROS)"]
        direction TB
        VIS_CORE["basler_adapter.cpp<br/>(Pylon SDK)"]
        LWIR_CORE["flir_adapter.cpp<br/>(Spinnaker SDK)"]
    end

    subgraph ROS_DRV["ROS 2 thin layer: camera_handler_node.cpp"]
        VIS_NODE["visible_camera<br/>(basler_camera_handler)"]
        LWIR_NODE["lwir_camera<br/>(flir_camera_handler)"]
    end

    OSYNC["ouster_sync_node<br/>(C++)"]

    subgraph CROP["C++ FOV crop"]
        PC_CROP["pointcloud_crop_node"]
        IMG_CROP["image_crop_node ×3"]
    end

    subgraph BUF["Python buffer handlers: buffer_compositor_node.py"]
        B_VIS["buffer_visible<br/>(store all)"]
        B_LWIR["buffer_lwir"]
        B_LIDAR["LiDAR store ×4<br/>(store all)"]
        B_GNSS["buffer_gnss"]
        B_ODO["buffer_odom"]
        B_DHT["buffer_dht22"]
    end

    subgraph DISK["Disk: dataset_output_path / mult_session /"]
        D_VIS[("visible/")]
        D_LWIR[("lwir/")]
        D_LIDAR[("lidar_reflec/ · lidar_signal/<br/>lidar_nearir/ · lidar_pointcloud/")]
        D_GNSS[("gnss/")]
        D_ODO[("odom/")]
        D_DHT[("dht22/")]
    end

    subgraph CTRL["Recording control"]
        GUI["web manager :5050<br/>camera GUI :5051"]
        REC(["recording_enabled<br/>Bool"])
    end

    CAM_VIS  --> VIS_CORE  --> VIS_NODE
    CAM_LWIR --> LWIR_CORE --> LWIR_NODE
    OUSTER_DRV --> OSYNC
    RECAL -.-> OSYNC
    OSYNC --> PC_CROP & IMG_CROP
    PC_CROP & IMG_CROP --> B_LIDAR

    VIS_NODE  --> B_VIS
    LWIR_NODE --> B_LWIR
    GNSS      --> B_GNSS
    ODO       --> B_ODO
    DHT_NODE  --> B_DHT

    VIS_NODE -.->|trigger| OSYNC
    VIS_NODE -.->|trigger| B_LWIR
    VIS_NODE -.->|trigger| B_GNSS
    VIS_NODE -.->|trigger| B_ODO
    VIS_NODE -.->|trigger| B_DHT

    B_VIS   --> D_VIS
    B_LWIR  --> D_LWIR
    B_LIDAR --> D_LIDAR
    B_GNSS  --> D_GNSS
    B_ODO   --> D_ODO
    B_DHT   --> D_DHT

    GUI --> REC
    REC -.->|enable · disable| BUF

    style HW       fill:#e8e8e8,stroke:#888,color:#333
    style IN       fill:#ddd,stroke:#999,color:#555
    style DRV      fill:#a8d5ff,stroke:#4a90d9,color:#1a3a5c
    style ROS_DRV  fill:#c5e0f7,stroke:#4a90d9,color:#1a3a5c
    style OSYNC    fill:#a8d5ff,stroke:#4a90d9,color:#1a3a5c
    style CROP     fill:#a8d5ff,stroke:#4a90d9,color:#1a3a5c
    style BUF      fill:#b8e6b8,stroke:#5aa55a,color:#1a3a1a
    style DISK     fill:#f5deb3,stroke:#c8a050,color:#5a4010
    style CTRL     fill:#ffcc99,stroke:#e6a040,color:#5a3510

    linkStyle 5 stroke:#2a9d8f,stroke-width:2,stroke-dasharray:5
    linkStyle 15,16,17,18,19 stroke:#e05050,stroke-width:2,stroke-dasharray:5
    linkStyle 27 stroke:#e6a040,stroke-width:2,stroke-dasharray:5
```

**Legend**: blue = C++ nodes, green = Python buffer handlers, tan = disk, gray = hardware and external inputs, red dashed = visible trigger, teal dashed = Ouster clock offset, orange dashed = recording control. Normal mode is shown; in calibration mode the crop nodes do not run and the LiDAR store handlers read the `ouster_sync_node` output directly.

---

## Quick start

On HITOS the capture runs under systemd ([`hitos_setup`](https://github.com/enheragu/hitos_setup#deployment)). For a manual launch, with the sensors running:

```bash
ros2 launch multiespectral_acquire multiespectral_launch.py session_folder:="my_session"
```

It writes to `<dataset_output_path>/mult_/<session_folder>/` (default `/tmp/multiespectral_data`) and needs `hitos_setup` installed in the same workspace, since the launch files read its Fast DDS profile.

Recording control:
```bash
ros2 topic pub --once /Multiespectral/recording_enabled std_msgs/msg/Bool "data: true"
ros2 topic pub --once /Multiespectral/recording_enabled std_msgs/msg/Bool "data: false"
```

### Camera GUI

Recording is usually started and stopped from the camera GUI (`multiespectral_acquire_gui`) or from the web manager of `hitos_setup`. The camera GUI also shows the live images and the frame rates:

<p align="center">
  <img src="media/acquisition_gui_desktop_dark.png" width="540" alt="Acquisition web GUI — desktop"/>
</p>

[multiespectral_acquire_gui/README.md](multiespectral_acquire_gui/README.md) has the desktop and mobile screenshots (light and dark themes) and the configuration.

---

## Output structure

```
<dataset_output_path>/mult_<session>/     # calib_<session> in calibration mode
├── visible/           # PNG + YAML per frame (trigger; every frame stored)
├── lwir/              # PNG + YAML, matched to the visible frame
├── lidar_reflec/      # cropped reflectivity images (PNG + YAML)
├── lidar_signal/      # cropped signal images (PNG + YAML)
├── lidar_nearir/      # cropped near-IR images (PNG + YAML)
├── lidar_pointcloud/  # BIN + YAML (cropped clouds: raw PointCloud2 records + field layout)
├── gnss/              # YAML (GNSS fixes, matched)
├── odom/              # YAML (odometry, matched)
├── dht22/             # YAML (temperature + humidity, matched)
├── tf_static.yaml     # static TF tree, written when recording starts
└── ouster_metadata.json  # Ouster sensor metadata, written when recording starts
```

Every folder names its files after the visible frame they belong to (`0000123.png`, `0000123.yaml`). On HITOS the session name has the form `YYYY-MM-DD_HHhMMm`. In calibration mode nothing is cropped, the images are stored as `.npy`, and the messages between triggers are added as `<name>_<n>`. Range images are not stored, since they can be rebuilt from the cloud.

---

## Dependencies

| Dependency | Required by | Notes |
|------------|-------------|-------|
| [Pylon SDK](https://www.baslerweb.com/en/software/pylon/) | building `multiespectral_acquire` (used by `basler_camera_handler`) | proprietary, install by hand |
| [Spinnaker SDK](https://www.flir.com/products/spinnaker-sdk/) | building `multiespectral_acquire` (used by `flir_camera_handler`) | proprietary, install by hand; `SPINNAKER_GENTL64_CTI` must point to `Spinnaker_GenTL.cti` |
| OpenCV, `cv_bridge`, `image_transport`, `camera_info_manager`, yaml-cpp | C++ nodes | `apt install libopencv-dev` for OpenCV |
| [`hitos_setup`](https://github.com/enheragu/hitos_setup) | launch files | they read its Fast DDS profile by path; not declared in `package.xml`, which would make the dependency circular |
| `temperature_driver` | `buffer_dht22` | message type `TemperatureHumidity` |

Per-package details:
- [multiespectral_acquire/README.md](multiespectral_acquire/README.md): drivers, timestamp synchronization, buffer synchronization, calibration mode, crash recovery
- [multiespectral_acquire_gui/README.md](multiespectral_acquire_gui/README.md): camera GUI for recording control and live monitoring
- [temperature_driver/README.md](temperature_driver/README.md): DHT22 sensor setup
