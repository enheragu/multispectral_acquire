# Changelog

Note: the version is defined in the `<version>` tag of each `package.xml` of this repository ([multispectral_acquire](multispectral_acquire/package.xml), [multispectral_acquire_gui](multispectral_acquire_gui/package.xml) and [temperature_driver](temperature_driver/package.xml)); the three packages carry the same number.

Versioning note: semantic versioning. Minor releases mark visible feature jumps; patch releases cover bugfixes and maintenance updates, including docs/help polish that does not change behavior. Renamed packages, topics, services or launch arguments count as breaking changes. Versions prior to 1.0.0 were reconstructed from the git history of the ROS 1 line, each pinned to the last commit of its version.

## [1.0.2](https://github.com/enheragu/multispectral_acquire/tree/v1.0.2) - 2026-11-30
- Docs: the README shows real captures (night, 30 November 2026): the GUI with the visible, LWIR and LiDAR images, and a motion GIF of the three sensors.

## [1.0.1](https://github.com/enheragu/multispectral_acquire/tree/v1.0.1) - 2026-11-30
- Bugfix: after a calibration session, the next normal session still stored raw .npy pixels and frames between the paired ones, under a `mult_` name: settings of the previous launch survived. Each capture now starts from clean settings, and a check flags a normal session with calibration files.
- Feature: `npy_to_png.py` converts the .npy pixels of a session (calibration mode) to the PNG of normal mode, losslessly.
- Docs: checked against the code (LiDAR image sizes and calibration data rate of the Husky's OS-1-128, gain ceiling, how to read pre-0.9.0 point clouds) and limited to the current design.

## [1.0.0](https://github.com/enheragu/multispectral_acquire/tree/v1.0.0) - 2026-11-30
- Feature: calibration mode for the camera-LiDAR calibration, as on HITOS: the whole LiDAR cloud and images instead of the camera crop, also the frames between the paired ones at a capped rate, pixels stored raw (.npy) to spare the CPU, and sessions named `calib_`. It can be switched on from the web manager (a mode file the capture service reads at start; normal mode again after a reboot).
- Feature: the visible camera records the gain of every frame (it was always -1), and its auto exposure is capped at 100 ms instead of 130 ms, for less motion blur at night.

## [0.9.0](https://github.com/enheragu/multispectral_acquire/tree/v0.9.0) - 2026-11-30

ROS 1 port of the HITOS improvements: a trusted time base, every sensor aligned to the visible camera and a dataset that records how each file was captured.

- Breaking: `multiespectral` is now `multispectral` everywhere (packages, the `/Multispectral` namespace, message types and launch files), as in the repository name.
- Breaking: recording is switched per rig through its `recording_control` service; the recording topic is published only by that node, so GUI, web manager and scripts no longer fight over it.
- Breaking: point clouds are stored losslessly, as the raw message data with its layout in the frame's yaml.
- Feature: the visible camera is really software-triggered, with its mid-exposure on whole seconds; free-running, it saturated the camera link and the LWIR camera lost frames.
- Feature: trusted camera stamps. The LWIR camera uses PTP only while locked and consistent with the host, the visible camera is calibrated against the exposure start and follows host clock steps, and each camera publishes its time base.
- Feature: every sensor is paired to the visible mid-exposure, the five LiDAR products come from the scan that sweeps the camera view, and every file records its pairing and whether its stamp came from the sensor or from arrival time.
- Feature: more data: both IMUs per frame and at full rate, GNSS time and fix quality, the raw NMEA sentences, and frames without fix keep the receiver state instead of NaN.
- Feature: dataset integrity. Frames are complete or absent at the recording edges, files are written atomically, nothing is written while the data disk is missing, read-only or full, and a session folder is never reused.
- Feature: session metadata: clock and PTP state, versions of the software and the devices, launch parameters, transforms and an end-of-session summary; sessions started with an untrusted clock are flagged in the folder name.
- Feature: drivers, buffers and crop nodes restart on their own and continue the session and its frame numbering.
- GUI: HITOS front end with per-stream rates and counts, previews streamed only while watched, the disk state and one sync indicator per camera; restarting the GUI no longer stops a capture.
- Bugfix: the first seconds of every sensor were lost at session start, an LWIR timeout stored a test pattern, a stale node registration could kill a node of a new capture, and the capture services were killed instead of stopped cleanly.

## [0.6.0](https://github.com/enheragu/multispectral_acquire/commit/f16d457) - 2026-04-01
- Breaking: the launch argument `master_topic` is now `main_topic`.
- Feature: the LWIR camera uses PTP time by default.
- Feature: limit on the auto exposure of the visible camera, lowered to reduce motion blur in low light.
- Feature: refined interpolation of the camera timestamps for a tighter timing between cameras.
- Bugfix: a frame could lose a sensor when its sample or the visible frame arrived late (pairings are now retried), and the LWIR frame rate set in the launch file was ignored.
- Docs: README with the architecture of both rigs, the output structure, GUI screenshots and the tested pylon and Spinnaker versions.

## [0.5.0](https://github.com/enheragu/multispectral_acquire/commit/e8dd0b9) - 2026-02-10

The code went through a ROS 2 port in December 2025 and came back to ROS 1 in January 2026 with the changes of the Bremen campaign; the ROS 2 line continues in its own branch.

- Breaking: the package `multiespectral_fb` is split into `multiespectral_acquire` (drivers and synchronization) and `multiespectral_acquire_gui` (web GUI), with new launch files per rig. The RViz plugin and the acquisition action are gone.
- Feature: Ouster LiDAR in the dataset: range, reflectivity, signal and near-IR images and the point cloud, cropped to the camera field of view.
- Feature: synchronized storing. Every sensor (LWIR, LiDAR, GNSS, odometry, temperature) is stored paired to the visible frame, only while recording is enabled, in a session folder named after its start time.
- Feature: the Fisheye rig (fisheye cameras and full LiDAR cloud) runs on the same architecture, with its own launch and GUI.
- Feature: images are published with their metadata in one message, with a clearer rule for which timestamp is used, and frames are synchronized at mid-exposure.
- Feature: visible camera captured on request (software trigger), optional PTP for the cameras, and better timestamp calibration against the host clock.
- Feature: new `temperature_driver` package: temperature and humidity from a DHT22 sensor through an ESP8266.
- GUI: one GUI for both rigs, with the LiDAR image when available, and corrected image synchronization and layout.

## [0.4.0](https://github.com/enheragu/multispectral_acquire/commit/4ac24ca) - 2025-11-25
- Feature: auto exposure and auto white balance on the visible camera.
- Feature: every stored image of the visible and LWIR cameras gets a yaml file with its metadata.

## [0.3.0](https://github.com/enheragu/multispectral_acquire/commit/c6dceb2) - 2025-06-04
- Feature: standalone node for the fisheye cameras, each selected by its IP address.
- Feature: calibration of the visible and LWIR cameras published from parameter files.
- Breaking: new namespaces in the launch files, and cameras and GUI start from separate launch files.

## [0.2.0](https://github.com/enheragu/multispectral_acquire/commit/6c37102) - 2025-01-23
- Feature: images published as ROS topics at a configurable rate, the visible camera always returning its latest image instead of a delayed one.
- Feature: RViz plugin to view both cameras, count the images and command the acquisition.
- Feature: web GUI integrated in the package: live view of both cameras, start and stop of image storing, layouts for portrait and landscape screens, and offline use.
- Feature: images can be published without storing them, and the LWIR camera can run as slave, capturing on request.
- Bugfix: corrupted LWIR images (image pointer released after conversion), and camera publishing blocked by the GUI threads.

## [0.1.0](https://github.com/enheragu/multispectral_acquire/commit/e4b4473) - 2023-11-24
- Feature: capture nodes for the visible (Basler) and LWIR (FLIR) cameras, with the visible camera as trigger master, images stored on disk, and a launch file for both.
