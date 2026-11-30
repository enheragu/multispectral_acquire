# Session services

`launch/session_services.launch` starts the session-level nodes of one capture rig. Include it **inside** the rig group (`ns="Multispectral"` or `ns="Fisheye"`). The nodes respawn when they fail and never stop the capture. Design notes: [docs/session_services.md](docs/session_services.md).

| Node | Script | Purpose |
|------|--------|---------|
| `/<rig>/recording_control` | `scripts/recording_control_node.py` | the rig's recording switch: the only publisher of `/<rig>/recording_enabled`, changed through its service `~set_recording` |
| `/<rig>/session_metadata` | `scripts/session_metadata_node.py` | session metadata files in the session folder; software and device versions on `~software` |
| `/<rig>/storage_monitor` | `scripts/storage_monitor_node.py` | dataset disk health topics |

Launch arguments: `output_path` (session folder, required), `recording_control_topic`, `camera_time_domain_topics` (YAML list, relative to the rig namespace), `dataset_root` (required: the rig launch passes its `dataset_output_path`), `mount_point`, `ouster_enabled`, `ouster_ptp_url`, `software_packages` (YAML list of ROS packages), `test_utils_path`, `gnss_receiver` (YAML dict, static, see below), `calibration_mode` and `calibration` (capture mode and its settings, written into `session_info.yaml`), `probe_period`, `low_space_gb`, `min_free_gb`. The defaults are those of the Multispectral rig.

## Recording switch contract

`/<rig>/recording_enabled` (`std_msgs/Bool`, latched) says whether the rig records. Every buffer handler and the session metadata node of the rig follow it.

- **Only `/<rig>/recording_control` publishes it.** Clients (camera GUIs, web manager, shell functions, acceptance and shutdown scripts) change it through the service `/<rig>/recording_control/set_recording` (`std_srvs/SetBool`): `data: true` starts recording, `data: false` stops it. The response has `success` and a `message` such as `recording ON (was OFF)` or `recording already OFF`; `success: false` means the state did not change. Requests are applied in the order they arrive, so the last one wins.
- **Never publish on the topic.** A ROS1 subscriber that connects later receives the latched value of every publisher, in connection order rather than publication order. With a second latched publisher, a process that starts or respawns during a session can therefore take a stale state. The node logs an ERROR naming any other publisher of the topic. It does not fight it: its own state stays as it was.
- Clients that show the state subscribe to the topic. It is latched, so the current state arrives on connect, and every change arrives as a new message.
- Every change is logged as INFO with the caller's node name, e.g. `[recording_control] recording ON (was OFF), requested by /Multispectral/multispectral_acquire_gui`. A request that changes nothing is logged too (`recording already ON, requested by ...`).
- Every launch of the rig (a new session) starts with recording OFF. The state is kept in the parameter `/<rig>/recording_control/recording`, written before each publish. roslaunch does not set launch parameters again when it respawns a node, so a respawned `recording_control` publishes the same state and nothing that follows the switch sees a change.

```bash
rosservice call /Multispectral/recording_control/set_recording "data: true"
rosservice call /Multispectral/recording_control/set_recording "data: false"
rostopic echo -n 1 /Multispectral/recording_enabled
```

```python
from std_srvs.srv import SetBool
set_recording = rospy.ServiceProxy('/Multispectral/recording_control/set_recording', SetBool)
res = set_recording(True)   # res.success, res.message
```

## Storage monitor topic contract

All three topics are latched and live in the node's private namespace, e.g. `/Multispectral/storage_monitor/disk_writable`.

| Topic | Type | Published | Meaning |
|-------|------|-----------|---------|
| `~disk_writable` | `std_msgs/Bool` | on start and on every change | `false`: do not write dataset files now |
| `~storage_status` | `std_msgs/String` | on start and on every change | `OK`, `LOW_SPACE`, `NO_DISK`, `READ_ONLY`, `ERROR` |
| `~storage_info` | `std_msgs/String` (JSON) | after every probe (period `~period`, default 5 s) | details, see below |

| Status | `disk_writable` | When |
|--------|-----------------|------|
| `OK` | true | real filesystem mounted on `~mount_point`, write+fsync+delete probe in `~dataset_root` succeeded, free space ≥ `~low_space_gb` |
| `LOW_SPACE` | true | free space < `~low_space_gb` (default 20 GiB). Leaves the state only above threshold + `~low_space_hysteresis_gb` (1 GiB) |
| `LOW_SPACE` | **false** | free space < `~min_free_gb` (default 1 GiB) or the probe got `ENOSPC`/`EDQUOT`: stop writing before files get truncated |
| `NO_DISK` | false | nothing mounted on `~mount_point`, only an autofs stub, or `ENODEV`/`ENXIO`/`ENOENT`. The mount point is then a plain folder of `/` and writes would silently fill the root filesystem |
| `READ_ONLY` | false | mounted `ro` (e.g. ext4 `errors=remount-ro` after disk errors) or `EROFS` |
| `ERROR` | false | other probe errors (`EIO`, ...), `~dataset_root` not below `~mount_point` or on another filesystem, or a probe blocked longer than `~probe_timeout` (10 s, stalled disk I/O) |

`storage_info` JSON keys: `status`, `writable`, `detail` (reason, empty when OK), `free_gb`, `total_gb` (GiB, i.e. 2^30 bytes, like `df -h`), `used_pct`, `mount`, `mount_source`, `fstype`, `read_only`, `ismount`, `dataset_root`, `dataset_root_exists`, `low_space_gb`, `min_free_gb`, `last_probe_ms`, `probe_unix_time`, `probe_hung`, `host`. Values that could not be measured are `null`. On a hung probe, free/total/mount keep their last known values. `probe_unix_time` also works as a heartbeat.

Consumer rules (buffer handlers, GUIs):
- Gate disk writes on `disk_writable`. **Write nothing until the first message arrives**: a process that starts or respawns while the disk is absent must not create anything on the root filesystem. The buffer handlers do so (`~disk_writable_topic`, default `storage_monitor/disk_writable`; set it to `''` for a capture without a storage monitor).
- Keep publishing/republishing data while not writable: only the disk writes stop.
- GUIs: show `storage_status` and `detail`. Treat a `probe_unix_time` older than ~3 periods as "monitor not running".
- The probe writes and removes `<dataset_root>/.storage_probe_<node name>`. Ignore dot files when counting dataset files.

State changes are logged as WARN (INFO when back to `OK`), at most one log line per 10 s. A suppressed change is reported with the next log line. While the state is not `OK`, a WARN reminder is logged every 60 s.

## Session metadata files

Written into `~output_path` atomically (temp file in the same folder, fsync, rename, fsync of the folder). Nothing is written while `~output_path` is not on a real filesystem mounted on `~mount_point`, or while its parent (the dataset root) does not exist. Such writes are retried every `~retry_period` (5 s). Failures are logged as WARN and listed in the `errors` of the yaml. A respawned node continues the existing files.

| File | Written | Content |
|------|---------|---------|
| `session_info.yaml` | every recording OFF→ON (first ON included), one entry appended to `recordings` | first line `toolchain` (that of the latest recording, see below), then `capture_mode` (`normal` or `calibration`; in calibration mode `calibration`: the settings of `multispectral_launch.launch`, see [docs/dataset.md](docs/dataset.md#calibration-mode)); per entry: `index`, `start_wall_time`/`start_unix`, `previous_state` (`null` = first message the node got), `clock` (`clock_state.sh` output, `/run/husky_time_state`, `ntp_synchronized`, `chrony_tracking`), `ptp` (latest `phc2sys` line per NIC from `journalctl -u ptp_phc2sys`: offset/servo state/freq/delay; PTP unit states), `ouster_ptp` (`port_state`, `gm_present`, `master_offset`, ... and the raw reply of `/api/v1/time/ptp`), `camera_time_domains`, `tf_static` and `ouster_metadata` status, `storage`, `toolchain`, `software` (`packages`, `sdks`), `devices`, `launch` (roslaunch command line and its `name:=value` arguments, `rosdistro`, `run_id`), `rosparam` (dump of the rig namespace), `errors` |
| `tf_static.yaml` | every ON, and on OFF if new static transforms arrived | `status` (`ok` / `no_transforms_received`), `transforms`: `parent`, `child`, `translation`, `rotation`, `stamp`, `publisher`. All latched `/tf_static` publishers merged, one entry per child frame |
| `ouster_metadata.json` | every ON (and on OFF if it was missing) | the string returned by the ouster-ros service `/ouster/get_metadata` (`ouster_ros/GetMetadata`), unchanged. If the service is down: the driver's own metadata file (`~metadata` of `/ouster/os_node`, else `<sensor_hostname up to the last dot>-metadata.json` in `ROS_HOME`). Source and sha256 are recorded in `session_info.yaml` |
| `session_summary.yaml` | every ON→OFF (after up to `~summary_max_wait` = 10 s for the folder to settle) and on clean shutdown (`final: true`) | `recording_intervals` (start/end wall time, `duration_s`, `end_reason`: `recording_off`, `node_shutdown`, or `unknown (session_metadata stopped while recording)` when the node died while recording; `duration_s` comes from the monotonic clock, so a step of the wall clock during a recording does not change it, except for an interval that started before a respawn of the node), `end_wall_time`, `total_recording_s`, `totals` (files, bytes, GiB, zero-byte files, hidden/temp files), and per subfolder: files, bytes, `zero_byte_files` (+ examples), `extensions`, `frames` (`count`, `first`, `last` index, `incomplete` frames lacking a file most frames have), `intermediates` (calibration mode: number of `<frame>_<n>` files), `storage`; first line `toolchain` (latest known) |

The metadata node does not create the dataset root: on an unmounted disk it creates nothing at all on the root filesystem.

## Software and device versions

Every node of this repository logs one INFO line at start-up with the software it runs, e.g. `[BufferHandler] multispectral_acquire 1.0.0 (v1.0.0-2-gabc1234-dirty, ros1-hitos-backport)`: `<package.xml version> (<git describe --tags --always>[-dirty], <branch>)` of the checkout ROS resolved the package to (`multispectral_acquire.version_info`, C++: `src/ros_utils/package_version.h`).

The metadata node collects the same for the whole toolchain:

- **Packages** (`~software_packages`, default `multispectral_acquire`, `multispectral_acquire_gui`, `temperature_driver`, `husky_manager`, `nmea_navsat_driver`, `ouster_ros`, `robot_localization`): looked up like roslaunch does (first match in `ROS_PACKAGE_PATH`, symlinks resolved), so an overlay workspace reports its own checkout. Version from `package.xml`; git state of the checkout containing it (whole repository: `dirty` = a tracked file differs from the commit). A package outside any checkout (installed from apt) has version and path only. `test_utils` is not a ROS package: `~test_utils_path`, version from its `VERSION` file when there is one. As root, git runs as the owner of the checkout and never writes into it.
- **Cameras**: each camera node of `~camera_time_domain_topics` sets `~device/{model,serial,firmware,sdk}` after its camera init (`sdk` = SDK name and version of the library the node loaded). A camera that has not reported yet has all values `null`.
- **Ouster**: `prod_line`, `prod_sn`, `build_rev`, `prod_pn` of its metadata (`/ouster/get_metadata`).
- **GNSS receiver**: `~gnss_receiver`, a STATIC description set in `session_services.launch` (the capture cannot query the receiver): update it when the receiver or its firmware changes.

`toolchain` is one line: each checkout once (a package from a checkout and commit already listed is left out), the SDK versions, then `<model> FW <firmware>` per device, e.g.

    multispectral_acquire 1.0.1 (v1.0.1) | husky_manager 1.0.2 (v1.0.2) | nmea_navsat_driver 1.0.0 (v1.0.0) | ouster_ros 0.5.2 (e4bd020) | robot_localization 2.7.4 | test_utils 1.0.1 (v1.0.1) | pylon 7.4.0.38864 | spinnaker 3.1.0.79 | Basler acA1600-60gc FW … | Flir A68 FW … | Ouster OS-1-128 FW v2.1.2 | Harxon TS100 FW V003.01.21

`software` and `devices` are recorded in every recording entry, not once per session: a session can last hours, nodes respawn (a respawned node runs the code that is checked out at that moment) and the checkout can change between recordings. The top-level `toolchain` is that of the latest entry.

### Topic contract: `/<rig>/session_metadata/software`

`std_msgs/String`, latched, JSON. Published when the node starts (before any recording) and again whenever the content changes: camera `~device` params are read every `~retry_period` (5 s), the Ouster metadata is requested until it is available, the packages are rescanned at every recording start. Keys are stable; unknown values are `null`.

```json
{
  "toolchain": "<the one-line summary above>",
  "packages": {
    "<package>": {"version": "1.0.0", "path": "/abs/path/of/the/package", "repo": "/abs/path/of/the/checkout",
                  "describe": "v1.0.0-2-gabc1234-dirty", "commit": "<40 hex>", "commit_short": "abc1234",
                  "branch": "main", "dirty": true, "modified_files": [" M launch/x.launch"],
                  "untracked_files": 0, "error": null}
  },
  "sdks": {"pylon": "7.4.0.38864", "spinnaker": "3.1.0.79"},
  "devices": {
    "<camera node name>": {"model": "Basler acA1600-60gc", "serial": "…", "firmware": "…",
                           "sdk": "pylon 7.4.0.38864", "source": "/Multispectral/visible_camera/device"},
    "ouster": {"model": "Ouster OS-1-128", "serial": "…", "firmware": "v2.1.2", "part_number": "…",
               "source": "ouster metadata (/ouster/get_metadata)"},
    "gnss": {"model": "Harxon TS100", "serial": null, "firmware": "V003.01.21", "hardware": "TS108PRO-V1R0",
             "source": "static: ~gnss_receiver launch parameter"}
  }
}
```

- `packages`: one entry per `~software_packages` name plus `test_utils`, always with all the keys above. `repo` `null`: not in a git checkout (then all git keys are `null`). `describe` ends in `-dirty` when `dirty`. `branch` `null`: detached HEAD. `modified_files`: `git status --porcelain` lines of tracked files (at most 20). `error`: why something is unknown (`package not found`, git failure, ...), else `null`.
- `sdks`: `pylon` and `spinnaker` always present, `null` while no camera using that SDK has reported.
- `devices`: one entry per camera of `~camera_time_domain_topics` (e.g. `visible_camera`, `lwir_camera`; `frontal_camera`, `rear_camera`), `ouster` (if `~ouster_enabled`) and `gnss` (if `~gnss_receiver` is set). `model`, `serial`, `firmware` and `source` are always present; other keys (`sdk`, `hardware`, `part_number`) only when known.

## Tests

`test/session_services/run_docker.sh` runs everything in a network-isolated `ros:noetic-perception` container with a private rosmaster, a tmpfs data disk, a read-only bind mount and a plain "unmounted" folder.
