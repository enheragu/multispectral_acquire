# Session services: design notes

Why the session-level nodes of a rig (`recording_control`, `session_metadata`, `storage_monitor`) exist and why they behave as they do. The contract (topics, services, files, keys) is in [../README_session_services.md](../README_session_services.md) and is not repeated here.

## One owner of the recording switch

Each rig has its own latched switch, `/Multiespectral/recording_enabled` and `/Fisheye/recording_enabled`. The two rigs run side by side, and every buffer handler and GUI used to follow the hard-coded `/Multiespectral/recording_enabled`, so starting one rig's recording also started the other's.

A single topic per rig was not enough. A ROS1 subscriber that connects late receives the latched value of *every* publisher of the topic, in connection order rather than publication order. With the camera GUI and the web manager both latching the switch, a process started mid-session (a respawned handler, a restarted capture) could end up on a stale state. The camera GUI also used to publish `false` when it stopped, i.e. restarting a GUI was meant to stop a capture in progress; it only failed to because rospy happened to close the publishers first.

Design:
- `recording_control` is the only publisher of `/<rig>/recording_enabled`. Clients call `/<rig>/recording_control/set_recording` (`std_srvs/SetBool`); requests are applied in arrival order and logged with the caller's node name, so every change in a session can be traced to who asked for it.
- The state lives in the parameter `~recording`, written *before* each publish: a node that dies right after a request comes back with the requested state. roslaunch sets launch parameters only at launch start, so every launch (a new session) starts with recording off, and a respawned node (delay 1 s) republishes the state its predecessor had; nothing that follows the switch sees a change.
- Another publisher on the topic is reported as an ERROR naming it, once and then at most every 60 s. The node does not act on its messages and keeps its own state.
- The camera GUIs and the web manager call the service; none of them publishes the topic any more (the GUI used to publish `false` when it stopped).

`test/session_services/test_recording_control.py` reproduces the race with two latched publishers and shows that late subscribers get exactly the last requested state from the owner, also across a respawn; the launch test checks a real roslaunch respawn.

## Session metadata node

Per-frame files cannot carry what is needed to interpret a whole session: the state of the clocks and of PTP, the camera time domains, which software and devices produced the data, the launch arguments, the parameters, the static transforms and the LiDAR's own metadata. `session_metadata` writes these into the session folder.

- **One entry per recording start**, not one per session: a session can be recorded in several stretches, nodes respawn, and clock state, time domains and checked-out code can change in between. Each OFF→ON appends an entry to `session_info.yaml`.
- **Summary when the data has settled:** `session_summary.yaml` is written on every ON→OFF, after waiting (at most 10 s) for the folder to stop changing, and once more on clean shutdown. It counts files per folder, zero-byte files and frames lacking a file most frames have, so a damaged session is visible without opening every file.
- **Never blocks or stops the capture.** The ROS callbacks only queue events; subprocesses, HTTP requests, service calls and folder scans run in one worker thread. A failure is a WARN and an entry in the file's `errors`, never an exception. The node respawns (delay 5 s) like the other session services.
- **Never writes to the wrong disk.** Files are written only if a real filesystem (not an autofs stub) is mounted read-write on `~mount_point` (read from `/proc/self/mountinfo`) and the dataset root exists; the node never creates the root. Otherwise the write is deferred and retried every 5 s. All writes are atomic (temp file, fsync, rename, folder fsync).
- **Durations from the monotonic clock.** `duration_s` of a recording interval is measured with `CLOCK_MONOTONIC`, so a step of the wall clock during the recording (chrony, GNSS time arriving late) does not make it wrong or negative; only an interval started before a respawn of the node falls back to the wall-clock difference.
- **Respawn continues the session.** A new process reads the existing `session_info.yaml` and `session_summary.yaml`, appends to them, and marks an interval cut by its predecessor's death with `end_reason: unknown`. An unreadable `session_info.yaml` is moved aside (`.corrupt-<time>`) rather than overwritten.
- **Ouster metadata verbatim.** `ouster_metadata.json` is the string returned by the ouster-ros service `/ouster/get_metadata`, unchanged. If the Python service module is not installed, the service type is built from the same definition (identical md5). If the service is down, the file the driver wrote itself is copied. Source and sha256 go into `session_info.yaml`.
- **Static transforms merged.** Every latched `/tf_static` publisher contributes; entries are keyed by child frame (in tf2 a frame has one parent) and the latest message wins.
- **git as root.** The services run as root while the checkouts belong to the user, and the installed git (Ubuntu 2.25.1) refuses such "dubious ownership" repositories. git therefore runs as the checkout's owner (`runuser`) with `GIT_OPTIONAL_LOCKS=0`, so it never writes a root-owned index into the repository; if git cannot run, HEAD is read from the `.git` files.

## Storage monitor

A missing data disk does not look like an error to a writer: the mount point stays as a plain folder of the root filesystem (or an autofs stub), and files written there silently fill `/`. Only the mount table plus a real write tell a usable disk from that. `storage_monitor` probes every 5 s, in this order:
1. a real filesystem is mounted on `~mount_point` (nothing, or only an autofs stub: `NO_DISK`);
2. `~dataset_root` lies below it, on the same filesystem (else `ERROR`);
3. the mount is not read-only (`READ_ONLY`, e.g. ext4 `errors=remount-ro` after disk errors);
4. a small dot file is written, fsynced and deleted in the dataset root; a failure is classified by errno (`EROFS`, `ENOSPC`/`EDQUOT`, `ENODEV`/`ENXIO`/`ENOENT`, other).

Thresholds: below `~low_space_gb` (20 GiB) the status is `LOW_SPACE` but still writable, left only above the threshold plus 1 GiB of hysteresis; below `~min_free_gb` (1 GiB) `disk_writable` is false, so that files are never truncated by a full disk.

The probe runs in its own thread. I/O on a dying USB disk can block for a long time; a probe that takes longer than `~probe_timeout` (10 s) is reported as `ERROR`, and no new probe is started until the stuck one returns, so probes never pile up. State changes are logged at most once per 10 s (a suppressed change appears in the next line) with a reminder every 60 s while not OK. Waits use the wall clock, so `use_sim_time` does not stall the node. `probe_unix_time` in `storage_info` doubles as a heartbeat for GUIs.

`session_metadata` uses the same mount logic, and the buffer handlers write nothing until the monitor has spoken ([dataset.md](dataset.md#disk-gate)).

## session_services.launch

One launch file per rig, included inside the rig group (`ns="Multiespectral"` or `ns="Fisheye"`) like the buffer handler launch files, so the nodes are `/<rig>/recording_control`, `/<rig>/session_metadata` and `/<rig>/storage_monitor` and two rigs never collide. Both rig launches include it; the defaults are those of the Multiespectral rig, and the Fisheye launch passes its own camera time-domain topics. All three nodes respawn and never stop the capture. The launch file has no switch to leave the storage monitor out: the buffer handlers write nothing before its first message, so a rig without it would record nothing.

## Software and device versions

`session_info.yaml` used to record the git state of fixed paths (the checkouts in the user's home). That was wrong whenever the capture ran from another workspace: an overlay recorded one commit while running other code. Versions are now taken from what actually runs:
- **Packages as ROS resolves them.** `multiespectral_acquire.version_info` looks a package up like roslaunch does (rospkg, first match in `ROS_PACKAGE_PATH`, symlinks resolved), reads `package.xml` and the git state of the checkout containing it. A package installed from apt has version and path only. test_utils is not a ROS package and is found by path, with the version from its `VERSION` file.
- **`git describe` without `--dirty`.** `--dirty` refreshes and rewrites `.git/index`; the dirty state comes from `git status` with `GIT_OPTIONAL_LOCKS=0` instead, so nothing is written into the repository. Nothing in the helper raises: unknown values are `null` and `error` says why.
- **Every node logs its version line at start-up** (`<package> <version> (<describe>, <branch>)`; Python through `version_info`, C++ through the header-only `src/ros_utils/package_version.h`), so a log excerpt says which code produced it. The DHT22 node (package `temperature_driver`) keeps running when the helper cannot be imported: the measurement must not stop for a log line, which then says `version unknown`.
- **Camera identity through parameters.** After its init each camera node sets `~device/{model,serial,firmware,sdk}` (SDK = version of the library actually loaded) and deletes values a previous process left. `session_metadata` reads them from the rig namespace it already dumps, so no new topic or dependency between the nodes is needed. The Ouster's identity comes from its metadata.
- **The GNSS receiver is static.** The capture cannot query it, so `~gnss_receiver` in `session_services.launch` describes it and must be updated when the receiver or its firmware changes.
- **Per recording entry.** `software` and `devices` are written into every recording entry, because a session can last hours and a respawned node runs whatever is checked out at that moment; packages are rescanned at every recording start. The one-line `toolchain` of the latest entry is the first line of both `session_info.yaml` and `session_summary.yaml`, and the same document is published latched as JSON on `/<rig>/session_metadata/software`.
