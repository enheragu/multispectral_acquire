#!/usr/bin/env python3
"""
Generic buffer handler node in Python - truly type-agnostic
Buffers any ROS message and stores data synchronized to a main trigger
"""

import rospy
import yaml
import os
import re
import csv
import json
import math
import struct
from collections import deque, OrderedDict
import importlib
import cv2
import numpy as np
import threading
import time
import copy
import queue
from cv_bridge import CvBridge
from std_msgs.msg import Bool, String
from multispectral_acquire.lidar_scan import ScanOffset, fov_crop_box, scan_fov_time_offset
from multispectral_acquire.storage import atomic_write, atomic_write_bytes, fsync_dir
from multispectral_acquire.version_info import version_line

class TimedBuffer:
    """Thread-safe buffer of recent follower samples, kept in arrival order.

    Each entry is a dict with at least:
      'ts'      pairing time [ns] on the common (host/UTC) time base
      'arrival' host time at reception [ns]
      'data'    the raw (rospy.AnyMsg) or deserialized message
    Retention is by time: entries that arrived more than window_sec before the
    newest one are dropped, but the newest min_keep entries are always kept (a
    1 Hz sensor must still offer its last sample) and max_size is a hard cap.
    """
    def __init__(self, window_sec=3.0, max_size=300, min_keep=2):
        self.window_ns = int(window_sec * 1e9)
        self.max_size = max(int(max_size), min_keep)
        self.min_keep = min_keep
        self.buffer = deque()
        self.lock = threading.Lock()  # Protect buffer from concurrent access
        self.last_add_mono = None  # Track when buffer was last updated

    def add(self, entry):
        with self.lock:
            self.buffer.append(entry)
            self.last_add_mono = time.monotonic()
            cutoff = entry['arrival'] - self.window_ns
            while len(self.buffer) > self.min_keep and self.buffer[0]['arrival'] < cutoff:
                self.buffer.popleft()
            while len(self.buffer) > self.max_size:
                self.buffer.popleft()

    def snapshot(self):
        """Return a thread-safe copy of the buffer contents"""
        with self.lock:
            return list(self.buffer)

    def is_empty(self):
        with self.lock:
            return len(self.buffer) == 0

    def get_time_since_last_update(self):
        """Get seconds since last buffer update"""
        with self.lock:
            if self.last_add_mono is None:
                return None
            return time.monotonic() - self.last_add_mono


def decide_match(entries, target_ns, max_diff_ns_for, expired):
    """Decide which follower sample pairs with one master target.

    A decision is only final once the buffer holds a sample at or after the
    target ("bracketed"): follower samples arrive in time order, so nothing that
    arrives later can be closer than that one. Until then the request waits, at
    most until it expires (bounded wait, see ~max_wait_sec), and is then decided
    with what is there.

    entries          follower entries (see TimedBuffer), any order
    target_ns        master target [ns]
    max_diff_ns_for  callable(entry) -> pairing window [ns] for that entry
    expired          True when the request's wait deadline has passed
    Returns (decision, entry, reason): decision is 'match', 'drop' or 'wait';
    entry is the chosen (match) or closest (drop) sample or None; reason is
    'bracketed'/'timeout' for a match and a short text for a drop or a wait.
    """
    if not entries:
        return ('drop' if expired else 'wait'), None, 'no follower data'
    bracketed = any(e['ts'] >= target_ns for e in entries)
    if not bracketed and not expired:
        return 'wait', None, 'waiting for a sample at/after the target'
    best = min(entries, key=lambda e: abs(e['ts'] - target_ns))
    delta = best['ts'] - target_ns
    window = max_diff_ns_for(best)
    if abs(delta) <= window:
        return 'match', best, ('bracketed' if bracketed else 'timeout')
    side = 'after' if delta > 0 else 'before'
    return 'drop', best, (f"closest sample is {abs(delta)/1e6:.1f} ms {side} the target "
                          f"(max {window/1e6:.0f} ms)")


TIME_SOURCE_HEADER = 'header'    # header.stamp of the message (sensor/PTP/calibrated clock)
TIME_SOURCE_ARRIVAL = 'arrival'  # host clock when the handler received the message


def raw_header_stamp_ns(buff):
    """header.stamp [ns] of a serialized ROS1 message that starts with a
    std_msgs/Header ([seq u32][stamp.sec u32][stamp.nsec u32]...), or None."""
    if buff is None or len(buff) < 12:
        return None
    sec, nsec = struct.unpack_from('<II', buff, 4)
    return sec * 1000000000 + nsec


def raw_image_metadata_exposure_ns(buff):
    """metadata.exposure_time [ns] of a serialized multispectral_acquire/
    ImageWithMetadata without deserializing the image, or None.
    Layout: image (Header, height, width, encoding, is_bigendian, step, data),
    then metadata (Header, camera_timestamp u64, exposure_time u64, ...)."""
    try:
        o = 12                                                  # image.header seq + stamp
        o += 4 + struct.unpack_from('<I', buff, o)[0]           # image.header.frame_id
        o += 8                                                  # height, width
        o += 4 + struct.unpack_from('<I', buff, o)[0]           # encoding
        o += 1 + 4                                              # is_bigendian, step
        o += 4 + struct.unpack_from('<I', buff, o)[0]           # data
        o += 12                                                 # metadata.header seq + stamp
        o += 4 + struct.unpack_from('<I', buff, o)[0]           # metadata.header.frame_id
        o += 8                                                  # camera_timestamp
        return struct.unpack_from('<Q', buff, o)[0]
    except struct.error:
        return None


class TimeSourceTracker:
    """Decides, per stream, whether header stamps can be used for pairing.

    A stamp is plausible if it is within tolerance_ns of the host clock at
    reception: |arrival - stamp| <= tolerance_ns. Real delivery delays are far
    below a sensible tolerance (Ouster cloud ~0.13 s after its scan-start stamp,
    visible frame ~0.13 s after its exposure-start stamp) and real clock faults
    far above it (device uptime clocks, unset RTCs and PHCs stuck at their boot
    time are off by hours to years, an uncorrected TAI clock by 37 s).
    The state only changes after switch_count consecutive samples disagree with
    it, so a single late delivery does not flip a healthy stream to arrival
    time; the very first sample decides the initial state.
    """
    def __init__(self, tolerance_ns, switch_count=3):
        self.tolerance_ns = int(tolerance_ns)
        self.switch_count = max(1, int(switch_count))
        self.state = None
        self._disagree = 0
        self.last_offset_ns = None   # arrival - stamp of the last sample (None: no stamp)

    def is_plausible(self, stamp_ns, arrival_ns):
        return stamp_ns is not None and stamp_ns > 0 and abs(arrival_ns - stamp_ns) <= self.tolerance_ns

    def update(self, stamp_ns, arrival_ns):
        """Feed one sample; returns (state, changed)."""
        self.last_offset_ns = (arrival_ns - stamp_ns) if stamp_ns else None
        wanted = TIME_SOURCE_HEADER if self.is_plausible(stamp_ns, arrival_ns) else TIME_SOURCE_ARRIVAL
        if self.state is None:
            self.state = wanted
            return self.state, True
        if wanted == self.state:
            self._disagree = 0
            return self.state, False
        self._disagree += 1
        if self._disagree >= self.switch_count:
            self.state = wanted
            self._disagree = 0
            return self.state, True
        return self.state, False


# sensor_msgs/PointField datatype -> numpy type
POINTFIELD_DTYPES = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}


def pointcloud_dtype(fields, point_step, is_bigendian=False):
    """numpy structured dtype of one point of a stored cloud, from the 'fields'
    and 'point_step' of its yaml. Reading a .bin back:
        y = yaml.safe_load(open('0000012.yaml'))
        pts = np.fromfile('0000012.bin', dtype=pointcloud_dtype(y['fields'], y['point_step'],
                          y['is_bigendian'])).reshape(y['height'], y['width'])
    (valid when row_step == width * point_step, as for the clouds stored here)."""
    order = '>' if is_bigendian else '<'
    names, formats, offsets = [], [], []
    for f in fields:
        names.append(f['name'])
        kind = order + POINTFIELD_DTYPES[f['datatype']]
        formats.append(kind if f.get('count', 1) == 1 else (kind, f['count']))
        offsets.append(f['offset'])
    return np.dtype({'names': names, 'formats': formats, 'offsets': offsets, 'itemsize': point_step})


def _is_finite(v):
    return isinstance(v, (int, float)) and math.isfinite(v)


def navsatfix_yaml(d):
    """Per-frame yaml content of a sensor_msgs/NavSatFix (dict from _msg_to_dict).

    fix_valid says whether the position can be used: status.status >= 0
    (STATUS_FIX or better) and finite latitude/longitude. Without a fix the
    position fields (latitude, longitude, altitude, position_covariance,
    position_covariance_type) are left out instead of storing NaNs; header and
    status (status, service) are always kept, so every frame still says when
    and in which state the receiver was. With a fix, a NaN altitude or
    covariance is left out the same way."""
    out = dict(d)
    status = (d.get('status') or {}).get('status')
    valid = status is not None and status >= 0 and _is_finite(d.get('latitude')) and _is_finite(d.get('longitude'))
    out['fix_valid'] = bool(valid)
    if not valid:
        for k in ('latitude', 'longitude', 'altitude', 'position_covariance', 'position_covariance_type'):
            out.pop(k, None)
        return out
    if not _is_finite(d.get('altitude')):
        out.pop('altitude', None)
    cov = d.get('position_covariance')
    if cov is not None and not all(_is_finite(c) for c in cov):
        out.pop('position_covariance', None)
        out.pop('position_covariance_type', None)
    return out


IMU_CSV_COLUMNS = (
    ['header_stamp_ns', 'arrival_ns', 'time_source', 'seq',
     'orientation_x', 'orientation_y', 'orientation_z', 'orientation_w',
     'angular_velocity_x', 'angular_velocity_y', 'angular_velocity_z',
     'linear_acceleration_x', 'linear_acceleration_y', 'linear_acceleration_z']
    + ['orientation_covariance_%d' % i for i in range(9)]
    + ['angular_velocity_covariance_%d' % i for i in range(9)]
    + ['linear_acceleration_covariance_%d' % i for i in range(9)])


class CsvLog:
    """A per-session CSV file with one row per message (thread-safe).

    Rows are only written between start() (recording enabled) and close()
    (recording disabled, disk not writable, node shutdown), so a message racing
    with the stop cannot reopen the file. The file is opened on the first row
    after start() in append mode (a session recorded in several on/off
    stretches ends up in one file; the header is written when the file is new),
    flushed when flush_interval_sec has passed since the last flush and fsynced
    every fsync_interval_sec (bounds what a power loss can take). An existing
    file that ends in the middle of a row (its writer died while writing, e.g.
    a handler killed and respawned) is cut back to its last complete row
    first, so rows stay whole. columns: the header row, or None to take it
    from the first row's keys (write_dict)."""

    def __init__(self, path, columns=None, flush_interval_sec=1.0, fsync_interval_sec=10.0):
        self.path = path
        self.columns = list(columns) if columns else None
        self.flush_interval_sec = flush_interval_sec
        self.fsync_interval_sec = fsync_interval_sec
        self._f = None
        self._csv = None
        self._active = False
        self._last_flush = 0.0
        self._last_fsync = 0.0
        self._lock = threading.Lock()
        self.rows = 0

    def start(self):
        with self._lock:
            self._active = True

    @property
    def active(self):
        return self._active

    def write_dict(self, row):
        """Row as a dict; the first row fixes the columns (missing keys -> empty)."""
        if self.columns is None:
            self.columns = list(row)
        return self.write_row([row.get(c, '') for c in self.columns])

    def write_row(self, values):
        with self._lock:
            if not self._active:
                return False
            if self._f is None:
                self._cut_incomplete_row()
                new = not os.path.exists(self.path) or os.path.getsize(self.path) == 0
                self._f = open(self.path, 'a', newline='')
                self._csv = csv.writer(self._f)
                if new:
                    self._csv.writerow(self.columns)
                self._last_flush = time.monotonic()
            self._csv.writerow(values)
            self.rows += 1
            if time.monotonic() - self._last_flush >= self.flush_interval_sec:
                self._f.flush()
                self._last_flush = time.monotonic()
            return True

    def _cut_incomplete_row(self):
        """Truncate the file after its last newline (nothing if it ends in one)."""
        try:
            size = os.path.getsize(self.path)
        except OSError:
            return
        if size == 0:
            return
        with open(self.path, 'rb+') as f:
            pos = size
            while pos > 0:
                start = max(0, pos - 4096)
                f.seek(start)
                chunk = f.read(pos - start)
                i = chunk.rfind(b'\n')
                if i >= 0:
                    pos = start + i + 1
                    break
                pos = start
            if pos == size:
                return
            f.truncate(pos)
            os.fsync(f.fileno())
        rospy.logwarn(f"[CsvLog] {self.path} ended with an incomplete row (its previous writer died while "
                      f"writing): {size - pos} byte(s) cut, appending after the last complete row")

    def flush(self):
        with self._lock:
            if self._f is not None:
                self._f.flush()
                self._last_flush = time.monotonic()
                if self.fsync_interval_sec and self._last_flush - self._last_fsync >= self.fsync_interval_sec:
                    os.fsync(self._f.fileno())
                    self._last_fsync = self._last_flush

    def close(self):
        """Stop writing; flush, sync and close. Returns True if a file was open."""
        with self._lock:
            self._active = False
            if self._f is None:
                return False
            self._f.flush()
            os.fsync(self._f.fileno())
            self._f.close()
            self._f = self._csv = None
            return True


class ImuCsvWriter(CsvLog):
    """Every sensor_msgs/Imu sample of a session, one row each (IMU_CSV_COLUMNS)."""

    def __init__(self, path, flush_interval_sec=1.0, fsync_interval_sec=10.0):
        super().__init__(path, IMU_CSV_COLUMNS, flush_interval_sec, fsync_interval_sec)

    def write(self, m, stamp_ns, arrival_ns, source):
        def f(v):
            return format(float(v), '.9g')
        row = [str(stamp_ns if stamp_ns is not None else ''), str(arrival_ns), source, str(m.header.seq),
               f(m.orientation.x), f(m.orientation.y), f(m.orientation.z), f(m.orientation.w),
               f(m.angular_velocity.x), f(m.angular_velocity.y), f(m.angular_velocity.z),
               f(m.linear_acceleration.x), f(m.linear_acceleration.y), f(m.linear_acceleration.z)]
        row += [f(v) for v in m.orientation_covariance]
        row += [f(v) for v in m.angular_velocity_covariance]
        row += [f(v) for v in m.linear_acceleration_covariance]
        return self.write_row(row)


class RecentSamples:
    """The last samples of an auxiliary topic, to attach the one closest to a
    stored message (e.g. the GNSS time reference of a fix). Thread-safe."""

    def __init__(self, maxlen=64):
        self.samples = deque(maxlen=maxlen)     # (stamp_ns, arrival_ns, msg)
        self.lock = threading.Lock()

    def add(self, stamp_ns, arrival_ns, msg):
        with self.lock:
            self.samples.append((stamp_ns, arrival_ns, msg))

    def newest_stamp(self):
        with self.lock:
            return self.samples[-1][0] if self.samples else None

    def closest(self, t_ns):
        with self.lock:
            if not self.samples:
                return None
            return min(self.samples, key=lambda x: abs(x[0] - t_ns))


def time_reference_yaml(sample, fix_stamp_ns):
    """gnss_time entry of a GNSS yaml from the closest sensor_msgs/TimeReference
    (time_ref = GNSS UTC, header.stamp = host reception)."""
    host_ns, _, m = sample
    utc_ns = m.time_ref.to_nsec()
    return {'utc_ns': utc_ns, 'host_ns': host_ns, 'host_minus_gnss_ns': host_ns - utc_ns, 'source': m.source,
            'sample_minus_fix_ns': host_ns - fix_stamp_ns}


def flatten_dict(d, prefix=''):
    """{'header': {'seq': 1}, 'sentence': 'x'} -> {'header.seq': 1, 'sentence': 'x'};
    lists are kept as one JSON value."""
    out = {}
    for k, v in d.items():
        key = f"{prefix}{k}"
        if isinstance(v, dict):
            out.update(flatten_dict(v, key + '.'))
        elif isinstance(v, (list, tuple)):
            out[key] = json.dumps(v)
        else:
            out[key] = v
    return out


def atomic_write_yaml(path, obj, fsync=True):
    atomic_write(path, lambda f: f.write(yaml.dump(obj, default_flow_style=False).encode()), fsync)


class StoreWorker:
    """Runs a handler's store jobs in order in one thread, so PNG encoding and
    fsync never block the subscriber and pairing threads. The backlog is
    bounded (~store_backlog_max): beyond it jobs are dropped and counted
    (a disk that cannot keep up; the storage monitor then stops all writes).
    drain() waits for the queued jobs, used on shutdown."""

    def __init__(self, label, max_backlog=100):
        self.label = label
        self.max_backlog = max_backlog
        self.q = queue.Queue()
        self.dropped = 0
        self._busy = 0
        self._lock = threading.Lock()
        self._thread = threading.Thread(target=self._run, name='store', daemon=True)
        self._thread.start()

    def submit(self, fn, *args):
        with self._lock:
            if self.q.qsize() >= self.max_backlog:
                self.dropped += 1
                rospy.logwarn_throttle(10.0, f"[BufferHandler::{self.label}] Store backlog of {self.max_backlog} "
                                             f"frames (disk too slow?): {self.dropped} frame(s) dropped so far")
                return False
            self.q.put((fn, args))
            return True

    def _run(self):
        while True:
            fn, args = self.q.get()
            with self._lock:
                self._busy += 1
            try:
                fn(*args)
            except Exception as e:
                rospy.logerr_throttle(10.0, f"[BufferHandler::{self.label}] Store job failed: {e}")
            finally:
                with self._lock:
                    self._busy -= 1
                self.q.task_done()

    def pending(self):
        with self._lock:
            return self.q.qsize() + self._busy

    def drain(self, timeout_sec):
        t0 = time.monotonic()
        while self.pending() and time.monotonic() - t0 < timeout_sec:
            time.sleep(0.02)
        return self.pending() == 0


INTERMEDIATE_NAME = re.compile(r'^(\d+)_(\d+)$')


def frame_of(name):
    """Dataset frame a stored file belongs to: '0000012' for an intermediate
    '0000012_5' (calibration mode), the name itself otherwise."""
    m = INTERMEDIATE_NAME.match(name)
    return m.group(1) if m else name


class IntermediateFrames:
    """Calibration mode: the samples of a follower stream between two paired
    ones, stored as well (HITOS naming). When a sample is paired with master
    frame N+1, the samples strictly between the one paired with frame N and this
    one are named <N>_<n>, n counting every sample since frame N's (1, 2, ...; a
    capped stream keeps the true index). They belong to frame N: written iff it
    was recorded. Only the samples still buffered are available.

    Storage rate cap by time (max_hz, ~store_max_hz; 0 = every sample): only the
    samples closest to the instants paired + k / max_hz are stored (k = 1, 2, ...
    up to half a step before the next paired sample; within half a step of the
    instant): about max_hz however fast the stream runs, its own rate when it is
    slower. With 1 Hz frames and 2 Hz, the LWIR and the LiDAR store the sample
    closest to the middle of the interval."""

    def __init__(self, max_hz):
        self.max_hz = float(max_hz or 0.0)
        self.prev = None     # (paired ts, frame info) of the last paired sample

    def on_paired(self, entries, ts_ns, frame):
        """entries: buffered samples ({'ts': ...}); ts_ns: pairing time of the
        sample paired now; frame: anything describing its master frame.
        Returns (frame info of the previous paired sample, [(n, entry)] to
        store), or (None, []) when there is no previous paired sample."""
        prev, self.prev = self.prev, (ts_ns, frame)
        if prev is None or ts_ns <= prev[0]:
            return None, []
        inter = sorted((e for e in entries if prev[0] < e['ts'] < ts_ns), key=lambda e: e['ts'])
        numbered = list(enumerate(inter, 1))
        if self.max_hz <= 0 or not numbered:
            return prev[1], numbered
        step = 1e9 / self.max_hz
        chosen = {}
        k = 1
        while prev[0] + k * step <= ts_ns - step / 2:
            at = prev[0] + k * step
            n, best = min(numbered, key=lambda x: abs(x[1]['ts'] - at))
            if abs(best['ts'] - at) <= step / 2:
                chosen[n] = best
            k += 1
        return prev[1], sorted(chosen.items())


class FrameRecordGate:
    """Which frames belong to the recording, as decided by the master handler.

    The master handler (the camera all files are named after) publishes per
    master frame on its ~frame_record topic whether it wrote it; a frame it
    does not record gets false at once. When it accepts a frame it first
    announces it on ~frame_queued (its files are queued, the decision
    follows). A follower or store handler hands its files for frame <img_name> to
    submit(); they are written iff the master wrote that frame, so every frame
    is either complete or absent whatever order the recording switch reached
    the processes in (they all get it at slightly different times).

    The master writes before it decides, so a slow or stalled disk delays the
    decision. Files of a queued frame therefore wait up to queued_wait_sec for
    it; files without any word from the master (master not running) only
    wait_sec. Files whose decision does not arrive in time are not written
    (counted, WARN): without a master file the frame does not exist in the
    dataset. At most max_waiting frames wait; beyond that the oldest is
    dropped (memory bound)."""

    def __init__(self, wait_sec, queued_wait_sec, label, max_waiting=150, keep=512):
        self.wait_sec = wait_sec
        self.queued_wait_sec = max(wait_sec, queued_wait_sec)
        self.label = label
        self.max_waiting = max_waiting
        self.keep = keep
        self.recorded = OrderedDict()     # img_name -> bool (final decisions)
        self.queued = OrderedDict()       # img_name -> True (queued by the master, no decision yet)
        self.waiting = OrderedDict()      # img_name -> [(deadline_mono, fn, args)]
        self.lock = threading.Lock()
        self.not_recorded = 0
        self.no_decision = 0

    @staticmethod
    def _trim(d, n):
        while len(d) > n:
            d.popitem(last=False)

    def on_record(self, img_name, recorded):
        """recorded: True/False (the decision), None (~frame_queued: it follows)."""
        now = time.monotonic()
        with self.lock:
            if recorded is None:
                if img_name not in self.recorded:
                    self.queued[img_name] = True
                    self._trim(self.queued, self.keep)
                    if img_name in self.waiting:
                        self.waiting[img_name] = [(now + self.queued_wait_sec, fn, args)
                                                  for _, fn, args in self.waiting[img_name]]
                return
            self.recorded[img_name] = bool(recorded)
            self.recorded.move_to_end(img_name)
            self._trim(self.recorded, self.keep)
            self.queued.pop(img_name, None)
            jobs = self.waiting.pop(img_name, [])
        self._run(recorded, jobs)

    def submit(self, img_name, fn, *args):
        dropped = None
        with self.lock:
            decided = self.recorded.get(img_name)
            if decided is None:
                wait = self.queued_wait_sec if img_name in self.queued else self.wait_sec
                self.waiting.setdefault(img_name, []).append((time.monotonic() + wait, fn, args))
                if len(self.waiting) > self.max_waiting:
                    dropped = self.waiting.popitem(last=False)[0]
                    self.no_decision += 1
        if dropped is not None:
            rospy.logwarn_throttle(10.0, f"[BufferHandler::{self.label}] More than {self.max_waiting} frames waiting "
                                         f"for the master's decision: '{dropped}' not written "
                                         f"({self.no_decision} so far)")
        if decided is not None:
            self._run(decided, [(None, fn, args)])

    def _run(self, recorded, jobs):
        for _, fn, args in jobs:
            if recorded:
                fn(*args)
            else:
                self.not_recorded += 1

    def expire(self):
        now = time.monotonic()
        expired = []
        with self.lock:
            for name in list(self.waiting):
                jobs = [j for j in self.waiting[name] if j[0] > now]
                if len(jobs) != len(self.waiting[name]):
                    expired.append((name, name in self.queued))
                if jobs:
                    self.waiting[name] = jobs
                else:
                    del self.waiting[name]
        for name, queued in expired:
            self.no_decision += 1
            if queued:
                rospy.logwarn_throttle(10.0, f"[BufferHandler::{self.label}] The master queued '{name}' but did not "
                                             f"report writing it within {self.queued_wait_sec:.0f} s: not written "
                                             f"({self.no_decision} so far; master disk stalled or master died?)")
            else:
                rospy.logwarn_throttle(10.0, f"[BufferHandler::{self.label}] No frame_record decision from the master "
                                             f"for '{name}' within {self.wait_sec:.1f} s: not written "
                                             f"({self.no_decision} so far; is the master handler running?)")


class WallTimer:
    """Calls fn() every period_sec of WALL time from a daemon thread.

    Used for the deadlines and flushes instead of rospy.Timer, which follows
    /clock under use_sim_time (bag replay) and stops when the bag ends, so the
    last waiting frames would never be decided and buffered files never
    flushed. Exceptions are logged (throttled) and the timer keeps running."""

    def __init__(self, period_sec, fn, name):
        self.period_sec = period_sec
        self.fn = fn
        self.name = name
        self._thread = threading.Thread(target=self._run, name=name, daemon=True)
        self._thread.start()

    def _run(self):
        while not rospy.is_shutdown():
            time.sleep(self.period_sec)
            try:
                self.fn()
            except Exception as e:
                rospy.logerr_throttle(10.0, f"[{self.name}] {e}")


def host_now_ns():
    """Host (ROS) time [ns] at reception; 0 under use_sim_time before the first
    /clock message, see the callers."""
    return rospy.Time.now().to_nsec()


FOV_PARAMS = ('fov_enabled', 'fov_use_angular', 'fov_h_min_deg', 'fov_h_max_deg', 'fov_v_min_deg',
              'fov_v_max_deg', 'fov_col_start', 'fov_col_end', 'fov_row_start', 'fov_row_end')


def read_fov_params():
    return {k: rospy.get_param('~' + k) for k in FOV_PARAMS if rospy.has_param('~' + k)}


class SyncHandlerBase:
    """What every pairing node shares: the pairing/time-source parameters, the
    master target, time source and time domain tracking, throttled logging and
    the pairing statistics. Subclasses set self.data_topic (log label) and
    self.main_topic before calling _init_sync_common()."""

    def _init_sync_common(self, default_max_time_diff):
        # Pairing window: a follower sample is paired with a master frame only if
        # |sample time - master target| <= max_time_diff (seconds).
        self.max_time_diff = rospy.get_param('~max_time_diff', default_max_time_diff)

        # Time source (see TimeSourceTracker). Samples are paired by header.stamp
        # while it is within stamp_tolerance_sec of the host clock at reception,
        # otherwise by arrival time (minus arrival_latency_sec, the typical delay
        # between capture and reception) with the wider max_time_diff_arrival
        # window. Every change is logged, published latched on ~time_source and
        # stored as time_source in the yaml files.
        # 1 s: >7x the largest real delivery delay (Ouster ~0.13 s), equal to the
        # camera nodes' own guard (~max_stamp_host_diff), and far below any real
        # clock fault (TAI 37 s, uptime clocks).
        self.stamp_tolerance_sec = rospy.get_param('~stamp_tolerance_sec', 1.0)
        self.time_source_switch_count = rospy.get_param('~time_source_switch_count', 3)
        self.arrival_latency_sec = rospy.get_param('~arrival_latency_sec', 0.0)
        self.max_time_diff_arrival = rospy.get_param('~max_time_diff_arrival', self.max_time_diff)
        # Same check for the master stamps; in arrival mode the master exposure
        # start is taken as arrival - master_arrival_latency_sec (Basler: ~0.13 s
        # from exposure start to reception, exposure + paced transfer).
        self.master_arrival_latency_sec = rospy.get_param('~master_arrival_latency_sec', 0.13)
        # Bounded wait: a master frame waits up to max_wait_sec (from its arrival)
        # for a follower sample at/after its target before it is decided with what
        # the buffer holds. Must cover the follower period plus its delivery delay
        # relative to the master's (see decide_match()).
        self.max_wait_sec = rospy.get_param('~max_wait_sec', 0.5)
        # Time domain of the master camera (latched ~time_domain of its node, see
        # GenericBufferHandler), stored in the provenance.
        self.master_time_domain_topic = rospy.get_param(
            '~master_time_domain_topic',
            self.main_topic.rsplit('/', 1)[0] + '/time_domain' if '/' in self.main_topic else '')

        self._throttle_last = {}
        self._throttle_counts = {}
        self._stats = {'matched': 0, 'dropped': 0, 'abs_delta_ms': []}
        tol_ns = int(self.stamp_tolerance_sec * 1e9)
        self.time_source = TimeSourceTracker(tol_ns, self.time_source_switch_count)
        self.master_time_source = TimeSourceTracker(tol_ns, self.time_source_switch_count)
        self._ts_change_last_warn = {}
        self._ts_change_suppressed = {}
        # Current time source of this handler's input, latched for GUIs/monitors.
        self.time_source_pub = rospy.Publisher('~time_source', String, queue_size=1, latch=True)
        # Provenance of every pairing (JSON), for store handlers behind crop nodes.
        self.sync_info_pub = rospy.Publisher('~sync_info', String, queue_size=20)
        self.time_domain = None
        self.master_time_domain = None

    def _subscribe_master_time_domain(self, exclude=''):
        if self.master_time_domain_topic and self.master_time_domain_topic != exclude:
            self.master_time_domain_sub = rospy.Subscriber(self.master_time_domain_topic, String,
                                                           self._time_domain_cb, callback_args='master')

    def _master_request(self, msg, arrival_ns):
        """Pairing request for one master frame (ImageWithMetadata).

        Master stamp = exposure START of the master camera (header.stamp ==
        metadata.camera_timestamp). Every follower is paired to the master's
        mid-exposure, the instant the master image represents:
          target = master stamp + master exposure / 2
        (it used to be shifted by the FOLLOWER's exposure instead, which moved the
        target by up to ~65 ms with the Basler auto-exposure cap of 130 ms and
        aligned LWIR/LiDAR/slow sensors with the master's exposure start)."""
        camera_timestamp = msg.metadata.header.stamp.to_nsec()
        exposure_time = int(msg.metadata.exposure_time)
        master_source, changed = self.master_time_source.update(camera_timestamp, arrival_ns)
        if changed:
            self._on_time_source_change('master', self.master_time_source, camera_timestamp, arrival_ns)
        if master_source == TIME_SOURCE_ARRIVAL:
            # Master clock not plausible: estimate its exposure start from arrival.
            camera_timestamp = arrival_ns - int(self.master_arrival_latency_sec * 1e9)
        if exposure_time > 0:
            sync_timestamp = camera_timestamp + (exposure_time // 2)
        else:
            rospy.logwarn_throttle(60.0, f"[BufferHandler::{self.data_topic}] Master frame without exposure_time, "
                                         f"pairing to the master stamp (exposure start)")
            sync_timestamp = camera_timestamp
        now_mono = time.monotonic()
        return {
            'target': sync_timestamp,
            'base_name': msg.metadata.img_name,
            'master_stamp': msg.metadata.header.stamp.to_nsec(),
            'master_exposure': exposure_time,
            'master_source': master_source,
            'created_mono': now_mono,
            'deadline_mono': now_mono + self.max_wait_sec,
            # A frame belongs to the dataset iff its master frame arrived while
            # recording (the master handler stores it on arrival); its followers
            # are stored by this flag, not by the state when they are decided
            # (up to max_wait_sec later), so start/stop cut whole frames.
            'record': bool(getattr(self, 'recording_enabled', False)),
        }

    def _master_provenance(self, request):
        """Master part of a follower's sync provenance."""
        return {
            'master_img_name': request['base_name'],
            'target_ns': request['target'],              # master stamp + master exposure/2
            'master_stamp_ns': request['master_stamp'],
            'master_exposure_ns': request['master_exposure'],
            'master_time_source': request['master_source'],
            'master_time_domain': self.master_time_domain or 'unknown',
        }

    def _publish_sync_info(self, sync, record):
        """sync + 'record' (store this frame?) for the store handlers behind the
        crop nodes; 'record' is not part of the stored provenance."""
        try:
            self.sync_info_pub.publish(String(json.dumps(dict(sync, record=bool(record)))))
        except Exception as e:
            rospy.logwarn_throttle(10.0, f"[BufferHandler::{self.data_topic}] Could not publish sync_info: {e}")

    def _time_domain_cb(self, msg, which):
        if which == 'input':
            changed = msg.data != self.time_domain
            self.time_domain = msg.data
        else:
            changed = msg.data != self.master_time_domain
            self.master_time_domain = msg.data
        if changed:
            rospy.loginfo(f"[BufferHandler::{self.data_topic}] Time domain of "
                          f"{'input' if which == 'input' else 'master'} camera: {msg.data}")

    def _type_has_leading_header(self, msg_type):
        """True if messages of msg_type serialize a std_msgs/Header first
        (directly, or as the first field of their first field, e.g.
        ImageWithMetadata -> image -> header)."""
        for _ in range(4):
            if msg_type in ('std_msgs/Header', 'Header'):
                return True
            cls = self._get_message_class(msg_type) if '/' in msg_type else None
            if cls is None or not getattr(cls, '_slot_types', None):
                return False
            msg_type = cls._slot_types[0]
        return False

    def _on_time_source_change(self, which, tracker, stamp_ns, arrival_ns):
        """Publish (input stream) and log a time source change. The log is a WARN
        on every change after the first decision, throttled to one per 10 s
        with the number of changes in between, so a flapping clock cannot flood
        the log."""
        state = tracker.state
        if which == 'input':
            self.time_source_pub.publish(String(state))
        stream = self.data_topic if which == 'input' else f"master {self.main_topic}"
        if stamp_ns is None:
            detail = "the message has no header.stamp"
        else:
            detail = (f"header.stamp - host time at reception = {(stamp_ns - arrival_ns)/1e9:+.3f} s "
                      f"(tolerance +-{self.stamp_tolerance_sec:.3f} s)")
        first = which not in self._ts_change_last_warn
        if first and state == TIME_SOURCE_HEADER:
            self._ts_change_last_warn[which] = -1e9
            rospy.loginfo(f"[BufferHandler::{self.data_topic}] Time source of {stream}: header stamps ({detail})")
            return
        now = time.monotonic()
        if now - self._ts_change_last_warn.get(which, -1e9) < 10.0:
            self._ts_change_suppressed[which] = self._ts_change_suppressed.get(which, 0) + 1
            return
        self._ts_change_last_warn[which] = now
        n = self._ts_change_suppressed.pop(which, 0)
        extra = f" ({n} more change(s) in the last 10 s)" if n else ""
        if state == TIME_SOURCE_ARRIVAL:
            rospy.logwarn(f"[BufferHandler::{self.data_topic}] Time source of {stream} -> ARRIVAL: {detail}. "
                          f"Pairing by arrival time, stored files are marked time_source: arrival{extra}")
        else:
            rospy.logwarn(f"[BufferHandler::{self.data_topic}] Time source of {stream} -> header stamps again: "
                          f"{detail}{extra}")

    def _max_diff_ns_for(self, entry):
        if entry.get('source') == TIME_SOURCE_ARRIVAL:
            return int(self.max_time_diff_arrival * 1e9)
        return int(self.max_time_diff * 1e9)

    def _warn_count(self, key, interval_sec, build_msg):
        """Count events and emit at most one WARN per interval with the count, so a
        persistent fault cannot flood the log."""
        self._throttle_counts[key] = self._throttle_counts.get(key, 0) + 1
        now = time.monotonic()
        if now - self._throttle_last.get(key, -1e9) >= interval_sec:
            self._throttle_last[key] = now
            n = self._throttle_counts[key]
            self._throttle_counts[key] = 0
            rospy.logwarn(build_msg(n))

    def _count_match(self, delta_ns):
        self._stats['matched'] += 1
        self._stats['abs_delta_ms'].append(abs(delta_ns) / 1e6)

    def _count_drop(self):
        self._stats['dropped'] += 1

    def _log_stats(self, event=None):
        st = self._stats
        self._stats = {'matched': 0, 'dropped': 0, 'abs_delta_ms': []}
        if not st['matched'] and not st['dropped']:
            return
        d = sorted(st['abs_delta_ms'])
        dist = (f", |delta| median {d[len(d)//2]:.1f} ms, max {d[-1]:.1f} ms" if d else "")
        rospy.loginfo(f"[BufferHandler::{self.data_topic}] Last 60 s: paired {st['matched']}, "
                      f"not paired {st['dropped']}{dist}")

    def _get_message_class(self, msg_type):
        """Dynamically import message class from type string"""
        try:
            parts = msg_type.split('/')
            if len(parts) != 2:
                return None
            
            pkg, msg_name = parts
            module = importlib.import_module(f"{pkg}.msg")
            return getattr(module, msg_name)
        except Exception as e:
            rospy.logwarn(f"[BufferHandler::{self.data_topic}] Failed to import {msg_type}: {e}")
            return None


class GenericBufferHandler(SyncHandlerBase):
    """Generic buffer handler for any ROS message type"""
    
    def __init__(self):
        # Parameters
        self.handler_type = rospy.get_param('~handler_type', 'generic')
        self.data_topic = rospy.get_param('~data_topic')
        self.main_topic = rospy.get_param('~main_topic', '')
        self.store_data = rospy.get_param('~store_data', True)

        # Auto-detect store_all: if no main_topic, store everything
        if not self.main_topic:
            self.store_all = True
            rospy.loginfo(f"[BufferHandler::{self.data_topic}] No main_topic -> auto-enabling store_all mode")
        else:
            self.store_all = rospy.get_param('~store_all', False)
        
        self._init_sync_common(default_max_time_diff=0.1)

        # Camera time domains (latched std_msgs/String ~time_domain of the camera
        # nodes: ptp_utc, ptp_tai_corrected, sw_calibrated, uncalibrated), stored in
        # the sync provenance of every file. Default: <camera>/time_domain next to
        # <camera>/image_with_metadata ('' disables).
        def _sibling(topic, name):
            return topic.rsplit('/', 1)[0] + '/' + name if '/' in topic else name
        self.time_domain_topic = rospy.get_param(
            '~time_domain_topic', _sibling(self.data_topic, 'time_domain') if self.handler_type == 'image' else '')
        # Store handlers behind a processing node (LiDAR crop) do not pair anything
        # themselves: they take the provenance of each frame from the ~sync_info of
        # the handler that paired it (std_msgs/String, JSON), waiting up to
        # sync_info_wait_sec for it.
        self.sync_info_topic = rospy.get_param('~sync_info_topic', '')
        self.sync_info_wait_sec = rospy.get_param('~sync_info_wait_sec', 1.0)
        # Follower samples kept for pairing (by arrival time; hard cap in samples).
        # Must exceed max_wait_sec plus the master's delivery delay (~0.13 s).
        self.buffer_window_sec = rospy.get_param('~buffer_window_sec', 3.0)
        self.buffer_max_size = rospy.get_param('~buffer_max_size', 300)
        # Master frames waiting for their follower sample (oldest dropped first).
        self.pending_sync_max_size = 10
        # Spinning LiDAR cloud paired by itself (Fisheye rig): pair it at the time
        # its sweep crossed the fov_* box (whole cloud if no box) instead of its
        # scan-start stamp; see scan_fov_time_offset(). The Multispectral rig
        # uses the ouster_scan handler instead.
        self.lidar_scan_offset = rospy.get_param('~lidar_scan_offset', False)
        self.fov = read_fov_params()
        self.scan_offset = ScanOffset(rospy.get_param('~scan_offset_fallback_sec', 0.05) * 1e9)
        # Instant a follower sample represents, relative to its stamp. A camera
        # follower whose stamp is its exposure START (Basler) is paired at its own
        # mid-exposure with ~sample_exposure_centre (metadata.exposure_time / 2),
        # like the master; ~sample_time_offset_sec adds a constant (e.g. a measured
        # LWIR offset). Both 0 by default: the sample is paired by its stamp.
        self.sample_exposure_centre = rospy.get_param('~sample_exposure_centre', False)
        self.sample_time_offset_ns = int(rospy.get_param('~sample_time_offset_sec', 0.0) * 1e9)
        # Calibration mode (docs/dataset.md): a follower with ~calibration_mode
        # also stores the samples between two paired ones as <frame>_<n>, at most
        # ~store_max_hz (0 = all, see IntermediateFrames); ~store_raw writes the
        # pixels of any image handler as .npy instead of PNG (no encoding cost).
        self.store_raw = rospy.get_param('~store_raw', False)
        self.intermediates = None
        if rospy.get_param('~calibration_mode', False) and self.main_topic and not self.store_all \
                and self.store_data:
            self.intermediates = IntermediateFrames(rospy.get_param('~store_max_hz', 0.0))

        # Storage path (created when the first file of a recording is written,
        # see _ensure_storage_path)
        self.storage_path = rospy.get_param('~output_path')
        # Durability: every file is written atomically (temp file + rename, data
        # file before its yaml) and, with ~fsync_files, fsynced before the rename,
        # with one fsync of the folder per frame. Writes run in a StoreWorker
        # thread and are drained on shutdown.
        self.fsync_files = rospy.get_param('~fsync_files', True)
        self.store_worker = StoreWorker(self.data_topic, rospy.get_param('~store_backlog_max', 100))
        # Dataset disk gate (latched std_msgs/Bool of the rig's storage monitor,
        # README_session_services.md): while false nothing is written and no
        # folder is created (an unmounted disk is a plain folder of / that would
        # silently fill the root filesystem); data keeps being republished.
        # Not writable until the monitor's first message, so a handler that
        # starts or respawns while the disk is absent creates nothing; '' = no gate.
        self.disk_writable_topic = rospy.get_param('~disk_writable_topic', 'storage_monitor/disk_writable')
        self.disk_writable = not self.disk_writable_topic
        self._skipped_not_writable = 0
        # Frame membership: the master handler (ImageWithMetadata, store_all, the
        # camera every file is named after) publishes per frame whether it wrote
        # it (~frame_record, JSON {img_name, stamp_ns, recorded, reason}), and
        # before writing it that it queued it (~frame_queued, JSON {img_name,
        # stamp_ns}); every follower/store handler with ~frame_record_topic
        # writes a frame's files iff the master did (FrameRecordGate). Without
        # it a follower falls back to its own recording switch state when the
        # master frame arrived.
        self.publish_frame_record = rospy.get_param(
            '~publish_frame_record', self.store_all and self.handler_type == 'image' and not self.sync_info_topic)
        self.frame_record_topic = rospy.get_param('~frame_record_topic', '')
        self.frame_queued_topic = rospy.get_param(
            '~frame_queued_topic', self.frame_record_topic.rsplit('/', 1)[0] + '/frame_queued'
            if '/' in self.frame_record_topic else 'frame_queued')
        self.frame_gate = None
        # Auxiliary samples attached to every stored yaml (closest to its stamp):
        # ~time_reference_topic (sensor_msgs/TimeReference: GNSS UTC vs host
        # time, stored as gnss_time) and ~fix_quality_topic (any message, e.g. the
        # GGA fix quality, stored as fix_quality). Both off when empty.
        self.attachments = {}
        for key, param in (('gnss_time', '~time_reference_topic'), ('fix_quality', '~fix_quality_topic')):
            topic = rospy.get_param(param, '')
            if topic and self.store_data:
                self.attachments[key] = (topic, RecentSamples())
        # Per-session CSV of every message received while recording, in
        # <output_path>/<~csv_name>: handler_type imu (besides the per-frame yaml
        # of the paired sample, fixed IMU columns) and handler_type csv_log (a
        # logger for any stamped topic, e.g. raw NMEA sentences: header stamp,
        # arrival, time source and the message fields flattened; no per-frame
        # files). csv_log checks ~message_type at start-up and idles with a WARN
        # when that type is not installed.
        self.csv_out = None
        self.csv_log_idle = False
        csv_path = os.path.join(self.storage_path, rospy.get_param('~csv_name', 'samples.csv'))
        if self.handler_type == 'imu' and self.store_data:
            self.csv_out = ImuCsvWriter(csv_path, rospy.get_param('~csv_flush_sec', 1.0))
        elif self.handler_type == 'csv_log' and self.store_data:
            message_type = rospy.get_param('~message_type', '')
            if message_type and self._get_message_class(message_type) is None:
                rospy.logwarn(f"[BufferHandler::{self.data_topic}] Message type {message_type} is not available "
                              f"on this system: not logging {self.data_topic} (idle)")
                self.csv_log_idle = True
            else:
                self.csv_out = CsvLog(csv_path, None, rospy.get_param('~csv_flush_sec', 1.0))
        
        # Recording control flag (default: disabled until explicitly enabled)
        self.recording_enabled = False
        # Serializes the recording switch and disk gate callbacks (they start and
        # stop the CSV log).
        self._gate_lock = threading.Lock()
        # Each rig has its own recording switch (Multispectral and Fisheye run side
        # by side and must be started/stopped independently).
        self.recording_control_topic = rospy.get_param('~recording_control_topic',
                                                       '/Multispectral/recording_enabled')
        
        rospy.loginfo(f"[BufferHandler::{self.data_topic}] Storage path: {self.storage_path}")
        rospy.loginfo(f"[BufferHandler::{self.data_topic}] Handler type: {self.handler_type}")
        rospy.loginfo(f"[BufferHandler::{self.data_topic}] Mode: {'STORE ALL' if self.store_all else f'Main-triggered (max_diff={self.max_time_diff}s)'}")
        
        if self.store_data:
            rospy.loginfo(f"[BufferHandler::{self.data_topic}] Storage: ENABLED (waiting for {self.recording_control_topic}"
                          f"{' and ' + self.disk_writable_topic if self.disk_writable_topic else ''})")
        else:
            rospy.loginfo(f"[BufferHandler::{self.data_topic}] Storage: DISABLED (sync-only mode)")
        
        # Buffer
        self.buffer = TimedBuffer(window_sec=self.buffer_window_sec, max_size=self.buffer_max_size)
        self.pending_sync = deque()
        self.pending_sync_lock = threading.Lock()  # guards pending_sync and the match decisions
        self._publish_lock = threading.Lock()
        self.bridge = CvBridge()
        self._has_header = None   # does the data type start with a std_msgs/Header?
        self._sync_info_cache = OrderedDict()   # master img_name -> provenance dict
        self._sync_info_waiting = OrderedDict() # master img_name -> (msg, deadline_mono)
        self._sync_info_lock = threading.Lock()
        # Input topic state (STANDBY until published); set before any subscription
        # so that early callbacks find it.
        self.topic_active = False
        self._topic_state_lock = threading.Lock()
        
        # Publisher for synchronized data (will be created dynamically with correct type)
        self.sync_topic = rospy.get_param('~sync_topic', self.data_topic.rstrip('/') + '_sync')
        self.sync_pub = None  # Will be initialized on first message
        self.sync_msg_class = None
        rospy.loginfo(f"[BufferHandler::{self.data_topic}] Will republish to: {self.sync_topic}")
        if self.intermediates is not None:
            cap = self.intermediates.max_hz
            rospy.loginfo(f"[BufferHandler::{self.data_topic}] Calibration mode: samples between paired ones "
                          f"stored as <frame>_<n>, {'at most %g Hz' % cap if cap else 'no rate cap'}")
        if self.store_raw:
            rospy.loginfo(f"[BufferHandler::{self.data_topic}] Pixels stored as .npy")
        
        if self.time_domain_topic:
            self.time_domain_sub = rospy.Subscriber(self.time_domain_topic, String, self._time_domain_cb,
                                                    callback_args='input')
        self._subscribe_master_time_domain(exclude=self.time_domain_topic)
        if self.sync_info_topic:
            self.sync_info_sub = rospy.Subscriber(self.sync_info_topic, String, self._sync_info_cb,
                                                  queue_size=50)
            self.sync_info_timer = WallTimer(0.1, self._flush_sync_info_waiting, 'sync_info_flush')

        self.attachment_subs = [rospy.Subscriber(topic, rospy.AnyMsg, self._attachment_cb, callback_args=key)
                                for key, (topic, _) in self.attachments.items()]
        if self.publish_frame_record:
            self.frame_record_pub = rospy.Publisher('~frame_record', String, queue_size=100)
            self.frame_queued_pub = rospy.Publisher('~frame_queued', String, queue_size=100)
        if self.frame_record_topic and self.store_data:
            # Wait for the master's decision: 5 s without any word from it, up to
            # 300 s for a frame it has queued (its disk may be slow or stalled;
            # its own backlog is at most ~store_backlog_max frames).
            self.frame_gate = FrameRecordGate(rospy.get_param('~frame_record_wait_sec', 5.0),
                                              rospy.get_param('~frame_record_queued_wait_sec', 300.0),
                                              self.data_topic,
                                              rospy.get_param('~frame_record_max_waiting', 150))
            self.frame_record_sub = rospy.Subscriber(self.frame_record_topic, String, self._frame_record_cb,
                                                     queue_size=200)
            self.frame_queued_sub = rospy.Subscriber(self.frame_queued_topic, String, self._frame_record_cb,
                                                     callback_args=True, queue_size=200)
            self.frame_record_timer = WallTimer(0.1, self.frame_gate.expire, 'frame_record')

        # Subscribe to the rig's recording control topic (shared by all handlers of the rig)
        self.control_sub = rospy.Subscriber(self.recording_control_topic, Bool, self.recording_control_callback)
        if self.store_data and self.disk_writable_topic:
            self.disk_writable_sub = rospy.Subscriber(self.disk_writable_topic, Bool, self._disk_writable_cb)
        
        # Subscribe to data topic (generic subscriber)
        if self.csv_log_idle:
            self.data_sub = None
            self.resolved_topic = rospy.resolve_name(self.data_topic)
            return
        self.data_sub = rospy.Subscriber(self.data_topic, rospy.AnyMsg, self.data_callback)
        
        # Get resolved topic name (absolute path) from subscriber
        self.resolved_topic = self.data_sub.resolved_name
        rospy.loginfo(f"[BufferHandler::{self.data_topic}] Resolved to: {self.resolved_topic}")
        
        # Subscribe to main trigger if needed (for sync mode only)
        if self.main_topic and not self.store_all:
            try:
                from multispectral_acquire.msg import ImageWithMetadata
                self.main_sub = rospy.Subscriber(self.main_topic, ImageWithMetadata, self.main_callback)
            except ImportError:
                rospy.logerr(f"[BufferHandler::{self.data_topic}] Cannot import ImageWithMetadata")
        
        # Topic monitoring
        self.topic_check_timer = rospy.Timer(rospy.Duration(2.0), self.check_topic_status)

        if self.csv_out is not None:
            # Flush even when the IMU stops publishing; close cleanly on shutdown.
            self.csv_timer = WallTimer(1.0, self._csv_flush_timer_cb, 'csv_flush')
            rospy.on_shutdown(self._close_csv)
        rospy.on_shutdown(self._drain_stores)

        if self.main_topic and not self.store_all:
            # Expires waiting master frames even when the follower stops publishing.
            self.pending_timer = WallTimer(0.05, self._pending_timer_cb, 'pending')
            # Periodic pairing summary (matched/dropped and |delta| statistics).
            self.stats_timer = rospy.Timer(rospy.Duration(60.0), self._log_stats)
            rospy.loginfo(f"[BufferHandler::{self.data_topic}] Pairing window {self.max_time_diff*1e3:.0f} ms, "
                          f"max wait {self.max_wait_sec*1e3:.0f} ms, buffer {self.buffer_window_sec:.1f} s")
        
    def check_topic_status(self, event):
        """Check if data_topic is being published"""
        try:
            published_topics = [topic for topic, _ in rospy.get_published_topics()]
            is_published = self.resolved_topic in published_topics
            
            # State change detection
            if is_published and not self.topic_active:
                self._set_topic_active(True)
            elif not is_published and self.topic_active:
                self._set_topic_active(False)
            elif not is_published and not self.topic_active:
                # Still not published, log once on first check
                if event.last_expected is None:  # First run
                    rospy.logwarn(f"\033[91m[BufferHandler::{self.data_topic}] No input topic is being published. Node in STANDBY\033[0m")
        except Exception as e:
            rospy.logwarn_throttle(30.0, f"[BufferHandler::{self.data_topic}] Error checking topic status: {e}")
    
    def _set_topic_active(self, active):
        with self._topic_state_lock:
            if self.topic_active == active:
                return
            self.topic_active = active
        if active:
            rospy.loginfo(f"\033[92m[BufferHandler::{self.data_topic}] Input topic is being published. Node ACTIVE\033[0m")
        else:
            rospy.logwarn(f"\033[91m[BufferHandler::{self.data_topic}] Input topic is NOT being published. Node in STANDBY\033[0m")

    def _sync_info_cb(self, msg):
        """Provenance of one pairing made upstream (see ~sync_info_topic), keyed
        by the stored name (frame_name of a calibration intermediate)."""
        try:
            info = json.loads(msg.data)
            name = info.get('frame_name') or info['master_img_name']
        except Exception as e:
            rospy.logwarn_throttle(10.0, f"[BufferHandler::{self.data_topic}] Bad sync_info message: {e}")
            return
        with self._sync_info_lock:
            self._sync_info_cache[name] = info
            while len(self._sync_info_cache) > 64:
                self._sync_info_cache.popitem(last=False)
            waiting = self._sync_info_waiting.pop(name, None)
        if waiting is not None:
            self._store_with_sync_info(waiting[0], name, info)

    def _flush_sync_info_waiting(self, event=None):
        """Store the messages whose provenance did not arrive in time."""
        now = time.monotonic()
        expired = []
        with self._sync_info_lock:
            for name in list(self._sync_info_waiting):
                msg, deadline = self._sync_info_waiting[name]
                if now >= deadline:
                    expired.append((name, msg))
                    del self._sync_info_waiting[name]
        for name, msg in expired:
            self._warn_count('sync_info_missing', 10.0, lambda n, b=name:
                f"[BufferHandler::{self.data_topic}] No sync_info from {self.sync_info_topic} for {n} frame(s) "
                f"in the last 10 s (last '{b}'); stored without pairing provenance")
            self._store_with_sync_info(msg, name, None)

    def _store_with_sync_info(self, msg, base_name, info):
        """Store handler behind a crop node: record the upstream provenance and
        check that the message is the one that was paired (same header stamp).
        Stored iff its master frame was recorded (info 'record'; without info:
        the current recording state)."""
        if info is None:
            sync = {'role': 'store', 'master_img_name': base_name, 'status': 'sync_info_missing'}
            record = self.recording_enabled
        else:
            sync = dict(info)
            record = sync.pop('record', self.recording_enabled)
            stamp = msg.header.stamp.to_nsec() if hasattr(msg, 'header') else None
            paired = info.get('header_stamp_ns')
            if stamp is not None and paired is not None and stamp != paired:
                sync['stamp_mismatch_ns'] = stamp - paired
                self._warn_count('stamp_mismatch', 10.0, lambda n:
                    f"[BufferHandler::{self.data_topic}] {n} frame(s) in the last 10 s whose stamp differs from "
                    f"the paired one (last '{base_name}', {(stamp - paired)/1e6:+.1f} ms)")
        self._store_if_recorded(msg, base_name, sync, record)

    def recording_control_callback(self, msg):
        """Callback for centralized recording enable/disable"""
        if not self.store_data or self.csv_log_idle:
            return
        with self._gate_lock:
            if self.recording_enabled == msg.data:
                return
            self.recording_enabled = msg.data
            if msg.data:
                # Recording enabled: create the storage folder now if the disk
                # allows it, otherwise when the first frame can be written.
                self._ensure_storage_path()
                rospy.loginfo(f"[BufferHandler::{self.data_topic}] Recording ENABLED → storing to: {self.storage_path}")
                if self.csv_out is not None:
                    self.csv_out.start()
            else:
                rospy.loginfo(f"[BufferHandler::{self.data_topic}] Recording DISABLED")
                self._close_csv()
    
    def _attachment_cb(self, msg_raw, key):
        arrival_ns = host_now_ns()
        cls = self._get_message_class(msg_raw._connection_header['type'])
        if cls is None:
            return
        msg = cls().deserialize(msg_raw._buff)
        stamp = msg.header.stamp.to_nsec() if hasattr(msg, 'header') else arrival_ns
        self.attachments[key][1].add(stamp, arrival_ns, msg)

    def _attachment_yaml(self, stamp_ns):
        """Closest sample of each attachment to stamp_ns (store worker thread).
        Waits up to 0.3 s for a sample at/after the stamp: the time reference of
        a GNSS epoch can arrive just after its fix."""
        out = {}
        for key, (topic, samples) in self.attachments.items():
            t_end = time.monotonic() + 0.3
            while (samples.newest_stamp() or 0) < stamp_ns and time.monotonic() < t_end:
                time.sleep(0.02)
            sample = samples.closest(stamp_ns)
            if sample is None:
                out[key] = {'status': f'no sample on {topic}'}
            elif key == 'gnss_time' and getattr(sample[2], '_type', '') == 'sensor_msgs/TimeReference':
                out[key] = time_reference_yaml(sample, stamp_ns)
            else:
                d = self._msg_to_dict(sample[2])
                d.pop('header', None)
                out[key] = dict(d, stamp_ns=sample[0], sample_minus_fix_ns=sample[0] - stamp_ns)
        return out

    def _frame_record_cb(self, msg, queued=False):
        try:
            d = json.loads(msg.data)
            self.frame_gate.on_record(d['img_name'], None if queued else d['recorded'])
        except Exception as e:
            rospy.logwarn_throttle(10.0, f"[BufferHandler::{self.data_topic}] Bad frame_record message: {e}")

    def _publish_frame_record(self, base_name, stamp_ns, recorded, reason):
        """The master's decision on a frame; recorded None: queued (~frame_queued)."""
        try:
            if recorded is None:
                self.frame_queued_pub.publish(String(json.dumps({'img_name': base_name, 'stamp_ns': stamp_ns})))
            else:
                self.frame_record_pub.publish(String(json.dumps(
                    {'img_name': base_name, 'stamp_ns': stamp_ns, 'recorded': bool(recorded), 'reason': reason})))
        except Exception as e:
            rospy.logwarn_throttle(10.0, f"[BufferHandler::{self.data_topic}] Could not publish frame_record: {e}")

    def _disk_writable_cb(self, msg):
        writable = bool(msg.data)
        with self._gate_lock:
            if writable == self.disk_writable:
                return
            self.disk_writable = writable
            if writable:
                rospy.loginfo(f"[BufferHandler::{self.data_topic}] Dataset disk writable again "
                              f"({self._skipped_not_writable} frame(s) skipped while it was not)")
                if self.csv_out is not None and self.recording_enabled:
                    # The log was closed when the disk went away: carry on in the
                    # same file for the rest of the recording.
                    self.csv_out.start()
                    rospy.loginfo(f"[BufferHandler::{self.data_topic}] Resuming {self.csv_out.path}")
            else:
                rospy.logwarn(f"[BufferHandler::{self.data_topic}] Dataset disk NOT writable "
                              f"({self.disk_writable_topic}): not writing until it is (data is still republished)")
                self._close_csv()

    def _ensure_storage_path(self):
        """True if the storage folder exists, creating it if the disk is writable.

        Checked before every write instead of remembered: a folder created on
        the root filesystem before the data disk was mounted over it is no
        longer there afterwards. At most the session folder and this handler's
        folder are created, so below a dataset root that does not exist (data
        disk not mounted) nothing is."""
        if not self.disk_writable:
            return False
        if os.path.isdir(self.storage_path):
            return True
        root = os.path.dirname(os.path.dirname(os.path.abspath(self.storage_path)))
        if not os.path.isdir(root):
            rospy.logwarn_throttle(10.0, f"[BufferHandler::{self.data_topic}] Not creating {self.storage_path}: "
                                         f"the dataset folder {root} does not exist (data disk not mounted?)")
            return False
        try:
            os.makedirs(self.storage_path, exist_ok=True)
            rospy.loginfo(f"[BufferHandler::{self.data_topic}] Created storage folder: {self.storage_path}")
            return True
        except OSError as e:
            rospy.logerr_throttle(10.0, f"[BufferHandler::{self.data_topic}] Failed to create storage folder "
                                        f"{self.storage_path}: {e}")
            return False

    def _skip_not_writable(self, base_name):
        self._skipped_not_writable += 1
        rospy.logwarn_throttle(10.0, f"[BufferHandler::{self.data_topic}] Dataset disk not writable: "
                                     f"{self._skipped_not_writable} frame(s) not written so far (last '{base_name}')")

    def _drain_stores(self):
        """On shutdown: finish the queued frame writes (bounded)."""
        n = self.store_worker.pending()
        if n and not self.store_worker.drain(10.0):
            rospy.logerr(f"[BufferHandler::{self.data_topic}] {self.store_worker.pending()} frame write(s) not "
                         f"finished at shutdown")
        elif n:
            rospy.loginfo(f"[BufferHandler::{self.data_topic}] Finished {n} queued frame write(s) at shutdown")

    def _log_csv_row(self, msg, stamp_ns, arrival_ns, source):
        if self.csv_out is None or not self.recording_enabled or not self.disk_writable or \
                not self._ensure_storage_path():
            return
        row = {'header_stamp_ns': stamp_ns if stamp_ns is not None else '', 'arrival_ns': arrival_ns,
               'time_source': source}
        fields = flatten_dict(self._msg_to_dict(msg))
        fields.pop('header.stamp', None)
        row.update(fields)
        try:
            if not self.csv_out.write_dict(row):
                self._warn_csv_refused()
        except Exception as e:
            rospy.logerr_throttle(10.0, f"[BufferHandler::{self.data_topic}] Could not write to "
                                        f"{self.csv_out.path}: {e}")

    def _warn_csv_refused(self):
        """A row refused while recording with a writable disk: the log is not
        active although it should be (must not happen; never silently)."""
        self._warn_count('csv_refused', 10.0, lambda n:
            f"[BufferHandler::{self.data_topic}] {n} row(s) in the last 10 s not written to {self.csv_out.path}: "
            f"the log is closed although recording is on and the disk writable")

    def _close_csv(self):
        if self.csv_out is not None:
            try:
                if self.csv_out.close():
                    rospy.loginfo(f"[BufferHandler::{self.data_topic}] Closed {self.csv_out.path} "
                                  f"({self.csv_out.rows} rows written by this process)")
            except Exception as e:
                rospy.logerr(f"[BufferHandler::{self.data_topic}] Could not close {self.csv_out.path}: {e}")

    def _csv_flush_timer_cb(self, event=None):
        if self.csv_out is not None:
            try:
                self.csv_out.flush()
            except Exception as e:
                rospy.logwarn_throttle(10.0, f"[BufferHandler::{self.data_topic}] Could not flush "
                                             f"{self.csv_out.path}: {e}")

    def _initialize_sync_publisher(self, msg_raw):
        """Initialize the sync publisher with the correct message type on first message"""
        if self.sync_pub is None:
            try:
                msg_type_str = msg_raw._connection_header['type']
                self.sync_msg_class = self._get_message_class(msg_type_str)
                self.sync_pub = rospy.Publisher(self.sync_topic, self.sync_msg_class, queue_size=10, latch=False)
                rospy.loginfo(f"[BufferHandler::{self.data_topic}] Initialized sync publisher with type: {msg_type_str}")
            except Exception as e:
                rospy.logerr(f"[BufferHandler::{self.data_topic}] Failed to initialize sync publisher: {e}")
                # Fallback to AnyMsg if type detection fails
                self.sync_pub = rospy.Publisher(self.sync_topic, rospy.AnyMsg, queue_size=10)
    
    def _sample_time(self, msg_raw, arrival_ns):
        """Pairing time of one input message. Returns (ts_ns, stamp_ns, source):
        header.stamp while the stream's stamps are plausible, otherwise the
        arrival time minus ~arrival_latency_sec (see TimeSourceTracker)."""
        if self._has_header is None:
            self._has_header = self._type_has_leading_header(msg_raw._connection_header['type'])
            if not self._has_header:
                rospy.logwarn(f"[BufferHandler::{self.data_topic}] {msg_raw._connection_header['type']} has no "
                              f"header.stamp: pairing by arrival time")
        stamp_ns = raw_header_stamp_ns(msg_raw._buff) if self._has_header else None
        source, changed = self.time_source.update(stamp_ns, arrival_ns)
        if changed:
            self._on_time_source_change('input', self.time_source, stamp_ns, arrival_ns)
        if source == TIME_SOURCE_HEADER:
            return stamp_ns, stamp_ns, source
        return arrival_ns - int(self.arrival_latency_sec * 1e9), stamp_ns, source

    def data_callback(self, msg_raw):
        """Generic callback for any message type"""
        arrival_ns = host_now_ns()
        if arrival_ns == 0:
            return    # use_sim_time and no /clock yet: no reception time to judge stamps by
        # A message proves the topic is published: leave STANDBY right away instead
        # of dropping everything until the next 2 s graph check (that lost the
        # first frames of every session and after every driver respawn).
        if not self.topic_active:
            self._set_topic_active(True)
        
        # Initialize sync publisher on first message (a CSV logger republishes nothing)
        if self.handler_type != 'csv_log':
            self._initialize_sync_publisher(msg_raw)
        
        # Pairing time of this message (header stamp or arrival, see _sample_time)
        timestamp, stamp_ns, source = self._sample_time(msg_raw, arrival_ns)
        
        # If store_all mode, handle directly (main stream needs to be stored but not synchronized)
        if self.store_all:
            # Deserialize
            msg_class = self._get_message_class(msg_raw._connection_header['type'])
            msg = msg_class().deserialize(msg_raw._buff)
            if self.handler_type == 'csv_log':
                self._log_csv_row(msg, stamp_ns, arrival_ns, source)
                return
            # The master image is the frame every other sensor's files are named
            # after: img_pair_name = img_name (it was never filled, always "UNSET").
            if hasattr(msg, 'metadata') and getattr(msg.metadata, 'img_pair_name', None) in ('', 'UNSET'):
                msg.metadata.img_pair_name = msg.metadata.img_name
            
            # Always republish synchronized message (regardless of recording state)
            if self.sync_pub is not None:
                try:
                    self.sync_pub.publish(msg)
                except Exception as e:
                    rospy.logwarn_throttle(10.0, f"[BufferHandler::{self.data_topic}] Failed to republish: {e}")
            
            if not self.store_data:
                return
            base_name = self._base_name_of(msg, timestamp)
            if self.publish_frame_record:
                # The master decides which frames belong to the recording: the
                # frame is in iff it is written (recording on, disk writable,
                # files written). The followers get ~frame_queued when its files
                # are queued, then the decision once they are written.
                if self.recording_enabled:
                    self.store_message(msg, base_name,
                                       self._own_provenance(msg, base_name, timestamp, stamp_ns, source, arrival_ns),
                                       on_done=lambda ok, why, n=base_name, st=stamp_ns:
                                           self._publish_frame_record(n, st, ok, why),
                                       on_queued=lambda n=base_name, st=stamp_ns:
                                           self._publish_frame_record(n, st, None, 'queued'))
                else:
                    self._publish_frame_record(base_name, stamp_ns, False, 'recording_off')
            elif self.sync_info_topic:
                # Behind a crop node: wait for the upstream pairing provenance; the
                # frame record (or the master's recording state) decides the write.
                with self._sync_info_lock:
                    info = self._sync_info_cache.get(base_name)
                    if info is None:
                        self._sync_info_waiting[base_name] = (msg, time.monotonic() + self.sync_info_wait_sec)
                        while len(self._sync_info_waiting) > 32:
                            old_name, (old_msg, _) = self._sync_info_waiting.popitem(last=False)
                            rospy.logwarn(f"[BufferHandler::{self.data_topic}] Too many frames waiting for "
                                          f"sync_info, storing '{old_name}' without it")
                            self._store_with_sync_info(old_msg, old_name, None)
                        return
                self._store_with_sync_info(msg, base_name, info)
            elif self.recording_enabled:
                self.store_message(msg, base_name, self._own_provenance(msg, base_name, timestamp, stamp_ns,
                                                                       source, arrival_ns))
        else:
            # Buffer mode: always buffer for potential sync
            entry = {'ts': timestamp, 'stamp': stamp_ns, 'arrival': arrival_ns, 'source': source, 'data': msg_raw}
            if self.csv_out is not None and self.recording_enabled and self.disk_writable and \
                    self._ensure_storage_path():
                try:
                    entry['data'] = self._deserialize_raw_message(msg_raw)
                    if not self.csv_out.write(entry['data'], stamp_ns, arrival_ns, source):
                        self._warn_csv_refused()
                except Exception as e:
                    rospy.logerr_throttle(10.0, f"[BufferHandler::{self.data_topic}] Could not write IMU sample "
                                                f"to {self.csv_out.path}: {e}")
            if self.lidar_scan_offset and msg_raw._connection_header['type'] == 'sensor_msgs/PointCloud2':
                self._apply_scan_offset(entry)
            if self.sample_exposure_centre or self.sample_time_offset_ns:
                self._apply_sample_offset(entry, msg_raw)
            self.buffer.add(entry)
            self._resolve_pending()

    def _apply_sample_offset(self, entry, msg_raw):
        """Pair a camera follower at its own mid-exposure and/or a constant offset
        (see ~sample_exposure_centre, ~sample_time_offset_sec)."""
        offset = self.sample_time_offset_ns
        how = []
        if offset:
            how.append('constant')
        if self.sample_exposure_centre:
            exposure = raw_image_metadata_exposure_ns(msg_raw._buff) \
                if msg_raw._connection_header['type'] == 'multispectral_acquire/ImageWithMetadata' else None
            if exposure is None:
                rospy.logwarn_once(f"[BufferHandler::{self.data_topic}] ~sample_exposure_centre needs "
                                   f"ImageWithMetadata with exposure_time; pairing by the stamp")
            else:
                offset += int(exposure) // 2
                how.append('own_exposure')
        entry['ts'] += offset
        entry['sample'] = {'sample_offset_ns': offset, 'sample_offset_source': '+'.join(how) or 'none'}

    def _apply_scan_offset(self, entry):
        """Shift a cloud's pairing time to the centre of its sweep over the fov
        box and keep the deserialized cloud (needed anyway to measure it)."""
        cloud = self._deserialize_raw_message(entry['data'])
        measured = scan_fov_time_offset(cloud, fov_crop_box(cloud.width, cloud.height, self.fov))
        if measured is not None and self.scan_offset.last is None:
            rospy.loginfo(f"[BufferHandler::{self.data_topic}] Scan-centre offset: {measured[0]/1e6:.2f} ms "
                          f"(t {measured[1]/1e6:.2f}..{measured[2]/1e6:.2f} ms, {measured[3]} points)")
        self.scan_offset.measured(measured)
        offset, how = self.scan_offset.choose(measured[0] if measured else None)
        if how == ScanOffset.FALLBACK:
            rospy.logwarn_once(f"[BufferHandler::{self.data_topic}] Cloud without usable per-point 't': "
                               f"pairing with the fallback scan offset {offset/1e6:.1f} ms")
        entry['ts'] += offset
        entry['data'] = cloud
        entry['scan'] = {
            'scan_stamp_ns': entry['stamp'],
            'scan_offset_ns': offset,
            'scan_offset_source': how,
            'fov_t_min_ns': measured[1] if measured else None,
            'fov_t_max_ns': measured[2] if measured else None,
            'fov_points': measured[3] if measured else None,
        }
    
    @staticmethod
    def _base_name_of(msg, timestamp):
        """File base name of a stored message: the img_name carried in frame_id
        through the sync -> crop -> store pipeline, the img_name of an
        ImageWithMetadata, or the stamp."""
        if hasattr(msg, 'header') and msg.header.frame_id:
            frame_id = msg.header.frame_id
            # Validate it looks like a proper name (not a TF frame like "ouster")
            if not frame_id.startswith(('base_', 'ouster', 'map', 'world')):
                return frame_id
        if hasattr(msg, 'metadata') and hasattr(msg.metadata, 'img_name'):
            return msg.metadata.img_name
        if hasattr(msg, 'header') and msg.header.stamp.to_nsec() > 0:
            return f"{msg.header.stamp.to_nsec()}"
        return f"{timestamp}"

    def _own_provenance(self, msg, base_name, ts_ns, stamp_ns, source, arrival_ns):
        """Provenance of a message stored by a store_all handler itself: the master
        camera (ImageWithMetadata, target = its own mid-exposure) or an unpaired
        stream."""
        if hasattr(msg, 'metadata') and hasattr(msg.metadata, 'exposure_time'):
            exposure = int(msg.metadata.exposure_time)
            target = ts_ns + exposure // 2
            if source == TIME_SOURCE_ARRIVAL:
                target = arrival_ns - int(self.master_arrival_latency_sec * 1e9) + exposure // 2
            return {
                'role': 'master',
                'master_img_name': base_name,
                'target_ns': target,
                'matched_stamp_ns': target,
                'delta_ns': 0,
                'header_stamp_ns': stamp_ns,
                'arrival_ns': arrival_ns,
                'time_source': source,
                'time_domain': self.time_domain or 'unknown',
                'master_exposure_ns': exposure,
                'master_time_source': source,
                'master_time_domain': self.time_domain or 'unknown',
            }
        return {'role': 'unpaired', 'header_stamp_ns': stamp_ns, 'arrival_ns': arrival_ns, 'time_source': source}

    def main_callback(self, msg):
        """Callback for main trigger"""
        arrival_ns = host_now_ns()
        if arrival_ns == 0:
            return    # use_sim_time and no /clock yet: no reception time to judge stamps by
        # Skip if topic not active (in standby)
        if not self.topic_active:
            return
        
        request = self._master_request(msg, arrival_ns)
        with self.pending_sync_lock:
            if len(self.pending_sync) >= self.pending_sync_max_size:
                dropped = self.pending_sync.popleft()
                self._count_drop()
                self._warn_count('pending_full', 10.0, lambda n:
                    f"[BufferHandler::{self.data_topic}] Pending queue full: dropped {n} master frame(s) "
                    f"in the last 10 s, last '{dropped['base_name']}'")
            self.pending_sync.append(request)
        self._resolve_pending()

    def _pending_timer_cb(self, event=None):
        if self.pending_sync:
            self._resolve_pending()

    def _resolve_pending(self):
        """Decide every waiting master frame that can be decided now (see
        decide_match). Matched messages are published/stored outside the lock,
        in master order."""
        matched = []
        with self.pending_sync_lock:
            if not self.pending_sync:
                return
            now_mono = time.monotonic()
            entries = self.buffer.snapshot()
            still_pending = deque()
            for request in self.pending_sync:
                decision, entry, reason = decide_match(
                    entries, request['target'], self._max_diff_ns_for,
                    now_mono >= request['deadline_mono'])
                if decision == 'wait':
                    still_pending.append(request)
                elif decision == 'match':
                    # calibration: the samples since the previous paired one, taken
                    # in decision order (under the lock)
                    inter = self.intermediates.on_paired(
                        entries, entry['ts'], {'record': request['record'],
                                               'master': self._master_provenance(request)}) \
                        if self.intermediates is not None else None
                    matched.append((entry, request, reason, now_mono - request['created_mono'], inter))
                else:
                    self._count_drop()
                    self._warn_count('drop', 10.0, lambda n, r=request, why=reason:
                        f"[BufferHandler::{self.data_topic}] No sync for {n} master frame(s) in the last 10 s, "
                        f"last '{r['base_name']}': {why}")
            self.pending_sync = still_pending
        for entry, request, resolved_by, waited_sec, inter in matched:
            self._count_match(entry['ts'] - request['target'])
            if resolved_by == 'timeout':
                self._warn_count('timeout', 30.0, lambda n, r=request:
                    f"[BufferHandler::{self.data_topic}] {n} master frame(s) in the last 30 s paired after the "
                    f"{self.max_wait_sec*1e3:.0f} ms wait without a sample after the target, last '{r['base_name']}'")
            sync = self._follower_provenance(entry, request, resolved_by, waited_sec)
            # Serialized: a buffered (deserialized) message may be shared by two
            # pairings and its frame_id is changed while republishing.
            with self._publish_lock:
                if inter is not None:
                    self._store_intermediates(*inter)
                self._process_matched_message(entry['data'], request['base_name'], sync, request['record'])

    def _store_intermediates(self, frame, items):
        """Calibration mode: store the samples between two paired ones
        (IntermediateFrames.on_paired). Not republished."""
        for n, e in items:
            master = frame['master']
            name = f"{master['master_img_name']}_{n}"
            try:
                msg = self._deserialize_raw_message(e['data'])
            except Exception as ex:
                rospy.logerr_throttle(10.0, f"[BufferHandler::{self.data_topic}] Failed to deserialize "
                                            f"intermediate sample: {ex}")
                continue
            sync = {
                'role': 'intermediate',
                'frame_name': name,
                'intermediate_index': n,
                'matched_stamp_ns': e['ts'],                 # pairing time of this sample
                'delta_ns': e['ts'] - master['target_ns'],   # after the target of its frame
                'header_stamp_ns': e.get('stamp'),
                'arrival_ns': e['arrival'],
                'time_source': e.get('source', TIME_SOURCE_HEADER),
            }
            sync.update(master)
            sync.update(e.get('scan', {}))
            sync.update(e.get('sample', {}))
            if self.time_domain_topic:
                sync['time_domain'] = self.time_domain or 'unknown'
            if hasattr(msg, 'header'):
                sync['sensor_frame_id'] = msg.header.frame_id
            if hasattr(msg, 'metadata') and hasattr(msg.metadata, 'img_pair_name'):
                msg = copy.copy(msg)
                msg.metadata = copy.copy(msg.metadata)
                msg.metadata.img_pair_name = name
            self._store_if_recorded(msg, name, sync, frame['record'])

    def _follower_provenance(self, entry, request, resolved_by, waited_sec):
        """Sync provenance stored with a paired follower sample (yaml 'sync' key)."""
        sync = {
            'role': 'follower',
            'matched_stamp_ns': entry['ts'],             # pairing time of this sample
            'delta_ns': entry['ts'] - request['target'],
            'header_stamp_ns': entry.get('stamp'),       # raw header.stamp (None: no header)
            'arrival_ns': entry['arrival'],
            'time_source': entry.get('source', TIME_SOURCE_HEADER),
            'max_time_diff_ns': self._max_diff_ns_for(entry),
            'resolved_by': resolved_by,                  # bracketed | timeout
            'wait_ms': round(waited_sec * 1e3, 1),
        }
        sync.update(self._master_provenance(request))
        sync.update(entry.get('scan', {}))
        sync.update(entry.get('sample', {}))
        if self.time_domain_topic:
            sync['time_domain'] = self.time_domain or 'unknown'
        return sync

    def _deserialize_raw_message(self, msg_raw):
        """Deserialize rospy.AnyMsg payload into the concrete ROS message"""
        if not isinstance(msg_raw, rospy.AnyMsg):
            return msg_raw          # already deserialized (e.g. clouds with a scan offset)
        msg_class = self._get_message_class(msg_raw._connection_header['type'])
        if msg_class is None:
            raise RuntimeError(f"Could not resolve message class for type '{msg_raw._connection_header['type']}'")
        return msg_class().deserialize(msg_raw._buff)

    def _process_matched_message(self, msg_raw, base_name, sync=None, record=False):
        """Republish/store a message that matched a main sync timestamp.
        record: the master frame arrived while recording (see _master_request)."""
        try:
            msg = self._deserialize_raw_message(msg_raw)
        except Exception as e:
            rospy.logerr(f"[BufferHandler::{self.data_topic}] Failed to deserialize paired message: {e}")
            return
        sensor_frame_id = msg.header.frame_id if hasattr(msg, 'header') else None
        sensor_seq = msg.header.seq if hasattr(msg, 'header') else None
        if sync is not None and sensor_frame_id is not None:
            sync['sensor_frame_id'] = sensor_frame_id
        # Paired camera image: name of the dataset frame (master img_name) it
        # belongs to; its own img_name keeps the camera's counter.
        if hasattr(msg, 'metadata') and hasattr(msg.metadata, 'img_pair_name'):
            msg.metadata.img_pair_name = base_name

        # Provenance first, so a store handler behind a crop node has it when the
        # processed message arrives.
        if sync is not None:
            self._publish_sync_info(sync, record)

        # Always republish synchronized message (regardless of recording state)
        if self.sync_pub is not None:
            try:
                # Embed img_name in frame_id so downstream nodes can use it
                # This allows the name to travel through the pipeline (sync→crop→store)
                if sensor_frame_id is not None:
                    msg.header.frame_id = base_name
                self.sync_pub.publish(msg)   # serialized here, so frame_id can be restored
            except Exception as e:
                rospy.logdebug(f"[BufferHandler::{self.data_topic}] Could not republish sync message: {e}")
            finally:
                # The stored file keeps the sensor's own frame_id and seq (rospy's
                # publish() overwrites header.seq with its own counter).
                if sensor_frame_id is not None:
                    msg.header.frame_id = sensor_frame_id
                    msg.header.seq = sensor_seq

        # Store iff the master wrote this frame (frame record), else by the
        # recording state when the master frame arrived
        self._store_if_recorded(msg, base_name, sync, record)
    
    def _store_if_recorded(self, msg, base_name, sync, record):
        if not self.store_data:
            return
        if self.frame_gate is not None:
            # an intermediate <frame>_<n> follows the decision on its frame
            self.frame_gate.submit(frame_of(base_name), self.store_message, self._detached(msg), base_name, sync)
        elif record:
            self.store_message(msg, base_name, sync)

    @staticmethod
    def _detached(msg):
        """Copy of the message with its own header: a buffered message can be
        republished (frame_id/seq changed while publishing) while it waits for
        its frame record or is being written."""
        if hasattr(msg, 'header'):
            msg = copy.copy(msg)
            msg.header = copy.copy(msg.header)
        return msg

    def store_message(self, msg, base_name, sync=None, on_done=None, on_queued=None):
        """Queue one frame's files for the store worker. on_queued() is called
        before they are queued, on_done(ok, reason) once they are written or
        not (the master's frame record)."""
        msg = self._detached(msg)

        def job():
            ok, why = self._store_now(msg, base_name, sync)
            if on_done is not None:
                on_done(ok, why)
        if on_queued is not None:
            on_queued()
        if not self.store_worker.submit(job) and on_done is not None:
            on_done(False, 'store_backlog')

    def _store_now(self, msg, base_name, sync=None):
        """Write one frame's files (store worker thread). sync: provenance dict
        stored under the 'sync' key of the yaml. Nothing is written while the
        dataset disk is not writable."""
        if not self.disk_writable or not self._ensure_storage_path():
            self._skip_not_writable(base_name)
            return False, 'disk_not_writable'
        if self.handler_type == 'image':
            ok = self._store_image_with_metadata(msg, base_name, sync)
        elif self.handler_type == 'simple_image':
            ok = self._store_simple_image(msg, base_name, sync)
        elif self.handler_type == 'pointcloud':
            ok = self._store_pointcloud(msg, base_name, sync)
        else:
            # Generic: convert to YAML
            ok = self._store_generic_yaml(msg, base_name, sync)
        return (True, 'written') if ok else (False, 'write_failed')
    
    def _store_image_with_metadata(self, msg, base_name, sync=None):
        """Store ImageWithMetadata as PNG + YAML"""
        try:
            # Convert image
            cv_image = self.bridge.imgmsg_to_cv2(msg.image, desired_encoding='passthrough')
            img_file = self._write_pixels(base_name, cv_image)

            # Convert metadata to YAML
            metadata = self._msg_to_dict(msg.metadata)
            if self.store_raw:
                # what np.load() cannot tell: the channel order of the array
                metadata['image'] = {'storage': 'npy', 'encoding': msg.image.encoding,
                                     'width': msg.image.width, 'height': msg.image.height}
            if sync is not None:
                metadata['sync'] = sync
            self._write_yaml_last(base_name, metadata)
            
            rospy.logdebug(f"[BufferHandler::{self.data_topic}] Stored image: {img_file}")
            return True
        except Exception as e:
            rospy.logerr(f"[BufferHandler::{self.data_topic}] Failed to store image: {e}")
            return False
    
    def _store_simple_image(self, msg, base_name, sync=None):
        """Store sensor_msgs/Image as PNG + minimal YAML"""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            img_file = self._write_pixels(base_name, cv_image)

            # Minimal metadata
            metadata = {
                'timestamp': msg.header.stamp.to_nsec(),
                'width': msg.width,
                'height': msg.height,
                'encoding': msg.encoding,
                'frame_id': msg.header.frame_id
            }
            if self.store_raw:
                metadata['storage'] = 'npy'
            if sync is not None:
                metadata['sync'] = sync
            self._write_yaml_last(base_name, metadata)
            
            rospy.logdebug(f"[BufferHandler::{self.data_topic}] Stored simple image: {img_file}")
            return True
        except Exception as e:
            rospy.logerr(f"[BufferHandler::{self.data_topic}] Failed to store simple image: {e}")
            return False
    
    def _store_pointcloud(self, msg, base_name, sync=None):
        """Store PointCloud2 losslessly: <base>.bin is the message's data buffer
        verbatim (height x row_step bytes of packed points, every field incl. the
        per-point t, ring, reflectivity, ... and the padding), <base>.yaml the
        layout needed to read it back (see pointcloud_dtype())."""
        try:
            bin_file = os.path.join(self.storage_path, f"{base_name}.bin")
            data = bytes(msg.data)
            atomic_write_bytes(bin_file, data, self.fsync_files)

            metadata = {
                'storage': 'raw_pointcloud2_data',   # .bin = PointCloud2.data, layout below
                'timestamp': msg.header.stamp.to_nsec(),
                'frame_id': msg.header.frame_id,
                'width': msg.width,
                'height': msg.height,
                'num_points': int(msg.width) * int(msg.height),
                'point_step': msg.point_step,
                'row_step': msg.row_step,
                'data_bytes': len(data),
                'is_dense': msg.is_dense,
                'is_bigendian': msg.is_bigendian,
                'fields': [{'name': f.name, 'offset': f.offset, 'datatype': f.datatype, 'count': f.count}
                           for f in msg.fields]
            }
            if sync is not None:
                metadata['sync'] = sync
            self._write_yaml_last(base_name, metadata)

            rospy.logdebug(f"[BufferHandler::{self.data_topic}] Stored pointcloud: {bin_file}")
            return True
        except Exception as e:
            rospy.logerr(f"[BufferHandler::{self.data_topic}] Failed to store pointcloud: {e}")
            return False

    def _store_generic_yaml(self, msg, base_name, sync=None):
        """Store any message as YAML (universal format)"""
        try:
            data = self._msg_to_dict(msg)
            if getattr(msg, '_type', '') == 'sensor_msgs/NavSatFix':
                data = navsatfix_yaml(data)
            if self.attachments and hasattr(msg, 'header'):
                data.update(self._attachment_yaml(msg.header.stamp.to_nsec()))
            if sync is not None:
                data['sync'] = sync
            self._write_yaml_last(base_name, data)
            
            rospy.logdebug(f"[BufferHandler::{self.data_topic}] Stored generic YAML: {base_name}.yaml")
            return True
        except Exception as e:
            rospy.logerr(f"[BufferHandler::{self.data_topic}] Failed to store generic YAML: {e}")
            return False
    
    def _write_pixels(self, base_name, cv_image):
        """<base>.png, or with ~store_raw <base>.npy (np.save: shape and dtype in
        its header, np.load() reads it back); returns the path."""
        if self.store_raw:
            path = os.path.join(self.storage_path, f"{base_name}.npy")
            atomic_write(path, lambda f: np.save(f, cv_image, allow_pickle=False), self.fsync_files)
            return path
        path = os.path.join(self.storage_path, f"{base_name}.png")
        self._write_png(path, cv_image)
        return path

    def _write_png(self, path, cv_image):
        ok, buf = cv2.imencode('.png', cv_image)
        if not ok:
            raise RuntimeError(f"PNG encoding failed for {path}")
        atomic_write_bytes(path, buf.tobytes(), self.fsync_files)

    def _write_yaml_last(self, base_name, obj):
        """The yaml is written after the frame's data file: its presence means the
        frame's files are complete. One folder fsync makes both renames durable."""
        atomic_write_yaml(os.path.join(self.storage_path, f"{base_name}.yaml"), obj, self.fsync_files)
        if self.fsync_files:
            fsync_dir(self.storage_path)

    def _msg_to_dict(self, msg):
        """Convert ROS message to Python dict recursively"""
        if msg is None:
            return None
        
        # Handle basic types
        if isinstance(msg, (int, float, str, bool)):
            return msg
        
        # Handle lists/arrays
        if isinstance(msg, (list, tuple)):
            return [self._msg_to_dict(item) for item in msg]
        
        # Handle ROS messages
        result = {}
        for slot in msg.__slots__:
            value = getattr(msg, slot)
            
            # Handle time/duration specially
            if hasattr(value, 'to_nsec'):
                result[slot] = value.to_nsec()
            else:
                result[slot] = self._msg_to_dict(value)
        
        return result
    
    def run(self):
        rospy.spin()


class ScanRecord:
    """All products of one LiDAR scan received so far (keyed by its stamp)."""
    __slots__ = ('stamp', 'first_arrival_ns', 'first_arrival_mono', 'source', 'msgs', 'stamps',
                 'offset_ns', 'fov_t_min_ns', 'fov_t_max_ns', 'fov_points')

    def __init__(self, stamp, arrival_ns, arrival_mono, source):
        self.stamp = stamp
        self.first_arrival_ns = arrival_ns
        self.first_arrival_mono = arrival_mono
        self.source = source           # time source when the first product arrived
        self.msgs = {}                 # product name -> raw AnyMsg or deserialized cloud
        self.stamps = {}               # product name -> its header.stamp
        self.offset_ns = None          # measured scan-centre offset of the crop box
        self.fov_t_min_ns = None
        self.fov_t_max_ns = None
        self.fov_points = None


class OusterScanHandler(SyncHandlerBase):
    """Pairs ALL products of one Ouster scan (cloud + range/reflec/signal/nearir
    images) with each master frame, as one unit.

    - Products are grouped into scans by header.stamp: the driver gives every
      product of a scan the same stamp (scan start). Stamps within
      ~scan_group_tolerance_sec are grouped; different stamps of one scan are
      logged once, and a store handler records stamp_mismatch_ns.
    - Scan pairing time = scan stamp + scan-centre offset: the cloud's per-point
      't' over the returns inside the camera crop box (the same box the crop
      nodes cut, from the same fov_* parameters), (t_min + t_max) / 2, i.e. when
      the sweep crossed the camera FOV. Images carry no per-point time and use
      the offset of their scan's cloud (or the last measured one).
    - One scan is chosen per master frame (decide_match on the scan pairing
      times) and every product of THAT scan is republished on its sync_topic
      with frame_id = master img_name, so the stored products of a dataset
      frame always come from the same scan. Products still missing are waited
      for up to ~scan_complete_wait_sec after the scan's first product, then
      the frame is published without them (WARN, products_missing in the
      provenance) instead of taking them from another scan.
    """

    def __init__(self):
        self.handler_type = 'ouster_scan'
        self.main_topic = rospy.get_param('~main_topic')
        self.data_topic = rospy.get_param('~label', 'ouster_scan')   # log label
        self._init_sync_common(default_max_time_diff=0.06)
        products = rospy.get_param('~products')
        self.products = [dict(p) for p in products]
        self.scan_complete_wait_sec = rospy.get_param('~scan_complete_wait_sec', 0.25)
        self.scan_group_tolerance_ns = int(rospy.get_param('~scan_group_tolerance_sec', 0.005) * 1e9)
        # Offset of each scan: measured, else the last measured, else this fallback.
        self.scan_offset = ScanOffset(rospy.get_param('~scan_offset_fallback_sec', 0.05) * 1e9)
        self.buffer_window_sec = rospy.get_param('~buffer_window_sec', 2.0)
        self.product_timeout_sec = rospy.get_param('~product_timeout_sec', 1.0)
        self.fov = read_fov_params()
        # Calibration mode: the scans between two paired ones are published too,
        # as <frame>_<n> (IntermediateFrames), at most ~store_max_hz (0 = all);
        # the store handlers store whatever arrives, so the cap is applied here.
        self.intermediates = None
        if rospy.get_param('~calibration_mode', False):
            self.intermediates = IntermediateFrames(rospy.get_param('~store_max_hz', 0.0))
            cap = self.intermediates.max_hz
            rospy.loginfo(f"[BufferHandler::{self.data_topic}] Calibration mode: scans between paired ones "
                          f"published as <frame>_<n>, {'at most %g Hz' % cap if cap else 'no rate cap'}")
        # The rig's recording switch: tells the store handlers behind the crop
        # nodes whether a frame's master was recorded (see _master_request).
        self.recording_enabled = False
        self.recording_control_topic = rospy.get_param('~recording_control_topic',
                                                       '/Multispectral/recording_enabled')
        self.control_sub = rospy.Subscriber(self.recording_control_topic, Bool,
                                            lambda m: setattr(self, 'recording_enabled', bool(m.data)))

        self.lock = threading.Lock()
        self._publish_lock = threading.Lock()
        self.scans = OrderedDict()        # stamp -> ScanRecord, in arrival order
        self.pending = deque()
        self.pending_max = 10
        self.last_arrival_mono = {}
        self.scan_period_ns = None
        self._intervals = deque(maxlen=21)
        self._seam_warned = False
        self._spread_warned = False
        self._no_t_warned = False
        self.pubs = {}
        self.classes = {}
        self.subs = []

        self._subscribe_master_time_domain()
        for p in self.products:
            p.setdefault('sync_topic', p['topic'].rstrip('/') + '_sync')
            # Large clouds: a receive buffer bigger than a few messages avoids
            # rospy's slow small-buffer reads.
            self.subs.append(rospy.Subscriber(p['topic'], rospy.AnyMsg, self._product_cb,
                                              callback_args=p['name'], queue_size=10, buff_size=2 ** 24))
            rospy.loginfo(f"[BufferHandler::{self.data_topic}] {p['name']}: {p['topic']} -> {p['sync_topic']}")
        from multispectral_acquire.msg import ImageWithMetadata
        self.main_sub = rospy.Subscriber(self.main_topic, ImageWithMetadata, self.main_callback)
        self.pending_timer = WallTimer(0.05, self._timer_cb, 'pending')
        self.stats_timer = rospy.Timer(rospy.Duration(60.0), self._log_stats)
        rospy.loginfo(f"[BufferHandler::{self.data_topic}] Scan pairing: window {self.max_time_diff*1e3:.0f} ms "
                      f"(arrival {self.max_time_diff_arrival*1e3:.0f} ms), max wait {self.max_wait_sec*1e3:.0f} ms, "
                      f"crop box from {self.fov}")

    # ------------------------------------------------------------- input
    def _product_cb(self, msg_raw, name):
        arrival_ns = host_now_ns()
        if arrival_ns == 0:
            return    # use_sim_time and no /clock yet: no reception time to judge stamps by
        arrival_mono = time.monotonic()
        msg_type = msg_raw._connection_header['type']
        if name not in self.pubs:
            self.classes[name] = self._get_message_class(msg_type)
            topic = next(p['sync_topic'] for p in self.products if p['name'] == name)
            # calibration mode: the intermediates of a frame go out in one burst
            self.pubs[name] = rospy.Publisher(topic, self.classes[name],
                                              queue_size=10 if self.intermediates is None else 40)
        stamp = raw_header_stamp_ns(msg_raw._buff)
        data = msg_raw
        measured = None
        if msg_type == 'sensor_msgs/PointCloud2':
            data = self.classes[name]().deserialize(msg_raw._buff)
            measured = self._measure_scan_offset(data)
        changed = False
        with self.lock:
            self.last_arrival_mono[name] = arrival_mono
            rec = self._find_record(stamp, name)
            if rec is None:
                # One time-source sample per scan (its first product): the
                # hysteresis counts scans, so one late scan (5 late messages)
                # does not flip the stream to arrival time.
                source, changed = self.time_source.update(stamp, arrival_ns)
                rec = self._new_record(stamp, arrival_ns, arrival_mono, source)
            rec.msgs[name] = data
            rec.stamps[name] = stamp
            if measured is not None:
                rec.offset_ns, rec.fov_t_min_ns, rec.fov_t_max_ns, rec.fov_points = measured
            self.scan_offset.measured(measured)
            self._prune(arrival_mono)
        if changed:
            self._on_time_source_change('input', self.time_source, stamp, arrival_ns)
        self._resolve()

    def _find_record(self, stamp, name):
        """The scan this product belongs to (stamp within the group tolerance)."""
        for rec in reversed(self.scans.values()):
            if abs(rec.stamp - stamp) <= self.scan_group_tolerance_ns:
                if rec.stamp != stamp and not self._spread_warned:
                    self._spread_warned = True
                    rospy.logwarn(f"[BufferHandler::{self.data_topic}] Products of one scan carry different stamps "
                                  f"({name}: {(stamp - rec.stamp)/1e3:+.1f} us); grouped within "
                                  f"{self.scan_group_tolerance_ns/1e6:.1f} ms")
                return rec
        return None

    def _new_record(self, stamp, arrival_ns, arrival_mono, source):
        if self.scans:
            # Scan period = median of recent stamp intervals (robust to dropped scans).
            last = next(reversed(self.scans.values()))
            interval = stamp - last.stamp
            if 0 < interval < 1e9:
                self._intervals.append(interval)
                self.scan_period_ns = sorted(self._intervals)[len(self._intervals) // 2]
        rec = ScanRecord(stamp, arrival_ns, arrival_mono, source)
        self.scans[stamp] = rec
        return rec

    def _prune(self, now_mono):
        keep = {id(r['entry']['rec']) for r in self.pending if r.get('entry')}
        cutoff = now_mono - self.buffer_window_sec
        for stamp in list(self.scans):
            if len(self.scans) <= 2:
                break
            rec = self.scans[stamp]
            if rec.first_arrival_mono < cutoff and id(rec) not in keep:
                del self.scans[stamp]

    def _measure_scan_offset(self, cloud):
        box = fov_crop_box(cloud.width, cloud.height, self.fov)
        measured = scan_fov_time_offset(cloud, box)
        if measured is None:
            if not self._no_t_warned:
                self._no_t_warned = True
                rospy.logwarn(f"[BufferHandler::{self.data_topic}] Cloud without usable per-point 't' or without "
                              f"returns in the crop box {box}: using the last measured scan offset "
                              f"(fallback {self.scan_offset.fallback_ns/1e6:.1f} ms)")
            return None
        offset, t_min, t_max, n = measured
        seam = self.scan_period_ns is not None and (t_max - t_min) > self.scan_period_ns // 2
        if seam != self._seam_warned:
            self._seam_warned = seam
            if seam:
                rospy.logwarn(f"[BufferHandler::{self.data_topic}] The crop box {box} straddles the scan seam: "
                              f"its points were measured between {t_min/1e6:.1f} and {t_max/1e6:.1f} ms after the "
                              f"scan stamp, so the cropped LiDAR mixes the start and the end of the scan")
            else:
                rospy.loginfo(f"[BufferHandler::{self.data_topic}] Crop box measured within one sweep again")
        if self.scan_offset.last is None:
            rospy.loginfo(f"[BufferHandler::{self.data_topic}] Scan-centre offset of the crop box {box}: "
                          f"{offset/1e6:.2f} ms (t {t_min/1e6:.2f}..{t_max/1e6:.2f} ms, {n} points)")
        return measured

    # ------------------------------------------------------------- pairing
    def main_callback(self, msg):
        arrival_ns = host_now_ns()
        if arrival_ns == 0:
            return    # use_sim_time and no /clock yet: no reception time to judge stamps by
        request = self._master_request(msg, arrival_ns)
        with self.lock:
            if len(self.pending) >= self.pending_max:
                dropped = self.pending.popleft()
                self._count_drop()
                self._warn_count('pending_full', 10.0, lambda n:
                    f"[BufferHandler::{self.data_topic}] Pending queue full: dropped {n} master frame(s) "
                    f"in the last 10 s, last '{dropped['base_name']}'")
            self.pending.append(request)
        self._resolve()

    def _timer_cb(self, event=None):
        if self.pending:
            self._resolve()

    def _scan_entry(self, rec):
        offset, how = self.scan_offset.choose(rec.offset_ns)
        if rec.source == TIME_SOURCE_HEADER:
            base = rec.stamp
        else:
            base = rec.first_arrival_ns - int(self.arrival_latency_sec * 1e9)
        return {'ts': base + offset, 'source': rec.source, 'rec': rec, 'offset': offset, 'offset_how': how}

    def _resolve(self):
        ready = []
        with self.lock:
            if not self.pending:
                return
            now_mono = time.monotonic()
            entries = [self._scan_entry(rec) for rec in self.scans.values()]
            alive = {name for name, t in self.last_arrival_mono.items() if now_mono - t <= self.product_timeout_sec}
            still = deque()
            hold = False
            for req in self.pending:
                if req.get('entry') is None:
                    decision, entry, reason = decide_match(entries, req['target'], self._max_diff_ns_for,
                                                           now_mono >= req['deadline_mono'])
                    if decision == 'wait':
                        still.append(req)
                        continue
                    if decision == 'drop':
                        self._count_drop()
                        self._warn_count('drop', 10.0, lambda n, r=req, why=reason:
                            f"[BufferHandler::{self.data_topic}] No scan for {n} master frame(s) in the last 10 s, "
                            f"last '{r['base_name']}': {why}")
                        continue
                    req['entry'] = entry
                    req['resolved_by'] = reason
                    req['decided_mono'] = now_mono
                rec = req['entry']['rec']
                missing = alive - set(rec.msgs)
                if hold or (missing and now_mono < rec.first_arrival_mono + self.scan_complete_wait_sec):
                    still.append(req)          # products of the chosen scan still in flight
                    # calibration: later frames wait too (intermediates in frame order)
                    hold = self.intermediates is not None
                    continue
                # calibration: the scans since the previous paired one, taken in
                # decision order (under the lock)
                inter = self._take_intermediates(req, entries) if self.intermediates is not None else []
                ready.append((req, dict(rec.msgs), sorted(self._product_names() - set(rec.msgs)), inter))
            self.pending = still
        for req, msgs, missing, inter in ready:
            with self._publish_lock:      # buffered clouds are shared, frame_id changes while publishing
                for frame, n, entry, scan_msgs in inter:
                    self._publish_intermediate(frame, n, entry, scan_msgs)
                self._publish_scan(req, msgs, missing)

    def _product_names(self):
        return set(p['name'] for p in self.products)

    def _take_intermediates(self, req, entries):
        """Calibration mode: the scans between the previous paired scan and this
        one that are published as <frame>_<n> (IntermediateFrames)."""
        frame, items = self.intermediates.on_paired(
            entries, req['entry']['ts'], {'record': req['record'], 'master': self._master_provenance(req)})
        return [(frame, n, e, dict(e['rec'].msgs)) for n, e in items]

    def _scan_sync(self, entry, msgs):
        """Scan part of the provenance of a published scan."""
        rec = entry['rec']
        return {
            'matched_stamp_ns': entry['ts'],             # scan stamp + scan-centre offset
            'header_stamp_ns': rec.stamp,                # scan stamp shared by all products
            'scan_stamp_ns': rec.stamp,
            'arrival_ns': rec.first_arrival_ns,
            'time_source': rec.source,
            'scan_offset_ns': entry['offset'],           # offset the pairing decision used
            'scan_offset_source': entry['offset_how'],   # measured | previous_scan | fallback
            'scan_offset_measured_ns': rec.offset_ns,    # this scan's own value (None: no cloud)
            'fov_t_min_ns': rec.fov_t_min_ns,            # this scan's crop-box sweep
            'fov_t_max_ns': rec.fov_t_max_ns,
            'fov_points': rec.fov_points,
            'products': sorted(msgs),
        }

    def _publish_scan(self, req, msgs, missing):
        entry = req['entry']
        delta = entry['ts'] - req['target']
        sync = self._scan_sync(entry, msgs)
        sync.update({
            'role': 'follower',
            'delta_ns': delta,
            'products_missing': missing,
            'max_time_diff_ns': self._max_diff_ns_for(entry),
            'resolved_by': req['resolved_by'],
            'wait_ms': round((time.monotonic() - req['created_mono']) * 1e3, 1),
        })
        sync.update(self._master_provenance(req))
        self._publish_products(req['base_name'], msgs, sync, req['record'])
        self._count_match(delta)
        if missing:
            self._warn_count('missing', 10.0, lambda n:
                f"[BufferHandler::{self.data_topic}] {n} frame(s) in the last 10 s without some products of their "
                f"scan, last '{req['base_name']}' missing {missing}")

    def _publish_intermediate(self, frame, n, entry, msgs):
        """Calibration mode: publish an unpaired scan as <frame>_<n> (stored iff
        frame was recorded)."""
        master = frame['master']
        name = f"{master['master_img_name']}_{n}"
        sync = self._scan_sync(entry, msgs)
        sync.update({
            'role': 'intermediate',
            'frame_name': name,
            'intermediate_index': n,
            'delta_ns': entry['ts'] - master['target_ns'],   # after the target of its frame
            'products_missing': sorted(self._product_names() - set(msgs)),
        })
        sync.update(master)
        self._publish_products(name, msgs, sync, frame['record'])

    def _publish_products(self, name, msgs, sync, record):
        """Publish the provenance, then every product of one scan with
        frame_id = name (the stored file name)."""
        out = {}
        for pname, data in msgs.items():
            try:
                out[pname] = data if not isinstance(data, rospy.AnyMsg) else self.classes[pname]().deserialize(data._buff)
            except Exception as e:
                rospy.logerr(f"[BufferHandler::{self.data_topic}] Could not deserialize {pname}: {e}")
        frame_ids = {pname: m.header.frame_id for pname, m in out.items()}
        seqs = {pname: m.header.seq for pname, m in out.items()}
        sync['sensor_frame_id'] = frame_ids.get('points', next(iter(frame_ids.values()), None))
        self._publish_sync_info(sync, record)
        for pname, msg in out.items():
            try:
                msg.header.frame_id = name
                self.pubs[pname].publish(msg)
            except Exception as e:
                rospy.logerr(f"[BufferHandler::{self.data_topic}] Could not republish {pname}: {e}")
            finally:
                msg.header.frame_id = frame_ids[pname]  # the buffered cloud is shared
                msg.header.seq = seqs[pname]            # publish() overwrote it

    def run(self):
        rospy.spin()


if __name__ == '__main__':
    try:
        rospy.init_node('buffer_handler_node', anonymous=True)
        rospy.loginfo('[BufferHandler] ' + version_line('multispectral_acquire'))
        if rospy.get_param('~handler_type', 'generic') == 'ouster_scan':
            handler = OusterScanHandler()
        else:
            handler = GenericBufferHandler()
        handler.run()
    except rospy.ROSInterruptException:
        pass
