#!/usr/bin/env python3
"""Session metadata of one capture rig (ROS1).

Writes into the session folder (~output_path), next to the sensor subfolders
the buffer handlers create:

  session_info.yaml     `toolchain` (one-line summary of the software and
                        device versions) first, `capture_mode` (normal or
                        calibration, with its `calibration` settings); on
                        every recording OFF->ON one entry is appended to
                        `recordings`: wall time, clock state, NTP, PHC
                        offsets, Ouster PTP state, camera time domains,
                        software (version, path and git state of the
                        packages as resolved at run time, SDKs), devices
                        (model, serial, firmware), launch context and a
                        rosparam dump of the rig.
  tf_static.yaml        every static transform seen on /tf_static.
  ouster_metadata.json  sensor metadata exactly as the ouster-ros driver
                        returns it (service /ouster/get_metadata).
  session_summary.yaml  on every ON->OFF and on clean shutdown: recording
                        intervals, per-subfolder file counts, sizes, 0-byte
                        files, first/last frame index, `toolchain`.

The same software/devices document is published as JSON, latched, on
~software when the node starts and whenever it changes (cameras report their
~device params after their init, the Ouster once its metadata is available).
See README_session_services.md for the contract.

Every file is written atomically (temp file in the same folder + fsync +
rename + fsync of the folder), so a reader or a power cut never sees a
truncated file. A failure never stops the capture: it is logged as WARN, noted
in the yaml and the write is retried every ~retry_period seconds. Nothing is
written while the session folder is not on the data disk (~mount_point), so an
unmounted disk never fills the root filesystem.

All the slow work (subprocesses, HTTP, service calls, folder scans) runs in
one worker thread; the ROS callbacks only queue events.
"""
import datetime
import hashlib
import json
import os
import queue
import re
import socket
import threading
import time
import traceback
import urllib.request

import yaml

from multispectral_acquire.storage import atomic_write_bytes, top_mount
from multispectral_acquire.version_info import cmd_error, describe, package_info, run_cmd, version_line

try:  # helpers stay importable without ROS (unit tests)
    import rospy
    from std_msgs.msg import Bool, String
    from tf2_msgs.msg import TFMessage
except ImportError:  # pragma: no cover
    rospy = None

FORMAT_VERSION = 1
SESSION_INFO = 'session_info.yaml'
SESSION_SUMMARY = 'session_summary.yaml'
TF_STATIC = 'tf_static.yaml'
OUSTER_METADATA = 'ouster_metadata.json'

DEFAULT_SOFTWARE_PACKAGES = ['multispectral_acquire', 'multispectral_acquire_gui', 'temperature_driver',
                             'husky_manager', 'nmea_navsat_driver', 'ouster_ros', 'robot_localization']
DEVICE_FIELDS = ('model', 'serial', 'firmware')
OUSTER_SUMMARY_KEYS = ('prod_line', 'prod_pn', 'prod_sn', 'build_rev', 'lidar_mode', 'udp_profile_lidar',
                       'timestamp_mode')
MAX_EXAMPLES = 20
INTERMEDIATE = re.compile(r'^\d+_\d+$')   # calibration mode file name <frame>_<n>


# --------------------------------------------------------------------------
# Generic helpers (no ROS)
# --------------------------------------------------------------------------
def unix_ms(t):
    """Unix time rounded to the millisecond (the precision of every *_unix field)."""
    return int(round(t * 1000)) / 1000.0


def wall_iso(t):
    """Unix time -> ISO 8601 in the local time zone, same millisecond as unix_ms(t)."""
    ms = int(round(t * 1000))
    dt = datetime.datetime.fromtimestamp(ms // 1000, tz=datetime.timezone.utc)
    return dt.replace(microsecond=(ms % 1000) * 1000).astimezone().isoformat(timespec='milliseconds')


def sanitize(obj):
    """Make a structure safe for yaml.safe_dump (xmlrpc Binary/DateTime, sets, ...)."""
    if isinstance(obj, dict):
        return {str(k): sanitize(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple, set)):
        return [sanitize(v) for v in obj]
    if obj is None or isinstance(obj, (bool, int, float, str)):
        return obj
    if isinstance(obj, bytes):
        return obj.decode('utf-8', 'replace')
    return str(obj)


def dump_yaml(doc):
    return yaml.safe_dump(sanitize(doc), default_flow_style=False, sort_keys=False,
                          allow_unicode=True, width=1000).encode('utf-8')


def find_keys(obj, keys):
    """First value of each wanted key anywhere in a nested JSON structure."""
    found = {}

    def walk(o):
        if isinstance(o, dict):
            for k, v in o.items():
                if k in keys and k not in found:
                    found[k] = v
                walk(v)
        elif isinstance(o, list):
            for v in o:
                walk(v)
    walk(obj)
    return found


# ---- clock / PTP -----------------------------------------------------------
def read_clock(clock_state_script, time_state_file, timeout):
    out = {}
    errors = []
    res = run_cmd([clock_state_script], timeout)
    if 'error' in res:
        errors.append('clock_state: ' + res['error'])
        out['clock_state'] = None
    else:
        out['clock_state'] = res['stdout'].strip() or None
        out['clock_state_rc'] = res['rc']
    try:
        with open(time_state_file) as f:
            raw = f.read().strip()
        parts = raw.split(None, 1)
        out['husky_time_state'] = {'raw': raw, 'state': parts[0] if parts else None,
                                   'since': parts[1] if len(parts) > 1 else None}
    except OSError as e:
        out['husky_time_state'] = None
        errors.append('%s: %s' % (time_state_file, e.strerror or e))
    res = run_cmd(['timedatectl', 'show', '-p', 'NTPSynchronized', '--value'], timeout)
    err = cmd_error(res)
    if err:
        out['ntp_synchronized'] = None
        errors.append('timedatectl: ' + err)
    else:
        v = res['stdout'].strip()
        out['ntp_synchronized'] = {'yes': True, 'no': False}.get(v, v or None)
    res = run_cmd(['chronyc', '-n', 'tracking'], timeout)
    err = cmd_error(res)
    if err:
        out['chrony_tracking'] = None
        errors.append('chronyc tracking: ' + err)
    else:
        tracking = {}
        for line in res['stdout'].splitlines():
            if ':' in line:
                k, v = line.split(':', 1)
                tracking[k.strip()] = v.strip()
        out['chrony_tracking'] = tracking
    return out, errors


# "phc2sys[812.345]: enp1s0 sys offset -4 s2 freq -12345 delay 500"
_PHC2SYS_RE = re.compile(
    r'(?P<nic>[\w.:-]+) (?P<source>sys|CLOCK_REALTIME|[\w.:-]+) offset\s+(?P<offset>-?\d+)\s+'
    r's(?P<servo>\d)\s+freq\s+(?P<freq>[+-]?\d+)(?:\s+delay\s+(?P<delay>-?\d+))?')


def parse_phc2sys(text):
    """Latest phc2sys statistics line per NIC from `journalctl -o short-iso` text."""
    nics = {}
    for line in text.splitlines():
        m = _PHC2SYS_RE.search(line)
        if not m:
            continue
        first = line.split(None, 1)[0] if line.strip() else ''
        nics[m.group('nic')] = {
            'offset_ns': int(m.group('offset')),
            'servo_state': 's' + m.group('servo'),
            'freq_ppb': int(m.group('freq')),
            'delay_ns': int(m.group('delay')) if m.group('delay') is not None else None,
            'journal_time': first if re.match(r'\d{4}-\d\d-\d\dT', first) else None,
            'line': line.strip(),
        }
    return nics


def read_ptp(phc2sys_unit, phc2sys_lines, units, timeout):
    out = {}
    errors = []
    res = run_cmd(['journalctl', '-u', phc2sys_unit, '-n', str(phc2sys_lines), '-o', 'short-iso',
                   '--no-pager', '-q'], timeout)
    err = cmd_error(res)
    if err:
        errors.append('journalctl -u %s: %s' % (phc2sys_unit, err))
        out['phc2sys'] = None
    else:
        out['phc2sys'] = parse_phc2sys(res['stdout'])
        if not out['phc2sys']:
            errors.append('journalctl -u %s: no "sys offset" lines in the last %d lines%s'
                          % (phc2sys_unit, phc2sys_lines,
                             (' (' + res['stderr'] + ')') if res['stderr'] else ''))
    states = {}
    for u in units:
        r = run_cmd(['systemctl', 'is-active', u], timeout)
        states[u] = r['stdout'].strip() if 'stdout' in r else r['error']
    out['units'] = states
    return out, errors


def read_ouster_ptp(url, timeout):
    """Ouster PTP state from its HTTP API. Keys are searched anywhere in the JSON
    (firmware versions nest them differently); the full reply is kept in `raw`."""
    if not url:
        return None, []
    try:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            body = r.read().decode('utf-8', 'replace')
        data = json.loads(body)
    except Exception as e:  # noqa: BLE001
        return {'url': url, 'reachable': False}, ['ouster PTP %s: %s' % (url, e)]
    out = {'url': url, 'reachable': True}
    out.update(find_keys(data, ('port_state', 'gm_present', 'master_offset', 'offset_from_master',
                                'mean_path_delay', 'steps_removed', 'gm_identity')))
    out['raw'] = data
    return out, []


# ---- session folder ------------------------------------------------------------
def scan_folder(path):
    """Counts of one sensor subfolder (all files below it, hidden ones apart)."""
    files = 0
    size = 0
    zero = []
    hidden = 0
    ext_count = {}
    frames = {}
    intermediates = set()   # calibration mode: <frame>_<n>
    for root, dirs, names in os.walk(path):
        dirs[:] = [d for d in dirs if not d.startswith('.')]
        for name in names:
            if name.startswith('.'):
                hidden += 1  # atomic-write temp files left by a crash, probe files
                continue
            full = os.path.join(root, name)
            try:
                st = os.lstat(full)
            except OSError:
                continue  # removed while scanning
            files += 1
            size += st.st_size
            if st.st_size == 0:
                zero.append(os.path.relpath(full, path))
            stem, ext = os.path.splitext(name)
            ext = ext.lstrip('.').lower() or '(none)'
            ext_count[ext] = ext_count.get(ext, 0) + 1
            if stem.isdigit():
                frames.setdefault(int(stem), set()).add(ext)
            elif INTERMEDIATE.match(stem):
                intermediates.add(stem)
    out = {'files': files, 'bytes': size, 'zero_byte_files': len(zero)}
    if zero:
        out['zero_byte_examples'] = sorted(zero)[:MAX_EXAMPLES]
    if hidden:
        out['hidden_files'] = hidden
    out['extensions'] = dict(sorted(ext_count.items()))
    if frames:
        idx = sorted(frames)
        out['frames'] = {'count': len(idx), 'first': idx[0], 'last': idx[-1]}
        # A frame normally has the same set of files as most frames of the
        # folder (e.g. png + yaml); one with fewer is incomplete.
        sets = {}
        for exts in frames.values():
            key = tuple(sorted(exts))
            sets[key] = sets.get(key, 0) + 1
        usual = set(max(sets.items(), key=lambda kv: (kv[1], len(kv[0])))[0])
        incomplete = [i for i in idx if not usual.issubset(frames[i])]
        out['frames']['file_set'] = sorted(usual)
        out['frames']['incomplete'] = len(incomplete)
        if incomplete:
            out['frames']['incomplete_examples'] = incomplete[:MAX_EXAMPLES]
    else:
        out['frames'] = None
    if intermediates:
        out['intermediates'] = len(intermediates)
    return out


def scan_session(path):
    """Per-subfolder statistics of a session folder plus totals."""
    folders = {}
    top = {}
    hidden = 0
    for entry in sorted(os.scandir(path), key=lambda e: e.name):
        if entry.name.startswith('.'):
            hidden += 1
            continue
        if entry.is_dir(follow_symlinks=False):
            folders[entry.name] = scan_folder(entry.path)
        elif entry.is_file(follow_symlinks=False):
            top[entry.name] = entry.stat(follow_symlinks=False).st_size
    totals = {
        'files': sum(f['files'] for f in folders.values()) + len(top),
        'bytes': sum(f['bytes'] for f in folders.values()) + sum(top.values()),
        'zero_byte_files': sum(f['zero_byte_files'] for f in folders.values())
        + sum(1 for s in top.values() if s == 0),
        'hidden_files': hidden + sum(f.get('hidden_files', 0) for f in folders.values()),
    }
    totals['gib'] = round(totals['bytes'] / 2**30, 3)
    return {'totals': totals, 'folders': folders, 'top_level_files': top}


def tree_signature(path):
    """mtimes of the session folder and its subfolders: they change whenever a
    file is created, renamed or removed in them."""
    sig = []
    try:
        sig.append(('.', os.stat(path).st_mtime_ns))
        for e in os.scandir(path):
            if e.is_dir(follow_symlinks=False):
                sig.append((e.name, e.stat(follow_symlinks=False).st_mtime_ns))
    except OSError:
        pass
    return tuple(sorted(sig))


def wait_quiet(path, quiet_s, max_s, abort=None, poll=0.25):
    """Wait until no file was created in the session tree for quiet_s seconds
    (bounded by max_s). Returns (quiet, waited_s)."""
    t0 = time.monotonic()
    last = tree_signature(path)
    last_change = t0
    while True:
        now = time.monotonic()
        if now - last_change >= quiet_s:
            return True, now - t0
        if now - t0 >= max_s or (abort is not None and abort()):
            return False, now - t0
        time.sleep(poll)
        sig = tree_signature(path)
        if sig != last:
            last = sig
            last_change = time.monotonic()


def disk_usage(path):
    try:
        st = os.statvfs(path)
        return {'free_gib': round(st.f_bavail * st.f_frsize / 2**30, 3),
                'total_gib': round(st.f_blocks * st.f_frsize / 2**30, 3)}
    except OSError as e:
        return {'error': str(e)}


# ---- mounts --------------------------------------------------------------------------
def check_on_disk(path, mount_point):
    """(ok, reason): may we write below `path`? It must be under mount_point
    and a real filesystem must be mounted there (not just an autofs stub)."""
    if not mount_point:
        return True, ''
    mp = os.path.realpath(mount_point)
    rp = os.path.realpath(path)
    if not (rp == mp or rp.startswith(mp.rstrip('/') + '/')):
        return False, '%s is not below the data disk mount point %s' % (path, mp)
    try:
        os.stat(os.path.dirname(rp))  # triggers an automount, if any
    except OSError:
        pass
    try:
        m = top_mount(mp)
    except OSError as e:
        return False, 'cannot read mount table: %s' % e
    if m is None:
        return False, 'data disk not mounted on %s' % mp
    if m['fstype'] == 'autofs':
        return False, 'data disk absent (only the autofs stub is mounted on %s)' % mp
    if 'ro' in m['options']:
        return False, 'data disk mounted read-only on %s' % mp
    return True, ''


# ---- roslaunch context --------------------------------------------------------------
def roslaunch_context(pid=None):
    """Command line of the parent roslaunch (it holds the explicit name:=value
    launch arguments; defaults live in the launch files)."""
    ppid = os.getppid() if pid is None else pid
    try:
        with open('/proc/%d/cmdline' % ppid, 'rb') as f:
            argv = [a.decode('utf-8', 'replace') for a in f.read().split(b'\0') if a]
    except OSError as e:
        return {'error': 'parent process %d: %s' % (ppid, e)}
    if not any(os.path.basename(a) == 'roslaunch' for a in argv[:3]):
        return {'parent_cmdline': argv, 'note': 'not started by roslaunch'}
    args = {}
    for a in argv:
        if ':=' in a and not a.startswith('_'):
            k, v = a.split(':=', 1)
            args[k] = v
    return {'roslaunch_cmdline': argv, 'args': args}


# ---- Ouster metadata ------------------------------------------------------------------
_GET_METADATA = None


def get_metadata_srv_class():
    """ouster_ros/GetMetadata (empty request, `string metadata` response, as in
    ouster-ros e4bd020 srv/GetMetadata.srv). Built at runtime from the same
    definition when the ouster_ros Python module is not on the path; the md5
    is identical, so it talks to the real driver."""
    global _GET_METADATA
    if _GET_METADATA is not None:
        return _GET_METADATA
    try:
        from ouster_ros.srv import GetMetadata
        _GET_METADATA = GetMetadata
        return GetMetadata
    except Exception:  # noqa: BLE001
        pass
    import genpy.dynamic
    req = genpy.dynamic.generate_dynamic('ouster_ros/GetMetadataRequest', '')
    res = genpy.dynamic.generate_dynamic('ouster_ros/GetMetadataResponse', 'string metadata\n')

    class GetMetadata(object):
        _type = 'ouster_ros/GetMetadata'
        _md5sum = hashlib.md5(b'string metadata').hexdigest()
        _request_class = req['ouster_ros/GetMetadataRequest']
        _response_class = res['ouster_ros/GetMetadataResponse']
    _GET_METADATA = GetMetadata
    return GetMetadata


def driver_metadata_file(metadata_param, sensor_hostname, ros_home):
    """Where ouster-ros e4bd020 (OusterSensor::save_metadata) writes its file:
    ~metadata if set, else '<sensor_hostname up to its last dot>-metadata.json';
    relative paths are relative to the driver's cwd (ROS_HOME under roslaunch)."""
    path = metadata_param or ''
    if not path:
        if not sensor_hostname:
            return None
        dot = sensor_hostname.rfind('.')
        path = (sensor_hostname if dot < 0 else sensor_hostname[:dot]) + '-metadata.json'
    return path if os.path.isabs(path) else os.path.join(ros_home, path)


def call_with_timeout(fn, timeout):
    """Run fn() in a daemon thread; (ok, result_or_exception). rospy service
    calls have no timeout of their own."""
    box = {}

    def target():
        try:
            box['result'] = fn()
        except BaseException as e:  # noqa: BLE001
            box['error'] = e
    t = threading.Thread(target=target, name='call_with_timeout', daemon=True)
    t.start()
    t.join(timeout)
    if t.is_alive():
        return False, TimeoutError('no answer after %.1f s' % timeout)
    if 'error' in box:
        return False, box['error']
    return True, box['result']


# ---- software and device versions ------------------------------------------------
def device_entry(values, source):
    """One `devices` entry: model, serial, firmware (None when unknown), any
    other value given (sdk, hardware, ...) and where it comes from."""
    entry = dict.fromkeys(DEVICE_FIELDS)
    entry.update({str(k): v for k, v in (values or {}).items() if v not in (None, '')})
    entry['source'] = source
    return entry


def ouster_identity(summary):
    """Device values of the Ouster from the summary of its metadata."""
    return {'model': 'Ouster ' + summary['prod_line'] if summary.get('prod_line') else None,
            'serial': summary.get('prod_sn'), 'firmware': summary.get('build_rev'),
            'part_number': summary.get('prod_pn')}


def sdk_versions(devices):
    """{'pylon': ..., 'spinnaker': ...} from the `sdk` ('<name> <version>' of
    the library a camera node loaded) of the devices; None if none reported it."""
    sdks = {'pylon': None, 'spinnaker': None}
    for d in devices.values():
        name, _, version = str(d.get('sdk') or '').partition(' ')
        if name and sdks.get(name.lower()) is None:
            sdks[name.lower()] = version or None
    return sdks


def toolchain_line(packages, sdks, devices):
    """One-line summary: '<pkg> <version> (<describe>) | ... | <sdk> <version> |
    <device model> FW <firmware> | ...'. A package from a checkout and commit
    already listed (same repository) is left out."""
    parts = []
    seen = set()
    for name, info in packages.items():
        if info.get('repo') is not None:
            source = (info['repo'], info.get('commit'))
            if source in seen:
                continue
            seen.add(source)
        parts.append(describe(name, info, short=True))
    parts += ['%s %s' % (name, version) for name, version in sdks.items() if version]
    parts += ['%s FW %s' % (d.get('model') or name, d.get('firmware') or '?') for name, d in devices.items()]
    return ' | '.join(parts)


# --------------------------------------------------------------------------
# ROS node
# --------------------------------------------------------------------------
class TfStaticCollector(object):
    """Merges the latched /tf_static messages of every publisher. Keyed by the
    child frame (a frame has one parent in tf2); the latest message wins."""

    def __init__(self, topic):
        self._lock = threading.Lock()
        self._transforms = {}
        self.version = 0
        self.topic = topic
        self._sub = rospy.Subscriber(topic, TFMessage, self._cb, queue_size=100)

    def _cb(self, msg):
        caller = getattr(msg, '_connection_header', {}).get('callerid')
        with self._lock:
            for t in msg.transforms:
                tr, rot = t.transform.translation, t.transform.rotation
                self._transforms[t.child_frame_id] = {
                    'parent': t.header.frame_id,
                    'child': t.child_frame_id,
                    'translation': {'x': tr.x, 'y': tr.y, 'z': tr.z},
                    'rotation': {'x': rot.x, 'y': rot.y, 'z': rot.z, 'w': rot.w},
                    'stamp': t.header.stamp.to_sec(),
                    'publisher': caller,
                }
            self.version += 1

    def snapshot(self):
        with self._lock:
            return self.version, sorted(self._transforms.values(),
                                        key=lambda d: (d['parent'], d['child']))


class SessionMetadataNode(object):
    def __init__(self):
        gp = rospy.get_param
        self.output_path = str(gp('~output_path', '')).rstrip('/')
        self.session_name = gp('~session_name', '') or os.path.basename(self.output_path)
        self.rig_ns = gp('~rig_namespace', '') or rospy.get_namespace()
        self.recording_topic = rospy.resolve_name(gp('~recording_control_topic', 'recording_enabled'))
        self.time_domain_topics = [rospy.resolve_name(t) for t in self._as_list(
            gp('~camera_time_domain_topics', ['visible_camera/time_domain', 'lwir_camera/time_domain']))]
        self.mount_point = gp('~mount_point', '/media/administrator/data')
        self.clock_state_script = gp('~clock_state_script',
                                     '/home/administrator/eeha/test_utils/scripts/ptp/clock_state.sh')
        self.time_state_file = gp('~time_state_file', '/run/husky_time_state')
        self.phc2sys_unit = gp('~phc2sys_unit', 'ptp_phc2sys')
        self.phc2sys_lines = int(gp('~phc2sys_lines', 40))
        self.ptp_units = self._as_list(gp('~ptp_units', ['ptp_phc2sys', 'ptp_cameras_lidar']))
        self.software_packages = self._as_list(gp('~software_packages', DEFAULT_SOFTWARE_PACKAGES))
        self.test_utils_path = gp('~test_utils_path', '/home/administrator/eeha/test_utils')
        gnss = gp('~gnss_receiver', {})
        self.gnss_receiver = gnss if isinstance(gnss, dict) else ({'model': str(gnss)} if gnss else {})
        self.cmd_timeout = float(gp('~command_timeout', 5.0))
        self.ouster_enabled = bool(gp('~ouster_enabled', True))
        self.ouster_service = rospy.resolve_name(gp('~ouster_metadata_service', '/ouster/get_metadata'))
        self.ouster_node = gp('~ouster_node', '/ouster/os_node')
        self.ouster_service_timeout = float(gp('~ouster_service_timeout', 3.0))
        self.ouster_metadata_file = gp('~ouster_metadata_file', 'auto')
        self.ouster_ptp_url = gp('~ouster_ptp_url', 'http://169.254.252.240/api/v1/time/ptp')
        self.ouster_http_timeout = float(gp('~ouster_http_timeout', 2.0))
        self.tf_static_wait = float(gp('~tf_static_wait', 2.0))
        self.summary_quiet = float(gp('~summary_quiet', 2.0))
        self.summary_max_wait = float(gp('~summary_max_wait', 10.0))
        self.shutdown_quiet = float(gp('~shutdown_quiet', 1.0))
        self.shutdown_max_wait = float(gp('~shutdown_max_wait', 3.0))
        self.retry_period = float(gp('~retry_period', 5.0))
        # capture mode of the launch (session-level: one launch = one session folder)
        self.calibration_mode = bool(gp('~calibration_mode', False))
        calib = gp('~calibration', {})
        self.calibration = dict(calib) if isinstance(calib, dict) else {}

        self._lock = threading.Lock()
        self._events = queue.Queue()
        self._recording = None          # None until the first message
        self._intervals = []            # recording intervals of the whole session
        self._open_start_mono = None    # CLOCK_MONOTONIC start of the open interval (this process)
        self._info = None               # session_info.yaml document
        self._pending = {}              # path -> bytes that could not be written yet
        self._startup_notes = []
        self._ouster_saved_sha = None
        self._tf_written_version = None
        self._time_domains = {}
        self._last_defer_log = 0.0
        self._packages = None           # package_info() per software package
        self._ouster_device = None      # Ouster identity from its metadata
        self._software = None           # last software/devices document published

        if not self.output_path:
            rospy.logerr('[session_metadata] ~output_path is not set: nothing will be written')
            return
        self._load_existing()

        self.tf = TfStaticCollector(rospy.resolve_name(gp('~tf_static_topic', '/tf_static')))
        self._software_pub = rospy.Publisher('~software', String, queue_size=1, latch=True)
        self._td_subs = [rospy.Subscriber(t, String, self._time_domain_cb, callback_args=t, queue_size=5)
                         for t in self.time_domain_topics]
        self._worker = threading.Thread(target=self._worker_loop, name='session_metadata', daemon=True)
        self._worker.start()
        rospy.on_shutdown(self._on_shutdown)
        self._rec_sub = rospy.Subscriber(self.recording_topic, Bool, self._recording_cb, queue_size=10)
        rospy.loginfo('[session_metadata] session %s -> %s (recording switch %s)'
                      % (self.session_name, self.output_path, self.recording_topic))

    @staticmethod
    def _as_list(v):
        if isinstance(v, (list, tuple)):
            return [str(x) for x in v if str(x)]
        return [x for x in re.split(r'[,\s]+', str(v)) if x]

    def _path(self, name):
        return os.path.join(self.output_path, name)

    # ---- state from a previous process of this session ------------------------
    def _load_existing(self):
        """A respawned node continues the same session files."""
        info_path = self._path(SESSION_INFO)
        if os.path.isfile(info_path):
            try:
                with open(info_path) as f:
                    doc = yaml.safe_load(f)
                if not isinstance(doc, dict) or not isinstance(doc.get('recordings'), list):
                    raise ValueError('no recordings list')
                self._info = doc
            except Exception as e:  # noqa: BLE001
                aside = info_path + '.corrupt-%d' % int(time.time())
                try:
                    os.replace(info_path, aside)
                except OSError:
                    aside = None
                self._note('existing %s unreadable (%s), moved to %s' % (SESSION_INFO, e, aside))
        summary_path = self._path(SESSION_SUMMARY)
        if os.path.isfile(summary_path):
            try:
                with open(summary_path) as f:
                    doc = yaml.safe_load(f)
                self._intervals = [dict(i) for i in doc.get('recording_intervals') or []]
            except Exception as e:  # noqa: BLE001
                self._note('existing %s unreadable (%s), intervals rebuilt from %s'
                           % (SESSION_SUMMARY, e, SESSION_INFO))
        known = {round(float(i.get('start_unix', 0)), 3) for i in self._intervals}
        for rec in (self._info or {}).get('recordings', []):
            start = rec.get('start_unix')
            if start is not None and round(float(start), 3) not in known:
                self._intervals.append({
                    'start_wall_time': rec.get('start_wall_time'), 'start_unix': start,
                    'end_wall_time': None, 'end_unix': None, 'duration_s': None,
                    'end_reason': 'unknown (session_metadata stopped while recording)'})
        self._intervals.sort(key=lambda i: float(i.get('start_unix') or 0))
        if self._info is not None:
            rospy.loginfo('[session_metadata] continuing %s: %d recording(s) so far'
                          % (info_path, len(self._info['recordings'])))

    def _note(self, msg):
        rospy.logwarn('[session_metadata] ' + msg)
        self._startup_notes.append(msg)

    # ---- callbacks (only queue work) --------------------------------------------
    def _time_domain_cb(self, msg, topic):
        self._time_domains[topic] = {'value': msg.data, 'received_unix': time.time()}

    def _recording_cb(self, msg):
        now, mono = time.time(), time.monotonic()
        state = bool(msg.data)
        with self._lock:
            prev = self._recording
            if state == prev:
                return
            self._recording = state
        if state:
            self._events.put(('start', now, prev, mono))
        elif prev:
            self._events.put(('stop', now, mono))

    def _on_shutdown(self):
        self._events.put(('shutdown', time.time(), time.monotonic()))
        self._worker.join(self.shutdown_max_wait + 8.0)
        if self._worker.is_alive():
            rospy.logwarn('[session_metadata] shutdown: final summary not finished in time')

    # ---- worker -------------------------------------------------------------------
    def _worker_loop(self):
        try:
            self._refresh_software(rescan_packages=True)
        except Exception:  # noqa: BLE001
            rospy.logwarn('[session_metadata] software versions (continuing):\n' + traceback.format_exc())
        while True:
            try:
                ev = self._events.get(timeout=self.retry_period)
            except queue.Empty:
                ev = None
            try:
                if ev is None:
                    self._refresh_software()  # devices report themselves at any time
                elif ev[0] == 'shutdown':
                    self._on_final(ev[1], ev[2])
                    return
                elif ev[0] == 'start':
                    self._on_start(ev[1], ev[2], ev[3])
                elif ev[0] == 'stop':
                    self._on_stop(ev[1], ev[2])
                self._flush_pending()
            except Exception:  # noqa: BLE001  never let the worker die
                rospy.logwarn('[session_metadata] internal error (continuing):\n' + traceback.format_exc())

    def _storage_ready(self):
        """Create the session folder if needed; never on the root filesystem."""
        ok, reason = check_on_disk(self.output_path, self.mount_point)
        if not ok:
            return False, reason
        if not os.path.isdir(self.output_path):
            parent = os.path.dirname(self.output_path)
            if not os.path.isdir(parent):
                return False, 'dataset folder %s does not exist' % parent
            try:
                os.mkdir(self.output_path)
            except FileExistsError:
                pass
            except OSError as e:
                return False, 'cannot create %s: %s' % (self.output_path, e)
        return True, ''

    def _write(self, name, data, errors):
        """Atomic write; on failure keep it for _flush_pending(). True if written."""
        path = self._path(name)
        self._pending[path] = data
        ok, reason = self._storage_ready()
        if ok:
            try:
                atomic_write_bytes(path, data, sync_folder=True, mode=0o644)
                del self._pending[path]
                return True
            except Exception as e:  # noqa: BLE001
                reason = str(e)
        msg = '%s not written yet (%s), retrying every %.0f s' % (name, reason, self.retry_period)
        rospy.logwarn('[session_metadata] ' + msg)
        if errors is not None:
            errors.append(msg)
        return False

    def _flush_pending(self):
        if not self._pending:
            return
        ok, reason = self._storage_ready()
        if not ok:
            if time.monotonic() - self._last_defer_log > 60.0:
                self._last_defer_log = time.monotonic()
                rospy.logwarn('[session_metadata] %d file(s) still waiting for the disk: %s'
                              % (len(self._pending), reason))
            return
        for path, data in list(self._pending.items()):
            try:
                atomic_write_bytes(path, data, sync_folder=True, mode=0o644)
                del self._pending[path]
                rospy.loginfo('[session_metadata] wrote deferred %s' % path)
            except Exception as e:  # noqa: BLE001
                rospy.logwarn_throttle(60.0, '[session_metadata] deferred %s: %s' % (path, e))

    # ---- recording ON --------------------------------------------------------------
    def _on_start(self, t, prev, mono):
        self._intervals.append({'start_wall_time': wall_iso(t), 'start_unix': unix_ms(t),
                                'end_wall_time': None, 'end_unix': None, 'duration_s': None,
                                'end_reason': None})
        self._open_start_mono = mono
        errors = list(self._startup_notes)
        self._startup_notes = []
        if self._info is None:
            self._info = {
                'format_version': FORMAT_VERSION,
                'session_name': self.session_name,
                'output_path': self.output_path,
                'hostname': socket.gethostname(),
                'node': rospy.get_name(),
                'recording_control_topic': self.recording_topic,
                'created_wall_time': wall_iso(t),
                'recordings': [],
            }
        entry = {'index': len(self._info['recordings']), 'start_wall_time': wall_iso(t),
                 'start_unix': unix_ms(t), 'previous_state': prev}
        entry['clock'], e = self._safe(read_clock, self.clock_state_script, self.time_state_file,
                                       self.cmd_timeout)
        errors += e
        entry['ptp'], e = self._safe(read_ptp, self.phc2sys_unit, self.phc2sys_lines, self.ptp_units,
                                     self.cmd_timeout)
        errors += e
        if self.ouster_enabled:
            entry['ouster_ptp'], e = self._safe(read_ouster_ptp, self.ouster_ptp_url,
                                                self.ouster_http_timeout)
            errors += e
        entry['camera_time_domains'] = self._camera_time_domains(errors)
        entry['tf_static'] = self._save_tf_static(errors, wait=True)
        if self.ouster_enabled:
            entry['ouster_metadata'] = self._save_ouster_metadata(errors)
        entry['storage'] = disk_usage(self.output_path if os.path.isdir(self.output_path)
                                      else os.path.dirname(self.output_path))
        try:
            software = self._refresh_software(rescan_packages=True)
            entry['toolchain'] = software['toolchain']
            entry['software'] = {'packages': software['packages'], 'sdks': software['sdks']}
            entry['devices'] = software['devices']
            errors += ['software %s: %s' % (n, p['error']) for n, p in software['packages'].items() if p['error']]
        except Exception as e:  # noqa: BLE001
            errors.append('software versions: %s' % e)
        entry['launch'] = self._launch_context(errors)
        entry['rosparam'] = self._rosparam_dump(errors)
        entry['errors'] = errors
        self._info['recordings'].append(entry)
        self._info['updated_wall_time'] = wall_iso(time.time())
        head = {'toolchain': entry.get('toolchain'),
                'capture_mode': 'calibration' if self.calibration_mode else 'normal'}
        if self.calibration_mode:
            head['calibration'] = self.calibration
        self._info = dict(head, **{k: v for k, v in self._info.items() if k not in head})
        written = self._write(SESSION_INFO, dump_yaml(self._info), None)
        level = rospy.loginfo if written and not errors else rospy.logwarn
        level('[session_metadata] recording #%d started: %s %s%s'
              % (entry['index'], SESSION_INFO, 'written' if written else 'deferred',
                 (' (%d warning(s): %s)' % (len(errors), '; '.join(errors))) if errors else ''))

    def _safe(self, fn, *args):
        try:
            return fn(*args)
        except Exception as e:  # noqa: BLE001
            return None, ['%s: %s' % (fn.__name__, e)]

    def _camera_time_domains(self, errors):
        out = {}
        for t in self.time_domain_topics:
            d = self._time_domains.get(t)
            out[t] = d['value'] if d else None
            if d is None:
                errors.append('no time domain received on %s' % t)
        return out

    def _launch_context(self, errors):
        out = roslaunch_context()
        if 'error' in out:
            errors.append('launch context: ' + out['error'])
        try:
            for name in ('/rosdistro', '/rosversion', '/run_id'):
                if rospy.has_param(name):
                    out[name.lstrip('/')] = str(rospy.get_param(name)).strip()
        except Exception as e:  # noqa: BLE001
            errors.append('launch context params: %s' % e)
        return out

    def _rosparam_dump(self, errors):
        ns = '/' + self.rig_ns.strip('/')
        if ns == '/':
            ns = rospy.get_name()  # never dump the whole parameter server
        try:
            return {ns: rospy.get_param(ns)}
        except Exception as e:  # noqa: BLE001
            errors.append('rosparam dump of %s: %s' % (ns, e))
            return None

    # ---- software and devices ---------------------------------------------------------
    def _refresh_software(self, rescan_packages=False):
        """Current software/devices document; published on ~software when it
        changed. The packages (git calls) are only rescanned when asked."""
        if rescan_packages or self._packages is None:
            self._packages = self._package_infos()
        if self.ouster_enabled and self._ouster_device is None:
            text = self._ouster_from_service(wait=0.2)[0]  # quick: the driver may not be up yet
            try:
                self._ouster_device = ouster_identity(find_keys(json.loads(text), OUSTER_SUMMARY_KEYS))
            except (TypeError, ValueError):
                pass  # not available (yet); a recording start reports why
        devices = self._devices()
        sdks = sdk_versions(devices)
        doc = {'toolchain': toolchain_line(self._packages, sdks, devices), 'packages': self._packages,
               'sdks': sdks, 'devices': devices}
        if doc != self._software:
            if self._software is None or doc['toolchain'] != self._software['toolchain']:
                rospy.loginfo('[session_metadata] toolchain: ' + doc['toolchain'])
            self._software = doc
            self._software_pub.publish(String(data=json.dumps(sanitize(doc))))
        return doc

    def _package_infos(self):
        """package_info() of each ~software_packages entry as ROS resolves it now,
        then test_utils, which is not a ROS package (~test_utils_path)."""
        out = {name: package_info(name, timeout=self.cmd_timeout) for name in self.software_packages}
        if self.test_utils_path:
            out['test_utils'] = package_info('test_utils', self.test_utils_path, self.cmd_timeout)
        return out

    def _devices(self):
        """The rig's cameras (the ~device params each camera node of
        ~camera_time_domain_topics sets at init; all None until it did), the
        Ouster (from its metadata) and the GNSS receiver (static ~gnss_receiver)."""
        devices = {}
        for topic in self.time_domain_topics:
            ns = topic.rsplit('/', 1)[0]
            if ns:
                values = rospy.get_param(ns + '/device', None)
                devices[ns.rsplit('/', 1)[-1]] = device_entry(values if isinstance(values, dict) else None,
                                                              ns + '/device')
        if self.ouster_enabled:
            devices['ouster'] = device_entry(self._ouster_device, 'ouster metadata (%s)' % self.ouster_service)
        if self.gnss_receiver:
            devices['gnss'] = device_entry(self.gnss_receiver, 'static: ~gnss_receiver launch parameter')
        return devices

    # ---- tf_static -----------------------------------------------------------------
    def _save_tf_static(self, errors, wait=False):
        version, transforms = self.tf.snapshot()
        deadline = time.monotonic() + (self.tf_static_wait if wait else 0.0)
        while not transforms and time.monotonic() < deadline and not rospy.is_shutdown():
            time.sleep(0.1)
            version, transforms = self.tf.snapshot()
        status = 'ok' if transforms else 'no_transforms_received'
        if not transforms:
            errors.append('no static transform received on %s' % self.tf.topic)
        doc = {'format_version': FORMAT_VERSION, 'session_name': self.session_name,
               'written_wall_time': wall_iso(time.time()), 'source_topic': self.tf.topic,
               'status': status, 'transforms': transforms}
        written = self._write(TF_STATIC, dump_yaml(doc), errors)
        if written:
            self._tf_written_version = version
        return {'status': status, 'count': len(transforms), 'file': TF_STATIC if written else None}

    # ---- Ouster metadata --------------------------------------------------------------
    def _save_ouster_metadata(self, errors):
        out = {'service': self.ouster_service}
        text, source, err = self._ouster_from_service()
        if text is None:
            out['service_error'] = err
            path = self._ouster_fallback_file()
            if path:
                out['fallback_file'] = path
                try:
                    with open(path) as f:
                        text = f.read()
                    source = 'file'
                    out['file_mtime'] = wall_iso(os.path.getmtime(path))
                except OSError as e:
                    out['fallback_error'] = str(e)
        if text is None:
            out['status'] = 'unavailable'
            errors.append('ouster metadata unavailable: %s%s' % (
                err, ('; fallback %s: %s' % (out['fallback_file'], out.get('fallback_error')))
                if 'fallback_file' in out else ''))
            return out
        out['source'] = source
        data = text.encode('utf-8')
        out['sha256'] = hashlib.sha256(data).hexdigest()
        out['bytes'] = len(data)
        try:
            out['summary'] = find_keys(json.loads(text), OUSTER_SUMMARY_KEYS)
            self._ouster_device = ouster_identity(out['summary'])
        except ValueError as e:
            errors.append('ouster metadata is not valid JSON: %s' % e)
        written = self._write(OUSTER_METADATA, data, errors)
        out['status'] = 'ok' if written else 'deferred'
        if written:
            self._ouster_saved_sha = out['sha256']
        return out

    def _ouster_from_service(self, wait=None):
        try:
            rospy.wait_for_service(self.ouster_service, timeout=wait or self.ouster_service_timeout)
        except rospy.ROSException:
            return None, None, 'service %s not available' % self.ouster_service
        try:
            proxy = rospy.ServiceProxy(self.ouster_service, get_metadata_srv_class())
        except Exception as e:  # noqa: BLE001
            return None, None, 'service proxy: %s' % e
        ok, res = call_with_timeout(proxy, self.ouster_service_timeout)
        if not ok:
            msg = str(res)
            if isinstance(res, rospy.ServiceException) and 'responded with an error' in msg:
                msg = 'driver has no metadata cached (%s)' % msg
            return None, None, 'service %s: %s' % (self.ouster_service, msg)
        if not res.metadata:
            return None, None, 'service %s returned empty metadata' % self.ouster_service
        return res.metadata, 'service', None

    def _ouster_fallback_file(self):
        p = self.ouster_metadata_file
        if not p:
            return None
        if p != 'auto':
            return p
        try:
            meta = rospy.get_param(self.ouster_node + '/metadata', '')
            host = rospy.get_param(self.ouster_node + '/sensor_hostname', '')
        except Exception:  # noqa: BLE001
            return None
        ros_home = os.environ.get('ROS_HOME') or os.path.join(os.path.expanduser('~'), '.ros')
        return driver_metadata_file(meta, host, ros_home)

    # ---- recording OFF / shutdown -------------------------------------------------------
    def _close_interval(self, t, reason, mono):
        """duration_s from CLOCK_MONOTONIC when this process saw the start, so a
        step of the wall clock during the recording does not change it."""
        if self._intervals and self._intervals[-1].get('end_unix') is None \
                and self._intervals[-1].get('end_reason') is None:
            i = self._intervals[-1]
            i['end_wall_time'] = wall_iso(t)
            i['end_unix'] = unix_ms(t)
            if self._open_start_mono is not None:
                i['duration_s'] = round(mono - self._open_start_mono, 3)
            else:  # started before a respawn of this node
                i['duration_s'] = round(t - float(i['start_unix']), 3)
            i['end_reason'] = reason
        self._open_start_mono = None

    def _on_stop(self, t, mono):
        self._close_interval(t, 'recording_off', mono)
        errors = []
        if self.ouster_enabled and self._ouster_saved_sha is None:
            self._save_ouster_metadata(errors)  # e.g. the driver came up during the recording
        if self.tf.snapshot()[0] != self._tf_written_version:
            self._save_tf_static(errors)        # new static transforms since the start
        self._write_summary('recording_off', self.summary_quiet, self.summary_max_wait, errors)

    def _on_final(self, t, mono):
        self._close_interval(t, 'node_shutdown', mono)
        if self._intervals:
            self._write_summary('node_shutdown', self.shutdown_quiet, self.shutdown_max_wait, [])
        if self._pending:
            self._flush_pending()
            if self._pending:
                rospy.logwarn('[session_metadata] shutdown: %d file(s) could not be written: %s'
                              % (len(self._pending), ', '.join(sorted(self._pending))))

    def _write_summary(self, reason, quiet_s, max_s, errors):
        ok, why = self._storage_ready()
        if not ok:
            errors.append('summary: %s' % why)
            doc = self._summary_doc(reason, None, None, errors)
            self._write(SESSION_SUMMARY, dump_yaml(doc), None)
            return
        quiet, waited = wait_quiet(self.output_path, quiet_s, max_s,
                                   abort=lambda: not self._events.empty())
        try:
            scan = scan_session(self.output_path)
        except Exception as e:  # noqa: BLE001
            scan = None
            errors.append('scanning %s: %s' % (self.output_path, e))
        doc = self._summary_doc(reason, scan, {'waited_s': round(waited, 2), 'quiet': quiet}, errors)
        written = self._write(SESSION_SUMMARY, dump_yaml(doc), None)
        if written and scan is not None:
            tot = scan['totals']
            level = rospy.logwarn if (tot['zero_byte_files'] or errors) else rospy.loginfo
            level('[session_metadata] %s written (%s): %d files, %.2f GiB, %d zero-byte%s'
                  % (SESSION_SUMMARY, reason, tot['files'], tot['gib'], tot['zero_byte_files'],
                     (', ' + '; '.join(errors)) if errors else ''))

    def _summary_doc(self, reason, scan, settle, errors):
        closed = [i for i in self._intervals if i.get('end_unix') is not None]
        end = max(closed, key=lambda i: i['end_unix']) if closed else None
        doc = {
            'toolchain': self._software['toolchain'] if self._software else None,
            'format_version': FORMAT_VERSION,
            'session_name': self.session_name,
            'output_path': self.output_path,
            'written_wall_time': wall_iso(time.time()),
            'written_reason': reason,
            'final': reason == 'node_shutdown',
            'end_wall_time': end['end_wall_time'] if end else None,
            'end_unix': end['end_unix'] if end else None,
            'recording_intervals': self._intervals,
            'total_recording_s': round(sum(i['duration_s'] for i in closed if i.get('duration_s')), 3),
        }
        if scan is not None:
            doc['totals'] = scan['totals']
            doc['folders'] = scan['folders']
            doc['top_level_files'] = scan['top_level_files']
        doc['storage'] = disk_usage(self.output_path)
        if settle is not None:
            doc['settle'] = settle
        doc['errors'] = errors
        return doc


def main():
    rospy.init_node('session_metadata')
    rospy.loginfo('[session_metadata] ' + version_line('multispectral_acquire'))
    SessionMetadataNode()
    rospy.spin()


if __name__ == '__main__':
    main()
