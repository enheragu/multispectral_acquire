#!/usr/bin/env python3
"""Dataset disk health monitor (ROS1).

Every ~period seconds it checks that the dataset root really is on the data
disk and accepts writes, and publishes (all latched, in the node's private
namespace):

  ~disk_writable   std_msgs/Bool    false = do not write dataset files now
  ~storage_status  std_msgs/String  OK | LOW_SPACE | NO_DISK | READ_ONLY | ERROR
  ~storage_info    std_msgs/String  JSON with free_gb, total_gb, mount, last_probe_ms, ...

disk_writable/storage_status are published on start and whenever they change;
storage_info after every probe (its probe_unix_time doubles as a heartbeat).
See README_session_services.md for the consumer contract.

Why a real write: a missing disk leaves the mount point as a plain folder of
the root filesystem (or as an autofs stub), so only the mount table plus a real
write+fsync tell a usable disk from "files silently going to /". The probe runs
in its own thread with a timeout: I/O on a dying USB disk can block for a long
time, and a probe that hangs is reported as ERROR instead of freezing the node.
"""
import errno
import json
import os
import socket
import threading
import time

from multiespectral_acquire.storage import top_mount
from multiespectral_acquire.version_info import version_line

try:  # the probe stays importable without ROS (unit tests)
    import rospy
    from std_msgs.msg import Bool, String
except ImportError:  # pragma: no cover
    rospy = None

OK = 'OK'
LOW_SPACE = 'LOW_SPACE'
NO_DISK = 'NO_DISK'
READ_ONLY = 'READ_ONLY'
ERROR = 'ERROR'
GIB = float(2**30)

_NO_DISK_ERRNOS = (errno.ENODEV, errno.ENXIO, errno.ENOENT, errno.ENOTCONN)
_FULL_ERRNOS = (errno.ENOSPC, errno.EDQUOT)


def _under(path, root):
    return path == root or path.startswith(root.rstrip('/') + '/')


def probe_storage(dataset_root, mount_point, low_space_gb, min_free_gb, probe_name,
                  mountinfo='/proc/self/mountinfo'):
    """One probe. Never raises; returns the storage_info dict (status, writable, ...).

    Order of the checks:
      1. a real filesystem is mounted on mount_point (not missing, not only autofs)
         -> NO_DISK
      2. dataset_root resolves below mount_point, on the same filesystem -> ERROR
      3. mounted read-only (mount flags / statvfs)                       -> READ_ONLY
      4. write + fsync + delete of a small file in dataset_root (or in
         mount_point while dataset_root does not exist yet)              -> errno based
      5. free space < min_free_gb -> LOW_SPACE and not writable;
         free space < low_space_gb -> LOW_SPACE, still writable
    """
    t0 = time.monotonic()
    mp = os.path.realpath(mount_point)
    root = os.path.realpath(dataset_root)
    info = {'status': ERROR, 'writable': False, 'detail': '',
            'dataset_root': dataset_root, 'mount': mount_point,
            'free_gb': None, 'total_gb': None, 'used_pct': None,
            'mount_source': None, 'fstype': None, 'read_only': None,
            'dataset_root_exists': None, 'low_space_gb': low_space_gb, 'min_free_gb': min_free_gb,
            'probe_unix_time': round(time.time(), 3), 'last_probe_ms': None,
            'probe_hung': False, 'host': socket.gethostname()}

    def done(status, writable, detail):
        info['status'], info['writable'], info['detail'] = status, writable, detail
        info['last_probe_ms'] = round((time.monotonic() - t0) * 1000.0, 1)
        return info

    try:
        # Touch the dataset root first: on an automount this mounts the disk.
        try:
            os.stat(root)
            info['dataset_root_exists'] = True
        except FileNotFoundError:
            info['dataset_root_exists'] = False
        except OSError as e:
            if e.errno in _NO_DISK_ERRNOS:
                return done(NO_DISK, False, 'data disk not reachable: %s' % e)
            return done(ERROR, False, 'stat %s: %s' % (root, e))

        try:
            m = top_mount(mp, mountinfo)
        except OSError as e:
            return done(ERROR, False, 'cannot read the mount table: %s' % e)
        info['ismount'] = os.path.ismount(mp)  # diagnostic only: misses same-fs bind mounts
        if m is None:
            return done(NO_DISK, False, 'nothing mounted on %s' % mp)
        info['mount_source'], info['fstype'] = m['source'], m['fstype']
        if m['fstype'] == 'autofs':
            return done(NO_DISK, False, 'only the autofs stub is mounted on %s (device absent)' % mp)

        if not _under(root, mp):
            return done(ERROR, False, 'dataset root %s is not below the data disk %s' % (root, mp))
        probe_dir = root if info['dataset_root_exists'] else mp
        if info['dataset_root_exists'] and os.stat(root).st_dev != os.stat(mp).st_dev:
            return done(ERROR, False, 'dataset root %s is on another filesystem than %s' % (root, mp))

        st = os.statvfs(probe_dir)
        total = st.f_blocks * st.f_frsize
        free = st.f_bavail * st.f_frsize
        info['total_gb'] = round(total / GIB, 3)
        info['free_gb'] = round(free / GIB, 3)
        info['used_pct'] = round(100.0 * (total - st.f_bfree * st.f_frsize) / total, 1) if total else None
        read_only = bool(st.f_flag & os.ST_RDONLY) or 'ro' in m['options']
        info['read_only'] = read_only
        if read_only:
            return done(READ_ONLY, False, '%s is mounted read-only' % mp)

        path = os.path.join(probe_dir, probe_name)
        try:
            fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o644)
            try:
                os.write(fd, ('storage probe %s %.3f\n' % (info['host'], time.time())).encode())
                os.fsync(fd)
            finally:
                os.close(fd)
            os.unlink(path)
        except OSError as e:
            try:
                os.unlink(path)
            except OSError:
                pass
            if e.errno == errno.EROFS:
                info['read_only'] = True
                return done(READ_ONLY, False, 'write probe: %s' % e)
            if e.errno in _FULL_ERRNOS:
                return done(LOW_SPACE, False, 'write probe: %s' % e)
            if e.errno in _NO_DISK_ERRNOS:
                return done(NO_DISK, False, 'write probe: %s' % e)
            return done(ERROR, False, 'write probe: %s' % e)

        free_gb = free / GIB
        if free_gb < min_free_gb:
            return done(LOW_SPACE, False, '%.2f GB free, below the %.2f GB minimum: writes stopped'
                        % (free_gb, min_free_gb))
        if free_gb < low_space_gb:
            return done(LOW_SPACE, True, '%.2f GB free, below %.2f GB' % (free_gb, low_space_gb))
        return done(OK, True, '')
    except Exception as e:  # noqa: BLE001
        return done(ERROR, False, 'probe failed: %s' % e)


class StorageMonitor(object):
    """Runs probes off the caller's thread with a timeout and turns them into a
    state: LOW_SPACE hysteresis, hung-probe detection, rate-limited logging.
    ROS-free; `publish(info, changed)` and `log(level, msg)` are injected."""

    def __init__(self, probe, timeout, low_space_gb, hysteresis_gb, publish, log,
                 change_log_interval=10.0, reminder_interval=60.0):
        self._probe = probe                  # probe(low_space_gb) -> info
        self.timeout = timeout
        self.low_space_gb = low_space_gb
        self.hysteresis_gb = hysteresis_gb
        self._publish = publish
        self._log = log
        self.change_log_interval = change_log_interval
        self.reminder_interval = reminder_interval
        self.status = None
        self.writable = None
        self._inflight = None
        self._inflight_start = 0.0
        self._last_change_log = -1e9
        self._suppressed = 0
        self._last_reminder = time.monotonic()
        self._last_info = {}

    def _threshold(self):
        # Leave LOW_SPACE only once the free space is clearly above the threshold.
        return self.low_space_gb + (self.hysteresis_gb if self.status == LOW_SPACE else 0.0)

    def step(self):
        """One probe cycle; returns the info dict that was published."""
        now = time.monotonic()
        if self._inflight is not None and self._inflight.is_alive():
            # The previous probe never returned: do not stack another one.
            info = self._hung_info(now - self._inflight_start)
        else:
            box = {}
            threshold = self._threshold()
            t = threading.Thread(target=lambda: box.update(info=self._probe(threshold)),
                                 name='storage_probe', daemon=True)
            self._inflight, self._inflight_start = t, now
            t.start()
            t.join(self.timeout)
            if t.is_alive():
                info = self._hung_info(time.monotonic() - now)
            else:
                self._inflight = None
                info = box.get('info') or self._hung_info(0.0, 'probe thread died')
        self._apply(info)
        return info

    def _hung_info(self, elapsed, detail=None):
        # Same keys as a normal probe; free/total/mount are the last known values.
        info = dict(self._last_info)
        info.update({'status': ERROR, 'writable': False,
                     'detail': detail or 'storage probe blocked for %.1f s (disk I/O stalled?)' % elapsed,
                     'probe_unix_time': round(time.time(), 3),
                     'last_probe_ms': round(elapsed * 1000.0, 1), 'probe_hung': True})
        return info

    def _apply(self, info):
        if not info.get('probe_hung'):
            self._last_info = info
        changed = (info['status'], info['writable']) != (self.status, self.writable)
        old = self.status
        self.status, self.writable = info['status'], info['writable']
        self._publish(info, changed)
        now = time.monotonic()
        if changed or self._suppressed:
            if now - self._last_change_log >= self.change_log_interval:
                # A change, or the state after changes that were not logged.
                extra = (' (%d earlier change(s) not logged)' % self._suppressed) if self._suppressed else ''
                what = ('%s -> %s' % (old or 'START', info['status'])) if changed else ('now ' + info['status'])
                self._log('info' if info['status'] == OK else 'warn',
                          'storage %s, disk_writable=%s%s%s' % (
                              what, str(info['writable']).lower(),
                              (': ' + info['detail']) if info.get('detail') else '', extra))
                self._last_change_log = now
                self._suppressed = 0
                self._last_reminder = now
            elif changed:
                self._suppressed += 1
        elif info['status'] != OK and now - self._last_reminder >= self.reminder_interval:
            self._log('warn', 'storage still %s, disk_writable=%s: %s' % (
                info['status'], str(info['writable']).lower(), info.get('detail', '')))
            self._last_reminder = now


def main():
    rospy.init_node('storage_monitor')
    rospy.loginfo('[storage_monitor] ' + version_line('multiespectral_acquire'))
    gp = rospy.get_param
    dataset_root = gp('~dataset_root', '/media/administrator/data/images_eeha')
    mount_point = gp('~mount_point', '/media/administrator/data')
    period = max(0.2, float(gp('~period', 5.0)))
    low_space_gb = float(gp('~low_space_gb', 20.0))
    min_free_gb = float(gp('~min_free_gb', 1.0))
    hysteresis_gb = float(gp('~low_space_hysteresis_gb', 1.0))
    timeout = float(gp('~probe_timeout', 10.0))
    probe_name = '.storage_probe_' + rospy.get_name().strip('/').replace('/', '_')

    pub_writable = rospy.Publisher('~disk_writable', Bool, queue_size=1, latch=True)
    pub_status = rospy.Publisher('~storage_status', String, queue_size=1, latch=True)
    pub_info = rospy.Publisher('~storage_info', String, queue_size=1, latch=True)

    def publish(info, changed):
        if changed:
            pub_writable.publish(Bool(data=bool(info['writable'])))
            pub_status.publish(String(data=info['status']))
        pub_info.publish(String(data=json.dumps(info, sort_keys=True)))

    def log(level, msg):
        (rospy.loginfo if level == 'info' else rospy.logwarn)('[storage_monitor] ' + msg)

    monitor = StorageMonitor(
        lambda threshold: probe_storage(dataset_root, mount_point, threshold, min_free_gb, probe_name),
        timeout, low_space_gb, hysteresis_gb, publish, log)
    rospy.loginfo('[storage_monitor] probing %s on %s every %.1f s (LOW_SPACE < %.1f GB, '
                  'not writable < %.1f GB)' % (dataset_root, mount_point, period, low_space_gb, min_free_gb))
    while not rospy.is_shutdown():
        t0 = time.monotonic()
        try:
            monitor.step()
        except Exception as e:  # noqa: BLE001  keep monitoring whatever happens
            rospy.logwarn_throttle(60.0, '[storage_monitor] internal error: %s' % e)
        # Wall-clock wait (rospy.sleep would follow /clock under use_sim_time).
        while not rospy.is_shutdown() and time.monotonic() - t0 < period:
            time.sleep(min(0.2, max(0.0, period - (time.monotonic() - t0))))


if __name__ == '__main__':
    main()
