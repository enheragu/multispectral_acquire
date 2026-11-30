#!/usr/bin/env python3
"""Tests of scripts/storage_monitor_node.py.

Storage states on real mounts of the test container (run_docker.sh):
  TEST_DISK_OK    tmpfs (64 MB)          -> OK, LOW_SPACE via threshold, ENOSPC
  TEST_DISK_RO    read-only bind mount   -> READ_ONLY
  TEST_DISK_NONE  plain folder           -> NO_DISK (the unmounted-disk case)
plus a fake mountinfo for the autofs stub, the hung-probe timeout and the
node's latched topics.
"""
import json
import os
import shutil
import signal
import tempfile
import threading
import time
import unittest

import ros_test_utils as rtu

sm = rtu.load_script('storage_monitor_node')
HAVE_OK = rtu.is_mount(rtu.DISK_OK)
HAVE_RO = rtu.is_mount(rtu.DISK_RO)
HAVE_NONE = os.path.isdir(rtu.DISK_NONE) and not rtu.is_mount(rtu.DISK_NONE)


def probe(root, mp, low=0.0, min_free=0.0, **kw):
    return sm.probe_storage(root, mp, low, min_free, '.storage_probe_test', **kw)


class TestProbe(unittest.TestCase):

    @unittest.skipUnless(HAVE_OK, 'tmpfs test mount missing')
    def test_ok_and_probe_file_removed(self):
        root = rtu.scratch(rtu.DISK_OK, 'images_eeha_')
        i = probe(root, rtu.DISK_OK)
        self.assertEqual((i['status'], i['writable']), (sm.OK, True), i)
        self.assertEqual(i['fstype'], 'tmpfs')
        self.assertGreater(i['total_gb'], 0)
        self.assertGreater(i['free_gb'], 0)
        self.assertIsNotNone(i['last_probe_ms'])
        self.assertEqual(os.listdir(root), [])
        json.dumps(i)  # storage_info must be JSON serialisable

    @unittest.skipUnless(HAVE_OK, 'tmpfs test mount missing')
    def test_dataset_root_not_created_yet_is_ok(self):
        i = probe(os.path.join(rtu.DISK_OK, 'not_yet_created'), rtu.DISK_OK)
        self.assertEqual(i['status'], sm.OK, i)
        self.assertFalse(i['dataset_root_exists'])
        self.assertFalse(os.path.exists(os.path.join(rtu.DISK_OK, 'not_yet_created')))

    @unittest.skipUnless(HAVE_OK, 'tmpfs test mount missing')
    def test_low_space_threshold_and_minimum(self):
        root = rtu.scratch(rtu.DISK_OK, 'images_eeha_')
        i = probe(root, rtu.DISK_OK, low=1000.0)
        self.assertEqual((i['status'], i['writable']), (sm.LOW_SPACE, True), i)
        i = probe(root, rtu.DISK_OK, low=1000.0, min_free=500.0)
        self.assertEqual((i['status'], i['writable']), (sm.LOW_SPACE, False), i)
        self.assertIn('writes stopped', i['detail'])

    @unittest.skipUnless(HAVE_OK, 'tmpfs test mount missing')
    def test_full_disk_write_probe(self):
        root = rtu.scratch(rtu.DISK_OK, 'images_eeha_')
        filler = os.path.join(root, 'filler')
        try:
            # unbuffered: a buffered file would raise ENOSPC again on close
            fd = os.open(filler, os.O_WRONLY | os.O_CREAT, 0o644)
            try:
                while True:
                    os.write(fd, b'\0' * 2**16)
            except OSError:
                pass
            finally:
                os.close(fd)
            i = probe(root, rtu.DISK_OK)
            self.assertEqual((i['status'], i['writable']), (sm.LOW_SPACE, False), i)
            self.assertIn('No space left', i['detail'])
            self.assertEqual(os.listdir(root), ['filler'])
        finally:
            try:
                os.remove(filler)
            except OSError:
                pass

    @unittest.skipUnless(HAVE_NONE, 'plain test folder missing')
    def test_no_disk_even_with_stale_dataset_folder(self):
        # A missing disk leaves the mount point as a plain folder of /, possibly
        # with an images_eeha created there by an earlier mkdir -p.
        root = rtu.scratch(rtu.DISK_NONE, 'images_eeha_')
        i = probe(root, rtu.DISK_NONE)
        self.assertEqual((i['status'], i['writable']), (sm.NO_DISK, False), i)
        self.assertEqual(os.listdir(root), [], 'probe wrote on the root filesystem')
        i = probe(os.path.join(rtu.DISK_NONE, 'absent'), rtu.DISK_NONE)
        self.assertEqual(i['status'], sm.NO_DISK)

    @unittest.skipUnless(HAVE_RO, 'read-only test mount missing')
    def test_read_only(self):
        i = probe(rtu.DISK_RO, rtu.DISK_RO)
        self.assertEqual((i['status'], i['writable']), (sm.READ_ONLY, False), i)
        self.assertTrue(i['read_only'])

    @unittest.skipUnless(HAVE_OK, 'tmpfs test mount missing')
    def test_dataset_root_outside_mount_is_error(self):
        i = probe(tempfile.gettempdir(), rtu.DISK_OK)
        self.assertEqual((i['status'], i['writable']), (sm.ERROR, False), i)
        self.assertIn('not below', i['detail'])

    @unittest.skipUnless(HAVE_NONE, 'plain test folder missing')
    def test_autofs_stub_is_no_disk(self):
        d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, d, True)
        mi = os.path.join(d, 'mountinfo')
        mp = os.path.realpath(rtu.DISK_NONE)
        with open(mi, 'w') as f:
            f.write('22 1 0:20 / / rw,relatime - overlay overlay rw\n')
            f.write('40 22 0:35 / %s rw,relatime shared:20 - autofs systemd-1 rw,fd=37\n' % mp)
        i = probe(rtu.DISK_NONE, rtu.DISK_NONE, mountinfo=mi)
        self.assertEqual(i['status'], sm.NO_DISK, i)
        self.assertIn('autofs', i['detail'])
        # autofs with the real filesystem mounted on top of it is fine
        with open(mi, 'a') as f:
            f.write('41 40 8:17 / %s rw,relatime - ext4 /dev/sdb1 rw\n' % mp)
        self.assertEqual(sm.top_mount(mp, mi)['fstype'], 'ext4')

    def test_mountinfo_escapes(self):
        d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, d, True)
        mi = os.path.join(d, 'mountinfo')
        with open(mi, 'w') as f:
            f.write('41 22 8:17 / /media/my\\040disk rw,relatime - ext4 /dev/sdb1 rw\n')
        self.assertEqual(sm.top_mount('/media/my disk', mi),
                         {'fstype': 'ext4', 'source': '/dev/sdb1', 'options': ['rw', 'relatime']})
        self.assertIsNone(sm.top_mount('/media/other', mi))


class TestStateMachine(unittest.TestCase):

    def make(self, probe_fn, timeout=1.0, low=10.0, hyst=1.0, change_log_interval=0.0):
        self.published = []
        self.logs = []
        return sm.StorageMonitor(probe_fn, timeout, low, hyst,
                                 lambda info, changed: self.published.append((info['status'], changed)),
                                 lambda lvl, msg: self.logs.append((lvl, msg)),
                                 change_log_interval=change_log_interval)

    def test_hung_probe_reported_and_not_stacked(self):
        release = threading.Event()
        calls = []

        def slow(threshold):
            calls.append(threshold)
            release.wait(10)
            return {'status': sm.OK, 'writable': True, 'detail': ''}
        m = self.make(slow, timeout=0.2)
        i = m.step()
        self.assertEqual((i['status'], i['writable'], i['probe_hung']), (sm.ERROR, False, True))
        m.step()
        self.assertEqual(len(calls), 1, 'a second probe was started while the first hangs')
        release.set()
        time.sleep(0.1)
        i = m.step()
        self.assertEqual(i['status'], sm.OK)
        self.assertEqual(len(calls), 2)
        self.assertEqual(self.published, [(sm.ERROR, True), (sm.ERROR, False), (sm.OK, True)])
        self.assertEqual(self.logs[0][0], 'warn')
        self.assertIn('blocked', self.logs[0][1])

    def test_low_space_hysteresis(self):
        free = [12.0, 9.5, 10.5, 11.2, 10.5]

        def fake(threshold):
            f = free.pop(0)
            st = sm.LOW_SPACE if f < threshold else sm.OK
            return {'status': st, 'writable': True, 'detail': '%.1f' % f}
        m = self.make(fake)
        states = [m.step()['status'] for _ in range(5)]
        # 10.5 GB stays LOW_SPACE (needs > 10 + 1 to leave), 11.2 leaves, 10.5 is OK again
        self.assertEqual(states, [sm.OK, sm.LOW_SPACE, sm.LOW_SPACE, sm.OK, sm.OK])

    def test_change_logs_rate_limited(self):
        seq = [sm.OK, sm.ERROR, sm.OK, sm.ERROR, sm.OK]
        m = self.make(lambda t: {'status': seq.pop(0), 'writable': True, 'detail': ''},
                      change_log_interval=60.0)
        for _ in range(5):
            m.step()
        self.assertEqual(len(self.logs), 1)          # START -> OK only
        self.assertEqual(sum(1 for _, c in self.published if c), 5)  # every change still published

    def test_state_after_suppressed_changes_is_logged(self):
        seq = [sm.OK, sm.ERROR, sm.ERROR]
        m = self.make(lambda t: {'status': seq.pop(0), 'writable': True, 'detail': 'x'},
                      change_log_interval=0.3)
        m.step()
        m.step()                                     # OK -> ERROR within the interval: not logged
        self.assertEqual(len(self.logs), 1)
        time.sleep(0.35)
        m.step()                                     # no change, but the ERROR state is reported now
        self.assertEqual(len(self.logs), 2)
        self.assertEqual(self.logs[1][0], 'warn')
        self.assertIn('storage now ERROR', self.logs[1][1])
        self.assertIn('1 earlier change(s) not logged', self.logs[1][1])


@unittest.skipUnless(HAVE_OK and HAVE_NONE, 'test mounts missing')
class TestNode(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rtu.init_test_node()
        import rospy
        from std_msgs.msg import Bool, String
        cls.rospy, cls.Bool, cls.String = rospy, Bool, String

    def run_node(self, ns, root, mp, **params):
        # the test disk is 64 MB: thresholds 0 unless a test sets them
        p = {'dataset_root': root, 'mount_point': mp, 'period': 0.3, 'low_space_gb': 0.0, 'min_free_gb': 0.0}
        p.update(params)
        node = rtu.NodeProcess('storage_monitor_node.py', 'storage_monitor', ns, p)
        self.addCleanup(node.stop, signal.SIGKILL, 5)
        base = '/%s/storage_monitor/' % ns
        try:
            status = self.rospy.wait_for_message(base + 'storage_status', self.String, 15).data
            writable = self.rospy.wait_for_message(base + 'disk_writable', self.Bool, 5).data
            info = json.loads(self.rospy.wait_for_message(base + 'storage_info', self.String, 5).data)
        except Exception:
            print(node.log())
            raise
        return node, status, writable, info

    def test_topics_ok_low_space_no_disk_read_only(self):
        root = rtu.scratch(rtu.DISK_OK, 'images_eeha_')
        node, status, writable, info = self.run_node('rigS1', root, rtu.DISK_OK)
        self.assertEqual((status, writable), ('OK', True))
        for key in ('free_gb', 'total_gb', 'mount', 'last_probe_ms', 'status', 'writable'):
            self.assertIn(key, info)
        self.assertEqual(info['mount'], rtu.DISK_OK)
        # heartbeat: storage_info is republished after every probe
        t1 = info['probe_unix_time']
        time.sleep(1.0)
        info2 = json.loads(self.rospy.wait_for_message('/rigS1/storage_monitor/storage_info',
                                                       self.String, 5).data)
        self.assertGreater(info2['probe_unix_time'], t1)
        self.assertEqual(node.stop(signal.SIGINT), 0)
        self.assertRegex(node.log(), r'\[storage_monitor\] multiespectral_acquire \S+ \(.+\)\n')

        _, status, writable, _ = self.run_node('rigS2', root, rtu.DISK_OK, low_space_gb=1000.0)
        self.assertEqual((status, writable), ('LOW_SPACE', True))
        _, status, writable, info = self.run_node('rigS3', rtu.scratch(rtu.DISK_NONE, 'x_'), rtu.DISK_NONE)
        self.assertEqual((status, writable), ('NO_DISK', False))
        if HAVE_RO:
            _, status, writable, _ = self.run_node('rigS4', rtu.DISK_RO, rtu.DISK_RO)
            self.assertEqual((status, writable), ('READ_ONLY', False))

    def test_state_change_is_published(self):
        """Disk fills up while running: OK -> LOW_SPACE(not writable) -> OK."""
        root = rtu.scratch(rtu.DISK_OK, 'images_eeha_')
        st = os.statvfs(rtu.DISK_OK)
        free_gb = st.f_bavail * st.f_frsize / 2**30
        # min_free just below the current free space: filling ~16 MB crosses it
        min_free = free_gb - 0.01
        node, status, writable, _ = self.run_node('rigS5', root, rtu.DISK_OK, min_free_gb=min_free)
        self.assertEqual((status, writable), ('OK', True))
        filler = os.path.join(root, 'filler')
        try:
            with open(filler, 'wb') as f:
                f.write(b'\0' * 16 * 2**20)
            rtu.wait_for(lambda: self.rospy.wait_for_message(
                '/rigS5/storage_monitor/disk_writable', self.Bool, 5).data is False, 10,
                what='disk_writable false')
            self.assertEqual(self.rospy.wait_for_message('/rigS5/storage_monitor/storage_status',
                                                         self.String, 5).data, 'LOW_SPACE')
        finally:
            os.remove(filler)
        rtu.wait_for(lambda: self.rospy.wait_for_message(
            '/rigS5/storage_monitor/disk_writable', self.Bool, 5).data is True, 10, what='writable again')
        self.assertIn('LOW_SPACE', node.log())


if __name__ == '__main__':
    unittest.main(verbosity=2)
