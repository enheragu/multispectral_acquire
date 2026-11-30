#!/usr/bin/env python3
"""Tests of scripts/session_metadata_node.py.

Unit tests of the helpers, then the node against a private ROS master with
fake publishers (time domains, /tf_static), a fake ouster-ros get_metadata
service, a fake Ouster HTTP API and stubbed system commands.
"""
import errno
import hashlib
import http.server
import json
import os
import shutil
import signal
import subprocess
import tempfile
import threading
import time
import unittest

import yaml

import ros_test_utils as rtu

smn = rtu.load_script('session_metadata_node')

PHC2SYS_JOURNAL = """\
2026-11-27T10:00:01+0100 cpr-gnr107 bash[812]: phc2sys[100.001]: enp1s0 sys offset        12 s2 freq   -2336 delay   1335
2026-11-27T10:00:01+0100 cpr-gnr107 bash[813]: phc2sys[100.101]: enp2s0 sys offset       -40 s2 freq   +1200 delay   1400
2026-11-27T10:00:02+0100 cpr-gnr107 bash[812]: phc2sys[101.001]: enp1s0 sys offset        -4 s2 freq   -2340 delay   1336
2026-11-27T10:00:02+0100 cpr-gnr107 bash[813]: phc2sys[101.101]: enp2s0 sys offset         7 s1 freq   +1190 delay   1401
"""

OUSTER_PTP_JSON = {
    'profile': 'default',
    'port_data_set': {'port_state': 'SLAVE', 'port_identity': 'bc0fa7.fffe.c0ffee-1'},
    'current_data_set': {'offset_from_master': 120, 'mean_path_delay': 4000, 'steps_removed': 1},
    'time_status_np': {'master_offset': 120, 'gm_present': True, 'gm_identity': '001122.fffe.334455'},
}
OUSTER_METADATA = json.dumps({
    'sensor_info': {'prod_line': 'OS-1-64', 'prod_sn': '122201000123', 'build_rev': 'v2.3.0'},
    'config_params': {'lidar_mode': '1024x10', 'udp_profile_lidar': 'LEGACY',
                      'timestamp_mode': 'TIME_FROM_PTP_1588'},
    'beam_intrinsics': {'beam_altitude_angles': [1.0, 2.0]},
}, indent=4)


def load_yaml(path):
    with open(path) as f:
        return yaml.safe_load(f)


# ----------------------------------------------------------------------------
class TestHelpers(unittest.TestCase):

    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix='smn_unit_')
        self.addCleanup(shutil.rmtree, self.dir, True)

    def test_atomic_write_replaces_and_leaves_no_temp(self):
        p = os.path.join(self.dir, 'f.yaml')
        smn.atomic_write_bytes(p, b'one\n')
        ino = os.stat(p).st_ino
        smn.atomic_write_bytes(p, b'two\n')
        with open(p, 'rb') as f:
            self.assertEqual(f.read(), b'two\n')
        self.assertNotEqual(os.stat(p).st_ino, ino, 'not replaced by rename')
        self.assertEqual(oct(os.stat(p).st_mode & 0o777), oct(0o644))
        self.assertEqual(os.listdir(self.dir), ['f.yaml'])

    def test_atomic_write_failure_keeps_old_file(self):
        p = os.path.join(self.dir, 'f.yaml')
        smn.atomic_write_bytes(p, b'good\n')
        real_replace = os.replace

        def broken(*a, **k):
            raise OSError(errno.EIO, 'simulated I/O error')
        os.replace = broken
        try:
            with self.assertRaises(OSError):
                smn.atomic_write_bytes(p, b'never seen\n')
        finally:
            os.replace = real_replace
        with open(p, 'rb') as f:
            self.assertEqual(f.read(), b'good\n')
        self.assertEqual(os.listdir(self.dir), ['f.yaml'], 'temp file left behind')

    def test_parse_phc2sys_latest_per_nic(self):
        nics = smn.parse_phc2sys(PHC2SYS_JOURNAL)
        self.assertEqual(set(nics), {'enp1s0', 'enp2s0'})
        self.assertEqual(nics['enp1s0']['offset_ns'], -4)
        self.assertEqual(nics['enp1s0']['servo_state'], 's2')
        self.assertEqual(nics['enp1s0']['freq_ppb'], -2340)
        self.assertEqual(nics['enp1s0']['delay_ns'], 1336)
        self.assertEqual(nics['enp1s0']['journal_time'], '2026-11-27T10:00:02+0100')
        self.assertEqual(nics['enp2s0']['servo_state'], 's1')
        # `journalctl -o cat` lines (no journal time) parse too
        cat = smn.parse_phc2sys('phc2sys[812.1]: enp1s0 sys offset 4 s2 freq -12 delay 500')
        self.assertEqual(cat['enp1s0']['offset_ns'], 4)
        self.assertIsNone(cat['enp1s0']['journal_time'])
        self.assertEqual(smn.parse_phc2sys('-- No entries --\n'), {})

    def test_find_keys_nested(self):
        f = smn.find_keys(OUSTER_PTP_JSON, ('port_state', 'gm_present', 'master_offset'))
        self.assertEqual(f, {'port_state': 'SLAVE', 'gm_present': True, 'master_offset': 120})

    def test_driver_metadata_file_rules(self):
        # ouster-ros e4bd020 OusterSensor::save_metadata()
        self.assertEqual(smn.driver_metadata_file('', '169.254.252.240', '/root/.ros'),
                         '/root/.ros/169.254.252-metadata.json')
        self.assertEqual(smn.driver_metadata_file('', 'os-122201000123.local', '/h'),
                         '/h/os-122201000123-metadata.json')
        self.assertEqual(smn.driver_metadata_file('', 'sensor', '/h'), '/h/sensor-metadata.json')
        self.assertEqual(smn.driver_metadata_file('/tmp/m.json', 'x.y', '/h'), '/tmp/m.json')
        self.assertEqual(smn.driver_metadata_file('m.json', 'x.y', '/h'), '/h/m.json')
        self.assertIsNone(smn.driver_metadata_file('', '', '/h'))

    def test_software_summary(self):
        pkg = {'version': '1.0.0', 'path': '/ws/src/ma/multispectral_acquire', 'repo': '/ws/src/ma',
               'describe': 'v1.0.0-2-gabc1234-dirty', 'commit': 'abc1234' + '0' * 33, 'commit_short': 'abc1234',
               'branch': 'main', 'dirty': True, 'error': None}
        packages = {'multispectral_acquire': pkg,
                    'temperature_driver': dict(pkg, version='0.1.0', path='/ws/src/ma/temperature_driver'),
                    'husky_manager': dict(pkg, repo='/ws/src/hm', describe='def5678', dirty=False),
                    'robot_localization': {'version': '2.7.4', 'path': '/opt/ros/noetic/share/robot_localization',
                                           'repo': None, 'describe': None, 'commit_short': None, 'error': None},
                    'ouster_ros': {'version': None, 'path': None, 'repo': None, 'error': 'package not found'}}
        devices = {'visible_camera': smn.device_entry({'model': 'Basler acA1600-60gc', 'serial': '123',
                                                       'firmware': 'V1', 'sdk': 'pylon 6.2.0.21487'}, 'p'),
                   'lwir_camera': smn.device_entry(None, '/rig/lwir_camera/device'),
                   'ouster': smn.device_entry(smn.ouster_identity({'prod_line': 'OS-1-64', 'prod_sn': '9',
                                                                   'build_rev': 'v2.1.2'}), 'meta'),
                   'gnss': smn.device_entry({'model': 'Harxon TS100', 'hardware': 'X', 'firmware': 'V3'}, 's')}
        self.assertEqual(devices['lwir_camera'], {'model': None, 'serial': None, 'firmware': None,
                                                  'source': '/rig/lwir_camera/device'})
        self.assertEqual(devices['ouster'], {'model': 'Ouster OS-1-64', 'serial': '9', 'firmware': 'v2.1.2',
                                             'source': 'meta'})
        self.assertEqual(devices['gnss']['hardware'], 'X')
        sdks = smn.sdk_versions(devices)
        self.assertEqual(sdks, {'pylon': '6.2.0.21487', 'spinnaker': None})
        self.assertEqual(smn.toolchain_line(packages, sdks, devices),
                         'multispectral_acquire 1.0.0 (v1.0.0-2-gabc1234-dirty) | husky_manager 1.0.0 (def5678) | '
                         'robot_localization 2.7.4 | ouster_ros (package not found) | pylon 6.2.0.21487 | '
                         'Basler acA1600-60gc FW V1 | lwir_camera FW ? | Ouster OS-1-64 FW v2.1.2 | '
                         'Harxon TS100 FW V3')

    def test_get_metadata_class_matches_ouster_srv(self):
        import genmsg
        import genmsg.gentools
        import genmsg.msg_loader
        ctx = genmsg.MsgContext.create_default()
        # srv/GetMetadata.srv of ouster-ros e4bd020
        spec = genmsg.msg_loader.load_srv_from_string(ctx, '---\nstring metadata\n', 'ouster_ros/GetMetadata')
        genmsg.msg_loader.load_depends(ctx, spec, {})
        cls = smn.get_metadata_srv_class()
        self.assertEqual(cls._type, 'ouster_ros/GetMetadata')
        self.assertEqual(cls._md5sum, genmsg.gentools.compute_md5(ctx, spec))
        self.assertEqual(cls._response_class.__slots__, ['metadata'])

    def _frames(self, folder, idx, exts, zero=()):
        os.makedirs(folder, exist_ok=True)
        for i in idx:
            for e in exts:
                with open(os.path.join(folder, '%07d.%s' % (i, e)), 'wb') as f:
                    if (i, e) not in zero:
                        f.write(b'x' * 10)

    def test_scan_session(self):
        s = os.path.join(self.dir, 'mult_x')
        self._frames(os.path.join(s, 'visible'), range(3, 9), ('png', 'yaml'), zero={(5, 'png')})
        os.remove(os.path.join(s, 'visible', '0000007.yaml'))        # incomplete frame
        self._frames(os.path.join(s, 'gnss'), (4, 6), ('yaml',))
        os.makedirs(os.path.join(s, 'imu'))
        with open(os.path.join(s, 'imu', 'samples.csv'), 'w') as f:
            f.write('t,x\n')
        with open(os.path.join(s, 'visible', '.0000009.png.abc.tmp'), 'w') as f:
            f.write('partial')
        with open(os.path.join(s, 'session_info.yaml'), 'w') as f:
            f.write('a: 1\n')
        r = smn.scan_session(s)
        v = r['folders']['visible']
        self.assertEqual(v['files'], 11)
        self.assertEqual(v['zero_byte_files'], 1)
        self.assertEqual(v['zero_byte_examples'], ['0000005.png'])
        self.assertEqual(v['hidden_files'], 1)
        self.assertEqual(v['extensions'], {'png': 6, 'yaml': 5})
        self.assertEqual((v['frames']['first'], v['frames']['last'], v['frames']['count']), (3, 8, 6))
        self.assertEqual(v['frames']['incomplete'], 1)
        self.assertEqual(v['frames']['incomplete_examples'], [7])
        self.assertEqual(r['folders']['gnss']['frames']['first'], 4)
        self.assertIsNone(r['folders']['imu']['frames'])
        self.assertEqual(r['top_level_files'], {'session_info.yaml': 5})
        self.assertEqual(r['totals']['files'], 11 + 2 + 1 + 1)
        self.assertEqual(r['totals']['zero_byte_files'], 1)
        self.assertEqual(r['totals']['bytes'], 10 * 10 + 10 * 2 + 4 + 5)

    def test_scan_session_counts_calibration_intermediates(self):
        s = os.path.join(self.dir, 'calib_x')
        self._frames(os.path.join(s, 'lwir'), (3, 4), ('npy', 'yaml'))
        for n in ('0000003_15', '0000004_15'):
            for e in ('npy', 'yaml'):
                with open(os.path.join(s, 'lwir', '%s.%s' % (n, e)), 'w') as f:
                    f.write('x')
        v = smn.scan_session(s)['folders']['lwir']
        self.assertEqual((v['frames']['count'], v['frames']['incomplete'], v['intermediates']), (2, 0, 2))
        self.assertEqual(v['extensions'], {'npy': 4, 'yaml': 4})
        self._frames(os.path.join(s, 'visible'), (3, 4), ('npy', 'yaml'))
        self.assertNotIn('intermediates', smn.scan_session(s)['folders']['visible'])

    def test_wait_quiet(self):
        s = os.path.join(self.dir, 'q')
        os.makedirs(os.path.join(s, 'a'))
        stop = threading.Event()

        def writer():
            i = 0
            while not stop.is_set():
                open(os.path.join(s, 'a', '%d' % i), 'w').close()
                i += 1
                time.sleep(0.1)
        t = threading.Thread(target=writer)
        t.start()
        threading.Timer(1.0, stop.set).start()
        quiet, waited = smn.wait_quiet(s, 0.5, 5.0)
        t.join()
        self.assertTrue(quiet)
        self.assertGreaterEqual(waited, 1.4)
        quiet, waited = smn.wait_quiet(s, 10.0, 0.5)
        self.assertFalse(quiet)
        self.assertLess(waited, 1.5)

    @unittest.skipUnless(rtu.is_mount(rtu.DISK_OK) and os.path.isdir(rtu.DISK_NONE), 'test mounts missing')
    def test_check_on_disk(self):
        self.assertTrue(smn.check_on_disk(os.path.join(rtu.DISK_OK, 'a', 'b'), rtu.DISK_OK)[0])
        ok, why = smn.check_on_disk(os.path.join(rtu.DISK_NONE, 'a'), rtu.DISK_NONE)
        self.assertFalse(ok)
        self.assertIn('not mounted', why)
        ok, why = smn.check_on_disk('/tmp/x', rtu.DISK_OK)
        self.assertFalse(ok)
        self.assertIn('not below', why)
        if rtu.is_mount(rtu.DISK_RO):
            ok, why = smn.check_on_disk(os.path.join(rtu.DISK_RO, 'a'), rtu.DISK_RO)
            self.assertFalse(ok)
            self.assertIn('read-only', why)
        self.assertTrue(smn.check_on_disk('/anything', '')[0])


# ----------------------------------------------------------------------------
    def test_interval_duration_ignores_wall_clock_steps(self):
        node = object.__new__(smn.SessionMetadataNode)
        node._intervals = []
        node._open_start_mono = None
        start = 1796000000.0
        node._intervals.append({'start_wall_time': smn.wall_iso(start), 'start_unix': start, 'end_wall_time': None,
                                'end_unix': None, 'duration_s': None, 'end_reason': None})
        node._open_start_mono = 500.0
        node._close_interval(start - 30.0, 'recording_off', 560.0)   # wall clock stepped back 90 s meanwhile
        self.assertEqual(node._intervals[-1]['duration_s'], 60.0)
        node._intervals.append({'start_wall_time': smn.wall_iso(start), 'start_unix': start, 'end_wall_time': None,
                                'end_unix': None, 'duration_s': None, 'end_reason': None})
        node._close_interval(start + 20.0, 'node_shutdown', 900.0)   # started before a respawn: wall time
        self.assertEqual(node._intervals[-1]['duration_s'], 20.0)


class FakeOusterHttp(object):
    def __init__(self, payload):
        body = json.dumps(payload).encode()

        class H(http.server.BaseHTTPRequestHandler):
            def do_GET(self):
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *a):
                pass
        self.server = http.server.HTTPServer(('127.0.0.1', 0), H)
        self.url = 'http://127.0.0.1:%d/api/v1/time/ptp' % self.server.server_port
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self):
        self.server.shutdown()


@unittest.skipUnless(rtu.is_mount(rtu.DISK_OK), 'writable test mount %s missing' % rtu.DISK_OK)
class TestNode(unittest.TestCase):
    """The node end to end. Each test uses its own rig namespace and topics."""

    @classmethod
    def setUpClass(cls):
        rtu.init_test_node()
        import rospy
        from std_msgs.msg import Bool, String
        cls.rospy, cls.Bool, cls.String = rospy, Bool, String
        cls.bindir = tempfile.mkdtemp(prefix='smn_stubs_')
        rtu.make_stub(cls.bindir, 'journalctl', 'cat <<"EOF"\n%sEOF' % PHC2SYS_JOURNAL)
        rtu.make_stub(cls.bindir, 'timedatectl', 'echo yes')
        rtu.make_stub(cls.bindir, 'chronyc', 'printf "Reference ID    : C0A80001 (ntp.local)\\nStratum         : 3\\n"')
        rtu.make_stub(cls.bindir, 'systemctl', 'echo active')
        cls.clock_state = rtu.make_stub(cls.bindir, 'clock_state.sh', 'echo ntp_synced')
        cls.time_state = os.path.join(cls.bindir, 'husky_time_state')
        with open(cls.time_state, 'w') as f:
            f.write('ntp_synced 2026-11-27T09:59:00+01:00\n')
        cls.env = {'PATH': cls.bindir + ':' + os.environ['PATH']}
        cls.http = FakeOusterHttp(OUSTER_PTP_JSON)

    @classmethod
    def tearDownClass(cls):
        cls.http.close()
        shutil.rmtree(cls.bindir, True)

    def setUp(self):
        self.ds = rtu.scratch(rtu.DISK_OK, 'images_eeha_')
        self.pubs = []
        self.procs = []
        self.addCleanup(self._cleanup)

    def _cleanup(self):
        for p in self.procs:
            p.stop(signal.SIGKILL, 5)
        for p in self.pubs:
            p.unregister()

    def pub(self, topic, cls, msg):
        p = self.rospy.Publisher(topic, cls, latch=True, queue_size=1)
        self.pubs.append(p)
        p.publish(msg)
        return p

    def params(self, ns, out, **kw):
        p = {'output_path': out, 'mount_point': rtu.DISK_OK, 'recording_control_topic': 'recording_enabled',
             'clock_state_script': self.clock_state, 'time_state_file': self.time_state,
             'ouster_ptp_url': self.http.url, 'ouster_metadata_service': '/%s_ouster/get_metadata' % ns,
             'ouster_node': '/%s_ouster/os_node' % ns, 'ouster_service_timeout': 1.0,
             'tf_static_topic': '/%s_tf_static' % ns, 'tf_static_wait': 0.5,
             'software_packages': [], 'test_utils_path': '',
             'summary_quiet': 0.5, 'summary_max_wait': 3.0, 'shutdown_quiet': 0.3,
             'shutdown_max_wait': 1.0, 'retry_period': 0.5}
        p.update(kw)
        return p

    def start(self, ns, params, env=None):
        p = rtu.NodeProcess('session_metadata_node.py', 'session_metadata', ns, params,
                            env=dict(self.env, **(env or {})))
        self.procs.append(p)
        rtu.wait_for(lambda: any(n == p.fqn for n in self._nodes()), 15, what='node registration')
        time.sleep(0.5)  # let it connect to the latched publishers
        return p

    def _nodes(self):
        import rosnode
        try:
            return rosnode.get_node_names()
        except Exception:  # noqa: BLE001
            return []

    def wait_doc(self, path, pred, timeout=15.0, proc=None):
        def check():
            if proc is not None and not proc.alive():
                raise AssertionError('node died:\n' + proc.log())
            try:
                d = load_yaml(path)
            except (OSError, yaml.YAMLError):
                return None
            return d if d is not None and pred(d) else None
        try:
            return rtu.wait_for(check, timeout, what=path)
        except AssertionError:
            if proc is not None:
                print(proc.log())
            raise

    def fake_tf_static_publisher(self, topic):
        """A second /tf_static publisher in another process (latched)."""
        msg = ('{transforms: [{header: {frame_id: base_link}, child_frame_id: os_sensor, '
               'transform: {translation: {x: 0.1, y: 0.0, z: 0.5}, rotation: {x: 0, y: 0, z: 0, w: 1}}}]}')
        p = subprocess.Popen(['rostopic', 'pub', '-l', topic, 'tf2_msgs/TFMessage', msg],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.addCleanup(lambda: (p.kill(), p.wait()))
        return p

    def write_frames(self, out, folder, idx, zero=()):
        d = os.path.join(out, folder)
        os.makedirs(d, exist_ok=True)
        for i in idx:
            for ext in ('png', 'yaml'):
                with open(os.path.join(d, '%07d.%s' % (i, ext)), 'wb') as f:
                    if (i, ext) not in zero:
                        f.write(b'data')

    # --------------------------------------------------------------------
    def test_full_session_with_append_and_shutdown(self):
        from geometry_msgs.msg import TransformStamped
        from tf2_msgs.msg import TFMessage
        ns = 'rigA'
        out = os.path.join(self.ds, 'mult_A')
        # time domains, two /tf_static publishers, ouster service
        self.pub('/rigA/visible_camera/time_domain', self.String, self.String('ptp_utc'))
        self.pub('/rigA/lwir_camera/time_domain', self.String, self.String('sw_calibrated'))
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = 'base_link', 'visible_camera'
        t.transform.translation.x = 0.3
        t.transform.rotation.w = 1.0
        self.pub('/rigA_tf_static', TFMessage, TFMessage([t]))
        self.fake_tf_static_publisher('/rigA_tf_static')
        cls = smn.get_metadata_srv_class()
        srv = self.rospy.Service('/rigA_ouster/get_metadata', cls,
                                 lambda req: cls._response_class(metadata=OUSTER_METADATA))
        self.addCleanup(srv.shutdown)
        self.rospy.set_param('/rigA/visible_camera/dataset_name', 'A')
        time.sleep(1.0)  # rostopic pub registers

        node = self.start(ns, self.params(ns, out))
        rec = self.pub('/rigA/recording_enabled', self.Bool, self.Bool(True))

        info_p = os.path.join(out, 'session_info.yaml')
        info = self.wait_doc(info_p, lambda d: len(d['recordings']) == 1, proc=node)
        self.assertEqual(info['session_name'], 'mult_A')
        self.assertEqual(info['capture_mode'], 'normal')
        self.assertNotIn('calibration', info)
        self.assertEqual(info['recording_control_topic'], '/rigA/recording_enabled')
        r0 = info['recordings'][0]
        for key in ('start_wall_time', 'start_unix', 'clock', 'ptp', 'ouster_ptp', 'camera_time_domains',
                    'tf_static', 'ouster_metadata', 'toolchain', 'software', 'devices', 'launch', 'rosparam',
                    'errors', 'storage'):
            self.assertIn(key, r0)
        self.assertEqual(r0['clock']['clock_state'], 'ntp_synced')
        self.assertEqual(r0['clock']['husky_time_state']['state'], 'ntp_synced')
        self.assertIs(r0['clock']['ntp_synchronized'], True)
        self.assertEqual(r0['clock']['chrony_tracking']['Stratum'], '3')
        self.assertEqual(r0['ptp']['phc2sys']['enp1s0']['offset_ns'], -4)
        self.assertEqual(r0['ptp']['phc2sys']['enp2s0']['offset_ns'], 7)
        self.assertEqual(r0['ptp']['units'], {'ptp_phc2sys': 'active', 'ptp_cameras_lidar': 'active'})
        self.assertEqual(r0['ouster_ptp']['port_state'], 'SLAVE')
        self.assertIs(r0['ouster_ptp']['gm_present'], True)
        self.assertEqual(r0['ouster_ptp']['master_offset'], 120)
        self.assertEqual(r0['camera_time_domains'], {'/rigA/visible_camera/time_domain': 'ptp_utc',
                                                     '/rigA/lwir_camera/time_domain': 'sw_calibrated'})
        self.assertEqual(r0['ouster_metadata']['source'], 'service')
        self.assertEqual(r0['ouster_metadata']['summary']['prod_sn'], '122201000123')
        self.assertEqual(r0['ouster_metadata']['sha256'], hashlib.sha256(OUSTER_METADATA.encode()).hexdigest())
        self.assertEqual(r0['tf_static'], {'status': 'ok', 'count': 2, 'file': 'tf_static.yaml'})
        self.assertEqual(r0['rosparam']['/rigA']['visible_camera']['dataset_name'], 'A')
        self.assertEqual(r0['rosparam']['/rigA']['session_metadata']['output_path'], out)
        self.assertEqual(r0['errors'], [])
        # tf_static.yaml: both publishers merged
        tf = load_yaml(os.path.join(out, 'tf_static.yaml'))
        self.assertEqual(tf['status'], 'ok')
        by_child = {x['child']: x for x in tf['transforms']}
        self.assertEqual(set(by_child), {'visible_camera', 'os_sensor'})
        self.assertEqual(by_child['os_sensor']['parent'], 'base_link')
        self.assertAlmostEqual(by_child['os_sensor']['translation']['z'], 0.5)
        self.assertEqual(by_child['visible_camera']['rotation']['w'], 1.0)
        # ouster_metadata.json: exactly what the driver returned
        with open(os.path.join(out, 'ouster_metadata.json')) as f:
            self.assertEqual(f.read(), OUSTER_METADATA)

        # frames written while recording, then OFF
        self.write_frames(out, 'visible', range(0, 5), zero={(2, 'png')})
        self.write_frames(out, 'lwir', range(1, 5))
        os.remove(os.path.join(out, 'lwir', '0000003.yaml'))
        rec.publish(self.Bool(False))
        summ_p = os.path.join(out, 'session_summary.yaml')
        s = self.wait_doc(summ_p, lambda d: len(d['recording_intervals']) == 1, proc=node)
        iv = s['recording_intervals'][0]
        self.assertEqual(iv['end_reason'], 'recording_off')
        self.assertGreater(iv['duration_s'], 0)
        self.assertEqual(s['end_unix'], iv['end_unix'])
        self.assertFalse(s['final'])
        self.assertEqual(s['folders']['visible']['frames']['first'], 0)
        self.assertEqual(s['folders']['visible']['frames']['last'], 4)
        self.assertEqual(s['folders']['visible']['zero_byte_files'], 1)
        self.assertEqual(s['folders']['lwir']['frames']['first'], 1)
        self.assertEqual(s['folders']['lwir']['frames']['incomplete_examples'], [3])
        self.assertEqual(s['totals']['zero_byte_files'], 1)
        self.assertEqual(s['totals']['files'], 10 + 7 + 3)  # + info, tf_static, ouster json
        self.assertTrue(s['settle']['quiet'])

        # OFF -> ON appends, the first entry is unchanged
        rec.publish(self.Bool(True))
        info2 = self.wait_doc(info_p, lambda d: len(d['recordings']) == 2, proc=node)
        self.assertEqual(info2['recordings'][0], info['recordings'][0])
        self.assertEqual(info2['recordings'][1]['index'], 1)
        self.assertIs(info2['recordings'][1]['previous_state'], False)
        self.write_frames(out, 'visible', range(5, 8))
        rec.publish(self.Bool(False))
        s = self.wait_doc(summ_p, lambda d: len(d['recording_intervals']) == 2, proc=node)
        self.assertEqual(s['folders']['visible']['frames']['last'], 7)
        self.assertEqual([i['end_reason'] for i in s['recording_intervals']], ['recording_off'] * 2)

        # clean shutdown writes the final summary
        self.assertEqual(node.stop(signal.SIGINT), 0, node.log())
        s = load_yaml(summ_p)
        self.assertTrue(s['final'])
        self.assertEqual(s['written_reason'], 'node_shutdown')
        self.assertEqual(sorted(os.listdir(out)), ['lwir', 'ouster_metadata.json', 'session_info.yaml',
                                                   'session_summary.yaml', 'tf_static.yaml', 'visible'],
                         'temp files left behind')

    def test_missing_sources_are_recorded_not_fatal(self):
        """No /tf_static, no Ouster service/API, no clock script, no system tools."""
        ns = 'rigB'
        out = os.path.join(self.ds, 'mult_B')
        params = self.params(ns, out, clock_state_script='/nonexistent/clock_state.sh',
                             time_state_file='/nonexistent/husky_time_state',
                             ouster_ptp_url='http://127.0.0.1:9/api/v1/time/ptp',
                             ouster_metadata_file='', software_packages=['no_such_pkg'])
        node = self.start(ns, params, env={'PATH': '/usr/bin:/bin:/opt/ros/noetic/bin'})
        self.pub('/rigB/recording_enabled', self.Bool, self.Bool(True))
        info = self.wait_doc(os.path.join(out, 'session_info.yaml'), lambda d: d['recordings'], proc=node)
        r0 = info['recordings'][0]
        errs = '\n'.join(r0['errors'])
        for needle in ('clock_state', 'husky_time_state', 'no static transform', 'ouster PTP',
                       'ouster metadata unavailable', 'no time domain received on /rigB/visible_camera'):
            self.assertIn(needle, errs)
        self.assertEqual(r0['ouster_metadata']['status'], 'unavailable')
        self.assertIn('not available', r0['ouster_metadata']['service_error'])
        self.assertFalse(r0['ouster_ptp']['reachable'])
        self.assertIn('software no_such_pkg: package not found', errs)
        self.assertIsNone(r0['software']['packages']['no_such_pkg']['path'])
        self.assertIsNone(r0['devices']['ouster']['firmware'])
        self.assertEqual(r0['camera_time_domains']['/rigB/lwir_camera/time_domain'], None)
        tf = load_yaml(os.path.join(out, 'tf_static.yaml'))
        self.assertEqual((tf['status'], tf['transforms']), ('no_transforms_received', []))
        self.assertFalse(os.path.exists(os.path.join(out, 'ouster_metadata.json')))
        self.assertTrue(node.alive())

    def test_ouster_service_without_metadata_and_file_fallback(self):
        """Driver up but nothing cached (service returns false) -> metadata file of the driver."""
        ns = 'rigC'
        out = os.path.join(self.ds, 'mult_C')
        cls = smn.get_metadata_srv_class()
        srv = self.rospy.Service('/rigC_ouster/get_metadata', cls, lambda req: None)
        self.addCleanup(srv.shutdown)
        ros_home = tempfile.mkdtemp(prefix='ros_home_')
        self.addCleanup(shutil.rmtree, ros_home, True)
        with open(os.path.join(ros_home, '169.254.252-metadata.json'), 'w') as f:
            f.write(OUSTER_METADATA)
        self.rospy.set_param('/rigC_ouster/os_node/sensor_hostname', '169.254.252.240')
        self.rospy.set_param('/rigC_ouster/os_node/metadata', '')
        node = self.start(ns, self.params(ns, out), env={'ROS_HOME': ros_home})
        self.pub('/rigC/recording_enabled', self.Bool, self.Bool(True))
        info = self.wait_doc(os.path.join(out, 'session_info.yaml'), lambda d: d['recordings'], proc=node)
        om = info['recordings'][0]['ouster_metadata']
        self.assertIn('no metadata cached', om['service_error'])
        self.assertEqual(om['source'], 'file')
        self.assertEqual(om['fallback_file'], os.path.join(ros_home, '169.254.252-metadata.json'))
        with open(os.path.join(out, 'ouster_metadata.json')) as f:
            self.assertEqual(f.read(), OUSTER_METADATA)

    @unittest.skipUnless(os.path.isdir(rtu.DISK_NONE) and not rtu.is_mount(rtu.DISK_NONE),
                         'plain test folder %s missing' % rtu.DISK_NONE)
    def test_no_disk_writes_nothing_then_deferred_write(self):
        # 1) the mount point is a plain folder (disk unmounted): nothing is written
        ns = 'rigD'
        root = rtu.scratch(rtu.DISK_NONE, 'images_eeha_')
        out = os.path.join(root, 'mult_D')
        node = self.start(ns, self.params(ns, out, mount_point=rtu.DISK_NONE))
        rec = self.pub('/rigD/recording_enabled', self.Bool, self.Bool(True))
        time.sleep(3.0)
        self.assertTrue(node.alive())
        self.assertFalse(os.path.exists(out), 'wrote on the root filesystem')
        rec.publish(self.Bool(False))
        time.sleep(1.5)
        self.assertFalse(os.path.exists(out))
        self.assertIn('not written yet', node.log())
        self.assertEqual(node.stop(signal.SIGINT), 0)
        # 2) on the disk, dataset folder appears late: files are written by the retry
        ns = 'rigE'
        root = os.path.join(self.ds, 'late')
        out = os.path.join(root, 'mult_E')
        node = self.start(ns, self.params(ns, out))
        self.pub('/rigE/recording_enabled', self.Bool, self.Bool(True))
        time.sleep(2.0)
        self.assertFalse(os.path.exists(out))
        os.makedirs(root)
        info = self.wait_doc(os.path.join(out, 'session_info.yaml'), lambda d: d['recordings'], proc=node)
        self.assertIn('not written yet', '\n'.join(info['recordings'][0]['errors'] + [node.log()]))

    @unittest.skipUnless(shutil.which('git'), 'git not installed')
    def test_software_topic_and_devices(self):
        """Packages as resolved through ROS_PACKAGE_PATH, camera ~device params that
        appear after the start, Ouster from its metadata, static GNSS receiver: on
        the latched ~software topic before any recording, then in the session files."""
        ns = 'rigG'
        out = os.path.join(self.ds, 'mult_G')
        root = tempfile.mkdtemp(prefix='smn_sw_')
        self.addCleanup(shutil.rmtree, root, True)
        pkg_xml = '<package format="2"><name>%s</name><version>%s</version></package>\n'
        repo = os.path.join(root, 'repo')
        for name, version, folder in (('fake_pkg', '3.1.4', repo), ('nogit_pkg', '0.9.0', os.path.join(root, 'plain'))):
            os.makedirs(os.path.join(folder, name))
            with open(os.path.join(folder, name, 'package.xml'), 'w') as f:
                f.write(pkg_xml % (name, version))
        git_env = dict(os.environ, GIT_AUTHOR_NAME='t', GIT_AUTHOR_EMAIL='t@t', GIT_COMMITTER_NAME='t',
                       GIT_COMMITTER_EMAIL='t@t')
        for args in (['init', '-q'], ['add', '.'], ['commit', '-q', '-m', 'x'], ['tag', 'v3.1.4']):
            subprocess.run(['git', '-C', repo] + args, check=True, env=git_env, stdout=subprocess.DEVNULL)
        test_utils = os.path.join(root, 'test_utils')
        os.makedirs(test_utils)
        with open(os.path.join(test_utils, 'VERSION'), 'w') as f:
            f.write('1.0.0\n')
        cls = smn.get_metadata_srv_class()
        srv = self.rospy.Service('/rigG_ouster/get_metadata', cls,
                                 lambda req: cls._response_class(metadata=OUSTER_METADATA))
        self.addCleanup(srv.shutdown)
        basler = {'model': 'Basler acA1600-60gc', 'serial': '22334455', 'firmware': '106755-08',
                  'sdk': 'pylon 6.2.0.21487'}
        self.rospy.set_param('/rigG/visible_camera/device', basler)

        node = self.start(ns, self.params(
            ns, out, software_packages=['fake_pkg', 'nogit_pkg', 'no_such_pkg'], test_utils_path=test_utils,
            gnss_receiver={'model': 'Harxon TS100', 'hardware': 'TS108PRO-V1R0', 'firmware': 'V003.01.21'}),
            env={'ROS_PACKAGE_PATH': '%s:%s:%s' % (repo, os.path.join(root, 'plain'), os.environ['ROS_PACKAGE_PATH'])})
        docs = []
        sub = self.rospy.Subscriber('/rigG/session_metadata/software', self.String,
                                    lambda m: docs.append(json.loads(m.data)))
        self.addCleanup(sub.unregister)

        # before any recording; the LWIR camera has not reported yet
        d = rtu.wait_for(lambda: docs and docs[-1]['devices']['ouster']['firmware'] and docs[-1], 10,
                         what='~software with the Ouster')
        self.assertEqual(set(d), {'toolchain', 'packages', 'sdks', 'devices'})
        fake = d['packages']['fake_pkg']
        self.assertEqual((fake['version'], fake['describe'], fake['dirty'], fake['branch'] is not None),
                         ('3.1.4', 'v3.1.4', False, True))
        self.assertEqual(fake['path'], os.path.realpath(os.path.join(repo, 'fake_pkg')))
        self.assertEqual(len(fake['commit']), 40)
        nogit = d['packages']['nogit_pkg']
        self.assertEqual((nogit['version'], nogit['commit'], nogit['error']), ('0.9.0', None, None))
        self.assertEqual(d['packages']['no_such_pkg']['error'], 'package not found')
        self.assertEqual(d['packages']['test_utils']['version'], '1.0.0')
        self.assertEqual(d['sdks'], {'pylon': '6.2.0.21487', 'spinnaker': None})
        self.assertEqual(d['devices']['visible_camera'], dict(basler, source='/rigG/visible_camera/device'))
        self.assertEqual(d['devices']['lwir_camera'], {'model': None, 'serial': None, 'firmware': None,
                                                       'source': '/rigG/lwir_camera/device'})
        self.assertEqual(d['devices']['ouster']['model'], 'Ouster OS-1-64')
        self.assertEqual(d['devices']['ouster']['serial'], '122201000123')
        self.assertEqual(d['devices']['gnss']['firmware'], 'V003.01.21')
        self.assertEqual(d['devices']['gnss']['hardware'], 'TS108PRO-V1R0')
        self.assertEqual(d['toolchain'],
                         'fake_pkg 3.1.4 (v3.1.4) | nogit_pkg 0.9.0 | no_such_pkg (package not found) | '
                         'test_utils 1.0.0 | pylon 6.2.0.21487 | Basler acA1600-60gc FW 106755-08 | '
                         'lwir_camera FW ? | Ouster OS-1-64 FW v2.3.0 | Harxon TS100 FW V003.01.21')

        # the LWIR camera reports later: republished
        self.rospy.set_param('/rigG/lwir_camera/device', {'model': 'Flir A68', 'serial': '12345',
                                                          'firmware': '1.2.3', 'sdk': 'Spinnaker 2.6.0.160'})
        d = rtu.wait_for(lambda: docs[-1]['devices']['lwir_camera']['firmware'] and docs[-1], 10,
                         what='~software with the LWIR camera')
        self.assertEqual(d['sdks'], {'pylon': '6.2.0.21487', 'spinnaker': '2.6.0.160'})
        self.assertIn('Flir A68 FW 1.2.3', d['toolchain'])

        # session files: toolchain first, software/devices in the recording entry
        rec = self.pub('/rigG/recording_enabled', self.Bool, self.Bool(True))
        info_p = os.path.join(out, 'session_info.yaml')
        info = self.wait_doc(info_p, lambda x: x['recordings'], proc=node)
        with open(info_p) as f:
            self.assertTrue(f.readline().startswith('toolchain: fake_pkg 3.1.4 (v3.1.4) | '))
        r0 = info['recordings'][0]
        self.assertEqual(info['toolchain'], d['toolchain'])
        self.assertEqual(r0['toolchain'], d['toolchain'])
        self.assertEqual(r0['software'], {'packages': d['packages'], 'sdks': d['sdks']})
        self.assertEqual(r0['devices'], d['devices'])
        self.assertIn('software no_such_pkg: package not found', r0['errors'])
        rec.publish(self.Bool(False))
        summ_p = os.path.join(out, 'session_summary.yaml')
        self.wait_doc(summ_p, lambda x: x['recording_intervals'], proc=node)
        with open(summ_p) as f:
            self.assertEqual(f.readline().strip(), 'toolchain: ' + d['toolchain'])
        self.assertRegex(node.log(), r'\[session_metadata\] multispectral_acquire \S+ \(.+\)\n')

    def test_calibration_session(self):
        """calibration_mode: session_info.yaml says so, with the settings, right
        after the toolchain line."""
        ns = 'rigG'
        out = os.path.join(self.ds, 'calib_G')
        calib = {'lidar_crop': False, 'visible_hz': 1, 'lidar_store_max_hz': 2.0, 'lwir_store_max_hz': 2.0,
                 'pixels': 'npy'}
        node = self.start(ns, self.params(ns, out, calibration_mode=True, calibration=calib))
        self.pub('/rigG/recording_enabled', self.Bool, self.Bool(True))
        info_p = os.path.join(out, 'session_info.yaml')
        info = self.wait_doc(info_p, lambda d: len(d['recordings']) == 1, proc=node)
        self.assertEqual((info['capture_mode'], info['calibration']), ('calibration', calib))
        self.assertEqual(list(info)[:3], ['toolchain', 'capture_mode', 'calibration'])

    def test_respawn_continues_session(self):
        """A node killed while recording: the new process appends and the summary
        keeps the interval with an unknown end."""
        ns = 'rigF'
        out = os.path.join(self.ds, 'mult_F')
        node = self.start(ns, self.params(ns, out))
        rec = self.pub('/rigF/recording_enabled', self.Bool, self.Bool(True))
        info_p = os.path.join(out, 'session_info.yaml')
        self.wait_doc(info_p, lambda d: len(d['recordings']) == 1, proc=node)
        node.stop(signal.SIGKILL)
        node2 = self.start(ns, self.params(ns, out))          # latched True still there
        info = self.wait_doc(info_p, lambda d: len(d['recordings']) == 2, proc=node2)
        self.assertIsNone(info['recordings'][1]['previous_state'])
        rec.publish(self.Bool(False))
        s = self.wait_doc(os.path.join(out, 'session_summary.yaml'),
                          lambda d: len(d['recording_intervals']) == 2, proc=node2)
        self.assertTrue(s['recording_intervals'][0]['end_reason'].startswith('unknown'))
        self.assertIsNone(s['recording_intervals'][0]['end_unix'])
        self.assertEqual(s['recording_intervals'][1]['end_reason'], 'recording_off')


if __name__ == '__main__':
    unittest.main(verbosity=2)
