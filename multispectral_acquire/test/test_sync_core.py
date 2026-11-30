#!/usr/bin/env python3
"""Unit tests of the pairing logic in scripts/buffer_handler_node.py.

    python3 test/test_sync_core.py        (ROS environment sourced, no master needed)

Covers decide_match (bounded wait), TimeSourceTracker (plausibility and
hysteresis), raw_header_stamp_ns, fov_crop_box (mirror of the crop nodes),
scan_fov_time_offset (per-point 't'), navsatfix_yaml, ImuCsvWriter, the
TimedBuffer retention, the CSV logs across a disk flap and a respawn, the
storage folder, and the calibration mode (intermediate samples, storage cap,
.npy pixels).
"""
import importlib.util
import io
import math
import os
import sys
import tempfile
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


bh = _load('buffer_handler_node', os.path.join(HERE, '..', 'scripts', 'buffer_handler_node.py'))
sim = _load('sim_sensors', os.path.join(HERE, 'sim_sensors.py'))

from sensor_msgs.msg import Imu, PointCloud2, PointField    # noqa: E402
import rospy                                                # noqa: E402

# throttled rospy logging needs an initialized clock (wall time, no node needed)
rospy.rostime.set_rostime_initialized(True)

MS = 1000000


def e(ts_ms, source='header'):
    return {'ts': int(ts_ms * MS), 'arrival': int(ts_ms * MS), 'source': source, 'data': ts_ms}


def window(header_ms=25, arrival_ms=100):
    return lambda entry: int((arrival_ms if entry['source'] == 'arrival' else header_ms) * MS)


class DecideMatch(unittest.TestCase):
    T = 1000 * MS

    def test_empty_waits_then_drops(self):
        self.assertEqual(bh.decide_match([], self.T, window(), False)[0], 'wait')
        self.assertEqual(bh.decide_match([], self.T, window(), True)[0], 'drop')

    def test_waits_for_a_sample_after_the_target(self):
        # the sample 5 ms before is within the window, but a closer one may still come
        d, ent, why = bh.decide_match([e(990), e(995)], self.T, window(), False)
        self.assertEqual(d, 'wait')

    def test_bracketed_takes_the_closest(self):
        d, ent, why = bh.decide_match([e(970), e(1010)], self.T, window(), False)
        self.assertEqual((d, ent['data'], why), ('match', 1010, 'bracketed'))
        d, ent, why = bh.decide_match([e(995), e(1040)], self.T, window(), False)
        self.assertEqual((d, ent['data']), ('match', 995))      # older sample, but final

    def test_timeout_takes_what_is_there(self):
        d, ent, why = bh.decide_match([e(990)], self.T, window(), True)
        self.assertEqual((d, ent['data'], why), ('match', 990, 'timeout'))
        d, ent, why = bh.decide_match([e(900)], self.T, window(), True)
        self.assertEqual(d, 'drop')
        self.assertIn('before the target', why)

    def test_gap_around_the_target_is_not_paired(self):
        d, ent, why = bh.decide_match([e(950), e(1050)], self.T, window(), False)
        self.assertEqual(d, 'drop')
        self.assertIn('max 25 ms', why)

    def test_window_follows_the_entry_time_source(self):
        d, ent, why = bh.decide_match([e(950, 'arrival'), e(1080, 'arrival')], self.T, window(), False)
        self.assertEqual((d, ent['data']), ('match', 950))


class TimeSource(unittest.TestCase):
    NOW = 1795000000 * 10**9

    def tracker(self):
        return bh.TimeSourceTracker(tolerance_ns=10**9, switch_count=3)

    def test_first_sample_decides(self):
        t = self.tracker()
        self.assertEqual(t.update(self.NOW - 130 * MS, self.NOW), ('header', True))
        t = self.tracker()
        self.assertEqual(t.update(12345 * 10**9, self.NOW), ('arrival', True))     # uptime clock
        t = self.tracker()
        self.assertEqual(t.update(None, self.NOW), ('arrival', True))              # no header

    def test_tolerance(self):
        t = self.tracker()
        self.assertTrue(t.is_plausible(self.NOW - 900 * MS, self.NOW))              # late delivery
        self.assertFalse(t.is_plausible(self.NOW - 1100 * MS, self.NOW))
        self.assertFalse(t.is_plausible(self.NOW + 37 * 10**9, self.NOW))          # TAI not corrected
        self.assertFalse(t.is_plausible(0, self.NOW))

    def test_hysteresis_both_ways(self):
        t = self.tracker()
        t.update(self.NOW, self.NOW)
        bad = 5 * 10**9
        self.assertEqual(t.update(bad, self.NOW), ('header', False))
        self.assertEqual(t.update(bad, self.NOW), ('header', False))
        self.assertEqual(t.update(bad, self.NOW), ('arrival', True))
        self.assertEqual(t.update(self.NOW, self.NOW), ('arrival', False))
        self.assertEqual(t.update(bad, self.NOW), ('arrival', False))               # resets the run
        self.assertEqual(t.update(self.NOW, self.NOW), ('arrival', False))
        self.assertEqual(t.update(self.NOW, self.NOW), ('arrival', False))
        self.assertEqual(t.update(self.NOW, self.NOW), ('header', True))


class RawStamp(unittest.TestCase):
    def test_header_first_messages(self):
        m = Imu()
        m.header.seq = 7
        m.header.stamp.secs, m.header.stamp.nsecs = 1795000000, 123456789
        b = io.BytesIO()
        m.serialize(b)
        self.assertEqual(bh.raw_header_stamp_ns(b.getvalue()), 1795000000123456789)
        from multispectral_acquire.msg import ImageWithMetadata
        im = ImageWithMetadata()
        im.image.header.stamp.secs, im.image.header.stamp.nsecs = 1795000001, 5
        b = io.BytesIO()
        im.serialize(b)
        self.assertEqual(bh.raw_header_stamp_ns(b.getvalue()), 1795000001000000005)
        self.assertIsNone(bh.raw_header_stamp_ns(b'123'))

    def test_image_metadata_exposure(self):
        from multispectral_acquire.msg import ImageWithMetadata
        im = ImageWithMetadata()
        im.image.header.frame_id = 'rear_camera_frame'
        im.image.encoding = 'bgr8'
        im.image.height, im.image.width, im.image.step = 2, 3, 9
        im.image.data = bytes(18)
        im.metadata.header.frame_id = 'x'
        im.metadata.camera_timestamp = 5
        im.metadata.exposure_time = 123456789
        b = io.BytesIO()
        im.serialize(b)
        self.assertEqual(bh.raw_image_metadata_exposure_ns(b.getvalue()), 123456789)
        self.assertIsNone(bh.raw_image_metadata_exposure_ns(b.getvalue()[:40]))


PROD_FOV = {'fov_enabled': True, 'fov_use_angular': True, 'fov_h_min_deg': -8.5, 'fov_h_max_deg': 19.0,
            'fov_v_min_deg': -11.5, 'fov_v_max_deg': 11.0}


class CropBox(unittest.TestCase):
    def test_production_values_match_the_crop_nodes(self):
        # computePixelFOV(): int((h + 180) / 360 * W), int((22.5 - v) / 45 * H)
        self.assertEqual(bh.fov_crop_box(1024, 64, PROD_FOV), (16, 48, 487, 566))
        self.assertEqual(bh.fov_crop_box(1024, 32, PROD_FOV), (8, 24, 487, 566))
        self.assertEqual(bh.fov_crop_box(2048, 128, PROD_FOV), (32, 96, 975, 1132))

    def test_disabled_or_invalid_is_the_whole_image(self):
        self.assertEqual(bh.fov_crop_box(1024, 64, {}), (0, 64, 0, 1024))
        bad = dict(PROD_FOV, fov_h_min_deg=30.0)
        self.assertEqual(bh.fov_crop_box(1024, 64, bad), (0, 64, 0, 1024))


def cloud(layout, height=32, width=1024, with_t=True):
    fields, data, _ = sim.ouster_cloud_template(height, width, 100 * MS, layout)
    c = PointCloud2()
    c.height, c.width = height, width
    c.fields = fields if with_t else [f for f in fields if f.name != 't']
    c.point_step, c.row_step, c.data = 48, 48 * width, data
    return c


class ScanOffset(unittest.TestCase):
    def test_plain_layout_box_centre(self):
        off, t0, t1, n = bh.scan_fov_time_offset(cloud('plain'), (8, 24, 487, 566))
        self.assertEqual((t0, t1), (487 * 100 * MS // 1024, 565 * 100 * MS // 1024))
        self.assertEqual(off, (t0 + t1) // 2)
        self.assertAlmostEqual(off / MS, 51.37, places=2)
        self.assertEqual(n, 16 * 79)

    def test_returns_only(self):
        # rows 0-1 have no return: a box covering only them gives None, the whole
        # cloud ignores them
        self.assertIsNone(bh.scan_fov_time_offset(cloud('plain'), (0, 2, 0, 1024)))
        off, t0, t1, n = bh.scan_fov_time_offset(cloud('plain'), (0, 32, 0, 1024))
        self.assertEqual(n, 30 * 1024)
        self.assertAlmostEqual(off / MS, 49.95, places=2)

    def test_box_on_the_scan_seam(self):
        off, t0, t1, n = bh.scan_fov_time_offset(cloud('shifted'), (8, 24, 487, 566))
        self.assertLess(t0, 5 * MS)
        self.assertGreater(t1, 95 * MS)

    def test_offset_chain_measured_previous_fallback(self):
        so = bh.ScanOffset(50 * MS)
        self.assertEqual(so.choose(None), (50 * MS, 'fallback'))          # nothing measured yet
        so.measured(None)
        self.assertEqual(so.choose(), (50 * MS, 'fallback'))
        so.measured((51 * MS, 47 * MS, 55 * MS, 900))
        self.assertEqual(so.choose(52 * MS), (52 * MS, 'measured'))       # the scan's own
        self.assertEqual(so.choose(None), (51 * MS, 'previous_scan'))      # e.g. a scan without a cloud

    def test_no_t_field(self):
        self.assertIsNone(bh.scan_fov_time_offset(cloud('plain', with_t=False), (8, 24, 487, 566)))


class LosslessCloud(unittest.TestCase):
    def test_bin_is_the_data_buffer_and_yaml_reads_it_back(self):
        import numpy as np
        import yaml
        c = cloud('plain', height=4, width=16)
        h = bh.GenericBufferHandler.__new__(bh.GenericBufferHandler)
        h.data_topic = 'test'
        h.fsync_files = True
        with tempfile.TemporaryDirectory() as d:
            h.storage_path = d
            h._store_pointcloud(c, '0000001', {'role': 'follower'})
            self.assertEqual(sorted(os.listdir(d)), ['0000001.bin', '0000001.yaml'])   # no temp files left
            with open(os.path.join(d, '0000001.bin'), 'rb') as f:
                self.assertEqual(f.read(), c.data)
            with open(os.path.join(d, '0000001.yaml')) as f:
                y = yaml.safe_load(f)
            self.assertEqual((y['storage'], y['data_bytes'], y['num_points']), ('raw_pointcloud2_data', 4 * 16 * 48, 64))
            pts = np.fromfile(os.path.join(d, '0000001.bin'),
                              dtype=bh.pointcloud_dtype(y['fields'], y['point_step'], y['is_bigendian']))
            pts = pts.reshape(y['height'], y['width'])
            _, _, t_ref = sim.ouster_cloud_template(4, 16, 100 * MS, 'plain')
            self.assertTrue((pts['t'] == t_ref).all())
            self.assertEqual(pts['ring'][3, 0], 3)
            self.assertEqual(sorted(pts.dtype.names), sorted(f.name for f in c.fields))


class Durability(unittest.TestCase):
    def test_atomic_write_replaces_and_cleans_up(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, '0000001.yaml')
            bh.atomic_write_yaml(p, {'a': 1})
            bh.atomic_write_yaml(p, {'a': 2})
            with open(p) as f:
                self.assertEqual(f.read().strip(), 'a: 2')

            def boom(f):
                f.write(b'partial')
                raise IOError('disk full')
            with self.assertRaises(IOError):
                bh.atomic_write(os.path.join(d, "0000002.bin"), boom)
            self.assertEqual(os.listdir(d), ['0000001.yaml'])      # neither the file nor its temp
            bh.fsync_dir(d)

    def test_store_worker_order_drain_and_backlog(self):
        import threading
        out, gate = [], threading.Event()
        w = bh.StoreWorker('test', max_backlog=3)
        w.submit(gate.wait)                    # blocks the worker
        while w.q.qsize():                     # ... once it has taken that job
            time.sleep(0.001)
        for i in range(5):
            w.submit(out.append, i)
        gate.set()
        self.assertTrue(w.drain(5.0))
        self.assertEqual(out, [0, 1, 2])       # FIFO; jobs 3 and 4 exceeded the backlog
        self.assertEqual(w.dropped, 2)


class FrameRecord(unittest.TestCase):
    def test_written_iff_the_master_wrote_the_frame(self):
        g = bh.FrameRecordGate(wait_sec=0.05, queued_wait_sec=0.05, label='test')
        out = []
        g.on_record('0000001', True)
        g.submit('0000001', out.append, 'a1')          # decision already known
        g.submit('0000002', out.append, 'a2')          # waits for it
        g.submit('0000003', out.append, 'a3')
        g.submit('0000004', out.append, 'a4')
        self.assertEqual(out, ['a1'])
        g.on_record('0000002', True)
        g.on_record('0000003', False)                  # the master did not write it
        self.assertEqual(out, ['a1', 'a2'])
        self.assertEqual(g.not_recorded, 1)
        time.sleep(0.08)
        g.expire()                                     # 0000004: no decision in time
        self.assertEqual(g.no_decision, 1)
        g.on_record('0000004', True)                   # too late: already dropped
        self.assertEqual(out, ['a1', 'a2'])

    def test_queued_frames_wait_for_a_slow_master_disk(self):
        """The master decides after writing; a frame it has queued waits for
        the decision far longer than one it never mentioned (audit M3)."""
        g = bh.FrameRecordGate(wait_sec=0.05, queued_wait_sec=0.5, label='test')
        out = []
        g.on_record('0000001', None)                   # queued before the follower's files
        g.submit('0000001', out.append, 'f1')
        g.submit('0000002', out.append, 'f2')          # queued after them
        g.on_record('0000002', None)
        g.submit('0000003', out.append, 'f3')          # never mentioned (master not running)
        time.sleep(0.1)
        g.expire()
        self.assertEqual((out, g.no_decision), ([], 1))          # 0000003 dropped, the queued ones wait
        g.on_record('0000001', True)                   # written after a 0.1 s disk stall
        g.on_record('0000002', False)                  # its write failed
        self.assertEqual(out, ['f1'])
        g.on_record('0000004', True)
        g.on_record('0000004', None)                   # a late `queued` does not undo the decision
        g.submit('0000004', out.append, 'f4')
        self.assertEqual(out, ['f1', 'f4'])
        g.on_record('0000005', None)
        g.submit('0000005', out.append, 'f5')
        time.sleep(0.6)
        g.expire()                                     # queued, but no decision in 0.5 s either
        self.assertEqual(g.no_decision, 2)

    def test_waiting_frames_are_bounded(self):
        g = bh.FrameRecordGate(wait_sec=10, queued_wait_sec=10, label='test', max_waiting=3)
        out = []
        for i in range(5):
            g.submit('%07d' % i, out.append, i)
        self.assertEqual(list(g.waiting), ['0000002', '0000003', '0000004'])
        self.assertEqual(g.no_decision, 2)
        for i in range(5):
            g.on_record('%07d' % i, True)
        self.assertEqual(out, [2, 3, 4])


class NavSat(unittest.TestCase):
    BASE = {'header': {'stamp': 1, 'frame_id': 'gps_link', 'seq': 0}, 'status': {'status': 0, 'service': 1},
            'latitude': 38.2, 'longitude': -0.6, 'altitude': 90.0,
            'position_covariance': [1.0] * 9, 'position_covariance_type': 1}

    def test_fix(self):
        y = bh.navsatfix_yaml(self.BASE)
        self.assertTrue(y['fix_valid'])
        self.assertEqual(y['latitude'], 38.2)

    def test_no_fix(self):
        nan = float('nan')
        d = dict(self.BASE, status={'status': -1, 'service': 1}, latitude=nan, longitude=nan, altitude=nan,
                 position_covariance=[nan] * 9, position_covariance_type=0)
        y = bh.navsatfix_yaml(d)
        self.assertFalse(y['fix_valid'])
        self.assertEqual(sorted(y), ['fix_valid', 'header', 'status'])

    def test_status_ok_but_nan_position_is_no_fix(self):
        y = bh.navsatfix_yaml(dict(self.BASE, latitude=float('nan')))
        self.assertFalse(y['fix_valid'])
        self.assertNotIn('longitude', y)

    def test_fix_with_nan_altitude(self):
        y = bh.navsatfix_yaml(dict(self.BASE, altitude=float('nan')))
        self.assertTrue(y['fix_valid'])
        self.assertNotIn('altitude', y)
        self.assertFalse(any(isinstance(v, float) and math.isnan(v) for v in y.values()))


class ImuCsv(unittest.TestCase):
    def test_append_header_once_and_close(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, 'samples.csv')
            m = Imu()
            m.orientation.w = 1.0
            w = bh.ImuCsvWriter(path, flush_interval_sec=0.0)
            self.assertFalse(w.write(m, 999, 1999, 'header'))        # not started: nothing written
            self.assertFalse(os.path.exists(path))
            w.start()
            for i in range(3):
                w.write(m, 1000 + i, 2000 + i, 'header')
            self.assertTrue(w.close())
            self.assertFalse(w.close())
            self.assertFalse(w.write(m, 1100, 2100, 'header'))       # after stop: not reopened
            w = bh.ImuCsvWriter(path)
            w.start()
            w.write(m, 1003, 2003, 'arrival')
            w.close()
            with open(path) as f:
                lines = f.read().splitlines()
            self.assertEqual(lines[0].split(','), bh.IMU_CSV_COLUMNS)
            self.assertEqual(len(lines), 5)
            self.assertEqual(len(lines[-1].split(',')), len(bh.IMU_CSV_COLUMNS))
            self.assertTrue(lines[-1].startswith('1003,2003,arrival,'))


class GenericCsv(unittest.TestCase):
    def test_columns_from_first_row_and_quoting(self):
        import csv
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, 'sentences.csv')
            w = bh.CsvLog(path)
            w.start()
            row = {'header_stamp_ns': 1, 'arrival_ns': 2, 'time_source': 'header'}
            row.update(bh.flatten_dict({'header': {'seq': 3, 'frame_id': 'gps'}, 'sentence': '$GPGGA,1,2*00',
                                        'cov': [1.0, 2.0]}))
            w.write_dict(row)
            w.write_dict(dict(row, sentence='$GPZDA,x'))
            w.close()
            with open(path, newline='') as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(list(rows[0]), ['header_stamp_ns', 'arrival_ns', 'time_source', 'header.seq',
                                             'header.frame_id', 'sentence', 'cov'])
            self.assertEqual([r['sentence'] for r in rows], ['$GPGGA,1,2*00', '$GPZDA,x'])
            self.assertEqual(rows[0]['cov'], '[1.0, 2.0]')


def gate_handler(folder, csv_name='samples.csv'):
    """A GenericBufferHandler reduced to its recording switch, disk gate and
    CSV log (no ROS node): what the callbacks below need."""
    import threading
    h = object.__new__(bh.GenericBufferHandler)
    h.data_topic = 'imu'
    h.store_data = True
    h.csv_log_idle = False
    h.recording_enabled = False
    h.disk_writable = True
    h.disk_writable_topic = 'storage_monitor/disk_writable'
    h._skipped_not_writable = 0
    h.storage_path = folder
    h._gate_lock = threading.Lock()
    h._throttle_last, h._throttle_counts = {}, {}
    h.csv_out = bh.CsvLog(os.path.join(folder, csv_name), ['n'])
    return h


class DiskFlapCsv(unittest.TestCase):
    """IMU/NMEA logs across a disk_writable false -> true flap (audit H4)."""

    def test_log_resumes_when_the_disk_returns_while_recording(self):
        from std_msgs.msg import Bool
        with tempfile.TemporaryDirectory() as d:
            h = gate_handler(d)
            h.recording_control_callback(Bool(True))
            self.assertTrue(h.csv_out.write_row([1]))
            h._disk_writable_cb(Bool(False))
            self.assertFalse(h.csv_out.write_row([2]))       # closed while not writable
            h._disk_writable_cb(Bool(True))
            self.assertTrue(h.csv_out.write_row([3]))        # was refused until recording was toggled
            h.recording_control_callback(Bool(False))
            with open(os.path.join(d, 'samples.csv')) as f:
                self.assertEqual(f.read().split(), ['n', '1', '3'])

    def test_not_resumed_when_recording_stopped_meanwhile(self):
        from std_msgs.msg import Bool
        with tempfile.TemporaryDirectory() as d:
            h = gate_handler(d)
            h.recording_control_callback(Bool(True))
            h._disk_writable_cb(Bool(False))
            h.recording_control_callback(Bool(False))
            h._disk_writable_cb(Bool(True))
            self.assertFalse(h.csv_out.active)
            self.assertFalse(h.csv_out.write_row([1]))


class StorageFolder(unittest.TestCase):
    """The storage folder is checked before every write, never remembered, and
    never created below a missing dataset root (audit M1)."""

    def test_recreated_when_it_disappeared(self):
        with tempfile.TemporaryDirectory() as root:
            folder = os.path.join(root, 'mult_s', 'visible')
            h = gate_handler(folder)
            self.assertTrue(h._ensure_storage_path())
            os.rmdir(folder)            # e.g. the data disk was mounted over it
            self.assertTrue(h._ensure_storage_path())
            self.assertTrue(os.path.isdir(folder))

    def test_nothing_created_below_a_missing_dataset_root(self):
        with tempfile.TemporaryDirectory() as mount_point:
            folder = os.path.join(mount_point, 'images', 'mult_s', 'visible')   # images/ not there
            h = gate_handler(folder)
            self.assertFalse(h._ensure_storage_path())
            self.assertEqual(os.listdir(mount_point), [])

    def test_nothing_created_while_not_writable(self):
        with tempfile.TemporaryDirectory() as root:
            h = gate_handler(os.path.join(root, 'mult_s', 'visible'))
            h.disk_writable = False
            self.assertFalse(h._ensure_storage_path())
            self.assertEqual(os.listdir(root), [])


class CsvAfterRespawn(unittest.TestCase):
    def test_incomplete_last_row_is_cut_before_appending(self):
        import csv
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, 'samples.csv')
            with open(path, 'w') as f:
                f.write('a,b\n1,2\n3,')                  # the previous process died mid-row
            w = bh.CsvLog(path, ['a', 'b'])
            w.start()
            w.write_row([5, 6])
            w.close()
            with open(path, newline='') as f:
                self.assertEqual(list(csv.reader(f)), [['a', 'b'], ['1', '2'], ['5', '6']])

    def test_partial_header_only_starts_a_new_file(self):
        import csv
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, 'samples.csv')
            with open(path, 'w') as f:
                f.write('a,')
            w = bh.CsvLog(path, ['a', 'b'])
            w.start()
            w.write_row([1, 2])
            w.close()
            with open(path, newline='') as f:
                self.assertEqual(list(csv.reader(f)), [['a', 'b'], ['1', '2']])


def stream(period_ms, t_end_ms, t0_ms=0.0, jitter_ms=()):
    """Follower entries every period_ms in [t0, t_end]; jitter_ms[i] added to the i-th."""
    out, i, t = [], 0, t0_ms
    while t <= t_end_ms + 1e-9:
        j = jitter_ms[i] if i < len(jitter_ms) else 0.0
        out.append(e(t + j))
        i += 1
        t = t0_ms + i * period_ms
    return out


class CalibrationIntermediates(unittest.TestCase):
    """Calibration mode: samples between two paired ones, HITOS naming and the
    storage rate cap by time."""

    def run_frames(self, entries, paired_ms, max_hz):
        f = bh.IntermediateFrames(max_hz)
        out = []
        for k, p in enumerate(paired_ms):
            frame, items = f.on_paired(entries, int(p * MS), '%07d' % k)
            out += ['%s_%d' % (frame, n) for n, _ in items]
        return out

    def test_every_sample_without_cap(self):
        lidar = stream(100, 2000)                       # 10 Hz, paired at 0, 1, 2 s
        names = self.run_frames(lidar, [0, 1000, 2000], 0)
        self.assertEqual(names, ['0000000_%d' % n for n in range(1, 10)] + ['0000001_%d' % n for n in range(1, 10)])

    def test_cap_keeps_the_true_index(self):
        lwir = stream(1000 / 30, 2100, t0_ms=4.0)       # 30 Hz free-running, paired ~ whole seconds
        paired = [min(lwir, key=lambda x: abs(x['ts'] - t * MS))['ts'] / MS for t in (0, 1000, 2000)]
        f = bh.IntermediateFrames(2.0)
        got = []
        for k, p in enumerate(paired):
            frame, items = f.on_paired(lwir, int(p * MS), k)
            got += [(frame, n, (x['ts'] / MS) - p_prev) for n, x in items for p_prev in [paired[k - 1]]]
        # one frame ~0.5 s after each paired one, named after the earlier paired frame
        self.assertEqual([(g[0], g[1]) for g in got], [(0, 15), (1, 15)])
        self.assertTrue(all(abs(g[2] - 500) < 1 for g in got))

    def test_jittered_lidar_keeps_its_half_second_scan(self):
        # phase-locked 10 Hz scans; the one 0.5 s after the paired scan comes
        # 0.25 ms early (PTP sawtooth): still the one stored
        lidar = stream(100, 1000, jitter_ms=[0, 0, 0, 0, 0, -0.25])
        self.assertEqual(self.run_frames(lidar, [0, 1000], 2.0), ['0000000_5'])

    def test_interval_not_a_multiple_of_the_step(self):
        # 31 LWIR frames between two paired ones (phase wrap): still one, mid-interval
        lwir = stream(1000 / 30, 1100)
        self.assertEqual(self.run_frames(lwir, [0, 31000 / 30], 2.0), ['0000000_15'])
        # LiDAR paired 0.9 s apart (visible not at exactly 1 Hz): one
        self.assertEqual(len(self.run_frames(stream(100, 1000), [0, 900], 2.0)), 1)
        # an interval of 0.7 s holds no instant at least half a step before its end
        self.assertEqual(self.run_frames(stream(100, 1000), [0, 700], 2.0), [])

    def test_cap_by_time_follows_a_slower_input(self):
        # cap 5 Hz: a 10 Hz input keeps every other sample, the same sensor at
        # 5 Hz keeps all of them (a 1-in-2 stride would halve it)
        fast = stream(100, 1000)
        self.assertEqual(self.run_frames(fast, [0, 1000], 5.0), ['0000000_%d' % n for n in (2, 4, 6, 8)])
        slow = stream(200, 1000)
        self.assertEqual(self.run_frames(slow, [0, 1000], 5.0), ['0000000_%d' % n for n in (1, 2, 3, 4)])
        slower = stream(1000 / 3, 1000)                 # 3 Hz, below the cap: both kept
        self.assertEqual(self.run_frames(slower, [0, 1000], 5.0), ['0000000_1', '0000000_2'])

    def test_rate_never_exceeds_the_cap(self):
        imu_like = stream(10, 10000)                    # 100 Hz, cap 2 Hz, paired at 1 Hz
        f = bh.IntermediateFrames(2.0)
        stored = []
        for k in range(11):
            _, items = f.on_paired(imu_like, k * 1000 * MS, k)
            stored += [x['ts'] for _, x in items] + [k * 1000 * MS]
        stored.sort()
        gaps = [(b - a) / MS for a, b in zip(stored, stored[1:])]
        self.assertEqual(min(gaps), 500.0)
        self.assertEqual(len(stored), 21)               # 10 s at 2 Hz + 1

    def test_first_paired_and_out_of_order(self):
        f = bh.IntermediateFrames(0)
        s = stream(100, 3000)
        self.assertEqual(f.on_paired(s, 1000 * MS, 'a'), (None, []))     # nothing before the first
        self.assertEqual(f.on_paired(s, 900 * MS, 'b'), (None, []))      # earlier sample: nothing
        frame, items = f.on_paired(s, 1200 * MS, 'c')
        self.assertEqual((frame, [x['ts'] // MS for _, x in items]), ('b', [1000, 1100]))

    def test_frame_of(self):
        self.assertEqual(bh.frame_of('0000012_5'), '0000012')
        self.assertEqual(bh.frame_of('0000012'), '0000012')
        self.assertEqual(bh.frame_of('1795000000123456789'), '1795000000123456789')

    def test_intermediate_follows_the_decision_on_its_frame(self):
        h = object.__new__(bh.GenericBufferHandler)
        h.store_data = True
        h.frame_gate = bh.FrameRecordGate(wait_sec=10, queued_wait_sec=10, label='test')
        out = []
        h.store_message = lambda msg, name, sync=None: out.append(name)
        h._store_if_recorded(Imu(), '0000003_15', {'role': 'intermediate'}, True)
        h._store_if_recorded(Imu(), '0000004_15', {'role': 'intermediate'}, True)
        self.assertEqual(out, [])
        h.frame_gate.on_record('0000003', True)
        h.frame_gate.on_record('0000004', False)        # frame 4 not recorded: neither its intermediates
        self.assertEqual(out, ['0000003_15'])

    def test_sync_info_keyed_by_the_stored_name(self):
        import json
        import threading
        from std_msgs.msg import String
        h = object.__new__(bh.GenericBufferHandler)
        h.data_topic = 'test'
        h._sync_info_lock = threading.Lock()
        h._sync_info_cache, h._sync_info_waiting = bh.OrderedDict(), bh.OrderedDict()
        h._sync_info_cb(String(json.dumps({'master_img_name': '0000003', 'frame_name': '0000003_5'})))
        h._sync_info_cb(String(json.dumps({'master_img_name': '0000004'})))
        self.assertEqual(list(h._sync_info_cache), ['0000003_5', '0000004'])


def store_handler(folder, store_raw):
    from cv_bridge import CvBridge
    h = object.__new__(bh.GenericBufferHandler)
    h.data_topic = 'test'
    h.storage_path = folder
    h.fsync_files = True
    h.store_raw = store_raw
    h.bridge = CvBridge()
    return h


class RawPixels(unittest.TestCase):
    """~store_raw: pixels as .npy (calibration mode), PNG otherwise."""

    def test_image_with_metadata_npy(self):
        import numpy as np
        import yaml
        m, _ = sim.Sim.visible(type('S', (), {'vis_clock': sim.Clock('utc', 0)})(), 3, 10**18, 20 * MS)
        with tempfile.TemporaryDirectory() as d:
            store_handler(d, True)._store_image_with_metadata(m, '0000003', {'role': 'master'})
            self.assertEqual(sorted(os.listdir(d)), ['0000003.npy', '0000003.yaml'])
            a = np.load(os.path.join(d, '0000003.npy'))
            self.assertEqual((a.shape, a.dtype), ((48, 64, 3), np.uint8))
            self.assertEqual(a.tobytes(), m.image.data)
            with open(os.path.join(d, '0000003.yaml')) as f:
                y = yaml.safe_load(f)
            self.assertEqual(y['image'], {'storage': 'npy', 'encoding': 'bgr8', 'width': 64, 'height': 48})
            self.assertEqual(y['img_name'], '0000003')

    def test_simple_image_npy_mono16(self):
        import numpy as np
        import yaml
        from sensor_msgs.msg import Image
        img = Image()
        img.height, img.width, img.encoding, img.step = 4, 8, 'mono16', 16
        vals = np.arange(32, dtype='<u2') * 1000
        img.data = vals.tobytes()
        with tempfile.TemporaryDirectory() as d:
            store_handler(d, True)._store_simple_image(img, '0000001_5', None)
            a = np.load(os.path.join(d, '0000001_5.npy'))
            self.assertEqual((a.shape, a.dtype.kind, a.dtype.itemsize), ((4, 8), 'u', 2))
            self.assertTrue((a.ravel() == vals).all())
            with open(os.path.join(d, '0000001_5.yaml')) as f:
                self.assertEqual(yaml.safe_load(f)['storage'], 'npy')

    def test_png_by_default(self):
        import yaml
        from sensor_msgs.msg import Image
        img = Image()
        img.height, img.width, img.encoding, img.step = 4, 8, 'mono8', 8
        img.data = bytes(range(32))
        with tempfile.TemporaryDirectory() as d:
            store_handler(d, False)._store_simple_image(img, '0000001', None)
            self.assertEqual(sorted(os.listdir(d)), ['0000001.png', '0000001.yaml'])
            with open(os.path.join(d, '0000001.yaml')) as f:
                self.assertNotIn('storage', yaml.safe_load(f))


class Retention(unittest.TestCase):
    def test_time_window_and_min_keep(self):
        b = bh.TimedBuffer(window_sec=1.0, max_size=100, min_keep=2)
        for i in range(10):
            b.add({'ts': i, 'arrival': i * 500 * MS, 'data': i})
        self.assertEqual([x['data'] for x in b.snapshot()], [7, 8, 9])
        b = bh.TimedBuffer(window_sec=1.0, max_size=100, min_keep=2)
        b.add({'ts': 0, 'arrival': 0, 'data': 0})
        b.add({'ts': 1, 'arrival': 10 * 10**9, 'data': 1})
        self.assertEqual(len(b.snapshot()), 2)       # a 1 Hz sensor keeps its last samples
        b = bh.TimedBuffer(window_sec=100.0, max_size=3)
        for i in range(10):
            b.add({'ts': i, 'arrival': i, 'data': i})
        self.assertEqual(len(b.snapshot()), 3)


if __name__ == '__main__':
    unittest.main(verbosity=2)
