#!/usr/bin/env python3
"""Unit tests of check_capture.py on small synthetic sessions (no ROS):
C7 tells a sensor gap (no closer sample existed) from a mis-pairing, C6
reports partial LiDAR scans and fails only when there are too many.

    python3 test/test_check_capture.py
"""
import os
import subprocess
import sys
import tempfile
import unittest

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CHECK = os.path.join(HERE, 'check_capture.py')
T0 = 1796053200000000000
S = 1000000000
MS = 1000000
N = 20                              # master frames, 1 Hz
EXP = 10 * MS
SPAN, OFFSET = 7643648, 51400000    # crop-box sweep span and scan-centre offset of a complete scan


def name(i):
    return '%07d' % i


def target(i):
    return T0 + i * S + EXP // 2


def write(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        yaml.safe_dump(data, f)


def follower(i, stamp):
    return {'header': {'stamp': stamp},
            'sync': {'role': 'follower', 'master_img_name': name(i), 'target_ns': target(i),
                     'matched_stamp_ns': stamp, 'delta_ns': stamp - target(i), 'time_source': 'header'}}


class Session:
    """visible master frames plus the folders a test adds."""

    def __init__(self, root):
        self.root = root
        for i in range(N):
            stamp = T0 + i * S
            write(self.path('visible', i), {
                'header': {'stamp': stamp}, 'exposure_time': EXP, 'img_name': name(i), 'img_pair_name': name(i),
                'sync': {'role': 'master', 'time_source': 'header', 'target_ns': stamp + EXP // 2}})

    def path(self, folder, i):
        return os.path.join(self.root, folder, name(i) + '.yaml')

    def slow(self, folder, samples, paired, csv_samples=None):
        """samples: stamps the sensor produced; paired: frame -> stamp stored
        (default: the closest sample); csv_samples: rows of the sensor's log."""
        for i in range(N):
            stamp = paired.get(i, min(samples, key=lambda s: abs(s - target(i))))
            write(self.path(folder, i), follower(i, stamp))
        if csv_samples is None:
            return
        if folder == 'gnss':
            path = os.path.join(self.root, 'gnss_nmea', 'sentences.csv')
            head = 'header_stamp_ns,arrival_ns,time_source,header.seq,header.frame_id,sentence\n'
            rows = ['%d,%d,header,%d,gps_link,"$GPZDA,,,,,,*48"\n%d,%d,header,%d,gps_link,"$GPGGA,,,,,,0,,,,,,,,,*4A"\n'
                    % (s - 9 * MS, s - 9 * MS + 1000, 2 * k, s, s + 1000, 2 * k + 1) for k, s in enumerate(csv_samples)]
        else:
            path = os.path.join(self.root, folder, 'samples.csv')
            head = 'header_stamp_ns,arrival_ns,time_source,seq\n'
            rows = ['%d,%d,header,%d\n' % (s, s + 1000, k) for k, s in enumerate(csv_samples)]
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w') as f:
            f.write(head + ''.join(rows))

    def lidar(self, spans):
        for i in range(N):
            span = spans.get(i, SPAN)
            t_min = OFFSET - SPAN // 2
            write(self.path('lidar_pointcloud', i), dict(follower(i, target(i)), timestamp=target(i) - OFFSET, sync=dict(
                follower(i, target(i))['sync'], scan_stamp_ns=target(i) - OFFSET, fov_t_min_ns=t_min,
                fov_t_max_ns=t_min + span, scan_offset_ns=t_min + span // 2)))

    def check(self, only):
        r = subprocess.run([sys.executable, CHECK, self.root, '--only', only], capture_output=True, text=True)
        return r.returncode, r.stdout


class SlowSensorGaps(unittest.TestCase):
    """C7: GNSS at 1 Hz, 350 ms after each target (bound 600 ms)."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.s = Session(self.tmp.name)
        self.samples = [target(i) + 350 * MS for i in range(N)]

    def line(self, out, folder):
        return next(x for x in out.splitlines() if x.startswith('C7') and ' %s: ' % folder in x)

    def test_lost_epoch_in_the_log_is_a_gap(self):
        lost = [s for i, s in enumerate(self.samples) if i != 10]
        self.s.slow('gnss', lost, {}, csv_samples=lost)
        rc, out = self.s.check('C7')
        line = self.line(out, 'gnss')
        self.assertEqual(rc, 0, out)
        self.assertIn('PASS', line)
        self.assertIn('1 beyond the bound with no closer sample', line)
        self.assertIn('0000010 -650.0 ms (samples 2.00 s apart)', line)
        self.assertIn('gnss_nmea/sentences.csv GGA rows', line)

    def test_closer_sample_in_the_log_is_a_mis_pairing(self):
        self.s.slow('gnss', self.samples, {10: self.samples[9]}, csv_samples=self.samples)
        rc, out = self.s.check('C7')
        self.assertEqual(rc, 1, out)
        self.assertIn("('0000010', 'delta -650.0 ms, a sample 350.0 ms from the target exists')", self.line(out, 'gnss'))

    def test_no_known_sample_after_the_target_fails(self):
        self.s.slow('gnss', self.samples[:-1], {}, csv_samples=self.samples[:-1])
        rc, out = self.s.check('C7')
        self.assertEqual(rc, 1, out)
        self.assertIn('no known sample after the target', self.line(out, 'gnss'))

    def test_without_a_log_the_stored_frames_decide(self):
        lost = [s for i, s in enumerate(self.samples) if i != 10]
        self.s.slow('dht22', lost, {})
        rc, out = self.s.check('C7')
        self.assertEqual(rc, 0, out)
        self.assertIn('samples from the stored frames', self.line(out, 'dht22'))
        # frame 11 stored the sample that was closer to frame 10's target
        self.s.slow('dht22', self.samples, {10: self.samples[9], 11: self.samples[10]})
        rc, out = self.s.check('C7')
        self.assertEqual(rc, 1, out)
        self.assertIn('a sample 350.0 ms from the target exists', self.line(out, 'dht22'))

    def test_imu_samples_csv(self):
        imu = [T0 + k * 50 * MS for k in range(N * 20 + 5)]            # 20 Hz, bound 35 ms
        self.s.slow('imu_um7', imu, {7: target(7) - 40 * MS - 2 * MS}, csv_samples=imu)
        rc, out = self.s.check('C7')
        self.assertEqual(rc, 1, out)
        self.assertIn("'0000007', 'delta -42.0 ms, a sample", self.line(out, 'imu_um7'))
        # the same frame when the IMU really sent nothing for 100 ms around the target
        gap = [s for s in imu if not target(7) - 40 * MS < s < target(7) + 60 * MS]
        self.s.slow('imu_um7', gap, {}, csv_samples=gap)
        rc, out = self.s.check('C7')
        self.assertEqual(rc, 0, out)
        self.assertIn('imu_um7/samples.csv and the stored frames', self.line(out, 'imu_um7'))


class PartialScans(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.s = Session(self.tmp.name)

    def test_one_partial_scan_is_reported_not_failed(self):
        self.s.lidar({4: 3900000})
        rc, out = self.s.check('C6')
        self.assertEqual(rc, 0, out)
        self.assertIn('scan-centre offset min 51.4 med 51.4 max 51.4 ms (n=19)', out)
        self.assertIn('partial scans (span < median - 1.0 ms, at most 1 allowed): 1 of 20, 0000004 span 3.9 '
                      'offset 49.5 ms', out)

    def test_more_than_one_percent_partial_fails(self):
        self.s.lidar({4: 3900000, 9: 5000000})
        rc, out = self.s.check('C6')
        self.assertEqual(rc, 1, out)
        self.assertIn('C6   FAIL', out)
        self.assertIn('2 of 20', out)


if __name__ == '__main__':
    unittest.main()
