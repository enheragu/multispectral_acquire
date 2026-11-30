#!/usr/bin/env python3
"""Unit tests of the GUI health summaries (health.py; no ROS, no Flask).

    python3 -m unittest discover -s multiespectral_acquire_gui/test -p 'test_*.py'
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from multiespectral_acquire_gui import health  # noqa: E402


class TestFrameLoss(unittest.TestCase):
    def test_gaps_are_lost_frames(self):
        c = health.FrameLossCounter(window_s=60)
        for t, fc in enumerate([10, 11, 13, 14, 18]):         # 12, 15, 16, 17 missing
            c.add(fc, t * 0.1)
        s = c.summary(1.0)
        self.assertEqual((s['received'], s['lost'], s['restarts']), (5, 4, 0))
        self.assertAlmostEqual(s['loss_pct'], 100.0 * 4 / 9)

    def test_restart_and_wrap_count_no_loss(self):
        c = health.FrameLossCounter()
        for t, fc in enumerate([65534, 65535, 1, 2, 2, 3]):    # 16-bit block id wrap, repeated value
            c.add(fc, t)
        s = c.summary(6)
        self.assertEqual((s['lost'], s['restarts']), (0, 2))

    def test_huge_jump_is_a_restart(self):
        c = health.FrameLossCounter(max_jump=10000)
        c.add(5, 0)
        c.add(5 + 10 ** 9, 1)
        self.assertEqual((c.summary(2)['lost'], c.restarts), (0, 1))

    def test_window(self):
        c = health.FrameLossCounter(window_s=10)
        c.add(1, 0)
        c.add(3, 1)                                           # 1 lost at t=1
        for t in range(2, 30):
            c.add(t + 2, t)
        s = c.summary(29.5)
        self.assertEqual(s['lost'], 0)                       # old loss left the window
        self.assertEqual(s['total_lost'], 1)
        self.assertEqual(c.summary(1000)['loss_pct'], None)  # nothing in the window

    def test_badge_levels(self):
        c = health.FrameLossCounter(warn_pct=0.5)
        self.assertEqual(c.badge(0)['level'], 'unknown')
        for t in range(300):
            c.add(t, t * 0.03)
        self.assertEqual(c.badge(9)['level'], 'ok')
        c.add(301, 9.1)                                       # 1 lost of 302: 0.33 %, below the threshold
        b = c.badge(9.2, raw_hz=29.9)
        self.assertEqual((b['level'], b['text']), ('ok', '0.33 %'))
        self.assertIn('29.9 Hz', b['title'])
        c.add(303, 9.2)                                       # 2 lost of 304: 0.66 %
        b = c.badge(9.3)
        self.assertEqual((b['level'], b['short']), ('warn', 'loss 0.7 %'))
        for t in range(10):
            c.add(400 + 20 * t, 9.3 + t * 0.03)              # big gaps: degraded, never red (images still arrive)
        self.assertEqual(c.badge(10)['level'], 'warn')


class TestTimeBadges(unittest.TestCase):
    def test_time_domain(self):
        self.assertEqual(health.time_domain_badge('ptp_utc')['level'], 'ok')
        self.assertEqual(health.time_domain_badge('ptp_tai_corrected')['level'], 'ok')
        self.assertEqual(health.time_domain_badge('sw_calibrated')['level'], 'warn')     # PTP expected (default)
        self.assertEqual(health.time_domain_badge('uncalibrated')['level'], 'bad')
        self.assertEqual(health.time_domain_badge('something_new')['level'], 'warn')
        self.assertEqual(health.time_domain_badge(None)['level'], 'unknown')

    def test_time_domain_against_expected(self):
        basler = health.expected_time_domains('sw_calibrated')
        flir = health.expected_time_domains('ptp_utc, ptp_tai_corrected')
        self.assertEqual((basler, flir), (('sw_calibrated',), ('ptp_utc', 'ptp_tai_corrected')))
        self.assertEqual(health.expected_time_domains(''), health.PTP_DOMAINS)
        self.assertEqual(health.expected_time_domains(['sw_calibrated']), ('sw_calibrated',))
        ok = health.time_domain_badge('sw_calibrated', basler)                # Basler: SW clock by design
        self.assertEqual(ok['level'], 'ok')
        self.assertIn('SW clock', ok['title'])
        self.assertIn('expected for this camera', ok['title'])
        fell_back = health.time_domain_badge('sw_calibrated', flir)           # FLIR lost PTP
        self.assertEqual((fell_back['level'], fell_back['short']), ('warn', 'SW clock'))
        self.assertIn('expected on ptp_utc / ptp_tai_corrected', fell_back['title'])
        self.assertEqual(health.time_domain_badge('ptp_utc', basler)['level'], 'ok')   # PTP is never worse
        for expected in (basler, flir):
            self.assertEqual(health.time_domain_badge('uncalibrated', expected)['level'], 'bad')

    def test_time_source(self):
        self.assertEqual(health.time_source_badge('header')['level'], 'ok')
        self.assertEqual(health.time_source_badge('arrival')['level'], 'warn')
        self.assertEqual(health.time_source_badge(None)['text'], '—')

    def test_ptp_guard(self):
        ok = {'port_state': 'SLAVE', 'gm_present': True, 'master_offset_ns': 85, 'ok': True, 'resyncs': 0}
        self.assertEqual(health.ptp_guard_badge(ok, 1, 35)['level'], 'ok')
        self.assertEqual(health.ptp_guard_badge(ok, 60, 35)['text'], 'guard silent')
        self.assertEqual(health.ptp_guard_badge(None, None, 35)['level'], 'unknown')
        far = dict(ok, ok=False, master_offset_ns=-2.5e9)
        self.assertEqual(health.ptp_guard_badge(far, 1, 35)['text'], 'off by -2.500 s')
        years = dict(far, master_offset_ns=-77.1e15)
        self.assertEqual(health.ptp_guard_badge(years, 1, 35)['level'], 'bad')
        self.assertEqual(health.ptp_guard_badge(dict(ok, ok=False, port_state='LISTENING'), 1, 35)['text'],
                         'LISTENING')
        self.assertEqual(health.ptp_guard_badge({'error': 'timed out'}, 1, 35)['text'], 'no answer')


class TestSyncIndicator(unittest.TestCase):
    PTP_OK = {'port_state': 'SLAVE', 'gm_present': True, 'master_offset_ns': 85, 'ok': True, 'resyncs': 0}

    def test_all_good(self):
        badges = [health.time_domain_badge('ptp_utc'), health.time_source_badge('header')]
        s = health.sync_summary(badges, True)
        self.assertEqual((s['level'], s['text']), ('ok', 'synced'))
        self.assertIn('Clock: ptp_utc', s['title'])
        self.assertIn('Pairing: header', s['title'])

    def test_degraded(self):
        s = health.sync_summary([health.time_domain_badge('sw_calibrated'), health.time_source_badge('header')], True)
        self.assertEqual((s['level'], s['text']), ('warn', 'SW clock'))                 # on a PTP camera
        s = health.sync_summary([health.time_domain_badge('sw_calibrated', ('sw_calibrated',)),
                                 health.time_source_badge('header')], True)
        self.assertEqual((s['level'], s['text']), ('ok', 'synced'))                     # on a Basler
        self.assertIn('SW clock', s['title'])
        s = health.sync_summary([health.time_source_badge('arrival'),
                                 health.ptp_guard_badge(self.PTP_OK, 1, 35)], True)
        self.assertEqual((s['level'], s['text']), ('warn', 'arrival pairing'))
        s = health.sync_summary([health.time_domain_badge('sw_calibrated'), health.time_source_badge('arrival')], True)
        self.assertEqual((s['level'], s['text']), ('warn', 'SW clock +1'))
        s = health.sync_summary([health.time_domain_badge(None)], True)        # not reported yet
        self.assertEqual((s['level'], s['text']), ('warn', 'clock?'))

    def test_bad(self):
        s = health.sync_summary([health.time_domain_badge('uncalibrated'), health.time_source_badge('arrival')], True)
        self.assertEqual((s['level'], s['text']), ('bad', 'uncalibrated +1'))
        unlocked = dict(self.PTP_OK, ok=False, port_state='LISTENING')
        s = health.sync_summary([health.ptp_guard_badge(unlocked, 1, 35)], True)
        self.assertEqual((s['level'], s['text']), ('bad', 'PTP unlocked'))
        s = health.sync_summary([health.time_domain_badge('ptp_utc')], False)  # no images: no data
        self.assertEqual((s['level'], s['text']), ('bad', 'no images'))
        self.assertIn('Clock: ptp_utc', s['title'])

    def test_nothing_configured(self):
        self.assertEqual(health.sync_summary([], True)['level'], 'ok')


class TestStorage(unittest.TestCase):
    INFO = {'free_gb': 812.44, 'total_gb': 916.8, 'detail': '', 'mount': '/media/administrator/data'}

    def test_unknown_until_first_message(self):
        s = health.storage_summary(None, None, None, None, 15)
        self.assertEqual((s['known'], s['level'], s['text'], s['stale']), (False, 'unknown', 'DISK ?', False))

    def test_states(self):
        s = health.storage_summary('OK', True, self.INFO, 2, 15)
        self.assertEqual((s['level'], s['text'], s['free_gb']), ('ok', 'DISK OK', 812.4))
        s = health.storage_summary('LOW_SPACE', True, dict(self.INFO, free_gb=12), 2, 15)
        self.assertEqual((s['level'], s['text']), ('warn', 'LOW SPACE'))
        for status, text in (('NO_DISK', 'NO DISK'), ('READ_ONLY', 'READ-ONLY'), ('ERROR', 'DISK ERROR')):
            s = health.storage_summary(status, False, {'detail': 'x'}, 2, 15)
            self.assertEqual((s['level'], s['text']), ('bad', text))
        # not writable is red whatever the status says: nothing is being written
        self.assertEqual(health.storage_summary('LOW_SPACE', False, self.INFO, 2, 15)['level'], 'bad')

    def test_silent_monitor(self):
        s = health.storage_summary('OK', True, self.INFO, 40, 15)
        self.assertEqual((s['stale'], s['level'], s['text']), (True, 'warn', 'DISK SILENT'))


class TestAcquisitionStatus(unittest.TestCase):
    OK = {'writable': True, 'status': 'OK', 'detail': ''}

    def test_hitos_states(self):
        self.assertEqual(health.acquisition_status(False, False, self.OK)[0], 'IDLE')
        self.assertEqual(health.acquisition_status(False, True, self.OK)[0], 'READY')
        self.assertEqual(health.acquisition_status(True, True, self.OK)[0], 'RECORDING')
        self.assertEqual(health.acquisition_status(True, False, self.OK)[0], 'RECORDING REQUESTED')

    def test_not_writable_while_recording(self):
        nodisk = {'writable': False, 'status': 'NO_DISK', 'detail': 'nothing mounted'}
        label, detail = health.acquisition_status(True, True, nodisk)
        self.assertEqual(label, 'NOT RECORDING')
        self.assertIn('NO_DISK', detail)
        self.assertIn('nothing mounted', detail)
        self.assertEqual(health.acquisition_status(False, True, nodisk)[0], 'READY')
        # no storage monitor (never heard of): as before, assumed writable
        self.assertEqual(health.acquisition_status(True, True, {'writable': None})[0], 'RECORDING')

    def test_recording_state_unknown(self):
        label, detail = health.acquisition_status(None, True, self.OK)
        self.assertEqual(label, 'READY')
        self.assertIn('unknown', detail)
        self.assertEqual(health.acquisition_status(None, False, self.OK)[0], 'IDLE')


class TestSession(unittest.TestCase):
    def test_counts_per_session(self):
        s = health.SessionCounter()
        s.set_folder('/data/images_eeha/mult_a', 100.0)
        s.on_record({'img_name': '0000001', 'recorded': True, 'reason': 'written'}, 101)
        s.on_record({'img_name': '0000002', 'recorded': False, 'reason': 'recording_off'}, 102)
        s.on_record({'img_name': '0000003', 'recorded': False, 'reason': 'disk_not_writable'}, 103)
        s.on_record({'img_name': '0000004', 'recorded': True, 'reason': 'written'}, 104)
        out = s.summary()
        self.assertEqual((out['name'], out['recorded'], out['last_frame'], out['since']),
                         ('mult_a', 2, '0000004', 100.0))
        self.assertEqual(out['not_written'], {'disk_not_writable': 1})
        s.set_folder('/data/images_eeha/mult_a', 200.0)       # same folder: keeps counting
        self.assertEqual(s.summary()['recorded'], 2)
        s.set_folder('/data/images_eeha/mult_b', 300.0)       # relaunched capture: new session
        out = s.summary()
        self.assertEqual((out['name'], out['recorded'], out['since'], out['not_written']), ('mult_b', 0, 300.0, {}))


if __name__ == '__main__':
    unittest.main()
