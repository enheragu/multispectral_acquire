#!/usr/bin/env python3
"""Smoke test of both camera GUIs against synthetic topics on a PRIVATE master.

    python3 smoke_test_gui.py [-v]            (in a sourced catkin workspace)

Needs the workspace with multiespectral_acquire (messages) and this package,
Flask + Flask-SocketIO, and roscore/roslaunch. It starts its own roscore on a
free port (never the robot's 11311: ROS_MASTER_URI is overridden for every
process it starts), synthetic_rig.py, and both GUIs with their production
launch files on ports GUI_SMOKE_PORTS (default 5151,5152; the production
GUIs use 5051/5052). Everything it started is stopped at the end.

Checks: page (HITOS layout: logo, title, stats strip, stream cards), MJPEG
frames, the Socket.IO stats message (storage, sync indicator per stream,
session), the recording buttons (the GUIs never publish the recording topics: Start/Stop call the
rig's recording owner service, here only the Fisheye one exists, so the
Multiespectral GUI must report it unavailable; NOT RECORDING on a rig whose
disk is not writable), the LiDAR selector.
With Chrome/Chromium installed it also checks the rendered page and, if
GUI_SMOKE_SHOTS=<dir> is set, saves desktop (dark, light) and phone
screenshots there.
"""
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
import unittest
import urllib.error
import urllib.request

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from headless_chrome import HeadlessChrome, find_chrome  # noqa: E402

PORTS = [int(p) for p in os.environ.get('GUI_SMOKE_PORTS', '5151,5152').split(',')]
MULTI, FISH = 'http://127.0.0.1:%d' % PORTS[0], 'http://127.0.0.1:%d' % PORTS[1]
SHOTS = os.environ.get('GUI_SMOKE_SHOTS', '')


def free_port():
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()
    return port


def http(url, data=None, timeout=5.0):
    req = urllib.request.Request(url, data=data, method='POST' if data is not None else 'GET')
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return r.status, r.read()


class SocketIOPoller:
    """Minimal Socket.IO v5 / Engine.IO v4 client over HTTP long-polling (stdlib)."""

    def __init__(self, base):
        self.base = base + '/socket.io/?EIO=4&transport=polling'
        _, body = http(self.base)
        self.sid = json.loads(body.decode()[1:])['sid']        # '0{"sid": ...}'
        self.url = self.base + '&sid=' + self.sid
        http(self.url, b'40')                                   # connect to namespace '/'

    def packets(self):
        _, body = http(self.url, timeout=30)
        return body.decode().split('\x1e')

    def emit(self, event, data):
        http(self.url, ('42' + json.dumps([event, data])).encode())

    def next_event(self, name, timeout=10.0, check=None):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for p in self.packets():
                if p.startswith('42'):
                    event, payload = json.loads(p[2:])
                    if event == name and (check is None or check(payload)):
                        return payload
        raise AssertionError('no %r event within %.0f s' % (name, timeout))


def mjpeg_frames(url, count, timeout=10.0):
    """First `count` JPEG parts of an MJPEG stream, decoded."""
    frames, buf = [], b''
    end = time.monotonic() + timeout
    with urllib.request.urlopen(url, timeout=timeout) as r:
        while len(frames) < count and time.monotonic() < end:
            buf += r.read1(65536)
            while True:
                start = buf.find(b'\xff\xd8')
                stop = buf.find(b'\r\n--frame', start)
                if start < 0 or stop < 0:
                    break
                frames.append(cv2.imdecode(np.frombuffer(buf[start:stop], np.uint8), cv2.IMREAD_COLOR))
                buf = buf[stop + 2:]
    return frames


class GuiSmokeTest(unittest.TestCase):
    procs = []

    @classmethod
    def start(cls, args, log):
        p = subprocess.Popen(args, env=cls.env, stdout=open(os.path.join(cls.tmp, log), 'w'),
                             stderr=subprocess.STDOUT, preexec_fn=os.setsid)
        cls.procs.append(p)
        return p

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp(prefix='gui_smoke_')
        cls.env = dict(os.environ, ROS_MASTER_URI='http://127.0.0.1:%d' % free_port(), ROS_HOSTNAME='127.0.0.1',
                       ROS_HOME=cls.tmp, ROS_LOG_DIR=cls.tmp, PYTHONUNBUFFERED='1')
        cls.env.pop('ROS_IP', None)
        os.environ.update({k: cls.env[k] for k in ('ROS_MASTER_URI', 'ROS_HOSTNAME', 'ROS_HOME', 'ROS_LOG_DIR')})
        os.environ.pop('ROS_IP', None)
        cls.start(['roscore', '-p', cls.env['ROS_MASTER_URI'].rsplit(':', 1)[1]], 'roscore.log')
        import rosgraph
        for _ in range(100):
            if rosgraph.is_master_online():
                break
            time.sleep(0.2)
        else:
            raise RuntimeError('private roscore did not start')
        # Recording switches as seen by a separate node (what the GUIs publish)
        import rospy
        from std_msgs.msg import Bool
        rospy.init_node('gui_smoke_test', anonymous=True, disable_signals=True)
        cls.published = {'/Multiespectral/recording_enabled': [], '/Fisheye/recording_enabled': []}
        cls.subs = [rospy.Subscriber(t, Bool, lambda m, t=t: cls.published[t].append(m.data)) for t in cls.published]
        cls.start([sys.executable, os.path.join(HERE, 'synthetic_rig.py'), '--owners', 'Fisheye'],
                  'synthetic_rig.log')
        cls.start(['roslaunch', 'multiespectral_acquire_gui', 'multiespectral_gui_launch.launch',
                   'flask_port:=%d' % PORTS[0]], 'gui_multiespectral.log')
        cls.start(['roslaunch', 'multiespectral_acquire_gui', 'fisheye_gui_launch.launch',
                   'flask_port:=%d' % PORTS[1]], 'gui_fisheye.log')
        for url in (MULTI, FISH):
            for _ in range(150):
                try:
                    if http(url + '/', timeout=2)[0] == 200:
                        break
                except Exception:
                    pass
                time.sleep(0.2)
            else:
                raise RuntimeError('GUI %s did not come up (logs in %s)' % (url, cls.tmp))
        time.sleep(6)          # a few frames, frame records and LWIR gaps

    @classmethod
    def tearDownClass(cls):
        for p in reversed(cls.procs):
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        for p in reversed(cls.procs):
            try:
                p.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
        if os.environ.get('GUI_SMOKE_KEEP_LOGS'):
            print('logs kept in', cls.tmp)
        else:
            shutil.rmtree(cls.tmp, ignore_errors=True)

    def stats(self, base, check=None):
        return SocketIOPoller(base).next_event('update_data', check=check)

    # ------------------------------------------------------------------
    def recording_publishers(self):
        import rosgraph
        pubs, _, _ = rosgraph.Master('/gui_smoke_test').getSystemState()
        return {t: sorted(n for topic, nodes in pubs if topic == t for n in nodes) for t in self.published}

    def test_1_nothing_published_at_start(self):
        self.assertEqual(self.published, {'/Multiespectral/recording_enabled': [], '/Fisheye/recording_enabled': []})
        # only the (synthetic) recording owner ever advertises a recording topic
        self.assertEqual(self.recording_publishers(),
                         {'/Multiespectral/recording_enabled': [], '/Fisheye/recording_enabled': ['/synthetic_rig']})

    def test_2_pages(self):
        _, page = http(MULTI + '/')
        page = page.decode()
        for text in ('<h1>Husky Acquisition GUI</h1>', 'Multispectral Camera System — ARVC/EEHA', 'arvc_logo.png',
                     'class="stat-group" data-stream="camera1"', 'LWIR Hz', 'LIDAR saved',
                     'data-stream="camera1"', 'LWIR Camera', 'Visible Camera', 'class="sync-pill"',
                     'id="lidar-topic-select"', '/Multiespectral/ouster/nearir_image_sync_cropped_sync'):
            self.assertIn(text, page)
        self.assertNotIn('Software', page)
        _, page = http(FISH + '/')
        for text in ('Fisheye Camera System — ARVC/EEHA', 'Frontal Camera', 'Frontal Hz', '/ouster/image3d_low_rate'):
            self.assertIn(text, page.decode())
        status, logo = http(MULTI + '/static/arvc_logo.png')
        self.assertEqual((status, logo[:4]), (200, b'\x89PNG'))
        with self.assertRaises(urllib.error.HTTPError):
            http(MULTI + '/stream/nope')

    def test_3_mjpeg(self):
        frames = mjpeg_frames(MULTI + '/stream/camera2', 2)
        self.assertEqual(len(frames), 2)
        self.assertEqual(frames[0].shape[:2], (600, 800))              # 1600x1200 shrunk, aspect kept
        self.assertFalse(np.array_equal(frames[0], frames[1]))         # a new frame, not a repeat
        lidar = mjpeg_frames(MULTI + '/stream/lidar', 1)[0]
        self.assertEqual(lidar.shape[:2], (32, 78))                    # small images are not scaled up

    def test_4_stats_multiespectral(self):
        d = self.stats(MULTI, check=lambda d: d['session']['recorded'] >= 3)
        self.assertEqual(d['recording']['status'], 'READY')
        self.assertEqual((d['storage']['level'], d['storage']['text'], d['storage']['free_gb']),
                         ('ok', 'DISK OK', 812.4))
        streams = {s['key']: s for s in d['streams']}
        self.assertTrue(all(s['flowing'] for s in streams.values()))
        pills = {k: {b['key']: (b['text'], b['level']) for b in s['health']} for k, s in streams.items()}
        self.assertEqual(pills['camera1']['time_domain'], ('ptp_utc', 'ok'))
        self.assertEqual(pills['camera1']['time_source'], ('header', 'ok'))
        self.assertIn(pills['camera1']['loss'][1], ('ok', 'warn'))      # 1 of 150 frames missing
        self.assertEqual(pills['camera2']['time_domain'], ('sw_calibrated', 'ok'))     # Basler: expected
        self.assertEqual(pills['lidar'], {'time_source': ('arrival', 'warn'), 'ptp': ('SLAVE', 'ok')})
        # one sync indicator per card: the worst item, every item in its title
        sync = {k: (s['sync']['level'], s['sync']['text']) for k, s in streams.items()}
        self.assertTrue(sync['camera1'] == ('ok', 'synced') or sync['camera1'][1].startswith('loss '), sync)
        self.assertEqual(sync['camera2'], ('ok', 'synced'))
        self.assertIn('SW clock', streams['camera2']['sync']['title'])
        self.assertIn('Clock: ptp_utc', streams['camera1']['sync']['title'])           # FLIR: PTP expected
        self.assertEqual(sync['lidar'], ('warn', 'arrival pairing'))
        self.assertIn('Ouster PTP: SLAVE', streams['lidar']['sync']['title'])
        se = d['session']
        self.assertEqual(se['name'], 'mult_30-11-2026_10h00m')
        self.assertGreaterEqual(se['not_written'].get('disk_not_writable', 0) + se['recorded'], 3)
        self.assertNotIn('software', se)

    def test_5_frame_loss_counted(self):
        # 30 Hz with one gap every 150 frames (0.67 %, above the 0.5 % default): after >5 s at
        # least one lost frame, and the LWIR card's sync indicator says so
        def lwir_loss(d):
            return next(b for b in d['streams'][0]['health'] if b['key'] == 'loss')
        d = self.stats(MULTI, check=lambda d: lwir_loss(d)['level'] == 'warn')
        loss = lwir_loss(d)
        self.assertTrue(loss['text'].endswith('%'))
        self.assertIn('lost', loss['title'])
        self.assertEqual(d['streams'][0]['sync']['level'], 'warn')
        self.assertTrue(d['streams'][0]['sync']['text'].startswith('loss '))

    def test_6_stats_fisheye(self):
        d = self.stats(FISH)
        self.assertEqual((d['storage']['level'], d['storage']['text']), ('bad', 'NO DISK'))
        self.assertEqual(d['session']['name'], None)                      # no session_metadata node
        pills = {b['key']: b['text'] for b in d['streams'][0]['health']}
        self.assertEqual(pills, {'time_domain': 'sw_calibrated', 'time_source': 'header'})
        self.assertEqual([s['sync']['level'] for s in d['streams']], ['ok', 'ok', 'ok'])   # Basler SW clock expected

    def test_7_recording_buttons(self):
        self.assertIsNone(self.stats(FISH)['recording']['enabled'])     # unknown until the owner publishes
        answer = json.loads(http(FISH + '/start', b'')[1])
        self.assertEqual(answer, {'success': True, 'message': 'Fisheye recording enabled'})
        d = self.stats(FISH, check=lambda d: d['recording']['enabled'])
        self.assertEqual(d['recording']['status'], 'NOT RECORDING')      # disk not writable
        http(FISH + '/stop', b'')
        self.stats(FISH, check=lambda d: d['recording']['enabled'] is False)
        # no owner on the Multiespectral rig: refused with a message, nothing published
        answer = json.loads(http(MULTI + '/start', b'')[1])
        self.assertFalse(answer['success'])
        self.assertIn('not available', answer['message'])
        time.sleep(0.5)
        self.assertEqual(self.published['/Fisheye/recording_enabled'], [True, False])
        self.assertEqual(self.published['/Multiespectral/recording_enabled'], [])
        self.assertEqual(self.recording_publishers()['/Multiespectral/recording_enabled'], [])

    def test_8_lidar_selector(self):
        sio = SocketIOPoller(MULTI)
        sio.emit('change_lidar_topic', {'topic': '/not/an/option'})
        sio.emit('change_lidar_topic', {'topic': '/Multiespectral/ouster/range_image_sync_cropped_sync'})
        d = sio.next_event('update_data', check=lambda d: 'range' in d['lidar']['topic'])
        self.assertEqual(d['lidar']['topic'], '/Multiespectral/ouster/range_image_sync_cropped_sync')
        sio.emit('change_lidar_topic', {'topic': '/Multiespectral/ouster/reflec_image_sync_cropped_sync'})
        sio.next_event('update_data', check=lambda d: 'reflec' in d['lidar']['topic'])

    @unittest.skipUnless(find_chrome(), 'no Chrome/Chromium: rendered page not checked')
    def test_9_browser(self):
        js_state = ('JSON.stringify({status: document.getElementById("recording-status").textContent,'
                    ' disk: document.getElementById("storage-status").textContent,'
                    ' sync: [...document.querySelectorAll(".sync-pill")].map(p => p.dataset.level + ":" + p.textContent),'
                    ' saved: [...document.querySelectorAll(".stat-saved")].map(e => e.textContent),'
                    ' hz: [...document.querySelectorAll(".stat-hz")].map(e => e.textContent),'
                    ' folder: document.getElementById("session-folder").textContent,'
                    ' theme: document.documentElement.dataset.theme,'
                    ' overflow: document.documentElement.scrollWidth > window.innerWidth,'
                    ' labels: [...document.querySelectorAll(".stat-label")].every(l => l.scrollWidth <= l.clientWidth + 1),'
                    ' images: [...document.images].map(i => i.naturalWidth)})')
        for name, url, width, height, theme in (('multiespectral_desktop_dark', MULTI, 1280, 900, None),
                                                ('multiespectral_desktop_light', MULTI, 1280, 900, 'light'),
                                                ('multiespectral_phone_dark', MULTI, 390, 844, None),
                                                ('fisheye_desktop_dark', FISH, 1280, 900, None)):
            with HeadlessChrome(width, height) as c:
                c.open(url + '/', wait=1)
                c.evaluate("localStorage.setItem('theme', '%s')" % theme if theme else "localStorage.clear()")
                c.call('Page.reload')
                c.sleep(3)
                for _ in range(10):       # 1 Hz synthetic streams: allow for a late tick
                    state = json.loads(c.evaluate(js_state))
                    if url != MULTI or (state['status'] == 'READY' and '—' not in state['hz']):
                        break
                    c.sleep(0.5)
                self.assertEqual(c.console, [], name)
                self.assertTrue(all(w > 0 for w in state['images']), (name, state))
                self.assertEqual(state['theme'], theme or 'dark', name)            # dark unless chosen
                self.assertFalse(state['overflow'], name)                          # no sideways scrolling
                self.assertTrue(state['labels'] or width < 600, (name, state))     # stats labels fit
                self.assertEqual(len(state['sync']), 3, state)
                self.assertEqual(len(set(state['saved'])), 1, state)               # the rig saves the same frames
                if url == MULTI:
                    self.assertEqual(state['status'], 'READY')
                    self.assertEqual(state['disk'], 'DISK OK')
                    self.assertEqual(state['sync'][1:], ['ok:synced', 'warn:arrival pairing'])
                    self.assertEqual(state['folder'], 'mult_30-11-2026_10h00m')
                else:
                    self.assertEqual((state['disk'], state['folder']), ('NO DISK', 'unknown'))
                if SHOTS:
                    os.makedirs(SHOTS, exist_ok=True)
                    c.screenshot(os.path.join(SHOTS, 'gui_%s.png' % name))


if __name__ == '__main__':
    unittest.main()
