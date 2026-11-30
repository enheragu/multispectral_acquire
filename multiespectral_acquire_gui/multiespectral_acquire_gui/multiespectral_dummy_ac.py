#!/usr/bin/env python3
# encoding: utf-8
"""Demo back end without ROS (used by multiespectral_control.py when rospy
cannot be imported): synthetic frames and health values with the same
interface and stats message as RosMultiespectralAcquire, to work on the page
without a robot:

    FLASK_PORT=5151 python3 -m multiespectral_acquire_gui.multiespectral_control
"""

import threading
import time

import cv2
import numpy as np

from multiespectral_acquire_gui.FreqCounter import FreqCounter
from multiespectral_acquire_gui.health import (FrameLossCounter, SessionCounter, acquisition_status,
                                               ptp_guard_badge, storage_summary, sync_summary,
                                               time_domain_badge, time_source_badge)
from multiespectral_acquire_gui.preview import FrameStore

STREAMS = (('camera1', 'LWIR Camera (demo)', (640, 512)),
           ('camera2', 'Visible Camera (demo)', (800, 600)),
           ('lidar', 'LIDAR Image (demo)', (128, 32)))


def demo_frame(name, size, k):
    """Moving diagonal stripes with the stream name and frame number."""
    w, h = size
    img = ((np.indices((h, w)).sum(0) * 2 + k * 8) % 256).astype(np.uint8)
    img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    if h >= 64:
        cv2.putText(img, '%s #%d' % (name, k), (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    return img


class DummyMultiespectralAcquire:
    def __init__(self, socketio):
        self.socketio = socketio
        self.gui_title = 'Husky Acquisition GUI'
        self.gui_subtitle = 'Demo back end (no ROS) — ARVC/EEHA'
        self.lidar_topic_options = [{'topic': '/demo/reflec_image', 'label': 'Reflectivity Image'},
                                    {'topic': '/demo/range_image', 'label': 'Range Image'}]
        self.current_lidar_topic = self.lidar_topic_options[0]['topic']
        self._recording_enabled = False
        self._rates = {key: FreqCounter() for key, _, _ in STREAMS}
        self._frames = {key: FrameStore(lambda img: img) for key, _, _ in STREAMS}
        for rate in self._rates.values():
            rate.start()
        self._loss = FrameLossCounter()
        self._session = SessionCounter()
        self._session.set_folder('/demo/images_eeha/mult_demo_session', time.time())
        self._running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    # -- interface of RosMultiespectralAcquire --------------------------------
    def set_recording(self, enabled):
        self._recording_enabled = bool(enabled)
        print('[DummyMultiespectralAcquire] Recording %s' % ('ENABLED' if enabled else 'DISABLED'))
        return {'success': True, 'message': 'demo: recording %s' % ('enabled' if enabled else 'disabled')}

    def enable_recording(self):
        return self.set_recording(True)

    def disable_recording(self):
        return self.set_recording(False)

    def toggle_recording(self):
        return self.set_recording(not self._recording_enabled)

    def change_lidar_topic(self, data):
        topic = (data or {}).get('topic', '')
        if topic in [o['topic'] for o in self.lidar_topic_options]:
            self.current_lidar_topic = topic
            return True
        return False

    def stream_names(self):
        return [key for key, _, _ in STREAMS]

    def stream_info(self):
        return [{'key': key, 'name': name, 'short': name.split()[0], 'topic': self._topic(key)}
                for key, name, _ in STREAMS]

    def get_frame(self, key):
        return self._frames[key].jpeg()

    def stop(self):
        self._running = False

    # -- demo data --------------------------------------------------------------
    def _topic(self, key):
        return self.current_lidar_topic if key == 'lidar' else '/demo/%s/image_with_metadata_sync' % key

    def _health(self, key, now):
        if key == 'camera1':
            return [time_domain_badge('ptp_utc'), time_source_badge('header'), self._loss.badge(now, 30.0)]
        if key == 'camera2':
            return [time_domain_badge('sw_calibrated', ('sw_calibrated',)), time_source_badge('header')]
        return [time_source_badge('header'),
                ptp_guard_badge({'port_state': 'SLAVE', 'gm_present': True, 'master_offset_ns': 85, 'ok': True,
                                 'resyncs': 0}, 1.0, 35.0)]

    def _stream(self, key, name, now):
        badges = self._health(key, now)
        return {'key': key, 'name': name, 'topic': self._topic(key), 'hz': round(self._rates[key].getFreq(), 2),
                'frames': self._rates[key].countItems(), 'flowing': True, 'health': badges,
                'sync': sync_summary(badges, True)}

    def status(self):
        now = time.monotonic()
        storage = storage_summary('OK', True, {'free_gb': 812.4, 'total_gb': 916.8, 'detail': '',
                                               'mount': '/demo/data'}, 1.0, 15.0)
        label, detail = acquisition_status(self._recording_enabled, True, storage)
        session = self._session.summary()
        session.update(counting=True)
        return {
            'gui_title': self.gui_title,
            'recording': {'enabled': self._recording_enabled, 'status': label, 'detail': detail},
            'storage': storage,
            'session': session,
            'streams': [self._stream(key, name, now) for key, name, _ in STREAMS],
            'lidar': {'topic': self.current_lidar_topic, 'options': self.lidar_topic_options},
        }

    def _run(self):
        k = 0
        while self._running:
            for key, name, size in STREAMS:
                self._frames[key].put(demo_frame(name, size, k))
                self._rates[key].tick()
            for i in range(30):                     # one LWIR frame lost every ~50 s
                self._loss.add(k * 30 + i + (k // 50), time.monotonic())
            self._session.on_record({'img_name': '%07d' % k, 'recorded': self._recording_enabled,
                                     'reason': 'written' if self._recording_enabled else 'recording_off'},
                                    time.time())
            self.socketio.emit('update_data', self.status())
            k += 1
            time.sleep(1.0)
