#!/usr/bin/env python3
"""Unit tests of the MJPEG frame store and the rate counter (no ROS, no Flask).

    python3 -m unittest discover -s multiespectral_acquire_gui/test -p 'test_*.py'
"""
import os
import sys
import time
import unittest

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from multiespectral_acquire_gui.FreqCounter import FreqCounter  # noqa: E402
from multiespectral_acquire_gui.preview import FrameStore, fit_size, placeholder_jpeg  # noqa: E402


def decode(jpeg):
    return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_UNCHANGED)


class TestFitSize(unittest.TestCase):
    def test_only_shrinks_and_keeps_aspect(self):
        self.assertEqual(fit_size(1600, 1200, 800, 600), (800, 600))
        self.assertEqual(fit_size(2048, 128, 800, 600), (800, 50))
        self.assertEqual(fit_size(640, 512, 800, 600), (640, 512))
        self.assertEqual(fit_size(78, 32, 800, 600), (78, 32))       # LiDAR crop: browser scales it up


class TestFrameStore(unittest.TestCase):
    def setUp(self):
        self.calls = []

        def convert(msg):
            self.calls.append(msg)
            return None if msg == 'broken' else np.full((1200, 1600, 3), 128, np.uint8)
        self.store = FrameStore(convert, 800, 600, 80)

    def test_lazy_and_cached(self):
        self.assertEqual(self.store.jpeg(), (None, 0))
        self.store.put('frame1')
        self.store.put('frame2')                 # nobody looked at frame1: never converted
        self.assertEqual(self.calls, [])
        jpeg, seq = self.store.jpeg()
        self.assertEqual(seq, 2)
        self.assertEqual(decode(jpeg).shape[:2], (600, 800))
        self.assertEqual(self.store.jpeg(), (jpeg, 2))      # second viewer: cached
        self.assertEqual(self.calls, ['frame2'])

    def test_clear_and_failures(self):
        self.store.put('broken')
        self.assertEqual(self.store.jpeg(), (None, 1))
        self.assertEqual(self.store.failed, 1)
        self.store.put('ok')
        self.assertIsNotNone(self.store.jpeg()[0])
        self.store.clear()                       # LiDAR topic switched: old frame gone
        self.assertEqual(self.store.jpeg(), (None, 3))

    def test_placeholder(self):
        img = decode(placeholder_jpeg('waiting for images'))
        self.assertEqual(img.shape[:2], (270, 480))


class TestFreqCounter(unittest.TestCase):
    def test_rate_and_decay(self):
        c = FreqCounter(window_secs=2.0)
        c.tick()                                 # not started: ignored
        self.assertEqual(c.countItems(), 0)
        c.start()
        for _ in range(11):
            c.tick()
            time.sleep(0.02)
        self.assertAlmostEqual(c.getFreq(), 50, delta=15)
        self.assertEqual(c.countItems(), 11)
        time.sleep(0.4)                           # no messages: the rate decays
        self.assertLess(c.getFreq(), 30)
        self.assertGreater(c.secondsSinceLastTick(), 0.3)


if __name__ == '__main__':
    unittest.main()
