#!/usr/bin/env python3
# encoding: utf-8
"""Latest-frame store behind the MJPEG preview streams (no ROS imports).

The GUI shows a live preview of each stream as MJPEG (multipart/x-mixed-replace,
see multiespectral_control.py /stream/<name>) instead of pushing base64 images
over Socket.IO: a viewer that cannot keep up just skips frames, nothing queues
up on the server, and Socket.IO only carries the small stats message.
"""

import threading

import cv2
import numpy as np


def fit_size(width, height, max_width, max_height):
    """Size that fits (width, height) inside (max_width, max_height) keeping
    the aspect ratio. Only shrinks: small images (LiDAR crops) are scaled up
    by the browser, not by the server."""
    if width <= 0 or height <= 0:
        return width, height
    scale = min(1.0, max_width / float(width), max_height / float(height))
    return max(1, int(round(width * scale))), max(1, int(round(height * scale)))


def encode_jpeg(image, max_width, max_height, quality):
    """JPEG bytes of a BGR or grayscale uint8 image, shrunk to fit; None on failure."""
    if image is None or image.size == 0:
        return None
    h, w = image.shape[:2]
    size = fit_size(w, h, max_width, max_height)
    if size != (w, h):
        image = cv2.resize(image, size, interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    return buf.tobytes() if ok else None


def placeholder_jpeg(text, width=480, height=270):
    """Dark JPEG with a centred message, served while a stream has no frame."""
    img = np.full((height, width, 3), 32, np.uint8)
    font, scale, thick = cv2.FONT_HERSHEY_SIMPLEX, 0.7, 1
    (tw, th), _ = cv2.getTextSize(text, font, scale, thick)
    cv2.putText(img, text, ((width - tw) // 2, (height + th) // 2), font, scale, (150, 150, 150), thick,
                cv2.LINE_AA)
    return encode_jpeg(img, width, height, 80)


class FrameStore:
    """Latest frame of one preview stream, converted and JPEG-encoded on demand.

    put() (ROS callback) only keeps a reference to the newest message; the
    conversion and the JPEG encoding happen the first time a viewer asks for
    that frame (jpeg()) and the result is cached for the other viewers. So a
    stream nobody watches costs no conversion, and N viewers cost one encoding
    per frame.

    convert(msg) must return a BGR or grayscale uint8 image, or None.
    """

    def __init__(self, convert, max_width=800, max_height=600, quality=80):
        self._convert = convert
        self.max_width = max_width
        self.max_height = max_height
        self.quality = quality
        self._lock = threading.Lock()
        self._msg = None
        self._seq = 0
        self._jpeg = None
        self._jpeg_seq = -1
        self.failed = 0          # frames that could not be converted/encoded

    def put(self, msg):
        with self._lock:
            self._msg = msg
            self._seq += 1

    def clear(self):
        """Forget the current frame (e.g. after switching the LiDAR topic)."""
        with self._lock:
            self._msg = None
            self._seq += 1
            self._jpeg = None
            self._jpeg_seq = self._seq

    def jpeg(self):
        """(jpeg_bytes or None, seq) of the newest frame; seq changes with every put()/clear()."""
        with self._lock:
            msg, seq = self._msg, self._seq
            if self._jpeg_seq == seq:
                return self._jpeg, seq
        data = None
        if msg is not None:
            try:
                data = encode_jpeg(self._convert(msg), self.max_width, self.max_height, self.quality)
            except Exception:
                data = None
            if data is None:
                self.failed += 1
        with self._lock:
            if self._seq == seq:        # not replaced meanwhile
                self._jpeg, self._jpeg_seq = data, seq
        return data, seq
