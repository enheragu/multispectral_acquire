#!/usr/bin/env python3
"""Minimal headless Chrome driver over the DevTools protocol (stdlib only),
used by smoke_test_gui.py to check the rendered page and take screenshots.

Pages with MJPEG streams never finish loading, so `chrome --screenshot` /
`--dump-dom` are not usable: this opens the page, waits real time, evaluates
JavaScript in it and captures screenshots.

    with HeadlessChrome(width=1280, height=900) as c:
        c.open('http://127.0.0.1:5151/', wait=4)
        print(c.evaluate('document.title'))
        c.screenshot('/tmp/page.png')
"""
import base64
import json
import os
import shutil
import socket
import subprocess
import tempfile
import time
import urllib.request

CHROME_CANDIDATES = ('google-chrome', 'google-chrome-stable', 'chromium', 'chromium-browser')


def find_chrome():
    for name in CHROME_CANDIDATES:
        path = shutil.which(name)
        if path:
            return path
    return None


class HeadlessChrome:
    def __init__(self, width=1280, height=900, port=9333, chrome=None):
        self.width, self.height, self.port = width, height, port
        self.chrome = chrome or find_chrome()
        if not self.chrome:
            raise RuntimeError('no Chrome/Chromium found')
        self._profile = tempfile.mkdtemp(prefix='headless_chrome_')
        self._proc = None
        self._sock = None
        self._buf = b''
        self._id = 0
        self.console = []      # console messages and exceptions of the page

    # -- process / websocket -------------------------------------------------
    def __enter__(self):
        self._proc = subprocess.Popen(
            [self.chrome, '--headless=new', '--disable-gpu', '--no-sandbox', '--no-first-run',
             '--remote-debugging-port=%d' % self.port, '--user-data-dir=' + self._profile,
             '--window-size=%d,%d' % (self.width, self.height), '--hide-scrollbars', 'about:blank'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        page = None
        for _ in range(100):
            try:
                targets = json.load(urllib.request.urlopen('http://127.0.0.1:%d/json' % self.port, timeout=1))
                page = [t for t in targets if t['type'] == 'page'][0]
                break
            except Exception:
                time.sleep(0.1)
        if page is None:
            raise RuntimeError('Chrome DevTools did not come up')
        path = page['webSocketDebuggerUrl'].split(':%d' % self.port, 1)[1]
        self._sock = socket.create_connection(('127.0.0.1', self.port), timeout=30)
        key = base64.b64encode(os.urandom(16)).decode()
        self._sock.sendall(('GET %s HTTP/1.1\r\nHost: 127.0.0.1:%d\r\nUpgrade: websocket\r\n'
                            'Connection: Upgrade\r\nSec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n'
                            % (path, self.port, key)).encode())
        while b'\r\n\r\n' not in self._buf:
            self._buf += self._sock.recv(4096)
        self._buf = self._buf.split(b'\r\n\r\n', 1)[1]
        self.call('Runtime.enable')
        self.call('Emulation.setDeviceMetricsOverride', width=self.width, height=self.height,
                  deviceScaleFactor=1, mobile=self.width < 600)
        return self

    def __exit__(self, *exc):
        try:
            if self._sock:
                self._sock.close()
        finally:
            if self._proc:
                self._proc.terminate()
                try:
                    self._proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    self._proc.kill()
            shutil.rmtree(self._profile, ignore_errors=True)

    def _recv_exact(self, n):
        while len(self._buf) < n:
            chunk = self._sock.recv(65536)
            if not chunk:
                raise RuntimeError('DevTools connection closed')
            self._buf += chunk
        out, self._buf = self._buf[:n], self._buf[n:]
        return out

    def _send(self, obj):
        data = json.dumps(obj).encode()
        hdr = bytearray([0x81])
        n = len(data)
        if n < 126:
            hdr.append(0x80 | n)
        elif n < 65536:
            hdr.append(0x80 | 126)
            hdr += n.to_bytes(2, 'big')
        else:
            hdr.append(0x80 | 127)
            hdr += n.to_bytes(8, 'big')
        mask = os.urandom(4)
        self._sock.sendall(bytes(hdr) + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(data)))

    def _recv(self):
        payload = b''
        while True:
            b0, b1 = self._recv_exact(2)
            n = b1 & 0x7f
            if n == 126:
                n = int.from_bytes(self._recv_exact(2), 'big')
            elif n == 127:
                n = int.from_bytes(self._recv_exact(8), 'big')
            payload += self._recv_exact(n)
            if b0 & 0x80:
                return json.loads(payload)

    def call(self, method, **params):
        self._id += 1
        self._send({'id': self._id, 'method': method, 'params': params})
        while True:
            msg = self._recv()
            if msg.get('id') == self._id:
                if 'error' in msg:
                    raise RuntimeError('%s: %s' % (method, msg['error']))
                return msg.get('result', {})
            if msg.get('method') == 'Runtime.consoleAPICalled':
                args = msg['params'].get('args', [])
                self.console.append('%s: %s' % (msg['params'].get('type'),
                                                ' '.join(str(a.get('value', a.get('description'))) for a in args)))
            elif msg.get('method') == 'Runtime.exceptionThrown':
                d = msg['params'].get('exceptionDetails', {})
                self.console.append('exception: %s' % d.get('exception', {}).get('description', d.get('text')))

    # -- page API ---------------------------------------------------------------
    def open(self, url, wait=3.0):
        self.call('Page.navigate', url=url)
        self.sleep(wait)

    def sleep(self, seconds):
        """Wait real time while still draining console events."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.evaluate('0')
            time.sleep(min(0.2, max(0.0, end - time.monotonic())))

    def evaluate(self, expression):
        r = self.call('Runtime.evaluate', expression=expression, returnByValue=True, awaitPromise=True)
        if 'exceptionDetails' in r:
            raise RuntimeError('JS error in %r: %s' % (expression, r['exceptionDetails'].get('text')))
        return r.get('result', {}).get('value')

    def screenshot(self, path, full_page=True):
        params = {'format': 'png'}
        if full_page:
            h = int(self.evaluate('Math.ceil(document.documentElement.scrollHeight)') or self.height)
            params['clip'] = {'x': 0, 'y': 0, 'width': self.width, 'height': max(h, self.height), 'scale': 1}
            params['captureBeyondViewport'] = True
        shot = self.call('Page.captureScreenshot', **params)
        with open(path, 'wb') as f:
            f.write(base64.b64decode(shot['data']))
        return path
