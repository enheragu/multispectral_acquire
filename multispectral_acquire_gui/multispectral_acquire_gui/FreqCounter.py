
import collections
import threading
import time


class FreqCounter():
    """Message rate over a sliding window of recent arrivals.

    Uses time.monotonic(), so wall-clock steps (e.g. chrony stepping the clock
    after boot) do not affect the rate. Only arrivals within the last
    `window_secs` are considered, so a dropout shows up within a few seconds
    instead of being diluted by a cumulative mean since start(), and the rate
    decays to 0 when messages stop arriving.
    """

    def __init__(self, window_secs=5.0, max_samples=200):
        self.window_secs = float(window_secs)
        self._timestamps = collections.deque(maxlen=max_samples)
        self._lock = threading.Lock()
        self.items_counter = 0
        self._running = False

    def tick(self):
        with self._lock:
            if not self._running:
                return
            self._timestamps.append(time.monotonic())
            self.items_counter += 1

    def getFreq(self):
        now = time.monotonic()
        with self._lock:
            while self._timestamps and now - self._timestamps[0] > self.window_secs:
                self._timestamps.popleft()
            n = len(self._timestamps)
            if n < 2:
                return 0.0
            first, last = self._timestamps[0], self._timestamps[-1]
        span = last - first
        if span <= 0.0:
            return 0.0
        # (n-1)/span is the mean rate of the closed intervals. While waiting for
        # the next message, the open interval (now - last) is at least that long,
        # which bounds the rate by n/(now - first): the value decays smoothly
        # during a dropout (continuous with the steady-state value).
        return min((n - 1) / span, n / (now - first))

    def secondsSinceLastTick(self):
        """Seconds since the last counted message (monotonic); None if there is none."""
        with self._lock:
            if not self._timestamps:
                return None
            return time.monotonic() - self._timestamps[-1]

    def countItems(self):
        return self.items_counter

    def start(self):
        print(f"[FreqCounter::start] Init freq counter.")
        with self._lock:
            self._timestamps.clear()
            self.items_counter = 0
            self._running = True

    def stop(self):
        with self._lock:
            self._running = False
            self._timestamps.clear()

    def __str__(self):
        return f"{self.getFreq():.2f}"
