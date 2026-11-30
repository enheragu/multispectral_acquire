#!/usr/bin/env python3
# encoding: utf-8
"""Health summaries shown by the camera GUI (no ROS imports, unit-testable).

Everything here works on values the GUI receives from existing topics; the
GUI never asks the capture nodes for anything. Levels used by the page:
'ok', 'warn', 'bad' and 'unknown' (no value seen yet).

Each image card shows ONE sync indicator (sync_summary): the worst of the
stream's badges below (time domain, pairing source, frame loss, PTP), with
every badge in its tooltip.
"""

from collections import deque


def badge(key, label, text, level, title='', short=''):
    """One health item of a stream: '<label> <text>' coloured by level; `short`
    names the problem on the card's sync indicator when this item is the worst."""
    return {'key': key, 'label': label, 'text': text, 'level': level, 'title': title, 'short': short}


# ---------------------------------------------------------------------------
# Time base of a stream
# ---------------------------------------------------------------------------

# Latched ~time_domain of the camera nodes (camera_adapter.h, namespace time_domain),
# judged against the time base EXPECTED for that camera (~<stream>_expected_time_domain):
# PTP for a camera on PTP (the FLIR), sw_calibrated for a camera without PTP by
# design (the Basler cameras). Expected or PTP = ok, any other value (e.g. the
# FLIR fell back to sw_calibrated) = degraded, uncalibrated = bad for every camera.
PTP_DOMAINS = ('ptp_utc', 'ptp_tai_corrected')
TIME_DOMAIN = {
    'ptp_utc': 'PTP: camera clock locked to PTP and on UTC; stamps used as they are',
    'ptp_tai_corrected': 'PTP: camera clock locked to PTP on TAI; -37 s applied to the stamps',
    'sw_calibrated': 'SW clock: camera clock mapped to the host clock in software',
    'uncalibrated': 'Stamps not tied to the host clock: pairing falls back to arrival time',
}
TIME_DOMAIN_SHORT = {'sw_calibrated': 'SW clock', 'uncalibrated': 'uncalibrated'}


def expected_time_domains(value):
    """~<stream>_expected_time_domain (list, or comma/space separated string) ->
    tuple of accepted time domains; empty = PTP."""
    if isinstance(value, str):
        value = value.replace(',', ' ').split()
    return tuple(value or ()) or PTP_DOMAINS

# Latched ~time_source of the buffer handler that pairs/stores this stream.
TIME_SOURCE = {
    'header': ('ok', 'The buffer handler pairs this stream by its header stamps'),
    'arrival': ('warn', 'Header stamps not plausible: paired by arrival time, files marked time_source: arrival'),
}


def time_domain_badge(value, expected=PTP_DOMAINS):
    if value is None:
        return badge('time_domain', 'Clock', '—', 'unknown', 'No ~time_domain from the camera node yet',
                     'clock?')
    title = TIME_DOMAIN.get(value, 'Unknown time domain')
    if value == 'uncalibrated':
        level = 'bad'
    elif value in expected or value in PTP_DOMAINS:
        level = 'ok'
        title += ' (expected for this camera)' if value in expected else ''
    else:
        level = 'warn'
        title += '; this camera is expected on %s' % ' / '.join(expected)
    return badge('time_domain', 'Clock', value, level, title, TIME_DOMAIN_SHORT.get(value, value))


def time_source_badge(value):
    if value is None:
        return badge('time_source', 'Pairing', '—', 'unknown',
                     'No ~time_source from the buffer handler yet (it publishes once it has data)', 'pairing?')
    level, title = TIME_SOURCE.get(value, ('warn', 'Unknown time source'))
    return badge('time_source', 'Pairing', value, level, title, 'arrival pairing' if value == 'arrival' else value)


def ptp_guard_badge(status, age_s, stale_after_s):
    """Ouster PTP state from the latched JSON ~status of husky_manager's
    ouster_ptp_guard.py (port_state, gm_present, master_offset_ns, ok,
    resyncs, error), republished every ~10 s."""
    if status is None:
        return badge('ptp', 'Ouster PTP', '—', 'unknown', 'No status from the Ouster PTP guard yet', 'PTP?')
    offset = status.get('master_offset_ns')
    title = 'port_state %s, grandmaster %s, offset %s ns, re-syncs %s' % (
        status.get('port_state'), 'present' if status.get('gm_present') else 'absent', offset,
        status.get('resyncs'))
    if age_s is None or age_s > stale_after_s:
        return badge('ptp', 'Ouster PTP', 'guard silent', 'warn',
                     'No status from the PTP guard for a while. Last: ' + title, 'PTP guard silent')
    if status.get('error'):
        return badge('ptp', 'Ouster PTP', 'no answer', 'bad', 'Ouster HTTP API: %s' % status['error'], 'PTP no answer')
    if status.get('ok'):
        return badge('ptp', 'Ouster PTP', status.get('port_state') or 'ok', 'ok', title)
    if status.get('port_state') == 'SLAVE' and offset is not None:
        off_s = offset / 1e9
        text = 'off by %s s' % ('%.3f' % off_s if abs(off_s) < 1000 else '%.3g' % off_s)
        return badge('ptp', 'Ouster PTP', text, 'bad', 'Locked but far from the grandmaster: ' + title, 'PTP off')
    return badge('ptp', 'Ouster PTP', status.get('port_state') or '?', 'bad', 'Not locked to the grandmaster: ' + title,
                 'PTP unlocked')


# ---------------------------------------------------------------------------
# Frame loss from metadata.frame_counter
# ---------------------------------------------------------------------------

class FrameLossCounter:
    """Frames the camera sent that never reached us, from gaps in the
    camera's frame counter (FLIR: GigE block id, Basler: chunk frame counter).

    Same rules as test_utils probe_sensors.py: a counter c after l counts
    c - l - 1 lost frames; c <= l means the counter restarted (node/camera
    restart, 16-bit block id wrap) and counts nothing. A jump larger than
    max_jump is treated as a restart too, so one corrupted value cannot show
    100 % loss for a minute. Loss % over the last window_s seconds plus totals
    since start. The badge is a warning when the loss over the window is at or
    above warn_pct. Not thread-safe across writers: add() from one callback."""

    def __init__(self, window_s=60.0, max_jump=10000, warn_pct=0.5):
        self.window_s = float(window_s)
        self.max_jump = max_jump
        self.warn_pct = float(warn_pct)
        self._events = deque()           # (t, received, lost)
        self._last = None
        self.total_received = 0
        self.total_lost = 0
        self.restarts = 0

    def add(self, counter, now):
        counter = int(counter)
        lost = 0
        if self._last is not None:
            jump = counter - self._last
            if jump <= 0 or jump > self.max_jump:
                self.restarts += 1
            else:
                lost = jump - 1
        self._last = counter
        self.total_received += 1
        self.total_lost += lost
        self._events.append((now, 1, lost))
        self._trim(now)

    def _trim(self, now):
        while self._events and now - self._events[0][0] > self.window_s:
            self._events.popleft()

    def summary(self, now):
        self._trim(now)
        received = sum(e[1] for e in self._events)
        lost = sum(e[2] for e in self._events)
        pct = 100.0 * lost / (received + lost) if received + lost else None
        return {'window_s': self.window_s, 'received': received, 'lost': lost, 'loss_pct': pct,
                'total_received': self.total_received, 'total_lost': self.total_lost, 'restarts': self.restarts}

    def badge(self, now, raw_hz=None):
        s = self.summary(now)
        title = ('%d lost / %d received in the last %.0f s; since GUI start %d lost / %d received, '
                 '%d counter restart(s)' % (s['lost'], s['received'], s['window_s'], s['total_lost'],
                                            s['total_received'], s['restarts']))
        if raw_hz is not None:
            title += '; full-rate stream %.1f Hz' % raw_hz
        if s['loss_pct'] is None:
            return badge('loss', 'Frame loss', '—', 'unknown', 'No frames of the full-rate stream in the last %.0f s'
                         % s['window_s'], 'no raw frames')
        level = 'warn' if s['loss_pct'] >= self.warn_pct else 'ok'
        return badge('loss', 'Frame loss', '%.2f %%' % s['loss_pct'], level,
                     title + ' (warning from %g %%)' % self.warn_pct, 'loss %.1f %%' % s['loss_pct'])


# ---------------------------------------------------------------------------
# One sync indicator per image card
# ---------------------------------------------------------------------------

_LEVEL_RANK = {'ok': 0, 'unknown': 1, 'warn': 2, 'bad': 3}


def sync_summary(badges, flowing):
    """The card's sync indicator from the stream's badges: green 'synced'
    when every item is ok, amber when one is degraded or not reported yet,
    red when one is bad (uncalibrated clock, PTP unlocked) or no images
    arrive. `title` lists every item (tooltip / tap on the page)."""
    lines = ['%s: %s — %s' % (b['label'], b['text'], b['title']) for b in badges]
    if not flowing:
        return {'level': 'bad', 'text': 'no images', 'title': '\n'.join(['No images arrive on this stream'] + lines)}
    worst = max(badges, key=lambda b: _LEVEL_RANK.get(b['level'], 2), default=None)
    if worst is None or worst['level'] == 'ok':
        return {'level': 'ok', 'text': 'synced',
                'title': '\n'.join(lines) or 'Images arrive (no sync status configured)'}
    level = 'bad' if worst['level'] == 'bad' else 'warn'
    others = sum(1 for b in badges if b is not worst and b['level'] != 'ok')
    text = (worst.get('short') or worst['text']) + (' +%d' % others if others else '')
    return {'level': level, 'text': text, 'title': '\n'.join(lines)}


# ---------------------------------------------------------------------------
# Dataset disk (storage monitor of the rig, see multiespectral_acquire
# README_session_services.md for the topic contract)
# ---------------------------------------------------------------------------

STORAGE_LEVEL = {'OK': 'ok', 'LOW_SPACE': 'warn', 'NO_DISK': 'bad', 'READ_ONLY': 'bad', 'ERROR': 'bad'}
STORAGE_TEXT = {'OK': 'DISK OK', 'LOW_SPACE': 'LOW SPACE', 'NO_DISK': 'NO DISK', 'READ_ONLY': 'READ-ONLY',
                'ERROR': 'DISK ERROR'}


def _gb(value):
    return None if value is None else round(float(value), 1)


def storage_summary(status, writable, info, info_age_s, stale_after_s):
    """Dataset disk state for the small badge next to the acquisition state
    (free space and detail go to its tooltip).

    status/writable: latest ~storage_status / ~disk_writable (None = never
    received); info: latest ~storage_info dict (or None); info_age_s: seconds
    since the last ~storage_info arrived (monotonic, None = never). The
    monitor republishes storage_info after every probe, so a silence longer
    than stale_after_s means it is not running (the latched status may be old).
    Red whenever the disk is not writable: nothing is being written.
    """
    info = info or {}
    known = status is not None or writable is not None
    stale = info_age_s is None or info_age_s > stale_after_s
    free_gb, total_gb = _gb(info.get('free_gb')), _gb(info.get('total_gb'))
    if not known:
        level, text = 'unknown', 'DISK ?'
    elif stale:
        level, text = 'warn', 'DISK SILENT'
    else:
        level = STORAGE_LEVEL.get(status, 'bad')
        text = STORAGE_TEXT.get(status, 'DISK %s' % (status or '?'))
        if writable is False:
            level = 'bad'
    return {
        'known': known,
        'stale': known and stale,
        'status': status,
        'writable': writable,
        'level': level,
        'text': text,
        'detail': info.get('detail') or '',
        'free_gb': free_gb,
        'total_gb': total_gb,
        'mount': info.get('mount'),
    }


def acquisition_status(recording_enabled, images_flowing, storage):
    """(label, detail) of the acquisition badge.

    IDLE / READY (images flowing) / RECORDING / RECORDING REQUESTED (no
    images) as in HITOS, plus NOT RECORDING when recording is on but the
    rig's storage monitor says the dataset disk is not writable: images may
    be flowing while nothing is written (the buffer handlers pause).
    recording_enabled None = not known yet (shown like off, with a note)."""
    if recording_enabled and storage.get('writable') is False:
        detail = 'Recording is on but the dataset disk is not writable (%s)' % (storage.get('status') or '?')
        if storage.get('detail'):
            detail += ': ' + storage['detail']
        return 'NOT RECORDING', detail
    if recording_enabled:
        if images_flowing:
            return 'RECORDING', ''
        return 'RECORDING REQUESTED', 'Recording is on but no images arrive'
    unknown = ('Recording state unknown: no value on the recording topic yet (recording owner not running?). '
               if recording_enabled is None else '')
    if images_flowing:
        return 'READY', unknown
    return 'IDLE', unknown + 'No images arrive'


# ---------------------------------------------------------------------------
# Session: folder and frames recorded
# ---------------------------------------------------------------------------

class SessionCounter:
    """Frames of the current session, as decided by the rig's master buffer
    handler: its ~frame_record (JSON per master frame: img_name, stamp_ns,
    recorded, reason) says whether the frame was written, and every other
    handler writes that frame iff the master did.

    frame_record is not latched, so only frames decided while the GUI runs
    are counted; the count restarts when the session folder changes and
    summary()['since'] says from when it counts. Frames not written while
    recording is on are counted per reason (disk_not_writable,
    write_failed, store_backlog)."""

    def __init__(self):
        self.folder = None
        self._reset(None)

    def _reset(self, since):
        self.since = since
        self.recorded = 0
        self.not_written = {}
        self.last_frame = None
        self.last_unix = None

    def set_folder(self, folder, now_unix):
        if folder != self.folder:
            self.folder = folder
            self._reset(now_unix)

    def on_record(self, record, now_unix):
        if record.get('recorded'):
            self.recorded += 1
            self.last_frame = record.get('img_name')
            self.last_unix = now_unix
        elif record.get('reason') != 'recording_off':
            reason = record.get('reason') or 'unknown'
            self.not_written[reason] = self.not_written.get(reason, 0) + 1

    def summary(self):
        folder = self.folder
        return {
            'folder': folder,
            'name': folder.rstrip('/').rsplit('/', 1)[-1] if folder else None,
            'recorded': self.recorded,
            'not_written': dict(self.not_written),
            'since': self.since,
            'last_frame': self.last_frame,
            'last_unix': self.last_unix,
        }
