#!/usr/bin/env python3
"""Pairing checks on a stored multispectral_acquire session (ROS1 dataset).

    check_capture.py <session_dir> [--truth truth.json] [--rig multispectral|fisheye]
                     [--expect-arrival lidar,lwir,...] [--recording-sec S] [--only C1,C4]
                     [--calibration [--caps lwir=2,lidar=2]]

Works on any session written by the buffer handlers (synthetic test, bag
replay or a real capture). It reads the per-frame yaml files, mainly their
'sync' provenance block, and prints one PASS/FAIL/SKIP line per check with
the numbers behind it. With --truth (ground truth written by sim_sensors.py)
it also checks that each follower got the sample that is truly the best one.
A calibration session (docs/dataset.md; --calibration, implied by its
session_info.yaml or a calib_ folder name) is checked for its uncropped
clouds (C11), .npy pixels, intermediate files <frame>_<n> and storage rate
caps (C12; caps from --caps or session_info.yaml). A normal session must
hold PNG pixels and paired frames only (C13).

Two things the sensors do are reported but not failed:
- C6, partial scans: a LiDAR scan whose crop-box sweep span is more than
  PARTIAL_SPAN_MS shorter than the median (packets lost inside the box: its
  centre is at least 0.5 ms off). The offset statistics use the complete
  scans; C6 fails only when more than PARTIAL_MAX_FRACTION of the measured
  scans are partial (one is always tolerated).
- C7, sensor gaps: a slow sensor (GNSS, DHT22, odometry, IMU) paired beyond
  the bound because it had no closer sample (a lost 1 Hz GNSS epoch). The
  sensor's samples are taken from its log (gnss_nmea/sentences.csv,
  imu_*/samples.csv) and from the samples stored for every frame; the frame
  passes if none of them is closer to its target and there is a known sample
  on each side of the target. A known closer sample is a mis-pairing (FAIL),
  and so is a frame with no known sample on one side of its target.

Exit code: 0 if no check failed, 1 otherwise.
"""
import argparse
import bisect
import csv
import glob
import json
import math
import os
import re
import statistics
import sys

import yaml

try:
    Loader = yaml.CSafeLoader
except AttributeError:
    Loader = yaml.SafeLoader

MS = 1e6
LIDAR = ['lidar_pointcloud', 'lidar_range', 'lidar_reflec', 'lidar_signal', 'lidar_nearir']
PARTIAL_SPAN_MS = 1.0         # C6: a scan this much shorter than the median span is partial
PARTIAL_MAX_FRACTION = 0.01   # C6: more partial scans than this fraction (and more than one) fail


def load(path):
    with open(path) as f:
        return yaml.load(f, Loader=Loader)


def frames(folder):
    out = {}
    for p in glob.glob(os.path.join(folder, '*.yaml')):
        name = os.path.basename(p)[:-5]
        if re.match(r'^\d+$', name):
            out[name] = p
    return out


def stats(v, unit='ms', scale=MS):
    if not v:
        return 'n/a'
    v = [x / scale for x in v]
    return 'min %.1f med %.1f max %.1f %s (n=%d)' % (min(v), statistics.median(v), max(v), unit, len(v))


def logged_samples(S, folder, stored):
    """Header stamps [ns] of every sample a slow sensor's CSV log holds, and the
    log's name; (set(), None) without a usable log. GNSS: the sentence type
    whose stamps are the stored fix stamps (the driver stamps a fix with the
    stamp of its GGA line); stored: header stamps of the stored frames."""
    if folder == 'gnss':
        path, what = os.path.join(S, 'gnss_nmea', 'sentences.csv'), 'gnss_nmea/sentences.csv'
    elif folder.startswith('imu_'):
        path, what = os.path.join(S, folder, 'samples.csv'), folder + '/samples.csv'
    else:
        return set(), None
    by_type = {}
    try:
        with open(path, newline='') as f:
            rd = csv.reader(f)
            head = next(rd)
            i_t, i_src = head.index('header_stamp_ns'), head.index('time_source')
            i_s = head.index('sentence') if 'sentence' in head else None
            for r in rd:
                if len(r) != len(head) or r[i_src] != 'header':
                    continue
                kind = r[i_s][3:6] if i_s is not None else ''
                by_type.setdefault(kind, set()).add(int(r[i_t]))
    except (OSError, StopIteration, ValueError):
        return set(), None
    if not by_type:
        return set(), None
    kind = max(by_type, key=lambda k: len(by_type[k] & stored))
    if not by_type[kind] & stored:
        return set(), None        # not the stamps of the stored samples (e.g. GNSS-time fix stamps)
    return by_type[kind], what + (' %s rows' % kind if kind else '')


def sensor_gap(samples, sync, tol_ns=1000):
    """Why a follower sample is farther from its master target than the bound.
    samples: sorted pairing times [ns] of the sensor's known samples. Returns
    ('gap', before, after): no known sample is closer to the target than the
    stored one and known samples bracket the target (before <= target < after);
    ('closer', t, None): the known sample t is closer (a mis-pairing);
    ('unknown', before, after): no known sample on one side of the target."""
    target, got = sync['target_ns'], sync['matched_stamp_ns']
    i = bisect.bisect_right(samples, target)
    before = samples[i - 1] if i else None
    after = samples[i] if i < len(samples) else None
    near = [t for t in (before, after) if t is not None]
    best = min(near, key=lambda t: abs(t - target)) if near else None
    if best is not None and abs(best - target) < abs(got - target) - tol_ns:
        return 'closer', best, None
    if before is None or after is None:
        return 'unknown', before, after
    return 'gap', before, after


class Report:
    def __init__(self, only):
        self.only = only
        self.failed = 0
        self.lines = []

    def want(self, cid):
        return not self.only or cid in self.only

    def add(self, cid, status, text):
        if not self.want(cid):
            return
        if status == 'FAIL':
            self.failed += 1
        line = '%-4s %-5s %s' % (cid, status, text)
        self.lines.append(line)
        print(line)

    def check(self, cid, ok, text):
        self.add(cid, 'PASS' if ok else 'FAIL', text)


NPY_DTYPE = {'bgr8': 'uint8', 'rgb8': 'uint8', 'mono8': 'uint8', 'mono16': 'uint16', '8UC1': 'uint8',
             '16UC1': 'uint16', '32FC1': 'float32'}


def calibration_caps(S, arg):
    """{'lwir': Hz, 'lidar': Hz} from --caps, else from session_info.yaml."""
    if arg:
        return {k: float(v) for k, v in (x.split('=') for x in arg.split(',') if x)}
    try:
        c = load(os.path.join(S, 'session_info.yaml')).get('calibration') or {}
        return {k: float(c[k + '_store_max_hz']) for k in ('lwir', 'lidar') if k + '_store_max_hz' in c}
    except (OSError, AttributeError, ValueError):
        return {}


def check_calibration(rep, S, a, master_dir, mset, lidar_dirs, master_targets=None):
    """C12: a calibration session. Pixels: a .npy (yaml storage: npy) loads
    with the shape and dtype its yaml says; intermediate files <frame>_<n> of an existing
    master frame, with their provenance; the LiDAR intermediates of one name
    from one scan; the storage caps between stored samples."""
    import numpy as np
    pixel_dirs = [d for d in [master_dir, 'lwir'] + lidar_dirs[1:] if os.path.isdir(os.path.join(S, d))]
    bad, n_npy, n_png = [], 0, 0
    for d in pixel_dirs:
        for p in sorted(glob.glob(os.path.join(S, d, '*.yaml'))):
            y = load(p)
            img = y.get('image') or y                   # ImageWithMetadata: image block; LiDAR: top level
            if img.get('storage') != 'npy':             # calib_store_raw false: PNG as in normal mode
                n_png += os.path.exists(p[:-5] + '.png')
                continue
            npy = p[:-5] + '.npy'
            try:
                arr = np.load(npy)
            except Exception as e:
                bad.append((os.path.relpath(npy, S), 'np.load: %s' % e))
                continue
            n_npy += 1
            enc = img.get('encoding')
            shape = (img.get('height'), img.get('width')) + ((3,) if enc in ('bgr8', 'rgb8') else ())
            if arr.shape != shape or str(arr.dtype) != NPY_DTYPE.get(enc, str(arr.dtype)):
                bad.append((os.path.relpath(npy, S), arr.shape, str(arr.dtype), enc))
    rep.check('C12', (n_npy or n_png) and not bad, 'calibration pixels: %d .npy files load with the shape/dtype of '
              'their yaml, %d PNG (%s)%s' % (n_npy, n_png, ', '.join(pixel_dirs), (' BAD %s' % bad[:3]) if bad else ''))

    inter_re = re.compile(r'^(\d+)_(\d+)$')
    caps = calibration_caps(S, a.caps)
    targets = sorted(t for t in (master_targets or {}).values() if t is not None)
    master_rate = (len(targets) - 1) / ((targets[-1] - targets[0]) / 1e9) if len(targets) > 1 else 0.0
    bad, counts, rates, scans = [], {}, {}, {}
    for d in ['lwir'] + lidar_dirs:
        names = {}
        for p in glob.glob(os.path.join(S, d, '*.yaml')):
            name = os.path.basename(p)[:-5]
            m = inter_re.match(name)
            if m:
                names[name] = (m.group(1), int(m.group(2)), p)
        counts[d] = len(names)
        stored = []
        for name, (base, idx, p) in names.items():
            sync = load(p).get('sync') or {}
            if base not in mset:
                bad.append((d, name, 'no master frame'))
            if (sync.get('role'), sync.get('master_img_name'), sync.get('frame_name'), sync.get('intermediate_index')) \
                    != ('intermediate', base, name, idx) or not (sync.get('delta_ns') or 0) > 0:
                bad.append((d, name, 'provenance', sync.get('role'), sync.get('frame_name'), sync.get('delta_ns')))
            stored.append(sync.get('matched_stamp_ns'))
            if d in lidar_dirs:
                scans.setdefault(name, set()).add(sync.get('scan_stamp_ns'))
        for p in glob.glob(os.path.join(S, d, '*.yaml')):
            if re.match(r'^\d+$', os.path.basename(p)[:-5]):
                stored.append((load(p).get('sync') or {}).get('matched_stamp_ns'))
        stored = sorted(t for t in stored if t is not None)
        cap = caps.get('lidar' if d in lidar_dirs else 'lwir')
        if len(stored) > 1:
            rates[d] = (len(stored) - 1) / ((stored[-1] - stored[0]) / 1e9)
            # paired samples come at the master rate, intermediates fill up to the cap
            if cap and rates[d] > max(cap, master_rate) * 1.05:
                bad.append((d, 'stored at %.2f Hz, cap %g Hz' % (rates[d], cap)))
    lidar_counts = {counts[d] for d in lidar_dirs if d in counts}
    if len(lidar_counts) > 1:
        bad.append(('LiDAR products with different intermediates', {d: counts.get(d) for d in lidar_dirs}))
    mixed = {n: s for n, s in scans.items() if len(s) != 1 or None in s}
    if mixed:
        bad.append(('LiDAR intermediate from several scans', list(mixed.items())[:2]))
    expect = not caps or any(c == 0 or c >= 1.5 * master_rate for c in caps.values())
    rep.check('C12', (sum(counts.values()) or not expect) and not bad,
              'calibration intermediates <frame>_<n>: %s, each of a recorded master frame, role intermediate, after '
              'its frame; one scan per LiDAR name; stored rate %s Hz (frames %.2f Hz, caps %s)%s'
              % (counts, {d: round(r, 2) for d, r in rates.items()}, master_rate, caps or 'unknown',
                 (' BAD %s' % bad[:3]) if bad else ''))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('session')
    ap.add_argument('--truth', default='')
    ap.add_argument('--rig', default='multispectral', choices=['multispectral', 'fisheye'])
    ap.add_argument('--expect-arrival', default='', help='folders expected with time_source: arrival')
    ap.add_argument('--recording-sec', type=float, default=0.0, help='recording duration for CSV row counts')
    ap.add_argument('--lwir-max-ms', type=float, default=16.7 + 3.0)
    ap.add_argument('--lidar-max-ms', type=float, default=50.0 + 5.0)
    ap.add_argument('--expect-offset-ms', type=float, default=None, help='expected LiDAR scan-centre offset')
    ap.add_argument('--offset-tol-ms', type=float, default=0.5)
    ap.add_argument('--min-frames', type=int, default=5)
    ap.add_argument('--only', default='')
    ap.add_argument('--calibration', action='store_true', help='calibration session (uncropped LiDAR, .npy, '
                    'intermediate files)')
    ap.add_argument('--caps', default='', help='calibration storage caps [Hz], e.g. lwir=2,lidar=2 '
                    '(default: session_info.yaml)')
    a = ap.parse_args()
    S = a.session.rstrip('/')
    if not a.calibration:
        try:
            a.calibration = load(os.path.join(S, 'session_info.yaml')).get('capture_mode') == 'calibration'
        except (OSError, AttributeError):
            a.calibration = os.path.basename(S).startswith('calib_')
        if a.calibration:
            print('calibration session: checked with --calibration')
    rep = Report(set(x for x in a.only.split(',') if x))
    expect_arrival = set(x for x in a.expect_arrival.split(',') if x)

    master_dir = 'visible' if a.rig == 'multispectral' else 'frontal'
    follower_dir = 'lwir' if a.rig == 'multispectral' else 'rear'
    lidar_dirs = LIDAR if a.rig == 'multispectral' else ['lidar_pointcloud']
    slow = [('gnss', 1.0), ('odom', 20.0), ('imu_um7', 20.0), ('imu_ouster', 100.0)]
    if a.rig == 'multispectral':
        slow.append(('dht22', 1.0))

    truth = None
    if a.truth:
        with open(a.truth) as f:
            truth = json.load(f)

    # ------------------------------------------------------------ C1 master
    mframes = frames(os.path.join(S, master_dir))
    master = {}
    bad = []
    for n, p in sorted(mframes.items()):
        y = load(p)
        sync = y.get('sync') or {}
        stamp = (y.get('header') or {}).get('stamp')
        exp = y.get('exposure_time') or 0
        master[n] = {'target': sync.get('target_ns'), 'stamp': stamp, 'exp': exp, 'y': y}
        if sync.get('role') != 'master' or sync.get('time_source') != 'header' and master_dir not in expect_arrival:
            bad.append((n, 'role/time_source', sync.get('role'), sync.get('time_source')))
        elif sync.get('time_source') == 'header' and sync.get('target_ns') != stamp + exp // 2:
            bad.append((n, 'target != stamp + exposure/2'))
        if y.get('img_pair_name') != y.get('img_name') or y.get('img_name') != n:
            bad.append((n, 'img_pair_name', y.get('img_pair_name')))
    rep.check('C1', len(mframes) >= a.min_frames and not bad,
              '%s: %d frames, sync role master, target = stamp + exposure/2, img_pair_name = img_name%s'
              % (master_dir, len(mframes), (' BAD %s' % bad[:3]) if bad else ''))
    if not mframes:
        print('no master frames, nothing else to check')
        return 1

    def follower_rows(folder):
        rows = {}
        for n, p in sorted(frames(os.path.join(S, folder)).items()):
            y = load(p)
            rows[n] = y
        return rows

    def check_follower_common(cid, folder, rows, max_abs_ms, extra='', known_samples=None):
        """known_samples: callable -> (sorted pairing times of the sensor's known
        samples, where they come from); a delta beyond the bound with no closer
        known sample is then a sensor gap, reported and not failed."""
        if not rows:
            rep.add(cid, 'FAIL' if os.path.isdir(os.path.join(S, folder)) or folder in (follower_dir,) else 'SKIP',
                    '%s: no files' % folder)
            return []
        deltas, bad, gaps, known = [], [], [], []
        want_src = 'arrival' if folder in expect_arrival else 'header'
        for n, y in rows.items():
            sync = y.get('sync') or {}
            if n not in master:
                bad.append((n, 'no master frame'))
                continue
            if sync.get('master_img_name') != n:
                bad.append((n, 'master_img_name', sync.get('master_img_name')))
            if sync.get('target_ns') != master[n]['target']:
                bad.append((n, 'target differs from master'))
            if sync.get('matched_stamp_ns') is None or sync.get('delta_ns') != sync['matched_stamp_ns'] - sync['target_ns']:
                bad.append((n, 'delta != matched - target'))
            if sync.get('time_source') != want_src:
                bad.append((n, 'time_source', sync.get('time_source')))
            d = sync.get('delta_ns')
            if d is not None:
                deltas.append(d)
                if abs(d) > max_abs_ms * MS:
                    why = None
                    if known_samples is not None and None not in (sync.get('target_ns'), sync.get('matched_stamp_ns')):
                        if not known:
                            known.append(known_samples())
                        why, t0, t1 = sensor_gap(known[0][0], sync)
                    if why is None:
                        bad.append((n, 'delta %.1f ms' % (d / MS)))
                    elif why == 'gap':
                        gaps.append('%s %+.1f ms (samples %.2f s apart)' % (n, d / MS, (t1 - t0) / 1e9))
                    elif why == 'closer':
                        bad.append((n, 'delta %.1f ms, a sample %.1f ms from the target exists'
                                    % (d / MS, (t0 - sync['target_ns']) / MS)))
                    else:
                        bad.append((n, 'delta %.1f ms, no known sample %s the target'
                                    % (d / MS, 'before' if t0 is None else 'after')))
        if gaps:
            extra += ('; %d beyond the bound with no closer sample (sensor gaps, samples from %s): %s'
                      % (len(gaps), known[0][1], ', '.join(gaps[:5]) + (' ...' if len(gaps) > 5 else '')))
        rep.check(cid, not bad,
                  '%s: %d/%d frames, |delta| <= %.1f ms, time_source %s: delta %s%s%s'
                  % (folder, len(rows), len(master), max_abs_ms, want_src, stats(deltas), extra,
                     (' BAD %s' % bad[:4]) if bad else ''))
        return deltas

    def slow_samples(folder, rows):
        """Pairing times of every known sample of a slow sensor: the stored ones
        and, while it is paired by header stamp, its CSV log."""
        syncs = [y.get('sync') or {} for y in rows.values()]
        times = {s['matched_stamp_ns'] for s in syncs if s.get('matched_stamp_ns') is not None}
        where = 'the stored frames'
        if all(s.get('time_source') == 'header' for s in syncs):
            logged, what = logged_samples(S, folder, times)
            if what:
                times |= logged
                where = '%s and the stored frames' % what
        return sorted(times), where

    # ------------------------------------------------------------ C2 LWIR / rear
    frows = follower_rows(follower_dir)
    fmax = a.lwir_max_ms if a.rig == 'multispectral' else 125.0 + 5.0
    if follower_dir in expect_arrival:
        fmax = 100.0 if a.rig == 'multispectral' else 500.0
    check_follower_common('C2', follower_dir, frows, fmax)
    bad = [n for n, y in frows.items() if y.get('img_pair_name') != n]
    own = sum(1 for n, y in frows.items() if y.get('img_name') != n)
    tds = sorted(set(str((y.get('sync') or {}).get('time_domain')) + '/' +
                     str((y.get('sync') or {}).get('master_time_domain')) for y in frows.values()))
    rep.check('C3', frows and not bad,
              '%s: img_pair_name = master img_name (%d/%d keep their own camera img_name); '
              'time_domain/master_time_domain %s%s'
              % (follower_dir, own, len(frows), tds, (' BAD %s' % bad[:3]) if bad else ''))
    coverage = len(frows) / len(master) if master else 0
    rep.check('C3b', coverage >= 0.95 or follower_dir in expect_arrival,
              '%s paired for %.0f%% of the master frames' % (follower_dir, 100 * coverage))

    # ------------------------------------------------------------ C4 LiDAR same scan
    lrows = {d: follower_rows(d) for d in lidar_dirs}
    lmax = a.lidar_max_ms if 'lidar' not in expect_arrival else 300.0
    if 'lidar' in expect_arrival:
        expect_arrival.update(lidar_dirs)
    deltas = check_follower_common('C4', 'lidar_pointcloud', lrows['lidar_pointcloud'], lmax)
    if a.rig == 'multispectral':
        bad, complete, offsets, spans = [], 0, {}, {}
        names = sorted(set().union(*[set(r) for r in lrows.values()]))
        for n in names:
            scans = {}
            for d in lidar_dirs:
                y = lrows[d].get(n)
                if y is None:
                    continue
                sync = y.get('sync') or {}
                scans[d] = (sync.get('scan_stamp_ns'), y.get('timestamp'))
                if d == 'lidar_pointcloud':
                    if sync.get('scan_offset_ns') is not None:
                        offsets[n] = sync['scan_offset_ns']
                    if sync.get('fov_t_min_ns') is not None:
                        spans[n] = sync['fov_t_max_ns'] - sync['fov_t_min_ns']
                    if sync.get('products_missing'):
                        bad.append((n, 'missing', sync['products_missing']))
            stamps = set(v for pair in scans.values() for v in pair)
            if len(scans) == len(lidar_dirs):
                complete += 1
            if len(stamps) != 1 or None in stamps:
                bad.append((n, 'scan/product stamps differ', {k: v for k, v in scans.items()}))
        rep.check('C5', names and not bad and complete == len(names),
                  'LiDAR: %d frames, %d with all 5 products, all products of a frame share one scan stamp '
                  '(sync.scan_stamp_ns == each product stamp)%s'
                  % (len(names), complete, (' BAD %s' % bad[:3]) if bad else ''))
        # A partial scan (packets lost inside the crop box, e.g. a 3.9 ms span
        # instead of 7.6 ms in a night session) moves its sweep centre: it is
        # reported and left out of the offset statistics; C6 fails only when
        # partial scans are more than PARTIAL_MAX_FRACTION of the measured ones.
        med_span = statistics.median(spans.values()) if spans else None
        partial = {n for n, s in spans.items() if s < med_span - PARTIAL_SPAN_MS * MS}
        allowed = max(1, int(PARTIAL_MAX_FRACTION * len(spans)))
        complete_spans = [s for n, s in spans.items() if n not in partial]
        offs = [o for n, o in offsets.items() if n not in partial]
        ok_off = bool(offs) and (max(offs) - min(offs)) < 1e6 and len(partial) <= allowed
        if a.expect_offset_ms is not None and offs:
            ok_off = ok_off and abs(statistics.median(offs) / MS - a.expect_offset_ms) <= a.offset_tol_ms
        rep.check('C6', ok_off,
                  'LiDAR scan-centre offset %s; crop-box sweep span %s%s%s'
                  % (stats(offs), stats(complete_spans),
                     (' (expected %.2f ms)' % a.expect_offset_ms) if a.expect_offset_ms is not None else '',
                     ('; partial scans (span < median - %.1f ms, at most %d allowed): %d of %d, %s'
                      % (PARTIAL_SPAN_MS, allowed, len(partial), len(spans),
                         ', '.join('%s span %.1f offset %.1f ms' % (n, spans[n] / MS, offsets.get(n, 0) / MS)
                                   for n in sorted(partial)[:5]) + (' ...' if len(partial) > 5 else '')))
                     if partial else ''))

    # ------------------------------------------------------------ C11 lossless clouds
    POINTFIELD = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}
    bad, n_ok, t_match = [], 0, 0
    for n, y in sorted(lrows['lidar_pointcloud'].items()):
        binp = os.path.join(S, 'lidar_pointcloud', n + '.bin')
        if y.get('storage') != 'raw_pointcloud2_data':
            bad.append((n, 'storage %s' % y.get('storage')))
            continue
        size = os.path.getsize(binp) if os.path.exists(binp) else -1
        if size != y.get('data_bytes') or size != y['height'] * y['row_step']:
            bad.append((n, 'bin size %d, yaml data_bytes %s' % (size, y.get('data_bytes'))))
            continue
        try:
            import numpy as np
            order = '>' if y.get('is_bigendian') else '<'
            dt = np.dtype({'names': [f['name'] for f in y['fields']],
                           'formats': [order + POINTFIELD[f['datatype']] for f in y['fields']],
                           'offsets': [f['offset'] for f in y['fields']], 'itemsize': y['point_step']})
            pts = np.fromfile(binp, dtype=dt)
            n_ok += 1
            sync = y.get('sync') or {}
            if 't' in pts.dtype.names and sync.get('fov_t_min_ns') is not None:
                valid = pts['range'] > 0 if 'range' in pts.dtype.names else np.ones(len(pts), bool)
                tv = pts['t'][valid]
                if a.calibration:   # uncropped: the whole sweep, the box inside it
                    ok_t = tv.size and int(tv.min()) <= sync['fov_t_min_ns'] and int(tv.max()) >= \
                        sync['fov_t_max_ns'] and int(tv.max()) - int(tv.min()) > sync['fov_t_max_ns'] - \
                        sync['fov_t_min_ns']
                else:
                    ok_t = tv.size and int(tv.min()) == sync['fov_t_min_ns'] and int(tv.max()) == sync['fov_t_max_ns']
                if ok_t:
                    t_match += 1
                else:
                    bad.append((n, 'stored t range differs from the scan-offset box'))
        except Exception as e:
            bad.append((n, 'decode: %s' % e))
    if lrows['lidar_pointcloud']:
        rep.check('C11', not bad, 'lidar_pointcloud: %d .bin = raw PointCloud2 data decoded with the yaml layout; '
                  'stored per-point t range %s provenance fov_t range in %d%s'
                  % (n_ok, 'contains the' if a.calibration else '==', t_match, (' BAD %s' % bad[:3]) if bad else ''))

    # ------------------------------------------------------------ C12 calibration
    if a.calibration:
        check_calibration(rep, S, a, master_dir, set(mframes), lidar_dirs,
                          {n: m['target'] for n, m in master.items()})
    else:
        # a normal session stores PNG pixels and paired frames only: .npy files or
        # <frame>_<n> intermediates mean calibration settings leaked into it
        # (2026-11-30: parameters of a calibration launch survived the next one)
        npy, inter = [], []
        for folder in sorted(os.listdir(S)):
            d = os.path.join(S, folder)
            if not os.path.isdir(d):
                continue
            for f in os.listdir(d):
                if f.endswith('.npy'):
                    npy.append('%s/%s' % (folder, f))
                elif re.match(r'^\d+_\d+\.yaml$', f):
                    inter.append('%s/%s' % (folder, f))
        rep.check('C13', not npy and not inter, 'normal session: %d .npy files, %d intermediate frames%s'
                  % (len(npy), len(inter), (' e.g. %s' % (npy + inter)[:3]) if npy or inter else ' (PNG and paired frames only)'))

    # ------------------------------------------------------------ C7 slow sensors
    # Bound on |delta|: half the largest gap between two samples of the sensor
    # (the closest sample can be that far) + 20 ms. The gaps come from the
    # ground truth when given (a real bag: a 1 Hz DHT22 has gaps up to ~1.1 s),
    # otherwise half the nominal period + 10 ms, and 0.6 s for the 1 Hz sensors.
    # A frame beyond the bound is a sensor gap, not a failure, when no known
    # sample was closer to its target (2026-11-30 outdoor session: one GNSS
    # frame at -612 ms, the GGA lines around its target 1.61 s apart).
    truth_kind = {'gnss': 'gnss', 'dht22': 'dht22', 'odom': 'odom', 'imu_um7': 'um7', 'imu_ouster': 'ouster_imu'}
    for folder, rate in slow:
        rows = follower_rows(folder)
        if not rows and not os.path.isdir(os.path.join(S, folder)):
            rep.add('C7', 'SKIP', '%s: folder absent' % folder)
            continue
        bound = 600.0 if rate <= 1.0 else 1e3 / rate / 2 + 10.0
        if truth:
            st = sorted(e['stamp'] for e in truth['events'] if e['kind'] == truth_kind.get(folder))
            gaps = [(b - a) / MS for a, b in zip(st, st[1:])]
            if gaps:
                bound = max(gaps) / 2 + 20.0
        check_follower_common('C7', folder, rows, bound, extra=' (bound from %s)' % ('sample gaps' if truth else
                                                                                   'nominal period'),
                              known_samples=lambda f=folder, r=rows: slow_samples(f, r))

    # ------------------------------------------------------------ C10 complete or absent
    # A frame is either in every sensor folder or in none. A follower file
    # without its master frame (orphan) is always wrong; a frame missing in one
    # folder is wrong at the edges of a recorded stretch (start/stop). Inside a
    # stretch a missing follower is a sensor gap (no sample within its window),
    # reported but not failed. A frame missing in all folders is fine.
    folders = [d for d in sorted(os.listdir(S)) if os.path.isdir(os.path.join(S, d)) and frames(os.path.join(S, d))
               and d != master_dir]
    have = {d: set(frames(os.path.join(S, d))) for d in folders}
    mset = set(mframes)
    orphans = {d: sorted(have[d] - mset)[:5] for d in folders if have[d] - mset}
    idx = sorted(int(n) for n in mset)
    edges = set()
    for k, i in enumerate(idx):
        if k == 0 or idx[k - 1] != i - 1 or k == len(idx) - 1 or idx[k + 1] != i + 1:
            edges.add('%07d' % i)
    edge_missing = {d: sorted(edges - have[d]) for d in folders if edges - have[d]}
    interior = {d: len(mset - have[d] - edges) for d in folders if mset - have[d] - edges}
    rep.check('C10', not orphans and not edge_missing,
              'complete or absent: %d master frames, %d stretch edge frames complete, no follower file without its '
              'master frame%s%s%s' % (len(mset), len(edges), ' ORPHANS %s' % orphans if orphans else '',
                                      ' EDGE-INCOMPLETE %s' % edge_missing if edge_missing else '',
                                      '; interior frames without a sample (sensor gaps): %s' % interior
                                      if interior else ''))

    # ------------------------------------------------------------ C8 GNSS shape
    rows = follower_rows('gnss')
    if rows:
        bad, nfix, nnofix = [], 0, 0
        for n, y in rows.items():
            fv = y.get('fix_valid')
            st = (y.get('status') or {}).get('status')
            has_pos = any(k in y for k in ('latitude', 'longitude', 'altitude', 'position_covariance'))
            if fv is True:
                nfix += 1
                if not has_pos or st is None or st < 0:
                    bad.append((n, 'fix without position'))
            elif fv is False:
                nnofix += 1
                if has_pos or 'status' not in y or 'header' not in y:
                    bad.append((n, 'no-fix shape'))
            else:
                bad.append((n, 'no fix_valid'))
            for k in ('latitude', 'longitude', 'altitude'):
                v = y.get(k)
                if isinstance(v, float) and math.isnan(v):
                    bad.append((n, 'NaN ' + k))
        rep.check('C8', not bad, 'gnss: %d with fix (lat/lon/alt/cov), %d without fix (header+status, '
                  'fix_valid false, no position keys)%s' % (nfix, nnofix, (' BAD %s' % bad[:3]) if bad else ''))
    else:
        rep.add('C8', 'SKIP', 'gnss: no files')

    # ------------------------------------------------------------ C9 IMU yaml + CSV
    for folder, rate in (('imu_um7', 20.0), ('imu_ouster', 100.0)):
        rows = follower_rows(folder)
        csvp = os.path.join(S, folder, 'samples.csv')
        if not rows and not os.path.exists(csvp):
            rep.add('C9', 'SKIP', '%s: absent' % folder)
            continue
        keys = ('orientation', 'orientation_covariance', 'angular_velocity', 'angular_velocity_covariance',
                'linear_acceleration', 'linear_acceleration_covariance', 'header')
        bad = [n for n, y in rows.items() if not all(k in y for k in keys)]
        nrows = 0
        mono_ok = True
        if os.path.exists(csvp):
            with open(csvp) as f:
                head = f.readline().strip().split(',')
                last = None
                for line in f:
                    nrows += 1
                    try:
                        t = int(line.split(',', 1)[0])
                        if last is not None and t < last:
                            mono_ok = False
                        last = t
                    except ValueError:
                        mono_ok = False
        exp_rows = rate * a.recording_sec if a.recording_sec else None
        ok_rows = nrows > 0 and (exp_rows is None or abs(nrows - exp_rows) <= max(0.1 * exp_rows, 3 * rate / 10))
        rep.check('C9', rows and not bad and ok_rows and mono_ok,
                  '%s: %d per-frame yaml with orientation/velocity/acceleration/covariances; samples.csv %d rows%s, '
                  'stamps non-decreasing %s' % (folder, len(rows), nrows,
                                               (' (expected ~%.0f = %.0f Hz x %.1f s)' % (exp_rows, rate, a.recording_sec))
                                               if exp_rows else '', mono_ok))

    # ------------------------------------------------------------ truth checks
    if truth:
        ev = truth['events']
        # pairing time of each follower frame: stamp + the sample offset the
        # handler applies (own mid-exposure and/or a constant, see the provenance)
        const, own = 0, False
        for y in frows.values():
            sync = y.get('sync') or {}
            own = 'own_exposure' in str(sync.get('sample_offset_source', ''))
            const = (sync.get('sample_offset_ns') or 0) - ((y.get('exposure_time') or 0) // 2 if own else 0)
            break
        t_lwir = sorted((e['stamp'] + const + ((e.get('exposure') or 0) // 2 if own else 0), e['img_name'])
                        for e in ev if e['kind'] == 'lwir')
        bad = []
        for n, y in frows.items():
            tgt = master[n]['target']
            best = min(t_lwir, key=lambda s: abs(s[0] - tgt))
            if y.get('img_name') != best[1] and follower_dir not in expect_arrival:
                bad.append((n, y.get('img_name'), best[1]))
        if follower_dir not in expect_arrival:
            rep.check('T1', not bad, '%s: every frame got the camera frame closest to the master mid-exposure '
                      '(follower paired at %s)%s'
                      % (follower_dir, 'its own mid-exposure' if own else 'its stamp',
                         (' BAD %s' % bad[:3]) if bad else ''))
        scans = sorted(e['stamp'] for e in ev if e['kind'] == 'ouster')
        if scans and 'lidar' not in expect_arrival:
            rows = lrows['lidar_pointcloud']
            off = None
            for y in rows.values():
                off = (y.get('sync') or {}).get('scan_offset_ns')
                break
            bad, start_closest_differs = [], 0
            for n, y in rows.items():
                tgt = master[n]['target']
                best = min(scans, key=lambda s: abs(s + off - tgt))
                naive = min(scans, key=lambda s: abs(s - tgt))
                start_closest_differs += best != naive
                if y.get('timestamp') != best:
                    bad.append((n, y.get('timestamp'), best))
            rep.check('T2', not bad, 'LiDAR: every frame got the scan whose crop-box sweep centre is closest '
                      '(%d of %d frames differ from the scan-START-closest choice)%s'
                      % (start_closest_differs, len(rows), (' BAD %s' % bad[:3]) if bad else ''))
        for folder, kind in (('gnss', 'gnss'), ('dht22', 'dht22'), ('odom', 'odom'), ('imu_um7', 'um7'),
                             ('imu_ouster', 'ouster_imu')):
            rows = follower_rows(folder)
            samples = sorted(e['stamp'] for e in ev if e['kind'] == kind)
            if not rows or not samples or folder in expect_arrival:
                continue
            bad = []
            for n, y in rows.items():
                tgt = master[n]['target']
                best = min(samples, key=lambda s: abs(s - tgt))
                got = (y.get('header') or {}).get('stamp')
                if got != best:
                    bad.append((n, (got - tgt) / MS if got else None, (best - tgt) / MS))
            rep.check('T3', not bad, '%s: every frame got the closest sample (not the last one before)%s'
                      % (folder, (' BAD %s' % bad[:3]) if bad else ''))

    print('RESULT: %s (%d failed)' % ('PASS' if rep.failed == 0 else 'FAIL', rep.failed))
    return 1 if rep.failed else 0


if __name__ == '__main__':
    sys.exit(main())
