#!/usr/bin/env python3
"""Replay a bag of raw sensor topics through the Multiespectral buffer handlers
and check the pairing (run on the robot, on a PRIVATE master).

    source <ws>/devel/setup.bash
    replay_validate.py --bag <bag> [--out DIR] [--port 11413]
(--out default: <tmp>/multiespectral_acquire_tests/replay_<date>)
(or test/replay_validate.sh <ws> <bag> [out], which sources the workspace)

What it does:
  1. reads the bag index: raw topics, counts, duration; checks offline that the
     five Ouster products of each scan share one header.stamp, the delivery
     delay (bag time - header.stamp) per topic, and the per-point 't' layout of
     a few clouds inside the camera crop box (expected scan-centre offset);
  2. starts roscore on --port (never 11311) with use_sim_time, launches
     test/launch/sync_test_multiespectral.launch (the production buffer handler
     and LiDAR crop launch files, no camera drivers) writing to <out>/session;
  3. plays ONLY the raw sensor topics with `rosbag play --clock` (simulated time,
     so the handlers judge the recorded stamps against the recorded reception
     time, exactly as on the robot); /Fisheye/recording_enabled is switched on
     first and /Multiespectral/recording_enabled only --rig-switch-sec later;
  4. stops everything and checks the stored session (check_capture.py plus the
     bag-specific checks below), printing PASS/FAIL with the numbers.

Expected values for the 2026-11 indoor bag (int-p2 drivers, both cameras
sw_calibrated, GNSS without fix, robot static):
  - LWIR |delta| to the visible mid-exposure <= 16.7 ms (+3 ms margin), the
    LWIR frame closest to the target for every visible frame (T1; the bag's
    own samples are the ground truth, also for the scans T2 and the slow
    sensors T3);
  - all 5 LiDAR products of a frame from one scan (same stamp), scan-centre
    offset = the offline value of step 1 (about 51 ms if the crop box sits in
    the middle of the sweep), |delta| <= 50 ms;
  - GNSS yaml: fix_valid false, header + status only;
  - IMU yaml per frame and samples.csv rows = samples in the bag while
    recording (UM7 ~20 Hz, Ouster ~100 Hz);
  - no visible file from before /Multiespectral/recording_enabled.
"""
import argparse
import datetime
import glob
import importlib.util
import os
import shutil
import signal
import statistics
import subprocess
import sys
import tempfile
import time

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CHECK = os.path.join(HERE, 'check_capture.py')
LAUNCH = os.path.join(HERE, 'launch', 'sync_test_multiespectral.launch')
NODE = os.path.join(HERE, '..', 'scripts', 'buffer_handler_node.py')
OUSTER = ['/ouster/points', '/ouster/range_image', '/ouster/reflec_image', '/ouster/signal_image',
          '/ouster/nearir_image']
RAW_TOPICS = ['/Multiespectral/visible_camera/image_with_metadata', '/Multiespectral/lwir_camera/image_with_metadata',
              '/Multiespectral/visible_camera/time_domain', '/Multiespectral/lwir_camera/time_domain',
              '/ouster/imu', '/imu/data', '/gnss/fix', '/dht22/data', '/odometry/combined'] + OUSTER
# played when the bag has them (recorded only by newer setups)
OPTIONAL_TOPICS = ['/time_reference', '/gnss/nmea_sentence']
# kinds of the ground truth check_capture.py --truth understands
TRUTH_KIND = {'/Multiespectral/lwir_camera/image_with_metadata': 'lwir', '/ouster/points': 'ouster',
              '/gnss/fix': 'gnss', '/dht22/data': 'dht22', '/odometry/combined': 'odom', '/imu/data': 'um7',
              '/ouster/imu': 'ouster_imu'}
FOV = {'fov_enabled': True, 'fov_use_angular': True, 'fov_h_min_deg': -8.5, 'fov_h_max_deg': 19.0,
       'fov_v_min_deg': -11.5, 'fov_v_max_deg': 11.0}       # = multiespectral_launch.launch
MS = 1e6

FAILS = []


def say(ok, text, tag=None):
    print('%-5s %s' % ('PASS' if ok else 'FAIL', text), flush=True)
    if not ok:
        FAILS.append(tag or text[:40])


def info(text):
    print('INFO  %s' % text, flush=True)


def load_node_module():
    spec = importlib.util.spec_from_file_location('buffer_handler_node', NODE)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def offline_bag_checks(bag_path, bh, truth_path):
    """Facts read directly from the bag (no handlers involved). Also writes the
    bag's samples as ground truth for check_capture.py --truth (which follower
    sample is the closest to each visible target)."""
    import rosbag
    from sensor_msgs.msg import PointCloud2
    bag = rosbag.Bag(bag_path)
    tinfo = bag.get_type_and_topic_info().topics
    start, end = bag.get_start_time(), bag.get_end_time()
    info('bag %s: %.1f s, %s' % (bag_path, end - start,
         ', '.join('%s %d' % (t, tinfo[t].message_count) for t in sorted(tinfo))))
    present = [t for t in RAW_TOPICS if t in tinfo]
    missing = [t for t in RAW_TOPICS if t not in tinfo]
    say(not missing, 'bag has every raw topic the handlers need%s' % (' (missing %s)' % missing if missing else ''))
    optional = [t for t in OPTIONAL_TOPICS if t in tinfo]
    info('optional topics in the bag: %s' % (optional or 'none (no gnss_time / NMEA log to check)'))
    present += optional
    sync_topics = [t for t in tinfo if t.endswith('_sync') or '_sync_' in t]
    if sync_topics:
        info('bag also has handler outputs %s: not played' % sync_topics)

    # delivery delay per topic and Ouster stamps per product
    from multiespectral_acquire.msg import ImageWithMetadata
    stamps = {t: [] for t in OUSTER}
    lag = {}
    events = []
    for topic, raw, t in bag.read_messages(topics=[x for x in present if not x.endswith('time_domain')], raw=True):
        st = bh.raw_header_stamp_ns(raw[1])
        lag.setdefault(topic, []).append(t.to_nsec() - st)
        if topic in stamps:
            stamps[topic].append(st)
        if topic in TRUTH_KIND:
            ev = {'kind': TRUTH_KIND[topic], 'stamp': st, 'pub': t.to_nsec()}
            if ev['kind'] == 'lwir':
                ev['img_name'] = ImageWithMetadata().deserialize(raw[1]).metadata.img_name
            events.append(ev)
    import json
    with open(truth_path, 'w') as f:
        json.dump({'meta': {'bag': bag_path}, 'events': events}, f)
    for topic in sorted(lag):
        v = sorted(lag[topic])
        info('bag time - header.stamp %-52s median %8.1f ms, max %8.1f ms' % (topic, v[len(v) // 2] / MS, v[-1] / MS))
    worst = max((max(abs(x) for x in v) for v in lag.values()), default=0)
    say(worst < 1e9, 'every header.stamp within 1 s of its reception time (worst %.1f ms): no stream should '
        'fall back to arrival time' % (worst / MS))
    # Only scans inside the span every product covers: the bag can start or end
    # in the middle of a scan's products (e.g. 344 nearir images, 343 clouds).
    lo = max(min(v) for v in stamps.values() if v) if all(stamps.values()) else 0
    hi = min(max(v) for v in stamps.values() if v) if all(stamps.values()) else 0
    inner = {t: [x for x in v if lo <= x <= hi] for t, v in stamps.items()}
    pts = set(inner['/ouster/points'])
    shared = {t: (len(set(inner[t]) & pts), len(inner[t])) for t in OUSTER[1:]}
    edge = {t.split('/')[-1]: len(stamps[t]) - len(inner[t]) for t in OUSTER if len(stamps[t]) != len(inner[t])}
    say(pts and all(a == b for a, b in shared.values()),
        'every Ouster image stamp equals the stamp of a cloud (same scan, same stamp): %s%s'
        % ({t.split('/')[-1]: '%d/%d' % v for t, v in shared.items()},
           ' (ignored at the bag edges: %s)' % edge if edge else ''))

    # per-point t layout of a few clouds
    offs = []
    for i, (topic, msg, t) in enumerate(bag.read_messages(topics=['/ouster/points'])):
        if i % 50:
            continue
        c = PointCloud2()
        c.deserialize(msg.__class__.serialize and _serialize(msg))
        box = bh.fov_crop_box(c.width, c.height, FOV)
        r = bh.scan_fov_time_offset(c, box)
        whole = bh.scan_fov_time_offset(c, (0, c.height, 0, c.width))
        col0 = bh.scan_fov_time_offset(c, (0, c.height, 0, 1))
        colm = bh.scan_fov_time_offset(c, (0, c.height, c.width // 2, c.width // 2 + 1))
        if r:
            offs.append(r[0])
        info('cloud %d: %dx%d, crop box %s: t %.2f..%.2f ms -> offset %.2f ms; whole cloud t %.2f..%.2f ms; '
             't at column 0: %s ms, at column W/2: %s ms'
             % (i, c.height, c.width, box, r[1] / MS if r else -1, r[2] / MS if r else -1, r[0] / MS if r else -1,
                whole[1] / MS if whole else -1, whole[2] / MS if whole else -1,
                '%.2f..%.2f' % (col0[1] / MS, col0[2] / MS) if col0 else 'n/a',
                '%.2f..%.2f' % (colm[1] / MS, colm[2] / MS) if colm else 'n/a'))
    bag.close()
    expect = statistics.median(offs) / MS if offs else None
    say(expect is not None, 'scan-centre offset of the crop box from the bag clouds: %s ms'
        % ('%.2f' % expect if expect is not None else 'n/a'))
    return present, start, end, expect


def _serialize(msg):
    import io
    b = io.BytesIO()
    msg.serialize(b)
    return b.getvalue()


class Proc:
    def __init__(self, cmd, log, env):
        self.f = open(log, 'w')
        self.p = subprocess.Popen(cmd, stdout=self.f, stderr=subprocess.STDOUT, env=env, start_new_session=True)

    def stop(self, timeout=20):
        if self.p.poll() is None:
            os.killpg(self.p.pid, signal.SIGINT)
            try:
                self.p.wait(timeout)
            except subprocess.TimeoutExpired:
                os.killpg(self.p.pid, signal.SIGKILL)
                self.p.wait()
        self.f.close()


def count_in_bag(bag_path, topic, t0_ns, t1_ns):
    import rosbag
    n = 0
    with rosbag.Bag(bag_path) as bag:
        for _, _, t in bag.read_messages(topics=[topic], raw=True):
            n += t0_ns <= t.to_nsec() <= t1_ns
    return n


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--bag', required=True)
    ap.add_argument('--out', default=os.path.join(tempfile.gettempdir(), 'multiespectral_acquire_tests',
                                                  'replay_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S')))
    ap.add_argument('--port', type=int, default=11413)
    ap.add_argument('--rig-switch-sec', type=float, default=5.0)
    a = ap.parse_args()
    if a.port == 11311:
        sys.exit('refusing to use port 11311 (main master)')
    env = dict(os.environ, ROS_MASTER_URI='http://localhost:%d' % a.port, ROS_HOSTNAME='localhost')
    os.environ.update(ROS_MASTER_URI=env['ROS_MASTER_URI'], ROS_HOSTNAME='localhost')
    shutil.rmtree(a.out, ignore_errors=True)
    os.makedirs(a.out)
    session = os.path.join(a.out, 'session')
    info('multiespectral_acquire from %s' % subprocess.run(['rospack', 'find', 'multiespectral_acquire'],
                                                          capture_output=True, text=True).stdout.strip())
    info('output %s, private master port %d' % (a.out, a.port))

    bh = load_node_module()
    truth = os.path.join(a.out, 'bag_truth.json')
    present, bag_start, bag_end, expect_offset = offline_bag_checks(a.bag, bh, truth)

    procs = []
    try:
        procs.append(Proc(['roscore', '-p', str(a.port)], os.path.join(a.out, 'roscore.log'), env))
        import rosgraph
        for _ in range(100):
            if rosgraph.is_master_online():
                break
            time.sleep(0.2)
        import rospy
        from std_msgs.msg import Bool, String
        rospy.set_param('/use_sim_time', True)
        launch = Proc(['roslaunch', LAUNCH, 'output_path:=' + session], os.path.join(a.out, 'launch.log'), env)
        procs.append(launch)
        rospy.init_node('replay_validate', anonymous=True, disable_signals=True)
        rec = {r: rospy.Publisher('/%s/recording_enabled' % r, Bool, queue_size=1, latch=True)
               for r in ('Multiespectral', 'Fisheye')}
        # stand-in of the storage monitor: the handlers write nothing until it speaks
        disk = rospy.Publisher('/Multiespectral/storage_monitor/disk_writable', Bool, queue_size=1, latch=True)
        disk.publish(Bool(True))
        master = rosgraph.Master('/replay_validate')
        for _ in range(80):
            pubs, subs, _ = master.getSystemState()
            nodes = {n for _, ns in pubs + subs for n in ns if n.startswith('/Multiespectral/buffer_')}
            if len(nodes) >= 13:
                break
            time.sleep(0.5)
        say(len(nodes) >= 13, '13 buffer handlers up: %s' % sorted(nodes))
        time.sleep(3.0)
        rec['Fisheye'].publish(Bool(True))           # the other rig's switch must not start this rig
        play = Proc(['rosbag', 'play', '--clock', a.bag, '--topics'] + present, os.path.join(a.out, 'play.log'), env)
        procs.append(play)
        on_ns = None
        while play.p.poll() is None:
            now = rospy.Time.now().to_nsec()
            if on_ns is None and now >= int((bag_start + a.rig_switch_sec) * 1e9):
                rec['Multiespectral'].publish(Bool(True))
                on_ns = rospy.Time.now().to_nsec()
                info('/Multiespectral/recording_enabled on at bag time %+.2f s' % (on_ns / 1e9 - bag_start))
            time.sleep(0.02)
        play.stop()
        time.sleep(2.5)                              # last frames decided by the wall-clock timers
        sources = {}
        for t, _ in rospy.get_published_topics():
            if t.startswith('/Multiespectral/') and t.endswith('/time_source'):
                try:
                    sources[t.split('/')[-2]] = rospy.wait_for_message(t, String, timeout=3.0).data
                except Exception:
                    sources[t.split('/')[-2]] = None
        rec['Multiespectral'].publish(Bool(False))
        rec['Fisheye'].publish(Bool(False))
        time.sleep(2.0)
        launch.stop()
    finally:
        for p in reversed(procs):
            p.stop()

    print('\n--- stored session %s' % session)
    log = open(os.path.join(a.out, 'launch.log')).read()
    say('Traceback' not in log, 'no Python traceback in the handler logs')
    # None: the handler got no input from this bag (e.g. the NMEA logger)
    bad = {k: v for k, v in sources.items() if v is not None and v != 'header'}
    bad.update({k: 'missing' for k in ('buffer_visible', 'buffer_lwir', 'buffer_ouster_sync') if not sources.get(k)})
    say(sources and not bad, 'every handler with input pairs by header stamps (latched ~time_source): %s' % sources)
    on_ns = on_ns or int(bag_start * 1e9)
    rec_sec = bag_end - on_ns / 1e9
    cmd = [sys.executable, CHECK, session, '--rig', 'multiespectral', '--recording-sec', '%.2f' % rec_sec,
           '--min-frames', '5', '--truth', truth]
    if expect_offset is not None:
        cmd += ['--expect-offset-ms', '%.3f' % expect_offset]
    r = subprocess.run(cmd, env=env)
    if r.returncode:
        FAILS.append('check_capture.py')

    # bag-specific checks
    early = [os.path.basename(p) for p in glob.glob(os.path.join(session, 'visible', '*.yaml'))
             if yaml.safe_load(open(p))['sync']['arrival_ns'] < on_ns]
    nvis = len(glob.glob(os.path.join(session, 'visible', '*.yaml')))
    say(nvis > 0 and not early, 'per-rig recording: /Fisheye/recording_enabled alone stored nothing, %d visible '
        'frames after /Multiespectral/recording_enabled (%d before)' % (nvis, len(early)))
    for folder, topic in (('imu_um7', '/imu/data'), ('imu_ouster', '/ouster/imu')):
        path = os.path.join(session, folder, 'samples.csv')
        rows = sum(1 for _ in open(path)) - 1 if os.path.exists(path) else 0
        exp = count_in_bag(a.bag, topic, on_ns, int(bag_end * 1e9) + 1)
        say(abs(rows - exp) <= max(3, 0.01 * exp), '%s/samples.csv: %d rows, %d %s samples in the bag while '
            'recording (%.1f Hz)' % (folder, rows, exp, topic, exp / rec_sec if rec_sec > 0 else 0))
    print('\nRESULT: %s %s' % ('PASS' if not FAILS else 'FAIL', FAILS if FAILS else ''))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
