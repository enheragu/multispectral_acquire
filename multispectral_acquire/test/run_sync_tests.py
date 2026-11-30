#!/usr/bin/env python3
"""End-to-end pairing tests of the buffer handlers with synthetic sensors.

    run_sync_tests.py [--port 11413] [--out DIR] [--only nominal,uptime,...]

(--out default: <tmp>/multispectral_acquire_tests/sync)

Needs a built workspace with multispectral_acquire, multispectral_acquire_gui
and temperature_driver, sourced. Starts its OWN roscore on --port (refuses
11311, the robot's main master) and, per scenario:
  1. launches test/launch/sync_test_<rig>.launch, i.e. the production buffer
     handler (and LiDAR crop) launch files, writing to <out>/<scenario>/session;
  2. runs sim_sensors.py with the scenario's timing/clock faults and switches
     the rig's recording on (and the other rig's, to check they are separate);
  3. stops everything and runs check_capture.py plus the scenario's own checks.
Everything it starts is stopped at the end (also on Ctrl-C). The runner stands
in for the rig's recording_control and storage_monitor nodes: it publishes
<rig>/recording_enabled and <rig>/storage_monitor/disk_writable (true unless a
scenario says otherwise).

Scenarios:
  nominal          valid stamps; LWIR, scan choice, slow sensors, GNSS losing its
                   fix halfway, IMU yaml + CSV row counts, provenance, time sources
  uptime           LWIR on an uptime clock, Ouster on uncorrected TAI (+37 s):
                   pairing by arrival, files and ~time_source marked "arrival"
  late_followers   LWIR delivered 200 ms and Ouster 300 ms late, master early:
                   bounded wait still picks the best sample
  late_scan        one Ouster scan 1.25 s late: LiDAR stays on header stamps
  late_master      master delivered 400 ms late: followers already bracketed
  lidar_gaps       images before the cloud, reflec missing for 4 s, 2.5 s of
                   dropped scans, crop box on the scan seam
  rig_switch       Multispectral handlers ignore /Fisheye/recording_enabled;
                   recording started and stopped mid-run cuts whole frames
                   (every follower file has its master frame and vice versa)
  fisheye          Fisheye rig (4 Hz rear camera at its mid-exposure, full cloud
                   with scan offset), ignores /Multispectral/recording_enabled
  disk_gate        storage monitor silent at first, then disk_writable true/false/true:
                   nothing written (no folder created) before the first true and
                   while false, writing resumes when true, the IMU CSV logs too
  respawn          kill -9 of a follower with a CSV log, of the master handler and of a
                   crop node while recording: each comes back, the frames go on,
                   no follower file without its master frame, CSV rows whole
  gnss_time        gnss yaml with gnss_time (TimeReference) and fix_quality; NMEA
                   sentences CSV; the late_master run checks that a CSV logger
                   of a message type that is not installed idles with a WARN
  gui_topic        GUI back end changes only its rig's recording, via the owner's service
  calibration      calibration_mode:=true: no crop nodes, uncropped cloud and LiDAR images,
                   LWIR frames and LiDAR scans between paired frames as <frame>_<n> at most
                   2 Hz, pixels as .npy, paired frames as in normal mode; the production
                   launch file names the session calib_<session> (mult_ otherwise)
"""
import argparse
import csv
import glob
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, 'sim_sensors.py')
CHECK = os.path.join(HERE, 'check_capture.py')
LAUNCH = {'multispectral': os.path.join(HERE, 'launch', 'sync_test_multispectral.launch'),
          'fisheye': os.path.join(HERE, 'launch', 'sync_test_fisheye.launch')}
NS = {'multispectral': 'Multispectral', 'fisheye': 'Fisheye'}
N_BUFFERS = {'multispectral': 13, 'fisheye': 7}   # buffer_* nodes per rig
FISHEYE_SIM = ['--ns', 'Fisheye', '--master-name', 'frontal_camera', '--follower-name', 'rear_camera',
               '--lwir-rate', '4', '--lwir-latency-ms', '130', '--lwir-time-domain', 'sw_calibrated',
               '--follower-exposure-ms-min', '10', '--follower-exposure-ms-max', '120']
OFFSET_PLAIN_MS = 51.37        # crop box cols 487-565 of 1024, 10 Hz: (47.56 + 55.18) / 2
MS = 1e6
NON_FRAME_FOLDERS = {'gnss_nmea'}   # per-session CSV logs, no per-frame files


def rng(a, b):
    return ','.join(str(i) for i in range(a, b))


SCENARIOS = {
    'nominal': dict(rig='multispectral', sim=['--duration', '20', '--gnss-fix-until', '10'],
                    check=['--expect-offset-ms', str(OFFSET_PLAIN_MS)], csv=True),
    'uptime': dict(rig='multispectral', sim=['--duration', '15', '--lwir-clock', 'uptime', '--ouster-clock', 'tai'],
                   check=['--expect-arrival', 'lwir,lidar,imu_ouster', '--expect-offset-ms', str(OFFSET_PLAIN_MS)],
                   arrival=['buffer_lwir', 'buffer_ouster_sync', 'buffer_imu_ouster', 'buffer_pointcloud_store', 'buffer_range_store', 'buffer_reflec_store',
                            'buffer_signal_store', 'buffer_nearir_store']),
    'late_followers': dict(rig='multispectral',
                           sim=['--duration', '15', '--lwir-latency-ms', '200', '--ouster-latency-ms', '300',
                                '--visible-latency-ms', '60'],
                           check=['--expect-offset-ms', str(OFFSET_PLAIN_MS)]),
    # one scan (all 5 products) delivered 1.25 s late: beyond the 1 s stamp
    # tolerance, but a single scan must not flip the LiDAR to arrival time
    'late_scan': dict(rig='multispectral', sim=['--duration', '12', '--ouster-late-scans', '60'],
                      check=['--only', 'C1,C2,C5,C6', '--expect-offset-ms', str(OFFSET_PLAIN_MS)]),
    'late_master': dict(rig='multispectral', sim=['--duration', '15', '--visible-latency-ms', '400'],
                        launch_args=['nmea_type:=nmea_msgs/NotInstalled'],
                        check=['--expect-offset-ms', str(OFFSET_PLAIN_MS)]),
    'lidar_gaps': dict(rig='multispectral',
                       sim=['--duration', '20', '--ouster-images-first', '1', '--ouster-skip-products', 'reflec_image',
                            '--ouster-skip-scans', rng(60, 100), '--ouster-drop-scans', rng(130, 155),
                            '--ouster-t-layout', 'shifted'],
                       check=['--only', 'C1,C2,C4,C6,T1,T2', '--expect-offset-ms', '49.95']),
    # The 1 Hz sensors are ~0.5 s after the targets (long waits) and recording
    # is switched 0.25 s after master frames 4 and 11 arrive, i.e. while their
    # GNSS/DHT22 samples are still awaited: frames 5..11 must be stored whole.
    'rig_switch': dict(rig='multispectral', sim=['--duration', '16', '--slow-offset-ms', '800'],
                       other_rig_first=True, switch_frames=(4, 11),
                       check=['--expect-offset-ms', str(OFFSET_PLAIN_MS)]),
    'fisheye': dict(rig='fisheye', sim=['--duration', '16', '--slow-offset-ms', '800'] + FISHEYE_SIM,
                    other_rig_first=True, switch_frames=(4, 11), check=[]),
    # Recording toggled by the simulator right after master frames 3, 6, 9, 12,
    # 15 and 18 (on, off, ...): every process gets the frame and the toggle in
    # its own order. Frames must be complete or absent: every folder holds
    # exactly the master's frames (4..6, 10..12, 16..18, give or take the frame
    # at each edge, which the master alone decides).
    'rec_jitter': dict(rig='multispectral', sim=['--duration', '22', '--slow-offset-ms', '800',
                                                  '--rec-toggle-frames', '3,6,9,12,15,18'],
                       sim_controls_recording=True, complete_frames=True,
                       check=['--only', 'C1,C2,C4,C5,C10,C11']),
    # no word from the storage monitor when recording starts (nothing may be
    # created, not even the session folder), writable from master frame 6,
    # not writable again from frame 11 and writable from frame 14 again: only
    # frames 7..11 and 15.. may be written, the IMU CSV logs resume at 14
    'disk_gate': dict(rig='multispectral', sim=['--duration', '19'], disk_silent=True,
                      actions=[(2, 'rec', True), (6, 'disk', True), (11, 'disk', False), (14, 'disk', True)],
                      check=['--only', 'C1,C2,C4,C5,C11']),
    # handlers killed (SIGKILL) 0.25 s after master frames 6, 12 and 20 while
    # recording: roslaunch respawns them (3 s); gaps around the kills only
    'respawn': dict(rig='multispectral', sim=['--duration', '32'],
                    kills=[(6, 'buffer_imu_um7'), (12, 'buffer_visible'), (20, 'pointcloud_crop')],
                    check=['--only', 'C1,C2,C4,C11']),
    # GNSS time reference + fix quality attached to each gnss yaml, raw NMEA
    # sentences logged to gnss_nmea/sentences.csv
    'gnss_time': dict(rig='multispectral',
                      sim=['--duration', '12', '--time-reference-rate', '1', '--nmea-rate', '1',
                           '--fix-quality-topic', '/gnss/fix_quality'],
                      launch_args=['gnss_fix_quality_topic:=/gnss/fix_quality'],
                      check=['--only', 'C1,C7,C8']),
    'gui_topic': dict(gui=True),
    # calibration mode with the default caps (2 Hz LWIR and LiDAR)
    'calibration': dict(rig='multispectral', sim=['--duration', '15'], launch_args=['calibration_mode:=true'],
                        check=['--calibration', '--caps', 'lwir=2,lidar=2', '--expect-offset-ms',
                               str(OFFSET_PLAIN_MS)]),
}


class Runner:
    def __init__(self, a):
        self.a = a
        self.port = a.port
        self.env = dict(os.environ, ROS_MASTER_URI='http://localhost:%d' % a.port, ROS_HOSTNAME='localhost')
        os.environ.update(ROS_MASTER_URI=self.env['ROS_MASTER_URI'], ROS_HOSTNAME='localhost')
        self.procs = []
        self.results = []

    # ------------------------------------------------------------ processes
    def start(self, cmd, log):
        f = open(log, 'w')
        p = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, env=self.env, start_new_session=True)
        p._log = f
        self.procs.append(p)
        return p

    def stop(self, p, timeout=15):
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
            try:
                p.wait(timeout)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()
        p._log.close()
        if p in self.procs:
            self.procs.remove(p)

    def stop_all(self):
        for p in reversed(list(self.procs)):
            self.stop(p)

    def start_master(self):
        self.master = self.start(['roscore', '-p', str(self.port)], os.path.join(self.a.out, 'roscore.log'))
        import rosgraph
        for _ in range(100):
            if rosgraph.is_master_online():
                break
            time.sleep(0.2)
        else:
            raise RuntimeError('private master did not come up on port %d' % self.port)
        import rospy
        from std_msgs.msg import Bool
        rospy.init_node('sync_test_runner', anonymous=True, disable_signals=True)
        self.rospy = rospy
        self.rec = {r: rospy.Publisher('/%s/recording_enabled' % NS[r], Bool, queue_size=1, latch=True)
                    for r in NS}
        self.disk = {r: self.disk_publisher(r, True) for r in NS}

    def disk_publisher(self, rig, writable):
        """Latched stand-in of the rig's storage monitor; None: silent so far."""
        from std_msgs.msg import Bool
        pub = self.rospy.Publisher('/%s/storage_monitor/disk_writable' % NS[rig], Bool, queue_size=1, latch=True)
        if writable is not None:
            pub.publish(Bool(writable))
        return pub

    def set_disk(self, rig, writable):
        from std_msgs.msg import Bool
        self.disk[rig].publish(Bool(writable))
        return self.rospy.Time.now().to_nsec()

    def set_recording(self, rig, on):
        from std_msgs.msg import Bool
        self.rec[rig].publish(Bool(on))
        return self.rospy.Time.now().to_nsec()

    def wait_handlers(self, rig, timeout=40):
        import rosgraph
        master = rosgraph.Master('/sync_test_runner')
        ns = '/%s/buffer_' % NS[rig]
        t0 = time.time()
        while time.time() - t0 < timeout:
            nodes = set()
            pubs, subs, _ = master.getSystemState()
            for _, ns_nodes in pubs + subs:
                nodes.update(n for n in ns_nodes if n.startswith(ns))
            if len(nodes) >= N_BUFFERS[rig]:
                time.sleep(2.0)        # let the subscriptions connect
                return True
            time.sleep(0.5)
        return False

    def time_sources(self, rig):
        from std_msgs.msg import String
        out = {}
        topics = [t for t, _ in self.rospy.get_published_topics() if t.endswith('/time_source')
                  and t.startswith('/%s/' % NS[rig])]
        for t in topics:
            try:
                out[t.split('/')[-2]] = self.rospy.wait_for_message(t, String, timeout=3.0).data
            except Exception:
                out[t.split('/')[-2]] = None
        return out

    # ------------------------------------------------------------ scenarios
    def run_scenario(self, name, sc):
        print('\n' + '=' * 90 + '\nSCENARIO %s\n' % name + '=' * 90, flush=True)
        d = os.path.join(self.a.out, name)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        if sc.get('gui'):
            return self.run_gui(d)
        rig = sc['rig']
        other = 'fisheye' if rig == 'multispectral' else 'multispectral'
        master_topic = '/%s/%s/image_with_metadata' % (NS[rig], 'visible_camera' if rig == 'multispectral'
                                                      else 'frontal_camera')
        self.master_count = 0

        def count(_msg):
            self.master_count += 1
        master_sub = self.rospy.Subscriber(master_topic, self.rospy.AnyMsg, count)
        session = os.path.join(d, 'session')
        if sc.get('disk_silent'):
            self.disk[rig].unregister()                   # handlers start without any disk_writable
            self.disk[rig] = self.disk_publisher(rig, None)
        launch = self.start(['roslaunch', LAUNCH[rig], 'output_path:=' + session] + sc.get('launch_args', []),
                            os.path.join(d, 'launch.log'))
        fails = []
        if not self.wait_handlers(rig):
            fails.append('handlers did not come up')
        truth = os.path.join(d, 'truth.json')
        sim = self.start([sys.executable, SIM, '--truth', truth] + sc['sim'], os.path.join(d, 'sim.log'))
        on_other = on_ns = None
        if sc.get('other_rig_first'):
            on_other = self.set_recording(other, True)
        self.action_log = []
        if sc.get('switch_frames'):
            first, last = sc['switch_frames']
            self.wait_master_frames(rig, first + 1)
            time.sleep(0.25)
            on_ns = self.set_recording(rig, True)
            self.wait_master_frames(rig, last + 1)
            time.sleep(0.25)
            self.set_recording(rig, False)            # mid-run stop: followers still in flight
        elif sc.get('sim_controls_recording'):
            pass                                      # sim_sensors.py switches it (--rec-toggle-frames)
        elif sc.get('kills'):
            on_ns = self.set_recording(rig, True)
            self.kill_log = []
            for frame, node in sc['kills']:
                self.wait_master_frames(rig, frame + 1)
                time.sleep(0.25)
                self.kill_log.append(self.kill_node('/%s/%s' % (NS[rig], node)))
        elif sc.get('actions'):
            # (master frame index, 'rec'|'disk', value): applied 0.25 s after that frame arrived
            for frame, what, value in sc['actions']:
                self.wait_master_frames(rig, frame + 1)
                time.sleep(0.25)
                exists = os.path.exists(session)
                if what == 'rec':
                    t = self.set_recording(rig, value)
                    on_ns = t if value else on_ns
                else:
                    t = self.set_disk(rig, value)
                self.action_log.append((frame, what, value, t, exists))
        else:
            on_ns = self.set_recording(rig, True)
        sim.wait()
        self.stop(sim)
        time.sleep(2.0)                                   # last frames decided (max wait <= 1.3 s)
        sources = self.time_sources(rig)
        topics = [t for t, _ in self.rospy.get_published_topics()]
        off_ns = self.set_recording(rig, False)
        if on_other:
            self.set_recording(other, False)
        time.sleep(1.5)
        self.stop(launch)
        master_sub.unregister()
        print('time sources: %s' % sources)

        # generic dataset checks
        cmd = [sys.executable, CHECK, session, '--truth', truth, '--rig', rig] + sc.get('check', [])
        r = subprocess.run(cmd, env=self.env)
        if r.returncode:
            fails.append('check_capture.py')
        # scenario checks
        log = open(os.path.join(d, 'launch.log')).read()
        events = json.load(open(truth))['events']
        fails += self.common_checks(rig, sc, session, log, sources)
        if sc.get('csv'):
            fails += self.csv_checks(session, events, on_ns, off_ns)
        if sc.get('other_rig_first'):
            fails += self.rig_checks(rig, session, on_ns)
        if sc.get('switch_frames'):
            fails += self.whole_frame_checks(rig, session, sc['switch_frames'])
        if sc.get('complete_frames'):
            fails += self.complete_frame_checks(rig, session, events)
        if name == 'disk_gate':
            fails += self.disk_gate_checks(session, log)
        if name == 'gnss_time':
            fails += self.gnss_time_checks(session, events, on_ns, off_ns)
        if name == 'late_master':
            self.say('not available on this system' in log and not os.path.exists(os.path.join(session, 'gnss_nmea')),
                     'CSV logger of a message type that is not installed: WARN and idle (no folder)', fails,
                     'csv_log idle')
        if any(a[1] == 'disk' for a in sc.get('actions', [])):
            self.set_disk(rig, True)                  # latched: do not leave it false for the next scenario
        if name == 'lidar_gaps':
            fails += self.gap_checks(session, log)
        if name == 'calibration':
            fails += self.calibration_checks(session, log, events, topics)
        if sc.get('kills'):
            fails += self.respawn_checks(rig, session, log)
        self.results.append((name, fails))
        print('SCENARIO %s: %s' % (name, 'PASS' if not fails else 'FAIL %s' % fails), flush=True)

    def say(self, ok, text, fails, tag):
        print('%-5s %s' % ('PASS' if ok else 'FAIL', text))
        if not ok:
            fails.append(tag)

    def common_checks(self, rig, sc, session, log, sources):
        fails = []
        self.say('Traceback' not in log, 'no Python traceback in the handler logs', fails, 'traceback')
        want_arrival = set(sc.get('arrival', []))
        # None: the handler got no input in this scenario (e.g. the NMEA logger)
        bad = {k: v for k, v in sources.items()
               if v is not None and v != ('arrival' if k in want_arrival else 'header')}
        core = {'buffer_visible', 'buffer_lwir', 'buffer_ouster_sync'} if rig == 'multispectral' else \
            {'buffer_frontal', 'buffer_rear', 'buffer_pointcloud'}
        bad.update({k: 'missing' for k in core if sources.get(k) is None})
        self.say(sources and not bad, 'latched ~time_source of %d handlers as expected (arrival: %s)%s'
                 % (len(sources), sorted(want_arrival & set(sources)) or 'none', ' BAD %s' % bad if bad else ''),
                 fails, 'time_source topic')
        n = log.count('-> ARRIVAL')
        if want_arrival:
            self.say(n >= 1, 'arrival-mode WARN logged (%d lines)' % n, fails, 'arrival warn')
        else:
            self.say(n == 0, 'no stream ever switched to arrival time (%d WARN lines)' % n, fails, 'arrival flip')
        missing = [p for p in glob.glob(session + '/*/*.yaml') if 'sync_info_missing' in open(p).read()]
        self.say(not missing, 'no file stored without its pairing provenance (%d)' % len(missing), fails,
                 'sync_info_missing')
        return fails

    def csv_checks(self, session, events, on_ns, off_ns):
        fails = []
        for folder, kind in (('imu_um7', 'um7'), ('imu_ouster', 'ouster_imu')):
            path = os.path.join(session, folder, 'samples.csv')
            if not os.path.exists(path):
                self.say(False, '%s exists' % path, fails, 'csv')
                continue
            with open(path) as f:
                rows = sum(1 for _ in f) - 1
            # samples published while recording (handler reception is a few ms later)
            exp = sum(1 for e in events if e['kind'] == kind and on_ns <= e['pub'] <= off_ns)
            self.say(abs(rows - exp) <= 3, '%s/samples.csv has %d rows, %d samples were published while '
                     'recording' % (folder, rows, exp), fails, 'csv rows')
        return fails

    def rig_checks(self, rig, session, on_ns):
        fails = []
        master = 'visible' if rig == 'multispectral' else 'frontal'
        early = []
        n = 0
        for p in glob.glob(os.path.join(session, master, '*.yaml')):
            y = yaml.safe_load(open(p))
            n += 1
            if y['sync']['arrival_ns'] < on_ns:
                early.append(os.path.basename(p))
        self.say(n > 0 and not early, '%s stored only after /%s/recording_enabled (the other rig\'s switch was on '
                 'for the first frames): %d files, %d before' % (master, NS[rig], n, len(early)), fails, 'rig switch')
        return fails

    def wait_master_frames(self, rig, n, timeout=60):
        """Block until n master frames have been seen on the master topic."""
        t0 = time.time()
        while self.master_count < n and time.time() - t0 < timeout:
            time.sleep(0.005)

    def whole_frame_checks(self, rig, session, switch_frames):
        """Recording started and stopped while followers were waiting: every
        follower folder holds exactly the master's frames."""
        fails = []
        master = 'visible' if rig == 'multispectral' else 'frontal'
        names = lambda d: set(os.path.basename(p)[:-5] for p in glob.glob(os.path.join(session, d, '[0-9]*.yaml')))
        frames = names(master)
        want = set('%07d' % i for i in range(switch_frames[0] + 1, switch_frames[1] + 1))
        self.say(frames == want, '%s frames recorded = those that arrived between the switches: %s'
                 % (master, sorted(frames)), fails, 'recorded frames')
        bad = {}
        for d in sorted(os.listdir(session)):
            if d == master or d in NON_FRAME_FOLDERS or not os.path.isdir(os.path.join(session, d)):
                continue
            got = names(d)
            if got != frames:
                bad[d] = {'orphans': sorted(got - frames), 'missing': sorted(frames - got)}
        self.say(frames and not bad, 'start/stop cut whole frames: %d %s frames, every follower folder has exactly '
                 'them%s' % (len(frames), master, ' BAD %s' % bad if bad else ''), fails, 'whole frames')
        return fails

    def complete_frame_checks(self, rig, session, events):
        """Every frame complete or absent: each follower folder holds exactly the
        master's frames, and the master's frames are runs that start/end at the
        recording toggles (within one frame)."""
        fails = []
        master = 'visible' if rig == 'multispectral' else 'frontal'
        names = lambda d: set(os.path.basename(p)[:-5] for p in glob.glob(os.path.join(session, d, '[0-9]*.yaml')))
        frames = names(master)
        bad = {}
        for d in sorted(os.listdir(session)):
            if d != master and d not in NON_FRAME_FOLDERS and os.path.isdir(os.path.join(session, d)):
                got = names(d)
                if got != frames:
                    bad[d] = {'orphans': sorted(got - frames), 'missing': sorted(frames - got)}
        self.say(frames and not bad, 'every frame complete or absent: %d %s frames, every folder has exactly '
                 'them%s' % (len(frames), master, ' BAD %s' % bad if bad else ''), fails, 'complete frames')
        toggles = [e['k'] for e in events if e['kind'] == 'rec_toggle']
        want = set()
        for on, off in zip(toggles[0::2], toggles[1::2]):
            want |= set(range(on + 1, off + 1))
        idx = set(int(n) for n in frames)
        edge = set()
        for k in toggles:
            edge |= {k, k + 1}
        self.say(idx - want <= edge and want - idx <= edge,
                 'recorded frames follow the toggles after frames %s (edge frames may go either way): %s'
                 % (toggles, sorted(idx)), fails, 'toggle frames')
        return fails

    def gnss_time_checks(self, session, events, on_ns, off_ns):
        import csv as csvmod
        fails = []
        rows = [yaml.safe_load(open(p)) for p in sorted(glob.glob(os.path.join(session, 'gnss', '*.yaml')))]
        bad = []
        for y in rows:
            g, q = y.get('gnss_time') or {}, y.get('fix_quality') or {}
            if not all(k in g for k in ('utc_ns', 'host_ns', 'host_minus_gnss_ns')) or \
                    abs(g['host_minus_gnss_ns'] - 80e6) > 1e6 or abs(g['sample_minus_fix_ns']) > 0.5e9 or \
                    q.get('data') not in (1, 4):
                bad.append((y['header']['stamp'], g, q))
        self.say(rows and not bad, 'every gnss yaml has gnss_time (utc_ns, host_ns, host_minus_gnss_ns = 80 ms) '
                 'and fix_quality of the closest samples: %d files%s' % (len(rows), ' BAD %s' % bad[:2] if bad else ''),
                 fails, 'gnss_time')
        path = os.path.join(session, 'gnss_nmea', 'sentences.csv')
        if not os.path.exists(path):
            self.say(False, 'gnss_nmea/sentences.csv exists', fails, 'nmea csv')
            return fails
        with open(path, newline='') as f:
            got = list(csvmod.DictReader(f))
        want = [e['sentence'] for e in events if e['kind'] == 'nmea' and on_ns <= e['pub'] <= off_ns]
        self.say(abs(len(got) - len(want)) <= 3 and all(r['sentence'].startswith('$GP') and r['sentence'].count(',') > 5
                                                      for r in got) and 'header_stamp_ns' in got[0],
                 'gnss_nmea/sentences.csv: %d rows (%d sentences published while recording), sentences intact '
                 '(quoted commas), columns %s' % (len(got), len(want), list(got[0]) if got else None),
                 fails, 'nmea csv')
        return fails

    def disk_gate_checks(self, session, log):
        fails = []
        acts = {(f, w, v): (t, ex) for f, w, v, t, ex in self.action_log}
        _, existed = acts[(6, 'disk', True)]       # recording on since frame 2, no disk_writable yet
        self.say(not existed, 'no session folder created while the disk was not writable (recording on)',
                 fails, 'folder on unwritable disk')
        idx = sorted(int(os.path.basename(p)[:-5]) for p in glob.glob(os.path.join(session, 'visible', '*.yaml')))
        last = max(idx or [0])
        self.say(idx == list(range(7, 12)) + list(range(15, last + 1)) and last >= 16,
                 'visible frames written = those that arrived while writable (7..11, 15..): %s' % idx,
                 fails, 'disk gate frames')
        t_off, t_on = acts[(11, 'disk', False)][0], acts[(14, 'disk', True)][0]
        for folder in ('imu_um7', 'imu_ouster'):
            with open(os.path.join(session, folder, 'samples.csv')) as f:
                arrivals = [int(r['arrival_ns']) for r in csv.DictReader(f)]
            gap = [a for a in arrivals if t_off + 0.5e9 < a < t_on]
            after = [a for a in arrivals if a > t_on + 0.5e9]
            self.say(not gap and len(after) > 10, '%s/samples.csv: no rows while not writable (%d), rows again '
                     'after the disk came back (%d)' % (folder, len(gap), len(after)), fails, 'csv resume')
        n = log.count('Dataset disk NOT writable')
        m = log.count('Dataset disk writable again')
        self.say(n >= 2 and m >= 2 and 'not written so far' in log and 'Resuming' in log,
                 'not-writable / writable-again logged by the handlers (%d / %d), skipped frames counted' % (n, m),
                 fails, 'disk gate log')
        tmp = glob.glob(os.path.join(session, '*', '.*.tmp'))
        self.say(not tmp, 'no temp files left (%d)' % len(tmp), fails, 'temp files')
        return fails

    @staticmethod
    def node_pid(name):
        import xmlrpc.client
        import rosgraph
        try:
            code, _, pid = xmlrpc.client.ServerProxy(rosgraph.Master('/sync_test_runner').lookupNode(name)).getPid('/r')
            return pid if code == 1 else None
        except Exception:
            return None

    def kill_node(self, name):
        """SIGKILL a node and wait for roslaunch to respawn it: (name, master frame, old pid, new pid)."""
        pid = self.node_pid(name)
        frame = self.master_count - 1
        if pid:
            os.kill(pid, signal.SIGKILL)
        t0 = time.time()
        new = None
        while time.time() - t0 < 20:
            new = self.node_pid(name)
            if new not in (None, pid):
                break
            time.sleep(0.2)
        print('killed %s (pid %s) after master frame %d: respawned as pid %s after %.1f s'
              % (name, pid, frame, new, time.time() - t0), flush=True)
        return name, frame, pid, new

    def respawn_checks(self, rig, session, log):
        fails = []
        names = lambda d: set(int(os.path.basename(p)[:-5]) for p in glob.glob(os.path.join(session, d, '[0-9]*.yaml')))
        back = [k for k in self.kill_log if k[2] and k[3] not in (None, k[2])]
        self.say(len(back) == len(self.kill_log), 'every killed node came back with a new pid: %s'
                 % [(k[0].rsplit('/', 1)[-1], k[2], k[3]) for k in self.kill_log], fails, 'respawn')
        master = names('visible')
        kill_frame = {k[0].rsplit('/', 1)[-1]: k[1] for k in self.kill_log}
        orphans = {}
        for d in sorted(os.listdir(session)):
            if d not in ('visible',) + tuple(NON_FRAME_FOLDERS) and os.path.isdir(os.path.join(session, d)):
                extra = names(d) - master
                if extra:
                    orphans[d] = sorted(extra)
        self.say(not orphans, 'no follower file without its master frame%s' % (' ORPHANS %s' % orphans if orphans else ''),
                 fails, 'orphans')
        k = kill_frame.get('buffer_visible', 0)
        self.say(any(i > k + 8 for i in master) and not set(range(k + 2, k + 4)) & master,
                 'master frames stop while buffer_visible is down and go on after its respawn (killed after %d): %s'
                 % (k, sorted(master)), fails, 'master respawn')
        # every follower has the master's frames except around the kills
        near = set()
        for f in kill_frame.values():
            near |= set(range(f - 1, f + 10))
        late = {d: sorted(master - names(d) - near) for d in ('lwir', 'lidar_pointcloud', 'imu_um7', 'gnss', 'odom')
                if master - names(d) - near}
        self.say(not late, 'followers have every master frame away from the kills%s' % (' MISSING %s' % late if late else ''),
                 fails, 'follower respawn')
        path = os.path.join(session, 'imu_um7', 'samples.csv')
        with open(path, newline='') as f:
            rows = list(csv.reader(f))
        width = {len(r) for r in rows}
        arrivals = [int(r[1]) for r in rows[1:]]
        self.say(len(width) == 1 and rows[0][0] == 'header_stamp_ns' and rows.count(rows[0]) == 1 and
                 len(arrivals) > 100, 'imu_um7/samples.csv after a kill -9 of its handler: %d rows, all %s columns, one '
                 'header' % (len(rows) - 1, sorted(width)), fails, 'csv respawn')
        return fails

    def gap_checks(self, session, log):
        fails = []
        rows = {}
        for p in sorted(glob.glob(os.path.join(session, 'lidar_pointcloud', '*.yaml'))):
            rows[os.path.basename(p)[:-5]] = yaml.safe_load(open(p))['sync']
        part = [n for n, s in rows.items() if s['products_missing']]
        ok = all(rows[n]['products_missing'] == ['reflec_image'] and
                 not os.path.exists(os.path.join(session, 'lidar_reflec', n + '.yaml')) and
                 all(os.path.exists(os.path.join(session, d, n + '.yaml'))
                     for d in ('lidar_range', 'lidar_signal', 'lidar_nearir')) for n in part)
        self.say(len(part) >= 2 and ok, 'frames whose scan lacks reflec_image are stored without it, the other 4 '
                 'products from the same scan: %s' % part, fails, 'partial scan')
        vis = sorted(os.path.basename(p)[:-5] for p in glob.glob(os.path.join(session, 'visible', '*.yaml')))
        nolidar = [n for n in vis if n not in rows]
        self.say(2 <= len(nolidar) <= 4 and 'No scan for' in log,
                 'frames inside the 2.5 s scan gap get no LiDAR (and a WARN): %s' % nolidar, fails, 'scan gap')
        n = log.count('straddles the scan seam')
        self.say(n == 1, 'crop box on the scan seam: WARN logged once (%d)' % n, fails, 'seam warn')
        return fails

    def calibration_checks(self, session, log, events, topics):
        fails = []
        self.say('crop_node' not in log, 'no LiDAR crop node launched', fails, 'crop nodes')
        dims = set()
        for d in ('lidar_pointcloud', 'lidar_range', 'lidar_reflec', 'lidar_signal', 'lidar_nearir'):
            for p in glob.glob(os.path.join(session, d, '*.yaml')):
                y = yaml.safe_load(open(p))
                dims.add((d, y['width'], y['height']))
        self.say(dims and all(w == 1024 for _, w, _ in dims), 'LiDAR stored uncropped (width, height): %s'
                 % sorted(set((w, h) for _, w, h in dims)), fails, 'uncropped')
        names = lambda d: [os.path.basename(p)[:-5] for p in glob.glob(os.path.join(session, d, '*.yaml'))]
        master = [n for n in names('visible') if n.isdigit()]
        inter = {d: sorted(n for n in names(d) if '_' in n) for d in ('lwir', 'lidar_pointcloud', 'lidar_reflec')}
        # 2 Hz caps, paired at ~1 Hz: one intermediate ~0.5 s after each paired
        # sample (none after the last one, and none where a frame was not paired)
        ok = all(len(master) - 3 <= len(v) <= len(master) for v in inter.values())
        idx = {d: sorted(set(int(n.split('_')[1]) for n in v)) for d, v in inter.items()}
        self.say(ok and set(idx['lidar_pointcloud']) <= {4, 5, 6} and set(idx['lwir']) <= set(range(13, 18)),
                 'one intermediate per frame at the cap (%d master frames): %s, indices %s'
                 % (len(master), {d: len(v) for d, v in inter.items()}, idx), fails, 'intermediates')
        gui = '/Multispectral/ouster/reflec_image_sync_cropped_sync'
        self.say(gui in topics, 'GUI LiDAR preview topic %s still published' % gui, fails, 'gui preview')
        # the production launch file: session folder prefix and crop nodes per mode
        env = dict(self.env, MULTISPECTRAL_VISIBLE_IP='0.0.0.0')
        for mode, prefix, crops in (('true', 'calib', 0), ('false', 'mult', 5)):
            args = ['multispectral_acquire', 'multispectral_launch.launch', 'calibration_mode:=' + mode,
                    'session_folder:=S', 'dataset_output_path:=/data']
            dump = subprocess.run(['roslaunch', '--dump-params'] + args, env=env, capture_output=True, text=True).stdout
            nodes = subprocess.run(['roslaunch', '--nodes'] + args, env=env, capture_output=True, text=True).stdout
            out = [l.split(': ', 1)[1] for l in dump.splitlines()
                   if l.startswith('/Multispectral/session_metadata/output_path')]
            n_crop = sum(1 for l in nodes.splitlines() if l.endswith('_crop'))
            self.say(out == ['/data/%s_S' % prefix] and n_crop == crops,
                     'multispectral_launch.launch calibration_mode:=%s: session folder %s, %d crop nodes'
                     % (mode, out, n_crop), fails, 'launch ' + mode)
        return fails

    def run_gui(self, d):
        fails = []
        # the test starts without any recording state: drop the runner's latched
        # switches of the earlier scenarios while it runs
        from std_msgs.msg import Bool
        for pub in self.rec.values():
            pub.unregister()
        r = subprocess.run([sys.executable, os.path.join(HERE, 'test_gui_recording_topic.py')], env=self.env)
        self.rec = {rig: self.rospy.Publisher('/%s/recording_enabled' % NS[rig], Bool, queue_size=1, latch=True)
                    for rig in NS}
        if r.returncode:
            fails.append('gui recording topic')
        self.results.append(('gui_topic', fails))
        print('SCENARIO gui_topic: %s' % ('PASS' if not fails else 'FAIL'), flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', type=int, default=11413)
    ap.add_argument('--out', default=os.path.join(tempfile.gettempdir(), 'multispectral_acquire_tests', 'sync'))
    ap.add_argument('--only', default='')
    a = ap.parse_args()
    if a.port == 11311:
        sys.exit('refusing to use port 11311 (main master)')
    os.makedirs(a.out, exist_ok=True)
    names = [n for n in (a.only.split(',') if a.only else SCENARIOS)]
    r = Runner(a)
    try:
        r.start_master()
        for n in names:
            r.run_scenario(n, SCENARIOS[n])
    finally:
        r.stop_all()
    print('\n' + '=' * 90)
    for n, f in r.results:
        print('%-16s %s' % (n, 'PASS' if not f else 'FAIL %s' % f))
    bad = [n for n, f in r.results if f]
    print('ALL: %s' % ('PASS' if not bad and len(r.results) == len(names) else 'FAIL %s' % bad))
    return 1 if bad or len(r.results) != len(names) else 0


if __name__ == '__main__':
    sys.exit(main())
