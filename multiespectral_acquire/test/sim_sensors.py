#!/usr/bin/env python3
"""Synthetic sensor publisher for the buffer handler tests (ROS1).

Publishes, in real time and with realistic delivery delays, every topic the
Multiespectral/Fisheye buffer handlers consume, using the exact message types:

  <ns>/visible_camera/image_with_metadata  master; header.stamp = exposure START,
                                            delivered visible_latency later
  <ns>/lwir_camera/image_with_metadata     30 Hz follower camera
  <ns>/{visible,lwir}_camera/time_domain   latched std_msgs/String
  /ouster/points                           PointCloud2 with the Ouster 'original'
                                            point layout incl. per-point 't'
  /ouster/{range,reflec,signal,nearir}_image  same scan stamp as the cloud
  /ouster/imu, /imu/data                   sensor_msgs/Imu
  /gnss/fix                                sensor_msgs/NavSatFix (fix / no fix)
  /odometry/combined                       nav_msgs/Odometry
  /dht22/data                              temperature_driver/TemperatureHumidity

Clocks: 'utc' stamps are the host wall-clock instant the sample represents;
'uptime' stamps are seconds since a fake boot (what an unlocked PTP slave or a
free-running device clock produces); host-stamped sensors (GNSS, DHT22, UM7,
odometry) are stamped when published, like their real drivers.

Every published message is recorded in a ground-truth JSON (--truth) that
check_capture.py compares against the stored dataset.

Run it only against a private master (the test runner uses port 11413).
"""
import argparse
import heapq
import json
import math
import os
import random
import sys
import threading
import time

import numpy as np
import rospy
from std_msgs.msg import String, Bool, UInt8
from sensor_msgs.msg import Image, PointCloud2, PointField, Imu, NavSatFix, NavSatStatus, TimeReference
from nav_msgs.msg import Odometry

from multiespectral_acquire.msg import ImageWithMetadata
from temperature_driver.msg import TemperatureHumidity

UPTIME_BASE_NS = 12345 * 10**9          # fake device uptime at the start of the run


def to_stamp(ns):
    return rospy.Time(int(ns // 10**9), int(ns % 10**9))


class Clock:
    def __init__(self, kind, start_wall_ns):
        self.kind = kind
        self.start = start_wall_ns

    def stamp(self, wall_ns):
        if self.kind == 'utc':
            return wall_ns
        if self.kind == 'uptime':
            return UPTIME_BASE_NS + (wall_ns - self.start)
        if self.kind == 'tai':                     # PTP on TAI, not corrected (+37 s)
            return wall_ns + 37 * 10**9
        raise ValueError(self.kind)


def ouster_cloud_template(height, width, period_ns, t_layout):
    """Return (fields, data bytes, t array [H,W]) of an organized Ouster cloud.

    Layout 'original' of ouster_ros: x,y,z,(pad),intensity f32, t u32,
    reflectivity u16, ring u16, ambient u16, (pad), range u32, point_step 48.
    t_layout: 'plain'   column v measured at v * period / W
              'shifted' column v measured at ((v + W/2) % W) * period / W
                        (destaggered cloud whose seam is at the image centre)
    """
    fields = [
        PointField('x', 0, PointField.FLOAT32, 1),
        PointField('y', 4, PointField.FLOAT32, 1),
        PointField('z', 8, PointField.FLOAT32, 1),
        PointField('intensity', 16, PointField.FLOAT32, 1),
        PointField('t', 20, PointField.UINT32, 1),
        PointField('reflectivity', 24, PointField.UINT16, 1),
        PointField('ring', 26, PointField.UINT16, 1),
        PointField('ambient', 28, PointField.UINT16, 1),
        PointField('range', 32, PointField.UINT32, 1),
    ]
    dt = np.dtype({'names': ['x', 'y', 'z', 'intensity', 't', 'reflectivity', 'ring', 'ambient', 'range'],
                   'formats': ['<f4', '<f4', '<f4', '<f4', '<u4', '<u2', '<u2', '<u2', '<u4'],
                   'offsets': [0, 4, 8, 16, 20, 24, 26, 28, 32], 'itemsize': 48})
    cols = np.arange(width)
    if t_layout == 'plain':
        meas = cols
    else:
        meas = (cols + width // 2) % width
    t_col = (meas * period_ns // width).astype(np.uint32)
    arr = np.zeros((height, width), dtype=dt)
    az = 2 * math.pi * cols / width
    rng = 5.0
    arr['x'] = (rng * np.cos(az))[None, :]
    arr['y'] = (rng * np.sin(az))[None, :]
    arr['z'] = np.linspace(-1, 1, height)[:, None]
    arr['t'] = t_col[None, :]
    arr['ring'] = np.arange(height)[:, None]
    arr['range'] = 5000
    # no return in the top two rows (sky) -> zero point, still has a t
    arr['x'][:2, :] = 0
    arr['y'][:2, :] = 0
    arr['z'][:2, :] = 0
    arr['range'][:2, :] = 0
    return fields, arr.tobytes(), np.broadcast_to(t_col[None, :], (height, width)).copy()


class Sim:
    def __init__(self, a):
        self.a = a
        self.rng = random.Random(a.seed)
        self.truth = []
        self.truth_lock = threading.Lock()
        self.ns = '/' + a.ns.strip('/')
        self.pubs = {}
        self.queue = []          # (publish_wall_ns, seq, fn, args)
        self.seq = 0

    def pub(self, topic, cls, latch=False):
        if topic not in self.pubs:
            self.pubs[topic] = rospy.Publisher(topic, cls, queue_size=50, latch=latch)
        return self.pubs[topic]

    def schedule(self, wall_ns, fn, *args):
        self.seq += 1
        heapq.heappush(self.queue, (wall_ns, self.seq, fn, args))

    def record(self, **kw):
        with self.truth_lock:
            self.truth.append(kw)

    # ---------------------------------------------------------------- builders
    def visible(self, k, exp_start_wall, exposure_ns):
        clock = self.vis_clock
        m = ImageWithMetadata()
        img = Image()
        img.height, img.width, img.encoding, img.step = 48, 64, 'bgr8', 64 * 3
        img.data = bytes([k % 256]) * (48 * 64 * 3)
        stamp = clock.stamp(exp_start_wall)
        img.header.stamp = to_stamp(stamp)
        img.header.frame_id = 'visible_camera_frame'
        m.image = img
        md = m.metadata
        md.header = img.header
        md.camera_timestamp = stamp
        md.exposure_time = exposure_ns
        md.half_exposure_timestamp = stamp + exposure_ns // 2
        md.frame_counter = k
        md.width, md.height, md.pixel_format = 64, 48, 'BayerRG8'
        md.timetag = time.strftime('%y-%m-%d_%H-%M-%S', time.localtime(exp_start_wall / 1e9)) + '_000000'
        md.img_name = '%07d' % k
        md.img_pair_name = 'UNSET'
        md.dataset_name = 'sim'
        return m, stamp

    def lwir(self, k, cap_wall):
        m = ImageWithMetadata()
        img = Image()
        img.height, img.width, img.encoding, img.step = 48, 64, 'mono8', 64
        img.data = bytes([k % 256]) * (48 * 64)
        stamp = self.lwir_clock.stamp(cap_wall)
        img.header.stamp = to_stamp(stamp)
        img.header.frame_id = 'lwir_camera_frame'
        m.image = img
        md = m.metadata
        md.header = img.header
        md.camera_timestamp = stamp
        exposure = int(self.rng.uniform(self.a.follower_exposure_ms_min, self.a.follower_exposure_ms_max) * 1e6)
        md.exposure_time = exposure
        md.half_exposure_timestamp = stamp + exposure // 2
        md.frame_counter = k
        md.width, md.height, md.pixel_format = 64, 48, 'Mono8'
        md.img_name = '%07d' % (100000 + k)        # LWIR's own counter, != visible name
        md.img_pair_name = 'UNSET'
        md.dataset_name = 'sim'
        return m, stamp

    # ------------------------------------------------------------------ setup
    def build(self):
        a = self.a
        t0 = rospy.Time.now().to_nsec() + int(a.start_delay * 1e9)
        self.t0 = t0
        end = t0 + int(a.duration * 1e9)
        self.vis_clock = Clock(a.visible_clock, t0)
        self.lwir_clock = Clock(a.lwir_clock, t0)
        self.ouster_clock = Clock(a.ouster_clock, t0)

        # time domains (latched, published once at start)
        if a.time_domains:
            for cam, dom in ((a.master_name, a.visible_time_domain), (a.follower_name, a.lwir_time_domain)):
                p = self.pub(f'{self.ns}/{cam}/time_domain', String, latch=True)
                p.publish(String(dom))

        # visible master: exposure start at t0 + k*period (+ jitter)
        if a.visible_rate > 0:
            period = 1e9 / a.visible_rate
            k = 0
            while True:
                es = int(t0 + k * period + self.rng.uniform(-a.visible_jitter_ms, a.visible_jitter_ms) * 1e6)
                if es > end:
                    break
                exp = int(self.rng.uniform(a.visible_exposure_ms_min, a.visible_exposure_ms_max) * 1e6)
                self.schedule(es + int(a.visible_latency_ms * 1e6), self.do_visible, k, es, exp)
                k += 1

        # LWIR 30 Hz
        if a.lwir_rate > 0:
            period = 1e9 / a.lwir_rate
            k = 0
            while True:
                cap = int(t0 - 1e9 + k * period)
                if cap > end + 1e9:
                    break
                self.schedule(cap + int((a.lwir_latency_ms + self.rng.uniform(0, 3)) * 1e6), self.do_lwir, k, cap)
                k += 1

        # Ouster: scans start at t0 - 1 s + phase + j*period
        if a.ouster_rate > 0:
            period = int(1e9 / a.ouster_rate)
            self.cloud_fields, self.cloud_data, self.cloud_t = ouster_cloud_template(
                a.ouster_height, a.ouster_width, period, a.ouster_t_layout)
            j = 0
            phase = int(a.ouster_phase_ms * 1e6)
            while True:
                s = t0 - int(1e9) + phase + j * period
                if s > end + 1e9:
                    break
                if j not in a.ouster_drop_scans:
                    lat = int((a.ouster_latency_ms + self.rng.uniform(0, 5)) * 1e6)
                    if j in a.ouster_late_scans:
                        lat += int(a.ouster_late_ms * 1e6)
                    self.schedule(s + lat, self.do_ouster, j, s)
                j += 1
            # Ouster IMU 100 Hz
            k = 0
            while True:
                cap = int(t0 - 1e9 + k * 1e7)
                if cap > end + 1e9:
                    break
                self.schedule(cap + int(2e6), self.do_ouster_imu, k, cap)
                k += 1

        # host-stamped sensors
        def periodic(rate, fn, jitter_ms=2.0, offset_ms=0.0):
            period = 1e9 / rate
            k = 0
            while True:
                w = int(t0 - 1e9 + offset_ms * 1e6 + k * period + self.rng.uniform(0, jitter_ms) * 1e6)
                if w > end + 2e9:
                    break
                self.schedule(w, fn, k)
                k += 1
        if a.gnss_rate > 0:
            periodic(a.gnss_rate, self.do_gnss, offset_ms=a.slow_offset_ms)
        if a.time_reference_rate > 0:
            # the time reference of an epoch arrives just after its fix
            periodic(a.time_reference_rate, self.do_time_reference, offset_ms=a.slow_offset_ms + 40)
        if a.nmea_rate > 0:
            periodic(a.nmea_rate, self.do_nmea, offset_ms=a.slow_offset_ms + 20)
        if a.dht_rate > 0:
            periodic(a.dht_rate, self.do_dht, offset_ms=a.slow_offset_ms + 137)
        if a.odom_rate > 0:
            periodic(a.odom_rate, self.do_odom)
        if a.um7_rate > 0:
            periodic(a.um7_rate, self.do_um7)
        return end

    # -------------------------------------------------------------- publishers
    def do_visible(self, k, es, exp):
        m, stamp = self.visible(k, es, exp)
        self.pub(f'{self.ns}/{self.a.master_name}/image_with_metadata', ImageWithMetadata).publish(m)
        self.record(kind='visible', k=k, img_name=m.metadata.img_name, stamp=stamp, exposure=exp,
                    wall_capture=es, pub=rospy.Time.now().to_nsec())
        if k in self.a.rec_toggle_frames:
            # Toggle the recording switch right after this master frame: every
            # handler process gets the frame and the toggle in its own order.
            if self.a.rec_toggle_delay_ms:
                time.sleep(self.a.rec_toggle_delay_ms / 1e3)
            self.rec_state = not getattr(self, 'rec_state', False)
            self.pub(f'{self.ns}/recording_enabled', Bool, latch=True).publish(Bool(self.rec_state))
            self.record(kind='rec_toggle', k=k, value=self.rec_state, pub=rospy.Time.now().to_nsec())

    def do_lwir(self, k, cap):
        if k in self.a.lwir_drop:
            return
        m, stamp = self.lwir(k, cap)
        self.pub(f'{self.ns}/{self.a.follower_name}/image_with_metadata', ImageWithMetadata).publish(m)
        self.record(kind='lwir', k=k, img_name=m.metadata.img_name, stamp=stamp, wall_capture=cap,
                    exposure=m.metadata.exposure_time, pub=rospy.Time.now().to_nsec())

    def do_ouster(self, j, s):
        stamp = self.ouster_clock.stamp(s)
        h = rospy.Header(stamp=to_stamp(stamp), frame_id='os_sensor')
        c = PointCloud2()
        c.header = h
        c.height, c.width = self.a.ouster_height, self.a.ouster_width
        c.fields = self.cloud_fields
        c.is_bigendian = False
        c.point_step = 48
        c.row_step = 48 * c.width
        c.data = self.cloud_data
        c.is_dense = True
        products = ['points', 'range_image', 'reflec_image', 'signal_image', 'nearir_image']
        if self.a.ouster_images_first:
            products = products[1:] + products[:1]
        for name in products:
            if name == 'points':
                self.pub('/ouster/points', PointCloud2).publish(c)
                continue
            if name in self.a.ouster_skip_products and j in self.a.ouster_skip_scans:
                continue
            img = Image()
            img.header = h
            img.height, img.width, img.encoding = self.a.ouster_height, self.a.ouster_width, 'mono16'
            img.step = 2 * img.width
            img.data = bytes(2 * img.width * img.height)
            self.pub(f'/ouster/{name}', Image).publish(img)
        self.record(kind='ouster', j=j, stamp=stamp, wall_capture=s, pub=rospy.Time.now().to_nsec())

    def _imu(self, stamp_ns, frame):
        m = Imu()
        m.header.stamp = to_stamp(stamp_ns)
        m.header.frame_id = frame
        m.orientation.w = 1.0
        m.orientation_covariance = [0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.01]
        m.angular_velocity.z = 0.1
        m.angular_velocity_covariance = [0.02, 0, 0, 0, 0.02, 0, 0, 0, 0.02]
        m.linear_acceleration.z = 9.81
        m.linear_acceleration_covariance = [0.03, 0, 0, 0, 0.03, 0, 0, 0, 0.03]
        return m

    def do_ouster_imu(self, k, cap):
        stamp = self.ouster_clock.stamp(cap)
        self.pub('/ouster/imu', Imu).publish(self._imu(stamp, 'os_imu'))
        self.record(kind='ouster_imu', k=k, stamp=stamp, pub=rospy.Time.now().to_nsec())

    def do_um7(self, k):
        now = rospy.Time.now().to_nsec()
        self.pub('/imu/data', Imu).publish(self._imu(now, 'imu_link'))
        self.record(kind='um7', k=k, stamp=now, pub=now)

    def do_gnss(self, k):
        now = rospy.Time.now().to_nsec()
        m = NavSatFix()
        m.header.stamp = to_stamp(now)
        m.header.frame_id = 'gps_link'
        fix = (now - self.t0) < self.a.gnss_fix_until * 1e9
        m.status.service = NavSatStatus.SERVICE_GPS
        if fix:
            m.status.status = NavSatStatus.STATUS_FIX
            m.latitude, m.longitude, m.altitude = 38.27 + k * 1e-6, -0.69, 90.0
            m.position_covariance = [4.0, 0, 0, 0, 4.0, 0, 0, 0, 16.0]
            m.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        else:
            m.status.status = NavSatStatus.STATUS_NO_FIX
            m.latitude = m.longitude = m.altitude = float('nan')
            m.position_covariance = [float('nan')] * 9
            m.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        self.pub('/gnss/fix', NavSatFix).publish(m)
        self.record(kind='gnss', k=k, stamp=now, pub=now, fix=fix)

    def do_time_reference(self, k):
        now = rospy.Time.now().to_nsec()
        m = TimeReference()
        m.header.stamp = to_stamp(now)
        m.header.frame_id = 'gps_link'
        utc = now - int(self.a.gnss_time_lag_ms * 1e6)     # GNSS UTC of the epoch, received later
        m.time_ref = to_stamp(utc)
        m.source = 'ZDA'
        self.pub('/time_reference', TimeReference).publish(m)
        self.record(kind='time_reference', k=k, stamp=now, utc=utc, pub=now)
        if self.a.fix_quality_topic:
            self.pub(self.a.fix_quality_topic, UInt8).publish(UInt8(4 if k % 2 else 1))
            self.record(kind='fix_quality', k=k, value=4 if k % 2 else 1, pub=now)

    def do_nmea(self, k):
        from nmea_msgs.msg import Sentence
        now = rospy.Time.now().to_nsec()
        t = time.strftime('%H%M%S', time.gmtime(now / 1e9))
        for body in ('GPGGA,%s.00,3816.2000,N,00041.4000,W,4,12,0.8,90.0,M,50.0,M,1.0,0000' % t,
                     'GPRMC,%s.00,A,3816.2000,N,00041.4000,W,0.0,0.0,271126,,,A' % t,
                     'GPZDA,%s.00,27,11,2026,00,00' % t):
            m = Sentence()
            m.header.stamp = to_stamp(rospy.Time.now().to_nsec())
            m.header.frame_id = 'gps_link'
            m.sentence = '$%s*00' % body
            self.pub(self.a.nmea_topic, Sentence).publish(m)
            self.record(kind='nmea', k=k, sentence=m.sentence, pub=rospy.Time.now().to_nsec())

    def do_dht(self, k):
        now = rospy.Time.now().to_nsec()
        m = TemperatureHumidity()
        m.header.stamp = to_stamp(now)
        m.header.frame_id = 'dht22'
        m.temperature, m.humidity = 21.5, 40.0
        self.pub('/dht22/data', TemperatureHumidity).publish(m)
        self.record(kind='dht22', k=k, stamp=now, pub=now)

    def do_odom(self, k):
        now = rospy.Time.now().to_nsec()
        m = Odometry()
        m.header.stamp = to_stamp(now)
        m.header.frame_id = 'odom'
        m.child_frame_id = 'base_link'
        m.pose.pose.position.x = k * 0.05
        m.pose.pose.orientation.w = 1.0
        self.pub('/odometry/combined', Odometry).publish(m)
        self.record(kind='odom', k=k, stamp=now, pub=now)

    # -------------------------------------------------------------------- run
    def advertise_all(self):
        """Advertise every topic before the first message: the first message of a
        publisher that subscribers have not connected to yet is lost."""
        a = self.a
        self.pub(f'{self.ns}/{a.master_name}/image_with_metadata', ImageWithMetadata)
        self.pub(f'{self.ns}/{a.follower_name}/image_with_metadata', ImageWithMetadata)
        self.pub('/ouster/points', PointCloud2)
        for name in ('range_image', 'reflec_image', 'signal_image', 'nearir_image'):
            self.pub(f'/ouster/{name}', Image)
        self.pub('/ouster/imu', Imu)
        self.pub('/imu/data', Imu)
        self.pub('/gnss/fix', NavSatFix)
        self.pub('/dht22/data', TemperatureHumidity)
        self.pub('/odometry/combined', Odometry)
        if a.rec_toggle_frames:
            self.pub(f'{self.ns}/recording_enabled', Bool, latch=True)
        if a.time_reference_rate > 0:
            self.pub('/time_reference', TimeReference)
            if a.fix_quality_topic:
                self.pub(a.fix_quality_topic, UInt8)
        if a.nmea_rate > 0:
            from nmea_msgs.msg import Sentence
            self.pub(a.nmea_topic, Sentence)

    def run(self):
        self.advertise_all()
        rospy.sleep(max(0.0, self.a.connect_wait))   # let subscribers connect
        end = self.build()
        while self.queue and not rospy.is_shutdown():
            wall_ns, _, fn, args = heapq.heappop(self.queue)
            now = rospy.Time.now().to_nsec()
            if wall_ns > now:
                time.sleep((wall_ns - now) / 1e9)
            fn(*args)
        rospy.sleep(1.0)
        if self.a.truth:
            meta = {'t0': self.t0, 'args': vars(self.a)}
            if self.a.ouster_rate > 0:
                meta['ouster_period_ns'] = int(1e9 / self.a.ouster_rate)
            with open(self.a.truth, 'w') as f:
                json.dump({'meta': meta, 'events': self.truth}, f)


def int_list(s):
    return [int(x) for x in s.split(',') if x.strip() != ''] if s else []


def str_list(s):
    return [x for x in s.split(',') if x] if s else []


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--ns', default='Multiespectral')
    p.add_argument('--duration', type=float, default=20.0)
    p.add_argument('--start-delay', type=float, default=0.5)
    p.add_argument('--connect-wait', type=float, default=2.0)
    p.add_argument('--seed', type=int, default=1)
    p.add_argument('--truth', default='')
    p.add_argument('--time-domains', type=int, default=1)
    p.add_argument('--master-name', default='visible_camera')
    p.add_argument('--follower-name', default='lwir_camera')
    p.add_argument('--visible-time-domain', default='sw_calibrated')
    p.add_argument('--lwir-time-domain', default='ptp_utc')
    # master
    p.add_argument('--visible-rate', type=float, default=1.0137)
    p.add_argument('--visible-jitter-ms', type=float, default=3.0)
    p.add_argument('--visible-exposure-ms-min', type=float, default=10.0)
    p.add_argument('--visible-exposure-ms-max', type=float, default=120.0)
    p.add_argument('--visible-latency-ms', type=float, default=130.0)
    p.add_argument('--visible-clock', default='utc')
    p.add_argument('--rec-toggle-frames', type=int_list, default=[],
                   help='toggle <ns>/recording_enabled (first: on) right after these master frames')
    p.add_argument('--rec-toggle-delay-ms', type=float, default=0.0)
    # lwir
    p.add_argument('--lwir-rate', type=float, default=30.0)
    p.add_argument('--lwir-latency-ms', type=float, default=8.0)
    p.add_argument('--lwir-clock', default='utc')
    p.add_argument('--lwir-drop', type=int_list, default=[])
    p.add_argument('--follower-exposure-ms-min', type=float, default=33.333333)
    p.add_argument('--follower-exposure-ms-max', type=float, default=33.333333)
    # ouster
    p.add_argument('--ouster-rate', type=float, default=10.0)
    p.add_argument('--ouster-latency-ms', type=float, default=129.0)
    p.add_argument('--ouster-phase-ms', type=float, default=37.0)
    p.add_argument('--ouster-clock', default='utc')
    p.add_argument('--ouster-width', type=int, default=1024)
    p.add_argument('--ouster-height', type=int, default=32)
    p.add_argument('--ouster-t-layout', default='plain', choices=['plain', 'shifted'])
    p.add_argument('--ouster-drop-scans', type=int_list, default=[])
    p.add_argument('--ouster-skip-products', type=str_list, default=[])
    p.add_argument('--ouster-skip-scans', type=int_list, default=[])
    p.add_argument('--ouster-images-first', type=int, default=0)
    p.add_argument('--ouster-late-scans', type=int_list, default=[], help='scans delivered --ouster-late-ms later')
    p.add_argument('--ouster-late-ms', type=float, default=1250.0)   # not a multiple of the period
    # host-stamped
    p.add_argument('--gnss-rate', type=float, default=1.0)
    p.add_argument('--gnss-fix-until', type=float, default=1e9, help='s after start; no fix afterwards')
    p.add_argument('--dht-rate', type=float, default=1.0)
    p.add_argument('--time-reference-rate', type=float, default=0.0)
    p.add_argument('--gnss-time-lag-ms', type=float, default=80.0, help='host reception - GNSS UTC')
    p.add_argument('--fix-quality-topic', default='')
    p.add_argument('--nmea-rate', type=float, default=0.0, help='epochs/s, 3 sentences each (needs nmea_msgs)')
    p.add_argument('--nmea-topic', default='/gnss/nmea_sentence')
    p.add_argument('--slow-offset-ms', type=float, default=0.0)
    p.add_argument('--odom-rate', type=float, default=20.0)
    p.add_argument('--um7-rate', type=float, default=20.0)
    a = p.parse_args(rospy.myargv()[1:])
    uri = os.environ.get('ROS_MASTER_URI', '')
    if ':11311' in uri:
        sys.exit('refusing to run against the main master (%s); use a private master' % uri)
    rospy.init_node('sim_sensors', anonymous=True, disable_signals=True)
    Sim(a).run()


if __name__ == '__main__':
    main()
