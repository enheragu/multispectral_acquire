#!/usr/bin/env python3
"""Synthetic status of both capture rigs for the camera GUIs (private master only).

    ROS_MASTER_URI=http://127.0.0.1:11420 python3 synthetic_rig.py

Publishes, with the real message types and names, everything the GUIs
consume, in a fixed and known state (checked by smoke_test_gui.py):

Multiespectral: synced LWIR (mono16) / visible (bgr8) / LiDAR reflectivity
  (mono8) images at 1 Hz; raw LWIR at 30 Hz whose frame_counter skips one
  frame every 150; time domains ptp_utc / sw_calibrated; time sources header
  (LWIR, visible) and arrival (LiDAR); storage monitor OK with 812.4 GB
  free; frame_record of buffer_visible at 1 Hz, every 5th frame
  disk_not_writable; session folder parameter; Ouster PTP guard SLAVE/ok.
Fisheye: synced frontal/rear images at 1 Hz and the 3D projection image;
  storage monitor NO_DISK (disk_writable false); no session parameter: the
  GUI must show unknown.

Recording owner (stand-in for multiespectral_acquire's recording_control
node) only for the rigs given with --owners (default both): latched
/<rig>/recording_enabled and std_srvs/SetBool <rig>/recording_control/
set_recording, the only way the GUIs may change the state. Nothing is
published on the recording topics until the service is called.
"""
import argparse
import json
import os
import sys
import time

import numpy as np
import rospy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, SetBoolResponse

from multiespectral_acquire.msg import ImageWithMetadata

MULTI_SESSION = '/media/administrator/data/images_eeha/mult_30-11-2026_10h00m'
STORAGE_OK = {'status': 'OK', 'writable': True, 'detail': '', 'free_gb': 812.4, 'total_gb': 916.8,
              'used_pct': 11.4, 'mount': '/media/administrator/data'}
STORAGE_NO_DISK = {'status': 'NO_DISK', 'writable': False, 'detail': 'nothing mounted on /media/administrator/data',
                   'free_gb': None, 'total_gb': None, 'used_pct': None, 'mount': None}
PTP_OK = {'port_state': 'SLAVE', 'gm_present': True, 'master_offset_ns': 85, 'ok': True, 'resyncs': 0,
          'last_resync': None, 'error': None}
LOST_EVERY = 150          # raw LWIR: one missing frame_counter value every 150 frames


def image(width, height, encoding, k):
    msg = Image()
    msg.width, msg.height, msg.encoding = width, height, encoding
    channels = 3 if encoding == 'bgr8' else 1
    ramp = (np.indices((height, width)).sum(0) * 3 + k * 16)
    if encoding == 'mono16':
        data = (ramp * 64 % 65536).astype('<u2')
    else:
        data = np.repeat((ramp % 256)[:, :, None], channels, 2).astype(np.uint8)
    msg.step = width * channels * data.dtype.itemsize
    msg.data = data.tobytes()
    msg.header.stamp = rospy.Time.now()
    return msg


def with_metadata(img, counter, name):
    msg = ImageWithMetadata()
    msg.image = img
    msg.metadata.header.stamp = img.header.stamp
    msg.metadata.frame_counter = counter
    msg.metadata.img_name = name
    return msg


def recording_owner(rig):
    """Latched /<rig>/recording_enabled changed only through the SetBool service."""
    pub = rospy.Publisher('/%s/recording_enabled' % rig, Bool, queue_size=1, latch=True)

    def handle(req):
        pub.publish(Bool(req.data))
        return SetBoolResponse(True, '%s recording %s' % (rig, 'enabled' if req.data else 'disabled'))
    return pub, rospy.Service('/%s/recording_control/set_recording' % rig, SetBool, handle)


def main():
    if ':11311' in os.environ.get('ROS_MASTER_URI', ':11311'):
        sys.exit('refusing to run against the main master; set ROS_MASTER_URI to a private master')
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--owners', default='Multiespectral,Fisheye',
                        help='rigs with a recording owner (comma separated, may be empty)')
    args = parser.parse_args(rospy.myargv()[1:])
    rospy.init_node('synthetic_rig')
    latched = []
    owners = [recording_owner(rig) for rig in args.owners.split(',') if rig]

    def latch(topic, cls, value):
        pub = rospy.Publisher(topic, cls, queue_size=1, latch=True)
        pub.publish(value)
        latched.append(pub)
        return pub

    for topic, value in (('/Multiespectral/lwir_camera/time_domain', 'ptp_utc'),
                         ('/Multiespectral/visible_camera/time_domain', 'sw_calibrated'),
                         ('/Multiespectral/buffer_lwir/time_source', 'header'),
                         ('/Multiespectral/buffer_visible/time_source', 'header'),
                         ('/Multiespectral/buffer_ouster_sync/time_source', 'arrival'),
                         ('/Fisheye/frontal_camera/time_domain', 'sw_calibrated'),
                         ('/Fisheye/rear_camera/time_domain', 'sw_calibrated'),
                         ('/Fisheye/buffer_frontal/time_source', 'header'),
                         ('/Fisheye/buffer_rear/time_source', 'header'),
                         ('/Fisheye/buffer_pointcloud/time_source', 'header'),
                         ('/Multiespectral/storage_monitor/storage_status', 'OK'),
                         ('/Fisheye/storage_monitor/storage_status', 'NO_DISK')):
        latch(topic, String, value)
    latch('/Multiespectral/storage_monitor/disk_writable', Bool, True)
    latch('/Fisheye/storage_monitor/disk_writable', Bool, False)
    info = {rig: latch('/%s/storage_monitor/storage_info' % rig, String, json.dumps(st))
            for rig, st in (('Multiespectral', STORAGE_OK), ('Fisheye', STORAGE_NO_DISK))}
    ptp = latch('/ouster/ptp_guard/status', String, json.dumps(PTP_OK))
    rospy.set_param('/Multiespectral/session_metadata/output_path', MULTI_SESSION)

    def pub(topic, cls, queue=2):
        return rospy.Publisher(topic, cls, queue_size=queue)
    sync = {'lwir': pub('/Multiespectral/lwir_camera/image_with_metadata_sync', ImageWithMetadata),
            'visible': pub('/Multiespectral/visible_camera/image_with_metadata_sync', ImageWithMetadata),
            'reflec': pub('/Multiespectral/ouster/reflec_image_sync_cropped_sync', Image),
            'frontal': pub('/Fisheye/frontal_camera/image_with_metadata_sync', ImageWithMetadata),
            'rear': pub('/Fisheye/rear_camera/image_with_metadata_sync', ImageWithMetadata),
            'image3d': pub('/ouster/image3d_low_rate', Image)}
    raw_lwir = pub('/Multiespectral/lwir_camera/image_with_metadata', ImageWithMetadata, queue=30)
    record = pub('/Multiespectral/buffer_visible/frame_record', String, queue=100)

    lwir_raw_img = image(640, 512, 'mono16', 0)
    counter = 1000
    k = 0                                     # 30 Hz ticks
    t0 = time.monotonic()
    while not rospy.is_shutdown():
        counter += 2 if k % LOST_EVERY == LOST_EVERY - 1 else 1
        raw_lwir.publish(with_metadata(lwir_raw_img, counter, ''))
        if k % 30 == 0:                       # 1 Hz: synced streams, frame record, monitors
            n = k // 30
            name = '%07d' % n
            sync['lwir'].publish(with_metadata(image(640, 512, 'mono16', n), counter, name))
            sync['visible'].publish(with_metadata(image(1600, 1200, 'bgr8', n), n, name))
            sync['reflec'].publish(image(78, 32, 'mono8', n))
            sync['frontal'].publish(with_metadata(image(1024, 768, 'bgr8', n), n, name))
            sync['rear'].publish(with_metadata(image(1024, 768, 'bgr8', n), n, name))
            sync['image3d'].publish(image(512, 128, 'bgr8', n))
            reason = 'disk_not_writable' if n % 5 == 4 else 'written'
            record.publish(json.dumps({'img_name': name, 'stamp_ns': 0, 'recorded': reason == 'written',
                                       'reason': reason}))
            if n % 5 == 0:                    # storage monitors probe every 5 s, the PTP guard every 10 s
                for rig, st in (('Multiespectral', STORAGE_OK), ('Fisheye', STORAGE_NO_DISK)):
                    info[rig].publish(json.dumps(dict(st, probe_unix_time=time.time())))
            if n % 10 == 0:
                ptp.publish(json.dumps(PTP_OK))
        k += 1
        time.sleep(max(0.0, t0 + k / 30.0 - time.monotonic()))


if __name__ == '__main__':
    main()
