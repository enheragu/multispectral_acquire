#!/usr/bin/env python3
# encoding: utf-8
"""ROS back end of the camera GUI (both rigs, configured by ROS parameters).

Subscribes to the rig's synchronised camera topics and one LiDAR image topic
for the live preview (MJPEG, see preview.FrameStore and the /stream/<name>
route), changes the rig's recording switch on user action only (through the
recording owner's service), and pushes a stats message over Socket.IO once
per second. It only consumes topics: it never reaches into the capture nodes.
"""

import json
import threading
import time
from collections import OrderedDict

import cv2
import numpy as np

import rospy
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from cv_bridge import CvBridge, CvBridgeError

from multiespectral_acquire_gui.FreqCounter import FreqCounter
from multiespectral_acquire_gui.health import (FrameLossCounter, SessionCounter, acquisition_status,
                                               expected_time_domains, ptp_guard_badge, storage_summary,
                                               sync_summary, time_domain_badge, time_source_badge)
from multiespectral_acquire_gui.preview import FrameStore

try:
    from multiespectral_acquire.msg import ImageWithMetadata
except ImportError:
    ImageWithMetadata = None

# Recording switch of the rig this GUI controls. The latched topic
# (~recording_control_topic, /<rig>/recording_enabled) has ONE owner per rig,
# the recording_control node, which is also the only way to change it
# (~recording_service, std_srvs/SetBool). The GUI shows the topic and calls the
# service; it never publishes the topic (two latched publishers made late
# subscribers see whichever value connected last).
DEFAULT_RECORDING_CONTROL_TOPIC = "/Multiespectral/recording_enabled"
DEFAULT_RECORDING_SERVICE = "recording_control/set_recording"

# A stream counts as "flowing" if it delivered an image within this many seconds.
# (Comparing counters between two 1 s loop iterations flickers for 1 Hz streams
# whenever a frame lands just after the poll.)
FLOW_TIMEOUT_S = 2.5

_IMAGE_TYPES = {
    'multiespectral_acquire/ImageWithMetadata': 'with_metadata',
    'sensor_msgs/Image': 'image',
    'sensor_msgs/CompressedImage': 'compressed',
}


class PreviewStream:
    """One previewed topic: subscription, message rate and latest frame.

    Subscribes with rospy.AnyMsg: the callback only counts the message and
    keeps it; it is deserialised and converted only when a viewer asks for
    the frame. The topic may be of any of the _IMAGE_TYPES and may not exist
    yet (rospy connects when a publisher appears)."""

    def __init__(self, key, name, topic, convert, max_width, max_height, quality):
        self.key = key
        self.name = name
        self.topic = ''
        self.rate = FreqCounter()
        self.frames = FrameStore(convert, max_width, max_height, quality)
        self._sub = None
        self._lock = threading.Lock()
        self.subscribe(topic)

    def subscribe(self, topic):
        with self._lock:
            if self._sub is not None:
                self._sub.unregister()
                self._sub = None
            self.topic = rospy.resolve_name(topic) if topic else ''
            self.frames.clear()
            self.rate.start()
            if self.topic:
                # buff_size: rospy reads big messages (5.8 MB visible frames) with a
                # lag that grows unless the socket buffer holds a whole message.
                self._sub = rospy.Subscriber(self.topic, rospy.AnyMsg, self._callback, queue_size=1,
                                             buff_size=2 ** 24)

    def unregister(self):
        with self._lock:
            if self._sub is not None:
                self._sub.unregister()
                self._sub = None

    def _callback(self, raw):
        # A message of the previous topic may still be in flight after a switch.
        if raw._connection_header.get('topic', self.topic) != self.topic:
            return
        self.rate.tick()
        self.frames.put(raw)

    def flowing(self):
        age = self.rate.secondsSinceLastTick()
        return age is not None and age < FLOW_TIMEOUT_S


def call_set_bool(service, value, wait_s=1.0, timeout_s=5.0):
    """Call a std_srvs/SetBool service with bounded waits: {'success', 'message'}.
    Never falls back to anything else when the service is not there."""
    try:
        rospy.wait_for_service(service, timeout=wait_s)
    except rospy.ROSException:
        return {'success': False,
                'message': f'Service {service} not available (is the capture running?). Nothing was changed.'}
    out = {'success': False, 'message': f'No answer from {service} within {timeout_s:.0f} s'}

    def call():
        try:
            resp = rospy.ServiceProxy(service, SetBool)(bool(value))
            out.update(success=bool(resp.success), message=resp.message or ('OK' if resp.success else 'refused'))
        except (rospy.ServiceException, rospy.ROSException) as e:
            out.update(success=False, message=f'{service} failed: {e}')
    worker = threading.Thread(target=call, daemon=True)
    worker.start()
    worker.join(timeout_s)
    return dict(out)


class StreamHealth:
    """Sync health of one stream (one indicator on its card, see
    health.sync_summary), from the latched status topics of the nodes that
    produce and pair it (each one optional, '' = not used):
      time_domain_topic   camera node ~time_domain (std_msgs/String), judged
                          against expected_time_domain (tuple, default PTP)
      time_source_topic   buffer handler ~time_source (std_msgs/String)
      frame_counter_topic full-rate ImageWithMetadata of the camera: frame loss
                          from gaps in metadata.frame_counter
      ptp_status_topic    JSON ~status of the Ouster PTP guard
    """

    PTP_STALE_S = 35.0     # the guard publishes every 10 s

    def __init__(self, time_domain_topic='', time_source_topic='', frame_counter_topic='', ptp_status_topic='',
                 loss_window_s=60.0, loss_warn_pct=0.5, expected_time_domain=None):
        self.time_domain = None
        self.expected_time_domain = expected_time_domains(expected_time_domain)
        self.time_source = None
        self.ptp = None
        self._ptp_mono = None
        self.loss = None
        self.raw_rate = None
        self._lock = threading.Lock()
        self._subs = []
        self.topics = {k: rospy.resolve_name(t) if t else '' for k, t in (
            ('time_domain', time_domain_topic), ('time_source', time_source_topic),
            ('frame_counter', frame_counter_topic), ('ptp_status', ptp_status_topic))}
        if time_domain_topic:
            self._subs.append(rospy.Subscriber(time_domain_topic, String, self._string_cb, callback_args='time_domain'))
        if time_source_topic:
            self._subs.append(rospy.Subscriber(time_source_topic, String, self._string_cb, callback_args='time_source'))
        if ptp_status_topic:
            self._subs.append(rospy.Subscriber(ptp_status_topic, String, self._ptp_cb))
        if frame_counter_topic:
            if ImageWithMetadata is None:
                rospy.logwarn('[MultiespectralAcquireGui] multiespectral_acquire messages not available: '
                              'no frame loss for %s' % frame_counter_topic)
            else:
                self.loss = FrameLossCounter(loss_window_s, warn_pct=loss_warn_pct)
                self.raw_rate = FreqCounter()
                self.raw_rate.start()
                # Full rate (LWIR 30 Hz): a queue long enough that a slow moment
                # in this process does not drop messages and show up as loss.
                self._subs.append(rospy.Subscriber(frame_counter_topic, ImageWithMetadata, self._counter_cb,
                                                   queue_size=60, buff_size=2 ** 24))

    def _string_cb(self, msg, key):
        setattr(self, key, msg.data)

    def _ptp_cb(self, msg):
        try:
            self.ptp = json.loads(msg.data)
        except ValueError:
            self.ptp = {'error': 'status is not JSON'}
        self._ptp_mono = time.monotonic()

    def _counter_cb(self, msg):
        self.raw_rate.tick()
        with self._lock:
            self.loss.add(msg.metadata.frame_counter, time.monotonic())

    def badges(self):
        out = []
        if self.topics['time_domain']:
            out.append(time_domain_badge(self.time_domain, self.expected_time_domain))
        if self.topics['time_source']:
            out.append(time_source_badge(self.time_source))
        if self.loss is not None:
            with self._lock:
                out.append(self.loss.badge(time.monotonic(), self.raw_rate.getFreq()))
        if self.topics['ptp_status']:
            age = None if self._ptp_mono is None else time.monotonic() - self._ptp_mono
            out.append(ptp_guard_badge(self.ptp, age, self.PTP_STALE_S))
        return out


def short_name(name):
    """Stream name for the stats labels: 'LWIR Camera' -> 'LWIR', 'LIDAR Image' -> 'LIDAR'."""
    for suffix in (' Camera', ' Image'):
        if name.endswith(suffix) and len(name) > len(suffix):
            return name[:-len(suffix)]
    return name


def sibling_topic(topic, name):
    """'/ns/camera/image_with_metadata_sync' -> '/ns/camera/<name>'"""
    return topic.rsplit('/', 1)[0] + '/' + name if topic and '/' in topic.strip('/') else ''


class RosMultiespectralAcquire(object):
    def __init__(self, socketio):
        self.socketio = socketio
        self._bridge = CvBridge()
        self._throttle_last = {}

        self.gui_title = rospy.get_param('~gui_title', 'Husky Acquisition GUI')
        self.gui_subtitle = rospy.get_param('~gui_subtitle', '')
        # LiDAR image topics offered in the selector: [{topic, label}, ...]. A rig
        # without LiDAR preview sets ~lidar_topic '' and ~lidar_topic_options [].
        self.lidar_topic_options = rospy.get_param('~lidar_topic_options', [
            {'topic': '/Multiespectral/ouster/range_image_sync_cropped_sync', 'label': 'Range Image'},
            {'topic': '/Multiespectral/ouster/reflec_image_sync_cropped_sync', 'label': 'Reflectivity Image'},
            {'topic': '/Multiespectral/ouster/signal_image_sync_cropped_sync', 'label': 'Signal Image'},
            {'topic': '/Multiespectral/ouster/nearir_image_sync_cropped_sync', 'label': 'Near-IR Image'}])
        max_w = int(rospy.get_param('~preview_max_width', 800))
        max_h = int(rospy.get_param('~preview_max_height', 600))
        quality = int(rospy.get_param('~preview_jpeg_quality', 80))

        self.streams = OrderedDict()
        self.health = {}
        loss_window_s = float(rospy.get_param('~frame_loss_window_sec', 60.0))
        loss_warn_pct = float(rospy.get_param('~frame_loss_warn_pct', 0.5))
        for key, topic_default, name_default in (
                ('camera1', '/Multiespectral/lwir_camera/image_with_metadata_sync', 'Camera 1'),
                ('camera2', '/Multiespectral/visible_camera/image_with_metadata_sync', 'Camera 2'),
                ('lidar', '/Multiespectral/ouster/reflec_image_sync_cropped_sync', 'LIDAR Image')):
            topic = rospy.get_param('~%s_topic' % key, topic_default)
            name = rospy.get_param('~%s_name' % key, name_default)
            if key == 'lidar' and not topic and not self.lidar_topic_options:
                continue    # this rig has no LiDAR preview
            self.streams[key] = PreviewStream(key, name, topic, self._to_display, max_w, max_h, quality)
            # Sync indicator; a camera's time domain is next to its topic by default
            self.health[key] = StreamHealth(
                rospy.get_param('~%s_time_domain_topic' % key,
                                sibling_topic(topic, 'time_domain') if key != 'lidar' else ''),
                rospy.get_param('~%s_time_source_topic' % key, ''),
                rospy.get_param('~%s_frame_counter_topic' % key, ''),
                rospy.get_param('~%s_ptp_status_topic' % key, ''),
                loss_window_s, loss_warn_pct,
                rospy.get_param('~%s_expected_time_domain' % key, 'ptp_utc,ptp_tai_corrected'))
            rospy.loginfo(f'[MultiespectralAcquireGui] {key}: "{name}" -> {self.streams[key].topic or "(none)"}, '
                          f'health from {self.health[key].topics}, expected time base '
                          f'{"/".join(self.health[key].expected_time_domain)}')
        rospy.loginfo(f'[MultiespectralAcquireGui] GUI Title: "{self.gui_title}" ({self.gui_subtitle})')

        # Recording control of this rig only (the Multiespectral and Fisheye GUIs
        # never start/stop each other's capture): state from the owner's latched
        # topic (None = unknown until a value is seen), changes through its service.
        self._recording_enabled = None
        recording_control_topic = rospy.get_param('~recording_control_topic', DEFAULT_RECORDING_CONTROL_TOPIC)
        self.recording_service = rospy.resolve_name(rospy.get_param('~recording_service', DEFAULT_RECORDING_SERVICE))
        self.recording_sub = rospy.Subscriber(recording_control_topic, Bool, self._recording_status_cb, queue_size=1)
        rospy.loginfo(f'[MultiespectralAcquireGui] Recording state from {rospy.resolve_name(recording_control_topic)}, '
                      f'set through {self.recording_service}')

        # Dataset disk of this rig: latched topics of its storage monitor
        # (relative name = the monitor in the GUI's rig namespace). storage_info
        # is republished after every probe (5 s); silence longer than
        # ~storage_stale_sec means the monitor is not running.
        storage_ns = rospy.get_param('~storage_monitor_ns', 'storage_monitor').rstrip('/')
        self.storage_stale_sec = float(rospy.get_param('~storage_stale_sec', 15.0))
        self._storage = {'status': None, 'writable': None, 'info': None, 'info_mono': None}
        self._storage_subs = [
            rospy.Subscriber(storage_ns + '/storage_status', String, self._storage_cb, callback_args='status'),
            rospy.Subscriber(storage_ns + '/disk_writable', Bool, self._storage_cb, callback_args='writable'),
            rospy.Subscriber(storage_ns + '/storage_info', String, self._storage_cb, callback_args='info')]
        rospy.loginfo(f'[MultiespectralAcquireGui] Storage monitor: {rospy.resolve_name(storage_ns)}')

        # Session: folder = ~output_path parameter of the rig's session metadata
        # node (re-read every ~session_poll_sec, it changes when the capture is
        # relaunched); frames recorded = ~frame_record of the master buffer handler.
        # (Software versions are in the session yaml and the web manager.)
        self.session = SessionCounter()
        self._session_lock = threading.Lock()
        session_node = rospy.get_param('~session_metadata_node', 'session_metadata').rstrip('/')
        self.session_param = rospy.resolve_name(session_node + '/output_path')
        self.session_poll_sec = float(rospy.get_param('~session_poll_sec', 2.0))
        self._session_polled = 0.0
        frame_record_topic = rospy.get_param('~frame_record_topic', '')
        self._frame_record_sub = None
        if frame_record_topic:
            self._frame_record_sub = rospy.Subscriber(frame_record_topic, String, self._frame_record_cb,
                                                      queue_size=100)
        rospy.loginfo(f'[MultiespectralAcquireGui] Session folder from {self.session_param}, frames from '
                      f'{rospy.resolve_name(frame_record_topic) if frame_record_topic else "(none)"}')

        self._running = True
        self.update_socketio_thread = threading.Thread(target=self.updateSocketio, daemon=True)
        self.update_socketio_thread.start()
        rospy.loginfo("[MultiespectralAcquireGui] Node initialized.")

    # ------------------------------------------------------------------
    # Recording control
    # ------------------------------------------------------------------

    def set_recording(self, enabled: bool):
        """Ask the rig's recording owner to enable/disable recording.
        Returns {'success', 'message'}; the displayed state follows the topic."""
        result = call_set_bool(self.recording_service, bool(enabled))
        log = rospy.loginfo if result['success'] else rospy.logwarn
        log(f'[set_recording] {"ENABLE" if enabled else "DISABLE"} -> {result["message"]}')
        return result

    def _recording_status_cb(self, msg):
        if msg.data != self._recording_enabled:
            self._recording_enabled = msg.data
            rospy.loginfo(f'[_recording_status_cb] Recording {"ENABLED" if msg.data else "DISABLED"}')

    def _storage_cb(self, msg, key):
        if key == 'info':
            try:
                self._storage['info'] = json.loads(msg.data)
            except ValueError:
                self._throttled_warn('storage_info', 60.0, '[MultiespectralAcquireGui] storage_info is not JSON')
                self._storage['info'] = None
            self._storage['info_mono'] = time.monotonic()
        else:
            self._storage[key] = msg.data

    def _frame_record_cb(self, msg):
        try:
            record = json.loads(msg.data)
        except ValueError:
            self._throttled_warn('frame_record', 60.0, '[MultiespectralAcquireGui] frame_record is not JSON')
            return
        with self._session_lock:
            self.session.on_record(record, time.time())

    def _poll_session_folder(self):
        now = time.monotonic()
        if now - self._session_polled < self.session_poll_sec:
            return
        self._session_polled = now
        try:
            folder = rospy.get_param(self.session_param, None)
        except Exception:      # master unreachable: keep what we have
            return
        with self._session_lock:
            self.session.set_folder(folder, time.time())

    def toggle_recording(self):
        return self.set_recording(not self._recording_enabled)    # unknown -> enable

    def enable_recording(self):
        return self.set_recording(True)

    def disable_recording(self):
        return self.set_recording(False)

    # ------------------------------------------------------------------
    # Preview streams
    # ------------------------------------------------------------------

    @property
    def current_lidar_topic(self):
        lidar = self.streams.get('lidar')
        return lidar.topic if lidar else ''

    def stream_names(self):
        return list(self.streams)

    def get_frame(self, key):
        """(latest JPEG bytes or None, seq) of preview stream `key`."""
        return self.streams[key].frames.jpeg()

    def change_lidar_topic(self, data):
        """Preview another LiDAR image topic (one of ~lidar_topic_options)."""
        lidar = self.streams.get('lidar')
        new_topic = (data or {}).get('topic', '')
        allowed = {o.get('topic') for o in self.lidar_topic_options}
        if lidar is None or not new_topic:
            return False
        if allowed and new_topic not in allowed:
            rospy.logwarn(f"[change_lidar_topic] '{new_topic}' is not one of ~lidar_topic_options, ignored")
            return False
        if rospy.resolve_name(new_topic) != lidar.topic:
            rospy.loginfo(f"[change_lidar_topic] '{lidar.topic}' -> '{new_topic}'")
            lidar.subscribe(new_topic)
        return True

    def _throttled_warn(self, key, period, text):
        now = time.monotonic()
        if now - self._throttle_last.get(key, -1e9) >= period:
            self._throttle_last[key] = now
            rospy.logwarn(text)

    def _to_display(self, raw):
        """AnyMsg of one of _IMAGE_TYPES -> BGR/grayscale uint8 image (or None)."""
        msg_type = raw._connection_header.get('type', '')
        kind = _IMAGE_TYPES.get(msg_type)
        try:
            if kind == 'with_metadata' and ImageWithMetadata is not None:
                return self._convert_image(ImageWithMetadata().deserialize(raw._buff).image)
            if kind == 'image':
                return self._convert_image(Image().deserialize(raw._buff))
            if kind == 'compressed':
                msg = CompressedImage().deserialize(raw._buff)
                flag = cv2.IMREAD_GRAYSCALE if 'mono8' in msg.format else cv2.IMREAD_COLOR
                return cv2.imdecode(np.frombuffer(msg.data, np.uint8), flag)
        except Exception as e:
            self._throttled_warn(msg_type, 10.0, f"[MultiespectralAcquireGui] Cannot convert {msg_type} "
                                                 f"from {raw._connection_header.get('topic')}: {e}")
            return None
        self._throttled_warn(msg_type, 60.0, f"[MultiespectralAcquireGui] No preview for message type "
                                             f"'{msg_type}' ({raw._connection_header.get('topic')})")
        return None

    def _convert_image(self, ros_image):
        """sensor_msgs/Image -> 8-bit BGR/grayscale image for display."""
        enc = ros_image.encoding
        try:
            if enc in ('mono8', 'bgr8'):
                return self._bridge.imgmsg_to_cv2(ros_image, enc)
            if enc == 'rgb8':
                return cv2.cvtColor(self._bridge.imgmsg_to_cv2(ros_image, 'rgb8'), cv2.COLOR_RGB2BGR)
            img = self._bridge.imgmsg_to_cv2(ros_image, desired_encoding='passthrough')
        except CvBridgeError as e:
            self._throttled_warn('cvbridge', 10.0, f'[MultiespectralAcquireGui] CvBridge error ({enc}): {e}')
            return None
        # mono16, 32FC*, Bayer, ...: first channel, stretched to 0-255
        if img.ndim == 3:
            img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.shape[2] == 3 else img[:, :, 0]
        if img.dtype != np.uint8:
            img = cv2.normalize(img, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
        return img

    # ------------------------------------------------------------------
    # Stats over Socket.IO (images go over /stream/<name>)
    # ------------------------------------------------------------------

    def storage_status(self):
        st = self._storage
        age = None if st['info_mono'] is None else time.monotonic() - st['info_mono']
        return storage_summary(st['status'], st['writable'], st['info'], age, self.storage_stale_sec)

    def recording_status(self, storage=None):
        """(label, detail): IDLE / READY / RECORDING / RECORDING REQUESTED / NOT RECORDING."""
        flowing = any(s.flowing() for s in self.streams.values())
        return acquisition_status(self._recording_enabled, flowing, storage or self.storage_status())

    def session_status(self):
        self._poll_session_folder()
        with self._session_lock:
            out = self.session.summary()
        out['counting'] = self._frame_record_sub is not None
        return out

    def stream_info(self):
        """Static description of the preview streams, for the page template."""
        return [{'key': s.key, 'name': s.name, 'short': short_name(s.name), 'topic': s.topic}
                for s in self.streams.values()]

    def status(self):
        """Stats message emitted as 'update_data' (see static/js/gui.js)."""
        lidar = self.streams.get('lidar')
        storage = self.storage_status()
        label, detail = self.recording_status(storage)
        return {
            'gui_title': self.gui_title,
            'recording': {'enabled': self._recording_enabled, 'status': label, 'detail': detail},
            'storage': storage,
            'session': self.session_status(),
            'streams': [self._stream_status(s) for s in self.streams.values()],
            'lidar': {'topic': lidar.topic, 'options': self.lidar_topic_options} if lidar else None,
        }

    def _stream_status(self, s):
        flowing = s.flowing()
        badges = self.health[s.key].badges()
        return {'key': s.key, 'name': s.name, 'topic': s.topic, 'hz': round(s.rate.getFreq(), 2),
                'frames': s.rate.countItems(), 'flowing': flowing, 'health': badges,
                'sync': sync_summary(badges, flowing)}

    def updateSocketio(self):
        while self._running and not rospy.is_shutdown():
            self.socketio.emit('update_data', self.status())
            time.sleep(1)

    def stop(self):
        rospy.loginfo("[stop] Destructor.")
        self._running = False
        # Do NOT publish recording_enabled=False here: restarting a GUI must not
        # stop a capture in progress. Recording only changes on explicit user action.
        if self.update_socketio_thread:
            self.update_socketio_thread.join(timeout=2.0)
