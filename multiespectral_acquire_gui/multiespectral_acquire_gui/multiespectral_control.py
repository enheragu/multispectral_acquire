#!/usr/bin/env python3
# encoding: utf-8

import os
import sys
import threading
import signal
import time

from flask import Flask, Response, render_template, jsonify
from flask_socketio import SocketIO

from multiespectral_acquire_gui.preview import placeholder_jpeg

try:
    import rospy
    from multiespectral_acquire_gui.multiespectral_ros_ac import RosMultiespectralAcquire as MultiespectralAcquire
    using_ros = True
    print(f"[MultiespectralAcquireGui] Using ROS Multiespectral Acquire.")
except ImportError as e:
    print(f"[MultiespectralAcquireGui] ROS loading problem: {e}")
    from multiespectral_acquire_gui.multiespectral_dummy_ac import DummyMultiespectralAcquire as MultiespectralAcquire
    using_ros = False
    print(f"[MultiespectralAcquireGui] No ROS detected. Using Dummy Multiespectral Acquire.")


BASE_DIR = os.path.dirname(os.path.abspath(__file__))
app = Flask(__name__, 
           template_folder=os.path.join(BASE_DIR, 'templates'),
           static_folder=os.path.join(BASE_DIR, 'static'))
# Let browsers cache the vendored CSS/JS for an hour. Flask's default
# (no max-age -> "Cache-Control: no-cache") makes every page load revalidate
# each asset, which is slow/flaky over a weak WiFi link.
app.config['SEND_FILE_MAX_AGE_DEFAULT'] = 3600
socketio = SocketIO(app, async_mode='threading')

camera_handler = None

@app.route('/')
def home():
    if camera_handler is None:
        return ('GUI back end not initialised yet, reload in a few seconds', 503)
    return render_template('index.html',
                           gui_title=camera_handler.gui_title,
                           gui_subtitle=camera_handler.gui_subtitle,
                           streams=camera_handler.stream_info(),
                           lidar_topic_options=camera_handler.lidar_topic_options,
                           current_lidar_topic=camera_handler.current_lidar_topic)

def _recording_request(action):
    """Ask the rig's recording owner (see RosMultiespectralAcquire.set_recording);
    JSON {success, message} for the page."""
    if camera_handler is None:
        return jsonify({"success": False, "message": "GUI back end not initialised yet"})
    return jsonify(action())


@app.route('/start', methods=['POST'])
def start_recording():
    return _recording_request(lambda: camera_handler.enable_recording())


@app.route('/stop', methods=['POST'])
def stop_recording():
    return _recording_request(lambda: camera_handler.disable_recording())


@app.route('/toggle', methods=['POST'])
def toggle_recording():
    return _recording_request(lambda: camera_handler.toggle_recording())


# MJPEG preview: one multipart/x-mixed-replace response per <img>. Only the
# newest frame is ever sent (a slow viewer skips frames, nothing queues up on
# the server); a placeholder is shown while a stream has no frame. The last
# image is re-sent every STREAM_KEEPALIVE_S so that a closed connection is
# noticed (and its thread ends) even when the topic stopped publishing.
# Each JPEG is followed at once by the boundary and headers of the next part:
# Chrome paints a part only once it has parsed the next part's headers, so
# without this every frame would appear one frame late.
STREAM_POLL_S = 0.05
STREAM_KEEPALIVE_S = 5.0
STREAM_PART_HEAD = b'--frame\r\nContent-Type: image/jpeg\r\n\r\n'
WAITING_JPEG = placeholder_jpeg('waiting for images')


@app.route('/stream/<name>')
def stream(name):
    if camera_handler is None or name not in camera_handler.stream_names():
        return ('unknown stream', 404)

    def frames():
        yield STREAM_PART_HEAD
        last_seq, last_sent = None, 0.0
        while True:
            jpeg, seq = camera_handler.get_frame(name)
            now = time.monotonic()
            if seq != last_seq or now - last_sent >= STREAM_KEEPALIVE_S:
                last_seq, last_sent = seq, now
                yield (jpeg or WAITING_JPEG) + b'\r\n' + STREAM_PART_HEAD
            time.sleep(STREAM_POLL_S)

    return Response(frames(), mimetype='multipart/x-mixed-replace; boundary=frame',
                    headers={'Cache-Control': 'no-store'})


# SocketIO event handlers (stats go server -> client in 'update_data')
@socketio.on('change_lidar_topic')
def handle_change_lidar_topic(data):
    if camera_handler:
        camera_handler.change_lidar_topic(data)


def sigint_handler(sig, frame):
    global camera_handler
    print("[MultiespectralAcquireGui] SIGINT received.")
    if using_ros and camera_handler:
        camera_handler.stop()
    sys.exit(0)

def main():
    signal.signal(signal.SIGINT, sigint_handler)
    
    global camera_handler
    
    if using_ros:
        rospy.init_node('multiespectral_flask_gui', anonymous=True)
        
        # Get host and port from ROS parameters (allows configuration via launch file)
        flask_host = rospy.get_param('~flask_host', '0.0.0.0')
        flask_port = rospy.get_param('~flask_port', 5000)
        
        rospy.loginfo(f"[MultiespectralAcquireGui] Starting Flask server on {flask_host}:{flask_port}")
        
        camera_handler = MultiespectralAcquire(socketio)
        flask_thread = threading.Thread(target=lambda: socketio.run(app, host=flask_host, port=flask_port, debug=False, use_reloader=False, allow_unsafe_werkzeug=True), daemon=True)
        flask_thread.start()
        rospy.spin()
    else:
        # Standalone mode: use defaults or environment variables
        flask_host = os.environ.get('FLASK_HOST', '0.0.0.0')
        flask_port = int(os.environ.get('FLASK_PORT', 5000))
        camera_handler = MultiespectralAcquire(socketio)
        socketio.run(app, host=flask_host, port=flask_port, debug=False, use_reloader=False, allow_unsafe_werkzeug=True)

if __name__ == '__main__':
    main()