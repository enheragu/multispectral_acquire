#!/usr/bin/env python3
"""The GUI back end changes only its own rig's recording, through the rig's
recording owner, and never publishes the recording topic (private master).

    ROS_MASTER_URI=http://localhost:11413 python3 test/test_gui_recording_topic.py

Builds RosMultiespectralAcquire (multiespectral_acquire_gui) for the Fisheye
rig (~recording_control_topic=/Fisheye/recording_enabled,
~recording_service=/Fisheye/recording_control/set_recording) with a dummy
Socket.IO object, and stand-in owners (SetBool service + latched topic) for
BOTH rigs in this process. Checks that set_recording() calls only the
Fisheye service, that the back end follows the Fisheye topic, and that the
GUI never advertises a recording topic.
"""
import os
import sys
import time

if ':11311' in os.environ.get('ROS_MASTER_URI', ':11311'):
    sys.exit('refusing to run against the main master; set ROS_MASTER_URI to a private master')

import rospy                                         # noqa: E402
from std_msgs.msg import Bool                        # noqa: E402
from std_srvs.srv import SetBool, SetBoolResponse    # noqa: E402

rospy.init_node('fisheye_acquire_gui_test', anonymous=True, disable_signals=True)
rospy.set_param('~recording_control_topic', '/Fisheye/recording_enabled')
rospy.set_param('~recording_service', '/Fisheye/recording_control/set_recording')
from multiespectral_acquire_gui import multiespectral_ros_ac as ac   # noqa: E402

calls = {'Multiespectral': [], 'Fisheye': []}
owner_pubs = {}


def owner(rig):
    owner_pubs[rig] = rospy.Publisher('/%s/recording_enabled' % rig, Bool, queue_size=1, latch=True)

    def handle(req):
        calls[rig].append(req.data)
        owner_pubs[rig].publish(Bool(req.data))
        return SetBoolResponse(True, '%s %s' % (rig, req.data))
    return rospy.Service('/%s/recording_control/set_recording' % rig, SetBool, handle)


services = [owner(rig) for rig in calls]


class DummySocketio:
    def emit(self, *a, **k):
        pass


fails = 0


def check(ok, text):
    global fails
    fails += 0 if ok else 1
    print('%s  %s' % ('PASS' if ok else 'FAIL', text))


def gui_advertises_recording_topic():
    """The GUI and the owners share this process: the GUI back end has no
    publisher object of its own on a recording topic."""
    return any(isinstance(v, rospy.Publisher) for v in vars(gui).values())


gui = ac.RosMultiespectralAcquire(DummySocketio())
time.sleep(1.0)
check(gui._recording_enabled is None and not any(calls.values()),
      'GUI calls nothing on start-up and the state is unknown until the owner publishes')
r1 = gui.set_recording(True)
time.sleep(1.0)
state_on = gui._recording_enabled
r2 = gui.set_recording(False)
time.sleep(1.0)
check(calls == {'Multiespectral': [], 'Fisheye': [True, False]} and r1 == {'success': True, 'message': 'Fisheye True'}
      and r2['success'], 'set_recording() calls only the Fisheye owner service: %s' % calls)
check(state_on is True and gui._recording_enabled is False, 'the back end follows the owner topic')
check(not gui_advertises_recording_topic(), 'the GUI back end has no publisher on a recording topic')
for s in services:
    s.shutdown()
r = gui.set_recording(True)
check(not r['success'] and 'not available' in r['message'] and calls['Fisheye'] == [True, False],
      'no owner: refused with a message, nothing changed (%s)' % r['message'])
gui.stop()
print('RESULT: %s' % ('PASS' if not fails else 'FAIL'))
sys.exit(1 if fails else 0)
