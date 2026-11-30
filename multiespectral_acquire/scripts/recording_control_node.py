#!/usr/bin/env python3
"""Owner of one rig's recording switch (ROS1).

The only publisher of the latched std_msgs/Bool ~recording_control_topic
(/<rig>/recording_enabled), which every buffer handler and the session
metadata node of the rig follow. Clients (camera GUI, web manager, shell
tools) change it through the service ~set_recording (std_srvs/SetBool),
e.g. /Multiespectral/recording_control/set_recording. Nothing else may
publish the topic: a ROS1 subscriber that connects later receives the latched
value of every publisher, in connection order rather than publication order,
so a second latched publisher lets a process that starts mid-session end up
on a stale state. Messages from another publisher are reported as errors.

The state survives a respawn of this node: it is kept in the parameter
~recording, written before every publish. The launch file sets it to false,
so every launch (a new session) starts with recording off, and roslaunch
does not set launch parameters again on respawn, so a respawned node
republishes the state its predecessor had.

See README_session_services.md for the contract.
"""
import threading

import rospy
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, SetBoolResponse

from multiespectral_acquire.version_info import version_line

LOG = '[recording_control] '


def on_off(state):
    return 'ON' if state else 'OFF'


class RecordingControl(object):
    def __init__(self):
        self.topic = rospy.resolve_name(rospy.get_param('~recording_control_topic', 'recording_enabled'))
        self.state_param = rospy.resolve_name('~recording')
        self._lock = threading.Lock()
        self._reported = set()      # foreign publishers already reported
        self.state = bool(rospy.get_param(self.state_param, False))
        self.pub = rospy.Publisher(self.topic, Bool, queue_size=1, latch=True)
        self.pub.publish(Bool(data=self.state))
        # Watch the topic only to report other publishers (they break the
        # contract); their messages are not acted upon.
        self.sub = rospy.Subscriber(self.topic, Bool, self._watch_cb, queue_size=10)
        self.srv = rospy.Service('~set_recording', SetBool, self._set_cb)
        rospy.loginfo(LOG + 'recording %s on %s (state kept in %s); change it with %s (std_srvs/SetBool)'
                      % (on_off(self.state), self.topic, self.state_param, self.srv.resolved_name))

    def _set_cb(self, req):
        caller = (getattr(req, '_connection_header', None) or {}).get('callerid') or 'unknown caller'
        want = bool(req.data)
        with self._lock:
            old = self.state
            if want != old:
                try:
                    # The parameter first: a node that dies right after it
                    # still comes back with the requested state.
                    rospy.set_param(self.state_param, want)
                except Exception as e:  # noqa: BLE001  master unreachable
                    rospy.logerr(LOG + 'recording %s requested by %s NOT applied: cannot store the state in %s: %s'
                                 % (on_off(want), caller, self.state_param, e))
                    return SetBoolResponse(success=False, message='state not stored: %s' % e)
                self.state = want
                self.pub.publish(Bool(data=want))
        if want != old:
            rospy.loginfo(LOG + 'recording %s (was %s), requested by %s' % (on_off(want), on_off(old), caller))
            return SetBoolResponse(success=True, message='recording %s (was %s)' % (on_off(want), on_off(old)))
        rospy.loginfo(LOG + 'recording already %s, requested by %s' % (on_off(want), caller))
        return SetBoolResponse(success=True, message='recording already %s' % on_off(want))

    def _watch_cb(self, msg):
        caller = (getattr(msg, '_connection_header', None) or {}).get('callerid')
        if not caller or caller == rospy.get_name():
            return
        with self._lock:
            new = caller not in self._reported
            self._reported.add(caller)
            state = self.state
        if new:
            rospy.logerr(LOG + '%s published recording %s on %s, which only this node may publish (the state '
                         'stays %s here, but processes that connect later may take either value): change it '
                         'to call %s instead' % (caller, on_off(msg.data), self.topic, on_off(state),
                                                 self.srv.resolved_name))
        else:
            rospy.logerr_throttle(60.0, LOG + '%s keeps publishing on %s (recording %s)'
                                  % (caller, self.topic, on_off(msg.data)))


def main():
    rospy.init_node('recording_control')
    rospy.loginfo(LOG + version_line('multiespectral_acquire'))
    RecordingControl()
    rospy.spin()


if __name__ == '__main__':
    main()
