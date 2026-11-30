#!/usr/bin/env python3
"""scripts/recording_control_node.py: one owner of a rig's recording switch.

Reproduces the audit's race (finding C1): two latched publishers on the
recording topic (camera GUI and web manager) make a subscriber that connects
later receive both values in connection order, so it can end up on a stale
state. With the recording_control node as the only publisher, every fresh
subscriber gets exactly one value, the last one requested through the
service, and the state survives a respawn of the node.

Fresh subscribers and the "GUI"/"web manager" publishers are separate
processes, as in the audit (rospy shares one connection per topic within a
process).
"""
import os
import signal
import subprocess
import sys
import time
import unittest

import ros_test_utils as rtu

SUBSCRIBER = '''
import json, sys, rospy
from std_msgs.msg import Bool
got = []
rospy.init_node('fresh_subscriber', anonymous=True)
rospy.Subscriber(sys.argv[1], Bool, lambda m: got.append(m.data))
rospy.sleep(float(sys.argv[2]))
print(json.dumps(got))
'''

LATCHED_PUBLISHER = '''
import sys, rospy
from std_msgs.msg import Bool
rospy.init_node(sys.argv[2])
p = rospy.Publisher(sys.argv[1], Bool, queue_size=1, latch=True)
rospy.sleep(0.5)
p.publish(Bool(sys.argv[3] == '1'))
print('published', flush=True)
rospy.spin()
'''


def fresh_subscriber(topic, listen=1.5):
    """Values a newly started process receives on topic within `listen` s."""
    import json
    out = subprocess.run([sys.executable, '-c', SUBSCRIBER, topic, str(listen)], stdout=subprocess.PIPE,
                         stderr=subprocess.DEVNULL, universal_newlines=True, timeout=30)
    return json.loads(out.stdout.strip().splitlines()[-1])


class TestRecordingControl(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rtu.init_test_node()
        cls.logdir = rtu.scratch('/tmp', 'recording_control_')

    def start_owner(self, ns, params=None):
        node = rtu.NodeProcess('recording_control_node.py', 'recording_control', ns, params=params,
                               logdir=self.logdir)
        self.addCleanup(node.stop)
        rtu.wait_for(lambda: self.service_ready(ns), 20, what='%s/recording_control/set_recording' % ns)
        return node

    @staticmethod
    def service_ready(ns):
        import rosservice
        return '/%s/recording_control/set_recording' % ns.strip('/') in rosservice.get_service_list()

    @staticmethod
    def set_recording(ns, on):
        import rospy
        from std_srvs.srv import SetBool
        name = '/%s/recording_control/set_recording' % ns.strip('/')
        rospy.wait_for_service(name, 10)
        return rospy.ServiceProxy(name, SetBool)(on)

    def test_two_latched_publishers_give_late_subscribers_both_values(self):
        """The race of finding C1: GUI publishes True, the web manager False
        1.5 s later; a process that subscribes afterwards gets both values, in
        connection order, i.e. it may end on the stale one."""
        topic = '/RaceRig/recording_enabled'
        pubs = []
        for name, value in (('gui', '1'), ('web_manager', '0')):
            p = subprocess.Popen([sys.executable, '-c', LATCHED_PUBLISHER, topic, name, value],
                                 stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, universal_newlines=True)
            self.addCleanup(lambda p=p: (p.send_signal(signal.SIGINT), p.wait(10)))
            self.assertEqual(p.stdout.readline().strip(), 'published')
            pubs.append(p)
            time.sleep(1.5)
        for _ in range(3):
            got = fresh_subscriber(topic)
            self.assertEqual(sorted(got), [False, True], got)

    def test_single_owner_late_subscribers_get_the_last_request(self):
        ns = 'OwnerRig'
        self.start_owner(ns, {'recording': False, 'recording_control_topic': '/OwnerRig/recording_enabled'})
        self.assertEqual(fresh_subscriber('/OwnerRig/recording_enabled'), [False])  # fresh launch: off
        for first, last in ((True, False), (False, True)):
            self.assertTrue(self.set_recording(ns, first).success)   # "GUI"
            time.sleep(1.5)
            self.assertTrue(self.set_recording(ns, last).success)    # "web manager", later
            for _ in range(6):
                self.assertEqual(fresh_subscriber('/OwnerRig/recording_enabled'), [last])

    def test_state_survives_a_respawn(self):
        import rospy
        from std_msgs.msg import Bool
        ns = 'RespawnRig'
        topic = '/RespawnRig/recording_enabled'
        node = self.start_owner(ns, {'recording': False, 'recording_control_topic': topic})
        seen = []
        sub = rospy.Subscriber(topic, Bool, lambda m: seen.append(m.data))
        self.addCleanup(sub.unregister)
        rtu.wait_for(lambda: seen == [False], 10, what='initial state')
        res = self.set_recording(ns, True)
        self.assertTrue(res.success, res.message)
        rtu.wait_for(lambda: seen == [False, True], 10, what='recording on')
        node.stop(sig=signal.SIGKILL)
        # roslaunch's respawn: same name, launch parameters NOT set again
        self.start_owner(ns)
        time.sleep(1.0)
        self.assertEqual(rospy.get_param('/RespawnRig/recording_control/recording'), True)
        self.assertEqual(fresh_subscriber(topic), [True])
        self.assertNotIn(False, seen[1:], 'a running subscriber saw the state change during the respawn')

    def test_unchanged_request_and_caller_logged(self):
        import rospy
        from std_msgs.msg import Bool
        ns = 'LogRig'
        topic = '/LogRig/recording_enabled'
        node = self.start_owner(ns, {'recording': False, 'recording_control_topic': topic})
        seen = []
        sub = rospy.Subscriber(topic, Bool, lambda m: seen.append(m.data))
        self.addCleanup(sub.unregister)
        rtu.wait_for(lambda: seen == [False], 10, what='initial state')
        res = self.set_recording(ns, False)
        self.assertTrue(res.success)
        self.assertIn('already OFF', res.message)
        res = self.set_recording(ns, True)
        self.assertEqual(res.message, 'recording ON (was OFF)')
        time.sleep(1.0)
        self.assertEqual(seen, [False, True])      # the unchanged request published nothing
        log = rtu.wait_for(lambda: 'requested by' in node.log() and node.log(), 10, what='log')
        me = rospy.get_name()
        self.assertIn('recording already OFF, requested by %s' % me, log)
        self.assertIn('recording ON (was OFF), requested by %s' % me, log)

    def test_another_publisher_is_reported(self):
        ns = 'RogueRig'
        topic = '/RogueRig/recording_enabled'
        node = self.start_owner(ns, {'recording': False, 'recording_control_topic': topic})
        p = subprocess.Popen([sys.executable, '-c', LATCHED_PUBLISHER, topic, 'old_gui', '1'],
                             stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, universal_newlines=True)
        self.addCleanup(lambda: (p.send_signal(signal.SIGINT), p.wait(10)))
        log = rtu.wait_for(lambda: '/old_gui published recording ON' in node.log() and node.log(), 15,
                           what='foreign publisher error')
        self.assertIn('which only this node may publish', log)
        self.assertIn('/RogueRig/recording_control/set_recording', log)


if __name__ == '__main__':
    unittest.main(verbosity=2)
