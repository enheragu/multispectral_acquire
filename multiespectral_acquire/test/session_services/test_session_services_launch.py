#!/usr/bin/env python3
"""launch/session_services.launch through roslaunch, included inside the
Multiespectral group: node names, parameter types, storage topics, the
recording switch (service, latched state kept across a respawn) and the
session files of one recording including the roslaunch arguments."""
import json
import os
import signal
import subprocess
import time
import unittest

import yaml

import ros_test_utils as rtu

LAUNCH = os.path.join(rtu.HERE, 'launch', 'session_services_in_rig.launch')


@unittest.skipUnless(rtu.is_mount(rtu.DISK_OK), 'writable test mount missing')
class TestLaunch(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rtu.init_test_node()

    def test_rig_launch(self):
        import rosnode
        import rospy
        from std_msgs.msg import Bool, String
        root = rtu.scratch(rtu.DISK_OK, 'images_eeha_')
        out = os.path.join(root, 'mult_27-11-2026_10h00m')
        log = open(os.path.join(root, '..', 'roslaunch_test.log'), 'w')
        p = subprocess.Popen(['roslaunch', LAUNCH, 'output_path:=' + out, 'dataset_root:=' + root,
                              'mount_point:=' + rtu.DISK_OK], stdout=log, stderr=subprocess.STDOUT)
        self.addCleanup(lambda: p.poll() is None and (p.kill(), p.wait()))
        rtu.wait_for(lambda: {'/Multiespectral/recording_control', '/Multiespectral/session_metadata',
                              '/Multiespectral/storage_monitor'} <= set(rosnode.get_node_names()), 30,
                     what='the three nodes')
        gp = rospy.get_param
        self.assertEqual(gp('/Multiespectral/session_metadata/camera_time_domain_topics'),
                         ['visible_camera/time_domain', 'lwir_camera/time_domain'])
        self.assertEqual(gp('/Multiespectral/session_metadata/software_packages'), ['multiespectral_acquire'])
        self.assertEqual(gp('/Multiespectral/session_metadata/gnss_receiver'),
                         {'model': 'Harxon TS100', 'hardware': 'TS108PRO-V1R0', 'firmware': 'V003.01.21'})
        self.assertEqual(gp('/Multiespectral/session_metadata/output_path'), out)
        self.assertIs(gp('/Multiespectral/session_metadata/ouster_enabled'), True)
        self.assertEqual(gp('/Multiespectral/storage_monitor/period'), 0.5)
        self.assertEqual(rospy.wait_for_message('/Multiespectral/storage_monitor/storage_status',
                                                String, 10).data, 'OK')
        self.assertIs(rospy.wait_for_message('/Multiespectral/storage_monitor/disk_writable', Bool, 5).data,
                      True)
        info = json.loads(rospy.wait_for_message('/Multiespectral/storage_monitor/storage_info',
                                                 String, 5).data)
        self.assertEqual(info['dataset_root'], root)
        software = json.loads(rospy.wait_for_message('/Multiespectral/session_metadata/software', String, 10).data)
        self.assertEqual(software['packages']['multiespectral_acquire']['path'], os.path.realpath(rtu.PKG))
        self.assertEqual(software['devices']['gnss']['firmware'], 'V003.01.21')

        # A fresh launch starts with recording off; clients switch it through the service.
        self.assertIs(rospy.wait_for_message('/Multiespectral/recording_enabled', Bool, 10).data, False)
        from std_srvs.srv import SetBool
        rospy.wait_for_service('/Multiespectral/recording_control/set_recording', 10)
        res = rospy.ServiceProxy('/Multiespectral/recording_control/set_recording', SetBool)(True)
        self.assertTrue(res.success, res.message)
        path = os.path.join(out, 'session_info.yaml')
        doc = rtu.wait_for(lambda: os.path.isfile(path) and yaml.safe_load(open(path)), 20,
                           what='session_info.yaml')
        launch = doc['recordings'][0]['launch']
        self.assertIn('roslaunch_cmdline', launch, launch)
        self.assertEqual(launch['args']['output_path'], out)
        self.assertEqual(doc['recording_control_topic'], '/Multiespectral/recording_enabled')
        self.assertIn('/Multiespectral', doc['recordings'][0]['rosparam'])
        self.assertTrue(doc['toolchain'].startswith('multiespectral_acquire '), doc['toolchain'])

        # roslaunch respawns recording_control without setting its launch
        # parameters again: the state stays on, nobody sees it go off.
        seen = []
        sub = rospy.Subscriber('/Multiespectral/recording_enabled', Bool, lambda m: seen.append(m.data))
        self.addCleanup(sub.unregister)
        rtu.wait_for(lambda: seen == [True], 10, what='recording on')
        pid = self.node_pid('/Multiespectral/recording_control')
        self.assertIsNotNone(pid)
        os.kill(pid, signal.SIGKILL)
        rtu.wait_for(lambda: self.node_pid('/Multiespectral/recording_control') not in (None, pid), 30,
                     what='recording_control respawned')
        time.sleep(1.0)
        self.assertIs(rospy.get_param('/Multiespectral/recording_control/recording'), True)
        self.assertNotIn(False, seen, 'the recording state changed during the respawn')

        p.send_signal(signal.SIGINT)  # like systemd's KillSignal=SIGINT
        p.wait(40)
        summary = yaml.safe_load(open(os.path.join(out, 'session_summary.yaml')))
        self.assertEqual(summary['written_reason'], 'node_shutdown')
        self.assertEqual(summary['recording_intervals'][0]['end_reason'], 'node_shutdown')


    @staticmethod
    def node_pid(name):
        import xmlrpc.client
        import rosgraph
        try:
            uri = rosgraph.Master('/test').lookupNode(name)
            code, _, pid = xmlrpc.client.ServerProxy(uri).getPid('/test')
            return pid if code == 1 else None
        except Exception:  # noqa: BLE001  not registered / not answering (yet)
            return None


if __name__ == '__main__':
    unittest.main(verbosity=2)
