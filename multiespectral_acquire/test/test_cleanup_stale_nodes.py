#!/usr/bin/env python3
"""Unit tests of scripts/cleanup_stale_nodes.py: which process owns a node name.

    python3 test/test_cleanup_stale_nodes.py      (ROS environment sourced, no master needed)

Starts stand-in processes with roslaunch's '__name:=' argument and namespace
(ROS_NAMESPACE in the environment, or '__ns:='), then asks owns_node() about
names of the same and of the other rig.
"""
import importlib.util
import os
import subprocess
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('cleanup_stale_nodes',
                                              os.path.join(HERE, '..', 'scripts', 'cleanup_stale_nodes.py'))
csn = importlib.util.module_from_spec(spec)
spec.loader.exec_module(csn)


class OwnsNode(unittest.TestCase):
    def start(self, args, env=None):
        p = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'] + args,
                             env=dict(os.environ, **(env or {})))
        self.addCleanup(lambda: (p.kill(), p.wait()))
        return p.pid

    def test_same_base_name_in_the_other_rig_is_not_owned(self):
        pid = self.start(['__name:=buffer_gnss', '__log:=/tmp/x.log'], {'ROS_NAMESPACE': '/Fisheye'})
        self.assertTrue(csn.owns_node(pid, '/Fisheye/buffer_gnss'))
        self.assertFalse(csn.owns_node(pid, '/Multiespectral/buffer_gnss'))
        self.assertFalse(csn.owns_node(pid, '/Fisheye/buffer_odom'))

    def test_ns_argument_and_global_namespace(self):
        pid = self.start(['__name:=storage_monitor', '__ns:=/Multiespectral'])
        self.assertTrue(csn.owns_node(pid, '/Multiespectral/storage_monitor'))
        self.assertFalse(csn.owns_node(pid, '/Fisheye/storage_monitor'))
        env = dict(os.environ)
        env.pop('ROS_NAMESPACE', None)
        p = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)', '__name:=rosout'], env=env)
        self.addCleanup(lambda: (p.kill(), p.wait()))
        self.assertTrue(csn.owns_node(p.pid, '/rosout'))
        self.assertFalse(csn.owns_node(p.pid, '/Fisheye/rosout'))

    def test_without_name_argument_or_gone(self):
        pid = self.start([])
        self.assertTrue(csn.owns_node(pid, '/Fisheye/anything'))     # cannot tell: kept
        p = subprocess.Popen([sys.executable, '-c', 'pass'])
        p.wait()
        self.assertFalse(csn.owns_node(p.pid, '/Fisheye/anything'))  # process gone


if __name__ == '__main__':
    unittest.main(verbosity=2)
