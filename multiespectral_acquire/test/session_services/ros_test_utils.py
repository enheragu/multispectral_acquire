"""Helpers for the session services tests: private ROS master, node processes,
command stubs, scratch dirs on the test mounts.

Meant to run inside the network-isolated container started by run_docker.sh,
but nothing here is container specific: point TEST_DISK_OK / TEST_DISK_RO /
TEST_DISK_NONE at a writable mount, a read-only mount and a plain folder.
"""
import atexit
import importlib.util
import os
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(os.path.dirname(HERE))
SCRIPTS = os.path.join(PKG, 'scripts')

DISK_OK = os.environ.get('TEST_DISK_OK', '/mnt/disk_ok')      # writable mount (tmpfs)
DISK_RO = os.environ.get('TEST_DISK_RO', '/mnt/disk_ro')      # read-only bind mount
DISK_NONE = os.environ.get('TEST_DISK_NONE', '/mnt/disk_none')  # plain folder, not a mount

_master = None
_node_ready = False


def load_script(name):
    """Import scripts/<name>.py as a module (the nodes are not a Python package)."""
    spec = importlib.util.spec_from_file_location(name, os.path.join(SCRIPTS, name + '.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def is_mount(path):
    with open('/proc/self/mountinfo') as f:
        return any(line.split()[4] == os.path.realpath(path) for line in f)


def free_port():
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()
    return port


def start_master():
    """One private rosmaster per test process (localhost, random port)."""
    global _master
    if _master is not None:
        return
    port = free_port()
    os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:%d' % port
    os.environ['ROS_HOSTNAME'] = '127.0.0.1'
    os.environ.pop('ROS_IP', None)
    log = open(os.path.join(tempfile.gettempdir(), 'rosmaster_%d.log' % port), 'w')
    _master = subprocess.Popen(['rosmaster', '--core', '-p', str(port)], stdout=log, stderr=log)
    atexit.register(stop_master)
    import rosgraph
    deadline = time.time() + 20
    while not rosgraph.is_master_online():
        if time.time() > deadline:
            raise RuntimeError('rosmaster did not come up')
        time.sleep(0.2)


def stop_master():
    global _master
    if _master is not None:
        _master.send_signal(signal.SIGINT)
        try:
            _master.wait(10)
        except subprocess.TimeoutExpired:
            _master.kill()
        _master = None


def init_test_node():
    """Start the master and make this process a ROS node (once)."""
    global _node_ready
    start_master()
    if not _node_ready:
        import rospy
        rospy.init_node('session_services_test', anonymous=True, disable_signals=True)
        _node_ready = True


def wait_for(pred, timeout=15.0, poll=0.1, what='condition'):
    deadline = time.time() + timeout
    while time.time() < deadline:
        v = pred()
        if v:
            return v
        time.sleep(poll)
    raise AssertionError('timed out after %.1f s waiting for %s' % (timeout, what))


class NodeProcess(object):
    """A node script run as its own process, with its private params set first."""

    def __init__(self, script, name, ns, params=None, env=None, logdir=None):
        import rospy
        self.fqn = '/' + '/'.join(p for p in (ns.strip('/'), name) if p)
        for k, v in (params or {}).items():
            rospy.set_param(self.fqn + '/' + k, v)
        self.log_path = os.path.join(logdir or tempfile.gettempdir(),
                                     '%s.log' % self.fqn.strip('/').replace('/', '_'))
        self._log = open(self.log_path, 'w')
        full_env = dict(os.environ)
        full_env.update(env or {})
        full_env['PYTHONUNBUFFERED'] = '1'
        self.proc = subprocess.Popen(
            [sys.executable, os.path.join(SCRIPTS, script), '__name:=' + name, '__ns:=' + (ns or '/')],
            stdout=self._log, stderr=subprocess.STDOUT, env=full_env)

    def alive(self):
        return self.proc.poll() is None

    def stop(self, sig=signal.SIGINT, timeout=20.0):
        if self.alive():
            self.proc.send_signal(sig)
            try:
                self.proc.wait(timeout)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        self._log.close()
        return self.proc.returncode

    def log(self):
        with open(self.log_path) as f:
            return f.read()


def make_stub(bindir, name, body):
    """Executable shell stub `name` in bindir."""
    path = os.path.join(bindir, name)
    with open(path, 'w') as f:
        f.write('#!/bin/bash\n' + body + '\n')
    os.chmod(path, 0o755)
    return path


def scratch(base, prefix):
    """Fresh folder below `base` removed at exit."""
    d = tempfile.mkdtemp(prefix=prefix, dir=base)
    atexit.register(shutil.rmtree, d, True)
    return d
