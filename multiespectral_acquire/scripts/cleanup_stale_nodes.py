#!/usr/bin/env python3
"""Remove stale ROS master registrations under the given namespaces.

Why: the ROS1 master keeps name -> XML-RPC URI for nodes that did not shut down
cleanly (e.g. SIGKILLed). If a new process later gets the same ephemeral port
and another node registers with the stale name, the master sends its
"new node registered with same name" shutdown to the old URI, killing the
WRONG (new) process. Observed on the Husky: /Multiespectral/buffer_range_store
was shut down because a stale /Multiespectral/buffer_reflec_store URI pointed at
the port it had just been given, and the whole lidar_range folder was lost.

Run right before roslaunch. A registration is stale when its URI does not
answer, or when the process answering on that port is not that node, checked
on this machine through /proc/<pid>: its '__name:=' argument and its namespace
('__ns:=' argument, else the ROS_NAMESPACE roslaunch sets in its environment).
Both rigs have nodes with the same base name (buffer_gnss, storage_monitor,
...), so the name alone cannot tell /Multiespectral/x from /Fisheye/x. Live
nodes are never touched, and only the given namespaces are inspected.

Usage: cleanup_stale_nodes.py /Multiespectral [/Fisheye ...]
"""
import socket
import sys
import xmlrpc.client
from urllib.parse import urlparse

import rosgraph
import rosnode

CALLER = "/cleanup_stale_nodes"


def is_local(host):
    try:
        addr = socket.gethostbyname(host)
    except OSError:
        return False
    return addr.startswith("127.") or addr in socket.gethostbyname_ex(socket.gethostname())[2] \
        or host == socket.gethostname()


def normalize_ns(ns):
    """'/Multiespectral', 'Multiespectral/', '' -> '/Multiespectral/', '/'."""
    ns = ns.strip("/")
    return "/" + ns + "/" if ns else "/"


def process_namespace(pid, args):
    """Namespace of a node process: its '__ns:=' argument, else ROS_NAMESPACE
    from its environment ('/' if unset); None if the environment is unreadable."""
    for a in args:
        if a.startswith(b"__ns:="):
            return normalize_ns(a[len(b"__ns:="):].decode(errors="replace"))
    try:
        with open("/proc/%d/environ" % pid, "rb") as f:
            env = f.read().split(b"\0")
    except OSError:
        return None
    for e in env:
        if e.startswith(b"ROS_NAMESPACE="):
            return normalize_ns(e[len(b"ROS_NAMESPACE="):].decode(errors="replace"))
    return "/"


def owns_node(pid, node_name):
    """False only if the process is gone or is provably ANOTHER node."""
    try:
        with open("/proc/%d/cmdline" % pid, "rb") as f:
            args = f.read().split(b"\0")
    except OSError:
        return False
    names = [a for a in args if a.startswith(b"__name:=")]
    if not names:
        return True  # started without roslaunch remap: cannot tell, keep it
    ns, _, base = node_name.rpartition("/")
    if ("__name:=" + base).encode() not in names:
        return False
    proc_ns = process_namespace(pid, args)
    return proc_ns is None or proc_ns == normalize_ns(ns)  # unreadable environment: cannot tell, keep it


def is_alive(uri, node_name):
    socket.setdefaulttimeout(2.0)
    try:
        code, _, pid = xmlrpc.client.ServerProxy(uri).getPid(CALLER)
    except Exception:
        return False
    finally:
        socket.setdefaulttimeout(None)
    if code != 1:
        return False
    host = urlparse(uri).hostname or ""
    if is_local(host):
        return owns_node(int(pid), node_name)
    return True  # remote node answered; cannot verify identity, keep it


def main(namespaces):
    namespaces = [ns.rstrip("/") + "/" for ns in namespaces] or ["/Multiespectral/"]
    master = rosgraph.Master(CALLER)
    try:
        master.getPid()
    except Exception as e:
        print("[cleanup_stale_nodes] master not reachable (%s), skipping" % e)
        return 0
    stale = []
    for n in rosnode.get_node_names():
        if not any(n.startswith(ns) for ns in namespaces):
            continue
        try:
            uri = master.lookupNode(n)
        except Exception:
            continue
        if not is_alive(uri, n):
            stale.append(n)
    if stale:
        rosnode.cleanup_master_blacklist(master, stale)
        print("[cleanup_stale_nodes] removed %d stale registration(s): %s" % (len(stale), ", ".join(stale)))
    else:
        print("[cleanup_stale_nodes] no stale registrations under %s" % ", ".join(namespaces))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
