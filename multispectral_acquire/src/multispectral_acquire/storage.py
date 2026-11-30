"""Dataset storage helpers shared by the nodes (no ROS).

    atomic_write(path, write_fn)       durable all-or-nothing file write
    atomic_write_bytes(path, data)     the same for a bytes object
    fsync_dir(folder)                  make the renames into a folder durable
    top_mount(mount_point)             what is mounted on a folder

A file written with atomic_write() is either the old complete file or the new
one, for a reader and for the disk after a power loss: the data goes to a
hidden temp file next to it ('.<name>.<random>.tmp', so dataset counters
ignore leftovers of a crash), is flushed and fsynced and then renamed over the
target. The rename itself is durable once the folder is fsynced: pass
sync_folder=True, or call fsync_dir() once after several files.
"""
import os
import re


def fsync_dir(folder):
    """Make the renames into folder durable."""
    fd = os.open(folder, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def atomic_write(path, write_fn, fsync=True, sync_folder=False, mode=None):
    """write_fn(f) into a temp file next to path, then rename it over path.

    fsync: fsync the file before the rename (durable content).
    sync_folder: fsync the folder after the rename (durable rename).
    mode: permission bits of the file; None = the usual ones (0666 & ~umask).
    On any error the temp file is removed and the old file is left as it was."""
    folder, name = os.path.split(os.path.abspath(path))
    tmp = os.path.join(folder, '.%s.%s.tmp' % (name, os.urandom(4).hex()))
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o666)
    try:
        with os.fdopen(fd, 'wb') as f:
            write_fn(f)
            f.flush()
            if mode is not None:
                os.fchmod(f.fileno(), mode)
            if fsync:
                os.fsync(f.fileno())
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise
    if sync_folder:
        fsync_dir(folder)


def atomic_write_bytes(path, data, fsync=True, sync_folder=False, mode=None):
    atomic_write(path, lambda f: f.write(data), fsync, sync_folder, mode)


# ---- mount table ---------------------------------------------------------------
def _unescape_mount(s):
    """mountinfo escapes space, tab, newline and backslash as \\ooo (octal)."""
    return re.sub(r'\\([0-7]{3})', lambda m: chr(int(m.group(1), 8)), s)


def top_mount(mount_point, mountinfo='/proc/self/mountinfo'):
    """Topmost mount on exactly `mount_point` as {'fstype', 'source', 'options'},
    None if nothing is mounted there. A missing data disk leaves its mount
    point as a plain folder of the root filesystem (or an autofs stub): only
    the mount table tells it from the disk."""
    mp = os.path.realpath(mount_point)
    found = None
    with open(mountinfo) as f:
        for line in f:
            left, _, right = line.partition(' - ')
            fields = left.split()
            rfields = right.split()
            if len(fields) < 6 or len(rfields) < 2:
                continue
            if _unescape_mount(fields[4]) == mp:
                found = {'fstype': rfields[0], 'source': _unescape_mount(rfields[1]),
                         'options': fields[5].split(',')}
    return found
