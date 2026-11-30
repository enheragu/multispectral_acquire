"""Which software a process runs: version, location and git state of a package.

    package_info(name)        version, resolved path and git state of a ROS package
    package_info(name, path)  the same for a folder that is not a ROS package
                              (e.g. test_utils: version from its VERSION file)
    describe(name, info)      '<name> <version> (<describe>, <branch>)'
    version_line(name)        that line for a ROS package: the start-up INFO
                              line of every node of this repository

The path is the one ROS resolves now (rospkg, the lookup roslaunch uses for
pkg=...), with symlinks resolved, so a node started from an overlay workspace
reports that checkout and not a fixed one. The git state is that of the
checkout containing the path, i.e. of the whole repository: `dirty` means a
tracked file of the repository differs from the commit.

Nothing here raises: what cannot be determined is None, and `error` says why.
"""
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET

MAX_EXAMPLES = 20
GIT_FIELDS = ('repo', 'describe', 'commit', 'commit_short', 'branch', 'dirty',
              'modified_files', 'untracked_files', 'error')

_rospack = None


def run_cmd(argv, timeout=5.0, env=None):
    """Run a command, never raise. Returns {'rc', 'stdout', 'stderr'} or {'error'}."""
    full_env = dict(os.environ, LC_ALL='C')
    if env:
        full_env.update(env)
    try:
        p = subprocess.run(argv, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                           stdin=subprocess.DEVNULL, timeout=timeout,
                           universal_newlines=True, env=full_env)
        return {'rc': p.returncode, 'stdout': p.stdout, 'stderr': p.stderr.strip()}
    except FileNotFoundError:
        return {'error': '%s: command not found' % argv[0]}
    except subprocess.TimeoutExpired:
        return {'error': '%s: timed out after %.1f s' % (' '.join(argv), timeout)}
    except Exception as e:  # noqa: BLE001
        return {'error': '%s: %s' % (' '.join(argv), e)}


def cmd_error(res):
    """Human-readable failure of a run_cmd() result, or None if it succeeded."""
    if 'error' in res:
        return res['error']
    if res['rc'] != 0:
        return 'exit code %d: %s' % (res['rc'], res['stderr'] or res['stdout'].strip())
    return None


# ---- version and location ------------------------------------------------------
def read_version(path):
    """<version> of path/package.xml, else the first line of path/VERSION, else None."""
    try:
        return (ET.parse(os.path.join(path, 'package.xml')).findtext('version') or '').strip() or None
    except (OSError, ET.ParseError):
        pass
    try:
        with open(os.path.join(path, 'VERSION')) as f:
            return f.readline().strip() or None
    except OSError:
        return None


def find_package(name):
    """Path of a ROS package as roslaunch resolves it (first match in
    ROS_PACKAGE_PATH), None if not found. Raises if rospkg is unusable."""
    global _rospack
    import rospkg
    if _rospack is None:
        _rospack = rospkg.RosPack()
    try:
        return _rospack.get_path(name)
    except rospkg.ResourceNotFound:
        return None


def package_info(name, path=None, timeout=5.0):
    """version, path (symlinks resolved), then the GIT_FIELDS of repo_info().
    Without `path` the ROS package `name` is looked up."""
    info = {'version': None, 'path': None}
    info.update(dict.fromkeys(GIT_FIELDS))
    if path is None:
        try:
            path = find_package(name)
        except Exception as e:  # noqa: BLE001
            info['error'] = 'cannot look up ROS packages: %s' % e
            return info
        if path is None:
            info['error'] = 'package not found'
            return info
    if not os.path.isdir(path):
        info['error'] = '%s: not a directory' % path
        return info
    info['path'] = os.path.realpath(path)
    info['version'] = read_version(info['path'])
    info.update(repo_info(info['path'], timeout))
    return info


# ---- git ---------------------------------------------------------------------------
def find_repo(path):
    """Top folder of the git checkout containing `path` (the one holding .git, a
    folder or the file of a linked worktree), None if there is none."""
    p = os.path.realpath(path)
    while True:
        if os.path.lexists(os.path.join(p, '.git')):
            return p
        parent = os.path.dirname(p)
        if parent == p:
            return None
        p = parent


def _git_dir(path):
    dot_git = os.path.join(path, '.git')
    if os.path.isdir(dot_git):
        return dot_git
    if os.path.isfile(dot_git):  # worktree / submodule: "gitdir: <path>"
        with open(dot_git) as f:
            line = f.read().strip()
        if line.startswith('gitdir:'):
            g = line[len('gitdir:'):].strip()
            return g if os.path.isabs(g) else os.path.normpath(os.path.join(path, g))
    return None


def read_head_from_files(path):
    """(commit, branch) of the checkout at `path` read from its .git files
    (fallback when git cannot run); (None, None) if it has no .git."""
    gdir = _git_dir(path)
    if gdir is None:
        return None, None
    with open(os.path.join(gdir, 'HEAD')) as f:
        head = f.read().strip()
    if not head.startswith('ref:'):
        return head, None
    ref = head[4:].strip()
    common = gdir
    commondir_file = os.path.join(gdir, 'commondir')
    if os.path.isfile(commondir_file):
        with open(commondir_file) as f:
            c = f.read().strip()
        common = c if os.path.isabs(c) else os.path.normpath(os.path.join(gdir, c))
    branch = ref[len('refs/heads/'):] if ref.startswith('refs/heads/') else ref
    for base in (gdir, common):
        ref_file = os.path.join(base, ref)
        if os.path.isfile(ref_file):
            with open(ref_file) as f:
                return f.read().strip(), branch
    packed = os.path.join(common, 'packed-refs')
    if os.path.isfile(packed):
        with open(packed) as f:
            for line in f:
                parts = line.split()
                if len(parts) == 2 and parts[1] == ref:
                    return parts[0], branch
    return None, branch


def _git_argv(root):
    """git on the checkout at `root`. The capture services run as root and the
    repos belong to administrator: git >= 2.25.1-ubuntu3.x refuses such
    "dubious ownership" repos, so git runs as the repo owner (runuser) when we
    are root."""
    prefix = []
    try:
        owner = os.stat(root).st_uid
        if os.geteuid() == 0 and owner != 0 and shutil.which('runuser'):
            import pwd
            prefix = ['runuser', '-u', pwd.getpwuid(owner).pw_name, '--']
    except Exception:  # noqa: BLE001
        prefix = []
    return prefix + ['git', '-c', 'safe.directory=' + root, '-C', root]


def repo_info(path, timeout=5.0):
    """Git state of the checkout containing `path`, as a dict of GIT_FIELDS:
    repo (top folder), describe, commit, commit_short, branch (None when
    detached), dirty, modified_files (`git status --porcelain` lines, at most
    MAX_EXAMPLES), untracked_files (count), error. All None outside a checkout.

    describe is what `git describe --tags --always --dirty` prints, built from
    `git describe --tags --always` and `git status`: --dirty would refresh and
    rewrite .git/index, while status with GIT_OPTIONAL_LOCKS=0 writes nothing
    into the repo (no root-owned files left there). If git cannot run, the
    commit and branch are read from the .git files and the dirty state is
    unknown."""
    info = dict.fromkeys(GIT_FIELDS)
    root = find_repo(path)
    if root is None:
        return info
    info['repo'] = root
    git = _git_argv(root)

    def git_out(*args):
        res = run_cmd(git + list(args), timeout, {'GIT_OPTIONAL_LOCKS': '0'})
        err = cmd_error(res)
        return err, (res['stdout'].rstrip() if err is None else None)  # keep the porcelain columns

    err, info['commit'] = git_out('rev-parse', 'HEAD')
    if err is None:
        info['commit_short'] = git_out('rev-parse', '--short', 'HEAD')[1]
        branch = git_out('rev-parse', '--abbrev-ref', 'HEAD')[1]
        info['branch'] = branch if branch != 'HEAD' else None
        err, status = git_out('status', '--porcelain', '--untracked-files=all')
        if err is None:
            lines = [l for l in status.splitlines() if l.strip()]
            changed = [l for l in lines if not l.startswith('??')]
            info['dirty'] = bool(changed)
            info['modified_files'] = changed[:MAX_EXAMPLES]
            info['untracked_files'] = len(lines) - len(changed)
        else:
            info['error'] = 'git status: ' + err
        describe = git_out('describe', '--tags', '--always')[1]
        if describe:
            info['describe'] = describe + ('-dirty' if info['dirty'] else '')
        return info
    try:
        info['commit'], info['branch'] = read_head_from_files(root)
        info['commit_short'] = info['commit'][:7] if info['commit'] else None
        info['error'] = 'git: %s (commit read from the .git files, dirty state unknown)' % err
    except Exception as e:  # noqa: BLE001
        info['error'] = 'git: %s; reading .git: %s' % (err, e)
    return info


# ---- one-line descriptions -------------------------------------------------------
def describe(name, info, short=False):
    """'<name> <version> (<describe or commit>[, dirty unknown], <branch>)', e.g.
    'multiespectral_acquire 1.0.0 (v1.0.0-3-gabc1234-dirty, main)'. Outside a
    git checkout: '<name> <version> (no git checkout)'. short=True drops the
    branch and that note (toolchain summaries)."""
    text = name + (' ' + info['version'] if info.get('version') else '')
    if info.get('path') is None:
        return '%s (%s)' % (text, info.get('error') or 'not found')
    ident = info.get('describe') or info.get('commit_short')
    if ident is None:
        if info.get('repo') is None:
            return text if short else text + ' (no git checkout)'
        return '%s (git state unknown)' % text
    parts = [ident]
    if info.get('dirty') is None:
        parts.append('dirty unknown')
    if not short:
        parts.append(info.get('branch') or 'detached')
    return '%s (%s)' % (text, ', '.join(parts))


def version_line(name):
    """Start-up log line of a node: describe(name, package_info(name))."""
    try:
        return describe(name, package_info(name))
    except Exception as e:  # noqa: BLE001  a log line must never stop a node
        return '%s (version unknown: %s)' % (name, e)
