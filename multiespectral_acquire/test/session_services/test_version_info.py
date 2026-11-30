#!/usr/bin/env python3
"""Tests of src/multiespectral_acquire/version_info.py: package version and
location, git state of temporary repositories (clean, dirty, tagged,
detached, without git, not a checkout, owned by another user) and the
one-line descriptions."""
import os
import shutil
import subprocess
import tempfile
import unittest

from multiespectral_acquire import version_info as vi

GIT_ENV = dict(os.environ, GIT_AUTHOR_NAME='t', GIT_AUTHOR_EMAIL='t@t', GIT_COMMITTER_NAME='t',
               GIT_COMMITTER_EMAIL='t@t')
PACKAGE_XML = '<?xml version="1.0"?>\n<package format="2">\n  <name>%s</name>\n  <version>%s</version>\n</package>\n'


def write(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        f.write(text)


class TestVersion(unittest.TestCase):

    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix='vi_')
        self.addCleanup(shutil.rmtree, self.dir, True)

    def test_read_version(self):
        write(os.path.join(self.dir, 'a', 'package.xml'), PACKAGE_XML % ('a', ' 1.2.3 '))
        self.assertEqual(vi.read_version(os.path.join(self.dir, 'a')), '1.2.3')
        write(os.path.join(self.dir, 'b', 'VERSION'), '0.4.0\nnotes\n')
        self.assertEqual(vi.read_version(os.path.join(self.dir, 'b')), '0.4.0')
        os.makedirs(os.path.join(self.dir, 'c'))
        self.assertIsNone(vi.read_version(os.path.join(self.dir, 'c')))
        write(os.path.join(self.dir, 'd', 'package.xml'), '<package><name>d</name>')   # broken xml
        self.assertIsNone(vi.read_version(os.path.join(self.dir, 'd')))

    def test_package_info_resolves_ros_package_path_and_symlinks(self):
        real = os.path.join(self.dir, 'checkout', 'fake_pkg')
        write(os.path.join(real, 'package.xml'), PACKAGE_XML % ('fake_pkg', '2.0.1'))
        ws = os.path.join(self.dir, 'ws', 'src')
        os.makedirs(ws)
        os.symlink(real, os.path.join(ws, 'fake_pkg'))
        old = os.environ.get('ROS_PACKAGE_PATH', '')
        os.environ['ROS_PACKAGE_PATH'] = ws + ':' + old
        vi._rospack = None
        try:
            i = vi.package_info('fake_pkg')
            missing = vi.package_info('no_such_pkg_xyz')
        finally:
            os.environ['ROS_PACKAGE_PATH'] = old
            vi._rospack = None
        self.assertEqual(i['path'], os.path.realpath(real))
        self.assertEqual(i['version'], '2.0.1')
        self.assertIsNone(i['repo'])
        self.assertIsNone(i['error'])
        self.assertEqual(vi.describe('fake_pkg', i), 'fake_pkg 2.0.1 (no git checkout)')
        self.assertEqual(vi.describe('fake_pkg', i, short=True), 'fake_pkg 2.0.1')
        self.assertEqual((missing['path'], missing['error']), (None, 'package not found'))
        self.assertEqual(vi.describe('no_such_pkg_xyz', missing), 'no_such_pkg_xyz (package not found)')
        self.assertEqual(set(i), set(missing))

    def test_package_info_of_a_folder(self):
        write(os.path.join(self.dir, 'test_utils', 'VERSION'), '1.0.0\n')
        i = vi.package_info('test_utils', os.path.join(self.dir, 'test_utils'))
        self.assertEqual(i['version'], '1.0.0')
        bad = vi.package_info('x', os.path.join(self.dir, 'missing'))
        self.assertIn('not a directory', bad['error'])
        self.assertIsNone(bad['path'])

    def test_version_line_never_raises(self):
        real = vi.package_info
        vi.package_info = lambda name: 1 / 0
        try:
            self.assertEqual(vi.version_line('p'), 'p (version unknown: division by zero)')
        finally:
            vi.package_info = real

    def test_read_head_from_files(self):
        r = os.path.join(self.dir, 'repo')
        g = os.path.join(r, '.git')
        write(os.path.join(g, 'HEAD'), 'ref: refs/heads/main\n')
        write(os.path.join(g, 'refs', 'heads', 'main'), 'a' * 40 + '\n')
        self.assertEqual(vi.read_head_from_files(r), ('a' * 40, 'main'))
        os.remove(os.path.join(g, 'refs', 'heads', 'main'))
        write(os.path.join(g, 'packed-refs'), '# pack-refs with: peeled fully-peeled sorted\n%s refs/heads/main\n'
              % ('b' * 40))
        self.assertEqual(vi.read_head_from_files(r), ('b' * 40, 'main'))
        # linked worktree: .git is a file, refs live in the common dir
        wt = os.path.join(self.dir, 'wt')
        wtg = os.path.join(g, 'worktrees', 'wt')
        write(os.path.join(wt, '.git'), 'gitdir: %s\n' % wtg)
        write(os.path.join(wtg, 'HEAD'), 'ref: refs/heads/main\n')
        write(os.path.join(wtg, 'commondir'), '../..\n')
        self.assertEqual(vi.read_head_from_files(wt), ('b' * 40, 'main'))
        write(os.path.join(wtg, 'HEAD'), 'c' * 40 + '\n')                       # detached
        self.assertEqual(vi.read_head_from_files(wt), ('c' * 40, None))
        self.assertEqual(vi.find_repo(os.path.join(wt, 'a', 'b')), wt)

    def test_not_a_checkout(self):
        i = vi.repo_info(self.dir)
        self.assertEqual(i, dict.fromkeys(vi.GIT_FIELDS))

    def test_without_git_falls_back_to_files(self):
        r = os.path.join(self.dir, 'repo')
        write(os.path.join(r, '.git', 'HEAD'), 'ref: refs/heads/dev\n')
        write(os.path.join(r, '.git', 'refs', 'heads', 'dev'), 'd' * 40 + '\n')
        write(os.path.join(r, 'pkg', 'package.xml'), PACKAGE_XML % ('pkg', '0.1.0'))
        old = os.environ['PATH']
        os.environ['PATH'] = self.dir  # no git, no runuser
        try:
            i = vi.package_info('pkg', os.path.join(r, 'pkg'))
        finally:
            os.environ['PATH'] = old
        self.assertEqual((i['commit'], i['commit_short'], i['branch'], i['dirty']), ('d' * 40, 'ddddddd', 'dev', None))
        self.assertEqual(i['repo'], os.path.realpath(r))
        self.assertIn('command not found', i['error'])
        self.assertEqual(vi.describe('pkg', i), 'pkg 0.1.0 (ddddddd, dirty unknown, dev)')


@unittest.skipUnless(shutil.which('git'), 'git not installed')
class TestGit(unittest.TestCase):

    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix='vi_git_')
        self.addCleanup(shutil.rmtree, self.dir, True)
        self.repo = os.path.join(self.dir, 'repo')
        self.pkg = os.path.join(self.repo, 'pkg')
        write(os.path.join(self.pkg, 'package.xml'), PACKAGE_XML % ('pkg', '1.0.0'))
        self.git('init', '-q')
        self.git('checkout', '-q', '-b', 'main')
        self.git('add', '.')
        self.git('commit', '-q', '-m', 'one')

    def git(self, *args):
        return subprocess.run(['git', '-C', self.repo] + list(args), check=True, env=GIT_ENV,
                              stdout=subprocess.PIPE, universal_newlines=True).stdout.strip()

    def test_clean_dirty_tagged_detached(self):
        head = self.git('rev-parse', 'HEAD')
        short = self.git('rev-parse', '--short', 'HEAD')
        i = vi.package_info('pkg', self.pkg)
        self.assertEqual((i['version'], i['repo'], i['commit'], i['commit_short']),
                         ('1.0.0', os.path.realpath(self.repo), head, short))
        self.assertEqual((i['branch'], i['dirty'], i['describe'], i['error']), ('main', False, short, None))
        self.assertEqual((i['modified_files'], i['untracked_files']), ([], 0))
        self.assertEqual(vi.describe('pkg', i), 'pkg 1.0.0 (%s, main)' % short)
        self.assertEqual(vi.describe('pkg', i, short=True), 'pkg 1.0.0 (%s)' % short)

        # dirty: a tracked file changed (an untracked one alone is not dirty)
        write(os.path.join(self.repo, 'new.txt'), 'x')
        self.assertFalse(vi.package_info('pkg', self.pkg)['dirty'])
        write(os.path.join(self.pkg, 'package.xml'), PACKAGE_XML % ('pkg', '1.0.1'))
        i = vi.package_info('pkg', self.pkg)
        self.assertTrue(i['dirty'])
        self.assertEqual(i['describe'], short + '-dirty')
        self.assertEqual(i['modified_files'], [' M pkg/package.xml'])
        self.assertEqual(i['untracked_files'], 1)
        self.assertEqual(vi.describe('pkg', i), 'pkg 1.0.1 (%s-dirty, main)' % short)
        self.git('checkout', '-q', '--', '.')
        os.remove(os.path.join(self.repo, 'new.txt'))

        # tagged: describe names the tag, then the commits since it
        self.git('tag', 'v1.0.0')
        self.assertEqual(vi.package_info('pkg', self.pkg)['describe'], 'v1.0.0')
        write(os.path.join(self.repo, 'b.txt'), 'b')
        self.git('add', 'b.txt')
        self.git('commit', '-q', '-m', 'two')
        i = vi.package_info('pkg', self.pkg)
        self.assertEqual(i['describe'], 'v1.0.0-1-g%s' % i['commit_short'])

        # detached HEAD
        self.git('checkout', '-q', 'v1.0.0')
        i = vi.package_info('pkg', self.pkg)
        self.assertIsNone(i['branch'])
        self.assertEqual(vi.describe('pkg', i), 'pkg 1.0.0 (v1.0.0, detached)')

    @unittest.skipUnless(os.geteuid() == 0, 'needs root (the capture services run as root)')
    def test_repo_of_another_user_as_root(self):
        """Repos belong to administrator, the services run as root: git refuses
        "dubious ownership" unless it runs as the owner, and must leave no
        root-owned file in the repo."""
        head = self.git('rev-parse', 'HEAD')
        write(os.path.join(self.pkg, 'package.xml'), PACKAGE_XML % ('pkg', '1.0.1'))
        os.chmod(self.dir, 0o755)
        subprocess.run(['chown', '-R', 'nobody', self.repo], check=True)
        i = vi.package_info('pkg', self.pkg)
        self.assertEqual((i['commit'], i['dirty'], i['branch'], i['error']), (head, True, 'main', None), i)
        self.assertTrue(i['describe'].endswith('-dirty'))
        self.assertEqual(subprocess.run(['find', self.repo, '-user', 'root'], stdout=subprocess.PIPE,
                                        universal_newlines=True).stdout, '',
                         'git left root-owned files in the repo')


if __name__ == '__main__':
    unittest.main(verbosity=2)
