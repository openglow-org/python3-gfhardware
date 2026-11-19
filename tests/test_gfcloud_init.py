# Copyright 2026 514 LLC d/b/a OpenGlow
# Written by Scott Wiederhold
# https://community.openglow.org
# SPDX-License-Identifier:    MIT
"""gfcloud.init, the cloud client's init script, run from a copy that points
its token file, its forgectrl path and its sysfs tree into a scratch tree,
with curl and pkill stand-ins first on its PATH:

- the panel token reaches curl on its standard input, never its command
  line (every local account reads a process's command line in /proc);
- the stop writes the safing pair before it asks forgectrl (each stand-in
  notes what the pair read when it ran);
- a stop forgectrl carried out (200) ends the script there, exit 0, with
  no signal;
- a stop forgectrl refuses while forgectrl runs (409, or any other answer
  but 500) signals nothing, says forgectrl's answer and exits non-zero,
  the pair in;
- a stop forgectrl did not carry out (no answer, 500, or a token that
  cannot be read, when nothing is asked) signals the client, the pair in
  before the signal;
- with no forgectrl running, the stop ends the client by its whole command
  line from its start, never a bare substring, the pair in first; with no
  kernel module tree to write the pair to, it still signals, and its
  standard error is empty.
"""
import os
import shutil
import subprocess
import tempfile
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(os.path.dirname(HERE), 'forgefirm-app', 'gfcloud.init')
TOKEN = '0123456789abcdef' * 4


@unittest.skipUnless(shutil.which('pidof') and shutil.which('sh'), 'needs pidof and sh')
class GfcloudInitTests(unittest.TestCase):
    def setUp(self):
        self.t = tempfile.mkdtemp(prefix='gfcloud-init.')
        self.addCleanup(shutil.rmtree, self.t, ignore_errors=True)
        os.makedirs(os.path.join(self.t, 'bin'))
        with open(os.path.join(self.t, 'token'), 'w') as f:
            f.write(TOKEN + '\n')
        # Each stand-in notes what the safing pair read when it ran.
        self.stand_in('curl', 'printf "%%s\\n" "$@" > %(t)s/curl.argv\ncat > %(t)s/curl.stdin\n'
                      'echo "$(cat %(t)s/sys/cnc/stop) $(cat %(t)s/sys/cnc/laser_latch)" >> %(t)s/curl.saw\n'
                      'cat %(t)s/answer\n[ "$(cat %(t)s/answer)" != 000 ] || exit 7\n')
        self.stand_in('pkill', 'printf "%%s\\n" "$@" >> %(t)s/pkill.argv\n'
                      'echo "$(cat %(t)s/sys/cnc/stop) $(cat %(t)s/sys/cnc/laser_latch)" >> %(t)s/pkill.saw\n')
        os.makedirs(os.path.join(self.t, 'sys', 'cnc'))
        self.pair_off()
        with open(SCRIPT) as f:
            src = f.read()
        src = src.replace('TOKEN_FILE=/data/forgefirm/panel.token', 'TOKEN_FILE=%s/token' % self.t)
        src = src.replace('FORGECTRL=/usr/bin/forgectrl', 'FORGECTRL=%s/forgectrl' % self.t)
        src = src.replace('SYSFS=/sys/glowforge', 'SYSFS=%s/sys' % self.t)
        self.assertIn('TOKEN_FILE=%s/token' % self.t, src)
        self.assertIn('FORGECTRL=%s/forgectrl' % self.t, src)
        self.assertIn('SYSFS=%s/sys' % self.t, src)
        self.init = os.path.join(self.t, 'gfcloud.init')
        with open(self.init, 'w') as f:
            f.write(src)

    def pair_off(self):
        """The kernel's cnc/stop and cnc/laser_latch as files reading 0."""
        for name in ('stop', 'laser_latch'):
            with open(os.path.join(self.t, 'sys', 'cnc', name), 'w') as f:
                f.write('0\n')

    def stand_in(self, name, body):
        p = os.path.join(self.t, 'bin', name)
        with open(p, 'w') as f:
            f.write('#!/bin/sh\n' + body % {'t': self.t})
        os.chmod(p, 0o755)

    def forgectrl_runs(self):
        """A process whose executable is the script's forgectrl."""
        exe = os.path.join(self.t, 'forgectrl')
        shutil.copy(os.path.realpath(shutil.which('sh')), exe)
        p = subprocess.Popen([exe, '-c', 'while :; do sleep 1; done'])
        self.addCleanup(p.wait)
        self.addCleanup(p.kill)
        for _ in range(50):
            if subprocess.run(['pidof', 'forgectrl'], capture_output=True).returncode == 0:
                return
            time.sleep(0.05)

    def run_init(self, action, answer):
        with open(os.path.join(self.t, 'answer'), 'w') as f:
            f.write(answer)
        env = dict(os.environ, PATH='%s/bin:%s' % (self.t, os.environ.get('PATH', '')))
        return subprocess.run(['sh', self.init, action], capture_output=True, text=True, env=env, timeout=30)

    def read(self, name):
        try:
            with open(os.path.join(self.t, name)) as f:
                return f.read()
        except FileNotFoundError:
            return ''

    def test_the_panel_token_never_rides_curls_command_line(self):
        self.run_init('stop', '200')
        argv = self.read('curl.argv').splitlines()
        self.assertEqual(argv[-1], 'http://127.0.0.1:80/controller/stop', argv)
        self.assertFalse([a for a in argv if TOKEN in a], argv)
        self.assertIn('header = "X-ForgeFIRM-Token: %s"\n' % TOKEN, self.read('curl.stdin'))

    def test_a_stop_forgectrl_carried_out_ends_there(self):
        self.forgectrl_runs()
        p = self.run_init('stop', '200')
        self.assertEqual(p.returncode, 0)
        self.assertEqual(self.read('pkill.argv'), '')
        self.assertEqual(self.read('curl.saw'), '1 1\n')     # in before forgectrl was asked

    def test_a_refused_stop_with_forgectrl_running_signals_nothing_the_pair_in(self):
        self.forgectrl_runs()
        for answer in ('409', '403'):
            with self.subTest(answer=answer):
                self.pair_off()
                if os.path.exists(os.path.join(self.t, 'curl.saw')):
                    os.remove(os.path.join(self.t, 'curl.saw'))
                p = self.run_init('stop', answer)
                self.assertEqual(self.read('pkill.argv'), '')
                self.assertNotEqual(p.returncode, 0)
                self.assertIn(answer, p.stdout)
                self.assertEqual(self.read('curl.saw'), '1 1\n')     # in before forgectrl was asked

    def test_a_stop_forgectrl_did_not_carry_out_signals_after_the_pair(self):
        self.forgectrl_runs()
        token = os.path.join(self.t, 'token')
        for case in ('000', '500', 'no token'):
            with self.subTest(case=case):
                self.pair_off()
                for name in ('pkill.argv', 'pkill.saw', 'curl.saw'):
                    if os.path.exists(os.path.join(self.t, name)):
                        os.remove(os.path.join(self.t, name))
                if case == 'no token':
                    os.rename(token, token + '.away')
                self.run_init('stop', '200' if case == 'no token' else case)
                if case == 'no token':
                    os.rename(token + '.away', token)
                self.assertEqual(self.read('pkill.saw'), '1 1\n')
                self.assertEqual(self.read('curl.saw'), '' if case == 'no token' else '1 1\n')

    def test_with_no_forgectrl_the_stop_ends_the_client_by_its_whole_command_line(self):
        self.run_init('stop', '000')
        self.assertEqual(self.read('pkill.saw'), '1 1\n')    # the pair in before the signal
        argv = self.read('pkill.argv').splitlines()
        self.assertEqual(argv[:1], ['-f'], argv)
        pattern = argv[1] if len(argv) > 1 else ''
        import re
        self.assertTrue(re.search(pattern, '/usr/bin/python3 /usr/sbin/gfcloud.py'), pattern)
        self.assertFalse(re.search(pattern, 'vi /usr/sbin/gfcloud.py'), pattern)
        self.assertFalse(re.search(pattern, '/usr/bin/python3 /usr/sbin/gfcloud.py.bak'), pattern)
        # a shell running the client's line, as pkill -f reads it (the
        # arguments joined by spaces): the client's line is not its start
        self.assertFalse(re.search(pattern, 'sh -c /usr/bin/python3 /usr/sbin/gfcloud.py'), pattern)

    def test_with_no_kernel_module_tree_the_stop_still_signals_and_says_nothing_of_it(self):
        shutil.rmtree(os.path.join(self.t, 'sys'))
        os.remove(os.path.join(self.t, 'token'))        # curl's stand-in, which reads the pair, is not run
        p = self.run_init('stop', '000')
        self.assertEqual(self.read('pkill.argv').splitlines()[:1], ['-f'])
        self.assertEqual(p.stderr, '')


if __name__ == '__main__':
    unittest.main()
