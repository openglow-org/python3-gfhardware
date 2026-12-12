"""
Copyright 2026 514 LLC d/b/a OpenGlow
Written by Scott Wiederhold
https://community.openglow.org

SPDX-License-Identifier:    MIT

Host tests for gfhardware.leds, the real module against a temporary
directory: the head emitters are each written off whatever the writes
before them did.

Run:  python3 -m unittest tests.test_leds
"""
import errno
import os
import shutil
import sys
import tempfile
import types
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

# The package __init__ imports the machine and its hardware modules:
# register a bare package so gfhardware.leds loads on its own.
_pkg = types.ModuleType('gfhardware')
_pkg.__path__ = [os.path.join(ROOT, 'gfhardware')]
sys.modules['gfhardware'] = _pkg

from gfhardware import leds                     # noqa: E402


class HeadEmittersOffTests(unittest.TestCase):

    def test_every_emitter_is_written_off_when_one_write_fails(self):
        root = tempfile.mkdtemp(prefix='leds-head-')
        self.addCleanup(shutil.rmtree, root, True)
        self.addCleanup(setattr, leds, 'SYSFS_GF_BASE', leds.SYSFS_GF_BASE)
        leds.SYSFS_GF_BASE = root + os.sep
        os.mkdir(os.path.join(root, 'head'))
        for attr in ('uv_led', 'white_led'):
            with open(os.path.join(root, 'head', attr), 'w') as f:
                f.write('1023')
        # measure_laser is a directory: its write fails first.
        os.mkdir(os.path.join(root, 'head', 'measure_laser'))
        with self.assertRaises(OSError):
            leds.head_all_led_off()
        for attr in ('uv_led', 'white_led'):
            with open(os.path.join(root, 'head', attr)) as f:
                self.assertEqual(f.read(), '0', attr)

    def test_a_missing_head_reads_as_enoent(self):
        root = tempfile.mkdtemp(prefix='leds-head-')
        self.addCleanup(shutil.rmtree, root, True)
        self.addCleanup(setattr, leds, 'SYSFS_GF_BASE', leds.SYSFS_GF_BASE)
        leds.SYSFS_GF_BASE = root + os.sep      # no head/ directory at all
        with self.assertRaises(OSError) as cm:
            leds.head_all_led_off()
        self.assertEqual(cm.exception.errno, errno.ENOENT)

    def test_a_mixed_failure_names_the_first_that_is_not_enoent(self):
        def fails(code):
            def write(val):
                raise OSError(code, 'x')
            return write
        for name, code in (('set_head_mhs_laser', errno.ENOENT), ('set_head_uv_led', errno.EIO),
                           ('set_head_white_led', errno.EBUSY)):
            self.addCleanup(setattr, leds, name, getattr(leds, name))
            setattr(leds, name, fails(code))
        with self.assertRaises(OSError) as cm:
            leds.head_all_led_off()
        self.assertEqual(cm.exception.errno, errno.EIO)


if __name__ == '__main__':
    unittest.main()
