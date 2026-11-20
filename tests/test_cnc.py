"""
Copyright 2026 514 LLC d/b/a OpenGlow
Written by Scott Wiederhold
https://community.openglow.org

SPDX-License-Identifier:    MIT

Host tests for the kernel wrapper, the lens axis and the client's two
emergency thermal writes, run for real against a temporary directory that
stands in for the module's sysfs tree (the run-loop suite fakes them all):

  - an unreadable or unknown kernel state reads as UNKNOWN, never as a fault
  - streaming reads live only on a 1
  - the position counters are signed, and a backtrack keeps its sign
  - under the broker the reset leaves the rail alone
  - the verdict-loss fallback writes the heater off and the run airflow
  - the lens sweep is bounded, and the lens mode is encoded and checked

Run:  python3 -m unittest tests.test_cnc
"""
import os
import struct
import sys
import tempfile
import types
from unittest import mock
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

# The package __init__ imports the machine and its hardware modules:
# register a bare package so the modules under test load on their own.
_pkg = types.ModuleType('gfhardware')
_pkg.__path__ = [os.path.join(ROOT, 'gfhardware')]
sys.modules['gfhardware'] = _pkg

from gfhardware._common import Dir, MachineState    # noqa: E402
from gfhardware import cnc as cnc_mod                # noqa: E402
from gfhardware import cooling as cooling_mod        # noqa: E402
from gfhardware import coolsvc as coolsvc_mod        # noqa: E402
from gfhardware import z_axis as z_mod               # noqa: E402

cnc = cnc_mod.cnc


class SysfsCase(unittest.TestCase):
    """A scratch sysfs tree every module under test writes into."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.base = self.tmp.name + os.sep
        for sub in ('cnc', 'head', 'pic', 'thermal'):
            os.mkdir(self.base + sub)
        for mod in (cnc_mod, cooling_mod, coolsvc_mod, z_mod):
            self.addCleanup(setattr, mod, 'SYSFS_GF_BASE', mod.SYSFS_GF_BASE)
            mod.SYSFS_GF_BASE = self.base

    def put(self, attr, data):
        with open(self.base + attr, 'wb' if isinstance(data, bytes) else 'w') as f:
            f.write(data)

    def got(self, attr):
        with open(self.base + attr) as f:
            return f.read()


class KernelWrapperTests(SysfsCase):

    def test_a_state_that_cannot_be_read_or_is_not_known_is_its_own_state(self):
        # Never a fault, which a caller takes for a kernel that has stopped.
        self.assertIs(cnc.state, MachineState.UNKNOWN)             # no file
        self.put('cnc/state', 'warming')
        self.assertIs(cnc.state, MachineState.UNKNOWN)
        for word, state in (('disabled', MachineState.DISABLED), ('idle', MachineState.IDLE),
                            ('running', MachineState.RUNNING), ('fault', MachineState.FAULT),
                            ('underrun', MachineState.UNDERRUN)):
            self.put('cnc/state', word)
            self.assertIs(cnc.state, state, word)

    def test_streaming_reads_live_only_on_a_1(self):
        for text, live in (('', False), ('0', False), ('2', False), ('1', True), ('1\n', True)):
            self.put('cnc/streaming', text)
            self.assertIs(cnc.streaming, live, repr(text))

    def test_the_position_counters_are_signed(self):
        # A park from a negative position must not read four billion steps.
        self.put('cnc/x_mode', '8')
        self.put('cnc/y_mode', '8')
        self.put('cnc/position', struct.pack('<iiiII', -5, -7, -2, 10, 20))
        pos = cnc.position
        self.assertEqual((pos.x.steps, pos.y.steps, pos.z.steps), (-5, -7, -2))

    def test_the_latch_is_written_before_its_log_line(self):
        # A log line that raises (a signal handler's, inside a write the
        # main thread was making) still leaves the lock written.
        with mock.patch.object(cnc_mod.logger, 'info', side_effect=RuntimeError('the log')):
            with self.assertRaises(RuntimeError):
                cnc.laser_latch(1)
        self.assertEqual(self.got('cnc/laser_latch'), '1')

    def test_a_backtrack_keeps_its_sign(self):
        cnc.resume(-5)
        self.assertEqual(self.got('cnc/resume'), '-5')

    def test_under_the_broker_the_reset_leaves_the_rail_alone(self):
        # forgectrl holds the device and the rail; a disable here would
        # bounce the 40 V rail off and on.
        dev = tempfile.TemporaryFile()
        self.addCleanup(dev.close)
        self.addCleanup(setattr, cnc_mod, 'PULS_DEVICE', cnc_mod.PULS_DEVICE)
        cnc_mod.PULS_DEVICE = self.base + 'pulse'
        self.put('pulse', '')
        for fd, disables in ((str(dev.fileno()), False), (None, True)):
            if os.path.exists(self.base + 'cnc/disable'):
                os.unlink(self.base + 'cnc/disable')
            env = dict(os.environ)
            env.pop('GF_PULSE_FD', None)
            if fd is not None:
                env['GF_PULSE_FD'] = fd
            with mock.patch.dict(os.environ, env, clear=True):
                cnc.reset()
            self.assertIs(os.path.exists(self.base + 'cnc/disable'), disables, fd)


class ThermalFallbackTests(SysfsCase):

    def test_a_lost_verdict_turns_the_heater_off_and_runs_the_airflow(self):
        cooling_mod.WaterPump.heater_off()
        coolsvc_mod.CoolingService.fallback_airflow()
        self.assertEqual(self.got('thermal/heater_pwm'), '0')
        # The run airflow: air assist, exhaust and intake at their run duties.
        self.assertEqual(self.got('head/air_assist_pwm'), '1023')
        self.assertEqual(self.got('thermal/exhaust_pwm'), '65535')
        self.assertEqual(self.got('thermal/intake_pwm'), '43278')


class LensAxisTests(SysfsCase):

    def setUp(self):
        SysfsCase.setUp(self)
        self.addCleanup(setattr, z_mod, 'sleep', z_mod.sleep)
        z_mod.sleep = lambda s: None

    def test_a_hall_sensor_that_never_answers_ends_the_sweep(self):
        steps = []
        real_write = z_mod.write_file

        def write(attr, val, binary=False):
            if attr.endswith('cnc/z_step'):
                steps.append(val)
                if len(steps) > 5 * z_mod.ZAxis.MAX_HOME_STEPS:
                    raise AssertionError('the sweep is not bounded')
            return real_write(attr, val, binary)
        self.addCleanup(setattr, z_mod, 'write_file', real_write)
        z_mod.write_file = write
        self.put('head/hall_sensor', '1')                   # never home
        with self.assertRaises(RuntimeError):
            z_mod.ZAxis._step_until(True)
        self.assertEqual(len(steps), z_mod.ZAxis.MAX_HOME_STEPS)
        self.assertEqual(set(steps), {str(Dir.Pos.value)})

    def test_the_lens_mode_is_full_or_half_step_only(self):
        z_mod.ZAxis.set_mode(1)
        self.assertEqual(self.got('head/z_mode'), '0')      # full step
        z_mod.ZAxis.set_mode(2)
        self.assertEqual(self.got('head/z_mode'), '1')      # half step
        for bad in (0, 3):
            with self.assertRaises(ValueError):
                z_mod.ZAxis.set_mode(bad)
        self.assertEqual(self.got('head/z_mode'), '1')


if __name__ == '__main__':
    unittest.main()
