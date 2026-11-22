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
  - a command is one write, a refused one included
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

    def test_a_refused_command_is_one_write(self):
        # The kernel counts a refused stop as a request: the command is
        # written once, and a refusal is not written again at the close.
        cnc.stop()
        self.assertEqual(self.got('cnc/stop'), '1')
        real_write = os.write
        calls = []

        def refuse(fd, data):
            calls.append(data)
            raise PermissionError(1, 'EPERM')
        with mock.patch.object(cnc_mod.os, 'write', refuse):
            with self.assertRaises(PermissionError):
                cnc.stop()
        self.assertIs(os.write, real_write)
        self.assertEqual(calls, [b'1'])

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

    def test_the_reset_writes_its_own_tick_ramp_and_hold_currents(self):
        # Nothing the GRBL controller left (its x32 tick, its 500000 Hz/s
        # ramp, its currents) reaches a cloud job: the start writes the
        # kernel's default ramp and the factory's hold currents, X 33 and
        # Y 5 on their own DAC scales.
        for attr, left in (('cnc/step_freq', '112640'), ('cnc/ramp_rate', '500000'),
                           ('pic/x_step_current', '135'), ('pic/y_step_current', '22')):
            self.put(attr, left)
        dev = tempfile.TemporaryFile()
        self.addCleanup(dev.close)
        with mock.patch.dict(os.environ, {'GF_PULSE_FD': str(dev.fileno())}):
            cnc.reset()
        self.assertEqual([self.got(a) for a in ('cnc/step_freq', 'cnc/ramp_rate',
                                                'pic/x_step_current', 'pic/y_step_current')],
                         ['10000', '125000', '33', '5'])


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

    def _steps(self):
        """Every lens step written, in order."""
        steps = []
        real_write = z_mod.write_file

        def write(attr, val, binary=False):
            if attr.endswith('cnc/z_step'):
                steps.append(val)
                if len(steps) > 500:
                    raise AssertionError('the sweep is not bounded')
            return real_write(attr, val, binary)
        self.addCleanup(setattr, z_mod, 'write_file', real_write)
        z_mod.write_file = write
        return steps

    def test_a_dead_hall_sensor_ends_the_reference_at_its_bound_and_rests(self):
        # Every head's legs are bounded alike: the 36-half-step travel plus
        # 14 half-steps of slack, 25 full steps. A sensor that never reads
        # home is stepped up to the bound, one stuck at home down to it; the
        # driver rests at its hold current in half-step mode either way.
        for hall, way in (('1', Dir.Pos), ('0', Dir.Neg)):
            with self.subTest(hall=hall):
                steps = self._steps()
                self.put('head/hall_sensor', hall)
                with self.assertRaises(RuntimeError):
                    z_mod.ZAxis.home()
                self.assertEqual(steps, [str(way.value)] * 25)
                self.assertEqual((self.got('head/z_current'), self.got('head/z_mode')), ('1', '1'))

    def test_a_healthy_reference_is_one_leg_down_and_one_up_to_the_edge(self):
        # A model lens over the edge (0), whose sensor lets go a step under
        # the edge going down: down until it lets go, then up until it trips
        # (two): the lens ends on the edge, and nothing more is stepped. From
        # two full steps over the edge the leg down is four steps; from 23
        # over it, a lens resting at the top of the travel, it is 25, the
        # bound itself, and the sensor read after that last step ends the
        # leg. Every step is taken in full-step mode at the drive current
        # ('0' and '0'): the bound counts full steps.
        for start, down_steps in ((2, 4), (23, 25)):
            with self.subTest(start=start):
                steps = self._steps()
                counting = z_mod.write_file
                at = [start]
                posture = set()

                def write(attr, val, binary=False, at=at, counting=counting, posture=posture):
                    if attr.endswith('cnc/z_step'):
                        at[0] += 1 if val == str(Dir.Pos.value) else -1
                        posture.add((self.got('head/z_mode'), self.got('head/z_current')))
                    counting(attr, val, binary)
                z_mod.write_file = write

                def hall(attr, binary=False, at=at, steps=steps):
                    down = steps[-1:] == [str(Dir.Neg.value)]
                    return '0' if at[0] >= 0 or (down and at[0] == -1) else '1'
                self.addCleanup(setattr, z_mod, 'read_file', z_mod.read_file)
                z_mod.read_file = hall
                z_mod.ZAxis.home()
                self.assertEqual(steps, [str(Dir.Neg.value)] * down_steps + [str(Dir.Pos.value)] * 2)
                self.assertEqual(at[0], 0)
                self.assertEqual(posture, {('0', '0')})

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
