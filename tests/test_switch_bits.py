"""
Copyright 2026 514 LLC d/b/a OpenGlow
Written by Scott Wiederhold
https://community.openglow.org

SPDX-License-Identifier:    MIT

Host test for the cloud client's switch bits. InputSwitch's values are the
EV_SW codes the switch reader looks up, and they are the device tree's map
(the forgectrl switch table on the docs site): the button bit 2, the series
lid chain bit 3, the HV_ENABLE readback bit 4, the remote-interlock loop
bit 5. Machine._enclosure_open() reads them with their sense: the lid chain
active is the lid closed, the interlock bit active is the loop open, and
the HV_ENABLE readback opens nothing. A renumbered or inverted bit fails
here. This is the agreement of the bit numbers, not a physical read. A
switch device that is gone ends the client (its own SIGTERM) instead of a
read loop retried for ever. And a level read keeps an edge the reader has
not read yet.

Run:  PYTHONPATH=.:../Glowforge-Utilities python3 -m unittest tests.test_switch_bits
"""
import os
import sys
import tempfile
import types
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(os.path.dirname(ROOT), 'Glowforge-Utilities'))
os.environ['GFHOME_CONF'] = os.path.join(tempfile.gettempdir(), 'no-such-forgefirm.conf')

# gfhardware/__init__ pulls in the whole hardware stack, so register a bare
# package and stub the two compiled extensions the machine's imports load.
_pkg = types.ModuleType('gfhardware')
_pkg.__path__ = [os.path.join(ROOT, 'gfhardware')]
sys.modules['gfhardware'] = _pkg

_cam_ext = types.ModuleType('gfhardware._cam')
_cam_ext.grab = lambda *a, **kw: b''
sys.modules['gfhardware._cam'] = _cam_ext

_evdev = types.ModuleType('gfhardware.input.evdev')
_input = types.ModuleType('gfhardware.input')
_input.__path__ = [os.path.join(ROOT, 'gfhardware', 'input')]
_input.evdev = _evdev
sys.modules['gfhardware.input'] = _input
sys.modules['gfhardware.input.evdev'] = _evdev

from gfhardware._common import InputSwitch                     # noqa: E402
from gfhardware.machine import Machine                         # noqa: E402


def _switches(doors, interlock, hv_enable=False):
    states = {sw: False for sw in InputSwitch}
    states[InputSwitch.SW_DOORS] = doors
    states[InputSwitch.SW_INTERLOCK] = interlock
    states[InputSwitch.SW_HV_ENABLE] = hv_enable
    return states


class SwitchBitsTest(unittest.TestCase):

    def test_the_bits_are_the_device_trees(self):
        self.assertEqual((InputSwitch.SW_BUTTON, InputSwitch.SW_DOORS, InputSwitch.SW_HV_ENABLE,
                          InputSwitch.SW_INTERLOCK), (2, 3, 4, 5))

    def test_the_enclosure_reads_them_with_their_sense(self):
        self.assertEqual(Machine._enclosure_open(_switches(doors=False, interlock=False)), 'lid opened')
        self.assertEqual(Machine._enclosure_open(_switches(doors=True, interlock=True)), 'interlock opened')
        self.assertIsNone(Machine._enclosure_open(_switches(doors=True, interlock=False)))
        self.assertIsNone(Machine._enclosure_open(_switches(doors=True, interlock=False, hv_enable=True)),
                          'the HV_ENABLE readback is not an enclosure open')


class SwitchDeviceGoneTest(unittest.TestCase):
    """A switch device that is gone never reads again: the reader ends the
    client with its own SIGTERM rather than retry the dead descriptor."""

    def test_a_device_that_is_gone_ends_the_client(self):
        import errno
        import signal
        import threading
        from unittest import mock
        from gfhardware import switches

        for code in (errno.ENODEV, errno.EBADF):
            with self.subTest(errno=errno.errorcode[code]):
                class _Gone:
                    def read_loop(self):
                        raise OSError(code, 'gone')
                        yield               # a generator, as the device's is

                mon = switches.SwitchMonitor.__new__(switches.SwitchMonitor)
                threading.Thread.__init__(mon, daemon=True)
                mon._input_dev = _Gone()
                mon.stop = False
                mon._event_handler = lambda e: None
                sent = []
                with mock.patch.object(switches.os, 'kill', lambda pid, sig: sent.append(sig)), \
                        mock.patch.object(switches, 'sleep', lambda s: None):
                    mon.start()
                    mon.join(timeout=3)
                    ended = not mon.is_alive()
                    mon.stop = True
                    mon.join(timeout=3)
                self.assertTrue(ended)
                self.assertEqual(sent, [signal.SIGTERM])


class SwitchLevelReadTest(unittest.TestCase):
    """A level read keeps the edges the reader has not read yet. The kernel
    drops the EV_SW events queued on the descriptor a level read (EVIOCGSW)
    is made on (drivers/input/evdev.c: evdev_handle_get_val calls
    __evdev_flush_queue); the fake device here does the same, per
    descriptor."""

    def test_a_level_read_between_an_edge_and_its_read_keeps_the_edge(self):
        from unittest import mock
        from gfhardware import switches

        queues = {}
        active = set()

        def name(fd):
            queues[fd] = []
            return switches.SWITCH_DEVICE_NAME

        def bits(fd, ev_type):
            queues[fd] = [e for e in queues[fd] if e[2] != ev_type]
            return sorted(active)

        def read_many(fd):
            got, queues[fd] = queues[fd], []
            return got

        def edge(code, val):
            (active.add if val else active.discard)(code)
            for q in queues.values():
                q.extend([(1, 0, 5, code, val), (1, 0, 0, 0, 0)])

        with tempfile.NamedTemporaryFile() as dev, \
                mock.patch.multiple(switches.evdev, create=True, ioctl_EVIOCGNAME=name,
                                    ioctl_EVIOCG_bits=bits, device_read_many=read_many):
            active.add(InputSwitch.SW_DOORS.value)             # the lid closed
            mon = switches.SwitchMonitor(dev.name, lambda e: None)
            # a press, and the lid opening
            for code, val in ((InputSwitch.SW_BUTTON, 1), (InputSwitch.SW_DOORS, 0)):
                with self.subTest(code.name):
                    edge(code.value, val)
                    self.assertEqual(mon.all_switches()[code], bool(val))
                    seen = [(e.code, e.val) for e in mon._input_dev.read() if e.type == 5]
                    self.assertEqual(seen, [(code, bool(val))])


if __name__ == '__main__':
    unittest.main()
