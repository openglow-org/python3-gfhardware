"""
Copyright 2026 514 LLC d/b/a OpenGlow
Written by Scott Wiederhold
https://community.openglow.org

SPDX-License-Identifier:    MIT

Host tests for the camera privacy gate in gfhardware: neither camera
captures unless the lid is closed.

This is the second enforcement point. forgectrl gates the path the cloud
clients take, but the direct V4L2 grab (the capture utility) never goes
through it at all -- so gfhardware.cam.capture() has to refuse on its own,
and refuse before it configures the pipeline or touches the lamp.

Three things are proven here:
  * capture() refuses with the lid open, and nothing is touched when it does
  * a lid that opens around the frame discards the frame
  * switches.lid_closed() fails CLOSED - an unreadable lid reads as open

Run:  PYTHONPATH=. python3 -m unittest tests.test_cam_lid_gate
"""
import os
import sys
import tempfile
import types
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

# gfhardware/__init__ pulls in the whole hardware stack (compiled
# extensions included), so register a bare package and stub the two
# extensions these modules import at load time.
_pkg = types.ModuleType('gfhardware')
_pkg.__path__ = [os.path.join(ROOT, 'gfhardware')]
sys.modules['gfhardware'] = _pkg

_cam_ext = types.ModuleType('gfhardware._cam')
_cam_ext.grab = lambda *a, **kw: b'\xff\xd8not-a-real-jpeg\xff\xd9'
sys.modules['gfhardware._cam'] = _cam_ext

_evdev = types.ModuleType('gfhardware.input.evdev')
_input = types.ModuleType('gfhardware.input')
_input.__path__ = [os.path.join(ROOT, 'gfhardware', 'input')]
_input.evdev = _evdev
sys.modules['gfhardware.input'] = _input
sys.modules['gfhardware.input.evdev'] = _evdev

from gfhardware._common import InputSwitch                     # noqa: E402
from gfhardware import switches as switches_mod                # noqa: E402
from gfhardware import cam as cam_mod                          # noqa: E402


class CaptureGateTest(unittest.TestCase):
    """capture() must refuse with the lid open, and leave the machine alone."""

    def setUp(self):
        self.touched = []
        self.lid = True

        # Every side effect capture() can have, recorded rather than done.
        self._orig = {}
        for name, rec in (
            ('_media_ctl', lambda *a: self.touched.append(('media-ctl',) + a) or ''),
            ('_v4l2_ctl', lambda *a: self.touched.append(('v4l2-ctl',) + a)),
            ('write_attr', lambda *a: self.touched.append(('write_attr',) + a)),
            # The lamp's level before the capture: what it is put back to.
            ('read_file', lambda *a: self.touched.append(('read_file',) + a) or '200'),
            ('grab', lambda *a: self.touched.append(('grab',) + a) or b'\xff\xd8\xff\xd9'),
        ):
            self._orig[name] = getattr(cam_mod, name)
            setattr(cam_mod, name, rec)
        self._orig['lid_closed'] = cam_mod.lid_closed
        cam_mod.lid_closed = lambda *a, **kw: self.lid

    def tearDown(self):
        for name, fn in self._orig.items():
            setattr(cam_mod, name, fn)

    def test_refuses_with_lid_open(self):
        # The refusal is a PermissionError, which the cloud client tells
        # apart from a hardware failure, and it comes before anything is
        # touched: the lamp (write_attr) included.
        self.lid = False
        for cam_sel in (cam_mod.GFCAM_LID, cam_mod.GFCAM_HEAD):
            self.touched.clear()
            with self.assertRaises(cam_mod.LidOpen) as cm:
                cam_mod.capture(cam_sel)
            self.assertIsInstance(cm.exception, PermissionError)
            self.assertEqual(self.touched, [],
                             'a refused capture touched the machine: %r' % self.touched)

    def test_captures_with_lid_closed(self):
        self.lid = True
        # The pipeline configuration resolves entity names from media-ctl
        # output; stub the two lookups capture() makes of it.
        def media_ctl(*args):
            self.touched.append(('media-ctl',) + args)
            if args and args[0] == '-p':
                return ('entity 1: ov5648 0-0036 (1 pad, 1 link)\n'
                        'entity 2: ov5648 3-0036 (1 pad, 1 link)\n')
            return '/dev/video0'
        cam_mod._media_ctl = media_ctl

        out = cam_mod.capture(cam_mod.GFCAM_LID)
        self.assertTrue(out.startswith(b'\xff\xd8'))
        kinds = [t[0] for t in self.touched]
        self.assertIn('grab', kinds, 'a permitted capture never reached the grabber')
        self.assertIn('v4l2-ctl', kinds, 'the sensor was never configured')
        # The lid lamp goes through its trigger's target, and is put back.
        lamp = [t for t in self.touched if t[0] == 'write_attr']
        self.assertEqual(lamp, [('write_attr', '/sys/class/leds/lid_led/target', 132),
                                ('write_attr', '/sys/class/leds/lid_led/target', 200)])

    def test_a_lid_opened_around_the_frame_discards_it(self):
        def media_ctl(*args):
            if args and args[0] == '-p':
                return 'entity 1: ov5648 0-0036 (1 pad, 1 link)\n'
            return '/dev/video0'
        cam_mod._media_ctl = media_ctl
        self._orig['_SETTLE_S'] = cam_mod._SETTLE_S
        cam_mod._SETTLE_S = 0
        for opens in ('before the frame', 'during the frame'):
            reads = []

            def lid(*a, **kw):
                reads.append(1)
                # the up-front read, then the one before the frame, then after
                return len(reads) < (2 if opens == 'before the frame' else 3)
            cam_mod.lid_closed = lid
            self.touched.clear()
            with self.assertRaises(cam_mod.LidOpen, msg=opens):
                cam_mod.capture(cam_mod.GFCAM_LID)
            writes = [t for t in self.touched if t[0] == 'write_attr']
            self.assertEqual(writes[-1][2], 200, opens)        # the lamp put back


class LidClosedFailsClosedTest(unittest.TestCase):
    """switches.lid_closed() reports closed only on a positive read."""

    def setUp(self):
        self.tmp = tempfile.NamedTemporaryFile(delete=False)
        self.tmp.write(b'not an evdev node')
        self.tmp.close()
        # The machine's switch device names itself after the device tree's node.
        _evdev.ioctl_EVIOCGNAME = lambda fd: 'switches'

    def tearDown(self):
        os.unlink(self.tmp.name)

    def _with_bits(self, fn):
        _evdev.ioctl_EVIOCG_bits = fn
        return switches_mod.lid_closed(self.tmp.name)

    def test_closed_when_doors_bit_set(self):
        self.assertTrue(self._with_bits(
            lambda fd, evtype: [InputSwitch.SW_DOORS.value]))

    def test_open_when_doors_bit_clear(self):
        # Both individual door switches set but not the series combination:
        # SW_DOORS is the signal the safety chain uses and the only one the
        # gate trusts.
        self.assertFalse(self._with_bits(
            lambda fd, evtype: [InputSwitch.SW_DOOR1.value,
                                InputSwitch.SW_DOOR2.value]))

    def test_open_when_read_fails(self):
        def boom(fd, evtype):
            raise OSError(5, 'EIO')
        self.assertFalse(self._with_bits(boom))

    def test_open_when_the_device_is_not_the_switches(self):
        # Another input device enumerated at the path: its EV_SW codes are
        # never read as the machine's, whatever they say.
        _evdev.ioctl_EVIOCGNAME = lambda fd: 'gpio-keys-polled'
        self.assertFalse(self._with_bits(lambda fd, evtype: [InputSwitch.SW_DOORS.value]))

    def test_open_when_the_device_name_cannot_be_read(self):
        # A device that will not say its name is not known to be the
        # switches: its codes are not read either.
        def no_name(fd):
            raise OSError(5, 'EIO')
        _evdev.ioctl_EVIOCGNAME = no_name
        self.assertFalse(self._with_bits(lambda fd, evtype: [InputSwitch.SW_DOORS.value]))

    def test_open_when_device_missing(self):
        _evdev.ioctl_EVIOCG_bits = lambda fd, evtype: [InputSwitch.SW_DOORS.value]
        self.assertFalse(switches_mod.lid_closed(self.tmp.name + '-missing'))


class SwitchReaderTests(unittest.TestCase):
    """The thread that carries the lid and the button to the cloud client."""

    def test_an_unknown_code_does_not_end_the_reader(self):
        button = InputSwitch.SW_BUTTON.value
        _evdev.device_read_many = lambda fd: [(0, 0, 5, button, 1), (0, 0, 5, 99, 1),
                                              (0, 0, 5, button, 0)]
        dev = switches_mod.InputDevice.__new__(switches_mod.InputDevice)
        dev.fd = -1
        try:
            got = [(e.code, e.val) for e in dev.read()]
        except ValueError as e:
            self.fail('an unknown code ended the reader: %s' % e)
        self.assertEqual(got, [(InputSwitch.SW_BUTTON, True), (InputSwitch.SW_BUTTON, False)])

    def test_the_switch_thread_survives_an_exception(self):
        # A read that raises once: the thread reads again, and the press
        # after it still reaches the handler.
        mon = switches_mod.SwitchMonitor.__new__(switches_mod.SwitchMonitor)
        switches_mod.Thread.__init__(mon, daemon=True)
        mon.stop = False
        press = switches_mod.SwitchEvent(0, 0, 5, InputSwitch.SW_BUTTON, True)
        calls = []

        class Dev:
            def read_loop(self):
                calls.append(1)
                if len(calls) == 1:
                    raise OSError(5, 'EIO')
                yield press
        mon._input_dev = Dev()
        seen = []

        def handler(event):
            seen.append(event)
            mon.stop = True
        mon._event_handler = handler
        saved = switches_mod.sleep
        switches_mod.sleep = lambda s: None
        try:
            mon.run()
        finally:
            switches_mod.sleep = saved
        self.assertEqual(seen, [press])


if __name__ == '__main__':
    unittest.main()
