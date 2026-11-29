"""
Copyright 2026 514 LLC d/b/a OpenGlow
Written by Scott Wiederhold
https://community.openglow.org

SPDX-License-Identifier:    MIT

Host tests for the pulse feeder: a print can be several times longer than
the kernel ring, so the ring is a window onto the job rather than the place
the job lives. These drive the feeder against a fake ring that refuses with
-ENOMEM when full and drains on demand, which is the only behavior of the
device the feeder depends on.

The feeder also makes the one check on a job's bytes on their way to the
ring: a stream must carry a laser power byte before its first FIRE byte.
The kernel resets the duty to zero at every plain run start, so a stream
that fires first would play its first pulses at zero duty, not at the
power the job meant. The check runs
chunk by chunk as the bytes are read, so the offending byte never reaches
the ring: before the run the job is refused; past the primed window the
feed stops and the run ends on a starved ring.

Run:  PYTHONPATH=.:../Glowforge-Utilities python3 -m unittest tests.test_feeder
"""
import errno
import os
import sys
import threading
import time
import types
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(os.path.dirname(ROOT), 'Glowforge-Utilities'))

# The package __init__ imports the machine and its hardware modules; register
# a bare package and a fake kernel wrapper first, then import the feeder.
_pkg = types.ModuleType('gfhardware')
_pkg.__path__ = [os.path.join(ROOT, 'gfhardware')]
sys.modules['gfhardware'] = _pkg


class FakeCNC:
    def __init__(self):
        self.streaming_writes = []
        self.fail_with = None           # the write raises this
        self.readback = None            # what the device reads, when not the write

    def set_streaming(self, val):
        if self.fail_with is not None:
            raise self.fail_with
        self.streaming_writes.append(int(val))

    @property
    def streaming(self):
        if self.readback is not None:
            return self.readback
        return bool(self.streaming_writes and self.streaming_writes[-1])


_cnc_mod = types.ModuleType('gfhardware.cnc')
_cnc_mod.cnc = FakeCNC()
sys.modules['gfhardware.cnc'] = _cnc_mod

from gfutilities.puls import decode_all_steps                    # noqa: E402
from gfutilities.puls.source import PulseSource                  # noqa: E402
import gfhardware.feeder as feeder_mod                           # noqa: E402
from gfhardware.feeder import PulseBodyError, PulseFeeder        # noqa: E402

CNC = _cnc_mod.cnc


# A stream carries a power byte before its first FIRE byte, as every one the
# service sends does; the feeder refuses one that does not.
POWERED = b'\x80'
# A step byte, and the step byte's FIRE bit (bit 4; bit 7 set is a power
# level instead).
STEP = b'\x01'
FIRE = b'\x10'


def _puls(payload: bytes) -> bytes:
    fields = (b'STfr' + (10000).to_bytes(4, 'little')
              + b'MCsn' + (0).to_bytes(4, 'little')
              + b'PDfm' + (0).to_bytes(4, 'little'))
    return b'\x80GF1' + (8 + len(fields)).to_bytes(4, 'little') + fields + payload


class FakeRing:
    """The pulse device: accepts writes until the ring is full, then refuses
    with -ENOMEM until something drains it. Keeps every byte it accepted, in
    order, so the job can be checked against what was sent."""

    def __init__(self, capacity):
        self.capacity = capacity
        self.accepted = bytearray()
        self.in_ring = 0
        self.fail_with = None

    def write(self, chunk):
        if self.fail_with is not None:
            raise self.fail_with
        if self.in_ring + len(chunk) > self.capacity:
            raise OSError(errno.ENOMEM, 'Cannot allocate memory')
        self.in_ring += len(chunk)
        self.accepted += chunk

    def drain(self, count):
        self.in_ring = max(0, self.in_ring - count)


class _Declaring:
    """A job source that says how long it is, right or wrong."""

    def __init__(self, data: bytes, program_size):
        self._data = data
        self._at = 0
        self.program_size = program_size

    def read(self, count: int) -> bytes:
        out = self._data[self._at:self._at + count]
        self._at += len(out)
        return out


def _wait(pred, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(0.005)
    return False


class FeederTest(unittest.TestCase):
    def setUp(self):
        CNC.__init__()

    def _feeder(self, payload, capacity, chunk=1024):
        source = PulseSource(_puls(payload))
        ring = FakeRing(capacity)
        return PulseFeeder(source, ring, chunk=chunk, retry_s=0.01), ring

    # -- the ordinary job ------------------------------------------------
    def test_job_that_fits_is_enqueued_whole_and_is_not_a_live_feed(self):
        payload = POWERED + bytes(range(256)) * 20       # 5121 bytes
        feeder, ring = self._feeder(payload, capacity=1 << 20)
        feeder.start()
        self.assertTrue(feeder.wait_primed(timeout=5))
        self.assertTrue(_wait(lambda: feeder.finished))
        feeder.stop()
        self.assertEqual(bytes(ring.accepted), payload)
        self.assertEqual(feeder.written, len(payload))
        self.assertEqual(feeder.job_total, feeder.written)
        # Never declared live: end-of-data means the job finished, which is
        # exactly the behavior a job that fits has always had.
        self.assertFalse(feeder.streaming)
        self.assertEqual(CNC.streaming_writes, [])

    # -- the job that outruns the ring -----------------------------------
    def test_job_longer_than_the_ring_is_fed_as_it_plays(self):
        payload = POWERED + bytes(range(256)) * 400      # 102401 bytes
        capacity = 8192                                  # ring holds 8 KB
        feeder, ring = self._feeder(payload, capacity, chunk=1024)
        feeder.start()

        # Priming stops at a full ring, with the job far from finished, and
        # sitting against it is not an error. The job's length is known
        # already: what a progress report divides by from the first frame.
        self.assertTrue(feeder.wait_primed(timeout=5))
        time.sleep(0.1)
        self.assertIsNone(feeder.error)
        self.assertFalse(feeder.finished)
        self.assertEqual(feeder.written, capacity)
        self.assertEqual(feeder.job_total, len(payload))

        feeder.declare_live_feed()
        self.assertEqual(CNC.streaming_writes, [1])

        # A drained window topped up, with bytes left, is not the job's end.
        ring.drain(4096)
        self.assertTrue(_wait(lambda: feeder.written > capacity))
        self.assertFalse(feeder.finished)

        # Play it: every time the ring drains, the feeder tops it up.
        deadline = time.monotonic() + 20
        while not feeder.finished and time.monotonic() < deadline:
            ring.drain(4096)
            time.sleep(0.005)
        self.assertTrue(feeder.finished, 'feeder never finished the job')

        # The whole job arrived, in order, and the device was told the feed
        # is over only after the last bytes were in.
        self.assertEqual(bytes(ring.accepted), payload)
        self.assertEqual(feeder.written, len(payload))
        self.assertEqual(CNC.streaming_writes, [1, 0])
        feeder.stop()

    def test_a_device_that_will_not_leave_live_feed_fails_the_feed(self):
        # Its own end would read as a starved ring: the feed's error, and
        # the job is not finished.
        payload = POWERED + bytes(range(256)) * 40
        feeder, ring = self._feeder(payload, capacity=4096, chunk=1024)
        feeder.start()
        self.assertTrue(feeder.wait_primed(timeout=5))
        feeder.declare_live_feed()
        CNC.fail_with = OSError(errno.EIO, 'EIO')
        self.assertTrue(_wait(lambda: (ring.drain(4096) or feeder.error is not None)))
        self.assertFalse(feeder.finished)
        feeder.stop()

    def test_a_ring_that_refuses_with_ebusy_is_offered_the_bytes_again(self):
        # A backtrack refuses writes for its length: the feed waits it out.
        payload = POWERED + bytes(range(256)) * 8
        feeder, ring = self._feeder(payload, capacity=1 << 20)
        write = ring.write
        refused = []

        def busy_once(chunk):
            if not refused:
                refused.append(1)
                raise OSError(errno.EBUSY, 'busy')
            write(chunk)
        ring.write = busy_once
        feeder.start()
        self.assertTrue(_wait(lambda: feeder.finished))
        feeder.stop()
        self.assertIsNone(feeder.error)
        self.assertEqual(bytes(ring.accepted), payload)

    def test_a_feed_stopped_partway_is_not_finished(self):
        # The stop lands just after the ring took a chunk, with more to come.
        payload = POWERED + bytes(range(256)) * 40
        held = {}

        class StoppingRing(FakeRing):
            def write(self, chunk):
                FakeRing.write(self, chunk)
                if len(self.accepted) >= 2048:
                    held['feeder']._stop.set()
        feeder = PulseFeeder(_Declaring(payload, len(payload)), StoppingRing(1 << 20),
                             chunk=1024, retry_s=0.01)
        held['feeder'] = feeder
        feeder.start()
        feeder.stop()
        self.assertFalse(feeder.finished)

    def test_a_thread_that_outlives_its_stop_is_still_the_feeders(self):
        # The device write blocks past the stop's join: the feeder says it
        # is still alive, and keeps the thread for the next stop to join.
        entered, release = threading.Event(), threading.Event()

        class BlockingRing(FakeRing):
            def write(self, chunk):
                entered.set()
                release.wait(5.0)
                FakeRing.write(self, chunk)
        payload = POWERED + bytes(range(256)) * 8
        feeder = PulseFeeder(_Declaring(payload, len(payload)), BlockingRing(1 << 20),
                             chunk=1024, retry_s=0.01)
        feeder.start()
        self.assertTrue(entered.wait(5.0))
        feeder.stop(timeout=0.01)
        self.assertTrue(feeder.alive)
        release.set()
        feeder.stop()
        self.assertFalse(feeder.alive)

    # -- how long the job is ---------------------------------------------
    def test_a_job_that_will_not_say_how_long_it_is_reports_no_total(self):
        feeder = PulseFeeder(_Declaring(bytes(4096), None), FakeRing(1 << 20),
                             chunk=1024, retry_s=0.01)
        self.assertIsNone(feeder.job_total)

    def test_a_job_that_does_not_end_where_it_said_it_would_warns(self):
        # The declared length is what every progress frame divided by all
        # job long, so a job that delivers something else is worth a line.
        feeder = PulseFeeder(_Declaring(bytes(4096), 9999), FakeRing(1 << 20),
                             chunk=1024, retry_s=0.01)
        with self.assertLogs(feeder_mod.logger, level='WARNING'):
            feeder.start()
            self.assertTrue(_wait(lambda: feeder.finished))
        feeder.stop()

    # -- accounting ------------------------------------------------------
    def test_step_totals_match_decoding_the_whole_job(self):
        payload = POWERED + bytes(range(256)) * 40
        feeder, ring = self._feeder(payload, capacity=1 << 20)
        feeder.start()
        self.assertTrue(_wait(lambda: feeder.finished))
        self.assertTrue(_wait(lambda: feeder.stats is not None
                              and feeder.stats['XTOT'] == decode_all_steps(payload)['XTOT']))
        feeder.stop()
        self.assertEqual(feeder.stats, decode_all_steps(payload))

    # -- failures --------------------------------------------------------
    def test_write_error_stops_the_feed_and_is_reported(self):
        payload = bytes(4096)
        feeder, ring = self._feeder(payload, capacity=1 << 20)
        ring.fail_with = OSError(errno.EIO, 'I/O error')
        feeder.start()
        self.assertFalse(feeder.wait_primed(timeout=5))
        self.assertIsInstance(feeder.error, OSError)
        self.assertEqual(feeder.error.errno, errno.EIO)
        self.assertFalse(feeder.finished)
        feeder.stop()

    def test_abandoned_live_feed_leaves_the_device_out_of_live_mode(self):
        # A cancelled job must not leave the next one being read as a live
        # feed, where its ordinary end-of-data would look like a starved ring.
        payload = bytes(200000)
        feeder, ring = self._feeder(payload, capacity=4096)
        feeder.start()
        self.assertTrue(feeder.wait_primed(timeout=5))
        feeder.declare_live_feed()
        self.assertEqual(CNC.streaming_writes, [1])
        feeder.stop()
        self.assertEqual(CNC.streaming_writes, [1, 0])
        self.assertFalse(feeder.streaming)

    # -- the live-feed declaration must land ------------------------------
    def test_a_streaming_write_that_fails_raises(self):
        # A declaration that did not land would let the device read the
        # first drained window as the job's end: the failure is the
        # caller's to act on, never a logged line.
        payload = bytes(200000)
        feeder, ring = self._feeder(payload, capacity=4096)
        feeder.start()
        self.assertTrue(feeder.wait_primed(timeout=5))
        CNC.fail_with = OSError(errno.EIO, 'I/O error')
        with self.assertRaises(OSError):
            feeder.declare_live_feed()
        self.assertFalse(feeder.streaming)
        CNC.fail_with = None
        feeder.stop()

    def test_a_streaming_write_that_does_not_land_raises(self):
        payload = bytes(200000)
        feeder, ring = self._feeder(payload, capacity=4096)
        feeder.start()
        self.assertTrue(feeder.wait_primed(timeout=5))
        CNC.readback = False                             # the device still reads 0
        with self.assertRaises(OSError):
            feeder.declare_live_feed()
        self.assertEqual(CNC.streaming_writes, [1])
        self.assertFalse(feeder.streaming)
        CNC.readback = None
        feeder.stop()


class PulseBodyTests(unittest.TestCase):
    def setUp(self):
        CNC.__init__()

    def _feed(self, payload, capacity=1 << 20, chunk=1024):
        ring = FakeRing(capacity)
        feeder = PulseFeeder(PulseSource(_puls(payload)), ring, chunk=chunk, retry_s=0.01)
        feeder.start()
        return feeder, ring

    def test_fire_before_any_power_byte_is_refused_before_the_ring(self):
        payload = STEP * 100 + FIRE + STEP * 50 + POWERED + STEP * 20
        feeder, ring = self._feed(payload)
        self.assertFalse(feeder.wait_primed(timeout=5))
        self.assertIsInstance(feeder.error, PulseBodyError)
        self.assertIn('byte 100', str(feeder.error))
        self.assertEqual(len(ring.accepted), 0, 'the refused chunk reached the ring')
        self.assertFalse(feeder.finished)
        feeder.stop()

    def test_a_job_that_never_fires_refuses_any_fire_byte(self):
        # A motion or a hunt: a FIRE byte is refused even after a power byte,
        # in whichever chunk the power byte and the FIRE byte come; the
        # chunks before the FIRE byte reach the ring.
        layouts = {'power in the first chunk': POWERED + STEP * 100 + FIRE + STEP * 20,
                   'power past the first chunk': STEP * 20 + POWERED + STEP * 20 + FIRE + STEP * 20}
        for name, payload in layouts.items():
            with self.subTest(name):
                ring = FakeRing(1 << 20)
                feeder = PulseFeeder(PulseSource(_puls(payload)), ring,
                                     chunk=16, retry_s=0.01, fire_allowed=False)
                feeder.start()
                self.assertFalse(feeder.wait_primed(timeout=5))
                self.assertIsInstance(feeder.error, PulseBodyError)
                self.assertTrue(ring.accepted, 'no chunk before the FIRE byte reached the ring')
                self.assertNotIn(FIRE, ring.accepted, 'the FIRE byte reached the ring')
                feeder.stop()

    def test_every_byte_value_is_judged_by_its_class(self):
        # Each of the 256 values as the first byte after step bytes: a FIRE
        # byte (bit 7 clear, bit 4 set; it carries step bits) is refused, a
        # power byte (bit 7 set) licenses the FIRE bytes after it, and any
        # other step byte does neither.
        for value in range(256):
            with self.subTest(value=hex(value)):
                feeder = PulseFeeder(PulseSource(_puls(b'')), FakeRing(1 << 20))
                fit = feeder._fit_for_the_ring(STEP * 5 + bytes([value]))
                if not value & 0x80 and value & 0x10:
                    self.assertFalse(fit)
                    self.assertIsInstance(feeder.error, PulseBodyError)
                else:
                    self.assertTrue(fit)
                    self.assertEqual(feeder._fit_for_the_ring(FIRE), bool(value & 0x80))

    def test_the_power_bytes_written_size_a_lead_in_step_ticks(self):
        # A pause sizes its resume's lead in ticks, and a power byte plays in
        # the same tick as the step byte after it. The feeder counts the
        # power bytes of what the ring took (power bytes in the part of a
        # count block a later chunk completes included) and answers the
        # fewest bytes from an offset, inside a block or on its start, whose
        # step bytes cover the ticks, taking a block's power bytes to come
        # first: exact for a stream that puts them there.
        payload = (POWERED + STEP * 3071 + POWERED * 300 + STEP * 628
                   + POWERED * 10 + STEP * 86)                  # 4096 bytes
        feeder, ring = self._feed(payload, chunk=1000)
        self.assertTrue(_wait(lambda: feeder.finished))
        self.assertEqual(feeder.lead_bytes(256, 100), 100)
        # From 3072 (past a chunk's end at 3000): 300 power bytes, then 50
        # step bytes.
        self.assertEqual(feeder.lead_bytes(3072, 50), 350)
        # From 3016, 200 bytes into its block: the block's last 56 bytes,
        # all step bytes, then the 300 power bytes, then 44 step bytes.
        self.assertEqual(feeder.lead_bytes(3016, 100), 400)
        # From 3840: 160 step bytes, 10 power bytes that came in the chunk
        # after the one that opened their block, then 40 step bytes.
        self.assertEqual(feeder.lead_bytes(3840, 200), 210)
        self.assertIsNone(feeder.lead_bytes(3072, 2000))      # past what was written
        # A power byte before an offset: the last one where its block pins
        # it (a block's last, in the chunk that completed it too), else the
        # first of a block that also holds them past the offset; none before
        # the job's first. And whether one may lie in a span.
        self.assertEqual(feeder.power_before(3072), 0)
        self.assertEqual(feeder.power_before(3400), 3371)
        self.assertEqual(feeder.power_before(4005), 4000)
        self.assertEqual(feeder.power_before(4096), 4009)
        self.assertIsNone(feeder.power_before(0))
        self.assertFalse(feeder.power_may_lie_in(3372, 4000))
        self.assertTrue(feeder.power_may_lie_in(3372, 4001))
        self.assertTrue(feeder.power_may_lie_in(4005, 4006))   # inside a block's first to last
        self.assertFalse(feeder.power_may_lie_in(4010, 4096))
        feeder.stop()
        # A block split across two chunks, with power bytes in both parts:
        # its first stays the one the earlier chunk brought.
        split = STEP * 50 + POWERED + STEP * 49 + POWERED + STEP * 155
        feeder, ring = self._feed(split, chunk=100)
        self.assertTrue(_wait(lambda: feeder.finished))
        self.assertTrue(feeder.power_may_lie_in(40, 60))
        self.assertEqual(feeder.power_before(60), 50)
        feeder.stop()

    def test_a_power_byte_first_is_accepted(self):
        payload = STEP * 10 + POWERED + STEP * 100 + FIRE * 50 + STEP * 20
        feeder, ring = self._feed(payload)
        self.assertTrue(feeder.wait_primed(timeout=5))
        self.assertTrue(_wait(lambda: feeder.finished))
        self.assertIsNone(feeder.error)
        self.assertEqual(bytes(ring.accepted), payload)
        feeder.stop()

    def test_the_power_byte_counts_across_chunks(self):
        # The power byte in one chunk licenses the fire in a later one.
        payload = POWERED + STEP * 3000 + FIRE * 10 + STEP * 500
        feeder, ring = self._feed(payload, chunk=1024)
        self.assertTrue(feeder.wait_primed(timeout=5))
        self.assertTrue(_wait(lambda: feeder.finished))
        self.assertIsNone(feeder.error)
        self.assertEqual(bytes(ring.accepted), payload)
        feeder.stop()

    def test_a_late_fire_past_the_primed_window_stops_the_feed_short_of_it(self):
        # The ring holds the first window; the offending byte is beyond it.
        # The feed stops before that chunk, so it never reaches the ring.
        payload = STEP * 6000 + FIRE + STEP * 100
        feeder, ring = self._feed(payload, capacity=4096, chunk=1024)
        self.assertTrue(feeder.wait_primed(timeout=5))
        self.assertIsNone(feeder.error)
        ring.drain(4096)
        self.assertTrue(_wait(lambda: feeder.error is not None))
        self.assertIsInstance(feeder.error, PulseBodyError)
        self.assertIn('byte 6000', str(feeder.error))
        self.assertNotIn(FIRE, bytes(ring.accepted))
        self.assertFalse(feeder.finished)
        feeder.stop()


if __name__ == '__main__':
    unittest.main()
