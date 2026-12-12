"""
Copyright 2026 514 LLC d/b/a OpenGlow
Written by Scott Wiederhold
https://community.openglow.org

SPDX-License-Identifier:    MIT

Host tests for the cloud-mode job supervision in gfhardware.machine: how
a running or waiting job reacts to the lid, the interlock loop, the
button, and a service cancel, and what it reports about itself while it
runs. The real Machine code runs against a fake kernel wrapper (records
every cnc write, plays a simple state machine) and a fake switch monitor
(settable switch word, edge delivery on the switch thread), with the wire
events captured. Where a case measures a bound or would otherwise wait
out a hold, it runs on machine time (MachineClock): nothing sleeps, and a
job that never ends fails at the clock's horizon instead of hanging.

Run:  PYTHONPATH=.:../Glowforge-Utilities python3 -m unittest tests.test_machine_lid_button
"""
import array
import bisect
import errno
import heapq
import itertools
import json
import importlib.util
import math
import os
import queue
import signal
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(os.path.dirname(ROOT), 'Glowforge-Utilities'))
os.environ['GFHOME_CONF'] = os.path.join(tempfile.gettempdir(), 'no-such-forgefirm.conf')

# The package __init__ imports the machine, which imports the hardware
# modules (one of them a compiled evdev extension): register a bare
# package first so gfhardware._common loads without it, then the fakes,
# then the machine.
_pkg = types.ModuleType('gfhardware')
_pkg.__path__ = [os.path.join(ROOT, 'gfhardware')]
sys.modules['gfhardware'] = _pkg

try:
    import fcntl                                                   # noqa: F401
except ImportError:
    # The job holds the pulse device flock'd for the kernel dead man's
    # switch. The lock is not what these tests exercise, so a stub keeps
    # them runnable on a host without it.
    _fcntl = types.ModuleType('fcntl')
    _fcntl.LOCK_EX = 2
    _fcntl.flock = lambda *a, **k: None
    sys.modules['fcntl'] = _fcntl

from gfhardware._common import (InputSwitch, MachineState,   # noqa: E402
                                SwitchEvent, Position, AxisPosition, PulsPosition,
                                HeadInfo)


# ---------------------------------------------------------------- fakes

RAMP_MIN_HZ, RAMP_INTERVAL_S = 900, 0.01
_STEP_POSITIONS = {}


def step_positions(stream):
    """The offsets of a stream's step bytes, in order (cached per stream)."""
    found = _STEP_POSITIONS.get(stream)
    if found is None:
        found = _STEP_POSITIONS[stream] = array.array(
            'q', (i for i, b in enumerate(stream) if b < 0x80))
    return found


def back_ticks(steps, pos, n, waypoint):
    """Up to n ticks of a backward run from pos (the next forward byte): each
    tick takes the power bytes below it at no cost and then one step byte
    (sdma.asm: running backward, do_power never marks the tick). Stops early
    on the tick that takes the waypoint byte. Returns (pos, ticks, hit), pos
    None at the dead stop, the job's first byte. ``steps`` is the stream's
    step_positions, or None for a stream of step bytes only."""
    if steps is None:
        first, left = pos - 1, pos                 # step byte offsets are the offsets
    else:
        first = bisect.bisect_left(steps, pos) - 1
        left = first + 1
    hit_after = None
    if waypoint is not None and waypoint >= 0:
        last = waypoint if steps is None else bisect.bisect_right(steps, waypoint) - 1
        if 0 <= last <= first:
            hit_after = first - last + 1
    k = min(n, left) if hit_after is None else min(n, left, hit_after)
    if k == 0:
        return None, 0, False
    pos = first - k + 1 if steps is None else steps[first - k + 1]
    return pos, k, k == hit_after


def backward_end(steps, start, asked, step_freq, ramp_rate):
    """Where the engine's backward run of ``asked`` bytes from ``start`` ends:
    it accelerates from 900 Hz by ramp/100 every 10 ms, counts its waypoint
    per byte, starts the deceleration one interval after the waypoint byte
    and stops at the update that finds 900 Hz (cnc.c)."""
    delta = ramp_rate // 100
    pos, t, freq = start, 0.0, RAMP_MIN_HZ
    accel, decel = freq < step_freq, False
    next_upd = RAMP_INTERVAL_S
    while True:
        waypoint = None if decel else start - asked
        n = (math.ceil((next_upd - t) * freq) - 1) if next_upd < math.inf else 1 << 40
        if n > 0:
            pos, ticks, hit = back_ticks(steps, pos, n, waypoint)
            if pos is None:
                return 0
            t += ticks / freq
            if hit:
                decel, accel = True, False
                next_upd = t + RAMP_INTERVAL_S
                continue
        t += 1.0 / freq                             # the tick that meets the update
        while t >= next_upd:
            if decel:
                if freq <= RAMP_MIN_HZ:
                    return pos
                freq = max(RAMP_MIN_HZ, freq - delta)
            elif accel:
                freq = min(freq + delta, step_freq)
                accel = freq < step_freq
            next_upd = next_upd + RAMP_INTERVAL_S if (accel or decel) else math.inf
        pos, _, hit = back_ticks(steps, pos, 1, waypoint)
        if pos is None:
            return 0
        if hit:
            decel, accel = True, False
            next_upd = t + RAMP_INTERVAL_S


class FakeCNC:
    """Kernel wrapper stand-in. state plays: run() -> RUNNING for
    `run_reads` state reads, then IDLE (the program's end); stop() ->
    IDLE at once, or after `stop_reads` more reads of RUNNING when a case
    sets them (the stop's ramp), short of the program either way;
    resume(-n) -> RUNNING for `backtrack_reads` reads then
    IDLE; resume(+n) -> RUNNING again for the remainder. As the kernel
    does, run() is refused in a fault and in an underrun, and stop() in a
    fault (EPERM). outside_stop() is a stop another writer made (the
    cooling engine, the supervisor): the same ramp, and no write of this
    client's.

    It also models the hardware's own button latch (hw_latch: 1 set, fire
    blocked; 0 cleared), as measured on the bench reference: a lock sets
    it, an open lid sets it, and only a press taken with the lock released
    and the lid closed clears it (FakeSwitches delivers the press and the
    lid). starts records, for every run and every forward resume, the
    hardware latch and the lock at that moment: a start that can fire is
    one with both at 0."""

    def __init__(self):
        self.writes = []
        self._state = MachineState.IDLE
        self._reads_left = 0
        self.run_reads = 10 ** 9
        self.backtrack_reads = 3
        # State reads a stop's ramp still answers RUNNING (0: idle at once),
        # and whether the run now playing is such a ramp.
        self.stop_reads = 0
        self._ramping = False
        self._backward = False
        # The job's bytes played and in all: history enough behind the play
        # position for any backward run a case asks, as the kernel's
        # max_backtrack guarantees, unless a case says otherwise.
        self.processed = 100000
        self.total = 1000000
        self.latch = 1
        self.hw_latch = 1
        # The cooling engine holds its own lock: the kernel refuses an
        # unlock (EBUSY) and nothing changes.
        self.engine_holds = False
        self.starts = []
        # Ring room for the feed watchdog: plenty, unless a test says so.
        self.free = 10 ** 7
        # Steps of played, still-resident program a backward run can walk.
        # Plenty, unless a test says otherwise; backtrack_budgets, when a
        # test sets it, answers the first reads in turn.
        self.backtrack_budget = 10 ** 6
        self.backtrack_budgets = []
        self.max_backtrack_error = None
        self.resume_error = None
        self.clear_error = None
        self.xy_steps = (10, 10)
        self.streaming_writes = []
        # After this many state reads a live-fed run reports a dry ring.
        self.underrun_after = None
        # After this many state reads the kernel faults out of the run.
        self.fault_after = None
        # The kernel refuses the stop (EPERM in a fault).
        self.stop_error = None
        # The tick and the stop and resume ramp in force (the print tick and
        # the kernel's default ramp), and a read of either that fails.
        self._step_freq = 10000
        self.ramp_rate = 125000
        self.step_freq_error = None
        # The job's bytes by counter value, for the backward run's ticks
        # (None: step bytes only); each backward run as (from, asked, to);
        # the run still playing; a position read that fails, and how many
        # next reads fail once each; and every unlock made while a backward
        # run still played.
        self.stream = None
        # A backward run that ends on its waypoint, with no deceleration
        # tail past it: the least any engine retraces (a case's choice).
        self.exact_backward = False
        self.runs = []
        self._walking = None
        self.position_error = None
        self.blind_reads = 0
        self.unlocked_walking = []
        # The fault lines cnc/faults reads, and whether they still read
        # asserted (enable then leaves the kernel in its fault).
        self.fault_lines = ''
        self.fault_held = False
        self.button_latch_error = None
        # Called once, at the next read of the state (None: nothing).
        self.at_state_read = None
        # Motor settings written under a run, each refused.
        self.motor_lock_refusals = 0
        # The kernel's count of stop requests (every writer's), the laser's
        # gated output count, and a read of either that fails.
        self._stop_requests = 0
        self.stop_requests_error = None
        self.emission = 0
        self.laser_on_sampled_error = None

    @property
    def step_freq(self):
        if self.step_freq_error is not None:
            raise self.step_freq_error
        return self._step_freq

    # -- attributes the Machine constructor maps pulse-header keys onto
    def set_step_freq(self, v):
        self.writes.append(('step_freq', v))
        self._step_freq = int(v)
    def set_motor_lock(self, v):
        # The kernel refuses a motor setting under a run (EBUSY).
        if self._state is MachineState.RUNNING:
            self.motor_lock_refusals += 1
            raise OSError(errno.EBUSY, 'EBUSY')
        self.writes.append(('motor_lock', str(v)))
    def set_x_decay(self, v): pass
    def set_x_current(self, v): self.writes.append(('x_current', v))
    def set_x_mode(self, v): pass
    def set_y_decay(self, v): pass
    def set_y_current(self, v): self.writes.append(('y_current', v))
    def set_y_mode(self, v): pass

    # -- job path
    def run(self):
        if self._state in (MachineState.FAULT, MachineState.UNDERRUN):
            raise PermissionError(errno.EPERM, 'EPERM')
        self.writes.append(('run', 1))
        self.starts.append(('run', self.hw_latch, self.latch))
        self._state = MachineState.RUNNING
        self._backward = False
        self._ramping = False
        self._reads_left = self.run_reads

    def stop(self):
        # The kernel counts a stop request taken or refused.
        self._stop_requests += 1
        if self.stop_error is not None:
            raise self.stop_error
        if self._state is MachineState.FAULT:
            raise PermissionError(errno.EPERM, 'EPERM')
        self.writes.append(('stop', 1))
        self._stopped()

    @property
    def stop_requests(self):
        """cnc/stop_requests: every writer's stop requests, or a read that fails."""
        if self.stop_requests_error is not None:
            raise self.stop_requests_error
        return self._stop_requests

    @property
    def laser_on_sampled(self):
        """cnc/laser_on_sampled: the gated output's count, or a read that fails."""
        if self.laser_on_sampled_error is not None:
            raise self.laser_on_sampled_error
        return self.emission

    def outside_stop(self):
        """Another writer's stop request (an init script, the cooling
        engine, the supervisor): counted, and the kernel's stop."""
        self._stop_requests += 1
        self._stopped()

    def _stopped(self):
        """The kernel stopped: idle at once, or after stop_reads more
        reads of RUNNING, and short of the program. A stop under a ramp
        already playing changes nothing."""
        if self._state is MachineState.RUNNING and self.stop_reads:
            if not self._ramping:
                self._ramping = True
                self._reads_left = self.stop_reads
            return
        self._state = MachineState.IDLE
        self._walked()

    def _walked(self):
        """A backward run is over: the counter reads where it ended."""
        if self._walking is not None:
            self.processed, self._walking = self._walking[1], None

    def resume(self, steps):
        if self.resume_error is not None:
            raise self.resume_error
        if self._state is MachineState.RUNNING:
            raise OSError(errno.EPERM, 'EPERM')     # the kernel starts a run from idle only
        self.writes.append(('resume', int(steps)))
        if steps > 0:
            self.starts.append(('resume', self.hw_latch, self.latch))
        if steps < 0:
            # The engine's byte counter steps back over every byte of the
            # backward run, its deceleration tail included, and reads the
            # end once the run is over; the history left to walk shrinks by
            # as much.
            steps_at = None if self.stream is None else step_positions(self.stream)
            end = (self.processed + int(steps) if self.exact_backward
                   else backward_end(steps_at, self.processed, -int(steps),
                                     self._step_freq, self.ramp_rate))
            self.runs.append((self.processed, -int(steps), end))
            self._walking = (self.processed, end)
            self.backtrack_budget = max(0, self.backtrack_budget - (self.processed - end))
        self._state = MachineState.RUNNING
        self._ramping = False
        self._backward = steps < 0
        self._reads_left = self.backtrack_reads if steps < 0 else self.run_reads

    def laser_latch(self, v):
        if not int(v) and self.engine_holds:
            raise OSError(errno.EBUSY, 'the cooling engine holds the latch')
        self.writes.append(('laser_latch', int(v)))
        if not v and self._walking is not None:
            self.unlocked_walking.append(self._walking)
        self.latch = int(v)
        if self.latch:
            self.hw_latch = 1
        elif SW.word[InputSwitch.SW_BUTTON] and SW.word[InputSwitch.SW_DOORS]:
            self.hw_latch = 0           # a button down under the unlock clears it

    def clear_all(self): self.writes.append(('clear_all', 1))

    def clear_pulse_and_byte(self):
        if self.clear_error is not None:
            raise self.clear_error
        self.writes.append(('clear_pulse', 1))

    def set_streaming(self, val):
        self.streaming_writes.append(int(val))

    def set_pulse_dev(self, dev): pass

    def enable(self):
        """The kernel's only way out of a fault, unless its lines still
        read asserted."""
        self.writes.append(('enable', 1))
        if self._state is MachineState.FAULT and not self.fault_held:
            self._state = MachineState.IDLE

    @property
    def faults(self):
        return self.fault_lines

    @property
    def button_latch(self):
        """cnc/button_latch: the hardware's button latch, or a read that fails."""
        if self.button_latch_error is not None:
            raise self.button_latch_error
        return self.hw_latch

    def disable(self): pass
    def reset(self): pass

    @property
    def state(self):
        if self.at_state_read is not None:
            hook, self.at_state_read = self.at_state_read, None
            hook()
        if self._state is MachineState.RUNNING:
            if self.underrun_after is not None:
                self.underrun_after -= 1
                if self.underrun_after <= 0:
                    self._state = MachineState.UNDERRUN
                    return self._state
            if self.fault_after is not None:
                self.fault_after -= 1
                if self.fault_after <= 0:
                    self._state = MachineState.FAULT
                    return self._state
            self._reads_left -= 1
            if self._reads_left <= 0:
                self._state = MachineState.IDLE
                # A backward run ends where its deceleration did, and a
                # stop's ramp ends short; only a forward run left to
                # itself can have played the program out.
                if self._backward:
                    self._walked()
                elif not self._ramping:
                    self.processed = self.total
                self._ramping = False
        return self._state

    @property
    def max_backtrack(self):
        if self.max_backtrack_error is not None:
            raise self.max_backtrack_error
        if self.backtrack_budgets:
            return self.backtrack_budgets.pop(0)
        return self.backtrack_budget

    @property
    def position(self):
        x = AxisPosition(self.xy_steps[0], self.xy_steps[0] / 53.333, 0.0)
        y = AxisPosition(self.xy_steps[1], self.xy_steps[1] / 53.333, 0.0)
        z = AxisPosition(0, 0.0, 0.0)
        processed = self.processed
        if self._walking is not None:
            # A backward run still playing: a third of the way to its end.
            start, end = self._walking
            processed = start - (start - end) // 3
        if self.position_error is not None:
            raise self.position_error
        if self.blind_reads:
            self.blind_reads -= 1
            raise OSError(errno.EIO, 'EIO')
        return Position(x, y, z, PulsPosition(self.total, processed))


class FakeFeeder:
    """Feeder stand-in. ``written`` stands still until a test says the feed
    is moving, which is the whole difference between a wedged feeder and a
    working one."""

    def __init__(self, written=0, finished=False, moving=False):
        self._written = written
        self.moving = moving
        self.finished = finished
        self.error = None
        self.stopped = False
        # The stop's join bound, whether the step accounting was waited
        # for, and a thread that outlives the join.
        self.stop_timeout = None
        self.settled = False
        self.alive = False
        # Bytes per write: none here, so a stall is FEED_STALL_S at any tick.
        self.chunk = 0

    def lead_bytes(self, start, ticks):
        """No count of the job's power bytes (the client falls back)."""
        return None

    def power_may_lie_in(self, lo, hi):
        """A job of step bytes only: no power byte anywhere."""
        return False

    def power_before(self, end):
        return None

    @property
    def written(self):
        if self.moving:
            self._written += 1
        return self._written

    def stop(self, timeout=5.0):
        self.stopped = True
        self.stop_timeout = timeout


class FakeSwitches:
    """Switch monitor stand-in: a settable switch word plus edge delivery
    into the machine's handler on a helper thread (as the real monitor
    thread would)."""

    def __init__(self):
        # Pending edge timers from the previous test must never land in
        # this one's run loop.
        for t in getattr(self, 'timers', []):
            t.cancel()
        for t in getattr(self, 'timers', []):
            t.join(1.0)
        self.timers = []
        self.word = {s: False for s in InputSwitch}
        self.word[InputSwitch.SW_DOOR1] = True
        self.word[InputSwitch.SW_DOOR2] = True
        self.word[InputSwitch.SW_DOORS] = True
        self.handler = None
        self.started = False

    def start(self): self.started = True
    def join(self): pass
    stop = False

    def all_switches(self):
        return dict(self.word)

    def _edge(self, code, val):
        self.word[code] = val
        # The hardware's own button latch (FakeCNC): an open lid sets it; a
        # press clears it only with the lock released and the lid closed.
        if code == InputSwitch.SW_DOORS and not val:
            CNC.hw_latch = 1
        if (code == InputSwitch.SW_BUTTON and val and CNC.latch == 0
                and self.word[InputSwitch.SW_DOORS]):
            CNC.hw_latch = 0
        if self.handler:
            self.handler(SwitchEvent(0, 0, 5, code, val))

    def _later(self, delay, fn):
        t = threading.Timer(delay, fn)
        self.timers.append(t)
        t.start()

    def press(self, delay=0.0):
        self._later(delay, lambda: (self._edge(InputSwitch.SW_BUTTON, True),
                                    self._edge(InputSwitch.SW_BUTTON, False)))

    def open_lid(self, delay=0.0):
        self._later(delay, lambda: (self._edge(InputSwitch.SW_DOORS, False),
                                    self._edge(InputSwitch.SW_DOOR1, False)))

    def close_lid(self, delay=0.0):
        self._later(delay, lambda: (self._edge(InputSwitch.SW_DOOR1, True),
                                    self._edge(InputSwitch.SW_DOORS, True)))

    def open_interlock(self, delay=0.0):
        self._later(delay, lambda: self._edge(InputSwitch.SW_INTERLOCK, True))


class FakeCooling:
    """The engine's verdict as the fake sees it: fire_ok, and a hold that
    follows it unless a test says otherwise (the engine never blocks fire
    without asking for a hold); resume_ok is the hold's complement. stale
    stands for a missing or outdated verdict file, and absent names the
    keys a document leaves out.

    The published armed flag is the engine's acknowledgment that it has
    taken the reported armed window and applied the run airflow, so it
    follows the reported state. Clearing ack models an engine that never
    takes the job: the verdict then stays the one computed for the idle
    session before the arm, which is what a caller must never fire on.

    ack_wait is the engine's own field for a fault that waits for its
    Acknowledge, whatever the verdict's name; None leaves the key out of
    the document. arms records every armed state reported, in order, and
    lamps every light reported (lamp, why); lamp is the last."""

    def __init__(self):
        self.armed = False
        self.arms = []
        self.mode = 'idle'
        self._fire_ok = True
        self._hold = None
        self.stale = False
        self.absent = ()
        self.ack = True
        self.ack_wait = None
        self.name = 'OK'
        self.reason = ''
        self.fallbacks = 0
        self.lamp = None
        self.lamps = []
        # The engine's lag: for lag_s after an armed report the verdict on
        # file is the idle machine's (clean, stamped before the report),
        # then, with first set, that verdict for first_s, then the case's.
        self.lag_s = 0.0
        self.first = None
        self.first_s = 0.0
        self.armed_at = 0.0
        self._armed_real = None

    def set_armed(self, a):
        self.armed = bool(a)
        self.arms.append(self.armed)
        if self.armed:
            self.armed_at += 10.0
            self._armed_real = time.monotonic()

    def answers_arm(self, v):
        return v['ts_mono'] > self.armed_at

    def set_mode(self, m): self.mode = m

    def set_lamp(self, lamp, why=''):
        if lamp not in self.LAMP_STATES or why not in self.LAMP_WHYS:
            raise ValueError('lamp %r, why %r' % (lamp, why))
        self.lamp = (lamp, why)
        self.lamps.append(self.lamp)

    @property
    def words(self):
        """Each lamp reported, without its why."""
        return [lamp for lamp, _ in self.lamps]

    def verdict(self):
        if self.stale:
            return None
        since = None if self._armed_real is None else time.monotonic() - self._armed_real
        if self.armed and since is not None and since < self.lag_s:
            return {'fire_ok': True, 'hold': False, 'resume_ok': True, 'armed': False,
                    'verdict': 'OK', 'reason': '', 'ts_mono': self.armed_at - 1.0}
        if (self.armed and self.first and since is not None
                and since < self.lag_s + self.first_s):
            return dict(self.first, ts_mono=self.armed_at + 1.0)
        hold = (not self._fire_ok) if self._hold is None else self._hold
        v = {'fire_ok': self._fire_ok, 'hold': hold, 'resume_ok': not hold,
             'armed': self.armed and self.ack, 'ts_mono': self.armed_at + 1.0,
             'verdict': self.name, 'reason': self.reason}
        if self.ack_wait is not None:
            v['ack_wait'] = self.ack_wait
        for key in self.absent:
            del v[key]
        return v

    def reserve_button(self):
        """The verdict while the machine's button is reserved for a prompt on
        the control panel (BUTTON): fire refused, a hold (an armed window is
        reported), and the armed window not acknowledged."""
        self._fire_ok, self._hold, self.ack, self.name = False, True, False, 'BUTTON'

    def release_button(self):
        self._fire_ok, self._hold, self.ack, self.name = True, None, True, 'OK'

    def fallback_airflow(self): self.fallbacks += 1
    def tick(self): self.ticks = getattr(self, 'ticks', 0) + 1
    def clear_profile(self): pass
    def set_limits(self, limits): self.limits = dict(limits)
    def clear_limits(self): self.limits = {}
    def start(self): pass
    def profile_air_assist(self, v): pass
    def profile_exhaust(self, v): pass
    def profile_intake(self, v): pass


def _install_fakes():
    """Register stand-ins for the hardware modules before gfhardware.machine
    is imported (it star-imports them at module load)."""
    cnc_mod = types.ModuleType('gfhardware.cnc')
    cnc_mod.cnc = FakeCNC()
    cnc_mod.X_HOLD_CURRENT, cnc_mod.Y_HOLD_CURRENT = 33, 5
    cnc_mod.__all__ = ['cnc']

    sw_mod = types.ModuleType('gfhardware.switches')
    fake_sw = FakeSwitches()

    class SwitchMonitor:
        def __new__(cls, dev, handler):
            fake_sw.handler = handler
            return fake_sw
    sw_mod.SwitchMonitor = SwitchMonitor
    # The camera privacy gate's own lid read, as the switch thread sees it.
    sw_mod.lid_closed = lambda dev=None: bool(fake_sw.all_switches()[InputSwitch.SW_DOORS])
    sw_mod.__all__ = ['SwitchMonitor', 'lid_closed']

    leds_mod = types.ModuleType('gfhardware.leds')
    # The head emitters' writes, in order: 'off' for all three, ('lit', v)
    # for the measuring laser lit from a capture's HCil.
    leds_mod.emitters = []
    leds_mod.head_all_led_off = lambda: leds_mod.emitters.append('off')
    leds_mod.set_lid_led = lambda v: None
    leds_mod.set_head_led_from_pulse = lambda v: leds_mod.emitters.append(('lit', v))
    leds_mod.__all__ = ['head_all_led_off', 'set_lid_led', 'set_head_led_from_pulse']

    cooling_mod = types.ModuleType('gfhardware.cooling')

    class _Temp:
        raw = 680
        C = 20.0

    class _Sensors:
        water_2 = _Temp()
        all = {}
    cooling_mod.temp_sensor = _Sensors()

    class WaterPump:
        @staticmethod
        def heater_off(): pass
    cooling_mod.WaterPump = WaterPump
    cooling_mod.__all__ = ['temp_sensor', 'WaterPump']

    coolsvc_mod = types.ModuleType('gfhardware.coolsvc')
    coolsvc_mod.cooling_svc = FakeCooling()
    # The pure limit derivation and its tag sets come from the real module.
    _spec = importlib.util.spec_from_file_location(
        '_real_coolsvc', os.path.join(ROOT, 'gfhardware', 'coolsvc.py'))
    _real = importlib.util.module_from_spec(_spec)
    _spec.loader.exec_module(_real)
    FakeCooling.LAMP_STATES, FakeCooling.LAMP_WHYS = _real.LAMP_STATES, _real.LAMP_WHYS
    coolsvc_mod.limits_from_header = _real.limits_from_header
    FakeCooling.LAMP_STATES, FakeCooling.LAMP_WHYS = _real.LAMP_STATES, _real.LAMP_WHYS
    coolsvc_mod.LIMIT_TAGS = _real.LIMIT_TAGS
    coolsvc_mod.INERT_LIMIT_TAGS = _real.INERT_LIMIT_TAGS

    z_mod = types.ModuleType('gfhardware.z_axis')

    class LensStopped(RuntimeError):
        pass
    z_mod.LensStopped = LensStopped

    class ZAxis:
        homed = 0
        # The last reference's stop, and the steps and lens modes since a
        # case cleared them, in order.
        home_args = None
        moves = []
        home_raises = None          # what the next reference raises (None: nothing)

        @staticmethod
        def home(stop=None):
            ZAxis.homed += 1
            ZAxis.home_args = stop
            if ZAxis.home_raises is not None:
                raised, ZAxis.home_raises = ZAxis.home_raises, None
                raise raised

        @staticmethod
        def step(d): ZAxis.moves.append(('step', d))

        @staticmethod
        def set_mode(mode): ZAxis.moves.append(('mode', mode))

        @staticmethod
        def set_mode_from_puls(v): pass

        @staticmethod
        def reset(): pass

        # The lens driver's writes land in the kernel wrapper's list, so a
        # test can order them against the lock and the run.
        @staticmethod
        def enable(): cnc_mod.cnc.writes.append(('z_enable', 0))

        @staticmethod
        def set_current(cur): cnc_mod.cnc.writes.append(('z_current', cur.value))
    z_mod.ZAxis = ZAxis

    cam_mod = types.ModuleType('gfhardware.cam')
    cam_mod.GFCAM_LID = 0           # the module's own values
    cam_mod.GFCAM_HEAD = 1
    cam_mod.captures = []

    class LidOpen(Exception):
        pass
    cam_mod.LidOpen = LidOpen

    def _capture(cam_sel=1, **kw):
        cam_mod.captures.append((cam_sel, kw))
        return b''
    cam_mod.capture = _capture

    id_mod = types.ModuleType('gfhardware.id')
    id_mod.serial = lambda: 'XXX-000'
    id_mod.hostname = lambda: 'host'
    id_mod.password = lambda: 'pw'

    for name, mod in (('gfhardware.cnc', cnc_mod), ('gfhardware.switches', sw_mod),
                      ('gfhardware.leds', leds_mod), ('gfhardware.cooling', cooling_mod),
                      ('gfhardware.coolsvc', coolsvc_mod), ('gfhardware.z_axis', z_mod),
                      ('gfhardware.cam', cam_mod), ('gfhardware.id', id_mod)):
        sys.modules[name] = mod
    return cnc_mod.cnc, fake_sw, coolsvc_mod.cooling_svc, leds_mod, cam_mod


CNC, SW, COOL, LEDS, CAM = _install_fakes()

# The real temperature sensors, for the cases that read through them: the
# machine itself gets the fake above.
_spec = importlib.util.spec_from_file_location(
    '_real_cooling', os.path.join(ROOT, 'gfhardware', 'cooling.py'))
REAL_COOLING = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(REAL_COOLING)
# The machine names a refused reading with the real rule, and imports what
# the real module exports.
sys.modules['gfhardware.cooling'].coolant_no_reading = REAL_COOLING.coolant_no_reading
sys.modules['gfhardware.cooling'].__all__ = list(REAL_COOLING.__all__)

import gfhardware.machine as machine_mod          # noqa: E402
from gfhardware.machine import Machine             # noqa: E402
from gfutilities.configuration import get_cfg, set_cfg     # noqa: E402

# Point the reads the constructor makes at fakes: the PIC's ID word reads
# PIC_ID[0] (an exception there is raised), every other read the head's
# info.
PIC_ID = ['19795']


def _fake_read(attr, binary=False):
    if attr.endswith('pic/id'):
        if isinstance(PIC_ID[0], Exception):
            raise PIC_ID[0]
        return PIC_ID[0]
    return 'hw_id=0x4c\nserial=1\nversion=0x2\nr5=0\nr6=0'


machine_mod.read_file = _fake_read
EVENTS = []
machine_mod.send_wss_event = lambda q, action_id, event: EVENTS.append(event)
machine_mod.generate_linear_puls = lambda x, y, dev: None
UPLOADS = []
machine_mod.img_upload = lambda session, img, msg: UPLOADS.append(msg['id'])


def job_events():
    """The action's own wire events (the unsolicited button:*/lid:* edge
    reports are expected alongside and not part of these checks)."""
    return [e for e in EVENTS if e.startswith('print:')]


# A step byte and a power byte of the pulse stream.
STEP, POWER = 0x01, 0x85


def counted_feeder(stream: bytes):
    """A feeder that has counted ``stream``'s power bytes, as the real one
    does for every chunk the ring takes."""
    feeder = machine_mod.PulseFeeder(None, None)
    feeder._index_power(bytes(stream))
    return feeder


def retrace_on(m, stream, stop, tick, ramp, budget=10 ** 6, feeder=None, acts=None, dark_to=None,
               budgets=(), exact=False):
    """A retrace from ``stop`` of a job of ``stream``, at ``tick`` and
    ``ramp``, with ``budget`` bytes of history (None: no readback; ``budgets``
    answers the first reads in turn): the fake engine plays the job's bytes,
    the feeder has counted them, and any backward run still playing has
    ended by the time this returns. ``acts`` are on_backward's; ``dark_to``
    is where an earlier resume's lead ends; ``exact`` ends every backward
    run on its waypoint."""
    CNC.__init__()
    vars(CNC).pop('resume', None)
    CNC._step_freq, CNC.ramp_rate, CNC.backtrack_reads = tick, ramp, 1
    CNC.exact_backward = exact
    if budget is None:
        CNC.max_backtrack_error = OSError(errno.ENOENT, 'ENOENT')
    else:
        CNC.backtrack_budget = budget
    CNC.backtrack_budgets = list(budgets)
    CNC.processed, CNC.total, CNC.stream = stop, 10 ** 6, stream
    m._feeder = feeder or counted_feeder(stream)
    m._dark_to = dark_to                # None: a run's first pause; else an earlier lead's end
    if acts:
        on_backward(acts)
    try:
        ok, lead = m._retrace(2000, 50)
    finally:
        vars(CNC).pop('resume', None)
    CNC._walked()
    return ok, lead


def on_backward(acts):
    """Make the fake kernel's backward runs go wrong, by their order: acts
    maps 1 (the first run) or 2 (the extra run) to 'refuse' (EPERM, no run),
    'blind' (the counter unreadable from the run on), 'blind once' (the
    counter unreadable for the one read after the run), 'see' (readable again)
    'fault' (the engine faults during the run), 'underrun' (the run meets
    the dead stop under a live feed), 'stopped short' (another writer, an
    init script, stops the run a third of the way and locks the latch,
    with no write of this client's) or 'stopped 1 short' (the same, the
    run ending 1 byte short of its waypoint)."""
    resume, count = CNC.resume, [0]

    def wrapped(steps):
        if steps < 0:
            count[0] += 1
        act = acts.get(count[0]) if steps < 0 else None
        if act == 'refuse':
            raise OSError(errno.EPERM, 'EPERM')
        resume(steps)
        if act in ('stopped short', 'stopped 1 short'):
            start = CNC._walking[0]
            short = (-steps) // 3 if act == 'stopped short' else -steps - 1
            CNC._walking = (start, start - short)
            CNC.outside_stop()
            CNC.latch = CNC.hw_latch = 1
        elif act == 'blind':
            CNC.position_error = OSError(errno.EIO, 'EIO')
        elif act == 'blind once':
            CNC.blind_reads = 1
        elif act == 'see':
            CNC.position_error = None
        elif act == 'fault':
            CNC.fault_after = 1
        elif act == 'underrun':
            CNC.underrun_after = 1
        elif act == 'lid opens':
            CNC._reads_left = 3                 # the run plays on while the lid opens
            SW._edge(InputSwitch.SW_DOORS, False)
    CNC.resume = wrapped


def misjudged(m, stream, tick, ramp, lead, overlap=50):
    """What is wrong with a resume's lead, judged on where the fake engine's
    backward runs really ended, or None. Its step bytes cover the minimum;
    the beam comes back on the overlap before where a lead of everything the
    first run retraced would end, or later where the window needs it, never
    past that point; an extra run asks for the shortfall on the first run's
    window and the overlap; there is never a third."""
    least = machine_mod.resume_lead_min(tick, ramp)
    _, asked, first_end = CNC.runs[0]
    bound = first_end + asked
    start = CNC.processed
    if lead - stream.count(bytes([POWER]), start, start + lead) < least:
        return 'short'
    if start + lead > bound:
        return 'late'
    if start + lead != max(bound - overlap, start + m._feeder.lead_bytes(start, least)):
        return 'not the overlap before that, or the need'
    if len(CNC.runs) == 2:
        shortfall = m._feeder.lead_bytes(first_end, least) - asked
        return None if CNC.runs[1][1] == shortfall + overlap else 'extra run missized'
    return None if len(CNC.runs) == 1 else 'more than one extra run'


def make_machine():
    m = Machine()
    m.running_action_id = 42
    m._running_action_cancelled = False
    return m


def gfhome_module():
    """The web-service homing runner, whose SIGTERM handler a case runs on
    this machine; imported on first use."""
    app = os.path.join(ROOT, 'forgefirm-app')
    if app not in sys.path:
        sys.path.insert(0, app)
    import gfhome
    return gfhome


def gfcloud_module():
    """The cloud client, whose stop-signal handler a case runs on this
    machine; imported on first use."""
    app = os.path.join(ROOT, 'forgefirm-app')
    if app not in sys.path:
        sys.path.insert(0, app)
    import gfcloud
    return gfcloud


def real_sensors(case, pic):
    """The real cooling module's sensors over a scratch sysfs: pic maps a
    pic/ attribute to the text it reads. No hwmon node is bound until the
    case binds one (bind_lm75)."""
    root = tempfile.TemporaryDirectory()
    case.addCleanup(root.cleanup)
    os.makedirs(os.path.join(root.name, 'glowforge', 'pic'))
    os.makedirs(os.path.join(root.name, 'hwmon'))
    for attr, text in pic.items():
        with open(os.path.join(root.name, 'glowforge', 'pic', attr), 'w') as f:
            f.write(text)
    for name, value in (('SYSFS_GF_BASE', os.path.join(root.name, 'glowforge') + '/'),
                        ('HWMON_BASE', os.path.join(root.name, 'hwmon'))):
        case.addCleanup(setattr, REAL_COOLING, name, getattr(REAL_COOLING, name))
        setattr(REAL_COOLING, name, value)
    return REAL_COOLING._Temp()


def bind_lm75(millidegrees):
    """The LM75's hwmon node appears, as when the chip binds late."""
    node = os.path.join(REAL_COOLING.HWMON_BASE, 'hwmon3')
    os.makedirs(node)
    for attr, text in (('name', 'lm75b'), ('temp1_input', str(millidegrees))):
        with open(os.path.join(node, attr), 'w') as f:
            f.write(text + '\n')


_MONOTONIC, _SLEEP = machine_mod.monotonic, machine_mod.sleep


class MachineClock:
    """Machine time for one case. The machine module's monotonic() and
    sleep() and the machine's run-loop wake read it, and what the case
    schedules (a press, a verdict change, a sample) runs on the machine's
    own thread when its time comes round, inside the wait or the sleep that
    spans it, as an edge from the switch thread would. Nothing really
    sleeps, so a case costs only its passes, and a bound is read to the
    pass. A job that would go on for good (a hold never lifted, a run that
    never ends) fails at the horizon instead of hanging."""

    START = 1000.0      # well past zero, as a real monotonic clock reads

    def __init__(self, case, machine, horizon=30.0):
        self.now = self.START
        self._horizon = self.START + horizon
        self._due = []
        self._order = itertools.count()
        case.addCleanup(setattr, machine_mod, 'monotonic', _MONOTONIC)
        case.addCleanup(setattr, machine_mod, 'sleep', _SLEEP)
        machine_mod.monotonic = lambda: self.now
        machine_mod.sleep = lambda s: self.run_to(self.now + s)
        machine._run_wake = _MachineWake(self)

    @property
    def elapsed(self):
        return self.now - self.START

    def at(self, t, fn):
        """Run fn at t seconds of machine time."""
        heapq.heappush(self._due, (self.START + t, next(self._order), fn))

    def press(self, t):
        self.at(t, lambda: (SW._edge(InputSwitch.SW_BUTTON, True),
                            SW._edge(InputSwitch.SW_BUTTON, False)))

    def hold(self, t, until):
        """The button down at t and up at until."""
        self.at(t, lambda: SW._edge(InputSwitch.SW_BUTTON, True))
        self.at(until, lambda: SW._edge(InputSwitch.SW_BUTTON, False))

    def run_to(self, until, wake=None):
        """Advance to until, running what falls due; a wake set on the way
        ends the wait there."""
        while self._due and self._due[0][0] <= until:
            at, _, fn = heapq.heappop(self._due)
            self.now = max(self.now, at)
            fn()
            if wake is not None and wake.flag:
                return True
        self.now = max(self.now, until)
        if self.now > self._horizon:
            raise AssertionError('the job was still going after %.0f s of machine time'
                                 % self.elapsed)
        return wake is not None and wake.flag


class _MachineWake:
    """The run loop's wake (a threading.Event) on machine time."""

    def __init__(self, clock):
        self._clock = clock
        self.flag = False

    def set(self): self.flag = True
    def clear(self): self.flag = False
    def is_set(self): return self.flag

    def wait(self, timeout):
        if self.flag:
            return True
        return self._clock.run_to(self._clock.now + timeout, self)


class IdentityTests(unittest.TestCase):

    def setUp(self):
        CNC.__init__()
        SW.__init__()
        COOL.__init__()
        self.addCleanup(set_cfg, 'MACHINE.PIC_ID', get_cfg('MACHINE.PIC_ID'))
        self.addCleanup(PIC_ID.__setitem__, 0, PIC_ID[0])

    def test_the_start_reads_the_pic_id_for_the_settings_report(self):
        # Another firmware build's PIC (0x4dac): its word is what the
        # settings report's PCid carries. A configured pic_id overrides the
        # read. One the start cannot read (a failed read, or one that is no
        # number) is named and left unset, and the report carries its
        # default.
        set_cfg('MACHINE.PIC_ID', None)
        PIC_ID[0] = '19884'
        make_machine()
        self.assertEqual(get_cfg('MACHINE.PIC_ID'), 0x4dac)
        set_cfg('MACHINE.PIC_ID', '19795')
        make_machine()
        self.assertEqual(get_cfg('MACHINE.PIC_ID'), '19795')
        for failed in (OSError(5, 'Input/output error'), ''):
            with self.subTest(read=failed):
                set_cfg('MACHINE.PIC_ID', None)
                PIC_ID[0] = failed
                with self.assertLogs(machine_mod.logger, 'WARNING'):
                    make_machine()
                self.assertIsNone(get_cfg('MACHINE.PIC_ID'))


class RunLoopTests(unittest.TestCase):

    def setUp(self):
        CNC.__init__()
        SW.__init__()
        COOL.__init__()
        del EVENTS[:]
        del COOL.lamps[:]
        self.m = make_machine()
        SW.handler = self.m._switch_event

    # -- lid / interlock mid-run --------------------------------------

    def _stops_at(self, clock):
        """The machine time of every stop the run writes."""
        at, stop = [], CNC.stop
        self.addCleanup(vars(CNC).pop, 'stop', None)
        CNC.stop = lambda: (at.append(round(clock.elapsed, 6)), stop())
        return at

    def test_lid_open_mid_run_stops_and_cancels(self):
        # Edge-driven: the lid opens at 0.05, between two of the loop's 0.1 s
        # passes, and the stop lands at that machine time, not at the next pass.
        clock = MachineClock(self, self.m)
        stops = self._stops_at(clock)
        clock.at(0.05, lambda: SW._edge(InputSwitch.SW_DOORS, False))
        aborted = self.m._run_loop()
        self.assertTrue(aborted)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertEqual(stops, [0.05])

    def test_a_run_that_never_fires_starts_locked(self):
        # A motion, and a hunt (with the lid open, which does not gate it),
        # meet the latch a predecessor left unlocked: each starts locked.
        for name, lid_gated in (('a motion', True), ('a hunt', False)):
            with self.subTest(name):
                self.setUp()
                SW.word[InputSwitch.SW_DOORS] = lid_gated
                CNC.latch = CNC.hw_latch = 0
                CNC.run_reads = 3
                self.assertFalse(self.m._run_loop(lid_gated=lid_gated))
                self.assertEqual(CNC.starts, [('run', 1, 1)])

    def test_interlock_open_mid_run_stops_and_cancels(self):
        SW.open_interlock(delay=0.05)
        aborted = self.m._run_loop()
        self.assertTrue(aborted)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertIn(('stop', 1), CNC.writes)

    def test_lid_open_before_run_stops_on_first_pass(self):
        SW.word[InputSwitch.SW_DOORS] = False
        aborted = self.m._run_loop()
        self.assertTrue(aborted)
        self.assertIn(('stop', 1), CNC.writes)

    def test_a_lid_or_loop_open_and_closed_between_two_reads_still_cancels(self):
        # Opened and closed again in one step at 0.05: every level read sees
        # the enclosure closed, so the opening the switch thread counted is
        # what cancels (the hardware button latch set on it).
        bounces = (('lid', ((InputSwitch.SW_DOORS, False), (InputSwitch.SW_DOORS, True))),
                   ('interlock loop', ((InputSwitch.SW_INTERLOCK, True), (InputSwitch.SW_INTERLOCK, False))))
        for name, edges in bounces:
            with self.subTest(name):
                self.setUp()
                clock = MachineClock(self, self.m)
                clock.at(0.05, lambda edges=edges: [SW._edge(code, val) for code, val in edges])
                clock.at(1.00, lambda: setattr(CNC, '_reads_left', 1))     # a run that missed it ends here
                self.assertTrue(self.m._run_loop())
                self.assertTrue(self.m._running_action_cancelled)

    def test_an_opening_counted_as_the_loop_takes_the_count_is_not_lost(self):
        # The switch thread counts a lid opening and closing right after the
        # run loop has read the count, inside that same take: the pass's level
        # read sees the lid closed, and the next pass takes the opening.
        clock = MachineClock(self, self.m)
        count = {'n': self.m._enclosure_edges, 'armed': False}

        def get(machine):
            n = count['n']
            if count['armed']:
                count['armed'] = False
                SW._edge(InputSwitch.SW_DOORS, False)
                SW._edge(InputSwitch.SW_DOORS, True)
            return n

        def put(machine, n):
            count['n'] = n
        self.m.__class__ = type('CountedMachine', (Machine,),
                                {'_enclosure_edges': property(get, put)})
        clock.at(0.05, lambda: count.update(armed=True))
        clock.at(1.00, lambda: setattr(CNC, '_reads_left', 1))     # a run that lost it ends here
        self.assertTrue(self.m._run_loop())
        self.assertTrue(self.m._running_action_cancelled)

    # -- the park and the hunt ignore the lid ---------------------------

    def test_park_ignores_a_service_cancel_and_the_lid(self):
        for name, arrange in (('service cancel', lambda: setattr(self.m, '_running_action_cancelled', True)),
                              ('lid', lambda: SW.open_lid(delay=0.02))):
            with self.subTest(name):
                self.setUp()
                CNC.run_reads = 5
                arrange()
                aborted = self.m._run_loop(park=True)
                self.assertFalse(aborted)
                self.assertNotIn(('stop', 1), CNC.writes)

    def test_hunt_ignores_lid(self):
        CNC.run_reads = 5
        SW.word[InputSwitch.SW_DOORS] = False
        aborted = self.m._run_loop(lid_gated=False)
        self.assertFalse(aborted)
        self.assertNotIn(('stop', 1), CNC.writes)

    def test_service_cancel_mid_run_stops(self):
        threading.Timer(0.05, lambda: setattr(self.m, '_running_action_cancelled', True)).start()
        aborted = self.m._run_loop()
        self.assertTrue(aborted)
        self.assertIn(('stop', 1), CNC.writes)

    def test_a_run_stops_on_the_shutdown_alone(self):
        # An action the service accepted after the stop signal's handler ran
        # starts with its cancel reset: its run stops on the process going
        # down all the same, as a park does, and ends canceled.
        clock = MachineClock(self, self.m)
        CNC.run_reads = 50                         # a run of about 5 s
        clock.at(0.25, lambda: setattr(self.m, '_shutting_down', True))
        self.assertTrue(self.m._run_loop())
        self.assertIn(('stop', 1), CNC.writes)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertLess(clock.elapsed, 1.0)

    # -- a live feed that falls behind ---------------------------------

    def test_underrun_mid_run_stops_and_cancels(self):
        # A job longer than the ring is fed while it plays. If the ring ever
        # goes dry the kernel stops dead, so the job did not finish and the
        # position is not to be trusted: it has to end ':cancelled', never
        # ':completed'.
        CNC.underrun_after = 3
        aborted = self.m._run_loop()
        self.assertTrue(aborted)
        self.assertTrue(self.m._running_action_cancelled)
        # The stop is also the acknowledgement the kernel requires before it
        # will accept another run.
        self.assertIn(('stop', 1), CNC.writes)
        # And nothing parks on counters that skipped steps.
        CNC.xy_steps = (500, 300)
        self.m._return_home(None)
        self.assertNotIn(('clear_pulse', 1), CNC.writes)
        self.assertEqual(CNC.writes.count(('run', 1)), 1)          # the job only

    def test_underrun_while_paused_is_not_missed(self):
        # The job is paused (stopped, retraced, held idle) when the kernel
        # reports a dry ring: the hold must not hide it. The job ends
        # canceled, the underrun is acknowledged with a stop of its own,
        # and the held job never resumes.
        SW.press(delay=0.05)                       # pause
        threading.Timer(0.4, lambda: setattr(CNC, '_state', MachineState.UNDERRUN)).start()
        aborted = self.m._run_loop(pausable=True)
        self.assertTrue(aborted)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertEqual(job_events(), ['print:paused'])
        self.assertEqual(CNC.writes.count(('stop', 1)), 2)   # the pause, then the acknowledgement
        self.assertFalse([w for w in CNC.writes if w[0] == 'resume' and w[1] > 0])

    def test_an_underrun_the_retrace_meets_is_acknowledged_and_ends_the_job(self):
        # The pause's backward run meets the dead stop under a live feed: the
        # kernel is left in an underrun, which only a stop acknowledges and
        # which refuses every run until then. The job ends canceled with the
        # kernel idle again, and nothing parks on counters that skipped.
        self.addCleanup(lambda: vars(CNC).pop('resume', None))
        clock = MachineClock(self, self.m)
        on_backward({1: 'underrun'})
        CNC.xy_steps = (500, 300)
        CNC.run_reads = 50                         # any run ends by itself
        clock.press(0.05)                          # pause
        self.assertTrue(self.m._run_loop(pausable=True))
        self.assertTrue(self.m._running_action_cancelled)
        self.assertIs(CNC.state, MachineState.IDLE)
        self.assertEqual(CNC.writes.count(('stop', 1)), 2)   # the pause, then the acknowledgment
        self.m._return_home(None)
        self.assertNotIn(('clear_pulse', 1), CNC.writes)

    def test_a_stop_the_kernel_does_not_end_in_time_is_written_again_and_nothing_parks(self):
        # The stop's ramp never ends: the wait for idle times out with the
        # kernel still running. The loop does not leave it at that: the stop
        # is written again, the job is an abort, and no park is asked of a
        # kernel that did not obey the stop.
        clock = MachineClock(self, self.m, horizon=60.0)
        CNC.stop_reads = 10 ** 9
        CNC.xy_steps = (500, 300)
        clock.at(0.05, lambda: setattr(self.m, '_running_action_cancelled', True))
        self.assertTrue(self.m._run_loop())
        self.assertEqual(CNC.writes.count(('stop', 1)), 2)
        # Each stop was waited for: 10 s for the first, 10 s for the second.
        self.assertGreaterEqual(clock.elapsed, 20.0)
        self.m._return_home(None)
        self.assertNotIn(('clear_pulse', 1), CNC.writes)
        self.assertEqual(CNC.writes.count(('run', 1)), 1)          # the job only

    def test_feed_failure_mid_run_stops_the_job(self):
        # The feeder cannot get the rest of the job into the ring at 0.25 s:
        # what is already in there would keep playing, so the run is
        # stopped on the first pass after the failure (0.1 s apart), long
        # before the feed watchdog's bound would.
        class DeadFeeder:
            error = None
            finished = False
            written = 0
            chunk = 0

            def stop(self, timeout=5.0):
                pass

        clock = MachineClock(self, self.m)
        stops = self._stops_at(clock)
        feeder = self.m._feeder = DeadFeeder()
        self.addCleanup(setattr, self.m, '_feeder', None)
        clock.at(0.25, lambda: setattr(feeder, 'error', OSError(5, 'I/O error')))
        aborted = self.m._run_loop()
        self.assertTrue(aborted)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertEqual(len(stops), 1)
        self.assertLessEqual(stops[0], 0.25 + 0.1 + 1e-6)     # the next pass

    def test_a_prints_latch_locks_before_the_stop_of_a_cancel_a_feed_failure_or_the_last_stall(self):
        # A print stopped by a service cancel, a feed failure, or a feed
        # that stalls once too often: the latch is locked ahead of the stop,
        # a second gate over the kernel's park of FIRE as the deceleration
        # starts. (The lid, the loop and a shutdown share the cancel's
        # branch; a feed stall's hold: FeedWatchdogTests.)
        class DeadFeeder:
            error = None
            finished = False
            written = 0
            chunk = 0

            def stop(self, timeout=5.0):
                pass

        self.addCleanup(setattr, self.m, '_feeder', None)
        self.addCleanup(setattr, machine_mod, 'FEED_STALL_S', machine_mod.FEED_STALL_S)
        self.addCleanup(setattr, machine_mod, 'FEED_MAX_HOLDS', machine_mod.FEED_MAX_HOLDS)
        for name in ('a service cancel', 'a feed failure', 'the last stall'):
            with self.subTest(name):
                self.setUp()
                clock = MachineClock(self, self.m)
                COOL.armed = True
                CNC.latch = CNC.hw_latch = 0
                self.m._press_live = True
                if name == 'a service cancel':
                    self.m._feeder = None
                    clock.at(0.25, lambda: setattr(self.m, '_running_action_cancelled', True))
                elif name == 'a feed failure':
                    feeder = self.m._feeder = DeadFeeder()
                    clock.at(0.25, lambda: setattr(feeder, 'error', OSError(5, 'I/O error')))
                else:
                    machine_mod.FEED_STALL_S, machine_mod.FEED_MAX_HOLDS = 0.2, 0
                    self.m._feeder = FakeFeeder(written=1000)
                self.m._stop_count_start()      # the count its arm takes
                self.assertTrue(self.m._run_loop(pausable=True, lit=True))
                w = CNC.writes
                self.assertEqual(w.count(('stop', 1)), 1)
                self.assertIn(('laser_latch', 1), w[:w.index(('stop', 1))],
                              'the latch locked before the stop')

    # -- button pause / resume (prints) --------------------------------

    def test_button_pauses_and_resumes_a_print(self):
        SW.press(delay=0.05)                       # pause
        SW.press(delay=0.40)                       # resume
        threading.Timer(0.6, lambda: setattr(CNC, '_reads_left', 1)).start()   # end the program
        aborted = self.m._run_loop(pausable=True)
        self.assertFalse(aborted)
        w = CNC.writes
        self.assertIn(('stop', 1), w)
        self.assertIn(('resume', -2000), w)
        self.assertIn(('resume', 1950), w)
        self.assertLess(w.index(('stop', 1)), w.index(('resume', -2000)))
        self.assertLess(w.index(('resume', -2000)), w.index(('resume', 1950)))
        self.assertEqual(job_events(), ['print:paused', 'print:resumed'])
        self.assertFalse(self.m._running_action_cancelled)
        # The pause never touched the latch: the one lock is the start's, as
        # every run that does not fire starts.
        self.assertEqual(w.count(('laser_latch', 1)), 1)
        self.assertLess(w.index(('laser_latch', 1)), w.index(('run', 1)))

    def test_button_does_not_pause_a_motion(self):
        CNC.run_reads = 5
        SW.press(delay=0.02)
        aborted = self.m._run_loop(pausable=False)
        self.assertFalse(aborted)
        self.assertNotIn(('stop', 1), CNC.writes)
        self.assertEqual(job_events(), [])

    def test_lid_open_while_paused_cancels_without_second_stop(self):
        SW.press(delay=0.05)                       # pause
        SW.open_lid(delay=0.40)
        aborted = self.m._run_loop(pausable=True)
        self.assertTrue(aborted)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertEqual(CNC.writes.count(('stop', 1)), 1)   # only the pause's stop
        self.assertEqual(job_events(), ['print:paused'])

    def test_lid_open_under_the_retrace_stops_it_and_cancels(self):
        # The pause's backward run is watched as the run is: the lid opens
        # as it starts (open, or opened and closed again before the next
        # read), and the motion is stopped under it, the latch locked
        # first; or the lid opens as the run ends, and the latch is locked
        # there. The job is canceled, nothing resumed or unlocked, and no
        # pause reported.
        def opens(steps):
            SW._edge(InputSwitch.SW_DOORS, False)

        def opens_and_closes(steps):
            SW._edge(InputSwitch.SW_DOORS, False)
            SW._edge(InputSwitch.SW_DOORS, True)

        def opens_as_it_ends(steps):
            CNC._reads_left = 1             # the run's next state read is its end
            CNC.at_state_read = lambda: SW._edge(InputSwitch.SW_DOORS, False)
        for name, at_backward, after in (
                ('the lid open', opens, [('laser_latch', 1), ('stop', 1)]),
                ('the lid opened and closed', opens_and_closes,
                 [('laser_latch', 1), ('stop', 1)]),
                ('the lid opening as the run ends', opens_as_it_ends, [('laser_latch', 1)])):
            with self.subTest(name):
                self.setUp()
                clock = MachineClock(self, self.m)
                resume = CNC.resume
                self.addCleanup(vars(CNC).pop, 'resume', None)

                def backward_then(steps, resume=resume, at_backward=at_backward):
                    resume(steps)
                    if steps < 0:
                        at_backward(steps)
                CNC.resume = backward_then
                clock.press(0.05)
                aborted = self.m._run_loop(pausable=True)
                vars(CNC).pop('resume', None)
                self.assertTrue(aborted)
                self.assertTrue(self.m._running_action_cancelled)
                w = CNC.writes
                back = w.index(('resume', -2000))
                self.assertEqual(w[back + 1:back + 1 + len(after)], after)
                self.assertFalse([x for x in w if x[0] == 'resume' and x[1] > 0])
                self.assertNotIn(('laser_latch', 0), w)
                self.assertEqual(job_events(), [])

    def test_a_run_the_lid_does_not_gate_retraces_and_resumes_with_the_lid_open(self):
        # A hunt (not lid-gated) and a park ignore the lid: held on the
        # cooling verdict, the backward run plays out under an open lid, no
        # stop is written for it, and the job resumes when the hold lifts.
        for name, kw in (('a hunt', {'lid_gated': False}), ('a park', {'park': True})):
            with self.subTest(name):
                self.setUp()
                resume = CNC.resume
                self.addCleanup(vars(CNC).pop, 'resume', None)

                def lid_then_release(steps, resume=resume):
                    resume(steps)
                    if steps < 0:
                        SW._edge(InputSwitch.SW_DOORS, False)
                        COOL._hold = False          # the engine lifts its hold
                    else:
                        CNC._reads_left = CNC.run_reads = 2     # then the program ends
                CNC.resume = lid_then_release
                COOL.armed = True
                COOL._hold = True                   # the engine holds the job
                end = threading.Timer(3.0, lambda: setattr(CNC, '_reads_left', 1))
                end.start()
                try:
                    self.m._run_loop(**kw)
                finally:
                    end.cancel()
                    vars(CNC).pop('resume', None)
                w = CNC.writes
                back = w.index(('resume', -2000))
                self.assertIn(('resume', 1950), w[back:])
                self.assertNotIn(('stop', 1), w[back:])
                self.assertFalse(self.m._running_action_cancelled)

    def test_service_cancel_while_paused(self):
        SW.press(delay=0.05)
        threading.Timer(0.4, lambda: setattr(self.m, '_running_action_cancelled', True)).start()
        aborted = self.m._run_loop(pausable=True)
        self.assertTrue(aborted)
        self.assertEqual(job_events(), ['print:paused'])

    def test_pause_at_program_end_finishes(self):
        # The decel lands on the program's last byte: no backtrack, done.
        # Machine time keeps the program's end ahead of the press.
        clock = MachineClock(self, self.m)

        def end_then_press():
            # One step: the program's end, then the press on it.
            CNC.processed = CNC.total
            SW._edge(InputSwitch.SW_BUTTON, True)
            SW._edge(InputSwitch.SW_BUTTON, False)
        clock.at(0.05, end_then_press)
        aborted = self.m._run_loop(pausable=True)
        self.assertFalse(aborted)
        self.assertNotIn(('resume', -2000), CNC.writes)
        self.assertEqual(job_events(), [])

    def test_the_pause_is_reported_once_the_retrace_has_played_out(self):
        # A backward run slower than the stop: the app hears of the pause
        # only once the kernel is idle again, never under the retrace.
        clock = MachineClock(self, self.m)
        CNC.backtrack_reads = 50
        left = []
        send = machine_mod.send_wss_event
        self.addCleanup(setattr, machine_mod, 'send_wss_event', send)

        def record(q, action_id, event):
            if event == 'print:paused':
                left.append(CNC._reads_left)
            send(q, action_id, event)
        machine_mod.send_wss_event = record
        clock.press(0.05)
        clock.at(3.0, lambda: setattr(self.m, '_running_action_cancelled', True))
        self.m._run_loop(pausable=True)
        self.assertEqual(left, [0])

    def test_the_retrace_walks_what_the_ring_holds_and_leads_by_it(self):
        # With the factory distances (2000 back, a 1950 lead: a 50-tick
        # overlap), each row is what the ring offers and the writes the
        # retrace and the resume make. The lead clears the resume's
        # acceleration with one ramp interval to spare: 424 + 100 ticks at
        # 10 kHz and the default ramp, 3091 + 282 at a 28160 Hz print tick,
        # where the backtrack is lengthened to cover it. A short history
        # shortens the retrace and the lead with it, down to that minimum;
        # shorter than the minimum, or a backtrack refused, on both reads of
        # the history, or a tick or a play position that cannot be read (no
        # backward run asked for), and there is no resume
        # (None: the job is canceled at the pause). A short read or a
        # refusal reads the history again and asks once more. No readback
        # asks for the distance the lead needs, at any tick, and lets the
        # kernel refuse it. The job here holds no power bytes, so the lead's
        # bytes are its ticks; with no count of them, the lead is twice the
        # ticks (the engine plays at most two bytes in one tick), and a
        # history of 1000 is too short at 10 kHz.
        def no_count():
            self.m._feeder = None
            CNC.backtrack_budget = 1000

        def no_readback_at_28160():
            CNC._step_freq = 28160
            CNC.max_backtrack_error = OSError(2, 'ENOENT')

        def refuse_backward(times):
            def arrange():
                orig = CNC.resume
                left = [times]

                def resume(steps):
                    if steps < 0 and left[0] > 0:
                        left[0] -= 1
                        raise OSError(1, 'EPERM')
                    orig(steps)
                CNC.resume = resume
            return arrange
        rows = (
            ('backtrack refused twice', refuse_backward(2), []),
            ('backtrack refused once', refuse_backward(1),
             [('resume', -2000), ('resume', 1950)]),
            ('short history', lambda: setattr(CNC, 'backtrack_budget', 560),
             [('resume', -560), ('resume', 524)]),
            ('history shorter than the minimum', lambda: setattr(CNC, 'backtrack_budget', 523),
             []),
            ('no history', lambda: setattr(CNC, 'backtrack_budget', 0), []),
            ('history read short once', lambda: setattr(CNC, 'backtrack_budgets', [0]),
             [('resume', -2000), ('resume', 1950)]),
            ('no readback', lambda: setattr(CNC, 'max_backtrack_error', OSError(2, 'ENOENT')),
             [('resume', -2000), ('resume', 1950)]),
            ('a 28160 Hz print', lambda: setattr(CNC, '_step_freq', 28160),
             [('resume', -3423), ('resume', 3373)]),
            ('no readback at a 28160 Hz print', no_readback_at_28160,
             [('resume', -3423), ('resume', 3373)]),
            ('no tick', lambda: setattr(CNC, 'step_freq_error', OSError(5, 'EIO')), []),
            ('no power-byte count', no_count, []),
            ('no play position', lambda: setattr(CNC, 'position_error', OSError(5, 'EIO')), []),
        )
        self.addCleanup(setattr, self.m, '_feeder', None)
        try:
            for name, arrange, writes in rows:
                with self.subTest(name):
                    CNC.__init__()
                    CNC.processed, CNC.total = 50000, 10 ** 6
                    self.m._feeder = counted_feeder(bytes([STEP]) * 100000)
                    self.m._dark_to = None      # each row a run's first pause
                    vars(CNC).pop('resume', None)
                    arrange()
                    ok, lead = self.m._retrace(2000, 50)
                    self.assertTrue(ok)
                    if lead is not None:
                        self.assertTrue(self.m._resume_retraced(lead))
                    self.assertEqual(CNC.writes, writes)
                    self.assertEqual(lead is None, not writes)
        finally:
            vars(CNC).pop('resume', None)

    def test_a_power_dense_lead_holds_its_ticks_in_step_bytes(self):
        # A raster stream as dense in power bytes as the count allows for:
        # 128 of every 256 bytes, ahead of the step bytes. The kernel counts
        # the lead in bytes, and the step bytes in the window the resume
        # plays must cover the minimum in ticks, at the captured Plus tick
        # and at the ramps the GRBL controller leaves (x16, x32). The beam
        # comes back on the overlap before where a lead of everything the
        # first backward run retraced would end, or later where the window
        # needs it, never past that point; so also with only just enough
        # history. The window is the one the resume plays: from where the
        # engine's backward run ended, its deceleration tail timed as the
        # engine plays it (retrace_on). Thirty power bytes just inside that
        # window lengthen the lead past what was retraced less the overlap.
        # Where the window needs more than was retraced (dense until 3500
        # bytes before the stop), one more backward run makes the room:
        # with no history readback too, and with just the history it
        # needs, but not with a byte less. Past 4 GiB of payload the
        # engine's 32-bit counter has wrapped, and the window is the job's
        # own: an index emulated without 4 GiB of data, dense past the wrap
        # and sparse below it.
        dense = (bytes([POWER]) * 128 + bytes([STEP]) * 128) * 800
        at = 102436
        tick = 28160
        cluster = (bytes([STEP]) * (at - 6767) + bytes([POWER]) * 30
                   + bytes([STEP]) * 100000)
        extra = dense[:at - 3500] + bytes([STEP]) * 100000
        self.addCleanup(setattr, self.m, '_feeder', None)

        def probe(stream):
            """The backward runs a retrace with plenty of history makes."""
            retrace_on(self.m, stream, at, tick, 125000)
            return list(CNC.runs)
        single, double = probe(dense), probe(extra)
        self.assertEqual((len(single), len(double)), (1, 2))
        walked = double[0][0] - double[0][2]
        for name, stream, ramp, budget, runs in (
                ('the default ramp', dense, 125000, 10 ** 6, 1),
                ('the x16 GRBL ramp', dense, 250000, 10 ** 6, 1),
                ('the x32 GRBL ramp', dense, 500000, 10 ** 6, 1),
                ('just enough history', dense, 125000, single[0][1], 1),
                ("power bytes just inside the resume's window", cluster, 125000, 10 ** 6, 1),
                ("the resume's window denser than the stop's", extra, 125000, 10 ** 6, 2),
                ('no history readback', extra, 125000, None, 2),
                ('just the history the extra run needs', extra, 125000,
                 walked + double[1][1], 2)):
            with self.subTest(name):
                ok, lead = retrace_on(self.m, stream, at, tick, ramp, budget)
                self.assertTrue(ok)
                self.assertIsNotNone(lead)
                self.assertIsNone(misjudged(self.m, stream, tick, ramp, lead))
                self.assertEqual(len(CNC.runs), runs)
        with self.subTest('a byte less history than that'):
            ok, lead = retrace_on(self.m, extra, at, tick, 125000, walked + double[1][1] - 1)
            self.assertTrue(ok)
            self.assertIsNone(lead)
            self.assertEqual([w[0] for w in CNC.writes], ['resume'])
            self.assertLess(CNC.writes[0][1], 0)             # the backward run, no resume

        class DenseFrom:
            """A record per block: ``value`` (the count 128, the first power
            byte's offset 0, the last's 127) from block ``first`` on."""
            def __init__(self, first, value=128):
                self.first = first
                self.value = value

            def __getitem__(self, block):
                return self.value if block >= self.first else 0
        with self.subTest('past 4 GiB of payload'):
            wrap = 1 << 32
            CNC.__init__()
            CNC._step_freq, CNC.processed, CNC.total = tick, at, 10 ** 6   # job at wrap + at
            CNC.stream = dense             # the bytes by counter value: the same phase
            feeder = counted_feeder(b'')
            feeder._power_counts = DenseFrom(wrap // 256)
            feeder._power_first = DenseFrom(wrap // 256, 0)
            feeder._power_last = DenseFrom(wrap // 256, 127)
            self.m._feeder = feeder
            # The engine 100 bytes into a chunk the ring took and the
            # feeder has yet to count, and the usual way round.
            feeder._indexed = wrap + at - 100
            self.assertEqual(self.m._played(), wrap + at)
            feeder._indexed = wrap + 2 * at
            self.assertEqual(self.m._played(), wrap + at)
            ok, lead = self.m._retrace(2000, 50)
            CNC._walked()
            self.assertTrue(ok)
            self.assertIsNotNone(lead)
            start = wrap + CNC.processed
            steps = sum(1 for x in range(start, start + lead) if x % 256 >= 128)
            self.assertGreaterEqual(steps, machine_mod.resume_lead_min(tick, 125000))

    def test_a_dense_raster_resumes_from_every_stop_phase(self):
        # The lead a window needs swings with where in a raster's 256-byte
        # period it starts, and the resume's window starts where the
        # engine's backward run ended, a deceleration tail behind the one
        # the retrace was sized on (and longer over power bytes, which a
        # backward run plays at no tick). Where that window needs more than
        # was retraced, one more backward run, for the shortfall and the
        # overlap, makes the room: from each of the 256 stop phases of a
        # raster with half its bytes power bytes, at 28160 Hz at the default
        # ramp and the GRBL ramps, and at 10 kHz, the job resumes, judged on
        # where the engine's runs ended (misjudged). One extra run at most:
        # where the window it leaves is still short (three power bytes in
        # four, behind a sparse stretch), the job is canceled at the pause.
        dense = (bytes([POWER]) * 128 + bytes([STEP]) * 128) * 800
        feeder = counted_feeder(dense)
        self.addCleanup(setattr, self.m, '_feeder', None)
        failed = {}
        for tick, ramp in ((28160, 125000), (28160, 250000), (28160, 500000), (10000, 125000)):
            for stop in range(102400, 102400 + 256):
                ok, lead = retrace_on(self.m, dense, stop, tick, ramp, feeder=feeder)
                why = ('canceled' if not ok or lead is None
                       else misjudged(self.m, dense, tick, ramp, lead))
                if why:
                    failed.setdefault((tick, ramp, why), []).append(stop % 256)
        with self.subTest('every stop phase'):
            self.assertEqual({k: len(v) for k, v in failed.items()}, {})
        with self.subTest('still short after one extra run'):
            three = (bytes([POWER]) * 192 + bytes([STEP]) * 64) * 800
            ok, lead = retrace_on(self.m, three[:102436 - 5100] + bytes([STEP]) * 100000,
                                  102436, 28160, 125000)
            self.assertTrue(ok)
            self.assertIsNone(lead)
            self.assertEqual([kind for kind, _ in CNC.writes], ['resume', 'resume'])
            self.assertTrue(all(n < 0 for _, n in CNC.writes))   # two backward runs

    def test_every_byte_of_the_overlap_plays_at_its_own_power(self):
        # A backward run applies no power byte and a resume keeps the duty
        # in force (sdma.asm do_power; cnc.c cnc_backtrack, cnc_resume), so
        # a resume starts at the duty the job stopped at, and its lead plays
        # its own power bytes forward, dark. A cut at 20 since byte 1000,
        # its power set to 100 at the stop less 20 bytes: inside the overlap,
        # with no power byte in the plain lead. Each overlap byte must play
        # at the power its own place sets (20 before the change, 100 after),
        # never at the 100 the job stopped at, so one more backward run,
        # dark, reaches the power byte at 1000 and the lead replays it: also
        # where that run ends on its waypoint, the lead starting on the power
        # byte itself. A second pause inside the last resume's lead comes
        # back on where that lead ended, and the overlap is judged from
        # there: holding the change, it takes the extra run; with the change
        # before that lead's end (the lead replays it), it takes none. Where
        # the window is short of what was retraced as well, the one extra
        # run covers both. An overlap with no power byte costs nothing more. The
        # job is canceled at the pause, dark, where the history is too short
        # for that run, where the power byte lies further back than a
        # backward run may reach (POWER_REACH_MAX: no long run is asked for,
        # and the retrace returns to the run loop at once), and where a stop
        # another writer makes under that run, or a fault there, ends it.
        FIRE_STEP, LOW, HIGH = 0x11, 0x80 | 20, 0x80 | 100

        def job(change_at, length=120000):
            body = bytearray(bytes([STEP]) * 1000 + bytes([LOW]) + bytes([FIRE_STEP]) * length)
            body[change_at] = HIGH
            return bytes(body)

        def last_power(stream, lo, hi):
            for i in range(hi - 1, lo - 1, -1):
                if stream[i] & 0x80:
                    return stream[i] & 0x7f
            return None

        def wrong_bytes(stream, stop, start, lead):
            """The overlap's FIRE bytes whose duty played (the last power
            byte the resume replayed before them, else the one in force at
            the stop) is not the duty their place in the job sets."""
            return [x for x in range(start + lead, stop) if stream[x] == FIRE_STEP
                    and (last_power(stream, start, x) or last_power(stream, 0, stop))
                    != last_power(stream, 0, x)]
        self.addCleanup(setattr, self.m, '_feeder', None)
        stop = 7000
        changed = job(stop - 20)
        # At 28160 Hz, the window the resume plays short of what was
        # retraced as well: power bytes (at the same 20) fill the block the
        # first backward run ends in, to two bytes before its end, about
        # half the block, and the window's count takes them to be inside
        # it. The power byte is 2 bytes back and the shortfall over a hundred:
        # the one extra run covers both.
        fast = 20000
        while True:
            retrace_on(self.m, job(fast - 20, 40000), fast, 28160, 125000)
            first_end = CNC.runs[0][2]
            if 120 <= first_end % 256 <= 136:
                break
            fast += 37
        short = bytearray(job(fast - 20, 40000))
        base = first_end - first_end % 256
        short[base:first_end - 1] = bytes([LOW]) * (first_end - 1 - base)
        short = bytes(short)
        for name, stream, at, tick, kw, runs in (
                ('a power byte in the overlap', changed, stop, 10000, {}, 2),
                ('the extra run ending on its waypoint', changed, stop, 10000, {'exact': True}, 2),
                ("a second pause inside the last resume's lead", changed, stop, 10000,
                 {'dark_to': stop - 200}, 2),
                ("a second pause, the change before the last lead's end", job(6700), stop,
                 10000, {'dark_to': 6800}, 1),
                ('the window short as well', short, fast, 28160, {}, 2),
                ('no power byte in the overlap', job(stop + 100), stop, 10000, {}, 1)):
            with self.subTest(name):
                ok, lead = retrace_on(self.m, stream, at, tick, 125000, **kw)
                self.assertTrue(ok)
                self.assertIsNotNone(lead)
                start = CNC.processed
                self.assertLess(start + lead, at)                # an overlap to judge
                self.assertEqual(wrong_bytes(stream, at, start, lead), [])
                self.assertEqual(len(CNC.runs), runs)
                if kw.get('exact'):
                    self.assertEqual(start, 1000)               # the lead starts on it
        far = 300000
        for name, stream, at, kw, want_ok in (
                ('too little history for the extra run', changed, stop,
                 {'budgets': [10 ** 6, 100]}, True),
                ('a power byte further back than a backward run may reach',
                 job(far - 20, far + 10000), far, {}, True),
                ('a stop under the extra run', changed, stop, {'acts': {2: 'stopped short'}}, True),
                ('a fault under the extra run', changed, stop, {'acts': {2: 'fault'}}, False)):
            with self.subTest(name):
                ok, lead = retrace_on(self.m, stream, at, 10000, 125000, **kw)
                self.assertEqual(ok, want_ok)
                self.assertIsNone(lead)
                self.assertTrue(all(n < 0 for kind, n in CNC.writes if kind == 'resume'))
                if at == far:
                    self.assertEqual(CNC.writes, [('resume', -2000)])   # no extra run
        with self.subTest('the lid opening under the extra run'):
            # Watched as the run is: the latch locked, the motion stopped
            # under the run, the job canceled, nothing unlocked or resumed.
            self.addCleanup(SW.__init__)
            self.m._running_action_cancelled = False
            ok, lead = retrace_on(self.m, changed, stop, 10000, 125000,
                                  acts={2: 'lid opens'})
            self.assertTrue(ok)
            self.assertIsNone(lead)
            self.assertTrue(self.m._running_action_cancelled)
            extra = [w for w in CNC.writes if w[0] == 'resume'][1]
            self.assertEqual(CNC.writes[CNC.writes.index(extra) + 1:],
                             [('laser_latch', 1), ('stop', 1)])

    def test_a_pause_key_outside_the_panels_range_takes_its_default(self):
        # forgectrl's settings take 500 to 30000 for both keys and show any
        # other stored value, a non-number included, as unset; the client
        # runs with the default then.
        conf = machine_mod._conf_float
        self.addCleanup(setattr, machine_mod, '_conf_float', conf)
        for stored, ticks in (({'cloud_pause_backtrack_ticks': 499,
                                'cloud_resume_lead_ticks': 30001}, (2000, 1950)),
                              ({'cloud_pause_backtrack_ticks': 500,
                                'cloud_resume_lead_ticks': 30000}, (500, 30000)),
                              ({'cloud_pause_backtrack_ticks': float('nan'),
                                'cloud_resume_lead_ticks': float('inf')}, (2000, 1950))):
            with self.subTest(stored=stored):
                machine_mod._conf_float = lambda key, default: stored.get(key, default)
                self.assertEqual(self.m._pause_ticks(), ticks)

    def test_a_pause_key_that_cannot_be_read_starts_nothing(self):
        # The keys are read before the run: a read that raises ends the
        # action with the kernel never asked to run.
        conf = machine_mod._conf_float
        self.addCleanup(setattr, machine_mod, '_conf_float', conf)

        def unreadable(key, default):
            if key.startswith('cloud_'):
                raise ValueError(key)
            return conf(key, default)
        machine_mod._conf_float = unreadable
        with self.assertRaises(ValueError):
            self.m._run_loop(pausable=True)
        self.assertNotIn(('run', 1), CNC.writes)


class ButtonWaitTests(unittest.TestCase):

    def setUp(self):
        CNC.__init__()
        SW.__init__()
        COOL.__init__()
        del EVENTS[:]
        self.m = make_machine()
        SW.handler = self.m._switch_event
        COOL.armed = True

    def test_press_ends_the_wait(self):
        del COOL.lamps[:]
        SW.press(delay=0.05)
        self.m._button_wait({'id': 42})
        self.assertFalse(self.m._running_action_cancelled)
        self.assertNotIn(('laser_latch', 1), CNC.writes)
        # it asks while it waits, and is armed once the press is taken
        self.assertEqual(COOL.lamps, [('press', 'arm'), ('armed', '')])

    def test_lid_open_cancels_the_wait(self):
        SW.open_lid(delay=0.05)
        self.m._button_wait({'id': 42})
        self.assertTrue(self.m._running_action_cancelled)
        self.assertIn(('laser_latch', 1), CNC.writes)
        self.assertFalse(COOL.armed)
        self.assertEqual(COOL.lamp, ('off', ''))

    def test_a_service_cancel_ends_the_wait_with_the_latch_locked(self):
        # The caller has unlocked the latch for the press; the service
        # cancels at 0.1, and the wait ends at its next pass, not at its
        # timeout, locked and disarmed.
        clock = MachineClock(self, self.m)
        CNC.latch = 0
        clock.at(0.1, lambda: setattr(self.m, '_running_action_cancelled', True))
        self.m._button_wait({'id': 42})
        self.assertLess(clock.elapsed, 0.25)
        self.assertEqual(CNC.latch, 1)
        self.assertFalse(COOL.armed)

    def test_interlock_open_cancels_the_wait(self):
        # The loop's level ends the wait at once, not the wait's own bound.
        self._short_timeout()
        clock = MachineClock(self, self.m)
        clock.at(0.05, lambda: SW._edge(InputSwitch.SW_INTERLOCK, True))
        self.m._button_wait({'id': 42})
        self.assertTrue(self.m._running_action_cancelled)
        self.assertIn(('laser_latch', 1), CNC.writes)
        self.assertLess(clock.elapsed, 0.2, 'the wait ran to its bound (%.3f s)' % clock.elapsed)

    def test_press_with_lid_open_does_not_arm(self):
        SW.word[InputSwitch.SW_DOORS] = False
        SW.press(delay=0.02)
        self.m._button_wait({'id': 42})
        self.assertTrue(self.m._running_action_cancelled)
        self.assertIn(('laser_latch', 1), CNC.writes)

    def _short_timeout(self):
        conf = machine_mod._conf_float
        self.addCleanup(setattr, machine_mod, '_conf_float', conf)
        machine_mod._conf_float = lambda key, default: (
            1.0 if key == 'laser_button_timeout_s' else conf(key, default))

    def test_a_button_held_before_the_wait_never_arms(self):
        # No edge arrives (the switch thread's path); the level reads
        # pressed from before the wait began and is never seen released,
        # so the wait runs out and relocks rather than arming on it.
        self._short_timeout()
        SW.word[InputSwitch.SW_BUTTON] = True
        self.m._button_wait({'id': 42})
        self.assertTrue(self.m._running_action_cancelled)
        self.assertIn(('laser_latch', 1), CNC.writes)
        self.assertFalse(COOL.armed)

    def test_a_level_after_a_release_still_arms(self):
        # The backstop for a gone switch thread: held, released, pressed
        # again, all as levels with no edge, and the wait ends on the press.
        self._short_timeout()
        SW.word[InputSwitch.SW_BUTTON] = True
        SW._later(0.2, lambda: SW.word.__setitem__(InputSwitch.SW_BUTTON, False))
        SW._later(0.4, lambda: SW.word.__setitem__(InputSwitch.SW_BUTTON, True))
        self.m._button_wait({'id': 42})
        self.assertFalse(self.m._running_action_cancelled)
        self.assertNotIn(('laser_latch', 1), CNC.writes)


class StartGateTests(unittest.TestCase):

    def setUp(self):
        CNC.__init__()
        SW.__init__()
        COOL.__init__()
        del EVENTS[:]
        self.m = make_machine()
        SW.handler = self.m._switch_event

    def test_an_open_enclosure_at_start_cancels_a_gated_job(self):
        # The lid (inactive = open) and the remote-interlock loop (active =
        # open) refuse the start the same way: canceled, nothing started.
        for code, val in ((InputSwitch.SW_DOORS, False), (InputSwitch.SW_INTERLOCK, True)):
            with self.subTest(switch=code.name):
                SW.__init__()
                self.m = make_machine()
                SW.word[code] = val
                self.m._motion({'id': 42, 'action_type': 'motion', 'motion_url': 'x'})
                self.assertTrue(self.m._running_action_cancelled)
                self.assertNotIn(('run', 1), CNC.writes)
                self.assertNotIn(('motor_lock', '0'), CNC.writes)

    def test_an_acknowledged_hunt_moves_nothing(self):
        # A GRBL homing session answers the service's hunt as done: no lens
        # home, no hunt file, no run. The lens reference is the runner's own,
        # after the session.
        homed = machine_mod.ZAxis.homed
        set_cfg('HOMING.HUNT_ACK_ONLY', True)
        try:
            self.m._hunt({'id': 42, 'action_type': 'hunt', 'motion_url': 'x'})
        finally:
            set_cfg('HOMING.HUNT_ACK_ONLY', False)
        self.assertEqual(machine_mod.ZAxis.homed, homed)
        self.assertNotIn(('run', 1), CNC.writes)
        self.assertNotIn(('motor_lock', '0'), CNC.writes)

    def _hunt_with_offset(self, motion=lambda msg, lid_gated: None, step=None):
        """A hunt with a home offset of 3 half-steps, its motion stood in
        for; returns the lens's reference count before it."""
        Z = machine_mod.ZAxis
        self.addCleanup(set_cfg, 'MOTION.Z_HOME_OFFSET', None)
        set_cfg('MOTION.Z_HOME_OFFSET', 3)
        del Z.moves[:]
        homed, Z.home_args = Z.homed, None
        self.m._motion = motion
        if step is not None:
            self.addCleanup(setattr, Z, 'step', Z.step)
            Z.step = step
        self.m._hunt({'id': 42, 'action_type': 'hunt', 'motion_url': 'x'})
        return homed

    def test_a_hunt_moves_the_lens_only_past_its_start_check_and_never_after_a_cancel(self):
        # A start check that refuses (a dead coolant sensor) moves the lens
        # not at all.
        self.addCleanup(setattr, machine_mod.temp_sensor.water_2, 'C', machine_mod.temp_sensor.water_2.C)
        machine_mod.temp_sensor.water_2.C = -273.15
        homed = self._hunt_with_offset()
        self.assertEqual((machine_mod.ZAxis.homed, machine_mod.ZAxis.moves), (homed, []))
        self.assertTrue(self.m._running_action_cancelled)
        # Past the check, the reference reads the cancel before every step;
        # a hunt whose motion was canceled (or refused) steps no offset
        # after it.
        machine_mod.temp_sensor.water_2.C = 20.0
        self.m._running_action_cancelled = False
        homed = self._hunt_with_offset(
            motion=lambda msg, lid_gated: setattr(self.m, '_running_action_cancelled', True))
        stop = machine_mod.ZAxis.home_args
        self.assertEqual(machine_mod.ZAxis.homed, homed + 1)
        self.assertTrue(stop())
        self.assertEqual(machine_mod.ZAxis.moves, [])
        # The start check does not read the lid: a lens-only hunt with the
        # lid open references the lens and steps its offset.
        SW.word[InputSwitch.SW_DOORS] = False
        self.m._running_action_cancelled = False
        homed = self._hunt_with_offset()
        self.assertEqual(machine_mod.ZAxis.homed, homed + 1)
        self.assertFalse(self.m._running_action_cancelled)
        self.assertEqual(len(machine_mod.ZAxis.moves), 4)
        # A reference its stop ended is a canceled hunt: no motion, no offset.
        SW.word[InputSwitch.SW_DOORS] = True
        machine_mod.ZAxis.home_raises = machine_mod.LensStopped('stopped')
        motions = []
        self._hunt_with_offset(motion=lambda msg, lid_gated: motions.append(msg))
        self.assertTrue(self.m._running_action_cancelled)
        self.assertEqual((motions, machine_mod.ZAxis.moves), ([], []))

    def test_the_home_offset_is_in_half_steps_and_ends_on_a_cancel(self):
        # The hunt's header leaves the lens in full-step mode: the offset
        # sets half-step first. A cancel ends it at its next step.
        Z = machine_mod.ZAxis
        self._hunt_with_offset()
        self.assertEqual(Z.moves, [('mode', machine_mod.Microstep.HALF)]
                         + [('step', machine_mod.Dir.Pos)] * 3)
        step = Z.step

        def canceling(d):
            step(d)
            self.m._running_action_cancelled = True
        self._hunt_with_offset(step=canceling)
        self.assertEqual(Z.moves, [('mode', machine_mod.Microstep.HALF),
                                   ('step', machine_mod.Dir.Pos)])

    def test_hunt_start_gate_ignores_the_lid(self):
        SW.word[InputSwitch.SW_DOORS] = False
        self.assertTrue(self.m._safe_to_move(lid_gated=False))
        self.assertFalse(self.m._safe_to_move(lid_gated=True))

    def test_a_kernel_that_is_not_idle_moves_nothing(self):
        # A job starts from an idle kernel only: not over a run still
        # playing, and not in a fault, gated on the lid or not.
        for state in (MachineState.RUNNING, MachineState.FAULT):
            with self.subTest(state.name):
                CNC.__init__()
                if state is MachineState.RUNNING:
                    CNC.run()
                else:
                    CNC._state = state
                self.assertFalse(self.m._safe_to_move(lid_gated=True))
                self.assertFalse(self.m._safe_to_move(lid_gated=False))

    def _coolant(self, c):
        self.addCleanup(setattr, machine_mod.temp_sensor.water_2, 'C', machine_mod.temp_sensor.water_2.C)
        machine_mod.temp_sensor.water_2.C = c

    def test_a_warm_loop_moves_whatever_a_seeded_start_limit_says(self):
        # The coolant's limits are the cooling engine's: a loop over the
        # engine's 33 C ceiling still moves (a print then waits on the
        # verdict), and the max_start_temp a seeded gfhome.conf carries, as
        # the string the parser gives, is read by nothing.
        self.addCleanup(set_cfg, 'THERMAL.MAX_START_TEMP', None)
        set_cfg('THERMAL.MAX_START_TEMP', '27')
        self._coolant(34.0)
        self.assertTrue(self.m._safe_to_move())

    def test_a_dead_coolant_sensor_does_not_move(self):
        # A dead or disconnected sensor reads the -273.15 sentinel, which
        # must not pass as cold enough: not for a job gated on the lid, and
        # not for a hunt's pulse file, which is not.
        self._coolant(-273.15)
        self.assertFalse(self.m._safe_to_move())
        self.assertFalse(self.m._safe_to_move(lid_gated=False))

    def test_a_configured_bound_out_of_its_range_falls_back(self):
        # forgefirm.conf's hold bound (60 to 7200 s) and button timeout (1 to
        # 3600 s): a value outside its range is the default, never itself.
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        conf = os.path.join(tmp.name, 'forgefirm.conf')
        self.addCleanup(setattr, machine_mod, 'MACHINE_CONF', machine_mod.MACHINE_CONF)
        machine_mod.MACHINE_CONF = conf
        for value, hold, button in (('10', 1800.0, 10.0), ('1000000', 1800.0, 300.0),
                                    ('0.5', 1800.0, 300.0), ('600', 600.0, 600.0)):
            with open(conf, 'w') as f:
                f.write('cloud_hold_max_s = %s\nlaser_button_timeout_s = %s\n' % (value, value))
            self.assertEqual(self.m._hold_max_s(), hold, value)
            self.assertEqual(self.m._button_timeout_s(), button, value)

    def test_a_coolant_sensor_that_cannot_be_read_does_not_move(self):
        # A PIC lost at run time answers EIO: the read is no reading, and
        # the start is refused, not crashed.
        self.addCleanup(setattr, machine_mod, 'temp_sensor', machine_mod.temp_sensor)
        for fault in (OSError(errno.EIO, 'EIO'), ValueError("invalid literal for int(): 'x'")):
            class Lost:
                @property
                def water_2(self, fault=fault):
                    raise fault
            machine_mod.temp_sensor = Lost()
            for lid_gated in (True, False):
                try:
                    safe = self.m._safe_to_move(lid_gated=lid_gated)
                except (OSError, ValueError) as e:
                    self.fail('the read escaped the gate: %r' % e)
                self.assertFalse(safe, fault)

    def _real_coolant(self, raw):
        self.addCleanup(setattr, machine_mod, 'temp_sensor', machine_mod.temp_sensor)
        machine_mod.temp_sensor = real_sensors(self, {'water_temp_2': raw})

    def test_an_open_coolant_sensor_does_not_move(self):
        # By the circuit an open thermistor pulls its input to the ADC's
        # rail, 1023, and the 16-bit attribute can carry a count past it:
        # a count of 1023 or more is no reading. 1332 is the first count
        # past the conversion's scale. Read through the real sensor, none
        # moves.
        for raw in ('1023', '1332', '65535'):
            with self.subTest(raw=raw):
                self._real_coolant(raw)
                self.assertFalse(self.m._safe_to_move())

    def test_a_refused_start_logs_the_phrases_forgetest_reads(self):
        # forgetest's cloud tests find a start refused for the coolant by
        # these two phrases on one line.
        self._real_coolant('3')
        with self.assertLogs('openglow', level='INFO') as logs:
            self.assertFalse(self.m._safe_to_move())
        self.assertTrue(any('coolant sensor reads invalid' in ln and 'unsafe to move' in ln
                            for ln in logs.output), logs.output)

    def test_a_shorted_coolant_sensor_does_not_move(self):
        # By the circuit a shorted thermistor reads 0, or a few counts over
        # it: 3 counts is about 371 C. Read through the real sensor, neither
        # is taken as a reading.
        for raw in ('0', '3'):
            with self.subTest(raw=raw):
                self._real_coolant(raw)
                self.assertFalse(self.m._safe_to_move())

    def test_the_line_between_a_reading_and_no_reading_is_0_c(self):
        # Through the real sensor: count 982 is +0.08 C and moves; 983 is
        # just under 0 C, the band an open sensor reads in, and does not.
        self._real_coolant('982')
        self.assertTrue(self.m._safe_to_move())
        self._real_coolant('983')
        self.assertFalse(self.m._safe_to_move())

    def test_the_line_between_a_reading_and_no_reading_is_100_c(self):
        # Through the real sensor: count 124 is 99.9 C and moves; 123 is
        # 100.3 C, the band a shorted sensor reads in, and does not.
        self._real_coolant('124')
        self.assertTrue(self.m._safe_to_move())
        self._real_coolant('123')
        self.assertFalse(self.m._safe_to_move())


class InitializeTests(unittest.TestCase):
    """What a client's or a homing runner's start writes."""

    def setUp(self):
        CNC.__init__()
        SW.__init__()
        COOL.__init__()
        del COOL.lamps[:]
        # The start's other writes land in the kernel's list, in order.
        for owner, name, fn in ((machine_mod, 'set_lid_led', lambda v: CNC.writes.append(('lid_led', v))),
                                (machine_mod.ZAxis, 'reset', lambda: CNC.writes.append(('z_reset', 1))),
                                (CNC, 'reset', lambda: CNC.writes.append(('reset', 1)))):
            patch = mock.patch.object(owner, name, fn)
            patch.start()
            self.addCleanup(patch.stop)
        self.m = make_machine()
        self.m._q_msg_tx = None

    def handed_over(self):
        """The runner's case: the GRBL controller handed it the brokered
        device."""
        self.m.homing_session = True
        patch = mock.patch.object(machine_mod, '_inherited_pulse_dev', lambda: object())
        patch.start()
        self.addCleanup(patch.stop)

    def test_the_latch_lock_is_the_first_write(self):
        CNC.latch = CNC.hw_latch = 0                # what a predecessor left
        self.m._initialize()
        self.assertEqual(CNC.writes[0], ('laser_latch', 1))
        self.assertEqual({w[0] for w in CNC.writes[1:4]}, {'lid_led', 'reset', 'z_reset'})
        self.assertFalse(self.m._reset_at_motion)       # the cloud client's start wrote them

    def test_a_homing_session_leaves_the_lamps_the_rail_and_the_step_settings_alone(self):
        # A camera home under the GRBL controller: the button is the
        # controller's, the lid lamp and the rail forgectrl's, through its
        # start, one motion it plays, and its cleanup's lamp. Its start
        # leaves the controller's step settings standing: a motion the
        # service asks for writes the session's own (FeederExitTests).
        self.handed_over()
        del COOL.lamps[:]
        self.m._initialize()
        CNC.run_reads = 3
        self.assertFalse(self.m._run_loop())
        self.m._lamp_show('off')
        self.assertEqual(CNC.writes[0], ('laser_latch', 1))
        self.assertEqual(COOL.lamps, [])
        self.assertNotIn('lid_led', [w[0] for w in CNC.writes])
        self.assertNotIn(('enable', 1), CNC.writes)
        self.assertNotIn(('reset', 1), CNC.writes)
        self.assertTrue(self.m._reset_at_motion)        # its motions write them

    def test_a_homing_session_run_by_hand_turns_the_rail_on(self):
        # No broker: the start's reset takes the rail down, and the session
        # enables it as the cloud client does.
        self.m.homing_session = True
        self.m._initialize()
        self.assertEqual(CNC.writes.count(('enable', 1)), 1)

    def test_a_homing_session_starts_only_from_an_idle_kernel(self):
        self.handed_over()
        for state in (MachineState.FAULT, MachineState.UNDERRUN):
            with self.subTest(state.name):
                CNC._state = state
                with self.assertRaises(RuntimeError):
                    self.m._initialize()
                self.assertNotIn(('enable', 1), CNC.writes)

    def test_a_fault_whose_lines_stay_asserted_stays_a_fault(self):
        CNC._state = MachineState.FAULT
        CNC.fault_held = True
        with self.assertLogs('openglow', level='ERROR') as logs:
            self.m._initialize()
        self.assertIs(CNC.state, MachineState.FAULT)
        self.assertEqual(CNC.writes.count(('enable', 1)), 1)
        self.assertTrue(any(r.levelname == 'ERROR' for r in logs.records), logs.output)

    def test_a_fault_cleared_at_the_start_is_logged_with_its_lines(self):
        CNC._state = MachineState.FAULT
        CNC.fault_lines = 'X-DRV Y-DRV'
        with self.assertLogs('openglow', level='WARNING') as logs:
            self.m._initialize()
        self.assertIs(CNC.state, MachineState.IDLE)
        self.assertEqual(CNC.writes.count(('enable', 1)), 1)
        self.assertTrue(any('X-DRV Y-DRV' in r.getMessage() for r in logs.records), logs.output)

    def test_the_cloud_client_on_the_brokered_device_clears_a_fault_the_same_way(self):
        # The cloud client under forgectrl, on the device it inherited: the
        # same one enable, and the cleared fault logged with its lines.
        patch = mock.patch.object(machine_mod, '_inherited_pulse_dev', lambda: object())
        patch.start()
        self.addCleanup(patch.stop)
        CNC._state = MachineState.FAULT
        CNC.fault_lines = 'X-DRV'
        with self.assertLogs('openglow', level='WARNING') as logs:
            self.m._initialize()
        self.assertIs(CNC.state, MachineState.IDLE)
        self.assertEqual(CNC.writes.count(('enable', 1)), 1)
        self.assertTrue(any('X-DRV' in r.getMessage() for r in logs.records), logs.output)


class TempLogTests(unittest.TestCase):

    def test_a_sensor_that_cannot_be_read_logs_as_none(self):
        # The temperatures a print logs (at its start, its end and after the
        # cool-down) never end it: a sensor with no node (the LM75 not bound)
        # and one whose read is not a number are None; a coolant count of 0
        # converts to the sentinel; the rest read.
        sensors = real_sensors(self, {'water_temp_1': '0', 'water_temp_2': '640', 'tec_temp': ''})
        temps = sensors.all
        self.assertIsNone(temps['chassis'])
        self.assertIsNone(temps['tec'])
        self.assertEqual(temps['water_1'].C, round(-273.15, 1))
        self.assertEqual(temps['water_2'].C, 27.0)

    def test_the_chassis_sensor_is_read_once_it_binds(self):
        # The LM75's node is found at each read: a chip that binds after
        # the client built its sensors is read.
        sensors = real_sensors(self, {})
        bind_lm75(23500)
        self.assertEqual(sensors.chassis.C, 23.5)


class ReturnHomeTests(unittest.TestCase):

    def setUp(self):
        CNC.__init__()
        SW.__init__()
        COOL.__init__()
        del EVENTS[:]
        self.m = make_machine()
        SW.handler = self.m._switch_event
        self.parks = []
        machine_mod.generate_linear_puls = lambda x, y, dev: self.parks.append((x, y))

    def tearDown(self):
        machine_mod.generate_linear_puls = lambda x, y, dev: None

    def test_park_clears_the_ring_before_it_runs(self):
        # The job did not play out (a print aborted mid-run, or one cancelled
        # at the button wait): what it left in the ring must not play ahead
        # of the park.
        CNC.xy_steps = (500, 300)
        CNC.run_reads = 3
        self.m._return_home(None)
        w = CNC.writes
        self.assertIn(('clear_pulse', 1), w)
        self.assertIn(('run', 1), w)
        self.assertLess(w.index(('clear_pulse', 1)), w.index(('run', 1)))
        self.assertEqual(self.parks, [(-500, -300)])
        self.assertEqual(job_events(), ['print:return_to_home:succeeded'])

    def test_a_park_after_a_28160_hz_print_runs_at_10_khz(self):
        # The park's program is counted in ticks: written at the print's
        # 28160 Hz it would cruise near 88 mm/s. It is written and run at
        # 10 kHz; a tick the kernel refuses parks nothing and claims no
        # success.
        CNC._step_freq = 28160
        CNC.xy_steps = (500, 300)
        CNC.run_reads = 3
        machine_mod.generate_linear_puls = lambda x, y, dev: self.parks.append((x, y, CNC.step_freq))
        self.m._return_home(None)
        self.assertEqual(self.parks, [(-500, -300, 10000)])
        self.assertEqual(job_events(), ['print:return_to_home:succeeded'])
        self.setUp()
        CNC._step_freq = 28160
        CNC.xy_steps = (500, 300)
        CNC.run_reads = 3
        self.addCleanup(vars(CNC).pop, 'set_step_freq', None)
        CNC.set_step_freq = mock.Mock(side_effect=OSError(errno.EBUSY, 'EBUSY'))
        self.m._return_home(None)
        self.assertEqual((self.parks, job_events()), ([], []))
        self.assertNotIn(('run', 1), CNC.writes)

    def test_a_dead_coolant_sensor_does_not_stop_the_park(self):
        # The start's sensor check is the start's: a print whose coolant
        # sensor died under it still parks.
        self.addCleanup(setattr, machine_mod.temp_sensor.water_2, 'C', machine_mod.temp_sensor.water_2.C)
        machine_mod.temp_sensor.water_2.C = -273.15
        CNC.xy_steps = (500, 300)
        CNC.run_reads = 3
        self.m._return_home(None)
        self.assertEqual(self.parks, [(-500, -300)])
        self.assertEqual(job_events(), ['print:return_to_home:succeeded'])

    def test_park_at_the_start_runs_nothing(self):
        # Cancelled before it moved (the button wait): the ring holds the
        # whole print; nothing may run, the head is already at the start.
        CNC.xy_steps = (0, 0)
        self.m._return_home(None)
        self.assertIn(('clear_pulse', 1), CNC.writes)
        self.assertNotIn(('run', 1), CNC.writes)
        self.assertEqual(self.parks, [])
        self.assertEqual(job_events(), ['print:return_to_home:succeeded'])

    def test_refused_clear_parks_nothing(self):
        # The kernel refuses the clear (still running): never park on top of
        # an uncleared ring, and never claim success.
        CNC.xy_steps = (500, 300)
        CNC.clear_error = OSError(1, 'EPERM')
        self.m._return_home(None)
        self.assertNotIn(('run', 1), CNC.writes)
        self.assertEqual(self.parks, [])
        self.assertEqual(job_events(), [])

    def test_a_kernel_that_is_not_idle_parks_nothing(self):
        # A fault refuses the park's run, and an underrun nothing
        # acknowledged refuses it too: the park ends there with no success,
        # no clear and no run, and the underrun gets the stop that
        # acknowledges it. So does every other state but idle: a kernel
        # still running, a disabled one, and one whose state cannot be read
        # each get the stop and no park.
        for state, acknowledged in ((MachineState.FAULT, False), (MachineState.UNDERRUN, True),
                                    (MachineState.RUNNING, True), (MachineState.DISABLED, True),
                                    (MachineState.UNKNOWN, True)):
            with self.subTest(state=state.name):
                self.setUp()
                MachineClock(self, self.m)          # a park that started would end at the horizon
                CNC.xy_steps = (500, 300)
                CNC._state = state
                CNC._reads_left = 10 ** 9           # a running kernel stays running
                self.m._return_home(None)
                self.assertNotIn(('clear_pulse', 1), CNC.writes)
                self.assertNotIn(('run', 1), CNC.writes)
                self.assertEqual(self.parks, [])
                self.assertEqual(job_events(), [])
                self.assertEqual(('stop', 1) in CNC.writes, acknowledged)

    def test_a_shutdown_that_lands_while_the_park_is_written_starts_no_run(self):
        # The stop signal's handler lands while the park's program is being
        # written: its stop finds the kernel idle. The run that would follow
        # is never asked for, and no success is reported.
        CNC.xy_steps = (500, 300)

        def build(x, y, dev):
            self.parks.append((x, y))
            self.m.stop_now(shutting_down=True)
        machine_mod.generate_linear_puls = build
        self.m._return_home(None)
        self.assertEqual(self.parks, [(-500, -300)])
        self.assertNotIn(('run', 1), CNC.writes)
        self.assertEqual(job_events(), [])
        # The handler's stop, and the park's own where it ends.
        self.assertEqual(CNC.writes.count(('stop', 1)), 2)

    def test_a_shutdown_mid_park_stops_the_park(self):
        # A park ignores the cancel and the lid, never the process going
        # down: it is stopped, and reports no success.
        CNC.xy_steps = (500, 300)
        clock = MachineClock(self, self.m)
        clock.at(0.25, lambda: setattr(self.m, '_shutting_down', True))
        self.m._return_home(None)
        self.assertIn(('stop', 1), CNC.writes)
        self.assertEqual(job_events(), [])

    def test_a_park_stopped_from_outside_reports_no_success(self):
        # The cooling engine or the supervisor stops the kernel mid-park:
        # idle, short of the park's program. No success; the print's own
        # outcome stands.
        CNC.xy_steps = (500, 300)
        clock = MachineClock(self, self.m)
        clock.at(0.25, CNC.outside_stop)
        self.m._return_home(None)
        self.assertEqual(CNC.writes.count(('run', 1)), 1)
        self.assertEqual(job_events(), [])
        self.assertFalse(self.m._running_action_cancelled)


class FeedWatchdogTests(unittest.TestCase):
    """A live feed that wedges must not be left to play the ring dry: the
    job is stopped and retraced while there is still history to retrace
    over, and picked back up if the feed catches up."""

    def setUp(self):
        CNC.__init__()
        SW.__init__()
        COOL.__init__()
        del EVENTS[:]
        del COOL.lamps[:]
        self.m = make_machine()
        SW.handler = self.m._switch_event
        COOL.armed = True                   # the engine has acknowledged the job's window
        self._stall, self._recover = machine_mod.FEED_STALL_S, machine_mod.FEED_RECOVER_S
        machine_mod.FEED_STALL_S = 0.2

    def tearDown(self):
        machine_mod.FEED_STALL_S = self._stall
        machine_mod.FEED_RECOVER_S = self._recover
        self.m._feeder = None

    def test_stalled_feed_holds_the_job_and_resumes_when_it_moves(self):
        machine_mod.FEED_RECOVER_S = 5.0
        feeder = FakeFeeder(written=1000)
        self.m._feeder = feeder
        SW._later(0.6, lambda: setattr(feeder, 'moving', True))
        SW._later(1.2, lambda: setattr(CNC, '_reads_left', 1))
        frames = queue.Queue()

        aborted = self.m._run_loop(pausable=True, progress=machine_mod._JobProgress(
            frames, 42, 'print:progress', 1000, interval=3600))

        self.assertFalse(aborted)
        self.assertFalse(self.m._running_action_cancelled)
        w = CNC.writes
        self.assertIn(('stop', 1), w)               # stopped before the ring ran dry
        self.assertIn(('resume', -2000), w)         # retraced like a pause
        self.assertIn(('resume', 1950), w)          # and led back on over cut ground
        self.assertEqual(job_events(), ['print:paused', 'print:resumed'])
        self.assertEqual(frames.qsize(), 4)         # start, hold, resume, end: as a pause reports

    def test_a_lit_feed_hold_resumes_only_on_a_press_that_reached_the_laser(self):
        # A print held for its feed. While it stands the board's button
        # latch is set with nothing seen (a lock this loop did not write):
        # when the feed moves again the job does not resume dark, its press
        # spent; it stays held on the verdict's terms for a new press.
        machine_mod.FEED_RECOVER_S = 5.0
        feeder = FakeFeeder(written=1000)
        self.m._feeder = feeder
        CNC.latch = CNC.hw_latch = 0
        self.m._press_live = True
        SW._later(0.5, lambda: setattr(CNC, 'hw_latch', 1))
        SW._later(0.6, lambda: setattr(feeder, 'moving', True))
        SW._later(1.4, lambda: setattr(self.m, '_running_action_cancelled', True))
        self.m._stop_count_start()      # the count its arm takes
        aborted = self.m._run_loop(pausable=True, lit=True)
        self.assertTrue(aborted)
        self.assertIn(('stop', 1), CNC.writes, 'the run started and was held for its feed')
        self.assertNotIn(('resume', 1950), CNC.writes, 'no lit resume')
        self.assertIn('resume', COOL.words, 'the press is asked for again')

    def test_a_lit_feed_hold_locks_before_its_stop_and_resumes_on_a_new_press(self):
        # A print whose feed stalls: the latch is locked before the stop, so
        # the deceleration plays dark, and the backward run with it. The
        # feed moves again at 0.6: the press is spent, so the latch is
        # unlocked and the button breathes, and the job resumes lit only on
        # the press at 0.9, taken with the latch unlocked.
        machine_mod.FEED_RECOVER_S = 5.0
        clock = MachineClock(self, self.m)
        feeder = FakeFeeder(written=1000)
        self.m._feeder = feeder
        CNC.latch = CNC.hw_latch = 0
        self.m._press_live = True
        before_press = []
        clock.at(0.6, lambda: setattr(feeder, 'moving', True))
        clock.at(0.85, lambda: before_press.append((('resume', 1950) in CNC.writes, CNC.latch)))
        clock.press(0.9)
        clock.at(1.2, lambda: setattr(CNC, '_reads_left', 1))
        self.m._stop_count_start()      # the count its arm takes
        aborted = self.m._run_loop(pausable=True, lit=True)
        self.assertFalse(aborted)
        w = CNC.writes
        self.assertLess(w.index(('laser_latch', 1)), w.index(('stop', 1)),
                        'the latch locked before the stop')
        self.assertLess(w.index(('stop', 1)), w.index(('resume', -2000)))
        self.assertEqual(before_press, [(False, 0)], 'unlocked and waiting for the press')
        self.assertEqual([s for s in CNC.starts if s[0] == 'resume'], [('resume', 0, 0)],
                         'the new press resumes it, with the hardware latch cleared')

    def test_feed_that_never_moves_cancels_the_job(self):
        machine_mod.FEED_RECOVER_S = 0.5
        self.m._feeder = FakeFeeder(written=1000)

        aborted = self.m._run_loop(pausable=True)

        self.assertTrue(aborted)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertIn(('stop', 1), CNC.writes)
        # Held, then given up on: the job never claims to have finished.
        self.assertEqual(job_events(), ['print:paused'])

    def test_a_ring_whose_room_cannot_be_read_is_not_a_stalled_feed(self):
        # An unreadable free counter is no room: the watchdog does not trip.
        clock = MachineClock(self, self.m)
        self.addCleanup(setattr, machine_mod, '_room_at', machine_mod._room_at)
        machine_mod._room_at = -1e9
        self.addCleanup(setattr, CNC, 'free', CNC.free)

        def unreadable(self):
            raise OSError(errno.EIO, 'EIO')
        with mock.patch.object(FakeCNC, 'free', property(unreadable), create=True):
            del CNC.__dict__['free']
            CNC.run_reads = 12                      # the program ends on its own
            self.m._feeder = FakeFeeder(written=1000)
            aborted = self.m._run_loop(pausable=True)
        self.assertFalse(aborted)
        self.assertNotIn(('stop', 1), CNC.writes)
        self.assertEqual(job_events(), [])

    def test_a_feed_that_keeps_stalling_cancels_the_job(self):
        # Three holds are ridden out; the fourth stall cancels the job: a
        # feed that keeps stalling is sawing the material.
        clock = MachineClock(self, self.m, horizon=20.0)
        self.addCleanup(setattr, machine_mod, '_room_at', machine_mod._room_at)
        machine_mod._room_at = -1e9
        machine_mod.FEED_RECOVER_S = 5.0
        feeder = FakeFeeder(written=1000)
        self.m._feeder = feeder
        for k in range(4):
            clock.at(0.6 + k, lambda: setattr(feeder, 'moving', True))
            clock.at(0.8 + k, lambda: setattr(feeder, 'moving', False))
        aborted = self.m._run_loop(pausable=True)
        self.assertTrue(aborted)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertEqual(job_events().count('print:paused'), 3)

    def test_a_full_ring_is_not_a_stalled_feed(self):
        # The feeder has written nothing for the whole run because there is
        # no room to write into. That is a healthy feed with a full window,
        # and stopping the job for it would be the watchdog inventing a
        # fault.
        CNC.free = 0
        CNC.run_reads = 12                          # the program ends on its own
        self.m._feeder = FakeFeeder(written=1000)

        aborted = self.m._run_loop(pausable=True)

        self.assertFalse(aborted)
        self.assertNotIn(('stop', 1), CNC.writes)
        self.assertEqual(job_events(), [])

    def test_a_slow_print_tick_is_not_a_stalled_feed(self):
        # At a 1 kHz print tick one 256 KiB chunk takes 262 s to drain, so a
        # healthy feeder shows no progress for that long with room appearing
        # in the ring. The watchdog waits out the chunk's drain time, not
        # FEED_STALL_S: 100 s of no progress here is no hold.
        CNC._step_freq = 1000
        feeder = FakeFeeder(written=1000)
        feeder.chunk = machine_mod.FEED_CHUNK
        self.m._feeder = feeder
        clock = MachineClock(self, self.m, horizon=110.0)
        clock.at(100.0, lambda: setattr(CNC, '_reads_left', 1))

        aborted = self.m._run_loop(pausable=True)

        self.assertFalse(aborted)
        self.assertNotIn(('stop', 1), CNC.writes)
        self.assertEqual(job_events(), [])

    def test_a_job_that_fits_the_ring_is_never_watched(self):
        # Nothing left to feed: end-of-data is the end of the job.
        CNC.run_reads = 12
        self.m._feeder = FakeFeeder(written=1000, finished=True)

        aborted = self.m._run_loop(pausable=True)

        self.assertFalse(aborted)
        self.assertNotIn(('stop', 1), CNC.writes)

    def test_a_press_while_held_for_the_feed_is_not_lost(self):
        # Pausing a job that is already stopped is not a thing the machine
        # can do, so the press waits for the resume and pauses then.
        machine_mod.FEED_RECOVER_S = 5.0
        feeder = FakeFeeder(written=1000)
        self.m._feeder = feeder
        SW.press(delay=0.6)                         # while the job is held
        SW._later(0.9, lambda: setattr(feeder, 'moving', True))
        SW.press(delay=1.8)                         # resume from that pause
        SW._later(2.4, lambda: setattr(CNC, '_reads_left', 1))

        aborted = self.m._run_loop(pausable=True)

        self.assertFalse(aborted)
        self.assertEqual(job_events(),
                         ['print:paused', 'print:resumed',    # the watchdog's hold
                          'print:paused', 'print:resumed'])   # the operator's press


class JobLifecycleTests(unittest.TestCase):
    """A print warms up before its first fire and rests after its last, and
    a header key nothing acts on is recorded rather than ignored."""

    def setUp(self):
        CNC.__init__()
        SW.__init__()
        COOL.__init__()
        COOL.set_armed(True)            # a print's warm-up runs in its armed session
        del EVENTS[:]
        self.m = make_machine()
        self.slept = []
        self._sleep = machine_mod.sleep
        machine_mod.sleep = lambda s: self.slept.append(s)

    def tearDown(self):
        machine_mod.sleep = self._sleep
        set_cfg('MOTION.WARM_UP_DELAY', None)
        set_cfg('MOTION.COOL_DOWN_DELAY', None)

    def test_the_factory_periods_are_the_defaults(self):
        # Nothing configured: the machine still does what the factory does,
        #.
        self.assertEqual(self.m._dwell('warm_up'), machine_mod.WARM_UP_DEFAULT_S)
        self.assertEqual(self.m._dwell('cool_down'), machine_mod.COOL_DOWN_DEFAULT_S)
        # Taken in slices, so the lid and a cancel are seen between them.
        self.assertAlmostEqual(sum(self.slept),
                               machine_mod.WARM_UP_DEFAULT_S + machine_mod.COOL_DOWN_DEFAULT_S)
        self.assertTrue(all(s <= machine_mod.DWELL_SLICE_S + 1e-9 for s in self.slept))

    def test_a_header_value_past_its_bound_is_clamped_to_it(self):
        # The download refuses a tick or an X or Y current outside the
        # captured band (gfutilities); what does reach the hardware is held
        # to each setting's own bounds either way.
        for header, want in (({'STfr': 0}, ('step_freq', 1000)),
                             ({'STfr': 10 ** 9}, ('step_freq', 200000)),
                             ({'XSrc': 5000}, ('x_current', 1023))):
            with self.subTest(header):
                del CNC.writes[:]
                self.m._config_from_pulse('run', header)
                self.assertEqual(CNC.writes, [want])

    def test_a_shutdown_ends_the_cool_down_at_its_next_slice(self):
        def sleep(s):
            self.slept.append(s)
            if len(self.slept) == 3:
                self.m._shutting_down = True
        machine_mod.sleep = sleep
        waited = self.m._dwell('cool_down')
        self.assertEqual(len(self.slept), 3)
        self.assertLess(waited, 1.0)

    def test_a_configured_period_wins_and_nonsense_falls_back(self):
        # A configured period wins; the zero the old sample shipped still
        # skips the hold, as the operator chose; nonsense falls back to the
        # factory period.
        for value, want in (('5', 5.0), (0, 0.0), ('soon', machine_mod.WARM_UP_DEFAULT_S)):
            with self.subTest(value=value):
                del self.slept[:]
                set_cfg('MOTION.WARM_UP_DELAY', value)
                self.assertEqual(self.m._dwell('warm_up'), want)
                self.assertAlmostEqual(sum(self.slept), want)

    def test_an_unhandled_header_key_is_a_gap(self):
        # ZZzz has no applier and no recorded reason: a gap. A key with a
        # recorded reason (DECLARED_IGNORED) has no applier either, and is
        # not one.
        declared = sorted(machine_mod.DECLARED_IGNORED)[0]
        header = {'STfr': 10000, 'AArd': 200, 'MCsn': 0, 'PDfm': 0,
                  declared: 1, 'ZZzz': 4242}
        self.assertEqual(self.m._log_header_gaps(header), ['ZZzz'])

    def test_applied_and_checked_keys_are_not_reported_as_gaps(self):
        # The motion keys have appliers, the serial and format are checked
        # before the ring is touched, and the lifecycle keys get a line of
        # their own: none of them is an unrecorded decision.
        header = {'STfr': 10000, 'AArd': 200, 'EFrd': 300, 'IFrd': 100,
                  'MCsn': 0, 'PDfm': 0, 'CFrh': 1, 'CCwp': 5000,
                  'CCrp': 10000, 'CCup': 1}
        self.assertEqual(self.m._log_header_gaps(header), [])

    def test_every_declared_key_has_a_reason_and_no_applier(self):
        applied = {k for k, s in machine_mod.MACHINE_SETTINGS.items()
                   if s.idle or s.run}
        for key, why in machine_mod.DECLARED_IGNORED.items():
            self.assertEqual(len(key), 4, key)
            self.assertTrue(why, key)
            self.assertNotIn(key, applied, key)
            self.assertNotIn(key, machine_mod.LIMIT_TAGS, key)
            self.assertNotIn(key, machine_mod.INERT_LIMIT_TAGS, key)


class LidLampTests(unittest.TestCase):
    """The action's settings reach the lid capture (BaseMachine.lamp_level's
    own cases are Glowforge-Utilities')."""

    def setUp(self):
        CNC.__init__()
        SW.__init__()
        COOL.__init__()
        del CAM.captures[:]
        del UPLOADS[:]
        self.m = make_machine()

    def lamp(self):
        self.assertEqual(len(CAM.captures), 1, CAM.captures)
        cam_sel, kw = CAM.captures[0]
        self.assertEqual(cam_sel, machine_mod.cam.GFCAM_LID)
        return kw.get('illumination')

    def test_lcfl_0_captures_the_bed_as_it_is_lit_and_the_image_still_goes_out(self):
        self.m._lid_image({'id': 3}, {'LCfl': 0})
        self.assertEqual(self.lamp(), 0)
        self.assertEqual(UPLOADS, [3])

    def test_a_sent_image_whose_copy_cannot_be_kept_still_stands(self):
        self.addCleanup(set_cfg, 'LOGGING.SAVE_SENT_IMAGES', None)
        self.addCleanup(set_cfg, 'LOGGING.DIR', None)
        set_cfg('LOGGING.SAVE_SENT_IMAGES', True)
        set_cfg('LOGGING.DIR', os.path.join(tempfile.gettempdir(), 'no-such-dir', 'x'))
        try:
            self.m._lid_image({'id': 3}, None)
        except OSError as e:
            self.fail('the copy that could not be kept failed the action: %s' % e)
        self.assertEqual(UPLOADS, [3])


class HeadCaptureTests(unittest.TestCase):
    """The measuring laser around a head capture, in the hardware machine
    and in the cloud client's machine, whose captures come from forgectrl.
    HCil 1072693248 is the value that lights it."""

    HCIL = {'HCil': 1072693248}

    def setUp(self):
        CNC.__init__()
        SW.__init__()
        COOL.__init__()
        del CAM.captures[:]
        del UPLOADS[:]
        del LEDS.emitters[:]
        self.m = make_machine()
        del LEDS.emitters[:]

    def forgectrl_machine(self, answer):
        """The cloud client's machine, each snapshot answered by `answer`
        (a status and a body, or an exception to raise)."""
        gfhome_module()
        import ffmachine
        from gfutilities.service import websocket
        import requests
        self.addCleanup(setattr, websocket, 'img_upload', websocket.img_upload)
        websocket.img_upload = lambda session, img, msg: UPLOADS.append(msg['id'])

        def get(url, timeout=None, **kw):
            if isinstance(answer, Exception):
                raise answer
            r = requests.Response()
            r.status_code, r._content = answer
            return r
        # The package here is the bare one the fakes stand in: give it the
        # machine its __init__ would export.
        with mock.patch.object(sys.modules['gfhardware'], 'Machine', Machine, create=True):
            cls = type(ffmachine.build_machine())

        class Answered(cls):
            def _snapshot(self, cam, lamp=None):
                with mock.patch.object(requests, 'get', get):
                    return cls._snapshot(cam, lamp)
        m = Answered()
        del LEDS.emitters[:]
        return m

    def test_a_capture_the_lid_refuses_never_lights_the_measuring_laser(self):
        SW.word[InputSwitch.SW_DOORS] = False
        for m in (self.m, self.forgectrl_machine((200, b'\xff\xd8jpeg'))):
            with self.subTest(machine=type(m).__name__):
                del LEDS.emitters[:]
                with self.assertRaises(machine_mod.cam.LidOpen):
                    m._head_image({'id': 5}, self.HCIL)
                self.assertNotIn(('lit', self.HCIL['HCil']), LEDS.emitters)
        self.assertEqual(CAM.captures, [])
        self.assertEqual(UPLOADS, [])

    def test_every_way_out_of_a_head_capture_leaves_the_emitters_off(self):
        def boom(cam_sel=1, **kw):
            raise OSError(errno.EIO, 'EIO')
        self.addCleanup(setattr, CAM, 'capture', CAM.capture)
        cases = [('direct, captured', self.m, None),
                 ('forgectrl, captured', self.forgectrl_machine((200, b'\xff\xd8jpeg')), None),
                 ('forgectrl, refused for the lid', self.forgectrl_machine((409, b'lid is open')),
                  machine_mod.cam.LidOpen),
                 ('forgectrl, no frame', self.forgectrl_machine((503, b'failed')), Exception)]
        for name, m, raises in cases:
            with self.subTest(name):
                del LEDS.emitters[:]
                if raises is None:
                    m._head_image({'id': 5}, self.HCIL)
                else:
                    with self.assertRaises(raises):
                        m._head_image({'id': 5}, self.HCIL)
                self.assertEqual(LEDS.emitters[0], ('lit', self.HCIL['HCil']), name)
                self.assertEqual(LEDS.emitters[-1], 'off', name)
        del LEDS.emitters[:]
        CAM.capture = boom
        with self.assertRaises(OSError):
            self.m._head_image({'id': 5}, self.HCIL)
        self.assertEqual(LEDS.emitters[-1], 'off')

    def test_a_snapshot_goes_to_forgectrl_whatever_proxy_the_environment_names(self):
        import http.server
        gfhome_module()
        import ffmachine

        class Forgectrl(http.server.BaseHTTPRequestHandler):
            def do_GET(self):
                self.send_response(200)
                self.send_header('Content-Length', '6')
                self.end_headers()
                self.wfile.write(b'\xff\xd8jpeg')

            def log_message(self, *a):
                pass
        srv = http.server.HTTPServer(('127.0.0.1', 0), Forgectrl)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        self.addCleanup(srv.server_close)
        self.addCleanup(srv.shutdown)
        with mock.patch.object(sys.modules['gfhardware'], 'Machine', Machine, create=True):
            cls = type(ffmachine.build_machine())
        self.addCleanup(set_cfg, 'FORGECTRL.URL', None)
        set_cfg('FORGECTRL.URL', 'http://127.0.0.1:%d' % srv.server_port)
        dead = 'http://127.0.0.1:9'     # nothing answers there
        import requests
        with mock.patch.dict(os.environ, {'http_proxy': dead, 'HTTP_PROXY': dead, 'all_proxy': dead,
                                          'ALL_PROXY': dead, 'no_proxy': '', 'NO_PROXY': ''}):
            try:
                got = cls._snapshot('lid')
            except requests.RequestException as e:
                got = e                 # the request went to the proxy the environment named
        self.assertEqual(got, b'\xff\xd8jpeg')

    def test_a_snapshot_forgectrl_does_not_deliver_fails_with_no_direct_capture(self):
        import requests
        for answer in ((503, b'snapshot capture failed'), (409, b'busy'), (200, b'not a jpeg'),
                       requests.ConnectionError('refused')):
            m = self.forgectrl_machine(answer)
            for capture in (m._lid_image, m._head_image):
                with self.subTest(answer=answer, capture=capture.__name__):
                    with self.assertRaises(Exception):
                        capture({'id': 5}, None)
        self.assertEqual(CAM.captures, [])
        self.assertEqual(UPLOADS, [])

    def test_a_stop_that_comes_while_the_laser_is_lit_ends_the_capture_dark(self):
        # The stop lands just as HCil lights the measuring laser: no capture
        # or snapshot follows, nothing is uploaded, and the laser goes out.
        self.addCleanup(setattr, machine_mod, 'set_head_led_from_pulse',
                        machine_mod.set_head_led_from_pulse)
        self.addCleanup(setattr, LEDS, 'set_head_led_from_pulse', LEDS.set_head_led_from_pulse)
        for flag in ('_shutting_down', '_running_action_cancelled'):
            holder = {}

            def lit_into_a_stop(v, flag=flag):
                LEDS.emitters.append(('lit', v))
                setattr(holder['m'], flag, True)
            machine_mod.set_head_led_from_pulse = lit_into_a_stop
            LEDS.set_head_led_from_pulse = lit_into_a_stop
            forgectrl = self.forgectrl_machine((200, b'\xff\xd8jpeg'))
            snapshots = []
            snapshot = forgectrl._snapshot
            forgectrl._snapshot = lambda cam, lamp=None: (snapshots.append(cam), snapshot(cam, lamp))[1]
            for m in (make_machine(), forgectrl):
                with self.subTest(flag=flag, machine=type(m).__name__):
                    m._running_action_cancelled = False
                    holder['m'] = m
                    del LEDS.emitters[:]
                    del CAM.captures[:]
                    with self.assertRaises(RuntimeError):
                        m._head_image({'id': 5}, self.HCIL)
                    self.assertEqual(LEDS.emitters, [('lit', self.HCIL['HCil']), 'off'])
                    self.assertEqual(CAM.captures, [])
            self.assertEqual(snapshots, [])
        self.assertEqual(UPLOADS, [])

    def test_a_head_image_taken_during_shutdown_is_not_uploaded(self):
        # A shutdown already begun lights nothing and captures nothing; one
        # that begins under the capture sends no image.
        machines = (self.m, self.forgectrl_machine((200, b'\xff\xd8jpeg')))
        for m in machines:
            with self.subTest(machine=type(m).__name__, shutdown='before'):
                del LEDS.emitters[:]
                del CAM.captures[:]
                m._shutting_down = True
                with self.assertRaises(RuntimeError):
                    m._head_image({'id': 5}, self.HCIL)
                self.assertNotIn(('lit', self.HCIL['HCil']), LEDS.emitters)
                self.assertEqual(CAM.captures, [])
                m._shutting_down = False
        self.addCleanup(setattr, CAM, 'capture', CAM.capture)

        def capture_into_shutdown(cam_sel=1, **kw):
            self.m._shutting_down = True
            return b''
        CAM.capture = capture_into_shutdown
        forgectrl = machines[1]
        snapshot = forgectrl._snapshot

        def snapshot_into_shutdown(cam, lamp=None):
            forgectrl._shutting_down = True
            return snapshot(cam, lamp)
        forgectrl._snapshot = snapshot_into_shutdown
        for m in machines:
            with self.subTest(machine=type(m).__name__, shutdown='during'):
                del LEDS.emitters[:]
                with self.assertRaises(RuntimeError):
                    m._head_image({'id': 5}, self.HCIL)
                self.assertEqual(LEDS.emitters[-1], 'off')
                m._shutting_down = False
        # A cancel under the capture sends no image either.

        def capture_into_cancel(cam_sel=1, **kw):
            self.m._running_action_cancelled = True
            return b''
        CAM.capture = capture_into_cancel

        def snapshot_into_cancel(cam, lamp=None):
            forgectrl._running_action_cancelled = True
            return snapshot(cam, lamp)
        forgectrl._snapshot = snapshot_into_cancel
        for m in machines:
            with self.subTest(machine=type(m).__name__, cancel='during'):
                m._running_action_cancelled = False
                with self.assertRaises(RuntimeError):
                    m._head_image({'id': 5}, self.HCIL)
        self.assertEqual(UPLOADS, [])


class ProgressTests(unittest.TestCase):
    """What the app's progress bar is told while a print runs.

    The frames go into a real queue and come back off it as the wire sees
    them, so the shape is checked rather than assumed. The one thing that
    must hold whatever the machine does: the bar divides by the job, and
    the job's length does not move even when the kernel's byte counter
    does.
    """

    def setUp(self):
        CNC.__init__()
        SW.__init__()
        COOL.__init__()
        del EVENTS[:]
        del COOL.lamps[:]
        self.m = make_machine()
        SW.handler = self.m._switch_event
        self.q = queue.Queue()

    def frames(self):
        out = []
        while not self.q.empty():
            out.append(json.loads(self.q.get_nowait()))
        return out

    def progress(self, total, interval=0.02, action_id=42):
        return machine_mod._JobProgress(self.q, action_id, 'print:progress',
                                        total, interval=interval)

    # -- the frame itself ----------------------------------------------

    def test_the_frame_is_the_one_the_factory_sends(self):
        CNC.run()                                  # a job under way
        CNC.processed, CNC.total = 994, 33291208
        CNC.xy_steps = (7, 9)
        self.progress(33291208).send(force=True)
        frame = self.frames()[0]
        self.assertEqual(frame['action_id'], 42)
        self.assertEqual(frame['progress'], 'print:progress')
        self.assertEqual(frame['current'], 994)
        # The progress frame is also the periodic settings report: these
        # are the job's own values, and the sensor tags stay out of it.
        self.assertEqual(frame['settings']['values'],
                         {'CAid': 42, 'CCbp': 994, 'CCst': 1, 'CCxp': 7,
                          'CCyp': 9})
        # A state that cannot be read goes out as a fault (3), never as idle (0).
        CNC._state = MachineState.UNKNOWN
        self.progress(33291208).send(force=True)
        self.assertEqual(self.frames()[0]['settings']['values']['CCst'], 3)

    def test_a_job_of_unknown_length_reports_position_without_a_total(self):
        # Better an honest position than a bar divided by a guess.
        self.progress(None).send(force=True)
        frame = self.frames()[0]
        self.assertNotIn('total', frame)
        self.assertIn('current', frame)

    def test_reporting_can_be_turned_off(self):
        self.progress(1000, interval=0).send(force=True)
        self.assertEqual(self.frames(), [])

    # -- what the bar divides by ----------------------------------------

    def test_the_bar_divides_by_the_job_not_the_kernel_counter(self):
        # A job longer than the ring is fed while it plays, so the kernel's
        # byte total climbs all job long. Dividing by it would leave the bar
        # near complete from the first frame to the last, which is the trap
        # the factory's own progress falls into. The job's length is what
        # the report divides by, and it does not move.
        job = 4000
        CNC.processed, CNC.total = 0, 1000
        CNC.run_reads = 10 ** 9

        def feed():
            for _ in range(20):
                CNC.total += 1000              # the ring is topped up
                CNC.processed += 200           # and played out
                time.sleep(0.01)
            CNC._reads_left = 1                # the program ends

        threading.Timer(0.05, feed).start()
        self.m._run_loop(pausable=True, progress=self.progress(job))

        frames = self.frames()
        self.assertGreater(len(frames), 2, 'no progress was reported')
        self.assertTrue(all(f['total'] == job for f in frames),
                        [f['total'] for f in frames])
        currents = [f['current'] for f in frames]
        self.assertEqual(currents, sorted(currents), currents)
        self.assertTrue(all(c <= job for c in currents), currents)
        # The last frame is the end of the job, not 12% of a moving total.
        self.assertEqual(currents[-1], job)

    def test_a_job_that_overruns_its_declared_length_still_ends_at_100(self):
        CNC.processed, CNC.total = 5000, 5000
        CNC.run_reads = 3
        with self.assertLogs(machine_mod.logger, level='WARNING'):
            prog = self.progress(4000)
            prog.send(force=True)
            prog.send(force=True)
        frames = self.frames()
        self.assertEqual([f['current'] for f in frames], [4000, 4000])
        # The raw byte position is still reported as itself.
        self.assertEqual(frames[0]['settings']['values']['CCbp'], 5000)

    # -- when it reports -------------------------------------------------

    def test_a_run_reports_at_its_start_and_at_its_end(self):
        CNC.processed, CNC.total = 0, 1000
        CNC.run_reads = 3
        self.m._run_loop(progress=self.progress(1000, interval=3600))
        frames = self.frames()
        # A long interval: only the phase changes reported.
        self.assertEqual(len(frames), 2, frames)
        self.assertEqual(frames[0]['current'], 0)
        self.assertEqual(frames[-1]['current'], 1000)

    def test_a_run_with_nothing_to_report_to_says_nothing(self):
        # A motion or a hunt is over before a first frame would land, and
        # the factory reports neither.
        CNC.run_reads = 3
        self.m._run_loop()
        self.assertEqual(self.frames(), [])


class FeederExitTests(unittest.TestCase):
    """A job longer than the ring keeps its feeder alive, parked on a full
    ring with the rest of the print in hand. Every way out of the job has
    to stop that feeder before the park clears the ring: a feeder left
    alive would refill the ring behind the clear, and the park (which
    ignores the lid and the cancel flag by design) would play the print's
    path. The whole job body runs here, against a feeder stand-in that
    records its stop among the kernel writes so the order can be checked."""

    class Source:
        body_size = 0
        program_size = 5000
        # What a scan of the whole stream finds: the first FIRE byte's
        # offset and the X and Y steps (the library's PayloadScan).
        found = types.SimpleNamespace(fire_at=None, xy_steps=0)

        def read(self, n):
            return b''

        # The stop each scan was given (scans), and a cancel that lands
        # while the stream is read (cancel_during: the case's machine).
        scans = None
        cancel_during = None

        def scan(self, should_stop=None):
            if self.scans is not None:
                self.scans.append(should_stop)
            if self.cancel_during is not None:
                self.cancel_during._running_action_cancelled = True
            if should_stop is not None and should_stop():
                return None
            return self.found

    class JobFeeder(FakeFeeder):
        """Records its stop among the cnc writes, as the order against the
        park's clear is the point."""

        def __init__(self, finished):
            FakeFeeder.__init__(self, written=100, finished=finished)
            self.stats = {}
            self.job_total = 5000
            self.live = False
            self.completes = False      # the feed finishes once declared live
            self.declare_error = None   # the declaration raises this

        def start(self):
            pass

        def wait_primed(self, timeout=120.0):
            return True

        def declare_live_feed(self):
            if self.declare_error is not None:
                raise self.declare_error
            self.live = True
            if self.completes:
                self.finished = True

        def settle(self, timeout=60.0):
            self.settled = True
            return True

        def stop(self, timeout=5.0):
            FakeFeeder.stop(self, timeout)
            CNC.writes.append(('feeder_stop', 1))

    def setUp(self):
        CNC.__init__()
        SW.__init__()
        COOL.__init__()
        del EVENTS[:]
        self.m = make_machine()
        SW.handler = self.m._switch_event
        self.feeder = None
        self.long_job = True
        self.feed_completes = False
        self.declare_error = None
        self.found = self.Source.found
        self.scans = []
        self.cancel_during = None
        self.header = {'STfr': 10000}
        self._fetch = machine_mod.fetch_motion
        self._feeder_cls = machine_mod.PulseFeeder
        self._sleep = machine_mod.sleep
        self._conf = machine_mod._conf_float
        self.downloads = []

        self.download_calls = []

        def fetch(*args, **kwargs):
            # Where the kernel's writes stood when the download ran, and
            # what the download was told to ask.
            self.download_calls.append((args, kwargs))
            self.downloads.append((len(CNC.writes), kwargs.get('should_stop')))
            source = self.Source()
            source.found = self.found
            source.scans = self.scans
            source.cancel_during = self.cancel_during
            return {'header_data': dict(self.header)}, source
        machine_mod.fetch_motion = fetch
        machine_mod.PulseFeeder = self._make_feeder
        machine_mod.sleep = lambda s: None
        self.parks = []
        machine_mod.generate_linear_puls = lambda x, y, dev: self.parks.append((x, y))

    def tearDown(self):
        machine_mod.fetch_motion = self._fetch
        machine_mod.PulseFeeder = self._feeder_cls
        machine_mod.sleep = self._sleep
        machine_mod._conf_float = self._conf
        machine_mod.generate_linear_puls = lambda x, y, dev: None

    def _make_feeder(self, source, dev, fire_allowed=True):
        self.fire_allowed = fire_allowed
        self.feeder = self.JobFeeder(finished=not self.long_job)
        self.feeder.completes = self.feed_completes
        self.feeder.declare_error = self.declare_error
        return self.feeder

    @staticmethod
    def _print():
        return {'id': 42, 'action_type': 'print', 'motion_url': 'x'}

    def test_the_client_calls_fetch_motion_as_the_library_takes_it(self):
        # The call binds to the library's own fetch_motion: a pairing with a
        # Glowforge-Utilities that lacks a keyword fails here, not on a print.
        import inspect
        from gfutilities.service import websocket as gfu_websocket
        fetch = machine_mod.fetch_motion

        def loading(*a, **kw):
            got = fetch(*a, **kw)
            self.m._running_action_cancelled = True     # the job ends at once
            return got
        machine_mod.fetch_motion = loading
        self.m._motion_locked({'id': 42, 'action_type': 'motion', 'motion_url': 'x'}, None)
        args, kwargs = self.download_calls[0]
        try:
            inspect.signature(gfu_websocket.fetch_motion).bind(*args, **kwargs)
        except TypeError as e:
            self.fail('the client calls fetch_motion as the library does not take: %s' % e)

    def test_the_download_ends_on_a_cancel_and_the_lens_waits_for_it(self):
        # A cancel or a shutdown reaches a download in progress, and the
        # lens joins the pulse path at its drive current only after it.
        fetch = machine_mod.fetch_motion

        def loading(*a, **kw):
            got = fetch(*a, **kw)
            self.m._running_action_cancelled = True     # the job ends at once
            return got
        machine_mod.fetch_motion = loading
        url = 'https://storage.example/job?Signature=SECRET'
        with self.assertLogs('openglow', level='INFO') as logs:
            self.m._motion_locked({'id': 42, 'action_type': 'motion', 'motion_url': url}, None)
        # The signed URL's query is a credential: never in the log.
        self.assertFalse([r for r in logs.output if 'SECRET' in r])
        at, should_stop = self.downloads[0]
        self.assertTrue(callable(should_stop), 'the download was given no stop to ask')
        lens = [i for i, w in enumerate(CNC.writes)
                if w[0] in ('motor_lock', 'z_current', 'z_enable')]
        self.assertTrue(lens and min(lens) >= at, CNC.writes)
        self.m._running_action_cancelled = False
        self.m._shutting_down = False
        self.assertFalse(should_stop())
        self.m._running_action_cancelled = True
        self.assertTrue(should_stop())
        self.m._running_action_cancelled = False
        self.m._shutting_down = True
        self.assertTrue(should_stop())
        self.m._shutting_down = False

    def _assert_feeder_stopped_before_the_park(self):
        w = CNC.writes
        self.assertTrue(self.feeder.stopped, 'the feeder was left alive')
        self.assertIsNone(self.m._feeder)
        self.assertIn(('feeder_stop', 1), w)
        if ('clear_pulse', 1) in w:
            self.assertLess(w.index(('feeder_stop', 1)), w.index(('clear_pulse', 1)),
                            'the park cleared the ring with the feeder alive')

    def test_the_lens_is_unlocked_and_driven_for_the_motion_and_rested_after(self):
        # The service's Z steps must reach the lens: the lock the idle config
        # sets (8) is lifted before the ring is fed and put back at idle, and
        # the head's Z driver is enabled and set to its drive current (0)
        # before the feed and rested at its hold current (1) at idle. At the
        # hold current the lens rises two steps into the service's ramp and
        # stalls, so the focus is never made.
        CNC.xy_steps = (0, 0)
        SW.open_lid(delay=0.05)
        self.m._motion_locked(self._print(), None)
        w = CNC.writes
        for first, then in ((('motor_lock', '0'), ('motor_lock', '8')),
                            (('z_current', 0), ('z_current', 1)),
                            (('z_enable', 0), ('motor_lock', '8'))):
            self.assertIn(first, w)
            self.assertIn(then, w)
            self.assertLess(w.index(first), w.index(then))
        # The driver is at its drive current before any feed and any run.
        self.assertLess(w.index(('z_current', 0)), w.index(('feeder_stop', 1)))
        self.assertEqual(w.count(('z_current', 0)), 1)

    def test_a_homing_sessions_motion_writes_its_step_settings_before_its_feed(self):
        # A session the GRBL controller handed the device to starts on the
        # controller's step settings (InitializeTests); a motion the service
        # asks it to play writes the session's own before its feed, and the
        # cloud client's motions, whose start wrote them, do not.
        patch = mock.patch.object(CNC, 'reset', lambda: CNC.writes.append(('reset', 1)))
        patch.start()
        self.addCleanup(patch.stop)
        motion = {'id': 42, 'action_type': 'motion', 'motion_url': 'x'}
        for session, resets in ((True, 1), (False, 0)):
            with self.subTest(handed_over=session):
                del CNC.writes[:]
                self.m._reset_at_motion = session
                SW.open_lid(delay=0.05)
                self.m._motion_locked(motion, None)
                w = CNC.writes
                self.assertEqual(w.count(('reset', 1)), resets)
                if resets:
                    self.assertLess(w.index(('reset', 1)), w.index(('motor_lock', '0')))

    def test_a_stop_from_the_handler_during_the_load_starts_no_run(self):
        # SIGTERM's handler while the motion downloads: the kernel stopped
        # and the latch locked at once, and the run never starts.
        CNC.xy_steps = (0, 0)
        CNC.run_reads = 3
        fetch = machine_mod.fetch_motion

        def loading(*a, **kw):
            self.m.stop_now()
            return fetch(*a, **kw)
        machine_mod.fetch_motion = loading
        self.m._motion_locked({'id': 42, 'action_type': 'motion', 'motion_url': 'x'}, None)
        w = CNC.writes
        self.assertNotIn(('run', 1), w)
        self.assertEqual(w[w.index(('stop', 1)) + 1], ('laser_latch', 1))

    def test_a_stop_from_the_handler_takes_no_lock_the_main_thread_holds(self):
        # The homing runner's SIGTERM handler on this machine. A signal
        # handler runs on the main thread wherever that thread is: here,
        # inside the run loop's wake lock, which the shutdown takes too. The
        # handler returns, the kernel stopped and the latch locked.
        gfhome = gfhome_module()
        self.addCleanup(setattr, gfhome, '_machine', gfhome._machine)
        self.addCleanup(gfhome._stop.clear)
        gfhome._machine = self.m
        previous = signal.signal(signal.SIGTERM, gfhome._on_sigterm)
        self.addCleanup(signal.signal, signal.SIGTERM, previous)

        class Blocked(BaseException):
            """Not an Exception, so the handler's own guard cannot swallow it."""

        def blocked(*_):
            raise Blocked('the handler blocked on a lock the main thread holds')
        alarm = signal.signal(signal.SIGALRM, blocked)
        self.addCleanup(signal.signal, signal.SIGALRM, alarm)
        signal.setitimer(signal.ITIMER_REAL, 2.0)
        try:
            with self.m._run_wake._cond:
                signal.raise_signal(signal.SIGTERM)
        finally:
            signal.setitimer(signal.ITIMER_REAL, 0)
        self.assertEqual(CNC.writes[-2:], [('stop', 1), ('laser_latch', 1)])
        self.assertTrue(self.m._running_action_cancelled)

    def test_a_stop_the_kernel_refuses_still_locks_the_latch(self):
        CNC.stop_error = OSError(errno.EIO, 'the kernel refused the stop')
        self.addCleanup(setattr, CNC, 'stop_error', None)
        self.m.stop_now()
        self.assertEqual(CNC.writes[-1], ('laser_latch', 1))
        self.assertTrue(self.m._running_action_cancelled)

    def test_only_a_print_is_fed_as_a_job_that_may_fire(self):
        # A motion's and a hunt's feeds refuse any FIRE byte (the feeder's
        # own case); a print's may fire. The print ends at its arm: no verdict.
        CNC.xy_steps = (0, 0)
        CNC.run_reads = 3
        COOL.stale = True
        for action, allowed in (('motion', False), ('hunt', False), ('print', True)):
            with self.subTest(action):
                self.m._running_action_cancelled = False
                self.m._motion_locked({'id': 42, 'action_type': action, 'motion_url': 'x'}, None)
                self.assertIs(self.fire_allowed, allowed)
                # The download checks a print's header as a print's: it must
                # carry its motor currents.
                self.assertIs(self.download_calls[-1][1].get('print_job'), allowed)

    def _hunt(self, found):
        """A hunt whose stream a scan finds ``found`` in (fire_at,
        xy_steps); returns the lid gating its run was given, or None when
        it did not run."""
        self.found = types.SimpleNamespace(fire_at=found[0], xy_steps=found[1])
        CNC.__init__()
        CNC.xy_steps = (0, 0)
        CNC.run_reads = 3
        self.feeder = None
        self.m._running_action_cancelled = False
        gated = []
        run_loop = self.m._run_loop
        self.m._run_loop = lambda **kw: (gated.append(kw['lid_gated']), run_loop(**kw))[1]
        try:
            self.m._motion_locked({'id': 42, 'action_type': 'hunt', 'motion_url': 'x'}, None)
        finally:
            del self.m._run_loop
        return gated[0] if gated else None

    def test_a_hunt_with_a_fire_byte_is_refused_before_anything_plays(self):
        # Wherever the FIRE byte is, its first byte included.
        for fire_at in (7, 0):
            with self.subTest(fire_at=fire_at):
                self.assertIsNone(self._hunt((fire_at, 0)))
                self.assertTrue(self.m._running_action_cancelled)
                self.assertIsNone(self.feeder, 'the hunt reached the feeder')
                self.assertNotIn(('motor_lock', '0'), CNC.writes)
                self.assertNotIn(('run', 1), CNC.writes)

    def test_a_run_current_without_its_hold_current_ends_at_the_hold_pair(self):
        # A motion whose header gives X and Y run currents and no hold
        # currents: the job's end rests X and Y at the factory's hold values.
        self.header = {'STfr': 10000, 'XSrc': 135, 'YSrc': 22}
        CNC.xy_steps = (0, 0)
        CNC.run_reads = 3
        self.m._motion_locked({'id': 42, 'action_type': 'motion', 'motion_url': 'x'}, None)
        currents = [w for w in CNC.writes if w[0] in ('x_current', 'y_current')]
        self.assertEqual(currents[-2:], [('x_current', 33), ('y_current', 5)])

    def test_a_cancel_while_the_hunt_stream_is_read_refuses_it(self):
        # The scan is given the action's stop, and a scan the stop ended is a
        # refused hunt, not a lens-only one: no feeder, the lens left locked.
        self.cancel_during = self.m
        self.assertIsNone(self._hunt((None, 0)))
        self.assertEqual(len(self.scans), 1)
        self.assertTrue(callable(self.scans[0]) and self.scans[0]())
        self.assertIsNone(self.feeder, 'the hunt reached the feeder')
        self.assertNotIn(('motor_lock', '0'), CNC.writes)

    def test_a_hunt_that_moves_x_or_y_is_gated_on_the_lid(self):
        # Lens steps alone play with the lid open, as the factory's hunts
        # do. X or Y steps with the lid open, a single one included, are
        # refused before the ring; with it closed they run gated on it, as a
        # motion does.
        SW.word[InputSwitch.SW_DOORS] = False
        self.assertIs(self._hunt((None, 0)), False)
        self.assertIn(('run', 1), CNC.writes)
        self.assertIsNone(self._hunt((None, 1)))
        self.assertTrue(self.m._running_action_cancelled)
        self.assertIsNone(self.feeder, 'the hunt reached the feeder')
        self.assertNotIn(('run', 1), CNC.writes)
        SW.word[InputSwitch.SW_DOORS] = True
        self.assertIs(self._hunt((None, 5)), True)
        self.assertIn(('run', 1), CNC.writes)

    def test_a_fault_waiting_for_its_acknowledge_refuses_the_print_before_the_button(self):
        CNC.xy_steps = (0, 0)
        COOL._fire_ok = False
        COOL.name = 'ACK'
        seen = []
        self.m._button_wait = lambda msg: seen.append('asked')
        self.m._motion_locked(self._print(), None)
        self.assertEqual(seen, [], "no press is asked for")
        self.assertTrue(self.m._running_action_cancelled)
        self.assertNotIn(True, COOL.arms, 'no armed session opened')
        self.assertNotIn(('laser_latch', 0), CNC.writes)

    def test_an_acknowledge_waiting_under_another_verdict_refuses_the_print_before_the_button(self):
        # A critical fault ended the last job and the loop is still hot: the
        # verdict's name is OVERTEMP, and only ack_wait says an Acknowledge
        # is pending. The print is refused before the armed session opens,
        # not after the hold has been waited out.
        CNC.xy_steps = (0, 0)
        COOL._fire_ok = False
        COOL.name = 'OVERTEMP'
        COOL.ack_wait = True
        seen = []

        def press(msg):
            seen.append('asked')
            self.m._running_action_cancelled = True     # a press asked for ends the test here
        self.m._button_wait = press
        self.m._motion_locked(self._print(), None)
        self.assertEqual(seen, [], "no press is asked for")
        self.assertTrue(self.m._running_action_cancelled)
        self.assertNotIn(True, COOL.arms, 'no armed session opened')
        self.assertNotIn(('laser_latch', 0), CNC.writes)

    def test_a_hold_with_no_acknowledge_waiting_still_asks_for_the_press(self):
        # The control: the same hot loop with nothing to acknowledge is
        # waited out, and then the press is asked for.
        CNC.xy_steps = (0, 0)
        COOL._fire_ok = False
        COOL.name = 'OVERTEMP'
        COOL.ack_wait = False
        timer = threading.Timer(0.3, lambda: (setattr(COOL, '_fire_ok', True), setattr(COOL, 'name', 'OK')))
        timer.start()
        self.addCleanup(timer.cancel)
        seen = []

        def press(msg):
            seen.append('asked')
            self.m._running_action_cancelled = True     # the test ends here
        self.m._button_wait = press
        self.m._motion_locked(self._print(), None)
        self.assertEqual(seen, ['asked'])

    def test_a_cancel_at_the_button_wait_stops_the_feeder_before_the_park(self):
        # A two-hour print, ring full, the operator opens the lid while the
        # button is waited for. The park must find no feeder.
        CNC.xy_steps = (0, 0)
        SW.open_lid(delay=0.05)
        self.m._motion_locked(self._print(), None)
        self.assertTrue(self.m._running_action_cancelled)
        self._assert_feeder_stopped_before_the_park()
        self.assertNotIn(('run', 1), CNC.writes)
        self.assertNotIn('print:running', job_events())
        self.assertEqual(self.parks, [])

    def test_a_cancel_at_the_button_wait_off_the_start_parks_after_the_feeder(self):
        # The same cancel with the head off the start (a hunt moved it): the
        # park runs, and only after the feeder is gone and the ring cleared.
        CNC.xy_steps = (500, 300)
        CNC.run_reads = 3
        SW.open_lid(delay=0.05)
        self.m._motion_locked(self._print(), None)
        self._assert_feeder_stopped_before_the_park()
        w = CNC.writes
        self.assertIn(('run', 1), w)
        self.assertLess(w.index(('feeder_stop', 1)), w.index(('run', 1)))
        self.assertEqual(self.parks, [(-500, -300)])

    # -- the latch: locked until the verdict has passed, unlocked before
    #    the press is asked for, so the press is taken with it unlocked ----
    def _lamp_into_the_writes(self):
        """Each lamp the client reports recorded among the cnc writes, so
        the one that asks for the press can be ordered against the unlock."""
        self.addCleanup(vars(COOL).pop, 'set_lamp', None)
        COOL.set_lamp = lambda lamp, why='': CNC.writes.append(('lamp', lamp))

    @staticmethod
    def _breathing_while_locked():
        """The writes after which the lamp asks for the press with the latch
        locked (with _lamp_into_the_writes; the latch starts locked, the lamp
        off)."""
        latch, lamp, bad = 1, 'off', []
        for i, w in enumerate(CNC.writes):
            if w[0] == 'laser_latch':
                latch = w[1]
            elif w[0] == 'lamp':
                lamp = w[1]
            if latch == 1 and lamp == 'press':
                bad.append((i, w))
        return bad

    def _go_around(self, close, clear):
        """A print whose verdict stops permitting fire at 0.2 s into the
        button wait and permits it again at 0.6 s: a press at 0.35 s (under
        the lock) and the press that counts at 1.0 s."""
        self.feed_completes = True
        CNC.xy_steps = (0, 0)
        CNC.run_reads = 3
        self._lamp_into_the_writes()
        held = []
        timers = [threading.Timer(0.2, close),
                  threading.Timer(0.45, lambda: held.append(
                      (CNC.latch, self.m._running_action_cancelled, COOL.armed,
                       [w for w in CNC.writes if w[0] == 'lamp'][-1]))),
                  threading.Timer(0.6, clear),
                  threading.Timer(0.9, lambda: held.append(('run', 1) in CNC.writes))]
        for t in timers:
            t.start()
            self.addCleanup(t.cancel)
        SW.press(delay=0.35)
        SW.press(delay=1.0)
        self.m._motion_locked(self._print(), None)
        self.assertEqual(held[:1], [(1, False, True, ('lamp', 'wait'))],
                         'while the verdict is closed: locked, not canceled, still armed, the button amber')
        self.assertEqual(held[1:], [False], 'the press taken under the lock started nothing')
        self.assertFalse(self.m._running_action_cancelled)
        self.assertEqual(CNC.starts, [('run', 0, 0)],
                         'the run starts on the second press, with the hardware latch cleared')
        self.assertEqual(self._breathing_while_locked(), [])
        self.assertEqual(CNC.writes.count(('lamp', 'press')), 2, 'asked for the press twice')

    def test_a_verdict_that_closes_during_the_button_wait_is_waited_out_and_the_press_asked_again(self):
        self._go_around(lambda: (setattr(COOL, '_fire_ok', False), setattr(COOL, 'name', 'COLD')),
                        lambda: (setattr(COOL, '_fire_ok', True), setattr(COOL, 'name', 'OK')))

    def test_a_verdict_missing_for_a_moment_during_the_button_wait_is_waited_out_the_same_way(self):
        self._go_around(lambda: setattr(COOL, 'stale', True), lambda: setattr(COOL, 'stale', False))

    def test_an_acknowledgment_withdrawn_during_the_button_wait_is_waited_out_the_same_way(self):
        # The engine withdraws its acknowledgment of the armed window with
        # fire still permitted: the first fire waits for it.
        self._go_around(lambda: setattr(COOL, 'ack', False), lambda: setattr(COOL, 'ack', True))

    def test_a_reservation_of_the_button_during_the_button_wait_takes_no_press(self):
        # A prompt on the control panel asks for the machine's button
        # (BUTTON): the press it asks for, at 0.35, arms nothing.
        self._go_around(COOL.reserve_button, COOL.release_button)

    def test_the_press_is_asked_for_ahead_of_the_acknowledgment_and_the_run_waits_for_it(self):
        # The engine acknowledges the armed window at 0.4 s (the fans up).
        # The press is asked for at once, with the latch unlocked; taken
        # at 0.05, it starts nothing until the acknowledgment is on file.
        self._warm_up_of(0)
        self.feed_completes = True
        CNC.xy_steps = (0, 0)
        CNC.run_reads = 3
        self._lamp_into_the_writes()
        COOL.ack = False
        self.m._ack_seen = True             # the print before this one was acknowledged
        clock = MachineClock(self, self.m)
        seen = []
        clock.at(0.05, lambda: seen.append((CNC.latch, [w for w in CNC.writes if w[0] == 'lamp'])))
        clock.press(0.05)
        clock.at(0.3, lambda: seen.append(('run', 1) in CNC.writes))
        clock.at(0.4, lambda: setattr(COOL, 'ack', True))
        self.m._motion_locked(self._print(), None)
        self.assertEqual(seen, [(0, [('lamp', 'press')]), False],
                         'asked for at once and unlocked; no run ahead of the acknowledgment')
        self.assertFalse(self.m._running_action_cancelled)
        self.assertEqual(CNC.starts, [('run', 0, 0)])
        self.assertEqual(self._breathing_while_locked(), [])

    def test_a_hold_raised_after_the_press_is_waited_out_and_the_press_asked_again(self):
        # A warm-up the engine decides on once the armed session is open:
        # the press at 0.05 is taken ahead of the acknowledgment, the
        # verdict holds from 0.2 to 0.6, and the press that counts is the
        # one at 1.0.
        self._warm_up_of(0)
        self.feed_completes = True
        CNC.xy_steps = (0, 0)
        CNC.run_reads = 3
        self._lamp_into_the_writes()
        COOL.ack = False
        clock = MachineClock(self, self.m)
        held = []
        clock.press(0.05)
        clock.at(0.2, lambda: (setattr(COOL, '_fire_ok', False), setattr(COOL, 'name', 'WARMUP')))
        clock.at(0.45, lambda: held.append(
            (CNC.latch, self.m._running_action_cancelled, COOL.armed,
             [w for w in CNC.writes if w[0] == 'lamp'][-1])))
        clock.at(0.6, lambda: (setattr(COOL, '_fire_ok', True), setattr(COOL, 'name', 'OK'),
                               setattr(COOL, 'ack', True)))
        clock.at(0.95, lambda: held.append(('run', 1) in CNC.writes))
        clock.press(1.0)
        self.m._motion_locked(self._print(), None)
        self.assertEqual(held[:1], [(1, False, True, ('lamp', 'wait'))],
                         'under the hold: locked, not canceled, still armed, the button amber')
        self.assertEqual(held[1:], [False], 'the press taken ahead of the hold started nothing')
        self.assertFalse(self.m._running_action_cancelled)
        self.assertEqual(CNC.starts, [('run', 0, 0)])
        self.assertEqual(self._breathing_while_locked(), [])
        self.assertEqual(CNC.writes.count(('lamp', 'press')), 2, 'asked for the press twice')

    def _warm_up_of(self, seconds):
        set_cfg('MOTION.WARM_UP_DELAY', str(seconds))
        set_cfg('MOTION.COOL_DOWN_DELAY', '0')
        self.addCleanup(set_cfg, 'MOTION.WARM_UP_DELAY', None)
        self.addCleanup(set_cfg, 'MOTION.COOL_DOWN_DELAY', None)

    def test_a_lid_that_opens_and_closes_again_in_the_warm_up_cancels(self):
        # Pressed at 0.05; in the 3 s warm-up the lid opens and closes again
        # in one step at 0.5, between two of its reads: the opening counted
        # since the press ends the job within a slice.
        self._warm_up_of(3)
        clock = MachineClock(self, self.m)
        CNC.xy_steps = (0, 0)
        clock.press(0.05)
        clock.at(0.50, lambda: (SW._edge(InputSwitch.SW_DOORS, False), SW._edge(InputSwitch.SW_DOORS, True)))
        self.m._motion_locked(self._print(), None)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertLess(clock.elapsed, 0.50 + machine_mod.DWELL_SLICE_S + 0.05)
        self.assertNotIn(('run', 1), CNC.writes)
        self.assertEqual(CNC.latch, 1)

    def test_a_press_that_did_not_reach_the_laser_is_asked_for_again(self):
        # Pressed at 0.05; at 0.5 the board's button latch is set again with
        # nothing seen (no level read, no opening counted). After the warm-up
        # the run does not start dark: the press is asked for again, the one
        # at 4.0 clears the latch, and the run starts after its warm-up.
        self.feed_completes = True
        self._warm_up_of(3)
        clock = MachineClock(self, self.m)
        CNC.xy_steps = (0, 0)
        CNC.run_reads = 3
        self._lamp_into_the_writes()
        clock.press(0.05)
        clock.at(0.50, lambda: setattr(CNC, 'hw_latch', 1))
        clock.press(4.00)
        # The second press's warm-up runs before the run: 6.9 s is inside it.
        in_warm_up = []
        clock.at(6.90, lambda: in_warm_up.append(('run', 1) in CNC.writes))
        self.m._motion_locked(self._print(), None)
        self.assertFalse(self.m._running_action_cancelled)
        self.assertEqual(CNC.starts, [('run', 0, 0)], 'one run, with the latch the second press cleared')
        self.assertEqual(CNC.writes.count(('lamp', 'press')), 2, 'asked for the press twice')
        unlocks = [i for i, w in enumerate(CNC.writes) if w == ('laser_latch', 0)]
        self.assertIn(('laser_latch', 1), CNC.writes[unlocks[0]:unlocks[1]],
                      'locked again before the second ask, as every arm starts')
        self.assertEqual(in_warm_up, [False], 'the warm-up held again after the second press')

    def test_presses_that_never_reach_the_laser_cancel_after_the_second_ask_again(self):
        # Every press leaves the board's button latch set (a lock after each,
        # nothing seen). The press is asked for again twice at most; after
        # the second the print is canceled with the latch locked, and a
        # fourth press waiting at 6.0 is never asked for.
        self._warm_up_of(1)
        clock = MachineClock(self, self.m)
        CNC.xy_steps = (0, 0)
        CNC.run_reads = 3
        self._lamp_into_the_writes()
        for t in (0.05, 2.0, 4.0, 6.0):
            clock.press(t)
            clock.at(t + 0.3, lambda: setattr(CNC, 'hw_latch', 1))
        self.m._motion_locked(self._print(), None)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertNotIn(('run', 1), CNC.writes)
        self.assertEqual(CNC.writes.count(('lamp', 'press')), 3, 'the press asked for, then twice again')
        self.assertEqual(CNC.latch, 1)

    def test_a_button_latch_that_cannot_be_read_before_the_run_cancels(self):
        # Pressed at 0.05; from 0.5 the board's button latch cannot be read.
        # Whether the press reached the laser is not known, so the run does
        # not start: the print is canceled with the latch locked.
        self.feed_completes = True
        self._warm_up_of(3)
        clock = MachineClock(self, self.m)
        CNC.xy_steps = (0, 0)
        CNC.run_reads = 3
        clock.press(0.05)
        clock.at(0.50, lambda: setattr(CNC, 'button_latch_error', OSError(errno.EIO, 'EIO')))
        self.m._motion_locked(self._print(), None)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertEqual([s for s in CNC.starts if s[0] == 'run'], [], 'no run on a latch that cannot be read')
        self.assertEqual(CNC.latch, 1)

    def test_an_opening_before_the_press_is_not_the_jobs(self):
        # The lid opens and closes again in one step at 0.02, between two
        # of the button wait's reads, and the press at 0.10 is taken with
        # the lid closed (it clears the board's latch). That opening came
        # before the press and is not the job's: the warm-up and the run go
        # on.
        self.feed_completes = True
        self._warm_up_of(1)
        clock = MachineClock(self, self.m)
        CNC.xy_steps = (0, 0)
        CNC.run_reads = 3
        clock.at(0.02, lambda: (SW._edge(InputSwitch.SW_DOORS, False), SW._edge(InputSwitch.SW_DOORS, True)))
        clock.press(0.10)
        self.m._motion_locked(self._print(), None)
        self.assertFalse(self.m._running_action_cancelled)
        self.assertEqual([s for s in CNC.starts if s[0] == 'run'], [('run', 0, 0)], 'the run started')

    def test_an_opening_at_idle_is_not_an_unlit_motions(self):
        # The lid opened and closed at idle, before the job (material
        # loaded); then an unlit motion, gated on the lid: the opening came
        # before the run and is no part of it, so the motion runs.
        self.feed_completes = True
        CNC.xy_steps = (0, 0)
        CNC.run_reads = 8
        SW._edge(InputSwitch.SW_DOORS, False)
        SW._edge(InputSwitch.SW_DOORS, True)
        self.m._motion_locked({'id': 42, 'action_type': 'motion', 'motion_url': 'x'}, None)
        self.assertEqual(len([s for s in CNC.starts if s[0] == 'run']), 1, 'the run started')
        self.assertFalse(self.m._running_action_cancelled, 'an opening at idle canceled the motion')

    def test_a_verdict_lost_for_longer_than_its_grace_cancels(self):
        self.addCleanup(setattr, machine_mod, 'VERDICT_STALL_GRACE_S', machine_mod.VERDICT_STALL_GRACE_S)
        machine_mod.VERDICT_STALL_GRACE_S = 0.5
        # The arm's own bound sits well past the grace (2 s + 3 s).
        self.m._hold_max_s = lambda: 3.0
        machine_mod._conf_float = lambda key, default: (
            2.0 if key == 'laser_button_timeout_s' else self._conf(key, default))
        CNC.xy_steps = (0, 0)
        timer = threading.Timer(0.2, lambda: setattr(COOL, 'stale', True))
        timer.start()
        self.addCleanup(timer.cancel)
        t0 = time.monotonic()
        with self.assertLogs(machine_mod.logger, 'WARNING') as logs:
            self.m._motion_locked(self._print(), None)
        self.assertLess(time.monotonic() - t0, 2.0)
        self.assertTrue(any('cooling hold cooling verdict lost' in line for line in logs.output))
        self.assertTrue(self.m._running_action_cancelled)
        self.assertNotIn(('run', 1), CNC.writes)
        self.assertEqual(CNC.latch, 1)
        self.assertFalse(COOL.armed)

    def test_an_acknowledge_that_comes_due_during_the_button_wait_cancels(self):
        # The arm's bound is 3 s here (1 s for the button, 2 s for a hold),
        # so a wait that sat the Acknowledge out would end in seconds, not
        # in the default 35 minutes.
        self.m._button_timeout_s = lambda: 1.0
        self.m._hold_max_s = lambda: 2.0
        CNC.xy_steps = (0, 0)
        timer = threading.Timer(0.2, lambda: (setattr(COOL, '_fire_ok', False), setattr(COOL, 'name', 'ACK')))
        timer.start()
        self.addCleanup(timer.cancel)
        t0 = time.monotonic()
        self.m._motion_locked(self._print(), None)
        self.assertLess(time.monotonic() - t0, 1.5)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertEqual(CNC.latch, 1)
        self.assertFalse(COOL.armed)

    def test_the_arm_is_bounded_however_often_the_verdict_comes_and_goes(self):
        # The button waits 1 s and a hold 0.6 s here, so the arm ends 1.6 s
        # after the press is first asked for. The verdict flips every 0.2 s
        # for 5 s: no single wait ever reaches its own bound.
        self.m._hold_max_s = lambda: 0.6
        machine_mod._conf_float = lambda key, default: (
            1.0 if key == 'laser_button_timeout_s' else self._conf(key, default))
        CNC.xy_steps = (0, 0)
        stop = threading.Event()
        self.addCleanup(stop.set)

        def flap():
            for _ in range(25):
                if stop.wait(0.2):
                    return
                COOL._fire_ok = not COOL._fire_ok
            COOL._fire_ok = True
        flapper = threading.Thread(target=flap, daemon=True)
        flapper.start()
        t0 = time.monotonic()
        self.m._motion_locked(self._print(), None)
        took = time.monotonic() - t0
        stop.set()
        flapper.join(1.0)
        self.assertLess(took, 2.6, 'the arm outlived its overall bound: %.1f s' % took)
        self.assertGreater(took, 1.0, 'the first closed verdict ended the arm')
        self.assertTrue(self.m._running_action_cancelled)
        self.assertNotIn(('run', 1), CNC.writes)
        self.assertEqual(CNC.latch, 1)
        self.assertFalse(COOL.armed)

    def test_each_wait_ends_at_the_arms_bound(self):
        # The button waits 1 s and a hold 0.65 s, so the arm ends 1.65 s
        # after the press is first asked for, at 0, whichever wait it is in.
        # Each row closes the verdict during a button wait so that the wait
        # that follows would run past that bound on its own clock:
        #  - the button wait: closed at 0.8, open again at 1.2; the second
        #    button wait starts at 1.3, and its own timeout is 2.3;
        #  - the verdict wait: closed at 0.3, open at 0.5, closed again at
        #    1.2 and left closed; that verdict wait's own bound is 1.85.
        rows = (('the button wait', ((0.8, False), (1.2, True))),
                ('the verdict wait', ((0.3, False), (0.5, True), (1.2, False))))
        for name, fire_ok in rows:
            with self.subTest(name):
                self.tearDown()
                self.setUp()
                self.m._button_timeout_s = lambda: 1.0
                self.m._hold_max_s = lambda: 0.65
                clock = MachineClock(self, self.m)
                for at, ok in fire_ok:
                    clock.at(at, lambda ok=ok: setattr(COOL, '_fire_ok', ok))
                COOL.set_armed(True)
                self.m._arm_for_the_press(self._print())
                self.assertLess(clock.elapsed, 1.65 + 0.3, 'the arm outlived its bound')
                self.assertTrue(self.m._running_action_cancelled)
                self.assertEqual(CNC.latch, 1)
                self.assertFalse(COOL.armed)

    def test_the_press_is_taken_with_the_latch_unlocked_and_the_run_starts_on_it(self):
        self.feed_completes = True
        CNC.xy_steps = (0, 0)
        CNC.run_reads = 3
        self._lamp_into_the_writes()
        seen = []
        SW._later(0.05, lambda: (seen.append(CNC.latch),
                                 SW._edge(InputSwitch.SW_BUTTON, True),
                                 SW._edge(InputSwitch.SW_BUTTON, False)))
        self.m._motion_locked(self._print(), None)
        self.assertFalse(self.m._running_action_cancelled)
        self.assertEqual(CNC.starts, [('run', 0, 0)],
                         'the run starts with the hardware latch cleared and the lock released')
        self.assertEqual(seen, [0], 'the latch was locked at the press')
        w = CNC.writes
        self.assertIn(('run', 1), w)
        self.assertLess(w.index(('laser_latch', 0)), w.index(('lamp', 'press')),
                        'the button breathes only once a press can count')
        self.assertEqual(w.count(('laser_latch', 0)), 1)
        self.assertGreater(w.index(('laser_latch', 1), w.index(('run', 1))),
                           w.index(('run', 1)), 'the job end relocks')
        self.assertLess(EVENTS.index('button:pressed'), EVENTS.index('print:warmup:starting'),
                        'the warm-up is announced after the press')
        self.assertEqual(CNC.streaming_writes[:1], [0], 'the job starts out of live-feed mode')

    def test_a_stop_another_writer_makes_after_the_arm_cancels_the_print_unlocking_nothing(self):
        # The kernel's count of stop requests is taken as the arm begins. A
        # stop another writer makes with its latch lock (forgectrl's lever:
        # the lock, then the stop) in the arm's wait on the cooling verdict,
        # in the button wait or in the warm-up is not the print's own: the
        # look before the arm's unlock (the verdict wait's end, and the press
        # asked again once the lock spent the press, and the button wait's
        # hand-back when the verdict then drops) cancels the print there, so
        # nothing after the stop unlocks the latch, no warm-up is announced
        # after a cancel at the verdict wait's end, and no run starts: no
        # park either, with the head away from the job start. A bare
        # stop in the warm-up (no lock: a supervisor's underrun
        # acknowledgment) spends no press, and the run start's look cancels
        # it. A count that cannot be read at the arm: no arm, no unlock, no
        # run.
        for when in ('the verdict wait', 'the button wait', 'the hand-back', 'the warm-up',
                     'a bare stop in the warm-up', 'unreadable at the arm'):
            with self.subTest(when):
                self.tearDown()
                self.setUp()
                self.feed_completes = True
                # The head away from the job start: a park would show as a
                # run. A print canceled before its arm parks (no stop came).
                CNC.xy_steps = (0, 0) if when == 'unreadable at the arm' else (400, 300)
                CNC.run_reads = 3
                clock = MachineClock(self, self.m)

                def lever(lock=True):
                    CNC.writes.append(('lever', 1))
                    if lock:
                        CNC.laser_latch(1)
                    CNC.outside_stop()
                if when == 'the verdict wait':
                    COOL._fire_ok = False
                    clock.at(0.02, lever)
                    clock.at(0.04, lambda: setattr(COOL, '_fire_ok', True))
                    clock.press(1.50)
                elif when == 'the button wait':
                    clock.at(0.30, lever)
                    clock.press(0.50)
                    clock.press(4.00)
                elif when == 'the hand-back':
                    clock.at(0.30, lever)
                    clock.at(0.35, lambda: setattr(COOL, '_fire_ok', False))
                    clock.at(0.80, lambda: setattr(COOL, '_fire_ok', True))
                    clock.press(3.00)
                    clock.press(6.00)
                elif when == 'the warm-up':
                    clock.press(0.20)
                    clock.at(0.60, lever)
                    clock.press(4.00)
                elif when == 'a bare stop in the warm-up':
                    clock.press(0.20)
                    clock.at(0.60, lambda: lever(lock=False))
                else:
                    CNC.stop_requests_error = OSError(errno.ENOENT, 'ENOENT')
                    clock.press(0.50)
                self.m._motion_locked(self._print(), None)
                self.assertTrue(self.m._running_action_cancelled)
                self.assertNotIn(('run', 1), CNC.writes)
                self.assertEqual(CNC.latch, 1)
                if when == 'unreadable at the arm':
                    self.assertNotIn(True, COOL.arms)
                    self.assertNotIn(('laser_latch', 0), CNC.writes)
                else:
                    after = CNC.writes[CNC.writes.index(('lever', 1)):]
                    self.assertNotIn(('laser_latch', 0), after, 'an unlock after the stop')
                    self.assertFalse(COOL.armed)
                if when == 'the verdict wait':
                    self.assertNotIn('print:warmup:starting', EVENTS)

    def test_a_job_that_cannot_be_loaded_never_arms(self):
        # The feeder could not get the job into the ring (a write error, or
        # its refusal of a FIRE byte before any power byte): the print is
        # canceled before the armed session opens, with no unlock and no
        # run. On machine time: an arm would wait out the button's timeout.
        class Unprimed(self.JobFeeder):
            def wait_primed(self, timeout=120.0):
                self.error = OSError(errno.EIO, 'the ring refused the write')
                return False
        self._make_feeder = lambda source, dev, fire_allowed=True: Unprimed(finished=False)
        machine_mod.PulseFeeder = self._make_feeder
        MachineClock(self, self.m)
        CNC.xy_steps = (0, 0)
        self.m._motion_locked(self._print(), None)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertNotIn(True, COOL.arms)
        self.assertNotIn(('laser_latch', 0), CNC.writes)
        self.assertNotIn(('run', 1), CNC.writes)

    def test_a_finished_print_returns_from_its_run_disarmed(self):
        # The job end's disarm: a print that ran to its end comes back from
        # its run with the armed session closed.
        self.long_job = False
        CNC.run_reads = 3
        self.m._motion_stats = {'header_data': {'STfr': 10000}}
        self.m._feeder = self._make_feeder(None, None)
        # The disarm comes before the step accounting's settle (up to 60 s):
        # nothing armed waits on it, and the engine's witness watches it.
        at_settle = []
        settle = self.feeder.settle
        self.feeder.settle = lambda timeout=60.0: (at_settle.append((COOL.armed, CNC.latch)),
                                                   settle(timeout))[1]
        SW.press(delay=0.05)
        self.m._feed_and_run(self._print(), self.Source(), True)
        self.assertFalse(self.m._running_action_cancelled)
        self.assertIn(True, COOL.arms)
        self.assertFalse(COOL.armed)
        self.assertEqual(at_settle, [(False, 1)])

    def test_an_unlock_the_cooling_engine_refuses_cancels_the_print_and_asks_for_no_press(self):
        # The engine locked its own hold after the verdict was read: the
        # kernel refuses the unlock and nothing changed, so the print ends
        # without the button ever asking for a press that could not count.
        self._lamp_into_the_writes()
        self.m._button_timeout_s = lambda: 0.2   # a press asked for would end here
        CNC.engine_holds = True
        COOL.set_armed(True)
        self.m._arm_for_the_press(self._print())
        self.assertTrue(self.m._running_action_cancelled)
        self.assertNotIn(('lamp', 'press'), CNC.writes)
        self.assertNotIn(('laser_latch', 0), CNC.writes)
        self.assertEqual(CNC.latch, 1)
        self.assertFalse(COOL.armed)

    def test_a_press_before_the_unlock_does_not_count(self):
        # The session opens under a hold: the latch stays locked, the button
        # dark, and a press then is not the job's press. The hold clears at
        # 0.4, the latch unlocks, the button breathes, and the press at 0.8
        # starts the run.
        self.feed_completes = True
        CNC.xy_steps = (0, 0)
        CNC.run_reads = 3
        self._lamp_into_the_writes()
        COOL._fire_ok = False
        COOL.name = 'WARMUP'
        at_early_press = []
        SW._later(0.15, lambda: (at_early_press.append((CNC.latch, ('lamp', 'press') in CNC.writes)),
                                 SW._edge(InputSwitch.SW_BUTTON, True),
                                 SW._edge(InputSwitch.SW_BUTTON, False)))
        timer = threading.Timer(0.4, lambda: (setattr(COOL, '_fire_ok', True), setattr(COOL, 'name', 'OK')))
        timer.start()
        self.addCleanup(timer.cancel)
        before_second = []
        SW._later(0.7, lambda: before_second.append(('run', 1) in CNC.writes))
        SW.press(delay=0.8)
        self.m._motion_locked(self._print(), None)
        self.assertEqual(at_early_press, [(1, False)], 'locked and dark at the early press')
        self.assertEqual(before_second, [False], 'the early press started nothing')
        self.assertFalse(self.m._running_action_cancelled)
        self.assertEqual(CNC.starts, [('run', 0, 0)])

    def test_a_verdict_that_closes_or_goes_missing_during_the_warm_up_relocks_and_cancels(self):
        # A 3 s warm-up on machine time, the press at 0.05; at 0.35 the
        # verdict refuses fire, or goes missing, or the service cancels the
        # print. The job ends within the warm-up's slice.
        set_cfg('MOTION.WARM_UP_DELAY', '3')
        set_cfg('MOTION.COOL_DOWN_DELAY', '0')
        self.addCleanup(set_cfg, 'MOTION.WARM_UP_DELAY', None)
        self.addCleanup(set_cfg, 'MOTION.COOL_DOWN_DELAY', None)
        rows = (('refuses fire', lambda: (setattr(COOL, '_fire_ok', False), setattr(COOL, 'name', 'SENSOR'))),
                ('goes missing', lambda: setattr(COOL, 'stale', True)),
                ('withdraws its acknowledgment', lambda: setattr(COOL, 'ack', False)),
                ('canceled', lambda: setattr(self.m, '_running_action_cancelled', True)))
        for name, close in rows:
            with self.subTest(name):
                self.tearDown()
                self.setUp()
                clock = MachineClock(self, self.m)
                CNC.xy_steps = (0, 0)
                clock.press(0.05)
                clock.at(0.35, close)
                self.m._motion_locked(self._print(), None)
                self.assertTrue(self.m._running_action_cancelled)
                self.assertLess(clock.elapsed, 0.35 + machine_mod.DWELL_SLICE_S + 0.05)
                self.assertNotIn(('run', 1), CNC.writes)
                self.assertEqual(CNC.latch, 1)
                self.assertFalse(COOL.armed)

    def test_a_fire_blocked_verdict_before_the_run_leaves_the_latch_locked_and_cancels(self):
        # The engine refuses fire for the whole bounded wait (a fail tier
        # left standing, a hold that never clears): the latch was never
        # unlocked, so there is nothing to relock, and the job never runs.
        self.m._hold_max_s = lambda: 0.3
        COOL._fire_ok = False
        COOL.name = 'CRASH'
        CNC.xy_steps = (0, 0)
        SW.press(delay=0.05)
        self.m._motion_locked(self._print(), None)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertNotIn(('laser_latch', 0), CNC.writes)
        self.assertNotIn(('run', 1), CNC.writes)
        self.assertFalse(COOL.armed)
        self._assert_feeder_stopped_before_the_park()

    # -- the warm-up is supervised ----------------------------------------
    def test_a_lid_opened_during_the_warm_up_cancels_at_once(self):
        set_cfg('MOTION.WARM_UP_DELAY', '3')
        set_cfg('MOTION.COOL_DOWN_DELAY', '0')           # the cancel's tail is not the point
        try:
            CNC.xy_steps = (0, 0)
            clock = MachineClock(self, self.m)           # a warm-up on machine time
            clock.press(0.05)
            clock.at(0.35, lambda: (SW._edge(InputSwitch.SW_DOORS, False),    # inside the warm-up
                                    SW._edge(InputSwitch.SW_DOOR1, False)))
            self.m._motion_locked(self._print(), None)
            took = clock.elapsed
        finally:
            set_cfg('MOTION.WARM_UP_DELAY', None)
            set_cfg('MOTION.COOL_DOWN_DELAY', None)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertLess(took, 0.35 + 0.3, 'the warm-up sat out the lid: %.2f s' % took)
        self.assertEqual(CNC.latch, 1, 'the latch, unlocked for the press, is locked again')
        self.assertNotIn(('run', 1), CNC.writes)
        self.assertFalse(COOL.armed)

    def _no_warm_up(self, at_run_config):
        """No warm-up and no cool-down; at_run_config runs as the run's
        configuration reports the run mode, after the press."""
        set_cfg('MOTION.WARM_UP_DELAY', '0')
        set_cfg('MOTION.COOL_DOWN_DELAY', '0')
        self.addCleanup(set_cfg, 'MOTION.WARM_UP_DELAY', None)
        self.addCleanup(set_cfg, 'MOTION.COOL_DOWN_DELAY', None)
        CNC.xy_steps = (0, 0)
        vars(COOL).pop('set_mode', None)
        set_mode = COOL.set_mode

        def mode(m):
            set_mode(m)
            if m == 'run':
                at_run_config()
        COOL.set_mode = mode
        self.addCleanup(vars(COOL).pop, 'set_mode', None)

    def test_every_way_out_of_a_job_locks_and_disarms_before_the_feeder_stops(self):
        # The latch, unlocked for the press, is locked and then the session
        # disarmed on the way out of the job, before the feeder's stop (a
        # join of up to 5 s), the park and the cool-down: every disarm sees
        # the latch locked. With no warm-up, a cancel that lands between
        # the press and the run is read first by the run's own checks, and
        # the run is skipped, with it the job end's lock and disarm. In a
        # 3 s warm-up on machine time, a switch read that raises at 0.35
        # (outside the run, whose own guard locks) leaves the job body by
        # the exception. When the lock write fails there too, the disarm is
        # still made and the switch read's exception is the one that leaves.
        stand_ins = ((SW, 'all_switches'), (CNC, 'laser_latch'),
                     (COOL, 'set_armed'), (COOL, 'set_mode'))
        for fake, attr in stand_ins:
            self.addCleanup(vars(fake).pop, attr, None)
        for name in ('a cancel no check reads', 'a switch read that raises',
                     'a switch read that raises, the lock failing'):
            with self.subTest(name):
                self.tearDown()
                self.setUp()
                for fake, attr in stand_ins:
                    vars(fake).pop(attr, None)
                fault = OSError(errno.EIO, 'EIO')
                if name == 'a cancel no check reads':
                    self._no_warm_up(lambda: setattr(self.m, '_running_action_cancelled', True))
                    SW.press(delay=0.05)
                else:
                    set_cfg('MOTION.WARM_UP_DELAY', '3')
                    set_cfg('MOTION.COOL_DOWN_DELAY', '0')
                    self.addCleanup(set_cfg, 'MOTION.WARM_UP_DELAY', None)
                    self.addCleanup(set_cfg, 'MOTION.COOL_DOWN_DELAY', None)
                    clock = MachineClock(self, self.m)
                    CNC.xy_steps = (0, 0)
                    clock.press(0.05)
                    reads, latch = SW.all_switches, CNC.laser_latch

                    def failing():
                        if clock.elapsed >= 0.35:
                            raise fault
                        return reads()

                    def lock(v):
                        if v and clock.elapsed >= 0.35 and name.endswith('failing'):
                            raise OSError(errno.EIO, 'the latch write failed')
                        latch(v)
                    SW.all_switches = failing
                    CNC.laser_latch = lock
                real, seen, disarms = self.m._stop_feeder, [], []

                def stop_feeder():
                    seen.append((CNC.latch, COOL.armed))
                    real()
                self.m._stop_feeder = stop_feeder
                set_armed = COOL.set_armed

                def arming(v):
                    if not v:
                        disarms.append(CNC.latch)
                    set_armed(v)
                COOL.set_armed = arming
                if name == 'a cancel no check reads':
                    self.m._motion_locked(self._print(), None)
                    self.assertTrue(self.m._running_action_cancelled)
                else:
                    with self.assertRaises(OSError) as raised:
                        self.m._motion_locked(self._print(), None)
                    self.assertIs(raised.exception, fault)
                self.assertIn(('laser_latch', 0), CNC.writes)       # unlocked for the press
                self.assertNotIn(('run', 1), CNC.writes)
                if name.endswith('failing'):
                    self.assertEqual(seen[0], (0, False))
                else:
                    self.assertEqual(seen[0], (1, False))
                    self.assertTrue(disarms)
                    self.assertNotIn(0, disarms, 'a disarm before the lock')

    def test_an_interlock_loop_opened_after_the_press_starts_no_run(self):
        # No warm-up reads the loop between the press and the run: the run
        # start reads it, as a level and as an opening counted since the
        # press (the loop opened and closed again), and starts nothing.
        for name, edges in (('open', (True,)), ('opened and closed again', (True, False))):
            with self.subTest(name):
                self.tearDown()
                self.setUp()
                self._no_warm_up(lambda edges=edges: [SW._edge(InputSwitch.SW_INTERLOCK, v)
                                                      for v in edges])
                clock = MachineClock(self, self.m)     # a run that starts never ends
                clock.press(0.05)
                self.m._motion_locked(self._print(), None)
                self.assertTrue(self.m._running_action_cancelled)
                self.assertIn(('laser_latch', 0), CNC.writes)   # unlocked for the press
                self.assertNotIn(('run', 1), CNC.writes)
                self.assertEqual(CNC.latch, 1)
                self.assertFalse(COOL.armed)

    # -- a live feed that did not land, or did not finish -----------------
    def test_a_live_feed_that_cannot_be_declared_cancels_before_the_run(self):
        # The lamp: asking for the press from the arm's start (no hold
        # stands, so no wait), armed after it, off once the print is
        # canceled.
        self.declare_error = OSError('streaming=1 did not land')
        CNC.xy_steps = (0, 0)
        del COOL.lamps[:]
        SW.press(delay=0.05)
        self.m._motion_locked(self._print(), None)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertNotIn(('run', 1), CNC.writes)
        self.assertEqual(CNC.latch, 1, 'the latch, unlocked for the press, is locked again')
        self.assertFalse(COOL.armed)
        self._assert_feeder_stopped_before_the_park()
        self.assertEqual(COOL.lamps, [('press', 'arm'), ('armed', ''), ('off', '')])

    def test_a_live_fed_run_that_ends_with_bytes_unfed_is_canceled(self):
        # The kernel went idle with the feeder still holding part of the
        # job: whatever played, the print did not finish, and the service
        # is never told it completed.
        CNC.xy_steps = (0, 0)
        CNC.run_reads = 3
        SW.press(delay=0.05)
        self.m._motion_locked(self._print(), None)
        self.assertTrue(self.feeder.live)
        self.assertFalse(self.feeder.finished)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertIn(('run', 1), CNC.writes)
        self._assert_feeder_stopped_before_the_park()

    def test_a_blocked_verdict_stops_the_feeder(self):
        COOL.stale = True
        CNC.xy_steps = (0, 0)
        self.m._motion_locked(self._print(), None)
        self.assertTrue(self.m._running_action_cancelled)
        self._assert_feeder_stopped_before_the_park()
        self.assertNotIn(('laser_latch', 0), CNC.writes)
        self.assertNotIn(('run', 1), CNC.writes)

    def test_a_timed_out_button_wait_stops_the_feeder(self):
        machine_mod._conf_float = lambda key, default: (
            1.0 if key == 'laser_button_timeout_s' else self._conf(key, default))
        CNC.xy_steps = (0, 0)
        self.m._motion_locked(self._print(), None)
        self.assertTrue(self.m._running_action_cancelled)
        self._assert_feeder_stopped_before_the_park()
        self.assertNotIn(('run', 1), CNC.writes)

    def test_a_crash_mid_job_stops_the_feeder(self):
        # An exception between the button and the run (here the warm-up
        # dwell) leaves through the same finally: the feeder is gone before
        # the action thread's cleanup ever sees it.
        def boom(s):
            raise RuntimeError('dwell failed')
        machine_mod.sleep = boom
        SW.press(delay=0.05)
        with self.assertRaises(RuntimeError):
            self.m._motion_locked(self._print(), None)
        self.assertTrue(self.feeder.stopped)
        self.assertIsNone(self.m._feeder)
        # The exception came after the run configuration, so the idle one
        # never ran: the cleanup rests X and Y at their hold currents (the
        # factory's, as this header carries none), after its stop and lock.
        self.assertFalse([c for c in CNC.writes if c[0] in ('x_current', 'y_current')])
        at = len(CNC.writes)
        self.m._action_cleanup()
        w = CNC.writes[at:]
        self.assertEqual([c for c in w if c[0] in ('x_current', 'y_current')],
                         [('x_current', 33), ('y_current', 5)])
        self.assertLess(w.index(('stop', 1)), w.index(('laser_latch', 1)))
        self.assertLess(w.index(('laser_latch', 1)), w.index(('x_current', 33)))

    def test_a_print_that_raises_mid_run_is_stopped_locked_failed_and_cleaned_up(self):
        # The whole action, from the service's dispatch through the action
        # thread: once the run plays, the switch read fails (an OSError from
        # the evdev ioctl). The run is stopped and the latch locked before
        # the feeder's stop, the service hears ':failed', and the action's
        # cleanup leaves the machine idle and disarmed, the lens locked out
        # of the pulse path, and the claim free.
        q = self.m._q_msg_tx = queue.Queue()
        self.m.running_action_id = None             # no action claimed yet
        self.m._motion = lambda msg: self.m._motion_locked(msg, None)
        real, reads = SW.all_switches, []

        def failing():
            if ('run', 1) in CNC.writes:
                reads.append(1)
                if len(reads) > 1:
                    raise OSError(errno.EIO, 'EIO')
            return real()
        SW.all_switches = failing
        self.addCleanup(vars(SW).pop, 'all_switches', None)
        SW.press(delay=0.05)
        self.m.run_puls({'id': 42, 'action_type': 'print', 'status': 'ready', 'motion_url': 'x'})
        self.m._action_thread.join(10)
        self.assertFalse(self.m._action_thread.is_alive())
        events = []
        while not q.empty():
            frame = json.loads(q.get())
            if 'event' in frame:                    # not the progress frames
                events.append(frame['event'])
        self.assertEqual(events, ['print:starting', 'print:failed'])
        w = CNC.writes
        after = w[w.index(('run', 1)) + 1:]
        self.assertEqual(after[:2], [('laser_latch', 1), ('stop', 1)])
        self.assertIn(('feeder_stop', 1), after[2:])
        self.assertIn(('motor_lock', '8'), after)
        self.assertEqual(CNC.latch, 1)
        self.assertIs(CNC.state, MachineState.IDLE)
        self.assertFalse(COOL.armed)
        self.assertEqual(COOL.mode, 'idle')
        self.assertIsNone(self.m.running_action_id)

    def test_a_feeder_that_outlives_its_stop_is_kept_and_refuses_the_park(self):
        # A feeder thread still alive after the stop's join could land one
        # more chunk behind the park's clear: the client keeps hold of it,
        # and the park does not run while it does.
        CNC.xy_steps = (500, 300)
        feeder = self.JobFeeder(finished=False)
        feeder.alive = True
        self.m._feeder = feeder
        self.m._stop_feeder()
        self.assertIs(self.m._feeder, feeder)
        self.m._return_home(None)
        self.assertNotIn(('clear_pulse', 1), CNC.writes)
        self.assertNotIn(('run', 1), CNC.writes)
        self.assertEqual(job_events(), [])

    def test_a_print_the_engine_stopped_is_not_retraced_and_not_parked(self):
        # The crash watch's fail tier mid-print: the engine's stop, then its
        # verdict, with the stop's ramp still reading running on the pass
        # that reads the verdict. The whole job body: nothing moves after
        # the stop (no backward run, no park), and the print ends canceled.
        # On machine time: the press at the arm, the warm-up (3 s), then the
        # engine's stop a second into the run.
        clock = MachineClock(self, self.m, horizon=120.0)
        CNC.xy_steps = (500, 300)
        CNC.stop_reads = 3
        clock.press(0.05)

        def engine_stop():
            self.assertIn(('run', 1), CNC.writes, 'the stop was staged before the run')
            CNC.outside_stop()
            COOL.name = 'CRASH'
            COOL._fire_ok = False
        clock.at(4.0, engine_stop)
        self.m._motion_locked(self._print(), None)
        w = CNC.writes
        self.assertIn('print:running', job_events())
        self.assertFalse([c for c in w if c[0] == 'resume'], w)
        self.assertEqual(w.count(('run', 1)), 1)                    # the job only
        self.assertEqual(self.parks, [])
        self.assertNotIn('print:return_to_home:succeeded', job_events())
        self.assertTrue(self.m._running_action_cancelled)
        self.assertEqual(CNC.latch, 1)

    def test_the_stop_signal_ends_a_print_with_no_park_no_cool_down_and_short_waits(self):
        # SIGTERM's handler in the cloud client, mid-print: the handler
        # itself stops the kernel and locks the latch, and the action
        # thread reads the shutdown from the handler's own write, before the
        # service loop reaches the machine's shutdown. The print ends with
        # no park and no cool-down, and waits for neither the step
        # accounting nor, past its short bound, the feeder's thread. On
        # machine time: the press at the arm, the warm-up, the signal a
        # second into the run.
        gfcloud = gfcloud_module()
        clock = MachineClock(self, self.m, horizon=120.0)
        self.long_job = False
        CNC.xy_steps = (500, 300)
        modes = []
        self.addCleanup(setattr, COOL, 'set_mode', COOL.set_mode)
        COOL.set_mode = modes.append

        class Service:
            stopped = False

            def request_stop(self):
                self.stopped = True
        service = Service()
        clock.press(0.05)
        span = []

        def signal_lands():
            self.assertIn(('run', 1), CNC.writes, 'the signal was staged before the run')
            at = len(CNC.writes)
            gfcloud.stop_from_signal(self.m, service)
            span.extend(CNC.writes[at:])
        clock.at(4.0, signal_lands)
        self.m._motion_locked(self._print(), None)
        self.assertTrue(service.stopped)
        self.assertEqual(span, [('stop', 1), ('laser_latch', 1)])   # the handler's own writes
        self.assertEqual(self.parks, [])
        self.assertEqual(CNC.writes.count(('run', 1)), 1)           # the job only
        self.assertNotIn('cooldown', modes)
        self.assertFalse(self.feeder.settled)
        self.assertEqual(self.feeder.stop_timeout, machine_mod.SHUTDOWN_FEEDER_JOIN_S)

    def test_the_stop_signals_handler_stops_the_service_loop_whatever_the_machines_stop_did(self):
        # A stop_now() that raises still leaves the service loop told to
        # stop, and the handler returns. forgectrl sends SIGTERM twice back
        # to back: a second entry inside the first does nothing, and the
        # first one finishes.
        gfcloud = gfcloud_module()

        class Service:
            stops = 0

            def request_stop(self):
                self.stops += 1

        class Raises:
            def stop_now(self, shutting_down=False):
                raise RuntimeError('the stop failed')
        service = Service()
        gfcloud.stop_from_signal(Raises(), service)
        self.assertEqual(service.stops, 1)

        # The log comes after the stop: a log line that raises leaves the
        # machine stopped and the service loop told all the same.
        class Stops:
            calls = 0

            def stop_now(self, shutting_down=False):
                self.calls += 1
        machine, service = Stops(), Service()
        with mock.patch.object(gfcloud.logger, 'info', side_effect=RuntimeError('the log')):
            gfcloud.stop_from_signal(machine, service)
        self.assertEqual((machine.calls, service.stops), (1, 1))

        class Reentered:
            calls = 0

            def stop_now(self, shutting_down=False):
                self.calls += 1
                gfcloud.stop_from_signal(self, service)    # the second SIGTERM, inside the first
        machine, service = Reentered(), Service()
        gfcloud.stop_from_signal(machine, service)
        self.assertEqual((machine.calls, service.stops), (1, 1))
        gfcloud.stop_from_signal(machine, service)          # a later signal is a new entry
        self.assertEqual((machine.calls, service.stops), (2, 2))

    def test_a_job_does_not_start_over_a_feeder_the_last_job_left_alive(self):
        # A feeder thread that outlived its stop is stopped again at the
        # next job's start, and while it still lives that job does not
        # start: nothing is cleared, downloaded or fed.
        MachineClock(self, self.m, horizon=10.0)    # a job that started would wait for the button
        feeder = self.JobFeeder(finished=False)
        feeder.alive = True
        self.m._feeder = feeder
        self.m._motion_locked(self._print(), None)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertIs(self.m._feeder, feeder)
        self.assertEqual(self.downloads, [])
        self.assertNotIn(('clear_all', 1), CNC.writes)
        self.assertEqual(CNC.writes.count(('feeder_stop', 1)), 1)

    def test_the_park_refuses_a_live_feeder(self):
        # Whatever leaves a feeder alive, the park stops it and does not
        # run. No success is reported; the service re-hunts.
        CNC.xy_steps = (500, 300)
        feeder = self.JobFeeder(finished=False)
        self.m._feeder = feeder
        self.m._return_home(None)
        self.assertTrue(feeder.stopped)
        self.assertIsNone(self.m._feeder)
        self.assertNotIn(('clear_pulse', 1), CNC.writes)
        self.assertNotIn(('run', 1), CNC.writes)
        self.assertEqual(self.parks, [])
        self.assertEqual(job_events(), [])

    def test_a_long_print_that_runs_to_the_end_parks_after_its_feed(self):
        # The ordinary path through the same code: button pressed, the run
        # plays out, the feed is declared live, finishes, and is stopped
        # before the park.
        self.feed_completes = True
        CNC.xy_steps = (500, 300)
        CNC.run_reads = 3
        SW.press(delay=0.05)
        self.m._motion_locked(self._print(), None)
        self.assertFalse(self.m._running_action_cancelled)
        self.assertTrue(self.feeder.live)
        self._assert_feeder_stopped_before_the_park()
        w = CNC.writes
        self.assertEqual(w.count(('run', 1)), 2)          # the job, then the park
        self.assertIn('print:running', job_events())
        self.assertIn('print:return_to_home:succeeded', job_events())
        self.assertEqual(self.parks, [(-500, -300)])

    def test_a_print_that_fits_the_ring_is_unchanged(self):
        self.long_job = False
        CNC.xy_steps = (500, 300)
        CNC.run_reads = 3
        # The last job in this process was stopped from outside: that mark
        # is the last job's, and this one parks.
        self.m._ended_outside = True
        SW.press(delay=0.05)
        self.m._motion_locked(self._print(), None)
        self.assertFalse(self.feeder.live)
        self._assert_feeder_stopped_before_the_park()
        self.assertIn('print:return_to_home:succeeded', job_events())
        # The idle configuration ran: the cleanup has no run currents to rest.
        before = len(CNC.writes)
        self.m._action_cleanup()
        self.assertFalse([c for c in CNC.writes[before:] if c[0] in ('x_current', 'y_current')])


class KernelFaultTests(unittest.TestCase):
    """The kernel leaving a run on its own (a fault, a disable) is not the
    program's end: the job is reported canceled, never completed, and the
    safing that follows runs to the end even where the kernel refuses the
    stop it starts with."""

    def setUp(self):
        CNC.__init__()
        SW.__init__()
        COOL.__init__()
        del EVENTS[:]
        self.m = make_machine()
        SW.handler = self.m._switch_event
        self.parks = []
        machine_mod.generate_linear_puls = lambda x, y, dev: self.parks.append((x, y))

    def tearDown(self):
        machine_mod.generate_linear_puls = lambda x, y, dev: None

    def test_a_fault_mid_run_is_an_abort(self):
        CNC.fault_after = 3
        aborted = self.m._run_loop()
        self.assertTrue(aborted)
        self.assertTrue(self.m._running_action_cancelled)

    def test_a_fault_while_paused_is_an_abort(self):
        SW.press(delay=0.05)                        # pause
        threading.Timer(0.3, lambda: setattr(CNC, '_state', MachineState.FAULT)).start()
        aborted = self.m._run_loop(pausable=True)
        self.assertTrue(aborted)
        self.assertTrue(self.m._running_action_cancelled)

    def test_a_faulted_park_reports_no_success(self):
        CNC.xy_steps = (500, 300)
        CNC.fault_after = 2
        self.m._return_home(None)
        self.assertNotIn('print:return_to_home:succeeded', job_events())

    def test_cleanup_runs_to_the_end_when_the_stop_is_refused(self):
        CNC.stop_error = OSError(1, 'EPERM')
        COOL.armed = True
        COOL.mode = 'run'
        self.m._feeder = FakeFeeder()
        self.m._action_cleanup()
        self.assertIn(('laser_latch', 1), CNC.writes)
        self.assertFalse(COOL.armed)
        self.assertEqual(COOL.mode, 'idle')
        self.assertIsNone(self.m._feeder)
        self.assertEqual(CNC.streaming_writes[-1], 0)
        # the same posture as a finished action: the lens locked out of the
        # pulse path at its hold current
        self.assertIn(('motor_lock', '8'), CNC.writes)
        self.assertIn(('z_current', 1), CNC.writes)

    def test_cleanup_rests_x_and_y_only_once_the_kernel_has_stopped(self):
        # Run currents left by an action that raised, with the kernel still
        # playing: the cleanup's stop ramps, and the hold currents (the
        # header's, where it carries one) are written once the ramp has
        # ended. A kernel still running past the cleanup's wait keeps its
        # run currents: they never drop under motion. Nor under a kernel
        # whose state cannot be read, which is not known to have stopped. A
        # kernel in a fault has stopped, and its drivers are rested.
        for ramp_reads, state, rested in ((3, None, MachineState.IDLE), (10 ** 9, None, None),
                                          (0, MachineState.UNKNOWN, None),
                                          (0, MachineState.FAULT, MachineState.FAULT)):
            with self.subTest(ramp_reads=ramp_reads, state=state):
                self.setUp()
                seen = []
                self.addCleanup(lambda: vars(CNC).pop('set_x_current', None))
                CNC.set_x_current = lambda v: seen.append((v, CNC._state))
                self.m = make_machine()     # the settings table takes the writer above
                MachineClock(self, self.m)
                self.m._run_currents = True
                self.m._motion_stats = {'header_data': {'XShc': 40}}
                CNC.run()
                CNC.stop_reads = ramp_reads
                if state is not None:
                    CNC._state = state
                    # The stand-in's stop would answer idle: this kernel's does not take.
                    CNC.stop_error = OSError(errno.EIO, 'the stop did not take')
                self.m._action_cleanup()
                self.assertEqual(seen, [(40, rested)] if rested else [])
                self.assertEqual(('y_current', 5) in CNC.writes, bool(rested))

    def test_the_shutdown_waits_for_the_action_by_its_own_bound(self):
        # forgectrl kills a controller 5 s after its SIGTERM: the shutdown
        # joins the action's thread for its own, shorter bound. A run plays
        # that the stand-in action does not stop: the shutdown stops it and
        # locks the latch before the wait, and locks it again after the
        # wait, over an arm that was past its cancel check and unlocked
        # while the shutdown waited.
        CNC.run()
        CNC.latch = CNC.hw_latch = 0

        class Action:
            joined = None
            seen = None

            def is_alive(self):
                return True

            def join(self, timeout=None):
                self.joined = timeout
                self.seen = (CNC.latch, ('stop', 1) in CNC.writes)
                CNC.laser_latch(0)          # the arm's unlock, past its cancel check
        action = self.m._action_thread = Action()
        self.m._shutdown()
        self.assertEqual(action.joined, machine_mod.SHUTDOWN_ACTION_JOIN_S)
        self.assertEqual(action.seen, (1, True))
        self.assertEqual(CNC.latch, 1)
        self.assertIs(CNC.state, MachineState.IDLE)

    def test_an_exception_in_a_run_locks_and_stops_before_it_goes_on(self):
        # A switch read that fails mid-run (an OSError from the evdev ioctl)
        # leaves a lit run with the program still playing: the latch is
        # locked, then the stop written, before the exception goes on to the
        # job's unwind, the feeder's join and the action's cleanup. A lock
        # write that fails there too leaves the stop still written, and the
        # switch read's exception is the one that goes on.
        self.addCleanup(vars(SW).pop, 'all_switches', None)
        self.addCleanup(vars(CNC).pop, 'laser_latch', None)
        for name in ('the lock goes through', 'the lock write fails'):
            with self.subTest(name):
                self.tearDown()
                self.setUp()
                vars(SW).pop('all_switches', None)
                vars(CNC).pop('laser_latch', None)
                MachineClock(self, self.m)
                real, reads, latch = SW.all_switches, [], CNC.laser_latch
                fault = OSError(errno.EIO, 'EIO')

                def failing():
                    if ('run', 1) in CNC.writes:
                        reads.append(1)
                        if len(reads) > 2:
                            raise fault
                    return real()

                def lock(v):
                    if v and reads[2:] and name == 'the lock write fails':
                        raise OSError(errno.EIO, 'the latch write failed')
                    latch(v)
                SW.all_switches = failing
                CNC.laser_latch = lock
                CNC.latch = CNC.hw_latch = 0
                COOL.armed = True
                self.m._press_live = True
                with self.assertRaises(OSError) as raised:
                    self.m._stop_count_start()      # the count its arm takes
                    self.m._run_loop(pausable=True, lit=True)
                self.assertIs(raised.exception, fault)
                w = CNC.writes
                self.assertEqual(w[w.index(('run', 1)) + 1:],
                                 [('laser_latch', 1), ('stop', 1)]
                                 if name == 'the lock goes through' else [('stop', 1)])
                self.assertIs(CNC.state, MachineState.IDLE)

    def test_cleanup_locks_the_lens_once_the_stop_has_ended(self):
        # An action that raised mid-run: the stop decelerates for a few
        # state reads, and the kernel refuses a motor setting until it is
        # idle. The lens lock waits for that, as the cancel paths' does. No
        # safing step waits with it: at the wait's first read of the state
        # the latch is locked, the lens driver rests, the emitters are off,
        # the feeder is stopped and the cooling engine is disarmed and idle.
        CNC._state = MachineState.RUNNING
        CNC.stop_reads = 3
        CNC.latch = CNC.hw_latch = 0
        COOL.armed = True
        COOL.mode = 'run'
        del LEDS.emitters[:]
        self.m._feeder = FakeFeeder()
        seen = []
        CNC.at_state_read = lambda: seen.append((
            CNC._state, CNC.latch, ('z_current', 1) in CNC.writes, list(LEDS.emitters),
            self.m._feeder, CNC.streaming_writes[-1:], COOL.armed, COOL.mode))
        self.m._action_cleanup()
        self.assertEqual(seen, [(MachineState.RUNNING, 1, True, ['off'], None, [0], False, 'idle')])
        self.assertIs(CNC._state, MachineState.IDLE)
        self.assertIn(('motor_lock', '8'), CNC.writes)
        self.assertEqual(CNC.motor_lock_refusals, 0)     # written once, after the wait

    def test_cleanup_wait_ends_on_a_fault_and_at_its_bound(self):
        # The wait for the stop's end is for a run that is decelerating. In
        # a kernel fault (the stop refused) it ends at its first read of the
        # state, with no time spent. A run that never ends is given up at
        # 10 s, and at 1 s in a shutdown (forgectrl kills the controller
        # 5 s after its SIGTERM). Either way the cleanup goes on: the lens
        # lock is still written (the kernel refuses it under the run) and
        # the lamp is said off, after the wait and the lens lock.
        self.addCleanup(vars(COOL).pop, 'set_lamp', None)
        clock = MachineClock(self, self.m, horizon=30.0)
        lamp = []       # each lamp report: the word, the lens locks written and refused, the time
        COOL.set_lamp = lambda word, why='': lamp.append(
            (word, CNC.writes.count(('motor_lock', '8')), CNC.motor_lock_refusals, clock.elapsed >= 10.0))

        CNC._state = MachineState.FAULT
        CNC.stop_error = OSError(errno.EPERM, 'EPERM')
        self.m._action_cleanup()
        self.assertEqual(clock.elapsed, 0.0)
        self.assertIs(CNC._state, MachineState.FAULT)
        self.assertEqual(lamp, [('off', 1, 0, False)])

        del lamp[:]
        CNC.stop_error = None
        CNC._state = MachineState.RUNNING
        CNC.stop_reads = 10 ** 6
        self.m._action_cleanup()
        self.assertGreaterEqual(clock.elapsed, 10.0)
        self.assertLess(clock.elapsed, 10.1)
        self.assertEqual(lamp, [('off', 1, 1, True)])

        del lamp[:]
        start = clock.elapsed
        CNC.run()                   # a run whose stop's ramp never ends, again
        self.m._shutting_down = True
        self.m._action_cleanup()
        self.assertGreaterEqual(clock.elapsed - start, machine_mod.CLEANUP_IDLE_WAIT_S)
        self.assertLess(clock.elapsed - start, machine_mod.CLEANUP_IDLE_WAIT_S + 0.1)
        self.assertEqual([c for c, *_ in lamp], ['off'])

    def test_cleanup_says_the_lamp_is_off_last(self):
        # An exception in the button wait or the run loop skips the lamp
        # report that ends them: the cleanup says off, after the stop, the
        # latch and the disarm.
        self.addCleanup(vars(COOL).pop, 'set_lamp', None)
        seen = []
        COOL.set_lamp = lambda word, why='': seen.append((word, CNC.latch, COOL.armed, COOL.mode))
        CNC.latch = 0
        COOL.armed = True
        COOL.mode = 'run'
        self.m._action_cleanup()
        self.assertEqual(seen, [('off', 1, False, 'idle')])

    def test_shutdown_runs_to_the_end_when_the_stop_is_refused(self):
        CNC.stop_error = OSError(1, 'EPERM')
        COOL.armed = True
        COOL.mode = 'run'
        self.m._shutdown()
        self.assertIn(('laser_latch', 1), CNC.writes)
        self.assertFalse(COOL.armed)
        self.assertEqual(COOL.mode, 'idle')
        self.assertTrue(COOL.stop)

    def test_shutdown_cancels_and_waits_for_the_running_action(self):
        # A run in progress on the action thread when the process goes
        # down: the thread is told to stop and is gone before the shutdown
        # returns, and it parked nothing.
        CNC.xy_steps = (500, 300)
        done = []

        def action():
            self.m._run_loop()
            self.m._return_home(None)
            done.append(True)
        t = threading.Thread(target=action, daemon=True)
        self.m._action_thread = t
        t.start()
        time.sleep(0.15)
        self.assertTrue(t.is_alive())
        self.m._shutdown()
        self.assertFalse(t.is_alive(), 'the action outlived the shutdown')
        self.assertTrue(done)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertEqual(self.parks, [])
        self.assertEqual(CNC.writes.count(('run', 1)), 1)          # the job only
        self.assertNotIn('print:return_to_home:succeeded', job_events())
        self.assertIn(('stop', 1), CNC.writes)
        self.assertIn(('laser_latch', 1), CNC.writes)

    def test_the_head_emitters_go_dark_at_the_start_and_before_the_shutdown_waits(self):
        # A predecessor killed under a head capture can leave the measuring
        # laser lit, and the supervisor's kill can come before the shutdown's
        # wait for the action ends. One log holds the latch and emitter
        # writes in the order they are made, each emitters-off with the
        # stop flags it was written under.
        self.addCleanup(setattr, machine_mod, 'head_all_led_off', machine_mod.head_all_led_off)
        self.addCleanup(setattr, machine_mod, 'sleep', machine_mod.sleep)
        self.addCleanup(setattr, CNC, 'laser_latch', CNC.laser_latch)
        machine_mod.sleep = lambda s: None
        real_latch, real_off = CNC.laser_latch, machine_mod.head_all_led_off
        writes = []
        fails = []          # the errnos the next emitter writes raise

        def latch(v):
            writes.append(('latch', v))
            real_latch(v)

        def off():
            writes.append(('off', self.m._shutting_down, self.m._running_action_cancelled))
            if fails:
                raise OSError(fails.pop(0), 'head bus')
            real_off()

        def offs():
            return [w for w in writes if w[0] == 'off']
        CNC.laser_latch = latch
        machine_mod.head_all_led_off = off
        # The start: the latch first, then the emitters.
        self.m._initialize()
        self.assertEqual(writes[:2], [('latch', 1), ('off', False, False)])
        # A latch lock that raises still leaves the emitters dark.
        del writes[:]

        def refused(v):
            raise OSError(errno.EIO, 'EIO')
        CNC.laser_latch = refused
        with self.assertRaises(OSError):
            self.m._initialize()
        self.assertEqual(offs(), [('off', False, False)])
        CNC.laser_latch = latch
        # Failed writes are tried again, and the start goes on past five.
        for failing, tries in (([errno.EIO] * 2, 3), ([errno.EIO] * 5, 5)):
            del writes[:]
            fails[:] = failing
            try:
                self.m._initialize()
            except OSError as e:
                self.fail('the start ended on the head emitters (%d failures): %s'
                          % (len(failing), e))
            self.assertEqual(len(offs()), tries)
        # The shutdown: its stop flags are set before its emitters-off, and
        # the off comes before the wait for the action.
        seen = []

        class Action:
            def is_alive(self):
                return True

            def join(self, timeout=None):
                seen.append(offs())
        self.m._action_thread = Action()
        del writes[:]
        self.m._shutdown()
        self.assertEqual(seen, [[('off', True, True)]])

    def test_the_start_up_emitters_off_is_tried_again_unless_there_is_no_head(self):
        # Up to five tries, 20 ms apart; ENOENT (no head) ends them at once.
        self.addCleanup(setattr, machine_mod, 'head_all_led_off', machine_mod.head_all_led_off)
        self.addCleanup(setattr, machine_mod, 'sleep', machine_mod.sleep)
        waits = []
        machine_mod.sleep = waits.append
        for errs, tries, raises in (([errno.EIO, errno.EIO], 3, False),
                                    ([errno.ENOENT], 1, False),
                                    ([errno.EIO] * 5, 5, True)):
            calls = []

            def off(errs=errs, calls=calls):
                calls.append(1)
                if len(calls) <= len(errs):
                    raise OSError(errs[len(calls) - 1], 'head bus')
            machine_mod.head_all_led_off = off
            del waits[:]
            if raises:
                with self.assertRaises(OSError):
                    self.m._head_emitters_off_at_start()
            else:
                self.m._head_emitters_off_at_start()
            self.assertEqual(len(calls), tries, errs)
            self.assertEqual(waits, [0.02] * (tries - 1), errs)

    def test_a_header_capture_waits_for_the_failed_event_of_an_action_that_raised(self):
        # The setup wizard leaves cloud mode once the file is there. A print
        # that raised past its capture gets ':failed' from the action thread
        # after motion() returns: the file comes with the cleanup after it.
        self.m._q_msg_tx = queue.Queue()
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        path = os.path.join(tmp.name, 'header.json')

        def captured_then_failed(msg):
            self.m._captured = (path, {'captured': '2026-01-01T00:00:00Z', 'job_id': 42,
                                       'tag_count': 1, 'tags': {'STfr': 10000}, 'limits': {}})
            raise RuntimeError('the park failed')
        self.m._motion = captured_then_failed
        with self.assertRaises(RuntimeError):
            self.m.motion({'id': 42, 'action_type': 'print', 'motion_url': 'x'})
        self.assertFalse(os.path.exists(path))
        self.m._action_cleanup()
        self.assertTrue(os.path.exists(path))


class VerdictHoldTests(unittest.TestCase):
    """The cooling-engine contract in cloud mode: fire_ok is the latch,
    hold is a pause, resume_ok the resume, a hold with no end a cancel, and
    a verdict gone missing the emergency posture."""

    def setUp(self):
        CNC.__init__()
        SW.__init__()
        COOL.__init__()
        del EVENTS[:]
        self.m = make_machine()
        SW.handler = self.m._switch_event
        COOL.armed = True
        self._conf = machine_mod._conf_float
        machine_mod._conf_float = lambda key, default: (
            60.0 if key == 'cloud_hold_max_s' else self._conf(key, default))
        self.heater_offs = 0
        self._heater_off = machine_mod.WaterPump.heater_off
        machine_mod.WaterPump.heater_off = staticmethod(lambda: setattr(self, 'heater_offs', self.heater_offs + 1))

    def tearDown(self):
        machine_mod._conf_float = self._conf
        machine_mod.WaterPump.heater_off = self._heater_off

    def _release(self):
        COOL._fire_ok = True
        COOL._hold = False

    def _run(self):
        """A print's run, started as _feed_and_run starts it: the latch
        unlocked, and the press taken with it unlocked."""
        CNC.latch = 0
        CNC.hw_latch = 0
        self.m._press_live = True
        self.m._stop_count_start()      # the count its arm takes
        return self.m._run_loop(pausable=True, lit=True)

    def test_a_hold_pauses_and_the_resume_waits_for_a_press_with_the_latch_unlocked(self):
        # The lock that answers fire_ok=false sets the hardware's own button
        # latch: once the verdict is clean the latch is unlocked, and the job
        # resumes on a press taken from then on, not before.
        clock = MachineClock(self, self.m)
        before_press = []
        clock.at(0.05, lambda: setattr(COOL, '_fire_ok', False))
        clock.press(0.20)                       # under the lock: it does not count
        clock.at(0.40, self._release)
        clock.at(0.65, lambda: before_press.append((('resume', 1950) in CNC.writes, CNC.latch)))
        clock.press(0.80)
        clock.at(1.10, lambda: setattr(CNC, '_reads_left', 1))
        aborted = self._run()
        self.assertFalse(aborted)
        self.assertFalse(self.m._running_action_cancelled)
        w = CNC.writes
        self.assertIn(('laser_latch', 1), w)
        self.assertIn(('stop', 1), w)
        self.assertLess(w.index(('laser_latch', 1)), w.index(('stop', 1)))    # the latch at once
        self.assertIn(('resume', -2000), w)
        self.assertEqual(before_press, [(False, 0)],
                         'unlocked and waiting, not resumed, until the press')
        self.assertIn(('resume', 1950), w)
        self.assertLess(w.index(('laser_latch', 0)), w.index(('resume', 1950)))
        self.assertEqual(CNC.starts[-1], ('resume', 0, 0),
                         'the resume starts with the hardware latch cleared and the lock released')
        self.assertEqual([e for e in job_events() if e in ('print:paused', 'print:resumed')],
                         ['print:paused', 'print:resumed'])

    def test_a_relock_the_cooling_engine_still_holds_asks_for_no_press_until_it_releases(self):
        # The verdict clears while the engine still holds its own lock: the
        # kernel refuses the unlock, so the job stays held, locked, with the
        # button dark. Once the engine releases, the unlock takes, the
        # button breathes, and the press resumes it.
        clock = MachineClock(self, self.m)
        del COOL.lamps[:]
        held = []
        clock.at(0.05, lambda: (setattr(COOL, '_fire_ok', False), setattr(CNC, 'engine_holds', True)))
        clock.at(0.30, self._release)
        clock.at(0.60, lambda: held.append((CNC.latch, 'resume' in COOL.words,
                                            ('resume', 1950) in CNC.writes)))
        clock.at(0.70, lambda: setattr(CNC, 'engine_holds', False))
        clock.press(1.00)
        clock.at(1.30, lambda: setattr(CNC, '_reads_left', 1))
        with self.assertLogs(machine_mod.logger, 'WARNING') as logs:
            aborted = self._run()
        self.assertEqual(held, [(1, False, False)], 'locked, dark and held while the engine holds')
        self.assertEqual(len([r for r in logs.records if r.funcName == '_latch_unlock']), 1,
                         'the run of refused unlocks is named once')
        self.assertFalse(aborted)
        self.assertFalse(self.m._running_action_cancelled)
        self.assertEqual([s for s in CNC.starts if s[0] == 'resume'], [('resume', 0, 0)],
                         'the press after the release resumes it, with the hardware latch cleared')

    def test_a_second_run_of_refused_unlocks_is_named_again(self):
        # Two holds, each with the engine holding its own lock while the
        # verdict clears, each ended by the engine's release and a press:
        # each run of refusals is named, the second after an unlock that took.
        clock = MachineClock(self, self.m)
        for t in (0.05, 1.05):
            clock.at(t, lambda: (setattr(COOL, '_fire_ok', False), setattr(COOL, '_hold', True),
                                 setattr(CNC, 'engine_holds', True)))
            clock.at(t + 0.25, self._release)
            clock.at(t + 0.45, lambda: setattr(CNC, 'engine_holds', False))
            clock.press(t + 0.70)
        clock.at(2.30, lambda: setattr(CNC, '_reads_left', 1))
        with self.assertLogs(machine_mod.logger, 'WARNING') as logs:
            aborted = self._run()
        self.assertFalse(aborted)
        self.assertEqual([s for s in CNC.starts if s[0] == 'resume'], [('resume', 0, 0)] * 2)
        self.assertEqual(len([r for r in logs.records if r.funcName == '_latch_unlock']), 2,
                         'each run of refused unlocks is named')

    def _grace(self, grace_s):
        """The armed window's grace (laser_disarm_s) for this case."""
        machine_mod._conf_float = lambda key, default: (
            grace_s if key == 'laser_disarm_s' else self._conf(key, default))

    def _seen(self):
        return (self.m._running_action_cancelled, CNC.latch, COOL.armed,
                COOL.lamp, ('resume', 1950) in CNC.writes)

    def test_the_wait_for_the_press_after_a_relock_ends_at_the_grace(self):
        # Verdict clean at 0.3 and the latch unlocked: the print waits for
        # its press, armed. The hold's bound (0.6 s here) does not end that
        # wait; the armed window's grace (laser_disarm_s, 1 s here) does:
        # the latch is locked again and the session disarmed, the lamp
        # asking for the press that arms, and the print stays paused, not canceled. The press at 1.8,
        # taken under the lock, resumes nothing: it re-arms the session, and
        # the latch is unlocked for the next. The press at 2.2 resumes it.
        self._grace(1.0)
        self.m._hold_max_s = lambda: 0.6
        clock = MachineClock(self, self.m)
        del COOL.lamps[:]
        seen = []
        clock.at(0.05, lambda: setattr(COOL, '_fire_ok', False))
        clock.at(0.30, self._release)
        clock.at(1.00, lambda: seen.append(self._seen()))
        clock.at(1.70, lambda: seen.append(self._seen()))
        clock.press(1.80)
        clock.at(2.10, lambda: seen.append(self._seen()))
        clock.press(2.20)
        clock.at(2.50, lambda: setattr(CNC, '_reads_left', 1))
        aborted = self._run()
        arm, resume = ('press', 'pause'), ('resume', 'pause')
        self.assertEqual(seen, [(False, 0, True, resume, False),
                                (False, 1, False, arm, False),
                                (False, 0, True, resume, False)],
                         'unlocked and armed inside the grace; locked and disarmed past it; '
                         're-armed and unlocked after the first press, not resumed')
        self.assertFalse(aborted)
        self.assertFalse(self.m._running_action_cancelled)
        self.assertEqual([s for s in CNC.starts if s[0] == 'resume'], [('resume', 0, 0)],
                         'the second press resumes it, with the hardware latch cleared')

    def _past_the_grace(self):
        """A print paused on the button at 0.05 and disarmed at the grace
        (1 s), the engine's acknowledgment withheld from 1.45: the clock and
        the list its samples go to."""
        self._grace(1.0)
        clock = MachineClock(self, self.m)
        seen = []
        clock.press(0.05)
        clock.at(1.40, lambda: seen.append(self._seen()))
        clock.at(1.45, lambda: setattr(COOL, 'ack', False))
        return clock, seen

    def test_a_button_pause_past_the_grace_resumes_on_one_press_held_to_the_unlock(self):
        # Past the grace the latch is locked and the session disarmed, the
        # print still paused, the lamp asking for the press that arms. The
        # button goes down at 1.5 and comes up at 1.6: the press re-arms the
        # session and the latch is unlocked under it, ahead of the engine's
        # acknowledgment, so it clears the board's latch and the lamp says
        # armed. The print resumes once the engine acknowledges the new
        # window, at 2.0, and not before.
        clock, seen = self._past_the_grace()
        clock.hold(1.50, 1.60)
        clock.at(1.90, lambda: seen.append(self._seen() + (CNC.hw_latch,)))
        clock.at(2.00, lambda: setattr(COOL, 'ack', True))
        clock.at(2.10, lambda: seen.append(self._seen()))
        clock.at(2.40, lambda: setattr(CNC, '_reads_left', 1))
        aborted = self._run()
        self.assertEqual(seen, [(False, 1, False, ('press', 'pause'), False),
                                (False, 0, True, ('armed', ''), False, 0),
                                (False, 0, True, ('armed', ''), True)],
                         'disarmed past the grace; re-armed and unlocked under the press, '
                         'not resumed ahead of the acknowledgment; resumed on it')
        self.assertFalse(aborted)
        self.assertEqual(COOL.arms[-2:], [False, True])
        self.assertEqual([s for s in CNC.starts if s[0] == 'resume'], [('resume', 0, 0)],
                         'one resume, on the one press, with the hardware latch cleared')

    def test_a_press_in_a_re_armed_window_resumes_only_once_the_engine_acknowledges_it(self):
        # The press at 1.5 ends before the unlock: the board's latch stays
        # set, and the print waits, unlocked, for the next. The press at 1.7
        # clears it ahead of the acknowledgment: no resume until 2.0.
        clock, seen = self._past_the_grace()
        clock.press(1.50)
        clock.at(1.60, lambda: seen.append(self._seen() + (CNC.hw_latch,)))
        clock.press(1.70)
        clock.at(1.90, lambda: seen.append(self._seen()))
        clock.at(2.00, lambda: setattr(COOL, 'ack', True))
        clock.at(2.10, lambda: seen.append(self._seen()))
        clock.at(2.40, lambda: setattr(CNC, '_reads_left', 1))
        aborted = self._run()
        self.assertEqual(seen[1:], [(False, 0, True, ('resume', 'pause'), False, 1),
                                    (False, 0, True, ('armed', ''), False),
                                    (False, 0, True, ('armed', ''), True)],
                         'unlocked with the latch set after the short press; the next press '
                         'taken, not resumed ahead of the acknowledgment; resumed on it')
        self.assertFalse(aborted)
        self.assertEqual([s for s in CNC.starts if s[0] == 'resume'], [('resume', 0, 0)])

    def test_a_lock_after_the_press_spends_it_and_the_print_waits_for_a_new_press(self):
        # The press held at 1.5 is taken; the verdict refuses fire at 1.7
        # (the latch locks, and the board's latch is set again) and permits
        # it at 1.8; the engine acknowledges the window at 2.0. The print
        # does not resume on the spent press: it waits, unlocked, for the
        # press at 2.3, which clears the board's latch.
        clock, seen = self._past_the_grace()
        clock.hold(1.50, 1.60)
        clock.at(1.70, lambda: setattr(COOL, '_fire_ok', False))
        clock.at(1.80, self._release)
        clock.at(2.00, lambda: setattr(COOL, 'ack', True))
        clock.at(2.20, lambda: seen.append(self._seen() + (CNC.hw_latch,)))
        clock.press(2.30)
        clock.at(2.60, lambda: setattr(CNC, '_reads_left', 1))
        self.assertFalse(self._run())
        self.assertEqual(seen[1:], [(False, 0, True, ('resume', 'pause'), False, 1)])
        self.assertEqual([s for s in CNC.starts if s[0] == 'resume'], [('resume', 0, 0)])

    def test_a_stop_another_writer_makes_past_the_grace_cancels_at_the_re_arm(self):
        # Paused past the grace (1 s), disarmed and locked: another writer's
        # stop with its lock lands at 1.2. The press at 1.5 re-arms the
        # session, and the count the arm took still holds that stop: the
        # re-arm's unlock looks first and cancels the print, with no unlock
        # and no resume.
        self._grace(1.0)
        clock = MachineClock(self, self.m)

        def lever():
            CNC.writes.append(('lever', 1))
            CNC.laser_latch(1)
            CNC.outside_stop()
        clock.press(0.05)
        clock.at(1.20, lever)
        clock.press(1.50)
        clock.press(2.90)
        clock.at(3.20, lambda: setattr(CNC, '_reads_left', 1))
        self.assertTrue(self._run())
        self.assertTrue(self.m._running_action_cancelled)
        after = CNC.writes[CNC.writes.index(('lever', 1)):]
        self.assertNotIn(('laser_latch', 0), after)
        self.assertFalse([w for w in after if w[0] == 'resume' and w[1] > 0])
        self.assertEqual(CNC.latch, 1)

    def test_a_re_arm_the_engine_does_not_acknowledge_inside_the_grace_is_disarmed_again(self):
        # Disarmed past the grace (1 s here), re-armed by the press held
        # from 1.4 to 1.5 and unlocked under it; the engine never
        # acknowledges the new window, so the print does not resume, and one
        # grace later the latch is locked and the session disarmed again.
        self._grace(1.0)
        clock = MachineClock(self, self.m)
        seen = []
        clock.press(0.05)
        clock.at(1.30, lambda: setattr(COOL, 'ack', False))
        clock.hold(1.40, 1.50)
        clock.at(1.60, lambda: seen.append((CNC.latch, COOL.armed)))
        clock.at(2.70, lambda: seen.append((CNC.latch, COOL.armed)))
        clock.at(2.80, lambda: setattr(self.m, '_running_action_cancelled', True))
        self.assertTrue(self._run())
        self.assertEqual(seen, [(0, True), (1, False)],
                         're-armed and unlocked, then locked and disarmed again one grace later')
        self.assertEqual(COOL.arms[-3:], [False, True, False])
        self.assertEqual([s for s in CNC.starts if s[0] == 'resume'], [])

    def test_each_pause_waits_a_full_grace(self):
        # Paused at 0.05, resumed at 0.5, paused again at 0.9: the second
        # pause has a grace (1 s here) of its own, so at 1.6 it still waits
        # unlocked and armed; past it, at 2.2, it is locked and disarmed.
        self._grace(1.0)
        clock = MachineClock(self, self.m)
        seen = []
        clock.press(0.05)
        clock.press(0.50)
        clock.press(0.90)
        clock.at(1.60, lambda: seen.append((CNC.latch, COOL.armed)))
        clock.at(2.20, lambda: seen.append((CNC.latch, COOL.armed)))
        clock.at(2.30, lambda: setattr(self.m, '_running_action_cancelled', True))
        self.assertTrue(self._run())
        self.assertEqual(seen, [(0, True), (1, False)])

    def test_the_grace_is_the_shared_key_held_to_1_to_3600_s(self):
        # laser_disarm_s as the GRBL controller reads it: 60 s when it is
        # not set, a value from 1 to 3600 s as written, and anything else
        # (0, 3601, nan, inf) the 60 s default.
        for stored, grace in ((None, 60.0), (1.0, 1.0), (3600.0, 3600.0), (0.0, 60.0),
                              (3601.0, 60.0), (float('nan'), 60.0), (float('inf'), 60.0)):
            with self.subTest(stored=stored):
                machine_mod._conf_float = lambda key, default, v=stored: (
                    (default if v is None else v) if key == 'laser_disarm_s'
                    else self._conf(key, default))
                self.assertEqual(self.m._disarm_s(), grace)

    def test_a_second_pause_inside_a_resumes_lead_keeps_the_beam_off_to_where_that_lead_ended(self):
        # Paused at byte 100000 and resumed at 0.5: the beam is due back
        # where that resume's laser-off lead ends. A second pause at 0.56
        # lands inside that lead, 150 bytes into it. Its resume keeps the
        # beam off up to the same point, byte 99490, so the ground cut
        # before the first pause is not cut a second time. A second job on
        # the same machine, paused at byte 50000, owes nothing to the first:
        # its beam comes back where its own lead ends.
        CNC.processed, CNC.total = 100000, 10 ** 6
        clock = MachineClock(self, self.m)
        beam_back = []
        resume = CNC.resume

        def note(steps):
            start = CNC.processed
            resume(steps)
            if steps > 0:
                beam_back.append(start + int(steps))
        CNC.resume = note
        self.addCleanup(vars(CNC).pop, 'resume', None)
        clock.press(0.05)
        clock.press(0.50)
        clock.at(0.555, lambda: setattr(CNC, 'processed', CNC.processed + 150))
        clock.press(0.56)
        clock.press(1.20)
        clock.at(1.50, lambda: setattr(CNC, '_reads_left', 1))
        self.assertFalse(self._run())
        self.assertEqual(beam_back, [99490, 99490],
                         'the second resume brings the beam back where the first would have')
        # The next job: a run of its own, paused and resumed once.
        del beam_back[:]
        CNC.processed, CNC.total = 50000, 10 ** 6
        CNC.run_reads = 10 ** 9
        CNC.latch = CNC.hw_latch = 0
        self.m._press_live = True
        t = clock.elapsed
        clock.press(t + 0.05)
        clock.press(t + 0.50)
        clock.at(t + 0.80, lambda: setattr(CNC, '_reads_left', 1))
        self.m._stop_count_start()      # the count its arm takes
        self.assertFalse(self.m._run_loop(pausable=True, lit=True))
        self.assertEqual(beam_back, [49490], 'its own lead, nothing owed to the last job')

    def test_a_lead_after_the_extra_backward_run_ends_where_the_earlier_lead_ended(self):
        # A pause inside an earlier resume's lead (that lead ending at the
        # stop point plus 3000) whose window needs one more backward run:
        # the lead is counted from where that run ended, so the beam comes
        # back at the earlier lead's end, and that end is recorded again.
        dense = (bytes([POWER]) * 128 + bytes([STEP]) * 128) * 800
        feeder = counted_feeder(dense)
        self.addCleanup(setattr, self.m, '_feeder', None)
        for stop in range(102400, 102400 + 256):
            ok, lead = retrace_on(self.m, dense, stop, 28160, 125000, feeder=feeder,
                                  dark_to=stop + 3000)
            if ok and lead is not None and len(CNC.runs) == 2:
                break
        else:
            self.fail('no stop phase took the extra backward run')
        self.assertEqual(CNC.processed + lead, stop + 3000)
        self.assertTrue(self.m._resume_retraced(lead))
        self.assertEqual(self.m._dark_to, stop + 3000)

    def test_the_lid_ends_the_wait_for_the_press_after_a_relock(self):
        threading.Timer(0.05, lambda: setattr(COOL, '_fire_ok', False)).start()
        threading.Timer(0.30, self._release).start()
        SW.open_lid(delay=0.6)
        aborted = self._run()
        self.assertTrue(aborted)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertNotIn(('resume', 1950), CNC.writes)
        self.assertEqual(CNC.latch, 1)

    def test_a_verdict_that_closes_again_before_the_press_locks_again(self):
        # Clean at 0.3 (unlocked, waiting), closed again at 0.5: locked
        # again and the button amber, so the press at 0.7 is taken under the
        # lock and leaves the board's latch set. Clean at 0.8, the press
        # that counts at 1.0.
        clock = MachineClock(self, self.m)
        del COOL.lamps[:]
        seen = []
        # The verdict that closes it is the machine's button reserved for a
        # prompt on the control panel: the press at 0.7 is the prompt's.
        clock.at(0.05, lambda: setattr(COOL, '_fire_ok', False))
        clock.at(0.30, self._release)
        clock.at(0.50, COOL.reserve_button)
        clock.at(0.65, lambda: seen.append((CNC.latch, COOL.lamp)))
        clock.press(0.70)
        clock.at(0.75, lambda: seen.append(CNC.hw_latch))
        clock.at(0.80, COOL.release_button)
        clock.press(1.00)
        clock.at(1.30, lambda: setattr(CNC, '_reads_left', 1))
        aborted = self._run()
        self.assertEqual(seen, [(1, ('wait', 'cooling')), 1],
                         'locked and amber once the verdict closed again; the press then left the latch set')
        self.assertFalse(aborted)
        self.assertEqual([s for s in CNC.starts if s[0] == 'resume'], [('resume', 0, 0)])

    def test_a_verdict_that_closes_again_before_the_press_restarts_the_holds_bound(self):
        # The hold's bound is 0.6 s here. Held from 0.05, clean at 0.3 and
        # waiting for the press, closed again at 0.5 and left closed: the
        # bound runs again from 0.5, so the job is still held at 0.85 and
        # canceled before 1.4.
        self.m._hold_max_s = lambda: 0.6
        clock = MachineClock(self, self.m)
        held = []
        clock.at(0.05, lambda: setattr(COOL, '_fire_ok', False))
        clock.at(0.30, self._release)
        clock.at(0.50, lambda: (setattr(COOL, '_hold', None), setattr(COOL, '_fire_ok', False)))
        clock.at(0.85, lambda: held.append(self.m._running_action_cancelled))
        self.assertTrue(self._run())
        self.assertEqual(held, [False], 'canceled on the bound of the first hold')
        self.assertTrue(self.m._running_action_cancelled)
        self.assertLess(clock.elapsed, 1.4)

    def test_a_print_paused_on_the_button_under_a_relock_resumes_on_a_press_after_the_unlock(self):
        # Paused at 0.05; the verdict refuses fire with no hold asked from
        # 0.2 (the latch locks under the pause); a press at 0.35 is taken
        # under the lock and resumes nothing; at 0.5 fire is permitted but
        # a hold is asked, and the lock stays; clean at 0.7 (unlocked); the
        # press at 0.9 resumes. That press was taken with the latch unlocked,
        # so the hold with fire permitted from 1.1 to 1.3 resumes without
        # another; a job left waiting for one is canceled at 3.0.
        clock = MachineClock(self, self.m)
        locked = []
        clock.press(0.05)
        clock.at(0.20, lambda: (setattr(COOL, '_hold', False), setattr(COOL, '_fire_ok', False)))
        clock.press(0.35)
        clock.at(0.50, lambda: (setattr(COOL, '_hold', True), setattr(COOL, '_fire_ok', True)))
        clock.at(0.60, lambda: locked.append(CNC.latch))
        clock.at(0.70, self._release)
        clock.press(0.90)
        clock.at(1.10, lambda: setattr(COOL, '_hold', True))
        clock.at(1.30, self._release)
        clock.at(1.60, lambda: setattr(CNC, '_reads_left', 1))
        clock.at(3.00, lambda: setattr(self.m, '_running_action_cancelled', True))
        aborted = self._run()
        self.assertEqual(locked, [1], 'the lock released while a hold was still asked')
        self.assertFalse(aborted)
        self.assertEqual([s for s in CNC.starts if s[0] == 'resume'], [('resume', 0, 0)] * 2)

    def test_a_print_paused_on_the_button_stays_locked_while_the_cooling_engine_holds(self):
        # Paused at 0.05; fire refused from 0.2 (the latch locks under the
        # pause) while the engine locks its own hold; the verdict is clean at
        # 0.5, but the kernel refuses the unlock, so the button stays dark and
        # the press at 0.7, taken under the lock, resumes nothing. The engine
        # releases at 0.8, the unlock takes, and the press at 1.0 resumes.
        clock = MachineClock(self, self.m)
        held = []
        clock.press(0.05)
        clock.at(0.20, lambda: (setattr(COOL, '_hold', False), setattr(COOL, '_fire_ok', False),
                                setattr(CNC, 'engine_holds', True)))
        clock.at(0.30, lambda: COOL.lamps.clear())             # the lamp from the lock on
        clock.at(0.50, self._release)
        clock.at(0.65, lambda: held.append((CNC.latch, 'resume' in COOL.words)))
        clock.press(0.70)
        clock.at(0.80, lambda: setattr(CNC, 'engine_holds', False))
        clock.press(1.00)
        clock.at(1.30, lambda: setattr(CNC, '_reads_left', 1))
        aborted = self._run()
        self.assertEqual(held, [(1, False)], 'locked and dark while the engine holds')
        self.assertFalse(aborted)
        self.assertEqual([s for s in CNC.starts if s[0] == 'resume'], [('resume', 0, 0)],
                         'one resume, on the press after the unlock, with the hardware latch cleared')

    def test_a_feed_hold_whose_latch_was_locked_under_it_resumes_on_a_press(self):
        self.m._feeder = FakeFeeder(written=100)
        fs, fr = machine_mod.FEED_STALL_S, machine_mod.FEED_RECOVER_S
        machine_mod.FEED_STALL_S, machine_mod.FEED_RECOVER_S = 0.1, 5.0
        self.addCleanup(setattr, machine_mod, 'FEED_STALL_S', fs)
        self.addCleanup(setattr, machine_mod, 'FEED_RECOVER_S', fr)
        clock = MachineClock(self, self.m)
        # Held for the feed from about 0.1; fire refused with no hold asked
        # from 0.3 to 0.5 (locked, then permitted); the feed moves at 0.6.
        clock.at(0.30, lambda: (setattr(COOL, '_hold', False), setattr(COOL, '_fire_ok', False)))
        clock.at(0.50, self._release)
        clock.at(0.60, lambda: setattr(self.m._feeder, 'moving', True))
        clock.press(1.00)
        clock.at(1.30, lambda: (setattr(self.m._feeder, 'finished', True), setattr(CNC, '_reads_left', 1)))
        aborted = self._run()
        self.assertFalse(aborted)
        self.assertEqual([s for s in CNC.starts if s[0] == 'resume'], [('resume', 0, 0)])

    def test_a_hold_with_fire_permitted_pauses_without_the_latch(self):
        # A hold asked with fire still permitted, as the verdict file may
        # say: the pause, not the latch.
        clock = MachineClock(self, self.m)
        clock.at(0.05, lambda: setattr(COOL, '_hold', True))
        clock.at(0.40, self._release)
        clock.at(0.70, lambda: setattr(CNC, '_reads_left', 1))
        aborted = self._run()
        self.assertFalse(aborted)
        w = CNC.writes
        self.assertIn(('resume', -2000), w)
        self.assertIn(('resume', 1950), w)
        # Never locked, so the first press still stands: no new press is
        # asked for, and the resume starts with the hardware latch cleared.
        self.assertNotIn(('laser_latch', 1), w[:w.index(('resume', 1950))])
        self.assertEqual(CNC.starts[-1], ('resume', 0, 0))

    # -- the lamp in the run: armed while a print moves, resume while a
    #    press would resume it, wait while one would not; run while a run
    #    that never fires moves -------------------------------------------
    def test_the_lamp_is_armed_while_the_print_moves_and_resume_while_a_press_would_resume_it(self):
        # Paused on the button at 0.1 with the latch unlocked, resumed by the
        # press at 0.5; the lamp read at 0.05, 0.35 and 0.75.
        lamp = []
        for at in (0.05, 0.35, 0.75):
            SW._later(at, lambda: lamp.append(COOL.lamp))
        SW.press(delay=0.10)
        SW.press(delay=0.50)
        SW._later(0.90, lambda: setattr(CNC, '_reads_left', 1))
        self.assertFalse(self._run())
        self.assertEqual(lamp, [('armed', ''), ('resume', 'pause'), ('armed', '')],
                         'moving, paused on the button, moving again')
        self.assertEqual(COOL.lamp, ('off', ''), 'off once the run has ended')

    def test_a_run_that_never_fires_says_run(self):
        CNC.run_reads = 3
        self.assertFalse(self.m._run_loop())
        self.assertEqual(COOL.lamps, [('run', ''), ('off', '')])

    def test_the_lamp_says_wait_while_a_press_would_not_resume_the_job(self):
        # Each row has the job stopped by 0.3 s, reads the button at 0.45 and
        # cancels at 0.55. The two pauses breathe until 0.2, when the verdict
        # asks for a hold, or refuses fire with no hold asked, under them.
        fs, fr = machine_mod.FEED_STALL_S, machine_mod.FEED_RECOVER_S
        self.addCleanup(setattr, machine_mod, 'FEED_STALL_S', fs)
        self.addCleanup(setattr, machine_mod, 'FEED_RECOVER_S', fr)
        machine_mod.FEED_STALL_S, machine_mod.FEED_RECOVER_S = 0.1, 5.0

        def paused_under(hold, fire_ok):
            SW.press(delay=0.05)
            SW._later(0.20, lambda: (setattr(COOL, '_hold', hold), setattr(COOL, '_fire_ok', fire_ok)))
        rows = (
            ('a cooling hold', lambda: SW._later(0.05, lambda: setattr(COOL, '_fire_ok', False)),
             'cooling'),
            ('a feed hold', lambda: setattr(self.m, '_feeder', FakeFeeder(written=100)), 'feed'),
            ('a pause under a cooling hold', lambda: paused_under(True, True), 'cooling'),
            ('a pause under a set lock', lambda: paused_under(False, False), 'cooling'),
        )
        for name, arrange, why in rows:
            with self.subTest(name):
                self.tearDown()
                self.setUp()
                del COOL.lamps[:]
                lamp = []
                arrange()
                SW._later(0.45, lambda: lamp.append(COOL.lamp))
                SW._later(0.55, lambda: setattr(self.m, '_running_action_cancelled', True))
                self.assertTrue(self._run())
                self.assertEqual(lamp, [('wait', why)])

    def _hold_events(self):
        return [e for e in EVENTS if e.startswith('fault:') or e in ('print:paused', 'print:resumed')]

    def _hold_and_clear(self, name, reason=''):
        clock = MachineClock(self, self.m)

        def hold():
            COOL.name = name
            COOL.reason = reason
            COOL._fire_ok = False
        clock.at(0.05, hold)
        clock.at(0.40, self._release)
        clock.press(0.60)                       # the press the relock costs
        clock.at(0.90, lambda: setattr(CNC, '_reads_left', 1))
        self._run()

    def test_the_app_hears_why_a_print_is_held(self):
        for name, reason, fault in (
                ('OVERTEMP', '', 'coolant_recoverable_alert'),
                ('BUMP', '', 'head_accel_x_alert'),
                ('FLAME', '', 'lid_ir_1st_quartile_alert'),
                ('SENSOR', '', 'coolant_hardware_fault')):
            with self.subTest(name=name, fault=fault):
                self.tearDown()
                self.setUp()
                self._hold_and_clear(name, reason)
                self.assertEqual(self._hold_events()[:4],
                                 ['fault:%s:set' % fault, 'print:paused',
                                  'fault:%s:reset' % fault, 'print:resumed'])

    def test_an_engine_fail_tier_ends_the_print_with_no_pause_no_retrace_and_no_resume(self):
        # FIRE, CRASH, AIRFLOW and CRITICAL never offer a resume: the engine
        # has stopped the kernel itself, and its stop's ramp still reads
        # running on the pass that reads the verdict. The app hears the
        # fault; the print is not paused, nothing is retraced, and it does
        # not resume when the verdict later clears and the button is pressed.
        for name, reason, fault in (('CRASH', '', 'head_accel_x_alert'),
                                    ('FIRE', '', 'lid_ir_1st_quartile_alert'),
                                    ('AIRFLOW', 'AIRFLOW: exhaust 11640 under', 'exhaust_fan_alert'),
                                    ('AIRFLOW', 'AIRFLOW: intake_2 0 under', 'intake_2_fan_alert'),
                                    ('AIRFLOW', 'AIRFLOW: intake_1 0 under', 'intake_1_fan_alert'),
                                    ('AIRFLOW', 'AIRFLOW: air_assist 0 under', 'air_assist_alert'),
                                    ('AIRFLOW', 'AIRFLOW: an unnamed fan under', None),
                                    ('CRITICAL', '', 'interior_temp_alert')):
            with self.subTest(name=name):
                self.tearDown()
                self.setUp()
                clock = MachineClock(self, self.m)
                CNC.stop_reads = 3

                def engine_stop():
                    CNC.outside_stop()
                    COOL.name = name
                    COOL.reason = reason
                    COOL._fire_ok = False
                clock.at(0.05, engine_stop)
                clock.at(0.40, self._release)
                clock.press(0.60)
                self.assertTrue(self._run())
                self.assertEqual(self._hold_events(),
                                 ['fault:%s:set' % fault, 'fault:%s:reset' % fault] if fault else [])
                self.assertFalse([w for w in CNC.writes if w[0] == 'resume'])
                self.assertTrue(self.m._running_action_cancelled)
                # One stop of the client's own, with the latch locked ahead
                # of it, and the loop waits out the ramp it met.
                self.assertEqual(CNC.writes.count(('stop', 1)), 1)
                self.assertLess(CNC.writes.index(('laser_latch', 1)), CNC.writes.index(('stop', 1)))

    def test_an_engine_fail_tier_ends_a_print_that_is_paused_held_or_already_stopped(self):
        # FIRE read with the print paused on the button, paused and disarmed
        # past the grace (1 s here), held on a pause tier, or with the
        # engine's stop already ended (the kernel idle on the pass that reads
        # the verdict): the print ends on that pass, the app hears the fault,
        # nothing resumes and nothing parks. A paused print waits for its
        # press, and a held one to its bound: neither sits on the fail tier.
        for state in ('paused', 'disarmed', 'held', 'idle'):
            with self.subTest(state=state):
                self.tearDown()
                self.setUp()
                self._grace(1.0)
                clock = MachineClock(self, self.m)
                CNC.xy_steps = (500, 300)
                if state in ('paused', 'disarmed'):
                    clock.press(0.05)
                elif state == 'held':
                    clock.at(0.05, lambda: (setattr(COOL, 'name', 'BUMP'),
                                            setattr(COOL, '_fire_ok', False)))

                def engine_stop():
                    CNC.outside_stop()
                    COOL.name = 'FIRE'
                    COOL._fire_ok = False
                if state == 'disarmed':
                    clock.at(1.4, lambda: self.assertFalse(COOL.armed, 'disarmed past the grace'))
                clock.at(1.5 if state == 'disarmed' else 1.0, engine_stop)
                self.assertTrue(self._run())
                self.assertLess(clock.elapsed, 2.0)
                self.assertIn('fault:lid_ir_1st_quartile_alert:set', self._hold_events())
                self.assertNotIn('print:resumed', self._hold_events())
                self.assertFalse([w for w in CNC.writes if w[0] == 'resume' and w[1] > 0])
                self.assertEqual(CNC.latch, 1)
                self.m._return_home(None)
                self.assertNotIn(('clear_pulse', 1), CNC.writes)

    def test_a_stop_inside_a_pauses_or_a_holds_own_ramp_is_followed_by_no_motion_and_no_unlock(self):
        # A pause or a hold stops, waits for the ramp, retraces and unlocks
        # in one piece, on one pass's reading of the flags and the verdict.
        # A stop that lands inside that ramp (the stop signal's handler, the
        # engine's CRASH under a button pause, the same under a pause-tier
        # hold) is followed by no backward run, no resume and no unlock.
        gfcloud = gfcloud_module()

        class Service:
            def request_stop(self):
                pass
        for name in ('the stop signal under a button pause', 'CRASH under a button pause',
                     'CRASH under a hold'):
            with self.subTest(name):
                self.tearDown()
                self.setUp()
                clock = MachineClock(self, self.m)
                CNC.stop_reads = 5                  # the pause's or the hold's own stop ramps
                CNC.xy_steps = (500, 300)
                if name == 'CRASH under a hold':
                    clock.at(0.05, lambda: (setattr(COOL, 'name', 'BUMP'),
                                            setattr(COOL, '_fire_ok', False)))
                else:
                    clock.press(0.05)
                mark = []

                def lands():
                    self.assertTrue(CNC._ramping, 'the stop was staged outside the ramp')
                    if name.startswith('the stop signal'):
                        gfcloud.stop_from_signal(self.m, Service())
                    else:
                        CNC.outside_stop()
                        CNC.engine_holds = True
                        COOL.name = 'CRASH'
                        COOL._fire_ok = False
                    mark.append(len(CNC.writes))
                clock.at(0.12 if name == 'CRASH under a hold' else 0.07, lands)
                self.assertTrue(self._run())
                after = CNC.writes[mark[0]:]
                self.assertFalse([w for w in after if w[0] == 'resume'], after)
                self.assertNotIn(('laser_latch', 0), after)
                self.assertEqual(CNC.latch, 1)
                self.assertTrue(self.m._running_action_cancelled)
                if not name.startswith('the stop signal'):
                    self.assertNotIn('print:paused', self._hold_events())
                    # The app hears why the print ended: the look reports
                    # the fault, and no later pass runs to report it.
                    self.assertIn('fault:head_accel_x_alert:set', self._hold_events())
                    self.m._return_home(None)       # stopped from outside: no park
                    self.assertNotIn(('clear_pulse', 1), CNC.writes)

    def test_a_stop_that_lands_before_the_run_start_starts_no_run(self):
        # The last look before the run start: a stop that lands after the
        # run's own checks and before the run is asked for (the stop
        # signal's handler under a motion, the shutdown alone under a
        # motion the service accepted after the handler ran, its cancel
        # clear, the engine's CRASH under a print) starts no run, the
        # latch ends locked, and the action ends canceled. A print's armed
        # report is cleared there.
        gfcloud = gfcloud_module()

        class Service:
            def request_stop(self):
                pass
        for name in ('the stop signal under a motion', 'the shutdown alone under a motion',
                     'CRASH under a print'):
            with self.subTest(name):
                self.tearDown()
                self.setUp()
                MachineClock(self, self.m)
                if name.endswith('under a motion'):
                    keys = self.m._pause_ticks

                    def stop_lands():
                        if name.startswith('the stop signal'):
                            gfcloud.stop_from_signal(self.m, Service())
                        else:
                            self.m._shutting_down = True
                        return keys()
                    self.m._pause_ticks = stop_lands
                    aborted = self.m._run_loop(lit=False)
                else:
                    wake = self.m._run_wake
                    clear = wake.clear

                    def crash_lands():
                        wake.clear = clear
                        CNC.outside_stop()
                        CNC.engine_holds = True
                        COOL.name = 'CRASH'
                        COOL._fire_ok = False
                        clear()
                    wake.clear = crash_lands
                    aborted = self._run()
                    self.assertIn('fault:head_accel_x_alert:set', self._hold_events())
                    self.assertFalse(COOL.armed)
                self.assertTrue(aborted)
                self.assertNotIn(('run', 1), CNC.writes)
                self.assertEqual(CNC.latch, 1)
                self.assertTrue(self.m._running_action_cancelled)

    def test_a_verdict_published_after_the_pass_read_it_stops_the_resume(self):
        # A paused print; the engine's stop lands (the kernel is idle
        # already), the operator presses to resume, and FIRE is published
        # after the pass has read its verdict and before the resume is
        # written: no resume, and no park after it.
        clock = MachineClock(self, self.m)
        CNC.xy_steps = (500, 300)
        clock.press(0.05)                           # pause
        clock.press(1.00)                           # resume
        real = self.m._resume_retraced

        def resume(lead):
            CNC.engine_holds = True
            COOL.name = 'FIRE'
            COOL._fire_ok = False
            return real(lead)
        self.m._resume_retraced = resume
        self.assertTrue(self._run())
        self.assertFalse([w for w in CNC.writes if w[0] == 'resume' and w[1] > 0])
        self.assertNotIn('print:resumed', self._hold_events())
        self.m._return_home(None)
        self.assertNotIn(('clear_pulse', 1), CNC.writes)

    def test_a_cancel_during_the_first_backward_run_stops_the_second(self):
        # A job whose resume window needs one more backward run: a cancel
        # that lands while the first one plays is followed by no second.
        self._job_that_retraces_twice()
        clock = MachineClock(self, self.m)
        clock.press(0.05)                           # pause
        clock.at(0.06, lambda: setattr(self.m, '_running_action_cancelled', True))
        self.assertTrue(self._run())
        self.assertEqual(len([w for w in CNC.writes if w[0] == 'resume' and w[1] < 0]), 1)
        self.assertNotIn(('laser_latch', 0), CNC.writes)

    def test_a_backward_run_stopped_short_from_outside_cancels_the_print(self):
        # Another writer (an init script's stop, which locks the latch too)
        # stops a backward run short of its waypoint: the retrace failed,
        # and the print is canceled there. No unlock, no resume, no park
        # after it (a stop this client did not make), and the latch ends
        # locked. The button pause's run, the extra run of a pause whose
        # resume window needs one, and a cooling hold's run alike, stopped
        # a third of the way; the button pause's run and the extra run also
        # stopped 1 byte short of the waypoint, where the room retraced
        # still covers the lead. The presses at 0.50 and 1.00 resume
        # nothing. A run whose end cannot be read is not known to be whole,
        # and fails the same way (a park may follow that one: nobody else
        # stopped it): the button pause's run, and the extra run where the
        # room it would have retraced covers the lead, the counter readable
        # again after that one read.
        rows = (('the button pause', 1, 'stopped short'),
                ('the button pause, 1 byte short', 1, 'stopped 1 short'),
                ('the extra run', 2, 'stopped short'),
                ('the extra run, 1 byte short', 2, 'stopped 1 short'),
                ('a cooling hold', 1, 'stopped short'),
                ('its end unread', 1, 'blind'),
                ('the extra run, its end unread', 2, 'blind once'))
        for name, run, act in rows:
            with self.subTest(name):
                self.tearDown()
                self.setUp()
                clock = MachineClock(self, self.m)
                CNC.xy_steps = (500, 300)
                if run == 2:
                    # Stopped 1 byte short or its end unread, the extra run
                    # of this job still retraces the lead its window needs.
                    self._job_that_retraces_twice(3500 if act == 'stopped short' else 3000)
                on_backward({run: act})
                self.addCleanup(vars(CNC).pop, 'resume', None)
                if name == 'a cooling hold':
                    clock.at(0.05, lambda: setattr(COOL, '_fire_ok', False))
                    clock.at(0.30, self._release)
                else:
                    clock.press(0.05)
                clock.press(0.50)
                clock.press(1.00)
                clock.at(1.50, lambda: setattr(CNC, '_reads_left', 1))
                self.assertTrue(self._run())
                self.assertTrue(self.m._running_action_cancelled)
                self.assertTrue([w for w in CNC.writes if w[0] == 'resume' and w[1] < 0])
                self.assertFalse([w for w in CNC.writes if w[0] == 'resume' and w[1] > 0])
                self.assertNotIn(('laser_latch', 0), CNC.writes)
                self.assertEqual(CNC.latch, 1)
                if 'its end unread' not in name:
                    self.m._return_home(None)
                    self.assertNotIn(('clear_pulse', 1), CNC.writes)

    def test_a_stop_another_writer_made_cancels_the_print_wherever_it_lands(self):
        # The kernel's count of stop requests, read at the arm and at every
        # look before an unlock: a request this client did not make
        # (an init script's stop, which locks the latch too) cancels the
        # print with no unlock, no resume and no park, also where the
        # backward run still ends whole: on its tail past the waypoint, on
        # the pause's own stop ramp, on the print's deceleration from a stop
        # that landed just before the pause, and in the idle gap between the
        # backward run's end and the unlock. The client's own stops (the
        # pause's) are its own: the other pause tests resume.
        for window in ('the backward run', 'the pause stop ramp', 'just before the pause',
                       'the idle gap', 'inside the client\'s own stop'):
            with self.subTest(window):
                self.tearDown()
                self.setUp()
                vars(CNC).pop('resume', None)       # the last rows' stand-ins
                vars(CNC).pop('stop', None)
                clock = MachineClock(self, self.m)
                CNC.xy_steps = (500, 300)

                def outside():
                    CNC.outside_stop()
                    CNC.latch = CNC.hw_latch = 1
                if window == 'the backward run':
                    resume = CNC.resume

                    def walked(steps):
                        resume(steps)
                        if steps < 0:
                            CNC._stop_requests += 1     # the run ends whole all the same
                            CNC.latch = CNC.hw_latch = 1
                    CNC.resume = walked
                    self.addCleanup(vars(CNC).pop, 'resume', None)
                    clock.press(0.05)
                elif window == 'the pause stop ramp':
                    CNC.stop_reads = 5
                    clock.press(0.05)
                    clock.at(0.07, outside)
                elif window == 'just before the pause':
                    CNC.stop_reads = 5
                    clock.at(0.05, outside)
                    clock.press(0.06)
                elif window == 'inside the client\'s own stop':
                    stop = CNC.stop

                    def raced():
                        CNC._stop_requests += 1         # another writer's, inside the write
                        CNC.latch = CNC.hw_latch = 1
                        stop()
                    CNC.stop = raced
                    self.addCleanup(vars(CNC).pop, 'stop', None)
                    clock.press(0.05)
                else:
                    played, reads = self.m._played, []

                    def gap():
                        reads.append(1)
                        if len(reads) == 2:     # the read after the backward run's end
                            CNC._stop_requests += 1
                        return played()
                    self.m._played = gap
                    clock.press(0.05)
                clock.press(0.50)
                clock.press(1.00)
                clock.at(1.50, lambda: setattr(CNC, '_reads_left', 1))
                self.assertTrue(self._run())
                self.assertTrue(self.m._running_action_cancelled)
                self.assertNotIn(('laser_latch', 0), CNC.writes)
                self.assertFalse([w for w in CNC.writes if w[0] == 'resume' and w[1] > 0])
                self.assertEqual(CNC.latch, 1)
                self.m._return_home(None)
                self.assertNotIn(('clear_pulse', 1), CNC.writes)

    def test_the_clients_own_stop_is_judged_across_the_counts_wrap(self):
        # The kernel's count is 32 bits. Held at 2**32 - 1, a count of 0
        # after the client's stop is its own (taken); 1 holds another
        # writer's request too (kept, and the next look cancels).
        for now, own in ((0, True), (1, False)):
            with self.subTest(now=now):
                self.tearDown()
                self.setUp()
                vars(CNC).pop('stop', None)
                self.m._stop_count = (1 << 32) - 1

                def stop(now=now):
                    CNC.writes.append(('stop', 1))
                    CNC._stop_requests = now
                CNC.stop = stop
                self.addCleanup(vars(CNC).pop, 'stop', None)
                self.m._own_stop()
                self.assertEqual(self.m._stop_count, now if own else (1 << 32) - 1)
                self.assertIs(self.m._stop_count_moved(), not own)

    def test_a_count_of_stop_requests_that_cannot_be_read_fails_closed(self):
        # Unread at the arm, the run holds no count: the print does not start
        # (the arm itself: test_a_stop_another_writer_makes_after_the_arm_...).
        # Unread at the look before the pause's unlock: the print is canceled
        # there.
        for when in ('the start', 'the unlock'):
            with self.subTest(when):
                self.tearDown()
                self.setUp()
                clock = MachineClock(self, self.m)
                if when == 'the start':
                    CNC.stop_requests_error = OSError(errno.ENOENT, 'ENOENT')
                else:
                    clock.at(0.06, lambda: setattr(CNC, 'stop_requests_error',
                                                   OSError(errno.EIO, 'EIO')))
                    clock.press(0.05)
                self.assertTrue(self._run())
                self.assertTrue(self.m._running_action_cancelled)
                self.assertNotIn(('laser_latch', 0), CNC.writes)
                if when == 'the start':
                    self.assertNotIn(('run', 1), CNC.writes)

    def test_the_client_witness_cancels_a_print_on_emission_with_no_run_playing(self):
        # A print paused on the button: the kernel idle, the latch unlocked
        # for the press. The laser's gated output counted there, from 3 s
        # after the run was last seen playing, is energy no run commanded:
        # the latch locked, a stop, the print canceled, nothing resumed and
        # no park. Inside the 3 s (the sample window's lag) it is not judged.
        # A count that cannot be read three times in a row is met the same
        # way.
        for case in ('emission', 'inside the hold-off', 'unreadable'):
            with self.subTest(case):
                self.tearDown()
                self.setUp()
                clock = MachineClock(self, self.m)
                CNC.xy_steps = (500, 300)
                clock.press(0.05)                   # pause
                if case == 'emission':
                    clock.at(0.30, lambda: setattr(CNC, 'emission', 4))
                elif case == 'inside the hold-off':
                    clock.at(0.30, lambda: setattr(CNC, 'emission', 4))
                    clock.at(2.00, lambda: setattr(CNC, 'emission', 0))
                    clock.press(3.50)               # resume
                    clock.at(4.00, lambda: setattr(CNC, '_reads_left', 1))
                else:
                    clock.at(0.30, lambda: setattr(CNC, 'laser_on_sampled_error',
                                                   OSError(errno.EIO, 'EIO')))
                aborted = self._run()
                if case == 'inside the hold-off':
                    self.assertFalse(aborted)
                    self.assertIn(('resume', 1950), CNC.writes)
                    continue
                self.assertTrue(aborted)
                self.assertTrue(self.m._running_action_cancelled)
                self.assertGreaterEqual(clock.elapsed, machine_mod.WITNESS_HOLDOFF_S)
                self.assertFalse([w for w in CNC.writes if w[0] == 'resume' and w[1] > 0])
                self.assertEqual(CNC.latch, 1)
                unlock = len(CNC.writes) - 1 - CNC.writes[::-1].index(('laser_latch', 0))
                after = CNC.writes[unlock:]
                self.assertLess(after.index(('laser_latch', 1)), after.index(('stop', 1)),
                                'the latch locked, then the stop')
                self.m._return_home(None)
                self.assertNotIn(('clear_pulse', 1), CNC.writes)

    def test_the_armed_loops_beat_for_the_cooling_reporter(self):
        # Every loop that runs while a print is armed bumps the reporter's
        # heartbeat on each pass (a hung one goes silent to the engine, and
        # one that does not beat is stopped by the engine's dead-man): the
        # run loop paused on the button, the button wait, the warm-up, the
        # arm's wait on the cooling verdict and the wait for a stop's ramp,
        # each beating between 1 s and 2 s of a wait that lasts past 2 s.
        for loop in ('the run loop', 'the button wait', 'the warm-up', 'the verdict wait',
                     'the ramp wait'):
            with self.subTest(loop):
                self.tearDown()
                self.setUp()
                clock = MachineClock(self, self.m)
                beats = []
                clock.at(1.00, lambda: beats.append(getattr(COOL, 'ticks', 0)))
                clock.at(2.00, lambda: beats.append(getattr(COOL, 'ticks', 0)))
                if loop == 'the run loop':
                    clock.press(0.05)
                    clock.press(2.10)
                    clock.at(2.50, lambda: setattr(CNC, '_reads_left', 1))
                    self.assertFalse(self._run())
                elif loop == 'the button wait':
                    clock.press(2.10)
                    self.m._button_wait({'id': 42})
                elif loop == 'the warm-up':
                    self.m._dwell('warm_up')        # WARM_UP_DEFAULT_S, 3 s
                elif loop == 'the ramp wait':
                    CNC._state = MachineState.RUNNING
                    CNC._reads_left = 10 ** 9
                    clock.at(2.10, lambda: setattr(CNC, '_reads_left', 1))
                    self.assertTrue(self.m._wait_kernel_idle())
                else:
                    COOL._fire_ok = False
                    clock.at(2.10, self._release)
                    self.m._verdict_wait()
                self.assertFalse(self.m._running_action_cancelled)
                self.assertGreaterEqual(beats[1] - beats[0], 2, 'a beat on every pass')

    def test_a_cancel_between_a_holds_clearing_and_its_unlock_leaves_the_latch_locked(self):
        # The three unlocks inside a run: a button pause's own, after its
        # retrace; the re-arm of a hold whose verdict locked the latch; and
        # the same for a print paused on the button. A cancel that lands
        # after the pass read its flags is followed by no unlock.
        for name, since in (('the pause', 0.0), ('held', 0.5), ('paused', 0.5)):
            with self.subTest(name):
                self.tearDown()
                self.setUp()
                clock = MachineClock(self, self.m)
                if name != 'held':
                    clock.press(0.05)
                if name != 'the pause':
                    clock.at(0.30, lambda: setattr(COOL, '_fire_ok', False))    # the latch locks
                    clock.at(0.60, self._release)
                real = self.m._unlock_in_run
                seen = []

                def unlock():
                    if clock.elapsed >= since:
                        seen.append(len(CNC.writes))
                        self.m._running_action_cancelled = True     # lands after the pass's read
                    return real()
                self.m._unlock_in_run = unlock
                self.assertTrue(self._run())
                self.assertTrue(seen, 'the unlock was never reached')
                self.assertNotIn(('laser_latch', 0), CNC.writes[seen[0]:])

    def test_a_hold_with_no_message_of_its_own_is_a_plain_pause(self):
        for name, reason in (('COLD', ''), ('EXT', '')):
            with self.subTest(name=name, reason=reason):
                self.tearDown()
                self.setUp()
                self._hold_and_clear(name, reason)
                self.assertEqual(self._hold_events()[:2], ['print:paused', 'print:resumed'])

    def test_the_fault_the_app_hears_follows_the_verdict_that_holds(self):
        # Held on OVERTEMP from 0.05, the name SENSOR from 0.2 (fire still
        # refused), COLD from 0.35 (no fault of its own), clean at 0.5, the
        # press at 0.7: each change resets the old fault before the new one
        # is set.
        clock = MachineClock(self, self.m)
        clock.at(0.05, lambda: (setattr(COOL, 'name', 'OVERTEMP'), setattr(COOL, '_fire_ok', False)))
        clock.at(0.20, lambda: setattr(COOL, 'name', 'SENSOR'))
        clock.at(0.35, lambda: setattr(COOL, 'name', 'COLD'))
        clock.at(0.50, self._release)
        clock.press(0.70)
        clock.at(1.00, lambda: setattr(CNC, '_reads_left', 1))
        self.assertFalse(self._run())
        self.assertEqual(self._hold_events(),
                         ['fault:coolant_recoverable_alert:set', 'print:paused',
                          'fault:coolant_recoverable_alert:reset', 'fault:coolant_hardware_fault:set',
                          'fault:coolant_hardware_fault:reset', 'print:resumed'])

    def test_an_action_that_ends_in_an_exception_leaves_no_fault_set(self):
        # The action fails while a fault is up: motion() resets it on the
        # way out.
        self.m._q_msg_tx = queue.Queue()        # the base class's own events

        def held_then_failed(msg):
            self.m._fault_report({'verdict': 'OVERTEMP'})
            raise RuntimeError('the job failed while held')
        self.m._motion = held_then_failed
        with self.assertRaises(RuntimeError):
            self.m.motion({'id': 42, 'action_type': 'print', 'motion_url': 'x'})
        self.assertEqual(self._hold_events(), ['fault:coolant_recoverable_alert:set',
                                               'fault:coolant_recoverable_alert:reset'])
        self.assertIsNone(self.m._fault_up)

    def test_no_fault_stays_set_at_the_service(self):
        # Canceled while held: the record at the service must not keep it.
        def hold():
            COOL.name = 'OVERTEMP'
            COOL._fire_ok = False
        threading.Timer(0.05, hold).start()
        threading.Timer(0.40, lambda: setattr(self.m, '_running_action_cancelled', True)).start()
        self._run()
        events = self._hold_events()
        self.assertIn('fault:coolant_recoverable_alert:set', events)
        self.assertIn('fault:coolant_recoverable_alert:reset', events)
        self.assertIsNone(self.m._fault_up)

    def test_every_start_resets_every_hold_fault_in_the_map(self):
        # A client stopped mid-hold (the fail tiers restart it) could not
        # reset its own fault: the next start resets every fault in the map,
        # and sets none.
        self.m.start(None, queue.Queue())
        faults = set(machine_mod.HOLD_FAULTS.values()) | {f for _, f in machine_mod.AIRFLOW_FAULTS}
        self.assertEqual({e for e in EVENTS if e.startswith('fault:')},
                         {'fault:%s:reset' % f for f in faults})

    def test_a_hold_past_its_bound_cancels(self):
        # the bound is clamped to 60 s and up: patch the reader the loop uses
        self.m._hold_max_s = lambda: 0.3
        threading.Timer(0.05, lambda: setattr(COOL, '_fire_ok', False)).start()
        aborted = self._run()
        self.assertTrue(aborted)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertNotIn(('resume', 1950), CNC.writes)
        self.assertNotIn(('laser_latch', 0), CNC.writes)     # a hold that ends in a cancel never unlocks

    def test_the_lid_ends_a_verdict_hold(self):
        threading.Timer(0.05, lambda: setattr(COOL, '_fire_ok', False)).start()
        SW.open_lid(delay=0.4)
        aborted = self._run()
        self.assertTrue(aborted)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertEqual(CNC.writes.count(('stop', 1)), 1)     # the hold's stop, no second

    def test_a_lost_verdict_holds_and_falls_back(self):
        # Missing from 0.05 to 1.6: the latch locks at the first missing read
        # and the job holds, but one late publish is no engine gone, so the
        # fallback (the loop heater off, the run airflow) waits until the
        # verdict has been missing VERDICT_FALLBACK_S, and comes once.
        clock = MachineClock(self, self.m)
        early = []
        clock.at(0.05, lambda: setattr(COOL, 'stale', True))
        clock.at(0.05 + machine_mod.VERDICT_FALLBACK_S - 0.2,
                 lambda: early.append((self.heater_offs, COOL.fallbacks, CNC.latch)))
        clock.at(1.60, lambda: setattr(COOL, 'stale', False))
        clock.press(1.80)                       # the press the relock costs
        clock.at(2.10, lambda: setattr(CNC, '_reads_left', 1))
        aborted = self._run()
        self.assertFalse(aborted)
        self.assertEqual(early, [(0, 0, 1)], 'locked at once, no fallback for a short absence')
        self.assertEqual(self.heater_offs, 1)
        self.assertEqual(COOL.fallbacks, 1)
        w = CNC.writes
        self.assertIn(('laser_latch', 1), w)
        self.assertIn(('resume', -2000), w)
        self.assertIn(('laser_latch', 0), w)
        self.assertIn(('resume', 1950), w)
        self.assertEqual(CNC.starts[-1], ('resume', 0, 0))

    def test_a_held_job_resumes_only_once_the_engine_acknowledges_its_window(self):
        # Held at 0.05 (the latch locked); at 0.30 fire is permitted and the
        # hold lifted, but the engine does not acknowledge the armed window:
        # no unlock, and the press at 0.45 resumes nothing. The
        # acknowledgment at 0.60 unlocks, and the press at 0.80 resumes.
        clock = MachineClock(self, self.m)
        seen = []
        clock.at(0.05, lambda: setattr(COOL, '_fire_ok', False))
        clock.at(0.30, lambda: (self._release(), setattr(COOL, 'ack', False)))
        clock.press(0.45)
        clock.at(0.55, lambda: seen.append((CNC.latch, ('resume', 1950) in CNC.writes)))
        clock.at(0.60, lambda: setattr(COOL, 'ack', True))
        clock.press(0.80)
        clock.at(1.10, lambda: setattr(CNC, '_reads_left', 1))
        self.assertFalse(self._run())
        self.assertEqual(seen, [(1, False)], 'locked and not resumed until the acknowledgment')
        self.assertEqual([s for s in CNC.starts if s[0] == 'resume'], [('resume', 0, 0)])

    def test_a_press_with_the_verdicts_release_in_one_step_resumes_nothing(self):
        # Paused on the button at 0.05; the verdict refuses fire from 0.20
        # (the latch locked under the pause). At 0.40, in one step, the
        # verdict permits fire again and the button is pressed: that press
        # was taken under the lock, and the pass that unlocks forgets it.
        # The job stays paused with the button breathing for a new press,
        # and the press at 0.70 resumes it.
        clock = MachineClock(self, self.m)
        seen = []
        clock.press(0.05)
        clock.at(0.20, lambda: setattr(COOL, '_fire_ok', False))
        clock.at(0.40, lambda: (self._release(), SW._edge(InputSwitch.SW_BUTTON, True),
                                SW._edge(InputSwitch.SW_BUTTON, False)))
        clock.at(0.55, lambda: seen.append((('resume', 1950) in CNC.writes, CNC.latch, COOL.lamp)))
        clock.press(0.70)
        clock.at(1.00, lambda: setattr(CNC, '_reads_left', 1))
        self.assertFalse(self._run())
        self.assertEqual(seen, [(False, 0, ('resume', 'pause'))], 'unlocked, not resumed, asking for a new press')
        self.assertEqual([s for s in CNC.starts if s[0] == 'resume'], [('resume', 0, 0)])

    def test_a_press_on_a_latch_locked_unseen_resumes_nothing(self):
        # Paused on the button at 0.05 (the latch unlocked after the
        # retrace). At 0.30 the latch is locked by a writer this loop did not
        # hear from, which sets the board's button latch, so the press at
        # 0.50 is taken under that lock: the job does not resume dark, it
        # stays paused. A button latch that cannot be read at the press ends
        # the job there.
        for case in ('set', 'unreadable'):
            with self.subTest(case):
                self.tearDown()
                self.setUp()
                clock = MachineClock(self, self.m)
                ended = []
                clock.press(0.05)
                if case == 'set':
                    clock.at(0.30, lambda: CNC.laser_latch(1))
                else:
                    clock.at(0.30, lambda: setattr(CNC, 'button_latch_error', OSError(errno.EIO, 'EIO')))
                clock.press(0.50)
                clock.at(0.90, lambda: (ended.append(self.m._running_action_cancelled),
                                        setattr(self.m, '_running_action_cancelled', True)))
                self.assertTrue(self._run())
                self.assertEqual([s for s in CNC.starts if s[0] == 'resume'], [])
                self.assertEqual(ended, [] if case == 'unreadable' else [False],
                                 'unreadable: ended at the press; set: still paused at 0.9')

    def test_the_button_goes_amber_in_the_pass_that_locks_the_latch(self):
        # Held at 0.05; clean at 0.30, so the latch is unlocked and the button
        # breathes for the press; the verdict refuses fire again at 0.45. The
        # lock and the button going amber land at one machine time: no pass
        # breathes over a latch just locked.
        clock = MachineClock(self, self.m)
        log = []
        lock = CNC.laser_latch
        self.addCleanup(vars(CNC).pop, 'laser_latch', None)
        CNC.laser_latch = lambda v: (log.append(('latch', int(v), round(clock.elapsed, 6))), lock(v))
        self.addCleanup(vars(COOL).pop, 'set_lamp', None)
        COOL.set_lamp = lambda word, why='': log.append(('lamp', word, round(clock.elapsed, 6)))
        clock.at(0.05, lambda: setattr(COOL, '_fire_ok', False))
        clock.at(0.30, self._release)
        clock.at(0.45, lambda: setattr(COOL, '_fire_ok', False))
        clock.at(0.80, lambda: setattr(self.m, '_running_action_cancelled', True))
        self._run()
        relock = [e for e in log if e[:2] == ('latch', 1) and e[2] >= 0.45][0]
        dark = [e for e in log if e[0] == 'lamp' and e[2] >= 0.45][0]
        self.assertEqual(dark[1:], ('wait', relock[2]), 'the lamp asked on over the locked latch')

    def test_a_verdict_held_resume_waits_for_a_press_that_reached_the_laser(self):
        # Held by the verdict at 0.05 (the latch locked); clean at 0.30, so
        # the latch is unlocked and the button breathes. At 0.40 a writer
        # this loop did not hear from locks the latch, which sets the board's
        # button latch, so the press at 0.50 is taken under it: the job does
        # not resume dark, it waits for a new press. A button latch that
        # cannot be read at the press ends the job there.
        for case in ('set', 'unreadable'):
            with self.subTest(case):
                self.tearDown()
                self.setUp()
                clock = MachineClock(self, self.m)
                ended = []
                clock.at(0.05, lambda: setattr(COOL, '_fire_ok', False))
                clock.at(0.30, self._release)
                if case == 'set':
                    clock.at(0.40, lambda: CNC.laser_latch(1))
                else:
                    clock.at(0.40, lambda: setattr(CNC, 'button_latch_error', OSError(errno.EIO, 'EIO')))
                clock.press(0.50)
                clock.at(0.90, lambda: (ended.append(self.m._running_action_cancelled),
                                        setattr(self.m, '_running_action_cancelled', True)))
                self.assertTrue(self._run())
                self.assertEqual([s for s in CNC.starts if s[0] == 'resume'], [])
                self.assertEqual(ended, [] if case == 'unreadable' else [False],
                                 'unreadable: ended at the press; set: still held at 0.9')

    def test_each_absence_of_the_verdict_has_its_own_fallback(self):
        # Missing from 0.05 to 1.6 and again from 2.0 to 3.6: each absence
        # longer than VERDICT_FALLBACK_S takes the fallback once, the second
        # as well as the first.
        clock = MachineClock(self, self.m, horizon=6.0)
        clock.at(0.05, lambda: setattr(COOL, 'stale', True))
        clock.at(1.60, lambda: setattr(COOL, 'stale', False))
        clock.at(2.00, lambda: setattr(COOL, 'stale', True))
        clock.at(3.60, lambda: setattr(COOL, 'stale', False))
        clock.at(4.00, lambda: setattr(self.m, '_running_action_cancelled', True))
        self.assertTrue(self._run())
        self.assertEqual((self.heater_offs, COOL.fallbacks), (2, 2))

    def test_a_verdict_lost_under_a_hold_that_locked_the_latch_still_falls_back(self):
        # A hold locks the latch at 0.05; the engine is gone from 0.3. The
        # fallback is the verdict's absence's, whatever locked the latch.
        clock = MachineClock(self, self.m)
        clock.at(0.05, lambda: setattr(COOL, '_fire_ok', False))
        clock.at(0.30, lambda: setattr(COOL, 'stale', True))
        clock.at(2.00, lambda: setattr(self.m, '_running_action_cancelled', True))
        self.assertTrue(self._run())
        self.assertEqual((self.heater_offs, COOL.fallbacks), (1, 1))

    def test_a_verdict_that_refuses_fire_without_a_hold_holds_the_job(self):
        # An absent fire_ok reads as false, and nothing in the document asks
        # for a hold (a restarted engine that has heard no report yet
        # publishes that pair). Mid-run the latch locks and the job holds as
        # under a hold, never played on dark to its end: once fire is
        # permitted again the latch is unlocked and a new press resumes it.
        clock = MachineClock(self, self.m)
        clock.at(0.05, lambda: setattr(COOL, 'absent', ('fire_ok',)))
        clock.at(0.40, lambda: setattr(COOL, 'absent', ()))
        clock.press(0.70)
        clock.at(1.00, lambda: setattr(CNC, '_reads_left', 1))
        self.assertFalse(self._run())
        w = CNC.writes
        self.assertLess(w.index(('laser_latch', 1)), w.index(('stop', 1)), 'the latch first, then the hold')
        self.assertEqual([s for s in CNC.starts if s[0] == 'resume'], [('resume', 0, 0)],
                         'one resume, on the press after the unlock')

    def test_a_run_does_not_start_on_a_verdict_that_refuses_fire_or_without_the_press(self):
        # The last look before the run: no start under a verdict that
        # refuses fire, is missing or does not acknowledge the armed window,
        # and none without a press taken with the latch unlocked. Each way
        # the latch ends locked and the job canceled. On machine time, a run
        # that did start ends at the clock's horizon.
        for case in ('verdict', 'missing', 'unacknowledged', 'press'):
            with self.subTest(case=case):
                self.tearDown()
                self.setUp()
                MachineClock(self, self.m)
                CNC.latch = 0
                CNC.hw_latch = 0
                self.m._press_live = case != 'press'
                if case == 'verdict':
                    COOL.absent = ('fire_ok',)
                elif case == 'missing':
                    COOL.stale = True
                elif case == 'unacknowledged':
                    COOL.ack = False
                self.m._stop_count_start()      # the count its arm takes
                aborted = self.m._run_loop(pausable=True, lit=True)
                self.assertTrue(aborted)
                self.assertTrue(self.m._running_action_cancelled)
                self.assertNotIn(('run', 1), CNC.writes)
                self.assertEqual(CNC.latch, 1)
                self.assertFalse(COOL.armed)

    @staticmethod
    def _end_the_program():
        # Every forward run from here ends on its next state read.
        CNC.run_reads = 1
        CNC._reads_left = 1

    def test_a_hold_lifts_only_on_hold_false_and_resume_ok(self):
        # An absent hold reads as a hold, and an absent resume_ok as no
        # resume. With either key absent, the engine's release lifts
        # nothing: the job pauses, stays held, and the bound cancels it.
        resume = CNC.resume

        def retrace_then_release(steps):
            resume(steps)
            if steps < 0:
                COOL._hold = False                  # the engine lifts its hold
        try:
            for key in ('hold', 'resume_ok'):
                with self.subTest(absent=key):
                    CNC.__init__()
                    CNC.resume = retrace_then_release
                    COOL.__init__()
                    COOL.armed = True
                    COOL.absent = (key,)
                    COOL._hold = True               # the engine holds the job
                    self.m = make_machine()
                    SW.handler = self.m._switch_event
                    self.m._hold_max_s = lambda: 0.4
                    # A job that never holds, or that resumes, ends here
                    # instead of playing on for good.
                    end = threading.Timer(2.0, self._end_the_program)
                    end.start()
                    try:
                        aborted = self._run()
                    finally:
                        end.cancel()
                    self.assertTrue(aborted)
                    self.assertTrue(self.m._running_action_cancelled)
                    self.assertIn(('resume', -2000), CNC.writes)       # held and retraced
                    self.assertNotIn(('resume', 1950), CNC.writes)     # never resumed
        finally:
            vars(CNC).pop('resume', None)

    def test_the_button_does_not_resume_under_a_hold(self):
        # Paused at 0.05; the engine holds from 0.20 (fire refused with it,
        # as it publishes every hold: here the machine's button reserved for
        # a prompt on the control panel); the press at 0.40, the prompt's,
        # resumes nothing. Released at 0.70, the job waits unlocked for a
        # press, and the one at 0.90 resumes it.
        clock = MachineClock(self, self.m)
        resumed_before = []
        clock.press(0.05)                            # pause
        clock.at(0.20, COOL.reserve_button)
        clock.press(0.40)                            # a resume the engine forbids
        clock.at(0.70, COOL.release_button)
        clock.at(0.85, lambda: resumed_before.append(('resume', 1950) in CNC.writes))
        clock.press(0.90)
        clock.at(1.20, lambda: setattr(CNC, '_reads_left', 1))
        aborted = self._run()
        self.assertFalse(aborted)
        self.assertEqual(resumed_before, [False])
        w = CNC.writes
        self.assertEqual(w.count(('resume', 1950)), 1)
        self.assertEqual(w.count(('resume', -2000)), 1)
        self.assertEqual(CNC.starts[-1], ('resume', 0, 0))

    def test_a_button_pause_retraces_locked_and_resumes_on_one_press_after_it(self):
        # The pause at 0.05 locks the latch before its stop and unlocks it
        # once the backward run is over; a press made while it retraces
        # (0.06) does not count, and the one at 0.50 resumes, with the
        # hardware's latch cleared by it.
        clock = MachineClock(self, self.m)
        resumed_at = []
        resume = CNC.resume

        def note_resume(steps):
            resume(steps)
            if steps > 0:
                resumed_at.append(round(clock.elapsed, 2))
        CNC.resume = note_resume
        self.addCleanup(vars(CNC).pop, 'resume', None)
        clock.press(0.05)                            # pause
        clock.press(0.06)                            # inside the stop and the retrace
        clock.press(0.50)                            # resume
        clock.at(0.80, lambda: setattr(CNC, '_reads_left', 1))
        aborted = self._run()
        self.assertFalse(aborted)
        w = CNC.writes
        locked, back, unlocked = (w.index(('laser_latch', 1)), w.index(('resume', -2000)),
                                  w.index(('laser_latch', 0)))
        self.assertLess(locked, w.index(('stop', 1)))
        self.assertLess(locked, back)
        self.assertLess(back, unlocked)
        self.assertLess(unlocked, w.index(('resume', 1950)))
        self.assertEqual(len(resumed_at), 1)
        self.assertGreaterEqual(resumed_at[0], 0.50)
        self.assertEqual(CNC.starts[-1], ('resume', 0, 0))
        self.assertEqual([e for e in job_events() if e in ('print:paused', 'print:resumed')],
                         ['print:paused', 'print:resumed'])

    def _job_that_retraces_twice(self, dense_until=3500):
        """A 28160 Hz print paused where its resume window needs one more
        backward run: dense until ``dense_until`` bytes before the stop."""
        at = 102436
        stream = (bytes([POWER]) * 128 + bytes([STEP]) * 128) * 800
        stream = stream[:at - dense_until] + bytes([STEP]) * 100000
        CNC._step_freq, CNC.processed, CNC.total, CNC.stream = 28160, at, 10 ** 6, stream
        self.m._feeder = counted_feeder(stream)
        self.addCleanup(setattr, self.m, '_feeder', None)
        self.addCleanup(vars(CNC).pop, 'resume', None)
        return stream

    def test_a_button_pause_that_retraces_twice_unlocks_after_both_runs(self):
        # Both backward runs play locked, and both are over before the
        # unlock; the press after it resumes.
        self._job_that_retraces_twice()
        clock = MachineClock(self, self.m)
        clock.press(0.05)                            # pause
        clock.press(0.50)                            # resume
        clock.at(0.80, lambda: setattr(CNC, '_reads_left', 1))
        aborted = self._run()
        self.assertFalse(aborted)
        w = CNC.writes
        back = [i for i, x in enumerate(w) if x[0] == 'resume' and x[1] < 0]
        forward = [i for i, x in enumerate(w) if x[0] == 'resume' and x[1] > 0]
        locked, stopped, unlocked = (w.index(('laser_latch', 1)), w.index(('stop', 1)),
                                     w.index(('laser_latch', 0)))
        self.assertEqual(len(back), 2)
        self.assertLess(locked, stopped)
        self.assertLess(stopped, back[0])
        self.assertLess(back[1], unlocked)
        self.assertLess(unlocked, forward[0])
        self.assertEqual(CNC.unlocked_walking, [])

    def test_an_extra_run_that_fails_never_resumes(self):
        # A feed hold retraces, the latch still unlocked, a job whose resume
        # window needs one more backward run. That run refused, or the
        # engine's counter unreadable after the first run or after the
        # extra one: the job is canceled there, never resumed, and the run
        # loop's closing lock leaves the latch locked. A fault during the
        # extra run is the kernel's fault, not a cancel.
        stream = self._job_that_retraces_twice()
        with self.subTest('a fault during the extra run'):
            ok, lead = retrace_on(self.m, stream, CNC.processed, 28160, 125000,
                                  acts={2: 'fault'})
            self.assertFalse(ok)
            self.assertIsNone(lead)
        for name, acts, runs in (('the extra run refused', {2: 'refuse'}, 1),
                                 ('the counter unreadable after the first run',
                                  {1: 'blind', 2: 'see'}, 1),
                                 ('the counter unreadable after the extra run',
                                  {2: 'blind'}, 2)):
            with self.subTest(name):
                CNC.__init__()
                COOL.__init__()
                COOL.armed = True
                del EVENTS[:]
                self.m = make_machine()
                SW.handler = self.m._switch_event
                self._job_that_retraces_twice()
                on_backward(acts)
                MachineClock(self, self.m, horizon=60.0)
                aborted = self._run()
                self.assertTrue(aborted)
                self.assertTrue(self.m._running_action_cancelled)
                self.assertEqual(len([x for x in CNC.writes if x[0] == 'resume' and x[1] < 0]),
                                 runs)
                self.assertFalse([x for x in CNC.writes if x[0] == 'resume' and x[1] > 0])
                self.assertEqual(CNC.latch, 1)

    def test_a_press_counted_while_the_unlock_is_on_its_way_does_not_resume(self):
        # The pause's unlock: a press lands while the lock still holds (the
        # hardware ignores it) but is counted by the switch thread. It is
        # dropped once the unlock is through; the press at 0.50 resumes, with
        # the hardware's latch cleared by it.
        clock = MachineClock(self, self.m)
        latch = CNC.laser_latch
        on_the_way = []

        def unlock_with_a_press(v):
            if v == 0 and not on_the_way:
                on_the_way.append(clock.elapsed)
                SW._edge(InputSwitch.SW_BUTTON, True)
                SW._edge(InputSwitch.SW_BUTTON, False)
            latch(v)
        CNC.laser_latch = unlock_with_a_press
        self.addCleanup(vars(CNC).pop, 'laser_latch', None)
        clock.press(0.05)                            # pause
        clock.press(0.50)                            # resume
        clock.at(0.80, lambda: setattr(CNC, '_reads_left', 1))
        aborted = self._run()
        self.assertFalse(aborted)
        self.assertEqual(len(on_the_way), 1)
        self.assertEqual([s for s in CNC.starts if s[0] == 'resume'], [('resume', 0, 0)])

    def test_a_pause_whose_unlock_the_engine_refuses_waits_locked_for_its_release(self):
        # The cooling engine takes its own hold at the pause's lock, so the
        # unlock after the retrace is refused (EBUSY): the job waits locked
        # and dark, and the press at 0.40 resumes nothing. Released at 0.70,
        # the unlock takes, the button breathes, and the press at 1.00
        # resumes it with the hardware's latch cleared.
        clock = MachineClock(self, self.m)
        del COOL.lamps[:]
        latch = CNC.laser_latch
        holds = []

        def engine_holds_from_the_lock(v):
            if int(v) == 0 and holds and holds[-1]:
                raise OSError(errno.EBUSY, 'the cooling engine holds the latch')
            latch(v)
            if int(v) and not holds:
                holds.append(True)
        CNC.laser_latch = engine_holds_from_the_lock
        self.addCleanup(vars(CNC).pop, 'laser_latch', None)
        mid = []
        clock.press(0.05)                            # the pause
        clock.press(0.40)                            # under the engine's hold
        clock.at(0.60, lambda: mid.append((CNC.latch, 'resume' in COOL.words,
                                           [s for s in CNC.starts if s[0] == 'resume'])))
        clock.at(0.70, lambda: holds.append(False))
        clock.press(1.00)                            # the resume
        clock.at(1.30, lambda: setattr(CNC, '_reads_left', 1))
        aborted = self._run()
        self.assertEqual(mid, [(1, False, [])], 'locked, dark, not resumed under the engine hold')
        self.assertFalse(aborted)
        self.assertEqual([s for s in CNC.starts if s[0] == 'resume'], [('resume', 0, 0)])

    def test_a_pause_or_hold_too_early_to_lead_out_of_the_ramp_cancels_the_job_there(self):
        # The ring holds less history than the resume's acceleration and its
        # margin (524 ticks at 10 kHz): the button's pause, the engine's hold and the
        # feed's hold each cancel the job at the stop, with no backward run
        # and no resume, and the kernel left idle with the latch locked.
        fs = machine_mod.FEED_STALL_S
        self.addCleanup(setattr, machine_mod, 'FEED_STALL_S', fs)
        rows = (
            ('button', lambda clock: clock.press(0.05), None),
            ('verdict', lambda clock: clock.at(0.05, lambda: setattr(COOL, '_fire_ok', False)), None),
            ('feed', lambda clock: None, FakeFeeder(written=100)),
        )
        for name, arrange, feeder in rows:
            with self.subTest(name):
                CNC.__init__()
                COOL.__init__()
                COOL.armed = True
                del EVENTS[:]
                self.m = make_machine()
                SW.handler = self.m._switch_event
                machine_mod.FEED_STALL_S = 0.1
                self.m._feeder = feeder
                CNC.backtrack_budget = 300
                clock = MachineClock(self, self.m, horizon=5.0)
                arrange(clock)
                aborted = self._run()
                self.m._feeder = None
                self.assertTrue(aborted)
                self.assertTrue(self.m._running_action_cancelled)
                self.assertFalse([x for x in CNC.writes if x[0] == 'resume'])
                self.assertIs(CNC.state, machine_mod.MachineState.IDLE)
                self.assertEqual(CNC.latch, 1)

    def test_a_stalled_feed_under_a_verdict_hold_is_not_a_second_hold(self):
        # A live feed wedged from the start, a verdict hold at 5 s cleared at
        # 50 s, the press that resumes at 55 s: the watchdog leaves the held
        # job alone (one retrace for the hold) and starts over at the
        # resume, so the press at 65 s pauses the job, and the lid at 70 s
        # ends it with the kernel idle.
        self.m._feeder = FakeFeeder(written=100)
        clock = MachineClock(self, self.m, horizon=80.0)
        retraced_at = []
        resume = CNC.resume

        def note_retrace(steps):
            resume(steps)
            if steps < 0:
                retraced_at.append(int(clock.elapsed))
        CNC.resume = note_retrace
        self.addCleanup(vars(CNC).pop, 'resume', None)
        clock.at(5.0, lambda: setattr(COOL, '_fire_ok', False))
        clock.at(50.0, self._release)
        clock.press(55.0)
        clock.press(65.0)
        clock.at(70.0, lambda: (SW._edge(InputSwitch.SW_DOORS, False),
                                SW._edge(InputSwitch.SW_DOOR1, False)))
        aborted = self._run()
        self.m._feeder = None
        self.assertTrue(aborted)
        self.assertEqual(retraced_at, [5, 65])               # the hold's, the pause's
        self.assertEqual(CNC.writes.count(('resume', 1950)), 1)
        self.assertIs(CNC.state, machine_mod.MachineState.IDLE)

    def test_an_engine_stop_short_of_the_program_is_not_a_finish(self):
        # A fail tier (FIRE, CRASH) stops the kernel itself: idle, short of
        # the program. Never ':completed'.
        CNC.run_reads = 3
        CNC.processed = 100
        real_state = type(CNC).state
        def state(self_):
            s = real_state.fget(self_)
            if s is MachineState.IDLE:
                self_.processed = 100
            return s
        type(CNC).state = property(state)
        try:
            aborted = self.m._run_loop()
        finally:
            type(CNC).state = real_state
        self.assertTrue(aborted)
        self.assertTrue(self.m._running_action_cancelled)
        # And no park follows a run that something else stopped.
        CNC.xy_steps = (500, 300)
        self.m._return_home(None)
        self.assertNotIn(('clear_pulse', 1), CNC.writes)
        self.assertEqual(CNC.writes.count(('run', 1)), 1)

    def test_a_motion_is_not_held_on_the_verdict(self):
        COOL.armed = False
        COOL._fire_ok = False
        CNC.run_reads = 3
        self.assertFalse(self.m._run_loop())
        # The lock a run that never fires starts with is its only latch write.
        self.assertEqual(CNC.writes.count(('laser_latch', 1)), 1)


class VerdictWaitTests(unittest.TestCase):
    """Before the run: a print armed under a hold (WARMUP, COLD) waits for
    the engine to release it; only an absent engine refuses to arm. The
    engine's acknowledgment of the armed window is waited for after the
    press."""

    def setUp(self):
        CNC.__init__()
        SW.__init__()
        COOL.__init__()
        del EVENTS[:]
        self.m = make_machine()
        SW.handler = self.m._switch_event
        self._conf = machine_mod._conf_float

    def tearDown(self):
        machine_mod._conf_float = self._conf

    def test_a_hold_is_waited_out(self):
        COOL.armed = True
        COOL._fire_ok = False
        COOL.name = 'WARMUP'
        clock = MachineClock(self, self.m)
        clock.at(0.3, lambda: (setattr(COOL, '_fire_ok', True), setattr(COOL, 'name', 'OK')))
        self.m._verdict_wait()
        self.assertGreaterEqual(clock.elapsed, 0.3)
        self.assertFalse(self.m._running_action_cancelled)
        # The latch is nobody's business during the hold: locked from
        # before the button, unlocked only once the run starts.
        self.assertNotIn(('laser_latch', 0), CNC.writes)
        self.assertNotIn(('laser_latch', 1), CNC.writes)
        # A hold with no fault of its own tells the app nothing.
        self.assertEqual([e for e in EVENTS if e.startswith(('print:', 'fault:'))], [])

    def test_the_wait_says_wait_once(self):
        # The verdict clears at 1.3.
        COOL.armed = True
        COOL._fire_ok = False
        clock = MachineClock(self, self.m)
        clock.at(1.3, lambda: setattr(COOL, '_fire_ok', True))
        self.m._verdict_wait()
        self.assertFalse(self.m._running_action_cancelled)
        self.assertEqual(COOL.lamps, [('wait', 'cooling')])

    def test_a_clean_verdict_does_not_wait(self):
        # Nor does it show the wait's amber.
        COOL.armed = True
        clock = MachineClock(self, self.m)
        self.m._verdict_wait()
        self.assertEqual(clock.elapsed, 0)
        self.assertEqual(COOL.lamps, [])

    def test_the_idle_verdict_on_file_at_the_arm_is_not_the_sessions(self):
        # The engine as it lags: for 0.3 s after the armed report the
        # verdict on file is the idle machine's, clean. It passes nothing
        # and shows nothing. The session's first verdict is its warm-up
        # hold, waited out under the amber; a clean first verdict passes
        # with nothing shown.
        COOL.lag_s = 0.3
        COOL.first = {'fire_ok': False, 'hold': True, 'resume_ok': False, 'armed': False,
                      'verdict': 'WARMUP', 'reason': ''}
        COOL.first_s = 0.4
        t0 = time.monotonic()
        COOL.set_armed(True)
        self.m._verdict_wait()
        self.assertGreaterEqual(time.monotonic() - t0, 0.7)
        self.assertFalse(self.m._running_action_cancelled)
        self.assertEqual(COOL.lamps, [('wait', 'cooling')],
                         'amber for the warm-up, and nothing ahead of it')
        del COOL.lamps[:]
        COOL.first = None
        self.m._ack_seen = False            # as a print's arm leaves it
        t0 = time.monotonic()
        COOL.set_armed(True)
        self.m._verdict_wait()
        self.assertGreaterEqual(time.monotonic() - t0, 0.3)
        self.assertEqual((self.m._running_action_cancelled, COOL.lamps), (False, []))

    def test_an_unacknowledged_arm_does_not_start_the_run(self):
        """The verdict must answer this armed session, not the idle one
        before it. Everything here reads clean - fire_ok true, no hold -
        and the only thing missing is the engine's acknowledgment that it
        took the job and put the fans on the run profile. Starting on
        that verdict is what puts the beam on the work with idle
        airflow: the press may be asked for on it, and the wait after
        the press must hold and then refuse."""
        for name, absent in (('armed false', ()), ('armed absent', ('armed',))):
            with self.subTest(name):
                self.setUp()
                self.m._ack_budget_s = lambda: 0.3
                COOL.armed = True
                COOL.ack = False
                COOL.absent = absent
                clock = MachineClock(self, self.m)
                self.m._verdict_wait()
                self.assertEqual(clock.elapsed, 0, 'the press is not kept waiting for it')
                self.assertFalse(self.m._running_action_cancelled)
                self.m._ack_wait()
                self.assertGreaterEqual(clock.elapsed, 0.3)
                self.assertTrue(self.m._running_action_cancelled)
                self.assertIn(('laser_latch', 1), CNC.writes)
                self.assertFalse(COOL.armed)

    def test_the_wait_after_the_press_ends_when_the_engine_takes_the_job(self):
        """The acknowledgment arriving after the press is the ordinary
        case: the fans take some seconds to come up. The run starts
        then, and not before."""
        COOL.armed = True
        COOL.ack = False
        clock = MachineClock(self, self.m)
        clock.at(0.3, lambda: setattr(COOL, 'ack', True))
        self.m._ack_wait()
        self.assertGreaterEqual(clock.elapsed, 0.3)
        self.assertFalse(self.m._running_action_cancelled)
        self.assertFalse(self.m._press_again)
        self.assertNotIn(('laser_latch', 1), CNC.writes)

    def test_an_acknowledgment_taken_back_after_the_press_asks_for_the_press_again(self):
        # Given once and gone at the press: locked at once, the print not
        # canceled, the armed session still open.
        COOL.armed = True
        COOL.ack = False
        self.m._ack_seen = True
        clock = MachineClock(self, self.m)
        self.m._ack_wait()
        self.assertEqual(clock.elapsed, 0)
        self.assertTrue(self.m._press_again)
        self.assertFalse(self.m._running_action_cancelled)
        self.assertEqual(CNC.latch, 1)
        self.assertTrue(COOL.armed)

    def test_the_lid_ends_the_wait_after_the_press(self):
        COOL.armed = True
        COOL.ack = False
        clock = MachineClock(self, self.m)
        clock.at(0.2, lambda: (SW._edge(InputSwitch.SW_DOORS, False),
                               SW._edge(InputSwitch.SW_DOOR1, False)))
        self.m._ack_wait()
        self.assertLess(clock.elapsed, 0.2 + 0.3)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertIn(('laser_latch', 1), CNC.writes)
        self.assertFalse(COOL.armed)

    def test_the_wait_after_the_press_is_the_fan_grace_and_a_margin(self):
        for conf, want in ((2.0, 7.0), (0.0, 5.0), (-1.0, 20.0), (500.0, 20.0), (float('nan'), 20.0)):
            with self.subTest(cool_fan_grace_s=conf):
                machine_mod._conf_float = lambda key, default, conf=conf: (
                    conf if key == 'cool_fan_grace_s' else default)
                self.assertEqual(self.m._ack_budget_s(), want)

    def test_the_lid_ends_the_wait(self):
        COOL._fire_ok = False
        COOL.armed = True
        SW.open_lid(delay=0.05)
        self.m._verdict_wait()
        self.assertTrue(self.m._running_action_cancelled)
        self.assertIn(('laser_latch', 1), CNC.writes)
        self.assertFalse(COOL.armed)

    def test_a_lost_verdict_ends_the_wait(self):
        # The first wait gives a missing verdict no grace: gone at 0.1, it
        # ends the wait at the next pass.
        clock = MachineClock(self, self.m)
        COOL._fire_ok = False
        COOL.armed = True
        clock.at(0.1, lambda: setattr(COOL, 'stale', True))
        self.m._verdict_wait()
        self.assertTrue(self.m._running_action_cancelled)
        self.assertIn(('laser_latch', 1), CNC.writes)
        self.assertLess(clock.elapsed, 0.1 + 0.6)

    def test_the_bound_ends_the_wait(self):
        self.m._hold_max_s = lambda: 0.2
        COOL._fire_ok = False
        COOL.armed = True
        self.m._verdict_wait()
        self.assertTrue(self.m._running_action_cancelled)
        self.assertIn(('laser_latch', 1), CNC.writes)

    def test_a_verdict_without_hold_or_fire_ok_does_not_start_the_run(self):
        # An absent hold reads as a hold, and an absent fire_ok as false.
        # The rest of the document reads clean, and the wait still runs
        # out its bound and cancels the job with the latch locked.
        for key in ('hold', 'fire_ok'):
            with self.subTest(absent=key):
                self.setUp()
                self.m._hold_max_s = lambda: 0.2
                COOL.armed = True
                COOL.absent = (key,)
                self.m._verdict_wait()
                self.assertTrue(self.m._running_action_cancelled)
                self.assertIn(('laser_latch', 1), CNC.writes)
                self.assertFalse(COOL.armed)

    def test_a_print_canceled_in_the_wait_is_never_told_resumed(self):
        COOL.armed = True
        COOL._fire_ok = False
        COOL.name = 'OVERTEMP'
        self.m._hold_max_s = lambda: 0.3
        self.m._verdict_wait()
        self.assertTrue(self.m._running_action_cancelled)
        held = [e for e in EVENTS if e.startswith('fault:') or e in ('print:paused', 'print:resumed')]
        self.assertEqual(held, ['fault:coolant_recoverable_alert:set', 'print:paused',
                                'fault:coolant_recoverable_alert:reset'])

    def test_a_service_cancel_ends_the_wait_at_its_next_pass(self):
        # A cancel at 0.1 under a standing hold ends the wait at its next
        # pass (0.5 s apart), not at the hold's bound; and a cancel that
        # lands in the pass the verdict clears in wins over the clean
        # verdict: the print the app paused is never told resumed. Either
        # way the latch ends locked and the session disarmed.
        for name, clear in (('under a standing hold', False), ('as the verdict clears', True)):
            with self.subTest(name):
                self.setUp()
                self.m._hold_max_s = lambda: 5.0
                COOL.armed = True
                COOL._fire_ok = False
                COOL.name = 'OVERTEMP'
                clock = MachineClock(self, self.m)

                def cancel(clear=clear):
                    self.m._running_action_cancelled = True
                    if clear:
                        COOL._fire_ok, COOL.name = True, 'OK'
                clock.at(0.1, cancel)
                self.m._verdict_wait()
                self.assertLess(clock.elapsed, 0.1 + 0.5 + 0.05)
                self.assertTrue(self.m._running_action_cancelled)
                self.assertEqual(CNC.latch, 1)
                self.assertIn(('laser_latch', 1), CNC.writes)
                self.assertFalse(COOL.armed)
                self.assertNotIn('print:resumed', EVENTS)

    def test_an_unacknowledged_fault_ends_the_wait_at_once(self):
        self.m._hold_max_s = lambda: 1.0       # a wait that sat it out ends in a second
        COOL._fire_ok = False
        COOL.armed = True
        COOL.name = 'ACK'
        clock = MachineClock(self, self.m)
        self.m._verdict_wait()
        self.assertEqual(clock.elapsed, 0)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertIn(('laser_latch', 1), CNC.writes)
        self.assertFalse(COOL.armed)

    def test_an_acknowledge_waiting_under_another_verdict_ends_the_wait_at_once(self):
        # The same under a name that is not ACK: the hold is not waited out.
        self.m._hold_max_s = lambda: 2.0
        COOL._fire_ok = False
        COOL.armed = True
        COOL.name = 'OVERTEMP'
        COOL.ack_wait = True
        clock = MachineClock(self, self.m)
        self.m._verdict_wait()
        self.assertEqual(clock.elapsed, 0)
        self.assertTrue(self.m._running_action_cancelled)
        self.assertIn(('laser_latch', 1), CNC.writes)
        self.assertFalse(COOL.armed)

    def test_a_hot_loop_after_the_press_tells_the_app(self):
        COOL.armed = True
        COOL._fire_ok = False
        COOL.name = 'OVERTEMP'
        timer = threading.Timer(0.3, lambda: (setattr(COOL, '_fire_ok', True), setattr(COOL, 'name', 'OK')))
        timer.start()
        self.addCleanup(timer.cancel)
        self.m._verdict_wait()
        self.assertFalse(self.m._running_action_cancelled)
        self.assertEqual([e for e in EVENTS if e.startswith('fault:') or e in ('print:paused', 'print:resumed')],
                         ['fault:coolant_recoverable_alert:set', 'print:paused',
                          'fault:coolant_recoverable_alert:reset', 'print:resumed'])


if __name__ == '__main__':
    unittest.main()
