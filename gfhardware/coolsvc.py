"""
Copyright 2020 514 LLC d/b/a OpenGlow
Written by Scott Wiederhold
https://community.openglow.org
SPDX-License-Identifier:    MIT
"""
import json
import logging
import os
import re
import time
from threading import Event, Thread, Lock
from urllib import parse, request

from gfhardware._common import LOGGER_NAME, SYSFS_GF_BASE, write_file

logger = logging.getLogger(LOGGER_NAME)

VERDICT_FILE = '/run/forgefirm/cooling.state'
# Reader staleness window per the contract: a verdict older than this
# is no verdict (fire blocked). The engine publishes at 1 Hz.
VERDICT_MAX_AGE_S = 2.0
# The flags a reader gates on, each with the value it reads as when it is
# absent or not a JSON boolean (the contract's fail-safe values).
VERDICT_FAIL_SAFE = (('fire_ok', False), ('hold', True), ('resume_ok', False), ('armed', False))
REPORT_PERIOD_S = 1.0
# localhost: anything slower means forgectrl is wedged - drop the
# report, the level-triggered refresh retries in a second.
# The engine stands the fire gate down after 5 s without a report. The
# reporter has its own thread, so the timeout can take most of one
# report period: a slow answer from the daemon (a snapshot's encode on
# the single core) costs one report, not five.
REPORT_TIMEOUT_S = 1.0
# The control loop's heartbeat (CoolingService.tick): every loop that runs
# while the laser is armed bumps it on each pass. While armed, the reporter's
# own timer reports only with a beat this fresh, so a control loop that hangs
# goes silent to the engine, whose hang dead-man stops the kernel and locks
# the latch 5 s after the last report. The reports the action thread makes
# itself (set_mode, set_armed) are its own proof of life.
HEARTBEAT_MAX_S = 3.0
# The reports go straight to forgectrl on this host: no proxy the
# environment names (http_proxy, all_proxy) may route them elsewhere.
_DIRECT = request.build_opener(request.ProxyHandler({}))
# The run airflow a controller writes itself, once, when the verdict goes
# stale while the laser is armed: the engine is gone with the laser hot,
# and these are writes nobody else will make now. The same duties the
# GRBL controller falls back to.
FALLBACK_AIRFLOW = (('head/air_assist_pwm', '1023'),
                    ('thermal/exhaust_pwm', '65535'),
                    ('thermal/intake_pwm', '43278'))
# What the job is doing, as the report names it (lamp), and why (why).
# forgectrl writes the button's light from them; the client sends the ones
# it says.
LAMP_STATES = ('off', 'press', 'run', 'wait', 'act', 'alarm', 'resume', 'armed')
LAMP_WHYS = ('', 'arm', 'pause', 'cooling', 'feed')

# The job's operating envelope, as far as this machine carries it to the
# engine: the pulse-header tags that bound a gate the engine has or is
# getting, and the /cool/state parameter each becomes. The engine treats
# each as a limit that can only tighten its own configured one; a looser
# value is logged and ignored there (contract:
# https://docs.forgefirm.org/technical/forgefirm/cooling-engine/).
#
# Temperatures arrive in millidegrees. The tach windows are maximum
# periods in the kernel's own units (the factory compares them against
# the same sysfs attributes), so a maximum period is a minimum speed:
# exhaust and intake report nanoseconds at 2 pulses per revolution, the
# air assist microseconds at 8.
LIMIT_TAGS = {
    'CMrx': 'coolant_max_c',
    'CMrn': 'coolant_min_c',
    'EFrx': 'exhaust_min_rpm',
    'IFrx': 'intake_min_rpm',
    'AArx': 'air_assist_min_rpm',
}
# The tach minimum periods are maximum speeds, which nothing gates on;
# they are read so a header carrying them is not reported as a gap.
INERT_LIMIT_TAGS = ('AArn', 'EFrn', 'IFrn')
# What the service writes into a field it has nothing to say about: zero,
# the ADC rail, the signed extremes (the latter as the unsigned values a
# header parse yields) and the unsigned rail.
SENTINELS = frozenset((0, 1023, 0x7fffffff, 0x80000000, 0xffffffff))


def limits_from_header(header: dict) -> dict:
    """The per-job limits a pulse header carries, as /cool/state
    parameters. A tag that is absent, a sentinel, or converts to a
    number no real machine could mean yields nothing; the engine's local
    limit stands for it."""
    out = {}
    for tag, name in LIMIT_TAGS.items():
        val = header.get(tag)
        if not isinstance(val, int) or isinstance(val, bool) or val in SENTINELS or val < 0:
            continue
        if tag in ('CMrx', 'CMrn'):
            degc = val / 1000.0
            if not 0.0 < degc < 100.0:
                continue
            out[name] = round(degc, 2)
            continue
        if tag == 'AArx':
            rpm = 60e6 / (val * 8)       # microseconds, 8 pulses per rev
        else:
            rpm = 60e9 / (val * 2)       # nanoseconds, 2 pulses per rev
        if not 1.0 <= rpm <= 100000.0:
            continue
        out[name] = int(round(rpm))
    return out


class CoolingService(Thread):
    """Client of the forgectrl cooling engine (contract:
    https://docs.forgefirm.org/technical/forgefirm/cooling-engine/).

    The engine owns the thermal hardware - fan/pump/TEC/heater profiles,
    over-temp policy - for every controller mode. This client reports job state (mode, armed, the per-job
    run fan duties from the pulse header, and what the button's light says)
    level-triggered at ~1 Hz, and
    reads the engine's published verdict on the fire path, treating a
    missing or stale verdict file as fire-blocked.
    """

    def __init__(self):
        self.stop = False
        self.armed = False
        self._lock = Lock()
        # One report on the wire at a time, built and sent under this lock:
        # a report built before an armed change never lands after it.
        self._send_lock = Lock()
        self._beat = time.monotonic()
        # When the last armed report was sent (answers_arm), on the
        # verdict's clock.
        self._armed_at = 0.0
        self._failing = False       # the last report failed (said once per streak)
        self._mode = 'idle'
        self._profile = {}
        self._limits = {}
        # The light's (lamp, why), once the client has shown one; a change
        # wakes the reporter thread, so it is sent without the next period.
        self._lamp = None
        self._wake = Event()
        port = os.getenv('FORGECTRL_PORT', '80')
        self._url = 'http://127.0.0.1:%s/cool/state' % port
        # The report channel is the running controller's alone: the
        # supervisor hands each controller it spawns a secret, and the
        # route asks for it. Read once and taken out of the environment,
        # so nothing this process starts inherits it.
        secret = os.environ.pop('GF_REPORT_SECRET', '')
        self._headers = ({'X-ForgeFIRM-Report': secret}
                         if re.fullmatch(r'[0-9a-f]{32}', secret) else {})
        Thread.__init__(self, daemon=True)

    # ------------------------------------------------------- job state

    def set_mode(self, mode: str) -> None:
        with self._lock:
            self._mode = mode
        self.report()

    def set_armed(self, armed: bool) -> None:
        if armed:
            self.tick()             # the arm is the action thread's own beat
        self.armed = bool(armed)
        self.report()
        if armed:
            self._armed_at = time.clock_gettime(time.CLOCK_MONOTONIC)

    def answers_arm(self, v: dict) -> bool:
        """Whether a verdict was stamped after the last armed report was
        sent. The engine judges a session in its own pass, up to a second
        after the report: until then the verdict on file is the one it
        computed for the idle machine, with none of the session's own
        holds (the warm-up) in it."""
        try:
            return v['ts_mono'] > self._armed_at
        except (KeyError, TypeError):
            return False

    def set_lamp(self, lamp: str, why: str = '') -> None:
        """What the button's light says (LAMP_STATES) and why (LAMP_WHYS),
        riding every report from here on. A change is sent by the reporter
        thread at once; the caller, often the run loop, never waits on it."""
        if lamp not in LAMP_STATES or why not in LAMP_WHYS:
            raise ValueError('lamp %r, why %r' % (lamp, why))
        with self._lock:
            changed = self._lamp != (lamp, why)
            self._lamp = (lamp, why)
        if changed:
            self._wake.set()

    # Per-job run fan profile, fed from the pulse-header keys by the
    # MACHINE_SETTINGS map (AArd/EFrd/IFrd). The engine falls back to
    # its configured/factory duties for anything unset or out of range.
    def profile_air_assist(self, val) -> None:
        self._set_duty('air_assist', val)

    def profile_exhaust(self, val) -> None:
        self._set_duty('exhaust', val)

    def profile_intake(self, val) -> None:
        self._set_duty('intake', val)

    def _set_duty(self, key: str, val) -> None:
        try:
            with self._lock:
                self._profile[key] = int(val)
        except (TypeError, ValueError):
            logger.warning('bad %s duty in pulse header: %r', key, val)

    def clear_profile(self) -> None:
        with self._lock:
            self._profile = {}

    # Per-job limits from the pulse header (limits_from_header), riding
    # every report while the job is loaded so a lost report self-heals
    # and the engine's effective limits follow the job, not a moment.
    def set_limits(self, limits: dict) -> None:
        with self._lock:
            self._limits = dict(limits or {})

    def clear_limits(self) -> None:
        with self._lock:
            self._limits = {}

    def tick(self) -> None:
        """The control loop's heartbeat: called on every pass of a loop that
        runs while the laser is armed (HEARTBEAT_MAX_S)."""
        self._beat = time.monotonic()

    def _alive(self) -> bool:
        """Whether the reporter's own timer may report: always while
        disarmed, and while armed only with a fresh heartbeat."""
        return not self.armed or time.monotonic() - self._beat <= HEARTBEAT_MAX_S

    def report(self) -> None:
        # Built and sent under one lock: the reporter thread's report and the
        # action thread's (set_armed, set_mode) never cross on the wire, so
        # the engine never takes an older state after a newer one.
        with self._send_lock:
            with self._lock:
                params = {'mode': self._mode, 'armed': int(self.armed)}
                params.update(self._profile)
                params.update(self._limits)
                if self._lamp is not None:
                    params['lamp'], params['why'] = self._lamp
            try:
                _DIRECT.open(
                    request.Request('%s?%s' % (self._url, parse.urlencode(params)),
                                    headers=self._headers, method='POST'),
                    timeout=REPORT_TIMEOUT_S).close()
            except Exception as e:
                # Level-triggered: the next report self-heals. Nothing a
                # half-restarted engine can throw (http.client exceptions
                # included) may kill the reporter thread - or abort a job
                # when report() is called from set_mode/set_armed on the
                # action thread. The first failure of a streak is said with
                # its HTTP status (a refused secret is 403), and the
                # recovery once; the request's headers never are.
                if not self._failing:
                    self._failing = True
                    code = getattr(e, 'code', None)
                    logger.warning('cooling report failed: %s',
                                   'HTTP %s' % code if code is not None else type(e).__name__)
                return
            if self._failing:
                self._failing = False
                logger.warning('cooling reports reach the engine again')

    def run(self):
        while not self.stop:
            # Cleared before the report: a light set while it is on the wire
            # wakes the next one.
            self._wake.clear()
            # While armed, the control loop's heartbeat gates this timer's
            # report: a hung loop goes silent to the engine.
            if self._alive():
                self.report()
            self._wake.wait(REPORT_PERIOD_S)
        # Parting report: the shutdown path set idle/disarmed before
        # stopping the reporter, so the engine hears the final state even
        # if those direct reports raced a restart.
        self.report()

    # --------------------------------------------------------- verdict

    def verdict(self) -> dict:
        """The engine's current verdict, or None when missing/stale
        (which readers must treat as fire_ok=False, hold=True).

        The age must lie in [0, VERDICT_MAX_AGE_S]: a negative one is a
        future-dated ts_mono, which would otherwise read as permanently fresh
        (the C reader has the same guard), and a NaN one (json accepts NaN)
        is in no range at all. Each flag the readers gate on is a JSON
        boolean or it takes its fail-safe value, the value an absent key
        reads as: fire_ok false, hold true, resume_ok false, armed false."""
        try:
            with open(VERDICT_FILE) as f:
                v = json.load(f)
            age = time.clock_gettime(time.CLOCK_MONOTONIC) - v['ts_mono']
            if not 0 <= age <= VERDICT_MAX_AGE_S:
                return None
            for key, safe in VERDICT_FAIL_SAFE:
                if key in v and not isinstance(v[key], bool):
                    v[key] = safe
            return v
        except (OSError, ValueError, KeyError, TypeError):
            return None

    @staticmethod
    def fallback_airflow() -> None:
        """The run airflow, written directly: for a verdict gone stale
        while the laser is armed (the engine is gone with the laser hot)."""
        for attr, duty in FALLBACK_AIRFLOW:
            try:
                write_file(SYSFS_GF_BASE + attr, duty)
            except OSError as e:
                logger.error('fallback airflow: cannot write %s: %s', attr, e)


cooling_svc = CoolingService()

__all__ = ['cooling_svc', 'CoolingService', 'limits_from_header', 'LIMIT_TAGS',
           'INERT_LIMIT_TAGS', 'LAMP_STATES', 'LAMP_WHYS']
