"""
Copyright 2020 514 LLC d/b/a OpenGlow
Written by Scott Wiederhold
https://community.openglow.org
SPDX-License-Identifier:    MIT
"""
import errno
import fcntl
import functools
import json
import logging
import math
import os
import time
from threading import Event
from time import monotonic, sleep
from typing import Union

from gfutilities import BaseMachine
from gfutilities.configuration import get_cfg, set_cfg
from gfutilities.puls import generate_linear_puls
from gfutilities.service.websocket import (PULSE_REJECT_BYTES, PULSE_WARN_BYTES,
                                           fetch_motion, img_upload,
                                           motion_run_time, send_wss_event,
                                           send_wss_progress)
from gfutilities.device.settings import MACHINE_SETTINGS, update_settings

from gfhardware import id
from gfhardware._common import *
from gfhardware.cnc import *
from gfhardware.cnc import X_HOLD_CURRENT, Y_HOLD_CURRENT
from gfhardware.cooling import *
from gfhardware.feeder import CHUNK as FEED_CHUNK, PulseFeeder
from gfhardware.coolsvc import cooling_svc, limits_from_header, LIMIT_TAGS, INERT_LIMIT_TAGS
from gfhardware.leds import *
from gfhardware.switches import *
from gfhardware.z_axis import LensStopped, ZAxis

from gfhardware import cam

logger = logging.getLogger(LOGGER_NAME)

# Under the forgectrl device broker the pulse device arrives as an
# inherited fd (GF_PULSE_FD): the broker holds /dev/glowforge open for
# its lifetime, so this process must never close it - handovers and
# job boundaries no longer cycle the 40 V rail, and the broker (not
# the kernel close) is the dead-man for a writer crash. Standalone,
# the per-job open/flock/close below keeps the original semantics.
_pulse_stream = None

# The free counter is two SDMA channel-0 transactions per read, on the
# engine that clocks the steps: the watchdog asks at most this often.
ROOM_POLL_S = 5.0
_room_at = 0.0
_room_last = False


def _ring_has_room() -> bool:
    """Whether the ring could take another chunk right now.

    What tells a stalled feed apart from a full ring: a feeder with nothing
    to do because the window is full is healthy, and the same feeder with
    room in front of it and no progress behind it is not. Fails closed, so
    an unreadable ring never trips the watchdog. The answer is cached for
    ROOM_POLL_S so a quiet feed does not turn into continuous polling.
    """
    global _room_at, _room_last
    now = monotonic()
    if now - _room_at < ROOM_POLL_S:
        return _room_last
    _room_at = now
    try:
        _room_last = cnc.free > FEED_CHUNK
    except (OSError, ValueError):
        _room_last = False
    return _room_last


def _ring_room_reset() -> None:
    """Forget the cached answer: every job asks afresh."""
    global _room_at
    _room_at = 0.0


def _inherited_pulse_dev():
    global _pulse_stream
    fd = os.getenv('GF_PULSE_FD')
    if fd is None:
        return None
    if _pulse_stream is None:
        _pulse_stream = os.fdopen(int(fd), 'wb', buffering=0)
    return _pulse_stream


# How long a print may be held on the cooling verdict (WARMUP, COLD, a
# hot loop, an unreadable coolant sensor) before it is canceled instead: the
# engine offers no resume on its fail tiers, and a hold with no end is
# not a state a job can be left in. The forgefirm.conf key
# cloud_hold_max_s overrides it (60 to 7200 s).
HOLD_MAX_DEFAULT_S = 1800.0
# The armed window's grace (laser_disarm_s), the GRBL controller's default:
# how long a print paused or re-armed may wait for its press with the laser
# unlocked and the session armed before it is locked and disarmed.
DISARM_DEFAULT_S = 60.0
# How long the cooling verdict may be missing, once the button wait has
# handed back over it, before it is lost and the print canceled: the
# engine publishes every second and a verdict is stale at 2 s, so this
# covers a stall and not an engine that is gone.
VERDICT_STALL_GRACE_S = 10.0
# How long the verdict may be missing mid-run before this process writes the
# fallback (the loop heater off, the run airflow): a verdict is missing once
# the file is 2 s old, so this is the engine 3 s silent, past any late
# publish, and not one missing read. The latch locks at the first missing
# read; the fallback raises the airflow and takes the heater off, and the
# kernel's heater lease takes it off after 5 s in any case.
VERDICT_FALLBACK_S = 1.0
# How many times the press is asked for again when the one taken did not
# clear the laser's button latch (a lid that opened and closed again faster
# than any read, after the press): then the print is canceled.
PRESS_AGAIN_MAX = 2
# How long the cooling engine may take to acknowledge a print's armed
# window once the press is taken: the fans' grace (cool_fan_grace_s,
# default 15 s, 0 to 120; a value outside that falls back) plus this
# margin, the GRBL controller's budget.
FAN_GRACE_DEFAULT_S = 15.0
ACK_MARGIN_S = 5.0
# What the client says its job is doing, and the cooling report's word for
# each (cooling_svc.set_lamp): forgectrl writes the button's light from the
# word, and the client never touches the LED. 'breathe' asks for the press
# that arms the laser and starts or continues the print, 'armed' is the
# print from that press on, 'blink' is a print paused inside its armed
# session that a press resumes, 'white' is a move with the laser not armed,
# 'amber' is a hold a press does not end.
LAMP_REPORT = {'off': 'off', 'breathe': 'press', 'armed': 'armed', 'blink': 'resume',
               'white': 'run', 'amber': 'wait'}
# What the app says about a held print rides on the fault reported just ahead of
# print:paused. A hold with no fault here reads as a plain pause in the app.
HOLD_FAULTS = {
    'OVERTEMP': 'coolant_recoverable_alert',
    'BUMP': 'head_accel_x_alert',
    'CRASH': 'head_accel_x_alert',
    'FLAME': 'lid_ir_1st_quartile_alert',
    'FIRE': 'lid_ir_1st_quartile_alert',
    'CRITICAL': 'interior_temp_alert',
    # An unreadable or shorted coolant sensor: the factory's own fault for
    # the coolant hardware.
    'SENSOR': 'coolant_hardware_fault',
}
# An airflow hold's reason names the fan. intake_2 before the plain intake.
AIRFLOW_FAULTS = (('exhaust', 'exhaust_fan_alert'), ('air_assist', 'air_assist_alert'),
                  ('intake_2', 'intake_2_fan_alert'), ('intake', 'intake_1_fan_alert'))
# The fail tiers whose stop the cooling engine makes itself: cnc/stop and
# the latch on every one of them, and for FIRE and CRASH the controller
# ended and started again too. A run that reads one of them ends there: a
# stop of its own, no retrace, no resume and no park, the fault reported.
ENGINE_STOP_VERDICTS = ('FIRE', 'CRASH', 'AIRFLOW', 'CRITICAL')
# The client's emission witness, while a print is armed: the kernel's count
# of the laser's gated output, read once a second while the kernel is not
# running, from WITNESS_HOLDOFF_S after it was last seen running (the count's
# sample window lags the end of a lit run and its deceleration). A count above
# 0 there is energy no run commanded: the latch locked, a stop, the print
# canceled. WITNESS_BLIND_MAX reads in a row that fail are met the same way.
WITNESS_PERIOD_S = 1.0
WITNESS_HOLDOFF_S = 3.0
WITNESS_BLIND_MAX = 3

# forgectrl kills a controller 5 s after its SIGTERM. A shutdown's waits
# are bounded to end inside that: the running action's thread, the pulse
# feeder's, and the wait for the kernel's stop ramp in the cleanup.
SHUTDOWN_ACTION_JOIN_S = 3.0
SHUTDOWN_FEEDER_JOIN_S = 1.0
CLEANUP_IDLE_WAIT_S = 1.0
# The park's machine tick. The park's program is counted in ticks (its steps
# spaced 55 down to 5 ticks), so its speed and its acceleration follow the
# tick in force: at the 10 kHz tick it is written for, it cruises at about
# 31 mm/s; at a 28160 Hz print's it would cruise near 88 mm/s with about
# eight times the acceleration. It runs at this tick whatever the print's.
PARK_STEP_FREQ = 10000

# The shared machine config: the same trivial "key = value" file the
# GRBL controller and forgectrl read, so both controller modes honor
# the same operator-facing tunables.
MACHINE_CONF = os.environ.get('GFHOME_CONF', '/data/forgefirm/forgefirm.conf')

# Feed watchdog. A live-fed run whose feeder stops making progress while the
# ring has room for a chunk is a feed that has wedged. Left alone it ends the
# same way every time: the ring plays out what it holds, tens of minutes at
# the print tick, then goes dry, and a dry ring is an underrun - an instant
# stop, a position no longer trusted, and a job that cannot be picked back up.
# The watchdog stops the machine cleanly long before that and retraces the way
# a pause does, so the feed has room to catch up and the seam is hidden if it
# does. These are supervision timeouts rather than preferences, so they live
# here rather than in the machine config.
FEED_STALL_S = 30.0        # no progress, with room to write, is a stalled feed
FEED_RECOVER_S = 60.0      # how long a held job waits for the feed to move
FEED_MAX_HOLDS = 3         # a feed that keeps stalling is sawing the material
# A healthy feeder writes nothing while the chunk it last wrote drains, and
# then writes within its retry (feeder.RETRY_S) of the room appearing. At a
# slow print tick a chunk drains for longer than FEED_STALL_S, so the stall
# bound is at least the chunk's drain time with this margin over it.
FEED_DRAIN_MARGIN = 1.1


def feed_stall_s(chunk: int, step_freq: int) -> float:
    """How long a live feed may make no progress, with room to write, before
    it is a stalled feed: FEED_STALL_S, or longer at a print tick slow enough
    that one chunk takes longer than that to drain."""
    if step_freq <= 0:
        return FEED_STALL_S
    return max(FEED_STALL_S, FEED_DRAIN_MARGIN * chunk / step_freq)


# The resume ramp, as the kernel module computes it (cnc_ramp.h, whose
# refusal of a short lead uses the same arithmetic): a resume starts at
# RAMP_MIN_HZ and gains the ramp rate's per-update step every
# 1/RAMP_UPDATES_PER_SEC s until it reaches the step rate.
RAMP_MIN_HZ = 900
RAMP_UPDATES_PER_SEC = 100


def resume_ramp_bytes(step_freq: int, ramp_rate: int):
    """Bytes a resume's acceleration plays below ``step_freq`` (Hz) at
    ``ramp_rate`` (Hz/s): one update interval at each frequency from the
    floor up, each counted whole. A laser-off lead shorter than this puts the
    job's FIRE bytes on the path while the engine still accelerates, below
    the commanded speed. None when no ramp reaches the step rate."""
    delta = int(ramp_rate) // RAMP_UPDATES_PER_SEC
    if delta <= 0:
        return None
    freq, played = RAMP_MIN_HZ, 0
    while freq < step_freq:
        played += -(-freq // RAMP_UPDATES_PER_SEC)
        freq += delta
    return played


def resume_lead_min(step_freq: int, ramp_rate: int):
    """The shortest laser-off lead a resume is given, in ticks: the ticks
    its acceleration plays (resume_ramp_bytes, the kernel's own refusal
    threshold) and one more update interval at the step rate, for a ramp
    update that runs late (the interval at the last ramp frequency then
    lasts longer). The lead's power bytes are counted on top of this, since
    each plays in the same tick as the step byte after it
    (Machine._lead_bytes). None when no ramp reaches the step rate."""
    ramp = resume_ramp_bytes(step_freq, ramp_rate)
    if ramp is None:
        return None
    return ramp + -(-int(step_freq) // RAMP_UPDATES_PER_SEC)


# Both cloud pause keys take what forgectrl's settings accept; a stored
# value outside that range is the panel's "unset", and the default stands.
PAUSE_TICKS_MIN = 500
PAUSE_TICKS_MAX = 30000
# The longest backward run or lead the kernel's resume takes: its waypoint
# counter is 28 bits wide.
RESUME_STEPS_MAX = (1 << 28) - 1
# The furthest the extra backward run reaches behind the first run's end
# for the power byte a resume's lead must replay (_retrace): the 32 KiB of
# history a live feed always keeps (the writer's retained gap). Such a run
# plays in about 3.3 s at the 10 kHz print tick (a backward run plays at
# least one byte a tick), well inside the wait for the kernel to idle, so
# the run loop is back watching the lid and the loop soon after. A power
# byte further back cancels the print at the pause, before any extra run.
POWER_REACH_MAX = 32 * 1024

# A print's warm-up and its rest, in seconds. The factory does both: a print
# holds 3.05 s between configuring the run and starting it, and rests about
# 10.35 s after its park before it goes idle. That is equipment protection,
# not ceremony - the warm-up is what gets air and coolant moving before the
# first fire, and the rest is what purges the enclosure and the tube after
# the last one - and the service assumes both have happened. The pulse header
# carries two keys that correlate with the periods (CCwp, CCrp), and the
# factory does nothing with them, so the numbers come from the config with the
# factory's measured behavior as the default.
WARM_UP_DEFAULT_S = 3.0
# The slice a dwell is taken in: the lid, the interlock and a cancel are
# sampled between slices during the warm-up.
DWELL_SLICE_S = 0.1
COOL_DOWN_DEFAULT_S = 10.0

# Header keys that speak to a job's lifecycle rather than to its motion: a
# park flag and the two periods above, plus one print-only flag whose meaning
# is unknown. Nothing drives behavior off them, and nothing should: the
# factory acts on none of the four either, and its own warm-up and rest come
# from somewhere other than the job. They are named in the log of every job as
# a record of what the service sends.
LIFECYCLE_KEYS = ('CFrh', 'CCwp', 'CCrp', 'CCup')

# Header keys this client acts on outside the settings table: the serial the
# job is locked to and the pulse-data format, both checked before a byte
# reaches the ring. The microstep mode (XSmm, YSmm) is applied from the
# table and checked by the same header check: anything but 8, the only
# mode the service has ever sent and the only one a cloud job runs at
# here, refuses the job.
HEADER_CHECKED_KEYS = ('MCsn', 'PDfm')

# Header keys the service fills in per job that this machine does not act
# on, each by decision, with the decision beside it. A key in neither this
# set nor any applier is undecided, and the per-job gap line counts those
# separately: that count is the one that should be zero.
DECLARED_IGNORED = {
    # Warm-up phase fan duties and tach windows: the run profile covers the
    # warm-up hold, and every captured header sets them equal to the run
    # values anyway.
    'AAwd': 'warm-up fan profile', 'AAwn': 'warm-up fan profile', 'AAwx': 'warm-up fan profile',
    'EFwd': 'warm-up fan profile', 'EFwn': 'warm-up fan profile', 'EFwx': 'warm-up fan profile',
    'IFwd': 'warm-up fan profile', 'IFwn': 'warm-up fan profile', 'IFwx': 'warm-up fan profile',
    # Power-supply temperature window: the service sends the whole ADC range
    # (a window that cannot trip) and the factory binds it to nothing; the
    # supply's raw reading is watched per job by the cooling engine.
    'PTmn': 'supply window, unbound in the factory', 'PTmx': 'supply window, unbound in the factory',
    # Board, head, lid, interconnect and fused temperature ceilings: sent in a
    # unit that is not millidegrees and not established; the chassis (board)
    # sensor is watched per job, the others have no sensor on this platform.
    'BTrn': 'board temperature, unit unknown', 'BTrx': 'board temperature, unit unknown',
    'BTcx': 'board temperature, unit unknown',
    'HTrn': 'head temperature, no sensor', 'HTrx': 'head temperature, no sensor',
    'HTcx': 'head temperature, no sensor',
    'LTrn': 'lid temperature, no sensor', 'LTrx': 'lid temperature, no sensor',
    'LTcx': 'lid temperature, no sensor',
    'ITrn': 'interconnect temperature, no sensor', 'ITrx': 'interconnect temperature, no sensor',
    'ITcx': 'interconnect temperature, no sensor',
    'FTrn': 'fused temperature, no sensor', 'FTrx': 'fused temperature, no sensor',
    'FTcx': 'fused temperature, no sensor',
    # The coolant window in raw counts: older files only; the millidegree
    # window (CMrn/CMrx) is the one passed through.
    'CTrn': 'coolant window in raw counts (CMrn/CMrx carry it)',
    'CTrx': 'coolant window in raw counts (CMrn/CMrx carry it)',
    # Head accelerometer thresholds: unit and filter unknown; the
    # accelerometer is the motion-liveness probe here, and a crash detector
    # is its own bench-measured item.
    'HAxr': 'accelerometer threshold, unit unknown', 'HAyr': 'accelerometer threshold, unit unknown',
    'HAar': 'accelerometer threshold, unit unknown', 'HAxa': 'accelerometer threshold, unit unknown',
    'HAya': 'accelerometer threshold, unit unknown', 'HAaa': 'accelerometer threshold, unit unknown',
    # Lid IR flame thresholds: absolute per-quartile values; the lid IR
    # channels read the lid lamp, so these are the prior for the lamp-aware
    # fire watch, not a gate today.
    'IRwx': 'lid IR threshold (fire-watch prior)', 'IRwc': 'lid IR threshold (fire-watch prior)',
    'IRxx': 'lid IR threshold (fire-watch prior)', 'IRxc': 'lid IR threshold (fire-watch prior)',
    'IRyx': 'lid IR threshold (fire-watch prior)', 'IRyc': 'lid IR threshold (fire-watch prior)',
    'IRzx': 'lid IR threshold (fire-watch prior)', 'IRzc': 'lid IR threshold (fire-watch prior)',
    # High-voltage current caps: the sampled LASER_ON witness covers the idle
    # case, and HV current is ranged in every job's log line.
    'HIix': 'HV current cap (emission witness covers it)',
    'HIrx': 'HV current cap (emission witness covers it)',
    # Thermal report upload conditions: a reporting knob for the factory's
    # telemetry, which is out of scope here.
    'TRuc': 'thermal report upload conditions',
    # The pump: the cooling engine holds it on as part of its idle posture;
    # per-job pump control would belong in its per-job profile.
    'WPon': 'pump on (the engine holds it on)',
}

# How often a running print tells the service where it has gotten to. The
# factory's progress_update_interval_ms is 30 s and the app is built around
# that pace, so this is protocol parity rather than a preference and lives
# here rather than in the machine config. Phase changes report at once,
# whatever it says.
PROGRESS_INTERVAL_S = 30.0

# The driver state as the wire numbers it (CCst), which is the kernel's own
# order: a running machine reports 1, which is what a factory capture shows.
CCST_STATE = {
    MachineState.IDLE: 0,
    MachineState.RUNNING: 1,
    MachineState.DISABLED: 2,
    MachineState.FAULT: 3,
    MachineState.UNDERRUN: 4,
    # A state that cannot be read goes out as a fault: the wire has no
    # number for it.
    MachineState.UNKNOWN: 3,
}


def _conf_float(key: str, default: float) -> float:
    try:
        with open(MACHINE_CONF) as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith('#') or '=' not in line:
                    continue
                k, v = line.split('=', 1)
                if k.strip() == key:
                    try:
                        default = float(v.strip())  # last occurrence wins
                    except ValueError:
                        pass
    except OSError:
        pass
    return default


class _JobProgress:
    """The moving bar the app shows while a job runs.

    A print is the one action long enough to need one, and the factory
    reports exactly that one: a progress frame at every phase change and
    one every 30 s in between, carrying how far the program has played
    against how long it is.

    The denominator is the whole point. The kernel's byte total counts what
    has been *enqueued*, and under a live feed that number climbs all job
    long, which is why the factory's own bar divides by a moving figure. The
    job's length is fixed and known before the first byte plays, so it is
    what this divides by, and the bar means what it says.
    """

    def __init__(self, q_tx, action_id, label: str, total: Union[int, None],
                 interval: float = None):
        self._q_tx = q_tx
        self._action_id = action_id
        self._label = label
        # Frozen for the life of the job: a denominator that moves is the
        # defect this exists to avoid.
        self._total = total if total and total > 0 else None
        self._interval = PROGRESS_INTERVAL_S if interval is None else interval
        self._last = 0.0
        self._over = False
        if self._total is None:
            logger.info('%s: job length unknown; reporting position without '
                        'a total', label)
        else:
            # The denominator, once per job: it is what every frame of this
            # job divides by, and the one number a bar that misbehaves is
            # worth checking first.
            logger.info('%s: reporting against %d bytes every %.0f s',
                        label, self._total, self._interval)

    def send(self, force: bool = False) -> None:
        """Report now if a phase changed, or if the interval has come round."""
        if self._interval <= 0 or self._q_tx is None:
            return
        now = monotonic()
        if not force and now - self._last < self._interval:
            return
        self._last = now
        try:
            pos = cnc.position
            state = cnc.state
        except (OSError, ValueError) as e:
            # Reporting must never be what ends a job.
            logger.debug('progress not reported: %s', e)
            return
        played = pos.bytes.processed
        current = played
        if self._total is not None and current > self._total:
            # The job outran the length it declared. Report it finished
            # rather than past its own end, and say so once: a bar that
            # overshoots means the declared length was wrong.
            if not self._over:
                logger.warning('%s: played %d bytes against a declared %d; '
                               'reporting the job complete',
                               self._label, current, self._total)
                self._over = True
            current = self._total
        # The frame doubles as the periodic settings report. Of the fifteen
        # tags the factory carries there, these are the four that describe
        # the job rather than the machine's sensors, plus the action they
        # belong to; the sensor readings stay excluded (cloud mode, "Scope":
        # https://docs.forgefirm.org/technical/forgefirm/cloud-mode/).
        # CCbp is the raw byte position, which is why it can sit past the
        # clamped bar rather than with it.
        send_wss_progress(self._q_tx, self._action_id, self._label, current,
                          units='steps', total=self._total,
                          values={'CAid': self._action_id or 0,
                                  'CCbp': played,
                                  'CCst': CCST_STATE.get(state, 0),
                                  'CCxp': pos.x.steps,
                                  'CCyp': pos.y.steps})
        logger.debug('%s: %d/%s', self._label, current, self._total)


def _locks_and_stops_on_raise(run):
    """The run's guard: an exception that leaves a run, from wherever in it,
    locks the latch and then writes the stop before it goes on, so the
    program does not play on, lit and unwatched, through the unwind, the
    feeder's join and the action's cleanup. Each step runs whatever the
    other did (the kernel refuses the stop in a fault) and neither hides
    the exception, which goes on to the action's failure report and its
    cleanup."""
    @functools.wraps(run)
    def guarded(self, *args, **kwargs):
        try:
            return run(self, *args, **kwargs)
        except BaseException:
            self._safe_steps('run', (
                ('lock the laser latch', self._latch_lock),
                ('stop motion', cnc.stop),
            ))
            raise
    return guarded


class Machine(BaseMachine):
    """
    Operates the GF Hardware
    See parent class for method documentation
    """

    # Set by the web-service homing runner before start(): the session runs
    # under the GRBL controller, whose button lamp it is, with forgectrl
    # owning the lid lamp and the rail. The session writes no button lamp
    # and no lid lamp level; on the brokered device it writes no enable
    # either, starts only from an idle kernel, and writes step settings only
    # for a motion it plays.
    homing_session = False
    # Whether each motion writes the step settings before its feed: a
    # homing session on a device the GRBL controller handed over (_initialize).
    _reset_at_motion = False
    # Whether a retrace's backward runs stop on the lid and the interlock
    # loop (_wait_backward_run): the run loop sets it from its own gating.
    _retrace_lid_gated = True

    def __init__(self):
        # The thermal hardware (fans, pump, TEC, heater) is owned by the
        # forgectrl cooling engine; the pulse header's RUN fan duties go
        # to it as the per-job profile in the /cool/state reports. The
        # idle/cool-down duty keys are not mapped - those profiles are
        # the engine's.
        update_settings({
            'AArd': {'run': cooling_svc.profile_air_assist},
            'EFrd': {'run': cooling_svc.profile_exhaust},
            'IFrd': {'run': cooling_svc.profile_intake},
            'STfr': {'run': cnc.set_step_freq},
            'XSdm': {'run': cnc.set_x_decay},
            "XShc": {'idle': cnc.set_x_current},
            'XSmm': {'run': cnc.set_x_mode},
            'XSrc': {'run': cnc.set_x_current},
            'YSdm': {'run': cnc.set_y_decay},
            "YShc": {'idle': cnc.set_y_current},
            'YSmm': {'run': cnc.set_y_mode},
            'YSrc': {'run': cnc.set_y_current},
            'ZSmd': {'run': ZAxis.set_mode_from_puls},
        })

        self._button_pressed: bool = False
        # A press taken with the laser latch unlocked, and no lock since:
        # what every lit run start and lit resume needs (_latch_lock).
        self._press_live: bool = False
        # The arm's go-around (_arm_for_the_press): the button wait handed
        # back over a closed verdict, and the arm's overall bound.
        self._press_again: bool = False
        self._arm_until = None
        # Whether the cooling engine has acknowledged this print's armed
        # window: until it has, the press is asked for without it
        # (_press_refusal) and it is waited for after the press (_ack_wait).
        self._ack_seen: bool = False
        self._motion_stats: dict = {}
        self._fault_up = None       # the fault the service has heard is holding the print
        self._feeder = None
        self._captured = None
        # Set once the process is going down: a running action is told to
        # stop, and the park that would follow its cancel is skipped.
        self._shutting_down: bool = False
        # A run that ended on something this client's loop did not stop:
        # an engine fail tier, a stop from outside that left the program
        # short, an underrun, or a kernel that is not idle. No park follows
        # it (_return_home); the service hunts for the head again.
        self._ended_outside: bool = False
        # The X and Y drivers are at a job's run currents: set with the run
        # configuration, cleared by the idle one. The cleanup of an action
        # that left it set writes the hold currents.
        self._run_currents: bool = False
        self._sw_thread: SwitchMonitor = SwitchMonitor(SWITCH_DEVICE, self._switch_event)
        # Edge-to-run-loop signaling. The switch thread flags edges and
        # wakes the run loop; the run loop (the one owner of every cnc
        # write during a job) reacts on the wake instead of at its next
        # 100 ms tick, so a lid open reaches cnc/stop within a few ms.
        # _button_edges counts presses seen while a job runs (the pause /
        # resume toggle). _enclosure_edges counts the lid and interlock
        # openings the switch thread has seen, and _enclosure_taken how many
        # of them the job side has had: each counter has one writer, so an
        # opening is never cleared unread, however the two threads
        # interleave (_take_enclosure_edge).
        self._run_wake: Event = Event()
        self._button_edges: int = 0
        self._enclosure_edges: int = 0
        self._enclosure_taken: int = 0

        head = self.head_info()
        set_cfg('MACHINE.HEAD_FIRMWARE', head.version, True)
        set_cfg('MACHINE.HEAD_ID', head.hardware_id, True)
        set_cfg('MACHINE.HEAD_SERIAL', head.serial, True)
        # The PIC's ID word, a constant of its firmware build, which the
        # settings report carries (PCid) as the factory's does.
        try:
            set_cfg('MACHINE.PIC_ID', int(read_file(SYSFS_GF_BASE + 'pic/id')), True)
        except (OSError, ValueError) as e:
            logger.warning("the PIC's ID could not be read (%s): the settings report carries the default", e)

        set_cfg('MACHINE.SERIAL', id.serial(), True)
        set_cfg('MACHINE.HOSTNAME', id.hostname(), True)
        set_cfg('MACHINE.PASSWORD', id.password(), True)

        BaseMachine.__init__(self)

    # Switch polarity, everywhere below: truthy = circuit closed / OK for
    # the lid (SW_DOORS, the series chain the hardware safety chain itself
    # uses); the remote-interlock loop (SW_INTERLOCK) has the INVERTED
    # sense - it reads active only when the loop is OPEN (Basic/Plus ship
    # the 2-pin connector factory-jumpered, so it reads inactive =
    # satisfied there). SW_HV_ENABLE is the readback of the chain's
    # HV_ENABLE output and gates nothing. The hardware chain kills the
    # BEAM on lid or interlock by itself; what the checks below decide is
    # what MOTION and the job do.
    @staticmethod
    def _enclosure_open(switches: dict) -> Union[str, None]:
        """'lid opened' / 'interlock opened' when the enclosure is not
        safe, else None."""
        if not switches[InputSwitch.SW_DOORS]:
            return 'lid opened'
        if switches[InputSwitch.SW_INTERLOCK]:
            return 'interlock opened'
        return None

    @staticmethod
    def _hold_max_s() -> float:
        max_s = _conf_float('cloud_hold_max_s', HOLD_MAX_DEFAULT_S)
        if not 60.0 <= max_s <= 7200.0:
            max_s = HOLD_MAX_DEFAULT_S
        return max_s

    @staticmethod
    def _disarm_s() -> float:
        """The armed window's grace, shared with the GRBL controller: the
        shared laser_disarm_s (default 60 s, 1 to 3600; a value outside that
        falls back). A print that waits for a press with the laser unlocked
        waits this long, then is locked and disarmed (_run_loop)."""
        grace_s = _conf_float('laser_disarm_s', DISARM_DEFAULT_S)
        if not (math.isfinite(grace_s) and 1.0 <= grace_s <= 3600.0):
            grace_s = DISARM_DEFAULT_S
        return grace_s

    @staticmethod
    def _hold_fault(v: dict):
        """The fault the service hears for this verdict, or None."""
        name = (v or {}).get('verdict')
        if name == 'AIRFLOW':
            reason = v.get('reason') or ''
            for word, fault in AIRFLOW_FAULTS:
                if word in reason:
                    return fault
            return None
        return HOLD_FAULTS.get(name)

    def _take_enclosure_edge(self) -> bool:
        """Whether the lid or the interlock loop has opened since the last
        take: a lid that opened and closed again between two level reads.
        The count is read once and recorded as taken, so an opening the
        switch thread counts after the read is the next take's."""
        seen = self._enclosure_edges
        new = seen != self._enclosure_taken
        self._enclosure_taken = seen
        return new

    def _forget_enclosure_edges(self) -> None:
        """Every opening counted so far is taken: none of them is the job's."""
        self._enclosure_taken = self._enclosure_edges

    @staticmethod
    def _first_fire_refusal(v) -> Union[str, None]:
        """Why a verdict permits no first fire, or None. It must be on file,
        permit fire, and carry the engine's acknowledgment of the armed
        window (armed): the acknowledgment is the precondition of a window's
        first fire, so the waits before the run, the run's start and a
        re-arm read it; inside the run the gate is fire_ok alone."""
        if v is None:
            return 'no verdict'
        if not v.get('fire_ok'):
            return v.get('verdict') or 'fire not permitted'
        if not v.get('armed'):
            return '%s, the armed window not acknowledged' % (v.get('verdict') or 'no verdict name')
        return None

    def _press_refusal(self, v) -> Union[str, None]:
        """Why a verdict lets no press be asked for, or None. The press is
        asked for on a verdict that is on file and permits fire. The
        engine's acknowledgment of the armed window (armed) comes once the
        fans are up, some seconds after the session opens, and the press is
        not kept waiting for it: it is waited for after the press
        (_ack_wait), ahead of the first fire. Once the engine has given it,
        a verdict without it refuses the press as a closed one does."""
        why = self._first_fire_refusal(v)
        if why is None:
            self._ack_seen = True
        elif not self._ack_seen and v is not None and v.get('fire_ok'):
            return None
        return why

    @staticmethod
    def _ack_budget_s() -> float:
        """How long the engine's acknowledgment is waited for after the
        press: the shared cool_fan_grace_s plus ACK_MARGIN_S."""
        grace_s = _conf_float('cool_fan_grace_s', FAN_GRACE_DEFAULT_S)
        if not (math.isfinite(grace_s) and 0.0 <= grace_s <= 120.0):
            grace_s = FAN_GRACE_DEFAULT_S
        return grace_s + ACK_MARGIN_S

    @staticmethod
    def _ack_waits(v: dict) -> bool:
        """Whether a fault waits for its Acknowledge on the control panel:
        the verdict's ack_wait, which the engine sets whatever the verdict's
        name, or the name ACK, which it takes only when no other verdict
        stands. An absent ack_wait is false."""
        return bool(v.get('ack_wait')) or v.get('verdict') == 'ACK'

    def _fault_report(self, v: dict) -> None:
        """Keep the one fault the service has heard on what holds the print."""
        want = self._hold_fault(v)
        if want == self._fault_up:
            return
        self._fault_clear()
        if want:
            send_wss_event(self._q_msg_tx, None, 'fault:%s:set' % want)
            self._fault_up = want

    def _lamp_show(self, lamp: str, why: str = '') -> None:
        """Say what the job is doing (a key of LAMP_REPORT) and why, with the
        cooling report. In a homing session the lamp is the GRBL
        controller's: nothing is reported."""
        if self.homing_session:
            return
        cooling_svc.set_lamp(LAMP_REPORT[lamp], why)

    def _fault_clear(self) -> None:
        """A fault left set stays on the machine's record at the service."""
        if self._fault_up:
            send_wss_event(self._q_msg_tx, None, 'fault:%s:reset' % self._fault_up)
            self._fault_up = None

    def _latch_lock(self) -> None:
        """Lock the laser latch. The lock also sets the hardware's own
        button latch, which only a press taken with this lock released
        clears, so every lock costs a new press: the press on record is
        spent."""
        self._press_live = False
        cnc.laser_latch(1)

    def _latch_unlock(self) -> bool:
        """Release the lock, for the press that comes next. A press from
        before this moment does not count: the hardware ignored it. The
        presses are forgotten after the unlock has reached the kernel, so a
        press counted while it was on its way is dropped, never taken as
        one the hardware let through. Returns whether the latch unlocked.
        The kernel refuses the unlock (EBUSY) while the cooling engine holds
        the latch, its own hold that no controller unlock undoes, and then
        nothing changed: the latch is still locked and no press can count. A
        run of refusals is named once, until an unlock takes."""
        self._press_live = False
        try:
            cnc.laser_latch(0)
        except OSError as e:
            if e.errno != errno.EBUSY:
                raise
            if not getattr(self, '_latch_refusal_told', False):
                self._latch_refusal_told = True
                logger.warning('the laser latch stays locked: the cooling engine holds it')
            return False
        finally:
            self._button_pressed = False
            self._button_edges = 0
        self._latch_refusal_told = False
        return True

    @staticmethod
    def _button_latch_state(what: str):
        """The hardware's button latch before a lit start or a lit resume:
        0 cleared (the press reached the laser: taken with the lock released
        and the lid closed, and nothing has set it since), 1 set (a lock or a
        lid opening since; the beam would not reach the work, and the job
        would play dark to its end), None unreadable, which no caller takes
        as cleared."""
        try:
            latch = cnc.button_latch
        except (OSError, ValueError) as e:
            logger.error("%s: the laser's button latch cannot be read (%s)", what, e)
            return None
        if latch != 0:
            logger.warning("%s: the laser's button latch is set - the press did not reach the "
                           "laser, or the lid opened after it", what)
            return 1
        return 0

    def _button_latch_clear(self, what: str) -> bool:
        return self._button_latch_state(what) == 0

    def _press_reaches_the_laser(self, msg: dict) -> None:
        """After a print's warm-up, before its run: the press must have
        cleared the hardware's button latch. A lid that opened and closed
        again faster than any read after the press set it again. Then the
        latch is locked and the press asked for again (_arm_for_the_press:
        a hold waited out locked, then the latch unlocked) and
        the warm-up held again after it, up to PRESS_AGAIN_MAX times; a latch
        that stays set, or cannot be read, cancels the print with the latch
        locked."""
        for attempt in range(PRESS_AGAIN_MAX + 1):
            if self._running_action_cancelled:
                return
            latch = self._button_latch_state('the run')
            if latch == 0:
                return
            if latch is None or attempt == PRESS_AGAIN_MAX:
                break
            logger.warning('the press did not reach the laser; asking for the press again')
            self._press_live = False
            # Locked again first, as every arm starts: a hold is waited
            # out with the latch locked (_verdict_wait).
            self._latch_lock()
            self._arm_for_the_press(msg)
            if not self._running_action_cancelled:
                self._dwell('warm_up')
        logger.error("the print is canceled: the laser's button latch did not clear")
        self._latch_lock()
        cooling_svc.set_armed(False)
        self._running_action_cancelled = True
        self._lamp_show('off')

    @staticmethod
    def _pause_ticks() -> tuple:
        """The cloud pause's backtrack and resume lead in ticks: the shared
        cloud_pause_backtrack_ticks and cloud_resume_lead_ticks (defaults
        2000 and 1950). A value outside what forgectrl's settings accept
        (PAUSE_TICKS_MIN to PAUSE_TICKS_MAX) is what the panel shows as
        unset, and its default stands."""
        ticks = []
        for key, default in (('cloud_pause_backtrack_ticks', 2000),
                             ('cloud_resume_lead_ticks', 1950)):
            value = _conf_float(key, default)
            if not (math.isfinite(value) and PAUSE_TICKS_MIN <= value <= PAUSE_TICKS_MAX):
                logger.warning('%s = %s is outside %d to %d; using %d', key, value,
                               PAUSE_TICKS_MIN, PAUSE_TICKS_MAX, default)
                value = default
            ticks.append(int(value))
        return tuple(ticks)

    @staticmethod
    def _button_timeout_s() -> float:
        """How long a press is waited for: the shared laser_button_timeout_s
        (default 300 s, 1 to 3600; a value outside that falls back)."""
        timeout_s = _conf_float('laser_button_timeout_s', 300.0)
        if not 1.0 <= timeout_s <= 3600.0:
            timeout_s = 300.0
        return timeout_s

    def _arm_for_the_press(self, msg: dict) -> None:
        """A print's arm, from the open armed session to the press: a
        cooling hold waited out with the latch locked, the latch unlocked,
        the press asked for, and the engine's acknowledgment of the armed
        window waited for once the press is taken (_ack_wait). With no hold
        standing in the engine's first verdict for the session the press is
        asked for at once, as the GRBL controller asks for it.

        A verdict that stops permitting fire, or goes missing, while the
        button is being waited for does not cancel the print: the operator
        has done nothing yet. The button wait locks the latch, stops asking,
        and hands back here; the verdict is waited on again (a missing one
        for VERDICT_STALL_GRACE_S, then it is lost and the print canceled),
        and the latch is unlocked and the press asked for anew. The asking
        is bounded: from the first time the press is asked for, the
        button's own timeout plus the hold's bound, whatever the number of
        trips; the wait for the acknowledgment after a press has its own
        budget on top (_ack_budget_s). The lid, the interlock loop, a
        cancel, a timeout and a pending Acknowledge cancel as they do in
        either wait. Returns with
        the press taken and the armed window acknowledged (latch unlocked)
        or the print canceled (locked).
        """
        self._arm_until = None
        self._verdict_wait()
        while not self._running_action_cancelled:
            if self._stop_count_moved():
                # A stop this client did not make (an init script's, the
                # cooling engine's, the supervisor's: each locks the latch
                # too) has landed since the arm's count: no unlock that
                # would release that writer's lock, and no press asked for.
                logger.warning('a stop the print did not make landed in its arm - '
                               'the print is canceled, the latch stays locked')
                self._latch_lock()
                cooling_svc.set_armed(False)
                self._running_action_cancelled = True
                self._ended_outside = True
                break
            if not self._latch_unlock():
                # The cooling engine locked the latch after the verdict was
                # read: no press is asked for that could not count, and the
                # print is canceled.
                logger.warning('the cooling engine holds the laser latch - the print is canceled')
                self._latch_lock()
                cooling_svc.set_armed(False)
                self._running_action_cancelled = True
                break
            if self._arm_until is None:
                self._arm_until = monotonic() + self._button_timeout_s() + self._hold_max_s()
            self._press_again = False
            self._button_wait(msg)
            if not self._running_action_cancelled and not self._press_again:
                self._ack_wait()
            if self._running_action_cancelled or not self._press_again:
                break
            self._verdict_wait(until=self._arm_until, lost_grace_s=VERDICT_STALL_GRACE_S)
        self._arm_until = None

    def _verdict_wait(self, until: float = None, lost_grace_s: float = 0.0) -> None:
        """Wait out a cooling hold before the press is asked for.

        The armed session is open, so the engine is working on whatever
        holds it (the warm-up heater, the loop cooling). The laser latch
        is still locked here: it unlocks only once this wait has passed,
        and the button is asked for only after that, so a verdict that
        never clears leaves it locked. Bounded by cloud_hold_max_s; the lid,
        the interlock loop, a service cancel, and a verdict that goes
        missing end it the way they end the button wait: latch locked,
        disarmed, job canceled. The lamp is amber while the wait waits; a
        verdict that is clean at the first look shows nothing.

        A verdict with no hold that permits fire passes, once it answers
        the armed report (cooling_svc.answers_arm): the one on file at the
        arm was computed for the idle machine, and the session's own holds
        (the warm-up) are decided in the engine's first pass over it. Until
        that verdict lands, under a second, nothing is shown. The engine's
        acknowledgment of the armed window (armed: the run airflow up) is
        not waited for here until the engine has given it once: it comes
        some seconds after the session opens, and is waited for after the
        press (_ack_wait), ahead of the first fire. A wait entered after
        the engine gave it and took it back waits for it again.

        ``until`` ends the wait earlier than its own bound (the arm's
        overall bound, _arm_for_the_press). ``lost_grace_s`` is how long a
        verdict may be missing before it is lost: none on the first wait,
        a few seconds when the button wait handed back over a stall.
        """
        max_s = self._hold_max_s()
        deadline = monotonic() + max_s
        if until is not None and until < deadline:
            deadline = until
        named = None
        abort = None
        told = False
        lost_since = None
        amber = False
        while True:
            self._liveness()
            v = cooling_svc.verdict()
            if v is not None:
                lost_since = None
            elif lost_since is None:
                lost_since = monotonic()
            # The cancel is read first: a clean verdict read in the same pass
            # does not pass a print the service has withdrawn.
            if self._running_action_cancelled:
                abort = 'canceled'
            elif v is None and monotonic() - lost_since >= lost_grace_s:
                abort = 'cooling verdict lost'
            elif (v is not None and not v.get('hold', True) and v.get('fire_ok')
                    and (v.get('armed')
                         or (not self._ack_seen and cooling_svc.answers_arm(v)))):
                if v.get('armed'):
                    self._ack_seen = True
                break
            elif v is not None and self._ack_waits(v):
                abort = 'a fault waits for its Acknowledge on the control panel'
            else:
                abort = self._enclosure_open(self._sw_thread.all_switches())
                if abort is None and monotonic() > deadline:
                    abort = 'held %.0f s' % max_s if until is None else 'held past the wait for the press'
            if abort is not None:
                break
            if v is not None and not self._ack_seen and not cooling_svc.answers_arm(v):
                # Computed before the armed report: neither clean nor a
                # hold of this session's. Its successor is a pass of the
                # engine away, and a verdict that stops coming is lost
                # above.
                self._run_wake.wait(.1)
                self._run_wake.clear()
                continue
            if not amber:
                # Amber: the print waits on the engine, and a press does
                # nothing.
                amber = True
                self._lamp_show('amber', 'cooling')
            if v is None:
                # Missing inside its grace: neither clean nor lost yet.
                self._run_wake.wait(.1)
                self._run_wake.clear()
                continue
            if v.get('verdict') != named:
                named = v.get('verdict')
                logger.info('waiting on the cooling engine: %s (%s)',
                            named, v.get('reason') or 'no reason given')
            # The app can say why, as it can mid-print.
            self._fault_report(v)
            if self._fault_up and not told:
                told = True
                send_wss_event(self._q_msg_tx, self.running_action_id, 'print:paused')
            self._run_wake.wait(.5)
            self._run_wake.clear()
        self._fault_clear()
        # Resumed only for a print that goes on: a canceled one is not.
        if told and abort is None:
            send_wss_event(self._q_msg_tx, self.running_action_id, 'print:resumed')
        if abort is not None:
            logger.warning('cooling hold %s - relocking the laser', abort)
            self._latch_lock()
            cooling_svc.set_armed(False)
            self._running_action_cancelled = True
            self._lamp_show('off')
        elif named is not None:
            logger.info('cooling verdict clean after %s', named)

    def _ack_wait(self) -> None:
        """After the press, before the warm-up: the cooling engine's
        acknowledgment of the armed window, which the first fire waits for.

        The press is asked for as soon as the verdict permits fire, so the
        acknowledgment may still be on its way when the press is taken. It
        is given the fans' grace plus ACK_MARGIN_S from the press
        (_ack_budget_s); a window still unacknowledged then cancels the
        print. The latch is unlocked here, the lamp armed: the lid,
        the interlock loop and a cancel end the print as they do in the
        warm-up. A verdict that stops permitting fire, goes missing, or
        takes back an acknowledgment it gave does not end it: nothing has
        started, so the latch is locked, the lamp goes off,
        and _press_again has the caller wait the verdict out and ask for
        the press again (_arm_for_the_press).
        """
        budget_s = self._ack_budget_s()
        deadline = monotonic() + budget_s
        again = None
        while True:
            self._liveness()
            if self._running_action_cancelled:
                abort = 'canceled'
            else:
                abort = self._enclosure_open(self._sw_thread.all_switches())
                if abort is None and self._take_enclosure_edge():
                    abort = 'lid opened'    # opened and closed again between two reads
            if abort is not None:
                break
            v = cooling_svc.verdict()
            again = self._first_fire_refusal(v)
            if again is None:
                self._ack_seen = True
                return
            if v is None or not v.get('fire_ok') or self._ack_seen:
                break
            again = None
            if monotonic() > deadline:
                abort = 'not acknowledged by the cooling engine in %.0f s' % budget_s
                break
            self._run_wake.wait(.1)
            self._run_wake.clear()
        self._lamp_show('off')
        if abort is not None:
            logger.warning('the armed window: %s - relocking the laser', abort)
            self._latch_lock()
            cooling_svc.set_armed(False)
            self._running_action_cancelled = True
        else:
            logger.warning('the cooling verdict stopped permitting fire after the press '
                           '(%s) - relocking the laser; the press is asked for again '
                           'once it clears', again)
            self._latch_lock()
            self._press_again = True

    def _button_wait(self, msg: dict) -> None:
        # The wait runs with the armed session open, no cooling hold
        # standing and the latch unlocked by the caller: the hardware's own
        # button latch is set by the lock and cleared only by a press taken
        # with the lock released, so the press is asked for (the button
        # breathes) only once it can count. It is bounded and supervised
        # the same way GRBL mode's arm window is: the shared
        # laser_button_timeout_s (default 300 s, clamped to 1-3600 -
        # out-of-range values fall back, never wait-forever) bounds it, and
        # an opened lid or interlock loop ends it. Timeout, lid, interlock
        # and cloud cancel all lock the latch and disarm before returning.
        # A verdict that stops permitting fire, withdraws the engine's
        # acknowledgment of the armed window (armed false after it was
        # given: the airflow no longer proven; an acknowledgment still to
        # come ends nothing, _press_refusal), or goes missing, ends the wait too, within one
        # pass, so the latch is not left unlocked under a closed gate; but
        # it does not end the print, which nobody has pressed for yet: the
        # button stops asking, the latch is locked, and _press_again tells
        # the caller to wait the verdict out and ask again
        # (_arm_for_the_press, whose overall bound, _arm_until, also ends
        # this wait). Wakes on switch edges, so a press or a lid open is
        # seen within milliseconds. The press forgets the lid and loop
        # openings counted before it: from here to the run, one that opens
        # and closes again before a level read is still seen (the warm-up
        # and the run's first pass take it).
        deadline = monotonic() + self._button_timeout_s()
        if self._arm_until is not None and self._arm_until < deadline:
            deadline = self._arm_until
        again = None
        self._button_pressed = False
        self._run_wake.clear()
        self._lamp_show('breathe', 'arm')
        logger.info('waiting for button')
        abort = None
        # The press is delivered as an edge by the switch thread; the level
        # read here is the backstop should that thread be gone. A level
        # counts only after the button has been seen released during the
        # wait, so a button held (or stuck) before the wait never arms.
        seen_released = False
        while True:
            self._liveness()
            switches = self._sw_thread.all_switches()
            reason = self._enclosure_open(switches)
            if self._running_action_cancelled:
                abort = 'canceled'
                break
            if reason is not None:
                abort = reason
                break
            if monotonic() > deadline:
                abort = 'timed out'
                break
            again = self._press_refusal(cooling_svc.verdict())
            if again is not None:
                break
            if self._button_pressed:
                self._forget_enclosure_edges()
                break
            level = switches.get(InputSwitch.SW_BUTTON)
            if level is False:
                seen_released = True
            elif level and seen_released:
                self._forget_enclosure_edges()
                logger.warning('button press seen as a level, not an edge '
                               '(is the switch thread alive?)')
                break
            self._run_wake.wait(.1)
            self._run_wake.clear()
        # The press is taken (or the wait is over): the lamp stops asking.
        # A press taken is armed from here on; a wait over without one is
        # off.
        self._lamp_show('armed' if abort is None and again is None else 'off')
        if abort is not None:
            logger.warning('button wait %s - relocking the laser', abort)
            self._latch_lock()
            cooling_svc.set_armed(False)
            self._running_action_cancelled = True
        elif again is not None:
            # The button dark first, then the lock: it never asks for a
            # press that could not count. The armed session stays open.
            logger.warning('the cooling verdict stopped permitting fire during the button '
                           'wait (%s) - relocking the laser; the press is asked for again '
                           'once it clears', again)
            self._latch_lock()
            self._press_again = True
        else:
            # Taken with the latch unlocked: the one press a fire may follow.
            self._press_live = True

    @staticmethod
    def _config_from_pulse(state: str, header: dict):
        # Header values come from the service and go straight to motion
        # hardware (step frequency, stepper currents, microstep/decay
        # modes, fan duties): clamp each to its declared bounds before
        # applying. The tick and the X and Y currents never reach here
        # outside the band every captured header falls in: the download
        # refuses the job (gfutilities check_puls_header).
        for key, setting in MACHINE_SETTINGS.items():
            val = header.get(key, None)
            if val is not None:
                func = getattr(setting, state)
                if func is not None:
                    if setting.min_value is not None and val < setting.min_value:
                        logger.warning('pulse header %s=%r below %s; clamped',
                                       key, val, setting.min_value)
                        val = setting.min_value
                    if setting.max_value is not None and val > setting.max_value:
                        logger.warning('pulse header %s=%r above %s; clamped',
                                       key, val, setting.max_value)
                        val = setting.max_value
                    func(val)

    def _head_image(self, msg: dict, settings: dict = None) -> None:
        logger.info('capturing Head Image')
        self._before_head_light()
        # exposure/gain come from the per-camera defaults in gfhardware.cam; the
        # cloud's HCex/HCga are factory-scale (1/16-line units differ) and would
        # under-expose on mainline.
        # illumination=0: the factory captured ALL head images with the white
        # torch off - added white light washes out the measure-laser dot and
        # can break the cloud's focus/hunt analysis.
        # try/finally: a failed capture must never leave the measure laser
        # lit with no owner (it is armed from HCil here).
        try:
            # settings is None for plain head-image requests (only lidar/hunt
            # requests carry HCil).
            if settings and settings.get('HCil') is not None:
                set_head_led_from_pulse(settings['HCil'])
            # A shutdown or a cancel that came while it was lit: the
            # finally puts it out, and nothing is captured.
            self._refuse_if_stopping()
            img = cam.capture(cam.GFCAM_HEAD, illumination=0)
        finally:
            head_all_led_off()
        self._upload_head_image(img, msg)

    def _before_head_light(self) -> None:
        """Refuse a head capture before the measuring laser is lit from
        HCil: the cameras capture only with the lid closed, so a capture
        refused for a lid already open never lights it, and a client that
        is shutting down, or an action that is canceled, takes no image.
        Each variant reads the stop again right after the light
        (_refuse_if_stopping), inside the try whose finally puts it out."""
        if not lid_closed():
            logger.warning('head image refused: the lid is open')
            raise cam.LidOpen('the lid is open; the cameras capture only with it closed')
        self._refuse_if_stopping()

    def _refuse_if_stopping(self) -> None:
        """No head image for a client that is shutting down or an action
        that is canceled."""
        if self._shutting_down or self._running_action_cancelled:
            raise RuntimeError('the action is stopping: the head image is not taken')

    def _upload_head_image(self, img: bytes, msg: dict) -> None:
        """Upload a head image, unless the client is shutting down or the
        action was canceled: the shutdown turns the head emitters off under a
        capture in flight, so its image may lack the measuring laser's dot,
        and a canceled action's image is not wanted. Neither is sent."""
        if self._shutting_down or self._running_action_cancelled:
            raise RuntimeError('the action is stopping: the head image is not uploaded')
        logger.info('uploading Head Image')
        img_upload(self._session, img, msg)
        self._save_sent(img, msg)

    @staticmethod
    def _save_sent(img: bytes, msg: dict) -> None:
        """The debug copy of an uploaded image (LOGGING.SAVE_SENT_IMAGES). A
        copy that cannot be written is logged: the image is uploaded and the
        action stands."""
        if not get_cfg('LOGGING.SAVE_SENT_IMAGES'):
            return
        try:
            with open('%s/%s.jpeg' % (get_cfg('LOGGING.DIR'), msg['id']), 'wb') as f:
                f.write(img)
        except OSError as e:
            logger.warning('the sent image is not saved: %s', e)

    def head_info(self) -> HeadInfo:
        (hw_id, serial, version, r5, r6) = read_file(SYSFS_GF_BASE + 'head/info').splitlines()
        return HeadInfo(
            int(hw_id.split('=')[1], 16),
            int(serial.split('=')[1]),
            int(version.split('=')[1], 16),
        )

    def _hunt(self, msg: dict) -> None:
        # A hunt references the lens on the hall sensor, plays the service's
        # hunt stream, and steps the configured home offset. Every captured
        # hunt stream moves the lens alone, and a stream that moves the lens
        # alone is not gated on the lid (the factory hunts with the lid open);
        # one that moves X or Y is, and one that carries a FIRE byte is
        # refused (_hunt_gate). The lens moves only once the start check has
        # passed, and none follows a hunt that was refused or canceled; a
        # cancel or a shutdown ends a lens move at its next step.
        if get_cfg('HOMING.HUNT_ACK_ONLY'):
            # A GRBL homing session borrows the service for its camera
            # homing only: the hunt is answered as done and nothing moves.
            # The lens takes its own reference after the session, and the
            # controller places it in Z from the focus card's numbers.
            logger.info('hunt acknowledged without motion: the GRBL homing takes '
                        'its own lens reference')
            return
        if not self._safe_to_move(lid_gated=False):
            self._running_action_cancelled = True
            return
        try:
            ZAxis.home(stop=self._action_stopping)
        except LensStopped:
            logger.warning('hunt: the lens reference was stopped')
            self._running_action_cancelled = True
            return
        self._motion(msg, lid_gated=False)
        home_offset = int(get_cfg('MOTION.Z_HOME_OFFSET') or 0)
        if home_offset != 0 and not self._action_stopping():
            logger.debug('moving z to home offset %s half steps' % home_offset)
            offset_dir = Dir.Pos if home_offset > 0 else Dir.Neg
            # The offset is in half-steps, whatever mode the hunt's header
            # left the driver in.
            ZAxis.set_mode(Microstep.HALF)
            ZAxis.set_current(ZCur.HIGH)
            try:
                for done in range(abs(home_offset)):
                    if self._action_stopping():
                        logger.warning('hunt: the home offset was stopped after %d half-steps',
                                       done)
                        break
                    ZAxis.step(offset_dir)
            finally:
                ZAxis.set_current(ZCur.LOW)

    def _action_cleanup(self) -> None:
        """Post-action failsafe hook (BaseMachine runs it even when an action
        crashes): stop motion, lock the laser latch, extinguish the head
        emitters, drop the pulse-device registration, and last put the
        button out, so a wait or a run that ended in an exception does not
        leave it lit. Past this process, under forgectrl's
        broker its reap stops motion, locks the latch and writes head/safe
        (the measuring laser and the UV LED off); standalone, the device's
        final close locks the latch, and its dead man's switch stops a
        running job and takes the same head steps. The next client's start
        also turns the head emitters off."""
        # cnc.stop() first: a crashed action must not leave the gantry
        # running the rest of the program unsupervised with only the beam
        # latched off. A controlled stop is a no-op when already idle, and
        # is refused in a kernel fault: every step here runs whatever the
        # ones before it did, so the latch relock and the idle report
        # never depend on the stop. The lens lock and the X and Y hold
        # currents come after the safing steps and wait for the stop's
        # deceleration to end, as the cancel paths' does: the kernel refuses
        # a motor setting under a run (EBUSY), the currents never drop under
        # motion, and nothing before them waits on the deceleration. The
        # wait is 10 s, and 1 s in a shutdown.
        self._safe_steps('cleanup', (
            ('stop motion', cnc.stop),
            ('lock the laser latch', self._latch_lock),
            ('rest the lens driver at its hold current', lambda: ZAxis.set_current(ZCur.LOW)),
            ('turn the head emitters off', head_all_led_off),
            ('stop the pulse feeder', self._stop_feeder),
            ('leave live-feed mode', lambda: cnc.set_streaming(False)),
            ('drop the pulse device', lambda: cnc.set_pulse_dev(None)),
            ('disarm the cooling engine', lambda: cooling_svc.set_armed(False)),
            ('report idle to the cooling engine', lambda: cooling_svc.set_mode('idle')),
            ('clear the job limits', cooling_svc.clear_limits),
            ('wait for the stop to end', lambda: self._wait_kernel_idle(
                CLEANUP_IDLE_WAIT_S if self._shutting_down else 10.0)),
            ('lock the lens out of the pulse path', lambda: cnc.set_motor_lock('8')),
            ('rest X and Y at their hold currents', self._rest_xy),
            ('say the lamp is off', lambda: self._lamp_show('off')),
            ('write the header capture of an action that raised', self._write_pending_capture),
        ))

    def _rest_xy(self) -> None:
        """X and Y at their hold currents, for an action that ended with a
        job's run currents still on the drivers (an exception past the run
        configuration skips the idle one). Called from the cleanup, after
        its stop and its latch lock, and after its wait for the stop's
        ramp: the currents never drop under a kernel that still plays, or
        under one whose state cannot be read. They are written with the kernel idle,
        and in the states that are stops of their own (a fault, an
        underrun, disabled). The values are the header's, or the factory's
        hold values where it gives none. The kernel is not reset here: a
        reset would take the rail down standalone and is refused while a
        ramp plays."""
        if not self._run_currents:
            return
        state = cnc.state
        if state in (MachineState.RUNNING, MachineState.UNKNOWN):
            logger.error('cleanup: the kernel %s; X and Y stay at the run currents',
                         'still runs' if state is MachineState.RUNNING
                         else 'cannot be read')
            return
        header = (self._motion_stats or {}).get('header_data') or {}
        self._config_from_pulse('idle', {'XShc': header.get('XShc', X_HOLD_CURRENT),
                                         'YShc': header.get('YShc', Y_HOLD_CURRENT)})
        self._run_currents = False

    @staticmethod
    def _safe_steps(what: str, steps) -> None:
        """Run each (name, callable) in order; a step that raises is logged
        and the rest still run. For the paths that put the machine safe."""
        for name, step in steps:
            try:
                step()
            except Exception:
                logger.exception('%s: could not %s', what, name)

    def _initialize(self) -> None:
        logger.debug('initializing machine')
        # The latch is locked before anything else is written: a process
        # starts on the latch its predecessor left, and nothing this one
        # does before its first print's own unlock needs it open.
        try:
            self._latch_lock()
        finally:
            # The head emitters start dark, whatever the lock did: a
            # predecessor killed under a head capture can leave the
            # measuring laser lit.
            self._safe_steps('initialize', (
                ('turn the head emitters off', self._head_emitters_off_at_start),
            ))
        self._sw_thread.start()
        # Setup machine. The thermal posture (pump, TEC, heater, fans)
        # belongs to the forgectrl cooling engine; this client only
        # starts reporting job state to it.
        cooling_svc.start()
        # A homing session the GRBL controller handed the brokered device to
        # starts only from an idle kernel, and leaves the rail to forgectrl.
        # Run by hand with no broker, the session enables the rail itself,
        # as the cloud client does (cnc.reset() takes it down then).
        handed_over = self.homing_session and _inherited_pulse_dev() is not None
        if handed_over:
            # The controller hands the device over from an idle kernel only;
            # a fault met here is not the session's to clear.
            state = cnc.state
            if state is not MachineState.IDLE:
                raise RuntimeError('the kernel reads %s, not idle: the homing session '
                                   'does not start' % state.name)
        if not self.homing_session:
            set_lid_led(MACHINE_SETTINGS['LLvl'].default)
        # The step settings (cnc.reset()) of a session the GRBL controller
        # handed the device to are written by each motion the service asks
        # it to play, just before that motion's feed (_motion_locked): until
        # then the machine holds the controller's, and the controller
        # writes its own again when the session ends.
        self._reset_at_motion = handed_over
        if not handed_over:
            cnc.reset()
        ZAxis.reset()
        self._lamp_show('off')
        if not handed_over:
            self._enable()
        # A client stopped mid-hold (the fail tiers restart it) could not reset
        # its fault, and the machine's record at the service would keep it.
        for fault in sorted(set(HOLD_FAULTS.values()) | {f for _, f in AIRFLOW_FAULTS}):
            send_wss_event(self._q_msg_tx, None, 'fault:%s:reset' % fault)

    @staticmethod
    def _head_emitters_off_at_start() -> None:
        """The head emitters off, tried up to five times 20 ms apart: the
        head's bus can refuse a write for a moment after a start. A head
        that is not there (ENOENT) is not tried again."""
        for attempt in range(5):
            try:
                head_all_led_off()
                return
            except OSError as e:
                if e.errno == errno.ENOENT:
                    logger.info('no head to turn the emitters off on (%s)', e)
                    return
                if attempt == 4:
                    raise
                sleep(0.02)

    @staticmethod
    def _enable() -> None:
        """The kernel enabled, once. Enable is the kernel's only way out of a
        stepper fault, and a client starts after a fail tier's stop or a
        respawn with whatever fault the last one left: a fault this clears
        is logged with its lines, and one whose lines still read asserted
        stays a fault, logged as such, and is not tried again."""
        before = cnc.state
        lines = cnc.faults if before is MachineState.FAULT else ''
        cnc.enable()
        if before is MachineState.FAULT:
            if cnc.state is MachineState.FAULT:
                logger.error('the kernel stays in a stepper fault (faults: %s)', cnc.faults)
            else:
                logger.warning('a stepper fault was cleared at the start (faults: %s)', lines)

    def stop_now(self, shutting_down: bool = False) -> None:
        """The machine stopped at once, from a signal handler: the running
        action canceled, so a motion still loading never starts its run,
        the kernel stopped and the latch locked. It takes no lock: a handler
        runs on the main thread wherever that thread is, a lock it holds
        included. The run loop reads the cancel at its next pass (0.1 s at
        the most). stop() follows on the caller's own path.

        ``shutting_down`` is the process going down for good: the action
        thread then starts no park and no cool-down, whichever of its
        checks it reaches first, before the caller's stop() gets to the
        machine's own shutdown."""
        if shutting_down:
            self._shutting_down = True
        self._running_action_cancelled = True
        self._safe_steps('stop now', (
            ('stop motion', cnc.stop),
            ('lock the laser latch', self._latch_lock),
        ))

    def _lid_image(self, msg: dict, settings: dict = None) -> None:
        # The flash is the service's to ask for, per shot, and a lid image is
        # the one capture it asks about: LCfl 0 means photograph the bed as it
        # is lit. Absent, the lamp comes on.
        lamp = self.lamp_level(settings)
        logger.info('capturing Lid Image (lamp %d)', lamp)
        img = cam.capture(cam.GFCAM_LID, illumination=lamp)
        logger.info('uploading Lid Image')
        img_upload(self._session, img, msg)
        self._save_sent(img, msg)

    def _motion(self, msg: dict, lid_gated: bool = True) -> None:
        logger.info('start motion')
        self._motion_stats = {}
        if not self._safe_to_move(lid_gated):
            # Refused before anything moved. The service dead-reckons from
            # the events it gets back, so a job that never ran must end
            # ':cancelled', never ':completed'. (The service itself will
            # not print with the lid open - the app requires the lid
            # closed and imaged first - so this is a backstop.)
            self._running_action_cancelled = True
        else:
            # The job runs against a flock(LOCK_EX)'d pulse device fd:
            # the lock arms the kernel dead man's switch on the open
            # file description, and every pulse write and seek routes
            # through the one fd (cnc.set_pulse_dev() points the seek
            # helpers at it; the feeder and generate_linear_puls write to
            # the open file). Broker mode reuses the inherited, never-closed
            # fd; standalone opens and closes per job, the close being
            # what fires the dead-man if this process dies mid-print.
            inherited = _inherited_pulse_dev()
            if inherited is not None:
                fcntl.flock(inherited, fcntl.LOCK_EX)
                cnc.set_pulse_dev(inherited)
                try:
                    self._motion_locked(msg, inherited, lid_gated)
                finally:
                    cnc.set_pulse_dev(None)
            else:
                with open(PULS_DEVICE, 'wb', buffering=0) as pulse_dev:
                    fcntl.flock(pulse_dev, fcntl.LOCK_EX)
                    cnc.set_pulse_dev(pulse_dev)
                    try:
                        self._motion_locked(msg, pulse_dev, lid_gated)
                    finally:
                        cnc.set_pulse_dev(None)
        logger.info('end motion')

    def _motion_locked(self, msg: dict, pulse_dev, lid_gated: bool = True) -> None:
        """Body of a motion/print job; runs with the deadman fd held."""
        self._ended_outside = False
        self._witness_reset()
        self._stop_count = None
        if self._feeder is not None:
            # A feeder the last job could not stop (its thread outlived the
            # stop's join): stopped again here, and while its thread still
            # lives no job starts. A write of its could land the last job's
            # bytes in this job's ring.
            self._stop_feeder()
            if self._feeder is not None:
                logger.error('the last job\'s pulse feeder is still running; '
                             'the job does not start')
                self._running_action_cancelled = True
                return
        cnc.clear_all()
        # A job abandoned mid-feed could have left the device in live-feed
        # mode, where this job's ordinary end-of-data would read as a starved
        # ring. Start every job from the plain meaning.
        cnc.set_streaming(False)
        # The service's motions carry the lens: a hunt steps it down from
        # the hall reference and a print sets the focus for the material.
        # Two things stand between the stream and the lens. The factory's
        # idle config locks the lens out of the pulse path (motor_lock 8);
        # it is lifted for the motion and put back after. And the head's Z
        # driver rests at its hold current, at which the lens rises two
        # steps into the service's ramp and stalls: the motion runs at the
        # drive current, and the hold current returns at idle. Both come
        # after the download, just before the feed starts: the download can
        # take seconds, and the lens is not held at its drive current while
        # nothing moves.
        # Download puls file from service. It stays in memory: the service
        # compresses the stream tens to one, so even a job hours long is a
        # few MB held, nothing written to the eMMC, and the ring is fed from
        # it as it drains. Held in memory is why the size guards exist: they
        # bound this process, not the length of a job (which the feed no
        # longer caps). Both are forgefirm.conf keys; 0 lifts either. A
        # cancel or a shutdown ends the download at its next piece. The
        # URL's query is a signed credential: the log shows the rest.
        logger.info('loading motion file from %s' % str(msg['motion_url']).split('?', 1)[0])
        stats, source = fetch_motion(
            self._session, msg['motion_url'],
            warn_bytes=max(0, int(_conf_float('pulse_warn_threshold_bytes',
                                              PULSE_WARN_BYTES))),
            reject_bytes=max(0, int(_conf_float('pulse_reject_threshold_bytes',
                                                PULSE_REJECT_BYTES))),
            should_stop=self._action_stopping,
            print_job=msg['action_type'] == 'print')
        if not stats:
            # Rejected before anything reached the ring (bad magic, a short
            # or unusable header, or more body than this machine will hold;
            # the reason is logged where it was found): cancel cleanly
            # instead of subscripting False.
            logger.error('motion file rejected; canceling the action')
            self._running_action_cancelled = True
            return
        self._motion_stats = stats
        logger.info('motion header: %s' % self._motion_stats['header_data'])
        self._log_header_gaps(self._motion_stats['header_data'])
        if msg['action_type'] == 'hunt':
            lid_gated = self._hunt_gate(source)
            if lid_gated is None:
                self._running_action_cancelled = True
                return
        # The job's limits go to the cooling engine with every report
        # from here to the end of the job; the engine applies each only
        # where it is stricter than its own.
        limits = limits_from_header(self._motion_stats['header_data'])
        cooling_svc.set_limits(limits)
        logger.info('job limits from the header: %s',
                    ' '.join('%s=%s' % kv for kv in sorted(limits.items())) or 'none')
        capture = get_cfg('CAPTURE.HEADER_PATH') if msg['action_type'] == 'print' else None
        if capture:
            # The setup wizard asked for this one header: keep it
            # for the daemon and cancel the print before anything arms.
            # The file is written once the print's terminal event is on
            # its way (motion()), so the daemon never sees the capture
            # before the app is released.
            self._capture_header(capture, msg, limits)
            self._running_action_cancelled = True
        else:
            # Fill the ring before the operator is asked for the button, so a
            # job that cannot be loaded fails before the laser is ever armed.
            # Only a print fires: a motion's or a hunt's feed refuses any
            # FIRE byte before the ring. The lens joins the pulse path first.
            if self._reset_at_motion:
                # A homing session's step settings, written only for a
                # motion it plays (_initialize).
                cnc.reset()
            cnc.set_motor_lock('0')
            ZAxis.enable()
            ZAxis.set_current(ZCur.HIGH)
            self._feeder = PulseFeeder(source, pulse_dev,
                                       fire_allowed=msg['action_type'] == 'print')
            self._feeder.start()
            try:
                self._feed_and_run(msg, source, lid_gated)
            finally:
                # On every way out, the cancel paths and an exception
                # included, the latch is locked and the session disarmed
                # first: a cancel that lands where no check of the job reads
                # it (the warm-up's last slice, a warm-up of 0) skips the
                # run and the job end's lock and disarm. Neither waits on
                # the feeder's join below. Each runs whatever the other did,
                # and neither hides an exception on its way out.
                self._safe_steps('job end', (
                    ('lock the laser latch', self._latch_lock),
                    ('disarm the cooling engine', lambda: cooling_svc.set_armed(False)),
                ))
                # A job longer than the ring leaves its feeder parked on a
                # full ring with the rest of the print in hand; left alive,
                # it would refill the ring the park clears, and the park
                # would play the print's path.
                self._stop_feeder()

        # Cool down for prints. A captured print never armed and never
        # moved: the park reports at once and there is nothing to cool.
        if msg['action_type'] == 'print':
            self._return_home(pulse_dev)
            if capture:
                logger.info('cool down skipped: the print was captured, not run')
            elif self._shutting_down:
                # The process is going down inside forgectrl's grace: the
                # engine's own end of session purges the enclosure.
                logger.info('cool down skipped: shutting down')
            else:
                logger.info('start cool down')
                cooling_svc.set_mode('cooldown')
                self._dwell('cool_down')
                logger.info('end cool-down temps: %s' % str(temp_sensor.all))

        # Config for idle
        logger.info('start idle')
        cnc.set_motor_lock('8')
        ZAxis.set_current(ZCur.LOW)
        # The hold currents are the header's, or the factory's where it gives
        # none, as the cleanup's: a job's normal end leaves no run current.
        header = self._motion_stats['header_data']
        self._config_from_pulse('idle', dict(header, XShc=header.get('XShc', X_HOLD_CURRENT),
                                             YShc=header.get('YShc', Y_HOLD_CURRENT)))
        self._run_currents = False
        cooling_svc.set_mode('idle')
        cooling_svc.clear_profile()
        cooling_svc.clear_limits()
        pos = cnc.position
        logger.info('end positions (%s, %s, %s)' % (pos.x.steps, pos.y.steps, pos.z.steps))

    def _action_stopping(self) -> bool:
        """The action is canceled, or the process is going down."""
        return self._running_action_cancelled or self._shutting_down

    def _hunt_gate(self, source) -> Union[bool, None]:
        """What a hunt may play, read from its whole stream before a byte
        of it reaches the ring: True when it moves X or Y (the hunt is then
        gated on the lid and the interlock loop, from now to its end, as a
        motion is), False when it moves the lens alone (not gated: the
        factory hunts with the lid open), None when it is refused: a FIRE
        byte anywhere in it, X or Y steps with the enclosure open, or a
        stop that came during the scan."""
        scan = source.scan(should_stop=self._action_stopping)
        if scan is None:
            logger.info('hunt: stopped while its stream was read')
            return None
        if scan.fire_at is not None:
            logger.error('refusing the hunt: laser fire at payload byte %d', scan.fire_at)
            return None
        if not scan.xy_steps:
            return False
        reason = self._enclosure_open(self._sw_thread.all_switches())
        if reason is not None:
            logger.warning('refusing the hunt: it moves X or Y (%d steps) and the %s',
                           scan.xy_steps, reason.replace(' opened', ' is open'))
            return None
        logger.info('hunt moves X or Y (%d steps): gated on the lid', scan.xy_steps)
        return True

    def motion(self, msg: dict) -> None:
        """A motion or print action, with the header capture's file written
        after the action's terminal event is queued: the daemon that waits
        for the file then knows the print is canceled on the wire, not only
        here, and can leave cloud mode without cutting the event off."""
        self._captured = None
        try:
            super().motion(msg)
        finally:
            self._fault_clear()
        # An action that raised gets its terminal event (':failed') from the
        # action thread after this returns: its capture waits for the
        # cleanup that follows that event.
        self._write_pending_capture()

    def _write_pending_capture(self) -> None:
        """Write the header capture a print left, once."""
        captured, self._captured = getattr(self, '_captured', None), None
        if captured is not None:
            self._write_capture(*captured)

    def _capture_header(self, path: str, msg: dict, limits: dict) -> None:
        """One pulse header for the setup record: every scalar tag
        the service sent, kept for the daemon (written by motion() once the
        print's cancel is queued) and logged as one tagged block. The
        request is one-shot: the setting that carried it is cleared here,
        so the next print runs."""
        header = self._motion_stats['header_data'] or {}
        tags = {str(k): v for k, v in header.items()
                if isinstance(v, (bool, int, float, str)) and not isinstance(v, bytes)}
        doc = {
            'captured': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
            'job_id': msg.get('id'),
            'tag_count': len(tags),
            'tags': tags,
            'limits': limits,
        }
        set_cfg('CAPTURE.HEADER_PATH', None)
        self._captured = (path, doc)
        logger.info('HEADER CAPTURE: %d tags of job %s; the print is canceled here',
                    len(tags), msg.get('id'))
        logger.info('HEADER CAPTURE tags: %s',
                    ' '.join('%s=%s' % kv for kv in sorted(tags.items())))

    @staticmethod
    def _write_capture(path: str, doc: dict) -> None:
        try:
            tmp = path + '.tmp'
            with open(tmp, 'w') as f:
                json.dump(doc, f, sort_keys=True)
            os.replace(tmp, path)
        except OSError as e:
            logger.error('HEADER CAPTURE: cannot write %s: %s', path, e)
            return
        logger.info('HEADER CAPTURE: %d tags of job %s -> %s', doc['tag_count'],
                    doc.get('job_id'), path)

    def _stop_feeder(self) -> None:
        """Stop and drop the pulse feeder, if one is alive. Safe to repeat.
        A feeder whose thread outlives the stop's join is kept: a write of
        its could still land, so the park refuses to run while it is held
        (_return_home), and the next stop tries it again. A shutdown waits
        a shorter time for the thread."""
        feeder, self._feeder = self._feeder, None
        if feeder is not None:
            if self._shutting_down:
                feeder.stop(SHUTDOWN_FEEDER_JOIN_S)
            else:
                feeder.stop()
            if getattr(feeder, 'alive', False):
                self._feeder = feeder

    def _feed_and_run(self, msg: dict, source, lid_gated: bool) -> None:
        """The job from its first byte in the ring to the end of its run.

        Runs with the feeder alive. The caller stops the feeder on every
        exit, so this body only has to leave the cancel flag set when the
        job is not to run.
        """
        if not self._feeder.wait_primed():
            logger.error('could not load the job into the ring: %s',
                         self._feeder.error)
            self._stop_feeder()
            self._running_action_cancelled = True
            return
        if self._feeder.finished:
            logger.info('job fits the ring: %d bytes enqueued',
                        self._feeder.written)
        else:
            logger.info('job is longer than the ring: %d bytes enqueued, '
                        'feeding the rest as it plays', self._feeder.written)
        if msg['action_type'] == 'print':
            send_wss_event(self._q_msg_tx, msg['id'], 'print:download:completed')
            # The cooling engine's verdict gates the armed window. An
            # absent engine (no verdict, or a stale one) blocks the print
            # outright: nothing would warm the loop or watch its limits. A
            # standing hold (the coolant under the floor, a hot loop) is
            # waited out before the button is asked for, once the armed
            # session is open and the engine is working on it; with none
            # standing the button is asked for at once.
            v0 = cooling_svc.verdict()
            if v0 is None:
                logger.error('no cooling verdict; the print cannot arm')
                self._running_action_cancelled = True
            elif self._ack_waits(v0):
                # Not asked for a press the print would then be canceled
                # after: a fault waits for its Acknowledge on the panel,
                # under the name ACK or under another verdict's.
                logger.error('a fault waits for its Acknowledge on the control panel; the print cannot arm')
                self._running_action_cancelled = True
            elif not self._stop_count_start():
                # The kernel's count of stop requests is taken as the arm
                # begins: a stop another writer makes from here on (in the
                # cooling hold, the button wait, the warm-up) is told from
                # the print's own at the run start's look. A count that
                # cannot be read: no arm, no unlock.
                self._running_action_cancelled = True
            else:
                # The armed session opens and a cooling hold is waited
                # out with the latch still locked. Only then is the latch
                # unlocked and the press asked for: the lock sets the
                # hardware's own button latch, and only a press taken
                # with the lock released clears it. The press is the
                # operator's last act before fire, and the engine's
                # acknowledgment of the armed window (the run airflow up)
                # is waited for after it. From the unlock to the
                # run, the lid, the interlock loop, a timeout or a cancel
                # locks the latch again, disarms and cancels the print. A
                # verdict that stops permitting fire locks it too: before
                # the press the verdict is waited out and the press asked
                # for again (_arm_for_the_press); after it, in the warm-up
                # or at the run's start, the print is canceled.
                self._ack_seen = False
                cooling_svc.set_armed(True)
                self._arm_for_the_press(msg)
            if not self._running_action_cancelled:
                send_wss_event(self._q_msg_tx, msg['id'], 'print:warmup:starting')

        # Configure for print, and wait for warm up
        if not self._running_action_cancelled:
            self._run_currents = True
            self._config_from_pulse('run', self._motion_stats['header_data'])
            cooling_svc.set_mode('run')
            if msg['action_type'] == 'print':
                self._dwell('warm_up')
                self._press_reaches_the_laser(msg)

        # Run motion job. Only a print pauses on the button (the factory's
        # print handler is the one that acts on the press); a motion or a
        # hunt runs straight through.
        if not self._running_action_cancelled:
            if msg['action_type'] == 'print':
                logger.info('start temps: %s' % str(temp_sensor.all))
                send_wss_event(self._q_msg_tx, msg['id'], 'print:running')
            if not self._feeder.finished:
                # End-of-data mid-run now means a starved ring, not a
                # finished job. A declaration that did not land is fatal:
                # the ring would read its first drained window as the
                # job's end and the service would be told it completed.
                try:
                    self._feeder.declare_live_feed()
                except OSError as e:
                    logger.error('cannot declare the live feed (%s); canceling '
                                 'the job before it starts', e)
                    self._running_action_cancelled = True
                    self._latch_lock()
                    cooling_svc.set_armed(False)
        if msg['action_type'] == 'print' and self._running_action_cancelled:
            # A print that does not reach its run says off, whatever its
            # lamp said (armed, after the press).
            self._lamp_show('off')
        if not self._running_action_cancelled:
            progress = None
            if msg['action_type'] == 'print':
                # Only a print is long enough to need a bar, and only a
                # print is what the factory reports; a motion or a hunt is
                # over before a first frame would land.
                progress = _JobProgress(self._q_msg_tx, msg['id'],
                                        'print:progress',
                                        self._feeder.job_total)
            aborted = self._run_loop(lid_gated=lid_gated,
                                     pausable=msg['action_type'] == 'print',
                                     progress=progress,
                                     lit=msg['action_type'] == 'print')
            if not aborted and not self._running_action_cancelled and not self._feeder.finished:
                # The kernel went idle with part of the job still in the
                # feeder's hands: a live feed the device did not take as
                # one, or a ring that drained ahead of the feed. Whatever
                # played, the job did not finish, and the service must
                # never be told it completed.
                logger.error('run ended with %d of %s bytes fed; the job did not finish',
                             self._feeder.written, self._feeder.job_total)
                self._running_action_cancelled = True
            # The run is over: the latch locked and the engine told before
            # anything that can take time (the step accounting's settle, up
            # to 60 s, and the feeder's stop): from here the engine's own
            # emission witness watches, and nothing armed waits on a loop
            # that does not beat.
            self._latch_lock()
            cooling_svc.set_armed(False)
            feeder = self._feeder
            if feeder.finished and not self._shutting_down:
                # The step totals are what the end position is checked
                # against, so let the accounting catch up before reading it.
                # A shutdown does not wait for it: the totals are for the log.
                feeder.settle()
            # The job's feed is over. The park that may follow writes its own
            # small program and must not inherit this one's state; a feeder
            # whose thread outlived its stop stays held, and refuses the park.
            self._stop_feeder()
            self._motion_stats['size'] = feeder.written
            self._motion_stats['stats'] = feeder.stats
            self._motion_stats['run_time'] = motion_run_time(
                self._motion_stats, feeder.written)
            # What the service's compression actually bought, per job. This
            # is the number the memory guards are sized against, so it is
            # worth having in the log rather than inferred from a capture.
            if source.body_size:
                logger.info('pulse data: %d bytes of body, %d bytes of program (%.1f:1)',
                            source.body_size, feeder.written,
                            feeder.written / source.body_size)
            pos = cnc.position
            expected = self._motion_stats['stats'] or {}
            logger.info('end positions (actual/expected): X (%s/%s), Y (%s/%s), Z (%s/%s)' % (
                pos.x.steps, expected.get('XEND'),
                pos.y.steps, expected.get('YEND'),
                pos.z.steps, expected.get('ZEND'),
            ))
            logger.info('motion bytes actual:%s, expected: %s' %
                        (pos.bytes.processed, self._motion_stats['size']))
            if msg['action_type'] == 'print':
                logger.info('end print temps: %s' % str(temp_sensor.all))

    def _return_home(self, pulse_dev) -> None:
        # The park is the response to an abort as much as to a finished
        # print, so it runs regardless of the cancel flag and regardless
        # of the lid: the factory parks with the lid open, and the service
        # dead-reckons from this move. Success is reported only if the
        # park ran to completion (a kernel fault is the one thing that
        # ends it early).
        logger.info('start return home')
        if self._shutting_down:
            # The process is going down: no new motion. No success is
            # reported; the service re-hunts on the next session.
            logger.warning('return home skipped: shutting down')
            return
        if self._ended_outside:
            # The run ended on a stop this client did not make (an engine
            # fail tier, a supervisor, an underrun, a kernel fault): no new
            # motion follows it, and the counters a park is computed from
            # are not to be trusted after some of them. No success is
            # reported; the service hunts for the head again.
            logger.warning('return home skipped: the run was stopped from outside')
            return
        state = cnc.state
        if state is not MachineState.IDLE:
            # A fault, a disable, an underrun, or a run still playing: the
            # kernel refuses a run, the position is not to be trusted, or
            # the ring is not this park's to clear. A stop is written (it
            # acknowledges an underrun and is refused in a fault). No
            # success is reported; the service hunts for the head again.
            logger.error('return home: the kernel reads %s, not idle; not parking',
                         state.name.lower())
            self._stop_quietly('return home')
            return
        if self._feeder is not None:
            # Never with a feeder alive: it would refill the ring behind the
            # clear below, and the park would play the print's path. No
            # success is reported; the service re-hunts.
            logger.error('return home: the pulse feeder is still running; '
                         'stopping it and not parking')
            self._stop_feeder()
            return
        pos = cnc.position
        # The ring still holds whatever the job did not play: the rest of a
        # print aborted mid-run, or the whole print after a cancel at the
        # button wait. A run would play that first - the head walking the
        # job's path with the beam locked off - and only then the park.
        # Drop it (data and byte counters; the position counters are what
        # the park is computed from and stay), as the factory does before
        # its return home.
        try:
            cnc.clear_pulse_and_byte()
        except OSError as e:
            # Refused while the kernel still runs: never park on top of an
            # uncleared ring. No success is reported; the service re-hunts.
            logger.error('return home: ring not cleared (%s); not parking', e)
            return
        if pos.x.steps == 0 and pos.y.steps == 0:
            logger.info('return home: already at the job start')
            send_wss_event(self._q_msg_tx, self.running_action_id, 'print:return_to_home:succeeded')
            return
        try:
            cnc.set_step_freq(PARK_STEP_FREQ)
        except OSError as e:
            # The kernel refuses it only under a run. No success is
            # reported; the service re-hunts.
            logger.error('return home: the park tick not set (%s); not parking', e)
            return
        generate_linear_puls(pos.x.steps * -1, pos.y.steps * -1, pulse_dev)
        # The park is the print's last leg and reports under the print, as
        # the factory reports it. Its whole program is in the ring before it
        # runs, so what the kernel counts as enqueued is the program itself
        # and is a denominator that stands still.
        try:
            park_total = cnc.position.bytes.total
        except (OSError, ValueError):
            park_total = None
        if self._run_loop(park=True,
                          progress=_JobProgress(self._q_msg_tx,
                                                self.running_action_id,
                                                'print:progress', park_total)):
            logger.warning('return home interrupted; not reporting success')
            return
        logger.info('return home complete')
        send_wss_event(self._q_msg_tx, self.running_action_id, 'print:return_to_home:succeeded')

    def _dwell(self, phase: str) -> float:
        """Hold before a print's first fire, or after its last.

        ``phase`` is 'warm_up' or 'cool_down'. Returns the seconds waited, so
        a caller can log what a job actually spent. Configurable to zero for
        anyone who wants the machine to skip it, which is how it shipped
        before the factory's own timings were measured.

        The wait is taken in short slices. The warm-up sits between the
        button and the run with the armed session open and the latch
        unlocked, so it samples the lid, the interlock loop, a service
        cancel and the cooling verdict between slices and ends the job on
        any of them the way the waits around it do: latch locked,
        disarmed, canceled. The lid and the loop are read as levels and as
        the openings the switch thread counted since the press: a lid that
        opened and closed again inside one slice set the hardware's button
        latch, and the job does not start on it. The verdict must permit
        fire and carry the engine's acknowledgment of the armed window
        (armed): the first fire waits for it. The cool-down follows a
        finished job and is not supervised; a shutdown ends it at its next
        slice.
        """
        keys = {'warm_up': ('MOTION.WARM_UP_DELAY', WARM_UP_DEFAULT_S),
                'cool_down': ('MOTION.COOL_DOWN_DELAY', COOL_DOWN_DEFAULT_S)}
        key, default = keys[phase]
        setting = get_cfg(key)
        try:
            seconds = default if setting is None else float(setting)
        except (TypeError, ValueError):
            logger.warning('%s is not a number (%r); holding %.1f s',
                           key, setting, default)
            seconds = default
        if seconds <= 0:
            # Worth a line rather than silence: a config that carries a zero
            # skips a period the service assumes was taken, and the log is
            # where that shows.
            logger.info('%s: skipped (%s = %r)', phase.replace('_', ' '),
                        key, setting)
            return 0.0
        logger.info('%s: holding %.1f s', phase.replace('_', ' '), seconds)
        remaining = seconds
        while remaining > 0:
            self._liveness()
            if phase == 'warm_up':
                abort = None
                if self._running_action_cancelled:
                    abort = 'canceled'
                else:
                    abort = self._enclosure_open(self._sw_thread.all_switches())
                    if abort is None and self._take_enclosure_edge():
                        abort = 'lid opened'    # opened and closed again between two reads
                if abort is None:
                    # The latch is unlocked here, the press taken: a verdict
                    # that stops permitting fire, or withdraws the armed
                    # window's acknowledgment, ends the job as the lid does.
                    why = self._first_fire_refusal(cooling_svc.verdict())
                    if why is not None:
                        abort = 'ended by the cooling verdict (%s)' % why
                if abort is not None:
                    logger.warning('warm up %s - the job does not start', abort)
                    self._latch_lock()
                    cooling_svc.set_armed(False)
                    self._running_action_cancelled = True
                    self._lamp_show('off')
                    return seconds - remaining
            elif self._shutting_down:
                # The process is going down: the rest of the cool-down is
                # the engine's own end of session.
                logger.info('cool down ended early: shutting down')
                return seconds - remaining
            piece = min(DWELL_SLICE_S, remaining)
            sleep(piece)
            remaining -= piece
        return seconds

    @staticmethod
    def _log_header_gaps(header: dict) -> list:
        """Name what the job asked for that this machine does not act on.

        The factory takes a whole operating envelope from the pulse header;
        this client applies the motion keys and the three run fan duties. A
        header key with no applier is a decision, and it should be a recorded
        one rather than pass unremarked.
        Returns the unhandled keys, sorted.
        """
        applied = {k for k, s in MACHINE_SETTINGS.items()
                   if s.idle or s.run}
        known = applied.union(HEADER_CHECKED_KEYS, LIFECYCLE_KEYS, LIMIT_TAGS, INERT_LIMIT_TAGS)
        logger.info('job lifecycle keys: %s',
                    ' '.join('%s=%s' % (k, header.get(k, '-')) for k in LIFECYCLE_KEYS))
        unhandled = sorted(k for k in header if k not in known)
        declared = [k for k in unhandled if k in DECLARED_IGNORED]
        gaps = [k for k in unhandled if k not in DECLARED_IGNORED]
        if unhandled:
            logger.info('%d of %d header keys have no applier here '
                        '(%d declared ignored, %d undecided)',
                        len(unhandled), len(header), len(declared), len(gaps))
            # Every job is then its own capture of what the service sends and
            # this machine ignores, which is what the disposition work needs.
            if gaps:
                logger.debug('header keys with no applier: %s',
                             ' '.join('%s=%s' % (k, header[k]) for k in gaps))
            if declared:
                logger.debug('header keys declared ignored: %s',
                             ' '.join('%s=%s' % (k, header[k]) for k in declared))
        return gaps

    def _retrace(self, backtrack: int, overlap: int) -> tuple:
        """Walk back over ground the job already cut, with the laser off, and
        size the lead of the resume that follows.

        Called with the machine stopped and idle, by the button pause and by
        the holds alike. Returns ``(ok, lead)``: ``ok`` is False only if the
        kernel faulted; ``lead`` is the resume's laser-off lead in bytes, or
        None when no safe lead exists, and the caller then cancels the job
        here, at the pause.

        The lead must outlast the resume's acceleration at the step rate and
        the ramp in force, with one ramp interval to spare (resume_lead_min,
        in ticks): a shorter one puts the job's FIRE bytes on the path below
        the commanded speed. The kernel counts the lead in bytes, and a
        power byte plays in the same tick as the step byte after it, so the
        lead holds that many ticks of step bytes (_lead_bytes). It must not
        pass what was retraced either: the beam would come back on past the
        pause point and leave the cut unburned there. The one exception is a
        pause inside an earlier resume's lead, whose ground up to that lead's
        end was cut before the earlier pause: the beam stays off up to there
        (the run's _dark_to), and that ground is not cut a second time. So
        the retrace is
        sized to hold that lead and the overlap, the lead is what was
        retraced less the overlap, lengthened to what the window the resume
        plays needs where it falls short. Every byte of the overlap plays
        at the power its own place in the job sets: where the overlap holds
        a power byte, the lead holds the last power byte before the beam
        comes back on (_power_from). A window that needs more than was
        retraced, or a lead that does not reach that power byte, gets one
        more backward run, for the shortfall and the overlap and back to
        that power byte (never further back than POWER_REACH_MAX behind
        where the first run ended: a power byte further back leaves no safe
        lead, and no extra run is asked for), with the point the beam comes
        back on by left where it was; still short, refused, or longer than
        the history, it leaves no safe lead. A history shorter than the lead or a refused backtrack
        gets one more read of the history and one more ask; a second, or a
        step rate or ramp that cannot be read, leaves no safe lead. So does
        a backward run that ended short of what it asked for (a stop another
        writer made under it) or whose end, or whose start, cannot be read:
        the lead would be sized for ground the run did not cover
        (_short_backward_run). The lid and the interlock loop are watched
        under every backward run, as under the run: an opening stops the
        motion, cancels the job and leaves no lead (_wait_backward_run).
        """
        try:
            step_freq, ramp_rate = cnc.step_freq, cnc.ramp_rate
        except (OSError, ValueError) as e:
            logger.error('the step rate or the ramp cannot be read (%s); no resume '
                         'can be sized', e)
            return True, None
        lead_min = resume_lead_min(step_freq, ramp_rate)
        if lead_min is None:
            logger.error('no ramp reaches the step rate (%d Hz at %d Hz/s); no resume '
                         'can be sized', step_freq, ramp_rate)
            return True, None
        stop_at = self._played()
        if stop_at is None:
            # Where the job stopped cannot be read: no backward run could be
            # confirmed whole (_short_backward_run), so none is asked for.
            logger.error('the play position cannot be read; the job cannot resume')
            return True, None
        want = backtrack
        for _ in range(2):
            try:
                budget = max(0, cnc.max_backtrack)
            except (OSError, ValueError):
                # No readback: no bound but the waypoint counter's, so the
                # ask grows to what the lead needs, and the kernel refuses
                # it if the history is short.
                budget = RESUME_STEPS_MAX
            retraced = min(want, budget)
            # The resume plays from about stop_at - retraced (the backward
            # run's deceleration adds a tail, sized again below once the
            # run has ended): size the retrace to hold the lead that window
            # needs, with the overlap.
            for _ in range(3):
                need = self._lead_bytes(stop_at - retraced, lead_min)
                if need + overlap <= retraced or retraced >= budget:
                    break
                retraced = min(need + overlap, budget)
            if retraced < need:
                # A failed head sync reads as no history: read it once more.
                logger.warning('the ring holds %d bytes of history and a resume at %d Hz '
                               'needs a %d-byte lead', retraced, step_freq, need)
                continue
            if retraced < want:
                logger.info('retracing %d bytes of the %d asked for; that is what '
                            'the ring still holds', retraced, want)
            if self._stopped_since_the_pass('a backward run'):
                return True, None
            try:
                cnc.resume(-retraced)
            except OSError as e:
                logger.warning('backtrack of %d bytes refused (%s)', retraced, e)
                continue
            idle = self._wait_backward_run()
            if idle is None:
                return True, None
            if not idle:
                return False, None
            # The window the resume really plays starts where the backward
            # run's deceleration ended. The beam comes back on no later than
            # where a lead of everything retraced from there would end.
            played = self._played()
            if self._short_backward_run(played, stop_at - retraced):
                return True, None
            need = self._lead_bytes(played, lead_min)
            room = retraced
            start = played
            # Where the lead must start for the overlap to play at its own
            # power (_power_from); a point behind where this run ended takes
            # one more backward run.
            power_from = self._power_from(
                start, start + self._beam_lead(start, room, need, overlap), stop_at)
            if start - power_from > POWER_REACH_MAX:
                logger.error('the overlap holds a power byte, and the last one before it is '
                             '%d bytes behind the lead, past the %d a backward run may reach; '
                             'the job cannot resume', start - power_from, POWER_REACH_MAX)
                return True, None
            if need > room or power_from < start:
                # The window needs more than was retraced, or the lead holds
                # no power byte to set the overlap's power: one more backward
                # run, dark as every backward run is, for the shortfall and
                # the overlap, and back to that power byte. The point the
                # beam comes back on by stays where it was, and the window
                # is sized again from where this run ended.
                extra = max(need - room + overlap if need > room else 0, start - power_from)
                try:
                    history = max(0, cnc.max_backtrack)
                except (OSError, ValueError):
                    history = RESUME_STEPS_MAX
                if extra <= history:
                    if need > room:
                        logger.info('the resume needs a %d-byte lead and %d were retraced; '
                                    'retracing %d more', need, room, extra)
                    else:
                        logger.info('the overlap holds a power byte, and the last one '
                                    'before it is %d bytes behind the lead; retracing '
                                    '%d more', start - power_from, extra)
                    if self._stopped_since_the_pass('a backward run'):
                        return True, None
                    try:
                        cnc.resume(-extra)
                    except OSError as e:
                        logger.warning('backtrack of %d bytes refused (%s)', extra, e)
                    else:
                        idle = self._wait_backward_run()
                        if idle is None:
                            return True, None
                        if not idle:
                            return False, None
                        further = self._played()
                        if self._short_backward_run(further, played - extra):
                            return True, None
                        room += played - further
                        need = self._lead_bytes(further, lead_min)
                        start = further
            if need > room:
                logger.error('the resume needs a %d-byte lead and %d were retraced; '
                             'the job cannot resume', need, room)
                return True, None
            lead = self._beam_lead(start, room, need, overlap)
            if lead > max(room - overlap, need):
                logger.info('the pause landed inside the last resume\'s laser-off lead; '
                            'the lead runs %d bytes, to where that one ended', lead)
            if self._power_from(start, start + lead, stop_at) < start:
                logger.error('the overlap holds a power byte, and the lead does not reach '
                             'the last one before it; the job cannot resume')
                return True, None
            self._resume_from = start
            return True, lead
        logger.error('no backtrack the resume could lead out of was run; the job '
                     'cannot resume')
        return True, None

    def _played(self):
        """The payload offset the engine plays next, or None unread. The
        engine's byte counter is 32 bits wide and wraps past 4 GiB of
        payload; it is unwrapped against the feeder's count of what the
        ring took, which stays within one ring of it (behind it by up to a
        chunk the ring has taken and the feeder has yet to count)."""
        try:
            played = cnc.position.bytes.processed
        except (OSError, ValueError, AttributeError):
            return None
        counted = getattr(self._feeder, 'indexed', 0)
        if counted:
            behind = (counted - played) & 0xFFFFFFFF
            if behind >= 1 << 31:
                behind -= 1 << 32
            played = counted - behind
        return played

    def _short_backward_run(self, ended, bound) -> bool:
        """Whether a backward run failed to retrace what it asked for: it
        ended short of ``bound`` (the payload offset its waypoint is at; a
        whole run ends there or past it, by its deceleration), or where it
        ended cannot be read. A run ended short was stopped by another
        writer (an init script's stop, which locks the latch too): the job
        does not resume, is not unlocked for a press, and no park follows
        it, as after any stop this client did not make. True when the
        retrace failed: the caller cancels the job there."""
        if ended is None:
            logger.error('where the backward run ended cannot be read; the job cannot resume')
            return True
        if ended > bound:
            logger.error('the backward run ended %d bytes short of its waypoint: it was '
                         'stopped from outside, and the job cannot resume', ended - bound)
            self._ended_outside = True
            return True
        return False

    def _beam_lead(self, start, room, need, overlap) -> int:
        """The resume's laser-off lead from ``start``, in bytes: what was
        retraced (``room``) less the overlap, lengthened to what the window
        needs (``need``). A pause that landed inside an earlier resume's
        laser-off lead: the ground up to where that lead ended was cut
        before the earlier pause, so the beam stays off up to there again
        rather than cut it a second time. The lead may then pass the point
        this pause stopped at; all of that ground is cut already."""
        lead = max(room - overlap, need)
        dark_to = getattr(self, '_dark_to', None)
        if dark_to is not None and dark_to - start > lead:
            lead = dark_to - start
        return lead

    def _power_from(self, start, beam_on, stop_at):
        """Where a resume's lead must start, as a payload offset, for every
        byte of the overlap (``beam_on`` up to ``stop_at``, where the job
        stopped) to play at the power its own place in the job sets:
        ``start`` itself when the lead from there does.

        A backward run applies no power byte and a resume keeps the duty in
        force, so the resume starts at the duty the job stopped at; the
        lead plays its power bytes forward, dark. So the overlap plays at
        its own power when the lead holds a power byte (the last one before
        ``beam_on`` is then the last the lead applies), or when the overlap
        holds none (the duty the job stopped at is the one set before
        ``beam_on``). Otherwise the bytes of the overlap before its first
        power byte would play at the power the job stopped at, and the lead
        must start at or before the last power byte before ``beam_on``. With
        no feeder there is no record of the stream, and ``start`` stands."""
        feeder = self._feeder
        if feeder is None or beam_on >= stop_at:
            return start
        if not feeder.power_may_lie_in(beam_on, stop_at):
            return start
        at = feeder.power_before(beam_on)
        if at is None or at >= start:
            return start
        return at

    def _lead_bytes(self, start, ticks: int) -> int:
        """Payload bytes a laser-off lead from offset ``start`` must count to
        last ``ticks`` ticks: from the feeder's count of the job's power
        bytes; with no count for the window, twice the ticks. The engine
        plays at most two bytes in one tick (a power byte with the byte
        after it, or two power bytes, the second dropped), so twice the
        ticks lasts at least that many ticks whatever the stream."""
        feeder = self._feeder
        if feeder is not None and start is not None:
            length = feeder.lead_bytes(start, ticks)
            if length is not None:
                return length
        return 2 * ticks

    def _resume_retraced(self, lead: int) -> bool:
        """Pick the program back up after a retraced hold, with the laser
        off for the ``lead`` _retrace sized. False when the resume is not
        made (a stop that came since the pass read its state) or is
        refused: the caller cancels."""
        if self._stopped_since_the_pass('the resume'):
            return False
        logger.info('resuming (laser lead %d bytes)', lead)
        try:
            cnc.resume(lead)
        except OSError as e:
            logger.error('resume refused (%s); canceling', e)
            return False
        # Where this lead ends: a pause that lands before it keeps the beam
        # off up to here (_retrace).
        start = getattr(self, '_resume_from', None)
        if start is not None:
            self._dark_to = start + lead
        self._resume_from = None
        return True

    def _witness_reset(self) -> None:
        self._witness_next = 0.0
        self._witness_quiet_from = 0.0
        self._witness_blind = 0

    def _liveness(self, state=None) -> None:
        """Every pass of a loop that runs while a print is armed: the
        heartbeat the cooling reporter needs (a loop that hangs goes silent
        to the engine, whose hang dead-man then stops the kernel and locks
        the latch), and, while armed, the client's emission witness.
        ``state`` is the kernel's state when the pass has read it."""
        cooling_svc.tick()
        if cooling_svc.armed:
            self._emission_witness(state)

    def _emission_witness(self, state=None) -> None:
        """The kernel's count of the laser's gated output, read once a second
        while the kernel is not running and WITNESS_HOLDOFF_S past the last
        time it was seen running: a count above 0 there is energy no run
        commanded (the engine's own witness is blind to it while this print
        reports armed). The latch is locked, a stop written and the print
        canceled, with no unlock, resume or park after it. A count that
        cannot be read WITNESS_BLIND_MAX times in a row is met the same
        way."""
        if not hasattr(self, '_witness_next'):
            self._witness_reset()
        now = monotonic()
        if state is MachineState.RUNNING:
            self._witness_quiet_from = now + WITNESS_HOLDOFF_S
            return
        if now < self._witness_next:
            return
        self._witness_next = now + WITNESS_PERIOD_S
        if state is None and cnc.state is MachineState.RUNNING:
            self._witness_quiet_from = now + WITNESS_HOLDOFF_S
            return
        if now < self._witness_quiet_from:
            return
        try:
            count = cnc.laser_on_sampled
        except (OSError, ValueError) as e:
            self._witness_blind += 1
            if self._witness_blind == 1:
                logger.warning('the emission witness cannot read the laser count (%s)', e)
            if self._witness_blind < WITNESS_BLIND_MAX:
                return
            why = 'the laser count cannot be read'
        else:
            self._witness_blind = 0
            if count <= 0:
                return
            why = 'laser emission sensed with no run playing (count %d)' % count
        if self._running_action_cancelled:
            return
        logger.error('%s - locking the laser, stopping, canceling the print', why)
        self._latch_lock()
        self._own_stop('the emission witness')
        self._running_action_cancelled = True
        self._ended_outside = True

    def _stop_count_start(self) -> bool:
        """The kernel's count of stop requests, read as a print's arm
        begins (a print makes no stop of its own between the arm and its
        run): from here on a request this client did not make (an init
        script's stop, the cooling engine's, the supervisor's) is told from
        its own (_own_stop) at every look before an unlock or a start of
        motion (_stopped_since_the_pass). False when the count cannot be
        read: the print does not arm."""
        try:
            self._stop_count = cnc.stop_requests
        except (OSError, ValueError) as e:
            logger.error("the kernel's count of stop requests cannot be read (%s); "
                         'the print does not arm', e)
            self._stop_count = None
            return False
        return True

    def _stop_count_moved(self) -> bool:
        """Whether a stop request this client did not make has landed since
        the arm (or the count cannot be read): never for a run that took no
        count."""
        expected = getattr(self, '_stop_count', None)
        if expected is None:
            return False
        try:
            now = cnc.stop_requests
        except (OSError, ValueError) as e:
            logger.error("the kernel's count of stop requests cannot be read (%s)", e)
            return True
        return now != expected

    def _own_stop(self, what: str = None) -> bool:
        """A stop of this client's own, counted as its own: the count is read
        after the write. The kernel counts the client's request once, taken
        or refused (a command is one write, cnc._command), so the count may
        have moved by one at most since the
        count the client holds: a count that moved by more holds another
        writer's request too (before the write or inside it), and is kept as
        moved, for the next look to cancel on. A write that never reaches the
        kernel ends the run: without ``what`` by its raise, and the two
        callers with ``what`` (a fail tier, the emission witness) end it
        themselves. With ``what`` a refusal
        (EPERM in a fault) is logged under that name, never raised; without
        it, it is raised as cnc.stop raises it. True when the write took."""
        expected = getattr(self, '_stop_count', None)
        try:
            if what is None:
                cnc.stop()
                return True
            return self._stop_quietly(what)
        finally:
            if expected is not None:
                try:
                    now = cnc.stop_requests
                except (OSError, ValueError):
                    now = None      # left as it was: the next look reads it and cancels
                if now is not None and (now - expected) % (1 << 32) <= 1:
                    self._stop_count = now

    def _stopped_since_the_pass(self, what: str) -> bool:
        """The last look before a write that starts motion or unlocks the
        latch inside a run: the run start, a backward run, a resume, an
        unlock. A pass reads the shutdown, the cancel and the verdict once,
        at its top; a pause or a hold then stops, waits for the ramp,
        retraces and unlocks in one piece, and a stop that lands inside
        that piece, or before the run start (the
        stop signal's handler, a service cancel, the engine's FIRE or
        CRASH) must not be followed by motion or by an unlock. True when
        one has landed: the caller writes nothing, and the run ends as an
        abort at once or at its next pass (a lit run locks the latch as
        it ends). For the engine's fail tiers the fault is reported and
        the run canceled and marked as stopped from outside here, so no
        park follows. What is left is a stop that lands between this look
        and the write after it."""
        if self._shutting_down or self._running_action_cancelled:
            logger.warning('%s not written: the %s', what,
                           'process is going down' if self._shutting_down
                           else 'action was canceled')
            return True
        v = cooling_svc.verdict() if cooling_svc.armed else None
        if v and v.get('verdict') in ENGINE_STOP_VERDICTS:
            logger.error('%s not written: cooling verdict %s, the engine stopped the job',
                         what, v.get('verdict'))
            self._fault_report(v)
            self._running_action_cancelled = True
            self._ended_outside = True
            return True
        # The kernel's count of stop requests: one this client did not make
        # since the run's start (an init script's stop, which locks the
        # latch too, the cooling engine's, the supervisor's), wherever it
        # landed (the backward run's tail, a stop ramp, an idle gap), ends
        # the print here: no unlock, no motion, no park.
        if self._stop_count_moved():
            logger.error('%s not written: the machine was stopped by another writer; '
                         'the print is canceled', what)
            self._running_action_cancelled = True
            self._ended_outside = True
            return True
        return False

    def _unlock_in_run(self) -> bool:
        """The latch unlocked inside a run, for the press that resumes it,
        unless a stop has landed since the pass read its state."""
        if self._stopped_since_the_pass('the latch unlock'):
            return False
        return self._latch_unlock()

    @staticmethod
    def _stop_quietly(what: str) -> bool:
        """A stop written where the kernel may refuse it (it answers EPERM
        in a fault) or may already be idle: a refusal is logged, never
        raised. True when the write took."""
        try:
            cnc.stop()
        except OSError as e:
            logger.warning('%s: the kernel refused the stop (%s)', what, e)
            return False
        return True

    def _wait_backward_run(self, timeout_s: float = 10.0):
        """A retrace's backward run played out, watched as the run loop
        watches a run: True once the kernel reports idle, False on a fault
        or the timeout, and None when the lid or the interlock loop opened
        under it or as it ended (a run gated on them, _retrace_lid_gated).
        Then the job is ended as the run loop's own reaction ends it: the
        latch locked, the stop written under a run still playing, the job
        canceled; the caller ends the retrace with no resume."""
        deadline = monotonic() + timeout_s
        while monotonic() < deadline:
            state = cnc.state
            cooling_svc.tick()
            if state is MachineState.IDLE:
                # Read once more at the run's end: an opening as the run
                # ends is taken here, before anything follows the run.
                enclosure = self._retrace_enclosure()
                if enclosure is not None:
                    logger.warning('%s as the retrace\'s backward run ended', enclosure)
                    self._running_action_cancelled = True
                    self._latch_lock()
                    return None
                return True
            if state is not MachineState.RUNNING:
                return False
            enclosure = self._retrace_enclosure()
            if enclosure is not None:
                logger.warning('%s during the retrace; stopping motion', enclosure)
                self._running_action_cancelled = True
                self._latch_lock()
                self._own_stop()
                self._wait_kernel_idle()
                return None
            sleep(.01)
        return False

    def _retrace_enclosure(self):
        """'lid opened' / 'interlock opened' when the enclosure is open, or
        has opened since the last take, under a retrace the lid gates
        (_retrace_lid_gated); else None. The opening is taken before the
        level is read, as the run loop takes it."""
        if not self._retrace_lid_gated:
            return None
        edge = self._take_enclosure_edge()
        enclosure = self._enclosure_open(self._sw_thread.all_switches())
        if enclosure is None and edge:
            enclosure = 'lid opened'    # opened and closed again between two reads
        return enclosure

    def _wait_kernel_idle(self, timeout_s: float = 10.0) -> bool:
        """After a stop or a backtrack: True once the kernel reports idle
        (the controlled decel has played out), False on timeout/fault."""
        deadline = monotonic() + timeout_s
        while monotonic() < deadline:
            state = cnc.state
            cooling_svc.tick()
            if state is MachineState.IDLE:
                return True
            if state is not MachineState.RUNNING:
                return False
            sleep(.01)
        return False

    @_locks_and_stops_on_raise
    def _run_loop(self, park: bool = False, lid_gated: bool = True,
                  pausable: bool = False, progress: '_JobProgress' = None,
                  lit: bool = False) -> bool:
        """Play the loaded program. Returns True if the run was aborted
        (stopped before the program's end), False if it ran to completion.

        ``lit`` is a print's: the run may fire. The latch was unlocked
        before the button wait and the press taken with it unlocked
        (_feed_and_run); the run starts only with that press still good
        (no lock since) and a verdict that permits fire, and is canceled
        with the latch locked otherwise. Every lock sets the hardware's own
        button latch, which only a press taken with the lock released
        clears, so every lit resume after a lock is: unlock, the button
        breathing, a new press. The latch is locked again when the run
        ends. A motion, a hunt or a park never unlocks.

        Reactions during the run - the factory's, both modes alike:
          - lid or interlock loop opens: controlled stop, job canceled
            (a print then parks; the park itself ignores the lid);
          - service cancel: the same stop;
          - cooling verdict pulled: latch relocked, the same stop; once
            the verdict permits fire again the latch is unlocked and the
            job waits for a press, as a print paused on the button does;
          - button press (prints only): pause - the latch locked, stop,
            backtrack cloud_pause_backtrack_ticks with the laser off, the
            latch unlocked, hold; the next press resumes - forward, with
            the laser re-enabled cloud_pause_backtrack_ticks minus
            cloud_resume_lead_ticks short of the pause point, so the beam
            returns over ground the job already cut. The resume's lead
            clears its acceleration with one ramp interval to spare
            (_retrace): the backtrack is lengthened to cover that where it
            falls short, and a pause in a program's first moments, whose
            history is shorter than that, cancels the job there. Lid/interlock/cancel while
            paused cancel the job from where it stands. A pause, or a
            re-armed hold, that waits for its press past laser_disarm_s is
            locked and disarmed and stays paused: the first press re-arms
            it, the second resumes.
          - a print's latch is locked before the stop of a service cancel,
            the lid, the interlock loop, a shutdown, a feed failure, a feed
            stall's hold and the stall that cancels (a verdict hold and a
            button pause lock it themselves): the kernel parks FIRE as each
            stop's deceleration starts, and the latch is a second gate over
            it; a feed-stall hold that recovers resumes lit on a new press.
          - a live feed that stops making progress for feed_stall_s while
            the ring has room for it, the job not held on the verdict: the
            same stop and retrace, held until the feed moves again, and
            canceled rather than left standing if it does not. A dry ring
            is an underrun and a scrapped job; this is the same job with
            a hidden seam.
        The switch thread wakes this loop on every edge, so a reaction
        lands within milliseconds; the level read each pass is the
        backstop for an edge the thread missed.

        ``progress``, when a caller supplies one, reports the run to the
        service: once as it starts, at every pause, resume and hold, once
        more when it ends, and on its own interval in between.
        """
        _ring_room_reset()
        # A retrace's backward runs are watched for the lid and the loop as
        # this run is (_wait_backward_run).
        self._retrace_lid_gated = lid_gated and not park
        # No resume's laser-off lead is owed yet (_retrace).
        self._dark_to = None
        self._resume_from = None
        logger.info('starting run')
        logger.info('current state: %s' % cnc.state)
        # The pause keys are read before anything starts: a read that fails
        # ends the action with the kernel never asked to run.
        backtrack, lead = self._pause_ticks()
        # The factory's two constants say one thing: come back on this many
        # ticks before the point the pause stopped at. Keeping the overlap
        # rather than the lead is what lets a short retrace stay correct - a
        # lead longer than the ground retraced would put the beam back on
        # past the pause point, leaving the cut unburned there. _retrace
        # sizes each resume's lead from it.
        overlap = max(0, backtrack - lead)
        if lit:
            # The last look before fire: the press taken with the latch
            # unlocked and nothing locked since, a verdict that permits the
            # first fire now (fire_ok and the armed window acknowledged),
            # and the hardware's button latch cleared by that press (a lid
            # that opened and closed after it set the latch again, and so
            # does a lock no flag here recorded). Otherwise the run does not
            # start. The caller has asked for a new press when only the
            # button latch stood in the way (_press_reaches_the_laser). The
            # lid and the interlock loop are read here too, as levels and as
            # the openings counted since the press: with no warm-up between
            # the press and the run, nothing else has read them.
            why = self._first_fire_refusal(cooling_svc.verdict())
            enclosure = None
            if lid_gated:
                edge = self._take_enclosure_edge()
                enclosure = self._enclosure_open(self._sw_thread.all_switches())
                if enclosure is None and edge:
                    enclosure = 'lid opened'    # opened and closed again since the press
            if (not self._press_live or why is not None or enclosure is not None
                    or not self._button_latch_clear('the run')):
                logger.error('the run does not start: %s - relocking the laser',
                             'no press was taken with the laser unlocked' if not self._press_live
                             else 'the cooling verdict does not permit fire (%s)' % why if why
                             else enclosure if enclosure
                             else "the press did not clear the laser's button latch")
                self._latch_lock()
                cooling_svc.set_armed(False)
                self._running_action_cancelled = True
                self._lamp_show('off')
                return True
        else:
            # A run that never fires starts locked, whatever lock state it
            # met: the lock costs nothing a motion, a hunt or a park needs.
            self._latch_lock()
            # The openings counted before the run are no part of it. A lit
            # run's were forgotten at its press, and one since then is the
            # run's to take on its first pass.
            self._forget_enclosure_edges()
        moving = 'armed' if lit else 'white'
        self._lamp_show(moving)
        self._button_edges = 0
        self._run_wake.clear()
        if park and self._shutting_down:
            # The shutdown came while the park was being written: its stop
            # found the kernel idle, and a run asked for now would play the
            # whole park after it. No run; the stop is written again for a
            # kernel anything else started.
            logger.warning('return home: shutting down; the park does not run')
            self._stop_quietly('return home')
            return True
        if lit and getattr(self, '_stop_count', None) is None:
            # A lit run holds the count its arm took (_stop_count_start);
            # with none, the run does not start.
            logger.error("a print's run with no count of stop requests from its arm; "
                         'the print does not start')
            self._latch_lock()
            cooling_svc.set_armed(False)
            self._running_action_cancelled = True
            self._lamp_show('off')
            return True
        if not park and self._stopped_since_the_pass('the run'):
            # The last look before the run start: a stop that landed since
            # the checks above (the stop signal's handler, a cancel, the
            # engine's FIRE or CRASH) starts nothing. The latch is locked
            # here, as the run's end would lock it.
            self._latch_lock()
            if lit:
                cooling_svc.set_armed(False)
            self._running_action_cancelled = True
            self._lamp_show('off')
            return True
        cnc.run()
        # Wait for state transition
        wait_time = 20
        while cnc.state is not MachineState.RUNNING and wait_time != 0:
            wait_time = wait_time - 1
            sleep(.1)
        logger.info('current state: %s' % cnc.state)
        resume_lead = 0
        aborted = False
        paused = False
        lamp_now = (moving, '')
        # Feed watchdog state: the last progress seen from the feeder and
        # when, whether the job is being held for it, and how many times it
        # has had to be.
        feed_mark = self._feeder.written if self._feeder is not None else 0
        feed_at = monotonic()
        feed_held = False
        feed_deadline = 0.0
        feed_holds = 0
        stall_s = FEED_STALL_S
        if self._feeder is not None:
            try:
                stall_s = feed_stall_s(self._feeder.chunk, cnc.step_freq)
            except (OSError, ValueError) as e:
                logger.warning('the step rate cannot be read (%s); a feed stalls '
                               'after %.0f s', e, stall_s)
        # The cooling verdict: whether the job is held on it, how long it
        # may be, and whether this loop locked the latch on its account.
        verdict_held = False
        verdict_latched = False
        hold_deadline = 0.0
        hold_max_s = self._hold_max_s()
        # A held job whose press was spent by a lock: the latch unlocked
        # again, the button breathing, waiting for the press that lets it
        # resume lit. It waits as a print paused on the button waits: the
        # lid, the interlock loop, a cancel or a press ends it, a verdict
        # that closes again takes it back to the hold and the hold's bound,
        # and the armed window's grace locks and disarms it.
        rearm = False
        # The armed window's grace (laser_disarm_s), as the GRBL controller
        # keeps it: a print paused, or re-armed after a hold, that stands
        # waiting for a press with the session armed is locked and disarmed
        # once the grace has run (disarmed), and stays paused. One press
        # resumes it, as in GRBL mode. Taken under the lock, it re-arms the
        # session (rearming, until the engine acknowledges the new window),
        # and the latch is unlocked at once on a verdict that permits fire.
        # Still down then, the press clears the hardware's button latch and
        # is the press that resumes (resuming) once the engine has
        # acknowledged the window. A press that ended before the unlock
        # leaves the print paused and unlocked for the next. The re-armed
        # wait has the same grace.
        disarm_s = self._disarm_s() if lit and pausable else None
        grace_at = None
        disarmed = False
        rearming = False
        resuming = False
        if progress is not None:
            progress.send(force=True)
        # The verdict missing while armed: since when, and whether this loop
        # has written the fallback for it.
        lost_since = None
        fallen_back = False
        while True:
            state = cnc.state
            self._liveness(state)
            if progress is not None:
                progress.send()
            armed = cooling_svc.armed
            v = cooling_svc.verdict() if armed else None
            v_fire_ok = bool(v and v.get('fire_ok'))
            v_armed = bool(v and v.get('armed'))
            # A verdict that refuses fire holds the job whether or not it
            # asks for the hold itself: a run played on under a locked latch
            # would cut nothing and be reported complete.
            v_hold = armed and (v is None or bool(v.get('hold', True)) or not v_fire_ok)
            v_resume = bool(v and v.get('resume_ok') and not v.get('hold', True))
            # The cooling verdict (the cooling-engine contract, the same as
            # the GRBL controller's). fire_ok gates the beam and acts at once:
            # the latch, before anything else this pass writes. A hold that
            # locked the latch spent the press (the lock sets the hardware's
            # own button latch): its resume is the latch unlocked, the button
            # breathing, and a new press, waited for as a print paused on the
            # button waits.
            if armed and not v_fire_ok and not verdict_latched:
                verdict_latched = True
                self._latch_lock()
                if v is None:
                    logger.error('cooling verdict lost mid-run; fire blocked, holding')
                else:
                    logger.error('cooling verdict pulled fire mid-run: %s (%s)',
                                 v.get('verdict'), v.get('reason') or 'no reason given')
            # A verdict gone missing for longer than a late publish is the
            # engine gone with the laser hot: the loop heater off and the run
            # airflow written, once per absence, by this process, as nobody
            # else will now. It is keyed on the verdict's absence, whatever
            # locked the latch before it.
            if v is not None:
                lost_since, fallen_back = None, False
            elif armed:
                now = monotonic()
                if lost_since is None:
                    lost_since = now
                elif not fallen_back and now - lost_since >= VERDICT_FALLBACK_S:
                    fallen_back = True
                    logger.error('cooling verdict missing for %.1f s mid-run: the loop heater off '
                                 'and the run airflow written', now - lost_since)
                    self._safe_steps('the verdict-loss fallback', (
                        ('turn the loop heater off', WaterPump.heater_off),
                        ('write the run airflow', cooling_svc.fallback_airflow),
                    ))
            # The lamp says what the job is doing: armed while a lit run
            # moves, and from the press that resumes a print re-armed past
            # the grace; white while a run that never fires moves; breathe
            # while a print paused past the grace waits for the press that
            # arms it again; blink while a press would resume a print inside
            # its armed session (breathe for a run that never fires, which
            # no press arms); amber while the engine or the feed holds it (a
            # press under a cooling hold does not resume). Outside a pause
            # past the grace it asks for no press with the latch locked: a
            # press taken then would not count.
            if resuming and not v_hold:
                lamp = ('armed', '')
            elif paused and (disarmed or (rearming and verdict_latched)):
                lamp = ('breathe', 'pause')
            elif (rearm or (paused and not v_hold)) and not verdict_latched:
                lamp = ('blink' if lit else 'breathe', 'pause')
            elif paused or verdict_held or feed_held:
                lamp = ('amber', 'feed' if feed_held else 'cooling')
            else:
                lamp = (moving, '')
            if self.homing_session:
                pass                        # the GRBL controller's lamp, not the session's
            elif lamp != lamp_now:
                lamp_now = lamp
                self._lamp_show(*lamp)
            if state is MachineState.UNDERRUN:
                # A live-fed ring went dry mid-run. The stop was instant, so
                # steps were skipped at speed: the position is not to be
                # trusted, and the job did not finish. Acknowledge it (which
                # returns the device to idle) and report the job canceled.
                logger.error('pulse buffer ran dry mid-run after %s bytes; '
                             'position is no longer trusted',
                             cnc.position.bytes.processed)
                self._own_stop()
                self._running_action_cancelled = True
                self._ended_outside = True
                aborted = True
                break
            # A print disarmed past the grace still reads the engine's fail
            # tiers: its session is still open, its fans still judged.
            stop_v = v if armed else (cooling_svc.verdict() if disarmed else None)
            if stop_v and stop_v.get('verdict') in ENGINE_STOP_VERDICTS:
                # The engine's fail tier: it has stopped the kernel and
                # locked the latch itself (and on FIRE and CRASH is ending
                # this client). The job ends here, whatever the kernel reads
                # on this pass (a stop's ramp still reads running): the latch
                # locked, a stop of this loop's own, no retrace, no resume,
                # and no park after it. The fail tiers never offer a resume.
                logger.error('cooling verdict %s: the engine stopped the job; it ends here',
                             stop_v.get('verdict'))
                if pausable:
                    self._fault_report(stop_v)
                self._latch_lock()
                self._own_stop('fail tier')
                self._wait_kernel_idle()
                self._running_action_cancelled = True
                self._ended_outside = True
                aborted = True
                break
            if (state is not MachineState.RUNNING and not paused and not feed_held
                    and not verdict_held):
                # The program ended, or the kernel faulted or cannot be
                # read: whatever is not idle gets a stop below.
                break
            # The openings are taken before the level read: one the switch
            # thread counts after the take is seen by that read, or taken on
            # the next pass, never cleared unread.
            edge = self._take_enclosure_edge()
            switches = self._sw_thread.all_switches()
            enclosure = self._enclosure_open(switches)
            if enclosure is None and edge:
                enclosure = 'lid opened'    # an edge the level read already missed
            # A locally-aborted run must not report ':completed' to the
            # service: marking the action canceled routes the finish
            # through the ':cancelled' event.
            if (not park and self._feeder is not None
                    and self._feeder.error is not None):
                logger.error('pulse feed failed mid-run (%s); stopping motion',
                             self._feeder.error)
                self._running_action_cancelled = True
                aborted = True
            elif self._running_action_cancelled and not park:
                logger.warning('action canceled mid-run; stopping motion')
                aborted = True
            elif enclosure is not None and lid_gated and not park:
                logger.warning('%s mid-run; stopping motion', enclosure)
                self._running_action_cancelled = True
                aborted = True
            elif self._shutting_down:
                # No run plays on once the process is going down: not a park,
                # which ignores the cancel and the lid, and not a run whose
                # cancel an action accepted after the stop has reset.
                logger.warning('shutting down mid-%s; stopping motion', 'park' if park else 'run')
                if not park:
                    self._running_action_cancelled = True
                aborted = True
            if aborted:
                if not paused and not feed_held and not verdict_held:
                    # A print's latch is locked before its stop, as the
                    # button pause locks it (a service cancel, the lid, the
                    # interlock loop, a shutdown, a feed failure): a second
                    # gate over the kernel's park of FIRE as the stop's
                    # deceleration starts.
                    if lit:
                        self._latch_lock()
                    self._own_stop()
                    self._wait_kernel_idle()
                break

            # The verdict's hold pauses the job the way the button does (stop,
            # retrace, hold) and resume_ok picks it back up; a hold that
            # outlasts its bound cancels the job. The latch was locked above.
            # A print paused on the button whose latch was locked under it
            # gets the lock released once the verdict permits fire again:
            # the button breathes only from then, and the press that
            # resumes it is taken with the latch unlocked.
            #
            # The armed window's grace (disarm_s): a print that stands paused,
            # or re-armed and waiting for its press, with the session armed
            # is locked and disarmed once the grace has run, and stays
            # paused, breathing for the press that arms it again. A cancel,
            # the lid and the interlock loop end it as they end any pause
            # (above).
            if disarm_s is not None and (paused or rearm) and not disarmed:
                if grace_at is None:
                    grace_at = monotonic() + disarm_s
                elif monotonic() >= grace_at:
                    logger.info('the print waited %.0f s for its press (laser_disarm_s): the '
                                'laser is locked and the session disarmed; a press re-arms it',
                                disarm_s)
                    self._latch_lock()
                    cooling_svc.set_armed(False)
                    verdict_latched = True
                    disarmed = True
                    rearming = False
                    resuming = False
                    grace_at = None
                    if rearm:
                        # A re-armed hold becomes a pause: its verdict has
                        # cleared, and only the press is owed.
                        rearm = False
                        verdict_held = False
                        paused = True
                    continue
            elif not disarmed:
                grace_at = None
            # The re-arm after the grace unlocks the same way, ahead of the
            # engine's acknowledgment of the new window, as a print's first
            # arm does. The press that re-armed, still down under the
            # unlock, clears the hardware's button latch and is the press
            # that resumes; one that ended first leaves the latch set, and
            # the next press resumes.
            if lit and paused and verdict_latched and v_resume and v_fire_ok:
                if self._unlock_in_run():
                    verdict_latched = False
                    grace_at = None
                    if rearming:
                        if self._button_latch_state('the re-arm') == 0:
                            self._press_live = True
                            resuming = True
                        continue            # the lamp says which at once
            # The engine's acknowledgment of a window re-armed past the
            # grace (armed) is the precondition of its first fire: a press
            # taken for the resume waits for it, as a print's first press
            # does (_ack_wait). A lock since the press spent it, and the
            # print stays paused. The grace bounds the wait.
            if rearming and v_armed:
                rearming = False
            if resuming and not (paused and self._press_live):
                resuming = False
            if resuming and not rearming and not v_hold:
                resuming = False
                logger.info('the re-armed window is acknowledged; resuming')
                if not self._resume_retraced(resume_lead):
                    self._running_action_cancelled = True
                    aborted = True
                    break
                paused = False
                send_wss_event(self._q_msg_tx, self.running_action_id,
                               'print:resumed')
                if progress is not None:
                    progress.send(force=True)
                sleep(.05)
                continue
            if verdict_held:
                if pausable and v:
                    self._fault_report(v)
                # A held job's resume is a first fire of its window: the
                # engine's acknowledgment is part of a clean verdict.
                clean = v_resume and v_fire_ok and v_armed
                if rearm and not clean:
                    # The verdict closed again before the press (the block
                    # above has locked the latch if it refuses fire).
                    rearm = False
                    hold_deadline = monotonic() + hold_max_s
                    logger.info('the cooling verdict closed again before the press; holding')
                go = clean and not (lit and not self._press_live)
                if clean and not go:
                    if not rearm:
                        # An unlock the kernel refuses (the cooling engine
                        # holds the latch) leaves the job held: no press is
                        # asked for, the unlock is tried again on the next
                        # pass, and the hold's bound still ends it.
                        if verdict_latched and self._unlock_in_run():
                            verdict_latched = False
                            rearming = False
                        if not verdict_latched:
                            self._button_edges = 0
                            rearm = True
                            logger.info('cooling verdict clean; the laser is unlocked and '
                                        'the job waits for the button')
                    elif self._button_edges:
                        self._button_edges = 0
                        self._press_live = True
                        go = True
                if go and lit:
                    # The press must have reached the laser: a press the
                    # hardware did not take, or a lock no flag here recorded,
                    # leaves its button latch set, and the job would resume
                    # dark. It waits for a new press instead, the latch
                    # unlocked; a latch that cannot be read ends it.
                    latch = self._button_latch_state('the resume')
                    if latch is None:
                        self._running_action_cancelled = True
                        aborted = True
                        break
                    if latch:
                        go = False
                        self._press_live = False
                        self._button_edges = 0
                        rearm = True
                if go:
                    rearm = False
                    logger.info('cooling verdict clean; resuming')
                    if not self._resume_retraced(resume_lead):
                        self._running_action_cancelled = True
                        aborted = True
                        break
                    verdict_held = False
                    # The feed made no progress while the job stood held, and
                    # needed to make none: its watchdog starts over here.
                    feed_at = monotonic()
                    if pausable:
                        self._fault_clear()
                        send_wss_event(self._q_msg_tx, self.running_action_id,
                                       'print:resumed')
                    if progress is not None:
                        progress.send(force=True)
                    sleep(.05)
                    continue
                if not rearm and monotonic() > hold_deadline:
                    logger.error('held on the cooling verdict for %.0f s (%s); '
                                 'canceling the job', hold_max_s,
                                 v.get('verdict') if v else 'no verdict')
                    self._running_action_cancelled = True
                    aborted = True
                    break
            elif v_hold and not paused and not feed_held:
                logger.warning('cooling verdict asks for a hold (%s); pausing',
                               v.get('verdict') if v else 'no verdict')
                self._own_stop()
                if not self._wait_kernel_idle():
                    break               # fault: the state read above ends the loop
                pos = cnc.position
                if pos.bytes.processed >= pos.bytes.total:
                    break               # the decel ended the program: done
                ok, resume_lead = self._retrace(backtrack, overlap)
                if not ok:
                    break
                if resume_lead is None:
                    logger.error('the held job could not resume safely; canceling it')
                    self._running_action_cancelled = True
                    aborted = True
                    break
                verdict_held = True
                hold_deadline = monotonic() + hold_max_s
                if pausable:
                    self._fault_report(v)
                    send_wss_event(self._q_msg_tx, self.running_action_id,
                                   'print:paused')
                if progress is not None:
                    progress.send(force=True)
                logger.info('held at %s, waiting for the cooling verdict', cnc.position)
                continue

            # The feed watchdog. Only a live-fed job can starve: one that fit
            # the ring is enqueued whole and has nothing left to wait for.
            if self._feeder is not None and not self._feeder.finished:
                now = monotonic()
                moved = self._feeder.written != feed_mark
                if moved:
                    feed_mark, feed_at = self._feeder.written, now
                if feed_held:
                    if moved and (v_hold or lit):
                        # The feed is back but the engine holds, or the job
                        # is a print, whose latch was locked before the
                        # feed's stop and whose press is spent: the same
                        # hold, now the verdict's, resumed on its terms (the
                        # latch unlocked, then a new press).
                        logger.info('the pulse feed moved again, but the cooling '
                                    'verdict holds or held (%s); staying held',
                                    v.get('verdict') if v else 'no verdict')
                        feed_held = False
                        verdict_held = True
                        hold_deadline = monotonic() + hold_max_s
                        continue
                    if moved:
                        logger.info('the pulse feed moved again after %d bytes; '
                                    'resuming the job', self._feeder.written)
                        if not self._resume_retraced(resume_lead):
                            self._running_action_cancelled = True
                            aborted = True
                            break
                        feed_held = False
                        if pausable:
                            send_wss_event(self._q_msg_tx, self.running_action_id,
                                           'print:resumed')
                        if progress is not None:
                            progress.send(force=True)
                        # Give the kernel a moment to leave idle before the
                        # next pass reads the state.
                        sleep(.05)
                        continue
                    if now > feed_deadline:
                        logger.error('the pulse feed did not move in %.0f s of '
                                     'waiting; canceling the job', FEED_RECOVER_S)
                        self._running_action_cancelled = True
                        aborted = True
                        break
                elif (not paused and not verdict_held and now - feed_at > stall_s
                      and _ring_has_room()):
                    # Never while held on the verdict: the engine is idle
                    # there and cannot run the ring dry.
                    feed_holds += 1
                    logger.error('the pulse feed has not moved in %.0f s with room '
                                 'in the ring (%d bytes fed); stopping the job '
                                 'before the ring runs dry', now - feed_at, feed_mark)
                    # The latch is locked before the stop, as the button
                    # pause locks it: a second gate over the kernel's park
                    # of FIRE as the deceleration starts. The lock spends
                    # the press: a hold that recovers resumes lit only on a
                    # new press (the verdict's terms, below).
                    if lit:
                        self._latch_lock()
                        verdict_latched = True
                    if feed_holds > FEED_MAX_HOLDS:
                        logger.error('the feed has stalled %d times this job; '
                                     'canceling rather than cutting it in pieces',
                                     feed_holds)
                        self._running_action_cancelled = True
                        aborted = True
                        self._own_stop()
                        self._wait_kernel_idle()
                        break
                    self._own_stop()
                    if not self._wait_kernel_idle():
                        break               # fault: the state read above ends the loop
                    pos = cnc.position
                    if pos.bytes.processed >= pos.bytes.total:
                        break               # the decel ended the program: done
                    ok, resume_lead = self._retrace(backtrack, overlap)
                    if not ok:
                        break
                    if resume_lead is None:
                        logger.error('the held job could not resume safely; canceling it')
                        self._running_action_cancelled = True
                        aborted = True
                        break
                    feed_held = True
                    feed_deadline = monotonic() + FEED_RECOVER_S
                    if pausable:
                        send_wss_event(self._q_msg_tx, self.running_action_id,
                                       'print:paused')
                    if progress is not None:
                        progress.send(force=True)
                    logger.info('held at %s, waiting for the feed', cnc.position)
                    continue

            # A press while the job is held for the feed is not lost: it is
            # left to be read once the job is moving again, where pausing is
            # a thing the machine can actually do.
            if pausable and self._button_edges and verdict_held and not rearm:
                self._button_edges = 0
                logger.info('button pressed while held on the cooling verdict; '
                            'staying held')
            if pausable and self._button_edges and not feed_held and not rearm:
                self._button_edges = 0
                if disarmed:
                    # Past the grace: taken under the lock. It re-arms the
                    # session; the latch is unlocked on the next pass, and
                    # the press, still down then, is the one that resumes
                    # (above).
                    logger.info('button pressed while paused past the grace; re-arming the '
                                'laser')
                    disarmed = False
                    rearming = True
                    grace_at = None
                    cooling_svc.set_armed(True)
                    continue
                if paused and v_hold:
                    logger.info('button pressed while paused, but the cooling '
                                'verdict holds (%s); staying held',
                                v.get('verdict') if v else 'no verdict')
                    paused = False
                    verdict_held = True
                    hold_deadline = monotonic() + hold_max_s
                    continue
                if paused and lit and verdict_latched:
                    # Taken with the latch locked: the hardware ignored it.
                    logger.info('button pressed while paused, but the laser is '
                                'locked on the cooling verdict; staying paused')
                    continue
                if paused:
                    logger.info('button pressed while paused')
                    if lit:
                        # The press must reach the laser: one the hardware
                        # did not take resumes nothing, and the job stays
                        # paused for the next.
                        latch = self._button_latch_state('the resume')
                        if latch is None:
                            self._running_action_cancelled = True
                            aborted = True
                            break
                        if latch:
                            self._press_live = False
                            continue
                        self._press_live = True     # taken with the latch unlocked
                        if rearming:
                            # A window re-armed past the grace: the resume
                            # waits for the engine's acknowledgment (above).
                            resuming = True
                            continue
                    if not self._resume_retraced(resume_lead):
                        self._running_action_cancelled = True
                        aborted = True
                        break
                    paused = False
                    send_wss_event(self._q_msg_tx, self.running_action_id,
                                   'print:resumed')
                    if progress is not None:
                        progress.send(force=True)
                    # Give the kernel a moment to leave idle before the
                    # next pass reads the state.
                    sleep(.05)
                    continue
                logger.info('button pressed mid-run; pausing')
                # The stop and the backward run play with the latch locked,
                # so FIRE stays high-impedance through them whatever the
                # stop leaves in the engine's output word. The lock spends
                # the press that paused the job (it sets the hardware's own
                # button latch), and the latch is unlocked once the retrace
                # is over and the kernel idle: the resume is one press, taken
                # from then on, and a press made before it does not count. A
                # latch the verdict locked stays as the verdict left it.
                relock = lit and not verdict_latched
                if relock:
                    self._latch_lock()
                self._own_stop()
                if not self._wait_kernel_idle():
                    break                   # fault: the state read above ends the loop
                pos = cnc.position
                if pos.bytes.processed >= pos.bytes.total:
                    break                   # the decel ended the program: done
                ok, resume_lead = self._retrace(backtrack, overlap)
                if not ok:
                    break
                if resume_lead is None:
                    logger.error('the paused job could not resume safely; canceling it')
                    self._running_action_cancelled = True
                    aborted = True
                    break
                if relock and not self._unlock_in_run():
                    # The cooling engine holds the latch: the job waits
                    # paused as a latch the verdict locked does, dark.
                    verdict_latched = True
                paused = True
                send_wss_event(self._q_msg_tx, self.running_action_id,
                               'print:paused')
                if progress is not None:
                    progress.send(force=True)
                logger.info('paused at %s', cnc.position)
                continue
            if (paused or feed_held or verdict_held) and state not in (MachineState.IDLE,
                                                                       MachineState.RUNNING):
                break                       # the kernel faulted while held
            self._run_wake.wait(.1)
            self._run_wake.clear()
        if lit:
            # However the run ended, the latch is locked here, at once.
            self._latch_lock()
        self._stop_count = None
        end_state = cnc.state
        logger.info('current state: %s' % end_state)
        if end_state is not MachineState.IDLE:
            # The kernel left the run on its own (a fault, a disable, an
            # underrun a backward run met), its state cannot be read, or a
            # stop this loop wrote had not ended within its wait: the
            # program did not end, and the position is not to be trusted.
            # Never ':completed' - the service would dead-reckon from it.
            # A stop is written whatever the state: it acknowledges an
            # underrun, which the kernel wants before any other run, it is
            # refused in a fault, and it is waited for where the kernel
            # still runs.
            logger.error('run ended in kernel state %s; the job did not finish',
                         end_state.name.lower())
            self._stop_quietly('run')
            if end_state is MachineState.RUNNING:
                self._wait_kernel_idle()
            self._running_action_cancelled = True
            self._ended_outside = True
            aborted = True
        elif not aborted:
            # Idle short of the program's end: something other than this
            # loop stopped the run (the cooling engine's own stop on a
            # fail tier, a supervisor). The job did not finish; a park cut
            # short the same way did not either, and reports no success.
            try:
                pos = cnc.position
                short = pos.bytes.processed < pos.bytes.total
            except (OSError, ValueError):
                short = False
            if short:
                logger.error('run stopped short: %d of %d bytes played; the %s '
                             'did not finish', pos.bytes.processed, pos.bytes.total,
                             'park' if park else 'job')
                if not park:
                    self._running_action_cancelled = True
                    self._ended_outside = True
                aborted = True
        self._lamp_show('off')
        self._fault_clear()
        if progress is not None:
            # Where the job actually ended, whether that is the end of the
            # program or wherever it was stopped.
            progress.send(force=True)
        logger.info('finished run')
        return aborted

    def _safe_to_move(self, lid_gated: bool = True) -> bool:
        switches = self._sw_thread.all_switches()
        reason = self._enclosure_open(switches)
        if reason is not None and lid_gated:
            logger.info('%s, unsafe to move', reason)
            return False
        if cnc.state is not MachineState.IDLE:
            logger.info('machine is not idle, state: %s' % cnc.state.value)
            return False
        # The coolant's temperature limits are the cooling engine's alone:
        # they gate fire, and a print waits on the engine's verdict before
        # the press is asked for. The one coolant check here is for a
        # reading taken as no reading: a shorted sensor (by the circuit, a
        # count of 0 or a value over 100 C), an open or disconnected one (at
        # or past the converter's rail, or under 0 C) and a loop under 0 C
        # read the -273.15 sentinel, which must not pass as a loop fit to
        # run, gated on the lid or not. The log names which, from the count.
        # A read that fails (the PIC lost, an I/O error, a value that is not
        # a number) is no reading either: unsafe.
        try:
            reading = temp_sensor.water_2
        except (OSError, ValueError) as e:
            logger.info('coolant sensor cannot be read (%s); unsafe to move', e)
            return False
        if reading.C <= -100:
            logger.info('coolant sensor reads invalid (%s; %s); unsafe to move'
                        % (coolant_no_reading(reading.raw) or 'no reading', reading))
            return False
        return True

    def _shutdown(self) -> None:
        logger.info('shutting down')
        # Safe posture in EVERY mode: under the broker this process's
        # exit is not a final close of the pulse device, so neither the
        # kernel dead-man nor the close-relock fires on it. Stop motion
        # and lock the latch explicitly, then hand the cooling engine a
        # final disarmed/idle report so it stands down through cooldown.
        # A running action is told to stop first and waited for: left to
        # itself it would read the stopped kernel as its program's end
        # and park after this stop, and the park would race the exit.
        # Every step runs whatever the ones before it did (the stop is
        # refused in a kernel fault).
        self._shutting_down = True
        self._running_action_cancelled = True
        self._run_wake.set()
        self._safe_steps('shutdown', (
            ('stop motion', cnc.stop),
            ('lock the laser latch', self._latch_lock),
            # Before the wait below: forgectrl's kill can come first, and a
            # head capture in flight may have the measuring laser lit.
            ('turn the head emitters off', head_all_led_off),
        ))
        thread = getattr(self, '_action_thread', None)
        if thread is not None and thread.is_alive():
            logger.info('waiting for the running action to stop')
            thread.join(SHUTDOWN_ACTION_JOIN_S)
            if thread.is_alive():
                logger.error('the running action did not stop')
        self._safe_steps('shutdown', (
            ('lock the laser latch', self._latch_lock),
            ('disarm the cooling engine', lambda: cooling_svc.set_armed(False)),
            ('report idle to the cooling engine', lambda: cooling_svc.set_mode('idle')),
            ('clear the job limits', cooling_svc.clear_limits),
        ))
        cooling_svc.stop = True
        self._sw_thread.stop = True
        logger.info('joining switch thread')
        self._sw_thread.join()
        # Rail policy belongs to the forgectrl broker when it owns the
        # device: disabling on handback would drop the rail out from
        # under the next writer. Standalone stands the rail down.
        if _inherited_pulse_dev() is None:
            cnc.disable()
        logger.info('shut down complete')

    def _switch_event(self, event: SwitchEvent) -> None:
        # Runs on the switch thread: report the edge to the service, flag
        # it for the button wait / run loop, and wake them. Nothing here
        # touches the cnc - the run loop owns those writes.
        logger.debug('received switch event %s' % str(event))
        if event.code == InputSwitch.SW_BUTTON:
            if event.val:
                logger.info('button pushed')
                send_wss_event(self._q_msg_tx, None, 'button:pressed')
                self._button_pressed = True
                self._button_edges += 1
                self._run_wake.set()
            else:
                logger.info('button released')
                send_wss_event(self._q_msg_tx, None, 'button:released')
        elif event.code == InputSwitch.SW_DOORS:
            if event.val:
                logger.info('lid closed')
                send_wss_event(self._q_msg_tx, None, 'lid:closed')
            else:
                logger.info('lid opened')
                send_wss_event(self._q_msg_tx, None, 'lid:opened')
                self._enclosure_edges += 1
                self._run_wake.set()
        elif event.code == InputSwitch.SW_INTERLOCK:
            # Active = the remote-interlock loop OPENED. Not reported to
            # the service (cloud mode, docs.forgefirm.org); gates the job like the lid.
            if event.val:
                logger.info('interlock loop opened')
                self._enclosure_edges += 1
                self._run_wake.set()
            else:
                logger.info('interlock loop closed')
