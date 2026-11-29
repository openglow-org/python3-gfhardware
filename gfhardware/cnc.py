"""
Copyright 2020 514 LLC d/b/a OpenGlow
Written by Scott Wiederhold
https://community.openglow.org
SPDX-License-Identifier:    MIT
"""
import logging
import os
from typing import Union

from gfhardware._common import *

logger = logging.getLogger(LOGGER_NAME)

# What the cloud client writes at its start, so that nothing the GRBL
# controller left behind reaches a cloud job: the machine tick each job's
# header then replaces, the stop and resume ramp (the kernel's own default,
# 125000 Hz/s, the factory's at its 10 kHz tick; no header carries a ramp),
# and the X and Y hold currents the factory idles at (the two axes' DAC
# scales differ).
STEP_FREQ = 10000
RAMP_RATE = 125000
X_HOLD_CURRENT = 33
Y_HOLD_CURRENT = 5


class _CNC(object):
    # Externally-held exclusive /dev/glowforge file object (the job's pulse
    # device: the broker's inherited fd, or standalone the one the job opens,
    # see machine.py). The device is exclusive-open in the kernel,
    # so while a job holds it, every seek/write must route through that one
    # fd instead of opening the device again (which would fail -EBUSY).
    pulse_dev = None

    @staticmethod
    def set_pulse_dev(dev):
        """Register (or clear, with None) the job-held pulse-device file."""
        _CNC.pulse_dev = dev

    @staticmethod
    def clear_all():
        _CNC._dev_seek(0)

    @staticmethod
    def clear_pulse_and_byte():
        _CNC._dev_seek(1)

    @staticmethod
    def _command(cmd: str):
        """One command, one write: unbuffered, so a refused command is not
        written again when the file closes (the kernel counts every stop
        request it is handed, taken or refused)."""
        fd = os.open(SYSFS_GF_BASE + 'cnc/' + cmd, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o644)
        try:
            os.write(fd, b'1')
        finally:
            os.close(fd)

    @staticmethod
    def _dev_seek(count):
        if _CNC.pulse_dev is not None:
            os.lseek(_CNC.pulse_dev.fileno(), count, os.SEEK_SET)
            return
        # The forgectrl broker holds the device exclusive-open for its
        # lifetime; seek through the inherited fd - a transient
        # self-open would fail -EBUSY against it.
        fd = os.getenv('GF_PULSE_FD')
        if fd is not None:
            os.lseek(int(fd), count, os.SEEK_SET)
        else:
            with open(PULS_DEVICE, 'w') as f:
                os.lseek(f.fileno(), count, os.SEEK_SET)

    @staticmethod
    def disable():
        _CNC._command('disable')

    @staticmethod
    def enable():
        _CNC._command('enable')

    @staticmethod
    def halt():
        """Immediate stop, no deceleration (emergency use only - steps may
        be skipped at speed, so the position can no longer be trusted)."""
        _CNC._command('halt')

    @property
    def button_latch(self) -> int:
        """The safing chain's button latch: 1 set (emission blocked until a
        press taken with the lid closed and the laser latch unlocked), 0
        cleared. A lock of the laser latch, or the lid opening, sets it.
        Raises OSError or ValueError when it cannot be read."""
        return int(read_file(SYSFS_GF_BASE + 'cnc/button_latch'))

    @property
    def faults(self) -> str:
        return read_file(SYSFS_GF_BASE + 'cnc/faults')

    @property
    def laser_on_sampled(self) -> int:
        """The kernel's count of the laser's gated output over its ~1 s
        sample window: physical evidence of emission, not a commanded
        state. Raises OSError or ValueError when it cannot be read."""
        return int(read_file(SYSFS_GF_BASE + 'cnc/laser_on_sampled'))

    @property
    def stop_requests(self) -> int:
        """The kernel's count of stop requests (a stop, a halt, a disable,
        the dead-man close, from any writer, in every state, taken or
        refused) since the module loaded, wrapping at 2^32. Raises OSError
        or ValueError when it cannot be read."""
        return int(read_file(SYSFS_GF_BASE + 'cnc/stop_requests'))

    @staticmethod
    def laser_latch(val):
        # The write first, the log after: a lock is never held up, or
        # skipped, by its own log line.
        write_attr(SYSFS_GF_BASE + 'cnc/laser_latch', val)
        logger.info(val)

    @property
    def position(self) -> Position:
        raw = read_file(SYSFS_GF_BASE + 'cnc/position', True)
        # Full 4-byte little-endian words; 3-byte slices would drop each MSB
        # and wrap the counters at 16 MiB.
        return Position(
            _CNC.position_calc(int.from_bytes(raw[0:4], byteorder='little', signed=True), self.x_mode, XY_STEP_PER_MM),
            _CNC.position_calc(int.from_bytes(raw[4:8], byteorder='little', signed=True), self.y_mode, XY_STEP_PER_MM),
            _CNC.position_calc(int.from_bytes(raw[8:12], byteorder='little', signed=True), 2, Z_STEP_PER_MM),
            PulsPosition(
                int.from_bytes(raw[16:20], byteorder='little', signed=False),
                int.from_bytes(raw[12:16], byteorder='little', signed=False)
            )
        )

    @staticmethod
    def position_calc(steps: int, mode: int, mm_per_step: float) -> AxisPosition:
        mm = (steps / mode) * mm_per_step
        return AxisPosition(steps, mm, mm / 25.4)

    @staticmethod
    def reset():
        # Rail policy belongs to the forgectrl broker when it owns the
        # device (GF_PULSE_FD): a disable here, with the enable that
        # follows moments later in machine setup, is a fast off/on
        # bounce on the marginal 40 V rail. Standalone keeps the full
        # known-state sequence.
        if os.getenv('GF_PULSE_FD') is None:
            _CNC.disable()
        _CNC.set_ignored_faults(0)
        _CNC.clear_all()
        _CNC.set_step_freq(STEP_FREQ)
        _CNC.set_ramp_rate(RAMP_RATE)
        _CNC.set_x_mode(Microstep.M_8)
        _CNC.set_y_mode(Microstep.M_8)
        _CNC.set_x_decay(1)
        _CNC.set_y_decay(1)
        _CNC.set_x_current(X_HOLD_CURRENT)
        _CNC.set_y_current(Y_HOLD_CURRENT)

    @staticmethod
    def resume(steps: int):
        """Kernel resume/backtrack (UAPI 'resume'): negative = laser off,
        run that many ticks backward and stop, a live feed on the same
        terms as a preloaded job (refused past cnc/max_backtrack);
        positive = run forward, re-enable the laser after that many
        ticks; 0 = run forward without re-enabling the laser."""
        write_attr(SYSFS_GF_BASE + 'cnc/resume', int(steps))

    @staticmethod
    def run():
        _CNC._command('run')

    @staticmethod
    def set_ignored_faults(val: Union[str, int]):
        logger.info(val)
        write_attr(SYSFS_GF_BASE + 'cnc/ignored_faults', val)

    @staticmethod
    def set_motor_lock(val):
        logger.info(val)
        write_attr(SYSFS_GF_BASE + 'cnc/motor_lock', val)

    @staticmethod
    def set_step_freq(val: Union[str, int]):
        logger.info(val)
        write_attr(SYSFS_GF_BASE + 'cnc/step_freq', val)

    @staticmethod
    def set_ramp_rate(val: Union[str, int]):
        """The stop and resume ramp, in Hz/s (refused while a run plays)."""
        logger.info(val)
        write_attr(SYSFS_GF_BASE + 'cnc/ramp_rate', val)

    @staticmethod
    def set_x_current(val: Union[str, int]):
        logger.info(val)
        write_attr(SYSFS_GF_BASE + 'pic/x_step_current', val)

    @staticmethod
    def set_x_decay(val: Union[str, int]):
        logger.info(val)
        write_attr(SYSFS_GF_BASE + 'cnc/x_decay', val)

    @staticmethod
    def set_x_mode(val: Union[Microstep, int, str]):
        logger.info(val)
        if isinstance(val, Microstep):
            val = val.value
        write_attr(SYSFS_GF_BASE + 'cnc/x_mode', val)

    @staticmethod
    def set_y_current(val: Union[str, int]):
        logger.info(val)
        write_attr(SYSFS_GF_BASE + 'pic/y_step_current', val)

    @staticmethod
    def set_y_decay(val: Union[str, int]):
        logger.info(val)
        write_attr(SYSFS_GF_BASE + 'cnc/y_decay', val)

    @staticmethod
    def set_y_mode(val: Union[Microstep, int, str]):
        logger.info(val)
        if isinstance(val, Microstep):
            val = val.value
        write_attr(SYSFS_GF_BASE + 'cnc/y_mode', val)

    @property
    def state(self) -> MachineState:
        # The in-run safety poll lives on this property: an unknown or
        # unreadable state reads UNKNOWN (not safe to start, and not a
        # kernel known to have stopped: the run loop writes a stop before
        # it leaves on it) instead of raising out of the poll and
        # abandoning a running job.
        try:
            state = read_file(SYSFS_GF_BASE + 'cnc/state')
        except OSError:
            return MachineState.UNKNOWN
        if state == 'disabled':
            return MachineState.DISABLED
        elif state == 'idle':
            return MachineState.IDLE
        elif state == 'running':
            return MachineState.RUNNING
        elif state == 'fault':
            return MachineState.FAULT
        elif state == 'underrun':
            return MachineState.UNDERRUN
        else:
            logger.error('invalid cnc state: %r' % (state,))
            return MachineState.UNKNOWN

    @property
    def free(self) -> int:
        """Bytes the pulse ring will accept right now, less its backtrack gap.

        Reading it costs two SDMA transactions, so it is for reporting and
        pre-flight, never for pacing: a feeder paces on -ENOMEM from the
        write instead.
        """
        return int(read_file(SYSFS_GF_BASE + 'cnc/free'))

    @property
    def max_backtrack(self) -> int:
        """Steps a backward run may be asked for right now.

        What the ring still holds of what it has already played, less the
        deceleration tail. A pause sizes both its backtrack and the resume's
        laser-on lead from this: the kernel refuses a longer request rather
        than quietly running a shorter one. Costs SDMA transactions, so read
        it once per pause, not in a loop.
        """
        return int(read_file(SYSFS_GF_BASE + 'cnc/max_backtrack'))

    @property
    def step_freq(self) -> int:
        return int(read_file(SYSFS_GF_BASE + 'cnc/step_freq'))

    @property
    def ramp_rate(self) -> int:
        """The stop and resume ramp in force, in Hz/s (a multiple of 100)."""
        return int(read_file(SYSFS_GF_BASE + 'cnc/ramp_rate'))

    @property
    def streaming(self) -> bool:
        """Whether end-of-data mid-run counts as an underrun."""
        return read_file(SYSFS_GF_BASE + 'cnc/streaming').strip() == '1'

    @staticmethod
    def set_streaming(val: Union[bool, int, str]):
        """Declare a live feed (1) or a fully-enqueued program (0).

        A live-fed run sets this before ``run`` so a ring that goes dry lands
        in ``underrun`` instead of looking like a clean finish, and clears it
        after the job's last bytes are enqueued so the real end-of-data counts
        as completion.
        """
        logger.info(val)
        write_attr(SYSFS_GF_BASE + 'cnc/streaming', int(val))

    @staticmethod
    def stop():
        _CNC._command('stop')

    @property
    def x_mode(self) -> int:
        return int(read_file(SYSFS_GF_BASE + 'cnc/x_mode'))

    @property
    def y_mode(self) -> int:
        return int(read_file(SYSFS_GF_BASE + 'cnc/y_mode'))


cnc = _CNC()

__all__ = ['cnc']
