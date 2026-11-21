"""
Copyright 2020 514 LLC d/b/a OpenGlow
Written by Scott Wiederhold
https://community.openglow.org
SPDX-License-Identifier:    MIT
"""
import logging
from time import sleep
from typing import Union
from gfhardware._common import *

logger = logging.getLogger(LOGGER_NAME)


class LensStopped(RuntimeError):
    """A lens move ended by its caller's stop before it was done."""


class ZAxis(object):
    # The lens travel ForgeFIRM takes for every head, in half-steps, whatever
    # a head's own free travel: where the edge sits in the travel differs
    # from head to head, so either leg may have to cross all of it.
    TRAVEL_HALF_STEPS = 36
    # Half-steps a leg may take past that travel. A leg down from the top
    # stop crosses at most a head's stop-to-stop travel (the sensor lets go
    # above the bottom stop), which can run two past the 36 (the bench
    # reference counts 38), and a rotor that starts against a stop can lose
    # up to two full steps: about 21 full steps on the bench reference. The
    # 25 this gives covers any head up to a 44-half-step travel.
    SWEEP_SLACK_HALF_STEPS = 14
    # The most full steps either leg of the lens reference takes: the leg
    # down, until the sensor lets go, starts anywhere over the sensor, which
    # reads home from the edge up to the top stop; the leg up, to the edge,
    # starts anywhere under it. A dead sensor ends the reference here, not at
    # a stop many steps on.
    SWEEP_BOUND_STEPS = -(-(TRAVEL_HALF_STEPS + SWEEP_SLACK_HALF_STEPS) // 2)

    @staticmethod
    def configure(enabled: bool = None, current: ZCur = ZCur.LOW, mode: Microstep = Microstep.HALF) -> None:
        logger.info('configuring z_enable: %s, current: %s, mode: %s' % (enabled, current, mode))
        ZAxis.set_current(current)
        ZAxis.set_mode(mode)
        if enabled is True:
            ZAxis.enable()
        elif enabled is False:
            ZAxis.disable()

    @staticmethod
    def disable() -> None:
        logger.debug('setting z_enable: 1')
        write_file(SYSFS_GF_BASE + 'head/z_enable', '1')

    @staticmethod
    def enable() -> None:
        logger.debug('setting z_enable: 0')
        write_file(SYSFS_GF_BASE + 'head/z_enable', '0')

    @staticmethod
    def home(stop=None) -> None:
        """The lens referenced on the hall sensor's rising edge, in full
        steps at the drive current: down until the sensor lets go, then up
        until it trips, the sequence forgectrl's reference uses. Each leg is
        bounded by SWEEP_BOUND_STEPS, the same for every head; a leg past it
        raises RuntimeError. `stop`, when given, is read before every step:
        once it answers true the move ends there with LensStopped. Every way
        out rests the driver at its hold current in half-step mode."""
        bound = ZAxis.SWEEP_BOUND_STEPS
        logger.info('starting z homing cycle (at most %d full steps a leg)', bound)
        ZAxis.configure(enabled=True, current=ZCur.HIGH, mode=Microstep.FULL)
        try:
            ZAxis._step_until(False, stop, bound)
            ZAxis._step_until(True, stop, bound)
        finally:
            ZAxis.configure(current=ZCur.LOW, mode=Microstep.HALF)
        logger.info('homing cycle complete')

    @staticmethod
    def _home_sense() -> bool:
        home = True if int(read_file(SYSFS_GF_BASE + 'head/hall_sensor')) == 0 else False
        logger.debug('read z_home as: %s' % home)
        return home

    @staticmethod
    def reset() -> None:
        logger.info('resetting z')
        ZAxis.configure(enabled=False, current=ZCur.LOW, mode=Microstep.HALF)

    @staticmethod
    def set_current(cur: Union[ZCur, str, int]) -> None:
        if isinstance(cur, ZCur):
            cur = str(cur.value)
        elif isinstance(cur, int):
            cur = str(cur)
        logger.debug('setting z_current to: %s' % cur)
        write_file(SYSFS_GF_BASE + 'head/z_current', cur)

    @staticmethod
    def set_mode(mode: Union[Microstep, str, int]) -> None:
        if isinstance(mode, Microstep):
            mode = mode.value
        if isinstance(mode, str):
            mode = int(mode)
        if mode < 1 or mode > 2:
            raise ValueError('Z mode can only be 1 or 2')
        mode = '0' if mode == 1 else '1'
        logger.debug('setting z_mode to: %s' % mode)
        write_file(SYSFS_GF_BASE + 'head/z_mode', mode)

    @staticmethod
    def set_mode_from_puls(mode: int) -> None:
        mode = 1 if mode == 0 else 2
        ZAxis.set_mode(mode)

    @staticmethod
    def step(direction: Dir = Dir.Pos, step_delay: float = .180) -> None:
        write_file(SYSFS_GF_BASE + 'cnc/z_step', str(direction.value))
        sleep(step_delay)

    @staticmethod
    def _step_until(at_home: bool, stop, limit: int) -> int:
        """Step until the sensor reads `at_home`, at most `limit` steps."""
        logger.info('starting z_step until at_home: %s' % at_home)
        step_count = 0
        step = 1 if at_home else -1
        step_dir = Dir.Pos if at_home else Dir.Neg
        while ZAxis._home_sense() is not at_home:
            if stop is not None and stop():
                raise LensStopped('the lens move was stopped after %d steps' % abs(step_count))
            if abs(step_count) >= limit:
                raise RuntimeError(
                    'z home sense never reached %s after %d steps '
                    '(failed hall sensor?)' % (at_home, abs(step_count)))
            logger.debug('sending z_step: %s' % step_dir)
            ZAxis.step(step_dir)
            step_count = step_count + step
        logger.info('took %s z_steps' % step_count)
        return step_count


__all__ = ['LensStopped', 'ZAxis']
