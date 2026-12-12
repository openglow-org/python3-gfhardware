"""
Copyright 2020 514 LLC d/b/a OpenGlow
Written by Scott Wiederhold
https://community.openglow.org
SPDX-License-Identifier:    MIT
"""
import errno
import logging

from gfhardware._common import *

logger = logging.getLogger(LOGGER_NAME)

def head_all_led_off() -> None:
    """The measuring laser, the UV LED and the white LED off. Each is
    written whatever the writes before it did; a write that fails is
    raised once all three have been tried, as one OSError whose errno is
    ENOENT when every failure was ENOENT (no head), else that of the first
    failure with an errno other than ENOENT (EIO when none has one)."""
    failed, errnos = [], []
    for name, write in (('measure_laser', set_head_mhs_laser),
                        ('uv_led', set_head_uv_led),
                        ('white_led', set_head_white_led)):
        try:
            write(0)
        except Exception as e:
            failed.append('%s (%s)' % (name, e))
            errnos.append(getattr(e, 'errno', None))
    if failed:
        if all(n == errno.ENOENT for n in errnos):
            code = errno.ENOENT
        else:
            code = next((n for n in errnos if n not in (None, errno.ENOENT)), errno.EIO)
        raise OSError(code, 'head emitters not turned off: %s' % ', '.join(failed))


def set_head_led_from_pulse(value: int) -> None:
    if value == 1072693248:
        set_head_mhs_laser(1023)


def set_head_mhs_laser(val: int) -> None:
    write_attr(SYSFS_GF_BASE + 'head/measure_laser', val)


def set_head_uv_led(val: int) -> None:
    write_attr(SYSFS_GF_BASE + 'head/uv_led', val)


def set_head_white_led(val: int) -> None:
    write_attr(SYSFS_GF_BASE + 'head/white_led', val)


def set_lid_led(level: int) -> None:
    if level < 0 or level > 255:
        raise ValueError('lid_led must be between 0 and 255, level: %s', level)
    write_attr('/sys/class/leds/lid_led/target', level)


__all__ = ['head_all_led_off', 'set_head_led_from_pulse', 'set_head_mhs_laser', 'set_head_uv_led',
           'set_head_white_led', 'set_lid_led']
