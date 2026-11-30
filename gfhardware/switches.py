"""
Copyright 2020 514 LLC d/b/a OpenGlow
Written by Scott Wiederhold
https://community.openglow.org
SPDX-License-Identifier:    MIT

Based on python-evdev
Copyright (c) 2012-2016 Georgi Valkov. All rights reserved.

"""
import errno
import logging
from time import sleep
import os
import select
import signal
from threading import Thread
from typing import Callable

from gfhardware._common import *
if os.getenv('REMOTE_DEBUG'):
    evdev = load_installed_extension('input.evdev')
else:
    from gfhardware.input import evdev

logger = logging.getLogger(LOGGER_NAME)


# The machine's switch device is the device tree's gpio-keys node, which the
# kernel names after it. The GRBL controller refuses a device of another name
# at the same path, and so does this reader.
SWITCH_DEVICE_NAME = 'switches'


class InputDevice(object):
    """
    A linux input device from which input events can be read.
    """
    __slots__ = ('path', 'fd')

    def __init__(self, dev, name: str = SWITCH_DEVICE_NAME):
        """
        Arguments
        ---------
        dev : str|bytes|PathLike
          Path to input device
        name : str
          The name the device must report (EVIOCGNAME). Another input
          device enumerated at the path would have its EV_SW codes read as
          the machine's switches, so a device of any other name, or one
          whose name cannot be read, is refused (OSError): nothing is read
          from it.
        """
        self.path = dev if not hasattr(dev, '__fspath__') else dev.__fspath__()
        self.fd = -1
        fd = os.open(dev, os.O_RDONLY | os.O_NONBLOCK)
        try:
            got = evdev.ioctl_EVIOCGNAME(fd)
        except OSError as e:
            os.close(fd)
            raise OSError(errno.ENODEV, '%s: the device name cannot be read (%s)' % (self.path, e))
        if got != name:
            os.close(fd)
            raise OSError(errno.ENODEV, "%s reports '%s', not the '%s' device" % (self.path, got, name))
        self.fd = fd

    def __del__(self):
        if hasattr(self, 'fd') and self.fd is not None:
            try:
                self.close()
            except OSError:
                pass

    def close(self):
        if self.fd > -1:
            try:
                os.close(self.fd)
            finally:
                self.fd = -1

    def read_loop(self) -> SwitchEvent:
        """
        Enter an endless :func:`select.select()` loop that yields input events.

        No EVIOCGRAB: other services (forgectrl's status endpoint) read this
        device concurrently, and exclusivity of button *meaning* comes from
        controller-mode selection (see the forgectrl contract,
        https://docs.forgefirm.org/technical/forgefirm/forgectrl/).
        """
        while True:
            r, w, x = select.select([self.fd], [], [], .1)
            if len(r) == 0:
                yield None
            else:
                for event in self.read():
                    yield event

    def read(self) -> SwitchEvent:
        """
        Read multiple input events from device. Return a generator object that
        yields :class:`InputEvent <evdev.events.InputEvent>` instances. Raises
        `BlockingIOError` if there are no available events at the moment.
        """
        # events -> [(sec, usec, type, code, val), ...]
        events = evdev.device_read_many(self.fd)

        for event in events:
            sec, usec, e_type, code, val = tuple(event)
            try:
                if e_type == 5:
                    code = InputSwitch(code)
                    val = True if int(val) == 1 else False
                elif e_type == 0:
                    code = SynCode(code)
            except ValueError:
                # A code this map does not know is not an event of ours;
                # it must not end the reader that carries the lid and the
                # button.
                logger.debug('ignoring unknown switch event %s/%s' % (e_type, code))
                continue
            yield SwitchEvent(sec, usec, e_type, code, val)

    def switch_states(self) -> dict:
        """
        Return current switch states.
        i.e. {<InputSwitch.DOOR1: 0>: True, <InputSwitch.DOOR2: 1>: False, ...}
        """
        active_switches = evdev.ioctl_EVIOCG_bits(self.fd, EventCode.EV_SW.value)
        switch_states = {}
        for switch in InputSwitch:
            switch_states[switch] = True if switch.value in active_switches else False
        return switch_states


def lid_closed(device: str = SWITCH_DEVICE) -> bool:
    """Is the lid closed right now?

    A one-shot read for callers that need the answer without running a
    SwitchMonitor thread (the camera privacy gate in gfhardware.cam). Reads
    SW_DOORS -- the series combination of both lid switches, the same signal
    the hardware safety chain uses -- so it cannot report closed while either
    switch says otherwise.

    Fails CLOSED: any error reading the device returns False. A caller that
    gates on this keeps the cameras dark rather than capturing on a bad read.
    """
    dev = None
    try:
        dev = InputDevice(device)
        return bool(dev.switch_states()[InputSwitch.SW_DOORS])
    except Exception:  # noqa: BLE001 - deliberately total: unreadable = not closed
        logger.warning('lid state unreadable; treating the lid as open')
        return False
    finally:
        if dev is not None:
            try:
                dev.close()
            except OSError:
                pass


class SwitchMonitor(Thread):
    """
    Switch Event Process Queue
    Responds to incoming WSS events for motion actions..
    """
    def __init__(self, input_dev: str, event_handler: Callable[[SwitchEvent], None]):
        """
        Initialize Switch Event Thread
        :param input_dev: Input Device object
        :type input_dev: str
        :param event_handler: Function to pass event object to
        :type event_handler: object
        """
        self._input_dev = InputDevice(input_dev)
        # The levels are read through a descriptor of their own. A level
        # read (EVIOCGSW) drops the switch events queued on the descriptor
        # it is made on (the kernel's evdev_handle_get_val flushes that
        # client's EV_SW queue), so made on the reader's descriptor it would
        # lose an edge that has arrived and is not read yet: a button press,
        # or the lid opening. Nothing reads this descriptor's own queue.
        self._level_dev = InputDevice(input_dev)
        self.stop = False
        self._event_handler = event_handler
        # daemon: the blocking evdev read_loop must never keep the process
        # alive after the service loop has died - a wedged interpreter that
        # cannot exit is invisible to the supervisor's respawn.
        Thread.__init__(self, daemon=True)

    def run(self) -> None:
        logger.debug('THREAD START')
        # The button press reaches the run loop only through this thread,
        # so it does not end on an exception: the fault is logged and the
        # read loop is entered again. A device that is gone (ENODEV, or a
        # descriptor no longer open, EBADF) never reads again: the process
        # is ended with its own SIGTERM, whose handler stops the machine,
        # and the supervisor safes the hardware and starts the client again.
        while not self.stop:
            try:
                for event in self._input_dev.read_loop():
                    if event is not None:
                        if event.type == 5:
                            self._event_handler(event)
                        elif event.type == 0 and event.code == SynCode.SYN_DROPPED:
                            logger.error('switch monitor dropped events: %s' % str(event))
                    if self.stop:
                        break
            except OSError as e:
                if e.errno in (errno.ENODEV, errno.EBADF):
                    logger.critical('the switch device is gone (%s): ending the client' % e)
                    os.kill(os.getpid(), signal.SIGTERM)
                    break
                logger.exception('switch monitor failed; restarting the read loop')
                sleep(0.5)
            except Exception:
                logger.exception('switch monitor failed; restarting the read loop')
                sleep(0.5)
        logger.debug('THREAD EXIT')

    def all_switches(self) -> dict:
        return self._level_dev.switch_states()


__all__ = ['SwitchMonitor', 'lid_closed']
