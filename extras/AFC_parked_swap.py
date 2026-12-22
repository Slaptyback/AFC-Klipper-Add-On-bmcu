# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# The steps here are ported, not new. Each block cites its source: AFC's own tool change
# (extras/AFC.py, extras/AFC_Toolchanger.py, extras/AFC_BMCU.py) and, for the dock and the
# background job, the BMCU-Klipper project by jarczakpawel, licensed under the GNU General
# Public License v3.0 or later. https://github.com/jarczakpawel/BMCU-Klipper
# The shape of a reactor background swap job also follows multiACE's ace_bg_swap.py (GPL-3.0).
"""Optional parked lane swap for the Snapmaker U1: `CHANGE_TOOL_PARKED` and its finish."""

from __future__ import annotations

import functools
import math
import sys
import traceback

import chelper

from configparser import Error as error
from extras.force_move import calc_move_time
from typing import Any, Callable, Dict, List, Optional, Set, Tuple, TYPE_CHECKING

if TYPE_CHECKING:
    from configfile import ConfigWrapper
    from gcode import GCodeCommand, GCodeDispatch
    from extras.AFC_logger import AFC_logger
    from extras.AFC_extruder import AFCExtruder
    from extras.AFC_lane import AFCLane
    from extras.AFC_utils import AFCGcmd

try: from extras.AFC_utils import ERROR_STR
except:
    error_str = f"Error when trying to import AFC_utils.ERROR_STR\n{traceback.format_exc()}"
    raise error(error_str)

try:
    from extras.AFC_lane import (
        AFCHomingPoints, AFCLaneState, AFCMoveWarning, AssistActive, MoveDirection, SpeedMode
    )
except:
    error_str = ERROR_STR.format(import_lib="AFC_lane", trace=traceback.format_exc())
    raise error(error_str)

try: from extras.AFC_stepper import TrapqAppendWrapper
except:
    error_str = ERROR_STR.format(import_lib="AFC_stepper", trace=traceback.format_exc())
    raise error(error_str)

try: from extras.AFC import State
except:
    error_str = ERROR_STR.format(import_lib="AFC", trace=traceback.format_exc())
    raise error(error_str)

# The finish looks at a running job this often, as BMCU-Klipper's wait on its background
# job does (manager.py:11050).
JOB_WAIT_POLL_S = 0.25
# Poll period for the park detector and for a job that was told to stop (BMCU-Klipper
# endpoints.py:5108, manager.py:9882).
SHORT_POLL_S = 0.05
# Poll period of the temperature wait (AFC.py:3050, _wait_for_temp_within_tolerance).
TEMP_POLL_S = 1.0
# BMCU-Klipper's budget for a background job (manager.py:9897-9915): unload_timeout 60 s,
# contact_timeout 45 s, u1_prestage_park_timeout 20 s and 10 s on top.
DEFAULT_JOB_TIMEOUT = 135.0

# The toolhead-free move, timing as multiACE's (ace_bg_swap.py:142, 165, 167, 379, 850):
# a move starts this far after the MCU's estimated print time,
SCHEDULE_DELAY = 0.250
# plus this margin after everything already scheduled for the stepper,
SCHEDULE_EPS = 0.050
# a motor that is off is switched on this long before its move,
ENABLE_LEAD = 0.100
# and a move is over this long after its last step, looked at this often.
MOVE_SETTLE = 0.30
MOVE_WAIT_POLL_S = 0.10
# While a print runs, the toolhead's print time leads the MCU's by up to its high buffer
# mark (the U1's toolhead.py:218, 453-460), and a move cannot start before it
PRINT_TIME_LEAD = 2.0
# How many chunks of one background move may be done again after the motor was switched
# off under them (design 5.4): one for every pick of another head a long move can meet
GUARD_RETRIES = 20
# What a move of known length without a sensor returns when its motor went off under it
CUT_SHORT = "cut short"
# After a stop request, how long a unit's method may take to return. Interface section 4
# has units poll should_stop inside their waits; the BMCU's longest wait between two polls
# is one request (AFC_BMCU.py REQUEST_TIMEOUT, 2 s). The module's own moves are waited for
# exactly, to the end of the chunk in flight.
STOP_WAIT_S = 10.0
# AFC_stepper.py:35
LARGE_TIME_OFFSET = 99999.9
# How far ViViD.unselect_lane turns the cam (AFC_vivid.py:274)
UNSELECT_DISTANCE = 50.0
# AFC gives up on the hub sensor after this many moves (AFC.py:1898)
HUB_ATTEMPTS = 20
# The feed into a docked head's gears, as multiACE grips there (ace_bg_swap.py:55, 128,
# 2045): at this speed and acceleration, in this many moves so a stop is seen between them
GEAR_FEED_SPEED = 5.0
GEAR_FEED_ACCEL = 300.0
GEAR_FEED_SEGMENTS = 4
# How far above the nozzle AFC's own tip forming takes a tip to cool: the defaults of
# [AFC_form_tip] cooling_tube_position and cooling_tube_length (AFC_form_tip.py:37-38)
COOLING_TUBE_POSITION = 35.0
COOLING_TUBE_LENGTH = 10.0

FEED_DOCKED = "docked"
FEED_FORWARD = "forward"

# Where the tip is formed (design 6.8): by AFC's own tip step with the head still picked
# up, or on the docked head, the move to the dock carrying the first retract
TIP_ATTACHED = "attached"
TIP_DOCKED = "docked"
# AFC's tip form opens with this retract at unloading_speed_start (AFC_form_tip.py:184)
OPENING_RETRACT = 15.0
# The kinds of entry in the docked tip form's move list: an extruder move, a pause, and a
# ramming toolhead's buffer taken back by the lane alone
TIP_MOVE = "move"
TIP_PAUSE = "pause"
TIP_BUFFER = "buffer"
# AFC's unload waits this long after each lane move that takes the buffer back (AFC.py:2305)
BUFFER_SETTLE_S = 0.5
# Klipper's homing samples an endstop this way (homing.py:8-10)
ENDSTOP_SAMPLE_TIME = 0.000015
ENDSTOP_SAMPLE_COUNT = 4
# Where a background move that ends on a sensor stops (interfaces section 12): in the MCU,
# which stops the stepper on the trip, or between chunks, where the host reads the sensor
SENSOR_STOP_MCU = "mcu"
SENSOR_STOP_CHUNKS = "chunks"
# How a move armed on a sensor was ended by the host before its end or a trip: the job was
# told to stop, or the motor was switched off under it
ENDED_STOPPED = "stopped"
ENDED_OFF = "off"
# The names AFC's own homing gives a lane stepper's endstops (AFC_stepper.py:507-511)
ENDSTOP_ALIASES = {"tool": "tool_start", "buffer": "buffer_advance"}

PHASE_IDLE = "idle"
PHASE_RELEASE = "release"
PHASE_PULL_BACK = "pull_back"
PHASE_FEED = "feed"
PHASE_READY = "ready"
PHASE_FINISH = "finish"
PHASE_DONE = "done"
PHASE_FAILED = "failed"
PHASE_CANCELLED = "cancelled"

RESULT_OK = "ok"
RESULT_FAILED = "failed"
RESULT_CANCELLED = "cancelled"
RESULT_REFUSED = "refused"

# Phases in which a job owns its lanes, its extruder and its units.
ACTIVE_PHASES = (PHASE_RELEASE, PHASE_PULL_BACK, PHASE_FEED, PHASE_READY, PHASE_FINISH)

PULL_BACK_METHOD = "parked_swap_pull_back"
FEED_METHOD = "parked_swap_feed"
PRE_TIP_METHOD = "parked_swap_pre_tip"
PRE_TIP_DOCKED_METHOD = "parked_swap_pre_tip_docked"
CLEAR_HEAD_METHOD = "parked_swap_clear_head"
ABORT_METHOD = "parked_swap_abort"
ENGAGE_METHOD = "parked_swap_engage"
TIME_BUDGET_METHOD = "parked_swap_time_budget"
REFUSAL_METHOD = "parked_swap_refusal"
GRIPPED_METHOD = "parked_swap_gripped"
GEAR_FOLLOWER_METHOD = "parked_swap_gear_follower"
FOREGROUND_FEED_METHOD = "parked_swap_feed_foreground"
CLEAR_ADVICE_METHOD = "parked_swap_clear_advice"
HOLDS_METHOD = "parked_swap_holds"

# AFC's commands that move a lane or a unit's steppers, refused for the units a running job
# holds (interfaces section 13): mux commands on the lane (AFC.py:410-414, AFC_lane.py:346-350),
# on the unit (AFC_vivid.py:89-91), and plain ones naming the lane (AFC_functions.py:215)
GUARDED_LANE_COMMANDS = ("LANE_MOVE", "LANE_UNLOAD", "HUB_LOAD", "AFC_SELECT_LANE")
GUARDED_UNIT_COMMANDS = ("AFC_UNSELECT_LANE",)
GUARDED_PLAIN_COMMANDS = ("AFC_LANE_RESET",)

# Built-in unit adapters, keyed by the unit's type and then by method name. An adapter is
# called as adapter(module, unit, *args) with the arguments of the unit method it stands
# for. The ViViD's are added at the end of this file, so AFC_vivid.py stays untouched.
BUILTIN_ADAPTERS: Dict[str, Dict[str, Callable[..., Any]]] = {}


def mcu_endstop_class() -> Optional[type]:
    """
    Klipper's MCU endstop class, from the `mcu` module klippy loads before any extra
    (klippy.py:12), without importing anything. The MCU stops a stepper only on an
    endstop of this class: a `PollingEndstopWrapper` (AFC_utils.py:429-440) and the U1
    head's clone of it are read by the host.

    :return type: the class, None when klippy's `mcu` module is not loaded
    """
    found = getattr(sys.modules.get("mcu"), "MCU_endstop", None)
    if isinstance(found, type):
        return found
    return None


class ForeignMove(Exception):
    """A move the module would make on a stepper a foreign move has claimed from the job."""


class InstanceWrap:
    """
    One method of one object replaced on that instance for a held window, and put back as
    it was. An instance attribute shadows the class's method, and every caller of the
    wrapped methods looks them up on the instance at the call (foreign-move findings 2).
    """

    def __init__(self, target: Any, attribute: str, label: str) -> None:
        """
        Keep what the attribute is now; nothing is replaced until `install`.

        :param target: the object
        :param attribute: the method's name
        :param label: what the object is called in a warning
        """
        self.target = target
        self.attribute = attribute
        self.label = label
        self.shadowed = attribute in vars(target)
        self.original: Any = getattr(target, attribute)
        self.wrapper: Any = None
        # False once removed: a wrapper someone kept, as Klipper keeps the enable line's
        # re-enable as a step callback (stepper_enable.py:56, 69), then calls the original
        self.active = False

    def install(self, wrapper: Callable[..., Any]) -> None:
        """
        :param wrapper: what the attribute becomes
        """
        self.wrapper = wrapper
        self.active = True
        setattr(self.target, self.attribute, wrapper)

    def remove(self) -> bool:
        """
        Put the attribute back as it was, only while it is still this wrapper.

        :return bool: False when someone replaced the wrapper since; that is left
        """
        self.active = False
        if vars(self.target).get(self.attribute) is not self.wrapper:
            return False
        if self.shadowed:
            setattr(self.target, self.attribute, self.original)
        else:
            delattr(self.target, self.attribute)
        return True


class RegistrySwap:
    """
    One entry of Klipper's G-code registry swapped for a held window and put back: a value
    of a mux command's table (`mux_commands[cmd][1][value]`) or a plain command's handler
    (`ready_gcode_handlers[cmd]`), as gcode.py stores them (u1-klipper gcode.py:133-177).
    """

    def __init__(self, table: Dict[Any, Any], key: Any, label: str) -> None:
        """
        Keep the entry as it is now; nothing is replaced until `install`.

        :param table: the registry's dict
        :param key: the entry's key
        :param label: what the entry is called in a warning
        """
        self.table = table
        self.key = key
        self.label = label
        self.original: Any = table[key]
        self.wrapper: Any = None

    def install(self, wrapper: Callable[..., Any]) -> None:
        """
        :param wrapper: what the entry becomes
        """
        self.wrapper = wrapper
        self.table[self.key] = wrapper

    def restore(self) -> bool:
        """
        Put the entry back, only while it is still this wrapper.

        :return bool: False when someone replaced the wrapper since; that is left
        """
        if self.table.get(self.key) is not self.wrapper:
            return False
        self.table[self.key] = self.original
        return True


class SensorMove:
    """How one move armed on a sensor ended (`ParkedStepperMover.sensor_move`)."""

    def __init__(self) -> None:
        """
        A move that has not run.
        """
        # mm the stepper really moved
        self.moved = 0.0
        # Print time of the trip, 0 when the sensor did not trip
        self.trigger_time = 0.0
        # mm from the start to the trip, and from the trip to where the stepper stopped
        self.to_trip = 0.0
        self.overshoot = 0.0
        # ENDED_STOPPED or ENDED_OFF when the host ended the move early, else empty
        self.ended = ""
        # Print time the motor went off, for ENDED_OFF
        self.off_at = 0.0
        # The MCU side's error, empty when there was none
        self.error = ""


class SensorStop:
    """The sensor a background leg ends on, as the stop in the MCU arms it."""

    def __init__(self, name: str, endstop: Any, triggered: bool, read: Callable[[], bool],
                 owner: Any, refusal: str, span: float = 0.0) -> None:
        """
        :param name: the leg's name in the job's `sensor_stops`
        :param endstop: AFC's endstop of the sensor, None when it has none
        :param triggered: True to stop on the trip, False on the clear
        :param read: the sensor as the host reads it
        :param owner: the AFC stepper object of the moved stepper, for its sync state
        :param refusal: why the leg runs in chunks, empty when it may stop in the MCU
        :param span: mm of one armed move, 0 for the whole leg in one
        """
        self.name = name
        self.endstop = endstop
        self.triggered = triggered
        self.read = read
        self.owner = owner
        self.refusal = refusal
        self.span = span
        # The job the leg is moved for, which keeps the stop it used and its budget
        self.job: Optional[ParkedSwapJob] = None


class ParkedStepperMover:
    """
    Moves a stepper that takes no part in the print without touching the toolhead: the
    stepper is put on a private motion queue, its move scheduled from the MCU's estimated
    print time plus a lead, its steps generated and its own queue put back. No toolhead
    flush, dwell or wait, so the printing head never stalls. Ported from multiACE's
    `_schedule_start`, `_ensure_enabled` and `queue_move` (ace_bg_swap.py:834-893), which
    run on the U1's Klipper. It drives a lane's stepper and can drive a docked head's
    extruder stepper the same way.
    """

    def __init__(self, printer: Any, logger: Any) -> None:
        """
        Take what the private motion queues are made with (ace_bg_swap.py:244-249).

        :param printer: the Klipper printer object
        :param logger: AFC's logger
        """
        self.printer = printer
        self.reactor = printer.get_reactor()
        self.logger = logger
        self.ffi_main, self.ffi_lib = chelper.get_ffi()
        self.trapq_append_fn = self.ffi_lib.trapq_append
        self.trapq_finalize_moves = self.ffi_lib.trapq_finalize_moves
        # The U1's trapq_append takes one argument more (AFC_stepper.py:39-90)
        self.append_wrapper = TrapqAppendWrapper()
        # One private queue and one private kinematics per stepper, by stepper name
        self.queues: Dict[str, Tuple[Any, Any]] = {}
        # Print time at which each stepper's last move ends, by stepper name
        self.last_end: Dict[str, float] = {}
        # The latest print time any enable line change is scheduled for, by stepper name
        self.line_time: Dict[str, float] = {}
        # Every enable line change seen, as (print time, enabled), by stepper name
        self.line_events: Dict[str, List[Tuple[float, bool]]] = {}
        # The largest lead of the toolhead's print time over the MCU's seen so far
        self.max_lead = PRINT_TIME_LEAD
        # Steppers on a move armed on a sensor: a stepper on two armed trsyncs shuts the
        # MCU down (trsync.c:89-90), and a move queued behind an armed one would be dropped
        # with it on the trip unseen by the host
        self.armed: Set[str] = set()
        # True while the mover swaps a stepper's queue for its own move: the held window's
        # set_trapq wrapper lets these calls through (`AFCParkedSwap._hold`)
        self.own_call = False
        # Steppers a foreign move has claimed from a job, by name, with why: no move of the
        # module is queued on them until the job's window ends (`AFCParkedSwap._foreign_move`)
        self.claimed: Dict[str, str] = {}
        # Foreign calls let through and still running, by stepper name
        self.foreign_running: Dict[str, int] = {}

    def unsupported(self) -> str:
        """
        Whether this Klipper can run the move. A Klipper with `motion_queuing` generates
        steps from its own flush (AFC_stepper.py:226-232) and has no `generate_steps` on
        the stepper, so a queue cannot be borrowed and given back in one go there.

        :return str: why the move cannot run, empty when it can
        """
        if self.printer.lookup_object("motion_queuing", None) is not None:
            return ("this Klipper generates steps through motion_queuing, the parked moves "
                    "of a stepper unit need the Snapmaker U1's Klipper")
        return ""

    def _private(self, name: str) -> Tuple[Any, Any]:
        """
        A stepper's own private queue and kinematics, made on first use. They are not
        shared: the kinematics remembers the time its steps were last generated up to and
        skips every move that ends by then (itersolve.c:149-156), so a second stepper
        moved over the same time on a shared kinematics would get no steps at all.
        multiACE has one pair because it never moves two steppers over the same time.
        The first use also starts watching the stepper's enable line.

        :param name: stepper name
        :return tuple: the stepper's private trapq and stepper kinematics
        """
        if name not in self.queues:
            trapq = self.ffi_main.gc(self.ffi_lib.trapq_alloc(), self.ffi_lib.trapq_free)
            kinematics = self.ffi_main.gc(self.ffi_lib.cartesian_stepper_alloc(b'x'),
                                          self.ffi_lib.free)
            self.queues[name] = (trapq, kinematics)
            enable = self.printer.lookup_object('stepper_enable').lookup_enable(name)
            enable.register_state_callback(
                lambda print_time, is_enable: self._note_enable(name, print_time, is_enable))
        return self.queues[name]

    def _note_enable(self, name: str, print_time: float, is_enable: bool) -> None:
        """
        A stepper's enable line changed, by this module or by anyone else (the state
        callback of stepper_enable.py:52-66). The host flips at once, the pin at
        `print_time`. The time is kept twice: as the latest change, because the pin's
        commands go out in order of their time (`minclock`, mcu.py:394-398) and one
        scheduled earlier than the last would reach the MCU late and shut it down
        ("Timer too close", sched.c:91-95); and as an event, so a move can tell whether its
        motor was off for any part of it.

        :param name: stepper name
        :param print_time: when the pin changes
        :param is_enable: True for on
        """
        self.line_time[name] = max(self.line_time.get(name, 0.), print_time)
        self.line_events.setdefault(name, []).append((print_time, is_enable))

    def _schedule_start(self, toolhead: Any, name: str) -> float:
        """
        When the next move of a stepper may start: after everything the toolhead's flush
        may already have sent, after now with a margin, after the stepper's own previous
        move (ace_bg_swap.py:834-842), and late enough that its enable can follow the last
        change already scheduled on its enable line. The toolhead's print time must stay
        in this: while a print runs the U1's toolhead only sends steps to the MCU when it
        processes its own moves, up to its print time (toolhead.py:346-365, 477-486), and
        steps queued for an earlier time would wait for the next such flush, which nothing
        promises to come before they are due. The lead of that print time over the MCU's
        is measured here, for the time budgets.

        :param toolhead: the Klipper toolhead, read only
        :param name: stepper name
        :return float: print time of the start
        """
        est = toolhead.mcu.estimated_print_time(self.reactor.monotonic())
        lead = toolhead.print_time - est
        if lead > self.max_lead:
            self.max_lead = lead
            self.logger.debug(f"Parked swap: the toolhead's print time leads the MCU's by "
                              f"{lead:.2f}s, background moves are now budgeted with that lead")
        return float(max(toolhead.print_time, getattr(toolhead, 'step_gen_time', 0.),
                         est + SCHEDULE_DELAY, self.last_end.get(name, 0.),
                         self.line_time.get(name, 0.) + ENABLE_LEAD) + SCHEDULE_EPS)

    def _ensure_enabled(self, toolhead: Any, stepper_name: str, print_time: float) -> bool:
        """
        Switch a stepper's motor on just before its move when it is off, and leave it on
        (ace_bg_swap.py:844-852). The switch-on is never scheduled before a change already
        on its enable line, nor before the toolhead's print time: AFC schedules its own
        changes there (stepper_enable.py:99-110), so this one cannot come after them out of
        order.

        :param toolhead: the Klipper toolhead, read only
        :param stepper_name: stepper name
        :param print_time: print time of the move's start
        :return bool: True when the motor had to be switched on
        """
        enable = self.printer.lookup_object('stepper_enable').lookup_enable(stepper_name)
        if not enable.is_motor_enabled():
            self.own_call = True
            try:
                enable.motor_enable(max(print_time - ENABLE_LEAD, toolhead.print_time,
                                        self.line_time.get(stepper_name, 0.)))
            finally:
                self.own_call = False
            return True
        return False

    def cut_short(self, stepper_name: str, start: float, end: float) -> bool:
        """
        Whether a move was cut short by its motor being off for any part of it: off when
        it started, or switched off before it ended. A motor that was switched off and on
        again inside the move lost the steps between (AFC's handler of a pick does both,
        AFC_functions.py:670, 696), and one switched off only after the move's end lost
        nothing. Changes older than this move are forgotten, all but the last.

        :param stepper_name: stepper name
        :param start: print time of the move's start
        :param end: print time of the move's end
        :return bool: True when the motor was off during the move
        """
        events = sorted(self.line_events.get(stepper_name, []))
        on = True
        cut = False
        before: List[Tuple[float, bool]] = []
        for time, is_enable in events:
            if time <= start:
                on = is_enable
                before = [(time, is_enable)]
            elif (time < end
                  and not is_enable):
                cut = True
        self.line_events[stepper_name] = before + [event for event in events
                                                   if event[0] > start]
        return cut or not on

    def enable_motor(self, stepper: Any) -> None:
        """
        Switch a stepper's motor on for a time a move could start at, as `_ensure_enabled`
        switches it on before a move: after the last move and the last change on its line.

        :param stepper: the MCU stepper
        """
        name = stepper.get_name()
        if name in self.claimed:
            return
        self._private(name)
        toolhead = self.printer.lookup_object('toolhead')
        self._ensure_enabled(toolhead, name, self._schedule_start(toolhead, name))

    def disable_motor(self, stepper: Any) -> None:
        """
        Switch a stepper's motor off after its last move, as a stock unload ends with
        `do_enable(False)` (AFC.py:2495, 2504). That call makes the toolhead dwell
        (stepper_enable.py:99-110), so the enable line is scheduled directly, for a time
        a move could start at: after the last move, after the last change on the line and
        after the toolhead's print time.

        :param stepper: the MCU stepper
        """
        name = stepper.get_name()
        if name in self.claimed:
            # A foreign move has the stepper now; its enable line is no longer the job's
            return
        self._private(name)
        enable = self.printer.lookup_object('stepper_enable').lookup_enable(name)
        if not enable.is_motor_enabled():
            return
        toolhead = self.printer.lookup_object('toolhead')
        self.own_call = True
        try:
            enable.motor_disable(self._schedule_start(toolhead, name))
        finally:
            self.own_call = False

    def moving(self) -> bool:
        """
        Whether a move this module queued can still be running, by the same measure its
        own wait ends on (`wait_move`).

        :return bool: True until every queued move has ended and settled
        """
        if not self.last_end:
            return False
        toolhead = self.printer.lookup_object('toolhead')
        last = max(self.last_end.values())
        est = toolhead.mcu.estimated_print_time(self.reactor.monotonic())
        return bool(est < last + MOVE_SETTLE + MOVE_WAIT_POLL_S)

    def queue_move(self, stepper: Any, dist: float, speed: float,
                   accel: float) -> Tuple[float, float, bool]:
        """
        Schedule one move of a stepper (ace_bg_swap.py:854-893). Atomic within the reactor:
        the stepper's own queue and kinematics are back before this returns.

        :param stepper: the MCU stepper
        :param dist: distance in mm, negative to reverse
        :param speed: mm/s
        :param accel: mm/s^2
        :return tuple: print time of the start, of the end, and whether the motor had to
            be switched on
        """
        toolhead = self.printer.lookup_object('toolhead')
        start = self._schedule_start(toolhead, stepper.get_name())
        end, enabled_now = self._queue_at(toolhead, stepper, start, dist, speed, accel)
        return start, end, enabled_now

    def queue_moves(self, steppers: List[Any], dist: float, speed: float,
                    accel: float) -> Tuple[float, float]:
        """
        Schedule the same move on several steppers for the same start time, so they turn
        in step, as a lane synced to its extruder does in a stock load. multiACE couples
        two motors the same way, both started in one reactor step (ace_bg_swap.py:1997-2012).
        Each stepper moves on its own private queue and kinematics.

        :param steppers: the MCU steppers
        :param dist: distance in mm, negative to reverse
        :param speed: mm/s
        :param accel: mm/s^2
        :return tuple: print time of the common start and of the end
        """
        toolhead = self.printer.lookup_object('toolhead')
        start = max(self._schedule_start(toolhead, stepper.get_name())
                    for stepper in steppers)
        end = start
        for stepper in steppers:
            end, _ = self._queue_at(toolhead, stepper, start, dist, speed, accel)
        return start, end

    def _queue_at(self, toolhead: Any, stepper: Any, start: float, dist: float, speed: float,
                  accel: float) -> Tuple[float, bool]:
        """
        Put one move of a stepper on its private queue at a given start time and generate
        its steps (ace_bg_swap.py:858-892). Whatever happens in between, the stepper's own
        queue, kinematics and position are put back. The swap is marked as the mover's own
        (`own_call`) for the held window's wrapper, and a stepper a foreign move has claimed
        is refused (`ForeignMove`).

        :param toolhead: the Klipper toolhead, only told that an MCU has moves queued
        :param stepper: the MCU stepper
        :param start: print time of the start
        :param dist: distance in mm, negative to reverse
        :param speed: mm/s
        :param accel: mm/s^2
        :return tuple: print time of the end, and whether the motor had to be switched on
        """
        name = stepper.get_name()
        if name in self.claimed:
            raise ForeignMove(self.claimed[name])
        if name in self.armed:
            error_str = f"a move of {name} was queued while it is armed on a sensor"
            raise ValueError(error_str)
        if (speed <= 0
            or accel <= 0):
            error_str = f"a move of {name} needs a speed and an acceleration above 0"
            raise ValueError(error_str)
        axis_r, accel_t, cruise_t, cruise_v = calc_move_time(dist, speed, accel)
        end = start + accel_t + cruise_t + accel_t
        trapq, kinematics = self._private(name)
        enabled_now = self._ensure_enabled(toolhead, name, start)

        self.own_call = True
        try:
            prev_pos = stepper.get_commanded_position()
            prev_sk = stepper.set_stepper_kinematics(kinematics)
            prev_trapq = stepper.set_trapq(trapq)
            try:
                stepper.set_position((0., 0., 0.))
                self.append_wrapper.trapq_append(self.trapq_append_fn, trapq, start, accel_t,
                                                 cruise_t, accel_t, 0., 0., 0., axis_r, 0., 0.,
                                                 0., cruise_v, accel)
                stepper.generate_steps(end)
                self.trapq_finalize_moves(trapq, end + LARGE_TIME_OFFSET,
                                          end + LARGE_TIME_OFFSET)
            finally:
                stepper.set_trapq(prev_trapq)
                stepper.set_stepper_kinematics(prev_sk)
                stepper.set_position((prev_pos, 0., 0.))
        finally:
            self.own_call = False
        # Keep the MCU flush running past these steps even when the toolhead is idle
        toolhead.note_mcu_movequeue_activity(end)
        self.last_end[name] = end
        return end, enabled_now

    def off_during(self, stepper_name: str, start: float, end: float) -> Optional[float]:
        """
        When a stepper's motor went off during a move, by the rule of `cut_short`, which
        forgets nothing here.

        :param stepper_name: stepper name
        :param start: print time of the move's start
        :param end: print time of the move's end
        :return float: print time it went off, the start when it was off then, None when
            it was on for the whole move
        """
        events = sorted(self.line_events.get(stepper_name, []))
        on = True
        for time, is_enable in events:
            if time <= start:
                on = is_enable
        if not on:
            return start
        for time, is_enable in events:
            if (time > start
                and time < end
                and not is_enable):
                return float(time)
        return None

    def sensor_move(self, stepper: Any, endstop: Any, dist: float, speed: float, accel: float,
                    triggered: bool, should_stop: Callable[[], bool]) -> SensorMove:
        """
        One move that the MCU stops on a sensor, without the toolhead (findings 7.3): the
        sensor's endstop is armed with `home_start` (mcu.py:324-335) for the move's start,
        sampled once a step as Klipper's homing samples it (`_calc_endstop_rate`,
        homing.py:51-62), and the move queued in the same reactor step. The wait is the
        reactor's alone, in short pauses on the trip's completion. A stop request or the
        motor switched off under the move ends it at the next trsync report with
        `home_wait` at the present time (mcu.py:185-190); `home_wait` always runs, as it
        disarms the endstop and puts the MCU's real position back in the stepper
        (mcu.py:215-224, stepper.py:192-217). The distance is read from the MCU's
        position, the trip point from the stepper's history (stepper.py:166-170). A move
        that ended early leaves its planned end as the stepper's last end, so the next
        move of that stepper starts after it (stepcompress.c:808, `_schedule_start`). An
        error from the MCU side ("Communication timeout during homing", mcu.py:340-342)
        is returned, not raised: the MCU has stopped the stepper, and nothing pauses.

        :param stepper: the MCU stepper, the endstop's only one
        :param endstop: AFC's MCU endstop of the sensor
        :param dist: the most to move in mm, negative to reverse
        :param speed: mm/s
        :param accel: mm/s^2
        :param triggered: True to stop on the trip, False on the clear
        :param should_stop: the job's stop poll
        :return SensorMove: how the move ended
        """
        toolhead = self.printer.lookup_object('toolhead')
        name = stepper.get_name()
        if name in self.claimed:
            raise ForeignMove(self.claimed[name])
        if name in self.armed:
            error_str = f"{name} is already on a move armed on a sensor"
            raise ValueError(error_str)
        result = SensorMove()
        start = self._schedule_start(toolhead, name)
        step_dist = stepper.get_step_dist()
        start_pos = stepper.get_mcu_position()
        try:
            done = endstop.home_start(start, ENDSTOP_SAMPLE_TIME, ENDSTOP_SAMPLE_COUNT,
                                      step_dist / speed, triggered)
        except Exception as e:
            # Klipper's homing does not disarm after a failed home_start either
            # (homing.py:87-92)
            result.error = f"the sensor could not be armed: {e}"
            return result
        end = start
        stop_at: Optional[float] = None
        try:
            end, _ = self._queue_at(toolhead, stepper, start, dist, speed, accel)
            self.armed.add(name)
            stop_at = end
            while not done.test():
                now = self.reactor.monotonic()
                est = toolhead.mcu.estimated_print_time(now)
                if est >= end:
                    break
                if should_stop():
                    result.ended = ENDED_STOPPED
                    stop_at = max(est, start)
                    break
                off = self.off_during(name, start, end)
                if off is not None:
                    result.ended = ENDED_OFF
                    result.off_at = off
                    stop_at = max(est, start)
                    break
                done.wait(now + MOVE_WAIT_POLL_S)
        finally:
            # A move that could not be queued is disarmed at once
            stop = toolhead.mcu.estimated_print_time(self.reactor.monotonic())
            if stop_at is not None:
                stop = stop_at
            try:
                result.trigger_time = float(endstop.home_wait(stop))
            except Exception as e:
                result.error = str(e)
            self.armed.discard(name)
        halt_pos = stepper.get_mcu_position()
        moved = abs(halt_pos - start_pos) * step_dist
        stop_time = min(stop, end)
        if result.trigger_time > 0:
            trip_pos = stepper.get_past_mcu_position(result.trigger_time)
            result.to_trip = abs(trip_pos - start_pos) * step_dist
            result.overshoot = abs(halt_pos - trip_pos) * step_dist
            stop_time = result.trigger_time
        elif result.ended == ENDED_OFF:
            # The steps after the motor went off moved no filament
            before_off = abs(stepper.get_past_mcu_position(result.off_at) - start_pos)
            moved = min(moved, before_off * step_dist)
        result.moved = moved
        # Forget the enable line's changes before this move
        self.cut_short(name, start, end)
        self.wait_end(stop_time + MOVE_SETTLE)
        return result

    def wait_handed_back(self, steppers: List[Any], lines: bool = False) -> None:
        """
        Wait until every move of these steppers has ended as planned. A move armed on a
        sensor and ended early keeps sending its planned steps, which the MCU drops, and
        the stepper's reset follows them (stepcompress.c:559-568, 808): a move anyone else
        queued for an earlier time would reach the MCU behind the reset and too late. This
        is waited for before the steppers are left to AFC. With `lines`, every change
        scheduled on their enable lines is waited for too, so a write made after can only
        come after it (mcu.py:394-398).

        :param steppers: the MCU steppers
        :param lines: also wait for the enable lines' last changes
        """
        end = 0.0
        for stepper in steppers:
            name = stepper.get_name()
            end = max(end, self.last_end.get(name, 0.0))
            if lines:
                end = max(end, self.line_time.get(name, 0.0))
        self.wait_move(end)

    def wait_end(self, end: float) -> None:
        """
        Wait, with the reactor only, until the MCU's estimated print time has passed a
        move's end.

        :param end: print time of the move's end
        """
        toolhead = self.printer.lookup_object('toolhead')
        while toolhead.mcu.estimated_print_time(self.reactor.monotonic()) < end:
            self.reactor.pause(self.reactor.monotonic() + MOVE_WAIT_POLL_S)

    def wait_move(self, end: float) -> None:
        """
        Wait, with the reactor only, until a move is over (ace_bg_swap.py:378-381).

        :param end: print time of the move's end
        """
        toolhead = self.printer.lookup_object('toolhead')
        while toolhead.mcu.estimated_print_time(self.reactor.monotonic()) < end + MOVE_SETTLE:
            self.reactor.pause(self.reactor.monotonic() + MOVE_WAIT_POLL_S)

    def move_time(self, dist: float, speed: float, accel: float) -> float:
        """
        How long one move can take from its scheduling to the end of its wait, while a
        print runs: it cannot start before the toolhead's print time, which leads the
        MCU's by up to `PRINT_TIME_LEAD` or the largest lead measured since, and its wait
        ends on the MCU's time.

        :param dist: distance in mm
        :param speed: mm/s
        :param accel: mm/s^2
        :return float: seconds
        """
        _, accel_t, cruise_t, _ = calc_move_time(dist, speed, accel)
        return (self.max_lead + SCHEDULE_EPS + accel_t + cruise_t + accel_t + MOVE_SETTLE
                + MOVE_WAIT_POLL_S)


class ParkedSwapJob:
    """One extruder's parked swap: its lanes, its phase and how it ended."""

    def __init__(self, key: str, extruder: Optional[AFCExtruder], outgoing: Optional[AFCLane],
                 incoming: Optional[AFCLane], feed_position: str,
                 tip_form: str = TIP_ATTACHED) -> None:
        """
        Start a record in the release phase.

        :param key: the extruder's name as written in `[AFC_parked_swap]`
        :param extruder: the extruder, None on a record that only notes a refusal
        :param outgoing: lane leaving the head, None on a refusal record
        :param incoming: lane entering the head
        :param feed_position: `docked` or `forward`
        :param tip_form: `attached` or `docked`, where this swap forms its tip
        """
        self.key = key
        self.extruder: Any = extruder
        self.outgoing: Any = outgoing
        self.incoming: Any = incoming
        self.feed_position = feed_position
        self.tip_form = tip_form
        # Seconds the docked tip form and unload need in the job, 0 when attached
        self.tip_form_time = 0.0
        self.phase = PHASE_RELEASE
        self.result = ""
        self.error = ""
        # True from the moment the greenlet is registered until it returns
        self.running = False
        # Why the job was told to stop, empty while it may go on
        self.stop_reason = ""
        self.cancelled = False
        # False once the finish picks the head up itself
        self.docked = True
        # True once a pick with no finish before it has started waiting for the job
        self.picked = False
        self.started_in_print = False
        # A background failure waits here until the finish command reports it
        self.report_at_finish = False
        # True once the failure has been raised as a lane error
        self.reported = False
        # The lane the current background step moves
        self.active_lane: Any = None
        # Stage 3: filament already fed past the head's sensor, taken off tool_stn
        self.gear_fed = 0.0
        # True once the unit has taken the prestaged filament up in the finish
        self.engaged = False
        # True once the docked feed has left the incoming lane at the head's sensor
        self.prestaged = False
        # True when the print the job ran in was cancelled
        self.print_cancelled = False
        # Why a ready job is being closed while its lane is pulled back in the background
        self.close_reason = ""
        # The outgoing lane's "tool unloaded" light, owed since the background pull-back
        self.led_pending = False
        # What the background work is doing, for a refused AFC command
        self.doing = ""
        # How each leg that ends on a sensor stopped: "mcu", or "chunks: " and why
        self.sensor_stops: Dict[str, str] = {}
        # Seconds the job's budget grew by, for legs that fell back to chunks as they ran
        self.extra_time = 0.0
        # The held window (interfaces section 13): the Klipper steppers the job moves, by
        # name, the methods wrapped on them, the G-code registry entries swapped, and the
        # foreign move that claimed them, empty while none has
        self.held: Dict[str, Any] = {}
        self.wraps: List[InstanceWrap] = []
        self.swaps: List[RegistrySwap] = []
        self.foreign = ""
        # AFC's own do_enable calls on a held AFC stepper object, held back until the
        # hand-back: the object and the last state asked for, by its MCU stepper's name
        self.enable_asked: Dict[str, Tuple[Any, bool]] = {}

    def get_status(self) -> Dict[str, Any]:
        """
        The job as the status object shows it.

        :return dict: phase, the two lane names, result, error text, feed position, the
            mm fed into the head's gears, where the tip is formed and the seconds the
            docked tip form needs
        """
        outgoing = None
        if self.outgoing is not None:
            outgoing = self.outgoing.name
        incoming = None
        if self.incoming is not None:
            incoming = self.incoming.name
        return {"phase": self.phase, "outgoing": outgoing, "incoming": incoming,
                "result": self.result, "error": self.error,
                "feed_position": self.feed_position, "gear_fed": self.gear_fed,
                "tip_form": self.tip_form, "tip_form_time": self.tip_form_time}


class AFCParkedSwap:
    """
    The parked lane swap. A lane change on a head with several lanes is split in three: the
    release with the head still picked up, a background job while another head prints, and
    the finish at the head's next pick. The stock `T<n>` stays in the file as the fallback.
    """

    def __init__(self, config: ConfigWrapper) -> None:
        """
        Read the `[AFC_parked_swap]` section and register the commands.

        :param config: ConfigWrapper for the section
        """
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        # Any: AFC.py leaves several of the attributes written here untyped (inferred None)
        self.afc: Any = self.printer.load_object(config, 'AFC')
        self.gcode: GCodeDispatch = self.printer.load_object(config, 'gcode')
        self.logger: AFC_logger = self.afc.logger

        self.enabled: bool = config.getboolean("enabled", True)
        self.extruders: List[str] = [name.strip() for name in config.get("extruders").split(",")
                                     if name.strip()]
        if not self.extruders:
            error_str = "[AFC_parked_swap] extruders must name at least one AFC extruder"
            raise error(error_str)
        self.dock_command: str = config.get("dock_command", "PARK_{EXTRUDER}")
        # Limits as BMCU-Klipper's u1_prestage_park_timeout (endpoints.py:5403)
        self.dock_timeout: float = config.getfloat("dock_timeout", 20.0, minval=1.0, maxval=60.0)
        self.job_timeout: float = config.getfloat("job_timeout", DEFAULT_JOB_TIMEOUT, above=0.0)
        # A selector cam is turned toward its switch in moves of this length, the switch
        # read between them
        self.selector_chunk: float = config.getfloat("selector_chunk", 5.0, above=0.0)

        printer_config = config.getsection("printer")
        defaults: Dict[str, Any] = {
            "feed_position": config.get("feed_position", FEED_DOCKED),
            "forward_distance": config.getfloat("forward_distance", 150.0, above=0.0),
            "forward_speed": config.getfloat("forward_speed",
                                             printer_config.getfloat("max_velocity"), above=0.0),
            "forward_accel": config.getfloat("forward_accel",
                                             printer_config.getfloat("max_accel"), above=0.0),
            "gear_feed_distance": config.getfloat("gear_feed_distance", 0.0, minval=0.0),
            "far_chunk": config.getfloat("far_chunk", 0.0, minval=0.0),
            "tip_form": config.get("tip_form", TIP_ATTACHED),
            "purge_cmd": config.get("purge_cmd", "").strip(),
            "sensor_stop": config.get("sensor_stop", SENSOR_STOP_MCU),
        }
        self.options: Dict[str, Dict[str, Any]] = {}
        for name in self.extruders:
            self.options[name] = self._read_options(config, name, defaults)
        # Where each extruder forms its tip as the status object shows it: a configured
        # `docked` the start-up check refuses reads `attached`
        self.tip_form_status: Dict[str, str] = {name: TIP_ATTACHED for name in self.extruders}
        # The purge command each extruder's finish uses: the configured one once start-up has
        # found it, empty for AFC's own poop command
        self.purge_cmd_effective: Dict[str, str] = {name: "" for name in self.extruders}

        self.jobs: Dict[str, ParkedSwapJob] = {}
        self.mover = ParkedStepperMover(self.printer, self.logger)
        # The lanes whose AFC commands a running job refuses, by name, and the plain
        # commands swapped for them (`_guard_commands`)
        self.guarded_lanes: Dict[str, ParkedSwapJob] = {}
        self.plain_swaps: Dict[str, RegistrySwap] = {}

        self.printer.register_event_handler("klippy:ready", self._handle_ready)
        self.printer.register_event_handler("klippy:disconnect", self._handle_disconnect)
        # Sent before the cancel's own CANCEL_PRINT, which waits for the G-code lock this
        # module may hold while it waits for a job (pause_resume.py:43-46)
        self.printer.register_event_handler("pause_resume:cancel", self._handle_print_cancel)
        # The same event AFC's own _handle_activate_extruder is tied to (AFC.py:108)
        self.printer.register_event_handler("extruder:activate_extruder",
                                            self._handle_activate_extruder)

        self.gcode.register_command("CHANGE_TOOL_PARKED", self.cmd_CHANGE_TOOL_PARKED,
                                    desc=self.cmd_CHANGE_TOOL_PARKED_help)
        self.gcode.register_command("CHANGE_TOOL_PARKED_FINISH",
                                    self.cmd_CHANGE_TOOL_PARKED_FINISH,
                                    desc=self.cmd_CHANGE_TOOL_PARKED_FINISH_help)
        self.gcode.register_command("AFC_PARKED_SWAP_STATUS", self.cmd_AFC_PARKED_SWAP_STATUS,
                                    desc=self.cmd_AFC_PARKED_SWAP_STATUS_help)
        self.gcode.register_command("AFC_PARKED_SWAP_CANCEL", self.cmd_AFC_PARKED_SWAP_CANCEL,
                                    desc=self.cmd_AFC_PARKED_SWAP_CANCEL_help)

    def _read_options(self, config: ConfigWrapper, name: str,
                      defaults: Dict[str, Any]) -> Dict[str, Any]:
        """
        Read one extruder's options: a key with the extruder's name appended overrides the
        section's value for that extruder.

        :param config: ConfigWrapper for the section
        :param name: extruder name as written in `extruders`
        :param defaults: the section's own values
        :return dict: feed_position, forward_distance, forward_speed, forward_accel,
            gear_feed_distance, far_chunk, tip_form, purge_cmd and sensor_stop for this
            extruder
        """
        options: Dict[str, Any] = {
            "feed_position": config.get(f"feed_position_{name}", defaults["feed_position"]),
            "forward_distance": config.getfloat(f"forward_distance_{name}",
                                                defaults["forward_distance"], above=0.0),
            "forward_speed": config.getfloat(f"forward_speed_{name}",
                                             defaults["forward_speed"], above=0.0),
            "forward_accel": config.getfloat(f"forward_accel_{name}",
                                             defaults["forward_accel"], above=0.0),
            "gear_feed_distance": config.getfloat(f"gear_feed_distance_{name}",
                                                  defaults["gear_feed_distance"], minval=0.0),
            "far_chunk": config.getfloat(f"far_chunk_{name}", defaults["far_chunk"],
                                         minval=0.0),
            "tip_form": config.get(f"tip_form_{name}", defaults["tip_form"]),
            "purge_cmd": config.get(f"purge_cmd_{name}", defaults["purge_cmd"]).strip(),
            "sensor_stop": config.get(f"sensor_stop_{name}", defaults["sensor_stop"]),
        }
        if options["feed_position"] not in (FEED_DOCKED, FEED_FORWARD):
            error_str = (f"[AFC_parked_swap] feed_position for {name} must be {FEED_DOCKED} or "
                         f"{FEED_FORWARD}, not {options['feed_position']}")
            raise error(error_str)
        if options["tip_form"] not in (TIP_ATTACHED, TIP_DOCKED):
            error_str = (f"[AFC_parked_swap] tip_form for {name} must be {TIP_ATTACHED} or "
                         f"{TIP_DOCKED}, not {options['tip_form']}")
            raise error(error_str)
        if options["sensor_stop"] not in (SENSOR_STOP_MCU, SENSOR_STOP_CHUNKS):
            error_str = (f"[AFC_parked_swap] sensor_stop for {name} must be {SENSOR_STOP_MCU} "
                         f"or {SENSOR_STOP_CHUNKS}, not {options['sensor_stop']}")
            raise error(error_str)
        return options

    # Events

    def _handle_ready(self) -> None:
        """
        Start-up checks: every configured extruder must exist, and a tip forming
        temperature is warned about because it is the one place AFC's own tip step writes
        a heater target.
        """
        known: List[str] = []
        for extruder in self.afc.tools.values():
            known.append(extruder.name)
            known.append(extruder.th_extruder_name)
        for name in self.extruders:
            if name not in known:
                self.logger.warning(f"AFC_parked_swap: extruder {name} is not an AFC extruder, "
                                    "no parked swap will run on it")
        for extruder in self.afc.tools.values():
            key = self._extruder_key(extruder)
            if key is None:
                continue
            if self.options[key]["gear_feed_distance"] <= 0:
                continue
            if self.options[key]["feed_position"] == FEED_FORWARD:
                self.logger.warning(f"AFC_parked_swap: gear_feed_distance for {key} is ignored, "
                                    "its feed_position is forward and the head is picked up "
                                    "when it is fed")
                continue
            reason = self._gear_feed_refusal(key, extruder)
            if reason:
                self.logger.warning(f"AFC_parked_swap: {reason}. Every parked swap on {key} "
                                    "is refused until it is.")
        reason = self._tip_temperature_refusal()
        if reason:
            self.logger.warning(f"AFC_parked_swap: {reason}. Every parked swap is refused "
                                "while it is set: set toolchange_temp to 0 to leave every "
                                "temperature to the print.")
        vivids: List[Any] = []
        for lane in self.afc.lanes.values():
            unit = lane.unit_obj
            if (str(getattr(unit, "type", "")) == "ViViD"
                and unit not in vivids):
                vivids.append(unit)
        for unit in vivids:
            reason = self._vivid_heads_refusal(unit)
            if reason:
                self.logger.warning(f"AFC_parked_swap: {reason}. No parked swap runs on its "
                                    "lanes.")
        for name in self.extruders:
            self.tip_form_status[name] = self._startup_tip_form(name)
            self.purge_cmd_effective[name] = self._startup_purge_cmd(name)

    def _startup_purge_cmd(self, key: str) -> str:
        """
        The start-up check of an extruder's `purge_cmd`: the G-code command it names must
        exist, tested as AFC tests a configured macro (`check_macro_present`,
        AFC_functions.py:377-393, used at AFC_functions.py:405 and AFC_lane.py:1517) on the
        command's name in upper case, as Klipper reads it (gcode.py:214). One that does not
        reads as empty, with one warning, and the finish purges with AFC's own poop command.

        :param key: configured extruder name
        :return str: the purge command the finish uses, empty for AFC's own
        """
        purge_cmd: str = self.options[key]["purge_cmd"]
        if not purge_cmd:
            return ""
        command = purge_cmd.split()[0].upper()
        if not self.afc.function.check_macro_present(command):
            self.logger.warning(f"AFC_parked_swap: purge_cmd {purge_cmd} for {key} names no "
                                "G-code command, the finish purges with AFC's poop command")
            return ""
        return purge_cmd

    def _startup_tip_form(self, key: str) -> str:
        """
        The start-up check of where an extruder forms its tip, for the status map: a
        configured `docked` that one of the refusals of design 6.8 already stops reads
        `attached`, with one warning. Every lane of the head is checked, as any of them
        can be the one leaving it.

        :param key: configured extruder name
        :return str: `attached` or `docked`
        """
        if self.options[key]["tip_form"] != TIP_DOCKED:
            return TIP_ATTACHED
        extruder = None
        for tool in self.afc.tools.values():
            if self._extruder_key(tool) == key:
                extruder = tool
        if extruder is None:
            # Warned about above: no parked swap runs on it
            return TIP_ATTACHED
        lanes = [lane for lane in self.afc.lanes.values() if lane.extruder_obj is extruder]
        reason = self._docked_refusal(extruder, lanes)
        if reason:
            self.logger.warning(f"AFC_parked_swap: tip_form docked for {key} falls back to "
                                f"attached, {reason}")
            return TIP_ATTACHED
        return TIP_DOCKED

    def _swap_tip_form(self, key: str, extruder: AFCExtruder, outgoing: AFCLane) -> str:
        """
        Where this swap forms its tip. The refusals are read again at each release, so a
        value changed since start-up (`SET_TIP_FORMING`, `AFC_TOGGLE_MACRO`, AFC.py:988-1011)
        counts; a refused `docked` falls back to `attached` for this swap, logged. The attached
        release starts with AFC's own quick pull, so the engine's retract left out for a
        docked head is not missed (interface section 8).

        :param key: configured extruder name
        :param extruder: the head
        :param outgoing: the lane leaving it
        :return str: `attached` or `docked`
        """
        if self.options[key]["tip_form"] != TIP_DOCKED:
            return TIP_ATTACHED
        reason = self._docked_refusal(extruder, [outgoing])
        if reason:
            self.logger.info(f"Parked swap on {key}: the tip is formed with the head picked "
                             f"up, not docked, {reason}")
            return TIP_ATTACHED
        return TIP_DOCKED

    def _docked_refusal(self, extruder: AFCExtruder, lanes: List[AFCLane]) -> str:
        """
        Every reason a head cannot form its tip docked (design 6.8). AFC decides between a
        cut and a tip in `do_tool_cut_tip_form` (AFC.py:2195-2236): `tool_cut` runs the cut
        macro (AFC.py:2203-2217) and `form_tip` the tip, AFC's own routine only with
        `form_tip_cmd: AFC` (AFC.py:2219-2236). Only that routine is ported here.

        :param extruder: the head
        :param lanes: the lanes whose units would follow its tip form
        :return str: the refusal, empty when the tip can be formed docked
        """
        afc = self.afc
        if afc.tool_cut:
            return "AFC cuts the filament at the head (tool_cut) instead of forming a tip"
        if not afc.form_tip:
            return "AFC forms no tip (form_tip is off)"
        if afc.form_tip_cmd != "AFC":
            return (f"the tip is formed by the macro {afc.form_tip_cmd}, whose moves cannot "
                    "be made on a docked head")
        tip: Any = self.printer.lookup_object("AFC_form_tip", None)
        if tip is None:
            return "there is no [AFC_form_tip] section"
        if tip.ramming_volume > 0:
            return (f"[AFC_form_tip] ramming_volume is {tip.ramming_volume:.0f}, the ramming "
                    "is not done on a docked head")
        if tip.toolchange_temp > 0:
            return (f"[AFC_form_tip] toolchange_temp is {tip.toolchange_temp:.0f}, AFC's tip "
                    "forming would set the nozzle temperature")
        reason = self.mover.unsupported()
        if reason:
            return reason
        if self._extruder_stepper(extruder) is None:
            return f"{extruder.name} has no extruder stepper to drive"
        command = self.dock_command.replace("{EXTRUDER}", extruder.th_extruder_name.upper())
        # The U1 registers each head's park command as PARK_<extruder> (extruder.py:545-547)
        park_command = f"PARK_{extruder.th_extruder_name}".upper()
        if command != park_command:
            return (f"the dock command {command} is not the U1's {park_command}, whose path "
                    "the move to the dock follows")
        klipper: Any = extruder.toolhead_extruder
        if getattr(klipper, "xy_park_position", None) is None:
            return f"the U1 has no park position for {extruder.th_extruder_name}"
        for kind, distance, value in self._tip_form_moves(tip) + self._unload_moves(extruder):
            if kind != TIP_MOVE:
                continue
            # A move without a speed has no duration (force_move.calc_move_time divides by
            # it), and the opening retract sizes the move to the dock by it
            if value <= 0:
                return (f"a tip form move of {abs(distance):.1f}mm has a speed of "
                        f"{value:.1f}mm/s")
            # check_move refuses a longer extrude only move (extruder.py:767-773)
            if abs(distance) > klipper.max_e_dist:
                return (f"a tip form move of {abs(distance):.1f}mm is longer than the "
                        f"max_extrude_only_distance of {extruder.th_extruder_name} "
                        f"({klipper.max_e_dist:.1f}mm)")
        # The extra retracts of the sensor check
        if extruder.tool_unload_speed <= 0:
            return (f"tool_unload_speed of {extruder.name} is {extruder.tool_unload_speed:.1f}, "
                    "the retracts out of the gears have no speed")
        for lane in lanes:
            reason = self._follow_refusal(lane)
            if reason:
                return reason
        return ""

    def _follow_refusal(self, lane: AFCLane) -> str:
        """
        Whether a lane's unit can follow the docked extruder's tip form. A unit that names
        its lane's stepper (`parked_swap_gear_follower`, the ViViD's drive) has it moved in
        step with the extruder, as AFC syncs the lane for its tip (AFC.py:2285); the job
        starts only after the next head's pick has switched it off (`_docked_tip_form`).
        On a ramming toolhead that stepper also takes the buffer back on its own, as the
        lane does in AFC's unload (AFC.py:2293-2319), so it needs a short move speed. A
        unit without such a stepper follows by itself after `parked_swap_pre_tip_docked`
        (the BMCU in BEFORE_PULL_BACK), but cannot take a buffer back. A unit with only
        `parked_swap_pre_tip` is refused, its pause would hold the move to the dock
        (interface section 8).

        :param lane: a lane of the head
        :return str: the refusal, empty when the unit can follow
        """
        unit = lane.unit_obj
        ramming = lane.extruder_obj.tool_start == "buffer"
        if self._unit_method(unit, GEAR_FOLLOWER_METHOD) is not None:
            if ramming:
                # Any: AFCLane.get_speed_accel is annotated as returning a float
                any_lane: Any = lane
                speed, accel = any_lane.get_speed_accel(SpeedMode.SHORT)
                if (speed <= 0
                    or accel <= 0):
                    return (f"{lane.name} has no short move speed to take the buffer of "
                            f"{lane.extruder_obj.name} back with")
            return ""
        if ramming:
            return (f"{lane.extruder_obj.name} is a ramming toolhead (tool_start: buffer), "
                    "whose buffer AFC takes back with the lane's own moves, and unit "
                    f"{unit.name} names no stepper to make them with")
        if self._unit_method(unit, PRE_TIP_DOCKED_METHOD) is not None:
            return ""
        if self._unit_method(unit, PRE_TIP_METHOD) is not None:
            return (f"unit {unit.name} has parked_swap_pre_tip without "
                    "parked_swap_pre_tip_docked, its pause would hold the move to the dock")
        return (f"unit {unit.name} cannot follow the docked extruder: it has neither "
                "parked_swap_pre_tip_docked nor parked_swap_gear_follower")

    def _tip_form_moves(self, tip: Any) -> List[Tuple[str, float, float]]:
        """
        AFC's tip form as a move list, from the live `[AFC_form_tip]` values, which are
        read and never written: `(TIP_MOVE, mm, mm/s)` for each extruder move and
        `(TIP_PAUSE, 0, s)` for each pause, in the order and with the arithmetic of
        `tip_form`. The ramming (AFC_form_tip.py:164-181) and the temperature change
        (AFC_form_tip.py:189-196, 212-214) are not in it: a head with either does not form
        its tip docked. The first entry is the opening retract, which the release makes on
        the move to the dock.

        :param tip: the AFC_form_tip object
        :return list: the moves and pauses
        """
        moves: List[Tuple[str, float, float]] = []
        # AFC_form_tip.py:183-184
        total_retraction_distance = tip.cooling_tube_position + tip.cooling_tube_length - 15
        moves.append((TIP_MOVE, -OPENING_RETRACT, tip.unloading_speed_start))
        # AFC_form_tip.py:185-188
        if total_retraction_distance > 0:
            moves.append((TIP_MOVE, -.7 * total_retraction_distance, 1.0 * tip.unloading_speed))
            moves.append((TIP_MOVE, -.2 * total_retraction_distance, 0.5 * tip.unloading_speed))
            moves.append((TIP_MOVE, -.1 * total_retraction_distance, 0.3 * tip.unloading_speed))
        # AFC_form_tip.py:199-203
        speed_inc = ((tip.final_cooling_speed - tip.initial_cooling_speed)
                     / (2 * tip.cooling_moves - 1))
        for move in range(tip.cooling_moves):
            speed = tip.initial_cooling_speed + speed_inc * move * 2
            moves.append((TIP_MOVE, tip.cooling_tube_length, speed))
            moves.append((TIP_MOVE, tip.cooling_tube_length * -1, (speed + speed_inc)))
        # AFC_form_tip.py:205-210
        if tip.use_skinnydip:
            moves.append((TIP_MOVE, tip.skinnydip_distance, tip.dip_insertion_speed))
            moves.append((TIP_PAUSE, 0.0, tip.melt_zone_pause))
            moves.append((TIP_MOVE, tip.skinnydip_distance * -1, tip.dip_extraction_speed))
            moves.append((TIP_PAUSE, 0.0, tip.cooling_zone_pause))
        return moves

    def _unload_moves(self, extruder: AFCExtruder) -> List[Tuple[str, float, float]]:
        """
        The extruder's retract out of the gears after the tip, as the release makes it
        (AFC.py:2367-2372): `tool_stn_unload` at `tool_unload_speed`, none when it is 0.

        :param extruder: the head
        :return list: the move, in the tip form list's form
        """
        if extruder.tool_stn_unload > 0:
            return [(TIP_MOVE, extruder.tool_stn_unload * -1, extruder.tool_unload_speed)]
        return []

    def _docked_job_moves(self, extruder: AFCExtruder,
                          lane: AFCLane) -> List[Tuple[str, float, float]]:
        """
        What the job makes on the docked head: the tip form after its opening retract,
        then, on a ramming toolhead, the lane alone taking the buffer back
        (`(TIP_BUFFER, -short_move_dis, tool_max_unload_attempts)`, AFC.py:2293-2319),
        then the retract out of the gears.

        :param extruder: the head
        :param lane: the lane leaving it
        :return list: the moves and pauses
        """
        tip: Any = self.printer.lookup_object("AFC_form_tip")
        moves = self._tip_form_moves(tip)[1:]
        if extruder.tool_start == "buffer":
            moves.append((TIP_BUFFER, lane.short_move_dis * -1,
                          float(lane.tool_max_unload_attempts or 0)))
        return moves + self._unload_moves(extruder)

    def _extrude_limits(self, extruder: AFCExtruder, speed: float) -> Tuple[float, float]:
        """
        The speed and acceleration Klipper gives an extrude only move: the requested speed
        with no toolhead acceleration (toolhead.py:29-40), then the extruder's
        `max_extrude_only_velocity` and `max_extrude_only_accel` (extruder.py:767-780),
        read from the extruder object (extruder.py:463-468).

        :param extruder: the head
        :param speed: requested mm/s
        :return tuple: mm/s and mm/s^2
        """
        klipper: Any = extruder.toolhead_extruder
        return min(speed, klipper.max_e_velocity), klipper.max_e_accel

    def _docked_time(self, extruder: AFCExtruder, lane: AFCLane) -> float:
        """
        How long the job's docked tip form and unload can take while a print runs, from
        the move list the job makes them from: every move queued after the toolhead's
        lead, once more after each pause, the pauses, the wait for the last move and every
        extra retract the sensor check may make.

        :param extruder: the head
        :param lane: the lane leaving it
        :return float: seconds
        """
        bursts = 1
        total = MOVE_SETTLE + MOVE_WAIT_POLL_S
        for kind, distance, value in self._docked_job_moves(extruder, lane):
            if kind == TIP_PAUSE:
                # The wait for the move before it to end, then the pause
                bursts += 1
                total += MOVE_WAIT_POLL_S + value
                continue
            if kind == TIP_BUFFER:
                # The wait for the tip, then every buffer retract AFC may make (one more
                # than its attempts, AFC.py:2297-2306), each waited for and settled
                bursts += 1
                total += MOVE_SETTLE + MOVE_WAIT_POLL_S
                any_lane: Any = lane
                speed, accel = any_lane.get_speed_accel(SpeedMode.SHORT)
                total += (value + 1) * (self.mover.move_time(distance, speed, accel)
                                        + BUFFER_SETTLE_S)
                continue
            speed, accel = self._extrude_limits(extruder, value)
            _, accel_t, cruise_t, _ = calc_move_time(distance, speed, accel)
            total += accel_t + cruise_t + accel_t
        total += bursts * (self.mover.max_lead + SCHEDULE_EPS)
        if (extruder.has_toolhead_sensor
            and extruder.tool_start != "buffer"):
            attempts = lane.tool_max_unload_attempts or 0
            speed, accel = self._extrude_limits(extruder, extruder.tool_unload_speed)
            total += attempts * self.mover.move_time(lane.short_move_dis, speed, accel)
        return float(total)

    def _tip_temperature_refusal(self) -> str:
        """
        The release runs AFC's own tip step, and AFC's tip routine sets a heater target
        when `[AFC_form_tip] toolchange_temp` is above 0 (AFC_form_tip.py:189-214, reached
        from AFC.py:2227-2229). This module must cause no heater write, so such a swap is
        left to the stock tool change. Read at every swap, so a `SET_TIP_FORMING` counts.

        :return str: why no swap may run parked, empty when the tip step sets no target
        """
        tip = self.printer.lookup_object("AFC_form_tip", None)
        if (tip is not None
            and self.afc.form_tip
            and self.afc.form_tip_cmd == "AFC"
            and tip.toolchange_temp > 0):
            return (f"[AFC_form_tip] toolchange_temp is {tip.toolchange_temp:.0f}, so AFC's "
                    "tip forming would set the nozzle temperature")
        return ""

    def _outgoing_temperature_refusal(self, extruder: AFCExtruder, outgoing: AFCLane) -> str:
        """
        A lane the print has no temperature for is one left in the head from an earlier
        print: the head's target is then the print's, set for another filament. Its tip must
        form at the lane's own temperature (AFC.py, `_check_extruder_temp`), which this
        module cannot set, so the swap is left to the stock tool change unless the head's
        target already is that temperature within AFC's tolerance.

        :param extruder: the head being released
        :param outgoing: the lane loaded in it
        :return str: why the swap may not run parked, empty when the print has a
            temperature for the lane or the head's target is the lane's own
        """
        afc = self.afc
        temps = afc.print_tool_temperatures
        if (not afc.function.is_printing()
            or not temps):
            return ""
        try:
            index = int(str(outgoing.current_map).lstrip("T"))
            known = (index >= 0
                     and temps[index] is not None)
        except (IndexError, ValueError, TypeError, AttributeError):
            known = False
        if known:
            return ""
        lane_temp, _using_min = afc._get_default_material_temps(outgoing)
        _heater, _temp, target = self._heater_reading(extruder)
        if abs(target - lane_temp) <= afc.temp_wait_tolerance:
            return ""
        return (f"{outgoing.name} is not a lane of this print and {extruder.name} has a target "
                f"of {target:.0f}C, not the {lane_temp:.0f}C of {outgoing.name}. The parked "
                "swap sets no temperature.")

    def _handle_disconnect(self) -> None:
        """
        Klipper is restarting or exiting: stop the motors of every running job. AFC's saved
        variables already hold each completed half.
        """
        for job in self.jobs.values():
            if job.running:
                self._request_stop(job, "Klipper disconnected")
                self._abort_unit(job.active_lane)

    def _handle_print_cancel(self) -> None:
        """
        The print is being cancelled from outside the G-code stream. Every running job is
        stopped at once and told it was cancelled, so a finish or a pick that waits for
        one stops waiting (BMCU-Klipper's wait gives up on a cancel request the same way,
        manager.py:11016-11017) and the cancel can run.
        """
        for job in self.jobs.values():
            if job.running:
                job.cancelled = True
                job.print_cancelled = True
                self._request_stop(job, "the print was cancelled")
                self._abort_unit(job.active_lane)

    def _handle_activate_extruder(self) -> None:
        """
        A head was picked up. The finish command is the only planned pick of a job's head
        and it waits for the job first. Any other pick of that head, such as a stock `T<n>`
        with no finish before it, neither stops the job nor fails the print: the pick
        waits here for a running job, and a job whose background work is done is closed.
        The finish's own pick (`docked` cleared) and a second event during a wait (`picked`
        set) are passed over.
        """
        for job in list(self.jobs.values()):
            if not job.running:
                self._flush_leds(job, gcmd="sub_command")
            if (not job.docked
                or job.picked
                or job.extruder is None
                or not job.extruder.on_shuttle()):
                continue
            if job.running:
                self._picked_while_running(job, gcmd="sub_command")
            elif job.phase == PHASE_READY:
                job.picked = True
                self._close_without_finish(job, f"{job.extruder.name} was picked up without "
                                                "CHANGE_TOOL_PARKED_FINISH", True,
                                           gcmd="sub_command")
            elif (job.report_at_finish
                  and self._left_past_hub(job)):
                # A stopped or failed job with its lane past the hub, closed in this pick
                job.picked = True
                self._report_job_failure(job, False, gcmd="sub_command")

    def _picked_while_running(self, job: ParkedSwapJob, *, gcmd: AFCGcmd) -> None:
        """
        A job's head was picked up with no finish command while its lanes were still
        moving. The job goes on and the picking command waits for it, with the finish's
        own wait, budget and stop on timeout. BMCU-Klipper's tool change onto a head with a
        background job waits for that job in the same way before it goes on
        (`_wait_u1_background_for_route`, manager.py:10974-11071: the deadline at :11003,
        the 0.25 s poll at :11050, a failed job raised at :11052-11063).

        This runs inline in the greenlet of the picking command, and AFC reads the picked
        extruder's lane state only after its `tool_swap()` returns (AFC.py:1678-1684 in the
        load, AFC.py:2141-2151 in the unload), so it reads what the job left. A job that
        ended good is closed. A job that failed is only reported: AFC's lane error would
        pause the print without stopping the tool change already under way (AFC.py:2143,
        2165, 2713 read no error state), and raising out of this event would cut the U1's
        switch short (extruder.py:1797-1817). The state the job left is true, so the
        stock change goes on from it and stops at AFC's own checks where it must.

        AFC's own handler of this event (AFC_functions.py:659-700) has already run on this
        pick. For the whole job the head has no lane loaded (`_write_out_of_head`), so it
        switches every lane off and unsyncs it (AFC_functions.py:668-677); the unit's
        `return_to_home` it calls is AFC_unit's, which does nothing (AFC_unit.py:773-777),
        neither the BMCU nor the ViViD has its own. The BMCU's motor is its own, so that
        is harmless there. A ViViD's drive is switched off under a move: the lane guard of
        design 5.4 makes that move again in the pull-back's legs toward a switch (to the
        load switch, until the hub clears) as in the feed's, and the move clear of the hub
        has no switch and only parks the lane closer (`_background_move`,
        `_vivid_pull_back`). Once the job has ended, a lane it left out of the head is
        unsynced again, as AFC's handler does for every lane not loaded
        (AFC_functions.py:670-677).

        :param job: the running job
        :param gcmd: command context AFC runs scripts and reports errors through
        """
        job.picked = True
        extruder = job.extruder
        self.logger.info(f"Parked swap on {job.key}: {extruder.name} was picked up without "
                         f"CHANGE_TOOL_PARKED_FINISH while {job.outgoing.name} -> "
                         f"{job.incoming.name} is still moving, the pick waits for it")
        start = self.reactor.monotonic()
        self._wait_for_job(job)
        waited = self.reactor.monotonic() - start
        if job.running:
            job.report_at_finish = False
            job.reported = True
            self.logger.error(f"Parked swap on {job.key}: the background job is still "
                              f"running after {waited:.0f}s, the tool change goes on")
            return
        self._flush_leds(job, gcmd=gcmd)
        for lane in (job.outgoing, job.incoming):
            if lane.name != extruder.lane_loaded:
                lane.unsync_to_extruder(gcmd=gcmd)
        if job.report_at_finish:
            self._report_job_failure(job, False, gcmd=gcmd)
            return
        if job.phase == PHASE_READY:
            self._close_without_finish(job, f"{extruder.name} was picked up without "
                                            f"CHANGE_TOOL_PARKED_FINISH, the pick waited "
                                            f"{waited:.0f}s for the background work", True,
                                       gcmd=gcmd)

    def _flush_leds(self, job: ParkedSwapJob, *, gcmd: AFCGcmd) -> None:
        """
        Set the light the background pull-back owes. The unit's LED hooks can run G-code
        (`SET_LED_EFFECT`, AFC_unit.py:520-521, 537-538) or queue a toolhead lookahead
        callback (AFC_led.py:153-154), so the job never calls them: this runs from the
        foreground only, and sets what `set_tool_unloaded` would have set (AFC_lane.py:1747).

        :param job: a job that is not running
        :param gcmd: command context AFC runs scripts and reports errors through
        """
        if not job.led_pending:
            return
        job.led_pending = False
        if not job.outgoing.tool_loaded:
            job.outgoing.unit_obj.lane_tool_unloaded(job.outgoing, gcmd=gcmd)

    def _close_ready_job(self, job: ParkedSwapJob, reason: str, *, gcmd: AFCGcmd) -> None:
        """
        Close a job that had finished its background work and was waiting for its finish
        command, or one that stopped or failed and whose lane is back in its unit
        (`_close_without_finish`). AFC's lane and extruder state is left as the job wrote
        it: the head empty and the incoming lane loaded in its unit, prestaged or not, so
        the stock tool change runs a whole load from there.

        :param job: the job
        :param reason: why no finish will run for it
        :param gcmd: command context AFC runs scripts and reports errors through
        """
        job.phase = PHASE_CANCELLED
        job.result = RESULT_CANCELLED
        job.error = reason
        self._flush_leds(job, gcmd=gcmd)
        self.logger.info(f"Parked swap on {job.key} closed: {reason}")

    def _prestage_blocks_hub(self, lane: AFCLane) -> bool:
        """
        Whether a lane fed past its hub keeps every stock load through that hub from
        starting: TOOL_LOAD loads a lane only while its hub reads clear (AFC.py:1704) and
        otherwise pauses with "Hub not clear" (AFC.py:1764-1770), before any unit's own
        load is reached (AFC.py:1846). A ViViD's hub is all its load switches
        (AFC_hub.py:165-166), a real hub switch sees the filament pass; the BMCU's virtual
        hub reads clear until the lane is loaded (AFC_BMCU.py `_set_hub_state`).

        :param lane: the lane fed to the head
        :return bool: True when its hub reads occupied
        """
        hub: Any = lane.hub_obj
        return bool(hub is not None
                    and not lane.is_direct_hub()
                    and hub.state)

    def _close_without_finish(self, job: ParkedSwapJob, reason: str, inline: bool,
                              *, gcmd: AFCGcmd) -> bool:
        """
        Close a ready job no finish will run for, or a stopped or failed one that left its
        lane past an occupied hub (`_report_job_failure`). A lane the docked feed left past an
        occupied hub would make the stock tool change stop with AFC's hub error, so it is
        pulled back to its unit first: in the calling command when the head is already
        picked, else in the background, where a later pick waits for it. A lane left at the
        head whose unit no longer holds the record of the feed (`_record_lost`) cannot be
        taken over by the tool change, so the close logs where it is and how to clear it,
        without a pause, as the close is.

        :param job: the ready job
        :param reason: why no finish will run for it
        :param inline: True to pull the lane back before returning
        :param gcmd: command context AFC runs scripts and reports errors through
        :return bool: True when the close said where the lane is instead of the tool change
            doing the swap: the unit no longer holds the record, or the pull-back failed
        """
        if not (job.prestaged
                and self._prestage_blocks_hub(job.incoming)):
            lost = self._record_lost(job)
            self._close_ready_job(job, reason, gcmd=gcmd)
            if lost:
                self.logger.error(f"Parked swap on {job.key}: {self._record_lost_text(job)}")
            return lost
        if not inline:
            self._start_unstage(job, reason)
            return False
        why = self._unstage(job)
        if why:
            self._unstage_failed(job, why, gcmd=gcmd)
            return True
        self._close_ready_job(job, f"{reason}, {job.incoming.name} was pulled back to its "
                                   "unit", gcmd=gcmd)
        return False

    def _unstage(self, job: ParkedSwapJob) -> str:
        """
        Pull a prestaged lane back to its unit with the unit's own pull-back, so the hub
        reads clear and the lane is where a stock load starts from. The lane is then what
        it was before the swap, in its unit and not in the head.

        A lane the job fed into the gears (`gear_fed`) is backed out of them first
        (`_back_out_of_gears`).

        :param job: the job whose incoming lane was fed to the head
        :return str: why the lane could not be pulled back, empty when it was
        """
        try:
            return self._unstage_steps(job)
        finally:
            self._release_holds(job)

    def _unstage_steps(self, job: ParkedSwapJob) -> str:
        """
        The steps of `_unstage`.

        :param job: the job whose incoming lane was fed to the head
        :return str: why the lane could not be pulled back, empty when it was
        """
        lane = job.incoming
        job.active_lane = lane
        if job.gear_fed > 0:
            try:
                reason = self._back_out_of_gears(job)
            except ForeignMove as e:
                reason = str(e)
            if reason:
                return reason
        pull_back: Any = self._unit_method(lane.unit_obj, PULL_BACK_METHOD)
        try:
            ok, reason = pull_back(lane, job.extruder, lambda: self._should_stop(job))
        except ForeignMove as e:
            ok, reason = False, str(e)
        except Exception as e:
            ok, reason = False, f"unexpected error: {e}"
            self.logger.debug(f"Parked swap: pulling {lane.name} back raised:\n"
                              f"{traceback.format_exc()}")
        if not ok:
            self._abort_unit(lane)
            return job.stop_reason or reason
        job.prestaged = False
        lane.status = AFCLaneState.LOADED
        self.afc.save_vars()
        return ""

    def _back_out_of_gears(self, job: ParkedSwapJob) -> str:
        """
        Back a lane the job fed into the head's gears out of them, with the extruder and
        the lane's stepper in step on the toolhead-free queue, by the BMCU's own rule for a
        lane a parked swap left gripped: the longer of the length in the gears and
        `tool_stn_unload`, plus one `short_move_dis` (AFC_BMCU.py:3966-3988), at
        `tool_unload_speed` (AFC_BMCU.py:4012) within Klipper's extrude only limits. The
        filament stopped short of the hot end (`_gear_feed_refusal`), so no heater is read.
        A move switched off under it fails, as it may not have left the gears.

        :param job: the job, its incoming lane in the gears
        :return str: why the lane is not out of the gears, empty when it is
        """
        lane = job.incoming
        extruder = job.extruder
        steppers: List[Any] = [self._extruder_stepper(extruder)]
        follower = self._unit_method(lane.unit_obj, GEAR_FOLLOWER_METHOD)
        if follower is not None:
            steppers.append(follower(lane))
        reason = self._hold(job, self._with_selector(lane, steppers))
        if reason:
            return reason
        distance = max(job.gear_fed, extruder.tool_stn_unload) + lane.short_move_dis
        self.logger.info(f"Parked swap on {job.key}: backing {lane.name} {distance:.0f}mm out "
                         f"of the gears of {extruder.name}")
        speed, accel = self._extrude_limits(extruder, extruder.tool_unload_speed)
        start, end = self.mover.queue_moves(steppers, distance * -1, speed, accel)
        self.mover.wait_move(end)
        off = [stepper.get_name() for stepper in steppers
               if self.mover.cut_short(stepper.get_name(), start, end)]
        if off:
            return (f"{', '.join(off)} was switched off while backing {lane.name} out of the "
                    "gears")
        job.gear_fed = 0.0
        return ""

    def _unstage_failed(self, job: ParkedSwapJob, reason: str, *, gcmd: AFCGcmd) -> None:
        """
        A prestaged lane could not be pulled back. Nothing more is done: its filament is
        past the hub, so AFC's own check stops any stock load through that hub with its
        hub error (AFC.py:1764-1770), which is the truth.

        :param job: the job
        :param reason: why the pull-back failed
        :param gcmd: command context AFC runs scripts and reports errors through
        """
        job.phase = PHASE_FAILED
        job.result = RESULT_FAILED
        job.error = f"{job.incoming.name} could not be pulled back: {reason}"
        job.report_at_finish = False
        job.reported = True
        self._flush_leds(job, gcmd=gcmd)
        gears = ""
        if job.gear_fed > 0:
            gears = (f" It is still {job.gear_fed:.0f}mm in the gears of {job.extruder.name}: "
                     "retract it out of them with the extruder first.")
        self.logger.error(f"Parked swap on {job.key}: {job.error}. Its filament is past the "
                          "hub, so a tool change through that hub stops with AFC's hub error "
                          f"until it is pulled back.{gears}")

    def _start_unstage(self, job: ParkedSwapJob, reason: str) -> None:
        """
        Pull a ready job's prestaged lane back in the background, the head docked. The job
        runs again, so a pick of its head waits for it.

        :param job: the ready job
        :param reason: why no finish will run for it
        """
        job.close_reason = reason
        job.phase = PHASE_PULL_BACK
        job.running = True
        self.logger.info(f"Parked swap on {job.key}: {reason}, pulling {job.incoming.name} "
                         "back to its unit")
        self.reactor.register_callback(lambda eventtime: self._run_unstage(job))

    def _run_unstage(self, job: ParkedSwapJob) -> None:
        """
        The greenlet of a background pull-back of a prestaged lane. AFC's commands for its
        units are refused while it runs (`_guard_commands`).

        :param job: the job
        """
        job.doing = f"pulling {job.incoming.name} back to its unit for the stock tool change"
        self._guard_commands(job, gcmd="callback")
        try:
            why = self._unstage(job)
            if why:
                self._unstage_failed(job, why, gcmd="callback")
            else:
                self._close_ready_job(job, f"{job.close_reason}, {job.incoming.name} was "
                                           "pulled back to its unit", gcmd="callback")
        finally:
            self._release_commands(job)
            job.running = False

    def _ready_job_stale(self, job: ParkedSwapJob) -> bool:
        """
        Whether a ready job has been overtaken: its head is on the shuttle, or a lane has
        been loaded into the head the job left empty.

        :param job: a job in the ready phase
        :return bool: True when no finish can run for the job any more
        """
        if job.extruder.on_shuttle():
            return True
        return bool(job.extruder.lane_loaded is not None)

    # Lookups

    def _extruder_key(self, extruder: AFCExtruder) -> Optional[str]:
        """
        The name under which an extruder is listed in `extruders`: its AFC name or the
        name of its Klipper extruder.

        :param extruder: the extruder
        :return str: the configured name, None when the extruder is not listed
        """
        for key in self.extruders:
            if (key == extruder.name
                or key == extruder.th_extruder_name):
                return key
        return None

    def _unit_method(self, unit: Any, name: str) -> Optional[Callable[..., Any]]:
        """
        Find a parked swap method by name: on the unit object first, as AFC's core finds
        `unit_load_lane` (AFC.py:1846), then in the built-in adapters for the unit's type.

        :param unit: the unit object
        :param name: method name
        :return callable: the method, None when the unit does not provide it
        """
        method = getattr(unit, name, None)
        if callable(method):
            bound: Callable[..., Any] = method
            return bound
        adapter = BUILTIN_ADAPTERS.get(str(getattr(unit, "type", "")), {}).get(name)
        if adapter is None:
            return None
        found: Callable[..., Any] = adapter
        return lambda *args, **kwargs: found(self, unit, *args, **kwargs)

    def _unit_able(self, unit: Any) -> bool:
        """
        Whether a unit can take part: it needs both the pull-back and the feed.

        :param unit: the unit object
        :return bool: True when both methods are found
        """
        return (self._unit_method(unit, PULL_BACK_METHOD) is not None
                and self._unit_method(unit, FEED_METHOD) is not None)

    def _active_job(self, key: str, *, gcmd: AFCGcmd) -> Optional[ParkedSwapJob]:
        """
        The job that currently owns an extruder.

        :param key: configured extruder name
        :param gcmd: command context AFC runs scripts and reports errors through
        :return ParkedSwapJob: the job, None when the extruder is free
        """
        job = self.jobs.get(key)
        if job is None:
            return None
        if (job.phase == PHASE_READY
            and self._ready_job_stale(job)):
            self._close_stale(job, gcmd=gcmd)
        if (job.running
            or job.phase in ACTIVE_PHASES):
            return job
        return None

    def _close_stale(self, job: ParkedSwapJob, *, gcmd: AFCGcmd) -> bool:
        """
        Close a ready job whose head was used without its finish (`_ready_job_stale`), in
        the calling command, as one no finish runs for (`_close_without_finish`): a lane
        past an occupied hub is backed out of the gears and pulled back first. With a lane
        loaded in the head since, the job's lane cannot be moved without that lane's
        filament, so where it is is only said. A lane of the job loaded since leaves
        nothing to clear.

        :param job: the stale ready job
        :param gcmd: command context AFC runs scripts and reports errors through
        :return bool: True when the close said where the lane is instead of the tool change
            doing the swap
        """
        reason = f"{job.extruder.name} was used without CHANGE_TOOL_PARKED_FINISH"
        lane = job.incoming
        if lane.tool_loaded:
            self._close_ready_job(job, reason, gcmd=gcmd)
            return False
        if job.extruder.lane_loaded is None:
            return self._close_without_finish(job, reason, True, gcmd=gcmd)
        said = ""
        if self._left_past_hub(job):
            said = self._past_hub_text(job, False, True)
        elif self._record_lost(job):
            said = self._record_lost_text(job)
        self._close_ready_job(job, reason, gcmd=gcmd)
        if said:
            self.logger.error(f"Parked swap on {job.key}: {job.extruder.lane_loaded} is loaded "
                              f"in {job.extruder.name}, so {lane.name} is left where it is. "
                              f"{said}")
        return bool(said)

    def _unit_busy(self, unit: Any, *, gcmd: AFCGcmd) -> bool:
        """
        Whether a job already owns a unit. A unit's lanes share a path, so it carries one
        job at a time.

        :param unit: the unit object
        :param gcmd: command context AFC runs scripts and reports errors through
        :return bool: True when an active job has a lane on this unit
        """
        for key in self.jobs:
            job = self._active_job(key, gcmd=gcmd)
            if job is None:
                continue
            if (job.outgoing.unit_obj is unit
                or job.incoming.unit_obj is unit):
                return True
        return False

    def _lane_from_gcmd(self, gcmd: GCodeCommand) -> Tuple[Optional[AFCLane], str]:
        """
        Resolve the command's lane: `LANE=<name>`, or `TOOL=<n>` through the map the stock
        `T<n>` uses (AFC.py:2596-2597). `LANE` wins when both are given.

        :param gcmd: the command
        :return tuple: the lane and an empty string, or None and why no lane was found
        """
        lane_name = gcmd.get("LANE", None)
        if lane_name is None:
            tool = gcmd.get("TOOL", None)
            if tool is None:
                return None, "neither LANE nor TOOL was given"
            lane_name = self.afc.tool_cmds.get(f"T{tool}")
            if lane_name is None:
                return None, f"T{tool} is not mapped to a lane"
        lane = self.afc.lanes.get(lane_name)
        if lane is None:
            return None, f"lane {lane_name} is unknown"
        return lane, ""

    def _purge_length(self, gcmd: GCodeCommand) -> Optional[float]:
        """
        Read `PURGE_LENGTH` as `cmd_CHANGE_TOOL` does (AFC.py:2553-2563). A value that is not
        a number is reported and AFC's own default purge is used, because the finish must
        still complete a load the background job has already started.

        :param gcmd: the command
        :return float: the purge length, None for AFC's default
        """
        purge_length = gcmd.get('PURGE_LENGTH', None)
        if purge_length is None:
            return None
        try:
            return float(str(purge_length).lstrip('='))
        except ValueError:
            self.afc.error.AFC_error("PURGE_LENGTH must be a numeric value, using the default "
                                     "purge length", pause=False, gcmd=gcmd)
            return None

    # Commands

    cmd_CHANGE_TOOL_PARKED_help = "Release a head's lane, dock the head and swap lanes parked"
    def cmd_CHANGE_TOOL_PARKED(self, gcmd: GCodeCommand) -> None:
        """
        Start a parked lane swap on the active head: form the tip of the lane in the head,
        pull it out of the extruder gears, dock the head, then pull that lane back and feed
        the given lane to the head in the background while another head prints.

        A swap that cannot run parked is refused without an error and without moving
        anything, the tool change for the lane then does the whole swap.

        Usage
        -----
        `CHANGE_TOOL_PARKED LANE=<lane>` or `CHANGE_TOOL_PARKED TOOL=<tool number>`

        Example
        -----
        ```
        CHANGE_TOOL_PARKED LANE=lane5
        ```
        """
        incoming, reason = self._lane_from_gcmd(gcmd)
        if incoming is None:
            self._refuse(reason, gcmd=gcmd)
            return
        self.release(incoming, gcmd=gcmd)

    cmd_CHANGE_TOOL_PARKED_FINISH_help = "Finish a parked lane swap at the head's next pick"
    def cmd_CHANGE_TOOL_PARKED_FINISH(self, gcmd: GCodeCommand) -> None:
        """
        Finish a parked lane swap just before the tool change for the lane: wait for the
        background job, pick the head up, load the rest of the way to the nozzle and purge.
        With nothing to finish it does nothing and the tool change does the whole swap. A
        failed background job is reported here as a lane error.

        Optionally setting PURGE_LENGTH parameter to pass a value into poop macro.

        Usage
        -----
        `CHANGE_TOOL_PARKED_FINISH LANE=<lane> PURGE_LENGTH=<purge_length>(optional)` or
        `CHANGE_TOOL_PARKED_FINISH TOOL=<tool number> PURGE_LENGTH=<purge_length>(optional)`

        Example
        -----
        ```
        CHANGE_TOOL_PARKED_FINISH LANE=lane5 PURGE_LENGTH=35.5
        ```
        """
        incoming, reason = self._lane_from_gcmd(gcmd)
        if incoming is None:
            self.logger.info(f"CHANGE_TOOL_PARKED_FINISH: {reason}, nothing to finish")
            return
        self.finish(incoming, self._purge_length(gcmd), gcmd=gcmd)

    cmd_AFC_PARKED_SWAP_STATUS_help = "Report the parked swap job of each extruder"
    def cmd_AFC_PARKED_SWAP_STATUS(self, gcmd: GCodeCommand) -> None:
        """
        Report the phase, the lanes, the result and the error text of the parked swap job
        of one extruder or of all of them, and how each leg of it that ends on a sensor
        stopped.

        Usage
        -----
        `AFC_PARKED_SWAP_STATUS EXTRUDER=<extruder>(optional)`

        Example
        -----
        ```
        AFC_PARKED_SWAP_STATUS EXTRUDER=extruder2
        ```
        """
        keys = self._keys_from_gcmd(gcmd)
        if keys is None:
            return
        status = self.get_status()
        lines = [f"AFC_parked_swap enabled: {status['enabled']}"]
        for key in keys:
            job = status["jobs"][key]
            lines.append(f"{key}: phase={job['phase']} outgoing={job['outgoing']} "
                         f"incoming={job['incoming']} result={job['result']} "
                         f"feed_position={job['feed_position']} error={job['error']}")
            stops = status["sensor_stops"][key]
            if stops:
                lines.append(f"{key} sensor stops: " + ", ".join(
                    f"{leg}={how}" for leg, how in stops.items()))
        gcmd.respond_info("\n".join(lines))

    cmd_AFC_PARKED_SWAP_CANCEL_help = "Stop running parked swap jobs"
    def cmd_AFC_PARKED_SWAP_CANCEL(self, gcmd: GCodeCommand) -> None:
        """
        Stop the parked swap job of one extruder or of all of them. A running job stops at
        its next check and leaves the lane state it has reached. A job that was waiting for
        its finish is closed and the tool change does the swap; a lane it left past an
        occupied hub is first pulled back to its unit in the background.

        Usage
        -----
        `AFC_PARKED_SWAP_CANCEL EXTRUDER=<extruder>(optional)`

        Example
        -----
        ```
        AFC_PARKED_SWAP_CANCEL EXTRUDER=extruder2
        ```
        """
        keys = self._keys_from_gcmd(gcmd)
        if keys is None:
            return
        cancelled: List[str] = []
        for key in keys:
            job = self.jobs.get(key)
            if job is None:
                continue
            if job.running:
                job.cancelled = True
                self._request_stop(job, "cancelled by AFC_PARKED_SWAP_CANCEL")
                cancelled.append(key)
            elif job.phase == PHASE_READY:
                self._close_without_finish(job, "cancelled by AFC_PARKED_SWAP_CANCEL", False,
                                           gcmd=gcmd)
                cancelled.append(key)
        if cancelled:
            gcmd.respond_info(f"Parked swap: stopping the job on {', '.join(cancelled)}")
        else:
            gcmd.respond_info("Parked swap: no job is running")

    def _keys_from_gcmd(self, gcmd: GCodeCommand) -> Optional[List[str]]:
        """
        The extruders a status or cancel command is about.

        :param gcmd: the command
        :return list: the one extruder named by `EXTRUDER`, or all of them; None after an
            unknown name was answered
        """
        name = gcmd.get("EXTRUDER", None)
        if name is None:
            return list(self.extruders)
        if name not in self.extruders:
            gcmd.respond_info(f"Parked swap: {name} is not one of {', '.join(self.extruders)}")
            return None
        return [name]

    def get_status(self, eventtime: Optional[float] = None) -> Dict[str, Any]:
        """
        Status object `printer["AFC_parked_swap"]`.

        :param eventtime: unused
        :return dict: enabled, the extruder names, where each extruder forms its tip
            (the effective value), whether its finish purges the length it is given into
            the chute, how each sensor-ended leg of its job stopped and one job entry per
            extruder
        """
        jobs: Dict[str, Dict[str, Any]] = {}
        for key in self.extruders:
            job = self.jobs.get(key)
            if job is None:
                jobs[key] = {"phase": PHASE_IDLE, "outgoing": None, "incoming": None,
                             "result": "", "error": "",
                             "feed_position": self.options[key]["feed_position"],
                             "gear_fed": 0.0, "tip_form": self.tip_form_status[key],
                             "tip_form_time": 0.0}
            else:
                jobs[key] = job.get_status()
        purge_chute: Dict[str, bool] = {}
        sensor_stops: Dict[str, Dict[str, str]] = {}
        for key in self.extruders:
            # Only then does the finish purge the length it is given (`_poop_kick_wipe`)
            purge_chute[key] = bool(self.purge_cmd_effective[key]
                                    and self.afc.poop)
            sensor_stops[key] = {}
            job = self.jobs.get(key)
            if job is not None:
                sensor_stops[key] = dict(job.sensor_stops)
        return {"enabled": self.enabled, "extruders": list(self.extruders),
                "tip_form": dict(self.tip_form_status), "purge_chute": purge_chute,
                "sensor_stops": sensor_stops, "jobs": jobs}

    # The release

    def _refuse(self, reason: str, key: Optional[str] = None,
                incoming: Optional[AFCLane] = None, *, gcmd: AFCGcmd) -> None:
        """
        A clean refusal: log it and note it in the status. AFC's state is untouched, so the
        stock tool change does the swap. Nothing moves, but for the quick pull of a head
        that forms its tip docked (`_refusal_pull`).

        :param reason: why the swap cannot run parked
        :param key: configured extruder name, when the extruder is one of ours
        :param incoming: the lane asked for
        :param gcmd: command context AFC runs scripts and reports errors through
        """
        self.logger.info(f"CHANGE_TOOL_PARKED refused: {reason}. The tool change does the "
                         "swap instead.")
        self._refusal_pull()
        if key is None:
            return
        if self._active_job(key, gcmd=gcmd) is not None:
            return
        record = ParkedSwapJob(key, None, None, incoming, self.options[key]["feed_position"],
                               self.tip_form_status[key])
        record.phase = PHASE_IDLE
        record.result = RESULT_REFUSED
        record.error = reason
        self.jobs[key] = record

    def _refusal_pull(self) -> None:
        """
        The quick pull a refused swap still owes a head that forms its tip docked. For such
        a head the Rosetta engine leaves its own tool-change retract and wipe out before
        `CHANGE_TOOL_PARKED` (engine/src/plan.cpp:1314-1327), and the stock change that
        follows a refusal docks the head without one: TOOL_UNLOAD only swaps the head
        (AFC.py:2141-2161) and the U1's park retracts nothing (extruder.py:1555-1597). So
        the head being left, the active one, gets AFC's quick pull of 2 mm
        (AFC.py:2277-2278), after the release's own read only temperature check and with
        nothing else. A head the status map shows attached keeps the engine's retract.
        """
        afc = self.afc
        extruder = afc.tools.get(afc.function.get_current_extruder())
        if extruder is None:
            return
        key = self._extruder_key(extruder)
        if key is None:
            return
        if self.tip_form_status[key] != TIP_DOCKED:
            return
        reason = self._check_can_extrude(extruder)
        if reason:
            self.logger.info(f"Parked swap on {key}: no quick pull for the refused swap, "
                             f"{reason}")
            return
        afc.move_e_pos(-2, extruder.tool_unload_speed, "Quick Pull", wait_tool=False)
        self.logger.info(f"Parked swap on {key}: quick pull of 2mm for the refused swap, the "
                         "file leaves the retract to the parked swap on this head")

    def _release_refusal(self, incoming: AFCLane, *, gcmd: AFCGcmd) -> Tuple[str, Optional[str]]:
        """
        Every reason a swap is refused before anything moves (design 6.1 step 1).

        :param incoming: the lane asked for
        :param gcmd: command context AFC runs scripts and reports errors through
        :return tuple: the refusal text, empty when the swap may run, and the configured
            extruder name once it is known
        """
        afc = self.afc
        if not self.enabled:
            return "the parked swap is disabled", None
        if not afc.snapmaker_printer:
            return "this printer is not a Snapmaker U1", None
        extruder = incoming.extruder_obj
        key = self._extruder_key(extruder)
        if key is None:
            return f"{extruder.name} is not listed in [AFC_parked_swap] extruders", None
        # The U1's park detector, as on_shuttle() reads it (AFC_extruder.py:1087-1090)
        detector = extruder.park_detector_obj
        if (detector is None
            or not hasattr(detector, "get_park_detector_status")):
            return f"{extruder.name} has no U1 park detector", key
        if self._active_job(key, gcmd=gcmd) is not None:
            return f"a parked swap is already running on {key}", key
        reason = self._tip_temperature_refusal()
        if reason:
            return reason, key
        if afc.in_toolchange:
            return "AFC is in the middle of a tool change", key
        # A position saved earlier is not this swap's: save_pos would keep it (AFC.py:1208)
        if afc.position_saved:
            return "AFC already holds a saved toolhead position", key
        # The bypass, as _check_bypass reads it (AFC.py:954-978), without its error
        if afc.get_bypass_state():
            return "filament is loaded in the bypass", key
        if afc.function.get_current_extruder() != extruder.th_extruder_name:
            return f"{extruder.name} is not the active head", key
        outgoing_name = extruder.lane_loaded
        if outgoing_name is None:
            return f"no lane is loaded in {extruder.name}", key
        if outgoing_name == incoming.name:
            return f"{incoming.name} is already loaded in {extruder.name}", key
        outgoing = afc.lanes.get(outgoing_name)
        if outgoing is None:
            return f"lane {outgoing_name} loaded in {extruder.name} is unknown", key
        reason = self._outgoing_temperature_refusal(extruder, outgoing)
        if reason:
            return reason, key
        for unit in (outgoing.unit_obj, incoming.unit_obj):
            if not self._unit_able(unit):
                return (f"unit {unit.name} ({getattr(unit, 'type', '')}) has no parked swap "
                        "support"), key
            if self._unit_busy(unit, gcmd=gcmd):
                return f"a parked swap is already running on unit {unit.name}", key
        record = ParkedSwapJob(key, extruder, outgoing, incoming, FEED_DOCKED)
        activity = self._unit_activity(record)
        if activity:
            return f"{activity} is under way", key
        # What only the unit can say about one of its lanes
        for lane in (outgoing, incoming):
            refusal = self._unit_method(lane.unit_obj, REFUSAL_METHOD)
            if refusal is not None:
                reason = refusal(lane, extruder)
                if reason:
                    return reason, key
        # Lanes with their own load or unload macro take branches of load_sequence and
        # unload_sequence this module does not copy (AFC.py:1830, 2255)
        for lane in (outgoing, incoming):
            if (getattr(lane, "custom_load_cmd", None)
                or getattr(lane, "custom_unload_cmd", None)):
                return f"{lane.name} uses a custom load or unload command", key
        # AFC.py:2649 (CHANGE_TOOL)
        if not getattr(incoming, "_afc_prep_done", True):
            return f"{incoming.name} has not finished PREP", key
        # The lane ready and the hub clear, as TOOL_LOAD asks (AFC.py:1704). The hub the
        # outgoing lane still runs through is checked by the job, after the pull-back.
        if not incoming.load_state:
            return f"{incoming.name} is not ready to load", key
        if incoming.hub_obj is not outgoing.hub_obj:
            reason = self._hub_refusal(incoming)
            if reason:
                return reason, key
        if self.options[key]["feed_position"] == FEED_DOCKED:
            reason = self._gear_feed_refusal(key, extruder)
            if reason:
                return reason, key
        return "", key

    def _hot_end_margin(self) -> float:
        """
        How far short of the nozzle a feed into a docked head's gears must stop: where
        AFC's own tip forming takes a tip to cool, `cooling_tube_position` plus
        `cooling_tube_length` of `[AFC_form_tip]` (AFC_form_tip.py:37-38, 183), its defaults
        when the section is not there.

        :return float: mm
        """
        tip = self.printer.lookup_object("AFC_form_tip", None)
        if tip is None:
            return COOLING_TUBE_POSITION + COOLING_TUBE_LENGTH
        return float(tip.cooling_tube_position + tip.cooling_tube_length)

    def _gear_feed_refusal(self, key: str, extruder: AFCExtruder) -> str:
        """
        The limit on `gear_feed_distance` the module enforces itself: Klipper's cold
        extrude check does not see a private motion queue, so the feed must end short of
        the hot end, below the extruder's `tool_stn` less the margin.

        :param key: configured extruder name
        :param extruder: the extruder
        :return str: why the distance is not allowed, empty when it is or is 0
        """
        distance = self.options[key]["gear_feed_distance"]
        if distance <= 0:
            return ""
        margin = self._hot_end_margin()
        if distance >= extruder.tool_stn - margin:
            return (f"gear_feed_distance {distance:.0f} for {key} must be below its tool_stn "
                    f"({extruder.tool_stn:.0f}) less {margin:.0f}mm short of the hot end")
        return ""

    def _hub_refusal(self, lane: AFCLane) -> str:
        """
        The hub half of TOOL_LOAD's readiness test (AFC.py:1704): the lane's hub must read
        clear unless the lane loads direct.

        :param lane: the lane to feed
        :return str: why the hub blocks the feed, empty when it does not
        """
        hub = lane.hub_obj
        if (hub is not None
            and hub.state
            and not lane.is_direct_hub()):
            return f"the hub of {lane.name} is not clear"
        return ""

    def release(self, incoming: AFCLane, *, gcmd: AFCGcmd) -> None:
        """
        The release (design 6.1): refuse cleanly or, with the head still picked up, form the
        tip, pull the filament out of the gears, check the head sensor, dock the head and
        start the background job.

        :param incoming: the lane to load next into the active head
        :param gcmd: command context AFC runs scripts and reports errors through
        """
        afc = self.afc
        reason, key = self._release_refusal(incoming, gcmd=gcmd)
        if reason:
            self._refuse(reason, key, incoming, gcmd=gcmd)
            return
        assert key is not None
        extruder = incoming.extruder_obj
        outgoing = afc.lanes[extruder.lane_loaded]

        # Frame the swap as CHANGE_TOOL does (AFC.py:2606, 2644-2646). The position stays
        # saved past the release: the tool change that follows keeps it (save_pos does not
        # overwrite a saved position) and restores to it with the next head.
        afc.afcDeltaTime.set_start_time()
        afc.save_pos()
        if not afc.position_saved:
            self._refuse("AFC could not save the toolhead position (not homed, paused or in "
                         "an error state)", key, incoming, gcmd=gcmd)
            return
        afc.in_toolchange = True

        job = ParkedSwapJob(key, extruder, outgoing, incoming,
                            self.options[key]["feed_position"])
        job.active_lane = outgoing
        self.jobs[key] = job
        self.logger.info(f"Parked swap {outgoing.name} -> {incoming.name} on {extruder.name}: "
                         "release")

        # AFC.py:2166-2170 (TOOL_UNLOAD), the first write of design 5.3
        afc.current_state = State.UNLOADING
        afc.current_loading = outgoing.name
        outgoing.status = AFCLaneState.TOOL_UNLOADING
        afc.save_vars()

        # AFC.py:2178-2182. Where the tip is formed is decided in here too, so whatever
        # raises on the way is reported as a failed release.
        afc._set_display_status('retraction', True, gcmd=gcmd)
        try:
            job.tip_form = self._swap_tip_form(key, extruder, outgoing)
            if job.tip_form == TIP_DOCKED:
                job.tip_form_time = self._docked_time(extruder, outgoing)
                self.logger.info(f"Parked swap on {key}: the tip is formed on the docked "
                                 f"head, {job.tip_form_time:.0f}s of the background work")
                reason = self._release_steps_docked(job, gcmd=gcmd)
            else:
                reason = self._release_steps(job, gcmd=gcmd)
        except Exception:
            self._unexpected_error(job, "CHANGE_TOOL_PARKED", gcmd=gcmd)
            return
        finally:
            afc._set_display_status('retraction', False, gcmd=gcmd)
        if reason:
            self._release_fail(job, reason, gcmd=gcmd)
            return

        afc.current_state = State.IDLE
        afc.current_loading = None
        afc.in_toolchange = False
        afc.afcDeltaTime.log_with_time("Parked swap: head docked, background job starts")
        self._start_job(job)

    def _unexpected_error(self, job: ParkedSwapJob, command: str, *, gcmd: AFCGcmd) -> None:
        """
        A step of the release or of the finish raised. Everything is caught and reported
        through AFC's error as CHANGE_TOOL does (AFC.py:2733-2741), which pauses a print.
        Before that the unit is stopped, unless it has already taken the filament up, and
        the job is closed so the extruder and the unit are free again. `in_toolchange` and
        `current_loading` are given back; without a pause to resume from, so are the state
        and the saved position.

        :param job: the job in its release or finish
        :param command: the command that was running
        :param gcmd: command context AFC runs scripts and reports errors through
        """
        afc = self.afc
        trace = traceback.format_exc()
        if not job.engaged:
            self._abort_unit(job.active_lane)
        job.phase = PHASE_FAILED
        job.result = RESULT_FAILED
        job.error = f"unexpected error during {command}"
        job.report_at_finish = False
        self.logger.error(f"Unexpected error during {command}:\n", traceback=trace)
        afc.error.AFC_error(f"An unexpected error occurred during {command}. Please check the "
                            "logs and report this issue to developers.",
                            pause=afc.function.in_print(), gcmd=gcmd)
        afc.in_toolchange = False
        afc.current_loading = None
        if not afc.error_state:
            afc.current_state = State.IDLE
            afc.position_saved = False

    def _release_steps(self, job: ParkedSwapJob, *, gcmd: AFCGcmd) -> str:
        """
        Steps 2 to 6 of the release, in AFC's own unload order.

        :param job: the job being released
        :param gcmd: command context AFC runs scripts and reports errors through
        :return str: why a step failed, empty when the head is docked and empty of filament
            past its sensor, and the lane written out of it (`_write_out_of_head`)
        """
        afc = self.afc
        extruder = job.extruder
        outgoing = job.outgoing

        # Step 2: no heating step. A read only check that the head can form its tip.
        reason = self._check_can_extrude(extruder)
        if reason:
            return reason

        # AFC.py:2115-2121 (TOOL_UNLOAD): absolute mode and the Z hop
        afc.function.check_absolute_mode("CHANGE_TOOL_PARKED")
        pos = afc.gcode_move.last_position
        pos[2] += afc.z_hop
        lifted = afc.move_z_pos(pos[2], "Parked swap quick pull", wait_moves=True)
        # The saved position is restored by the next tool change with another head:
        # restore_pos (AFC.py:1245-1311) goes to the saved Z plus z_hop, to the saved XY and
        # then down to the saved Z. Saved at print height, that would lower a hot nozzle
        # onto the spot this head just left, so the saved Z becomes the lifted one.
        rise = lifted - afc.last_gcode_position[2]
        afc.last_gcode_position[2] = lifted
        afc.last_toolhead_position[2] += rise

        # AFC.py:2249 (unload_sequence)
        outgoing.unit_obj.lane_unloading(outgoing, gcmd=gcmd)

        # Step 3, AFC.py:2277-2287: quick pull, buffer off, lane synced and selected
        afc.move_e_pos(-2, extruder.tool_unload_speed, "Quick Pull", wait_tool=False)
        afc.function.log_toolhead_pos("TOOL_UNLOAD quick pull: ")
        outgoing.disable_buffer()
        outgoing.sync_to_extruder(gcmd=gcmd)
        outgoing.select_lane(gcmd=gcmd)
        pre_tip = self._unit_method(outgoing.unit_obj, PRE_TIP_METHOD)
        if pre_tip is not None:
            ok, reason = pre_tip(outgoing, extruder)
            if not ok:
                return f"{outgoing.unit_obj.name} could not prepare the tip: {reason}"

        # Step 4, AFC.py:2289: AFC's own tip step, unchanged
        afc.do_tool_cut_tip_form(outgoing, extruder, gcmd=gcmd)

        if extruder.tool_start == "buffer":
            # Step 5 for a ramming toolhead, AFC.py:2293-2328: the lane first takes the
            # buffer back to its trailing switch, then the extruder retracts
            reason = self._retract_buffer(outgoing, gcmd=gcmd)
            if reason:
                return reason
            if extruder.tool_stn_unload > 0:
                with outgoing.assist_move(extruder.tool_unload_speed, True,
                                          outgoing.assisted_unload):
                    afc.move_e_pos(extruder.tool_stn_unload * -1, extruder.tool_unload_speed,
                                   "Buffer Move")
            afc.function.log_toolhead_pos("Buffer move after ")
        else:
            # Step 5. A unit whose own unload takes the filament out of this head another
            # way than AFC's tool_stn_unload does it here as well (the BMCU on a U1 head).
            cleared: Optional[Tuple[bool, str]] = None
            clear_head = self._unit_method(outgoing.unit_obj, CLEAR_HEAD_METHOD)
            if clear_head is not None:
                cleared = clear_head(outgoing, extruder, gcmd=gcmd)
            if cleared is not None:
                ok, reason = cleared
                if not ok:
                    return reason
            elif extruder.tool_stn_unload > 0:
                # AFC.py:2367-2372: tool_stn_unload with the lane synced
                outgoing.sync_to_extruder(gcmd=gcmd)
                with outgoing.assist_move(extruder.tool_unload_speed, True,
                                          outgoing.assisted_unload):
                    afc.move_e_pos(extruder.tool_stn_unload * -1, extruder.tool_unload_speed,
                                   "Parked swap STN unload", wait_tool=True)
                afc.function.log_toolhead_pos("Parked swap STN unload after ")
        reason = self._clear_toolhead_sensor(outgoing, extruder)
        if reason:
            return reason
        afc.afcDeltaTime.log_with_time("Unloaded from toolhead")

        # AFC.py:2385-2387
        afc.save_vars()
        outgoing.unsync_to_extruder(gcmd=gcmd)

        # Step 6
        reason = self._dock(extruder, gcmd=gcmd)
        if reason:
            return reason
        self._write_out_of_head(job)
        return ""

    def _write_out_of_head(self, job: ParkedSwapJob) -> None:
        """
        Write the outgoing lane out of the head at the end of either release, once the
        head is docked: the fields `set_tool_unloaded` writes (AFC_lane.py:1739-1740) but
        the status, saved. The status stays `Tool Unloading` until the unit has the lane
        back, so a failure in between is still reported as half done; the lane's "tool
        unloaded" light is owed to the pull-back (`_flush_leds`).

        Here and not once the unit has the lane back: the filament is out of the nozzle
        from the release on (attached: the tip formed and the filament retracted past the
        head's sensor; docked: the opening retract), and a lane AFC still has in the head
        is taken as loaded by the stock change. A `T<n>` of it then skips the unload
        (AFC.py:2155-2161) and the load (AFC.py:1699), or reports it already loaded
        (AFC.py:2642, 2724-2732), and the print would go on with the filament retracted.
        AFC's change never reads the `Tool Unloading` status, and after a restart PREP
        restores `lane_loaded` and `tool_loaded` but not the status (AFC_prep.py:137-141,
        221-224). A dock that fails leaves the lane loaded, as AFC's own unload that fails
        before its long retract does.

        :param job: the job, its head docked
        """
        job.outgoing.tool_loaded = False
        job.extruder.lane_loaded = None
        self.afc.save_vars()

    def _retract_buffer(self, lane: AFCLane, *, gcmd: AFCGcmd) -> str:
        """
        Take a ramming toolhead's buffer back to its trailing switch with the lane's own
        short moves, then sync the lane for the extruder's retract. Copied from
        unload_sequence (AFC.py:2295-2319), the failure returned instead of raised. This is
        the release, in the foreground, so AFC's ordinary lane moves are used.

        :param lane: the lane being released
        :param gcmd: command context AFC runs scripts and reports errors through
        :return str: why the buffer did not come back, empty when it did
        """
        num_tries = 0
        attempts = lane.tool_max_unload_attempts or 0
        lane.unsync_to_extruder(gcmd=gcmd)
        while (not lane.get_trailing()
               and attempts > 0):
            num_tries += 1
            self.afc.afcDeltaTime.log_with_time(
                f'TOOL_UNLOAD: Retracting Buffer, Try:{num_tries}')
            lane.move_advanced(lane.short_move_dis * -1, SpeedMode.SHORT, gcmd=gcmd)
            self.reactor.pause(self.reactor.monotonic() + 0.5)
            if num_tries > attempts:
                return (f"Buffer did not become compressed after {attempts} short moves.\n"
                        "Setting and increasing 'tool_max_unload_attempts' in AFC.cfg may "
                        "improve unloading reliability")
        lane.sync_to_extruder(False, gcmd=gcmd)
        return ""

    def _release_fail(self, job: ParkedSwapJob, reason: str, *, gcmd: AFCGcmd) -> None:
        """
        A failed release step: stop the unit, then AFC's normal lane error, which pauses a
        print exactly as a failed unload does. Nothing is left in the background, and AFC
        still has the outgoing lane as the one in the head.

        :param job: the job being released
        :param reason: why the step failed
        :param gcmd: command context AFC runs scripts and reports errors through
        """
        afc = self.afc
        self._abort_unit(job.outgoing)
        job.phase = PHASE_FAILED
        job.result = RESULT_FAILED
        job.error = reason
        message = (f"parked swap release failed: {reason}\n{job.outgoing.name} is still set "
                   f"as loaded in {job.extruder.name}. Once the issue is resolved the tool "
                   f"change for {job.incoming.name} unloads it and loads {job.incoming.name}.")
        afc.error.handle_lane_failure(job.outgoing, message, pause=afc.function.in_print(),
                                      gcmd=gcmd)
        # AFC.py:2671 (CHANGE_TOOL after a failed unload)
        afc.afc_stats.increase_unload_error_count(afc)

    def _clear_toolhead_sensor(self, cur_lane: AFCLane, cur_extruder: AFCExtruder) -> str:
        """
        After the extruder's retract the toolhead sensor must read clear; filament still
        detected there is a failed release. A few extra short retracts are tried first.
        Ported from the BMCU unit's `_clear_toolhead_sensor` (AFC_BMCU.py:3065-3092), with
        the failure returned instead of raised and the sensor found through AFC's own
        `has_toolhead_sensor` (AFC_extruder.py:1132-1144) so a U1 motion sensor counts.

        :param cur_lane: lane being released
        :param cur_extruder: its extruder
        :return str: why the sensor is not clear, empty when it reads clear or there is none
        """
        if not cur_extruder.has_toolhead_sensor:
            return ""
        tries = 0
        attempts = cur_lane.tool_max_unload_attempts or 0
        while cur_lane.get_toolhead_pre_sensor_state():
            if tries >= attempts:
                return (f"filament of {cur_lane.name} is still detected at the toolhead sensor "
                        f"after retracting tool_stn_unload ({cur_extruder.tool_stn_unload:.0f}"
                        f"mm) and {tries} extra moves. Check the toolhead for a jam before "
                        "resuming.")
            tries += 1
            self.logger.info(f"Parked swap: toolhead sensor still triggered for {cur_lane.name}, "
                             f"extra retract {tries}/{attempts}")
            self.afc.move_e_pos(cur_lane.short_move_dis * -1, cur_extruder.tool_unload_speed,
                                "Parked swap STN unload retry", wait_tool=True)
        return ""

    def _dock(self, extruder: AFCExtruder, *, gcmd: AFCGcmd) -> str:
        """
        Dock the active head: the dock command, `M400`, then the park detector must read
        PARKED within `dock_timeout`. Ported from BMCU-Klipper's `_park_selected_head` and
        `wait_parked_for_prestage` (endpoints.py:5020-5043, 5062-5108), with AFC's own
        bookkeeping of a docked tool around it (AFC_Toolchanger.py:171-197).

        :param extruder: the head to dock, which is the active one
        :param gcmd: command context AFC runs scripts and reports errors through
        :return str: why the head is not confirmed docked, empty when it reads PARKED
        """
        afc = self.afc
        detector: Any = extruder.park_detector_obj
        command = self.dock_command.replace("{EXTRUDER}", extruder.th_extruder_name.upper())
        afc.current_state = State.TOOL_DOCK
        extruder.status = State.TOOL_DOCK
        try:
            self.gcode.run_script_from_command(command)
            self.gcode.run_script_from_command("M400")
        except self.printer.command_error as e:
            extruder.status = State.IDLE
            return f"the dock command {command} failed: {e}"

        deadline = self.reactor.monotonic() + self.dock_timeout
        while True:
            status = detector.get_park_detector_status()
            state = str((status or {}).get("state", "")).upper()
            if state == "PARKED":
                break
            now = self.reactor.monotonic()
            if now >= deadline:
                extruder.status = State.IDLE
                return (f"{extruder.name} did not read PARKED within {self.dock_timeout:.1f}s "
                        f"after {command} (park detector reads {state})")
            self.reactor.pause(min(deadline, now + SHORT_POLL_S))

        afc.function.handle_activate_extruder(0, gcmd=gcmd)
        afc.spool.set_active_spool('')
        extruder.status = State.IDLE
        return ""

    def _release_steps_docked(self, job: ParkedSwapJob, *, gcmd: AFCGcmd) -> str:
        """
        The release of a head that forms its tip docked (design 6.8): AFC's unload order up
        to its tip step, then the move toward the dock carrying the tip's opening retract
        and the Z hop, the dock, and the lane written out of the head
        (`_write_out_of_head`), before the sensor reads clear. The rest of the tip,
        `tool_stn_unload` and the sensor check are the job's.

        :param job: the job being released
        :param gcmd: command context AFC runs scripts and reports errors through
        :return str: why a step failed, empty when the head is docked
        """
        afc = self.afc
        extruder = job.extruder
        outgoing = job.outgoing

        # As _release_steps: the read only temperature check and absolute mode. The Z hop
        # rides on the move to the dock instead of a lift of its own.
        reason = self._check_can_extrude(extruder)
        if reason:
            return reason
        afc.function.check_absolute_mode("CHANGE_TOOL_PARKED")

        # AFC.py:2249 (unload_sequence)
        outgoing.unit_obj.lane_unloading(outgoing, gcmd=gcmd)

        # AFC.py:2277-2287: quick pull, buffer off, lane synced and selected. For a head that
        # forms its tip docked the engine leaves its own retract out and counts it as done
        # (interface section 8); the quick pull is that retract.
        afc.move_e_pos(-2, extruder.tool_unload_speed, "Quick Pull", wait_tool=False)
        afc.function.log_toolhead_pos("TOOL_UNLOAD quick pull: ")
        outgoing.disable_buffer()
        outgoing.sync_to_extruder(gcmd=gcmd)
        outgoing.select_lane(gcmd=gcmd)
        # A unit whose lane the module moves in step has no docked pre-tip
        pre_tip = self._unit_method(outgoing.unit_obj, PRE_TIP_DOCKED_METHOD)
        if pre_tip is not None:
            ok, reason = pre_tip(outgoing, extruder)
            if not ok:
                return f"{outgoing.unit_obj.name} could not prepare the tip: {reason}"

        # AFC_form_tip.py:184 on the first leg of the U1's park path
        self._move_to_dock(job)

        # AFC.py:2387, then the dock. A lane with a drive of its own was synced for the
        # opening retract: the unsync flushes the toolhead's step generation before it
        # takes the drive off the extruder's queue (extruder.py:312-318), so the drive
        # follows that retract.
        outgoing.unsync_to_extruder(gcmd=gcmd)
        reason = self._dock(extruder, gcmd=gcmd)
        if reason:
            return reason
        self._write_out_of_head(job)
        # The tip form's steppers are held from here, so AFC's handler of the next pick
        # finds them held: its switch-off of the lane is held back (`_wrap_do_enable`), and
        # the job forms the tip at once instead of waiting for that pick
        self._hold(job, self._docked_tip_steppers(job), False)
        return ""

    def _dock_leg(self, extruder: AFCExtruder, start: List[float]) -> Tuple[List[float], float]:
        """
        The first leg of the U1's own park path from where the toolhead is, read from the
        extruder object PARK_<extruder> parks with, at run time (extruder.py:520-547, the
        park position from `extruder_config.json` when the U1 keeps one there,
        extruder.py:523-530, 901-905). Above the idle line the park first goes out to it
        in Y, else first along X to just short of the approach point (extruder.py:1563-1582).
        The dock command started from the end of that leg makes the rest of the same path:
        from the idle line it takes its X branch, and at the end of the X leg the first
        move of that branch has no length left.

        :param extruder: the head to dock
        :param start: the toolhead's position
        :return tuple: the leg's end and its speed, the park's own `fast_move_speed` within
            the toolhead's `max_velocity`
        """
        klipper: Any = extruder.toolhead_extruder
        toolhead: Any = self.printer.lookup_object("toolhead")
        park = klipper.xy_park_position
        # extruder.py:1563-1564
        x_move_position = (park[0] + [1, -1][not klipper.grab_dir]
                           * (klipper.horizontal_move_x - klipper.retract_x_dist))
        target = list(start)
        if start[1] > klipper.y_idle_position:
            # extruder.py:1567-1568
            target[1] = klipper.y_idle_position
        else:
            # extruder.py:1575-1576
            target[0] = x_move_position + [1, -1][klipper.grab_dir] * 0.5
        travel = min(klipper.fast_move_speed, toolhead.get_max_velocity()[0])
        return target, float(travel)

    def _move_to_dock(self, job: ParkedSwapJob) -> None:
        """
        The move toward the dock, as the toolhead's own moves, before the dock command: on
        its first part the tip's opening retract (AFC_form_tip.py:184) and AFC's Z hop
        (AFC.py:2117-2121, capped as move_z_pos caps it, AFC.py:1163-1167), the rest a plain
        move. The retract is spread over the part's length (Klipper moves E in proportion,
        and a retract takes check_move's extrude only branch, extruder.py:767-780), so the
        part is `15 x speed / unloading_speed_start` long and the retract runs at
        `unloading_speed_start`. A shorter leg is logged and run slower so the retract keeps
        that speed; a `max_extrude_only_velocity` below it slows the move further, as it
        slows AFC's own retract, and is logged. The release checked the other limits of
        check_move: the head can extrude (extruder.py:762-766, `_check_can_extrude`) and
        15 mm is within `max_extrude_only_distance` (extruder.py:769-773, `_docked_refusal`).
        The saved position is lifted by the hop, as the attached release lifts it. The
        nozzle never goes down on this move: with no room for the hop there is none.

        :param job: the job being released, its head still picked up
        """
        afc = self.afc
        extruder = job.extruder
        klipper: Any = extruder.toolhead_extruder
        tip: Any = self.printer.lookup_object("AFC_form_tip")
        toolhead: Any = self.printer.lookup_object("toolhead")
        start = toolhead.get_position()
        target, travel = self._dock_leg(extruder, start)
        limits = toolhead.get_status(self.reactor.monotonic())
        rise = min(limits["axis_maximum"][2] - 1, start[2] + afc.z_hop) - start[2]
        if rise < 0:
            # Within 1 mm of the top, move_z_pos would lower the nozzle (AFC.py:1167); on
            # a travel across the print it keeps its height instead
            self.logger.info(f"Parked swap on {job.key}: the toolhead is within 1mm of its "
                             "Z maximum, the move toward the dock makes no hop")
            rise = 0.0
        axis = 0
        if target[1] != start[1]:
            axis = 1
        leg = abs(target[axis] - start[axis])
        unload_speed = tip.unloading_speed_start
        wanted = OPENING_RETRACT * travel / unload_speed
        wanted_xy = math.sqrt(max(wanted * wanted - rise * rise, 0.0))
        part = min(leg, wanted_xy)
        segment = list(start)
        if leg > 0:
            segment[axis] = start[axis] + (target[axis] - start[axis]) * part / leg
        segment[2] = start[2] + rise
        segment[3] = start[3] - OPENING_RETRACT
        length = math.sqrt(part * part + rise * rise)
        speed = unload_speed
        if length > 0:
            speed = min(travel, length * unload_speed / OPENING_RETRACT)
        if part < wanted_xy:
            self.logger.info(f"Parked swap on {job.key}: the move toward the dock is "
                             f"{leg:.1f}mm, shorter than the {wanted_xy:.1f}mm the opening "
                             f"retract rides on at {travel:.0f}mm/s, so it runs at "
                             f"{speed:.1f}mm/s for the retract to keep {unload_speed:.0f}mm/s")
        if unload_speed > klipper.max_e_velocity:
            self.logger.info(f"Parked swap on {job.key}: max_extrude_only_velocity of "
                             f"{extruder.th_extruder_name} ({klipper.max_e_velocity:.1f}mm/s) "
                             f"is below unloading_speed_start ({unload_speed:.0f}mm/s), the "
                             "opening retract runs at that velocity")
        # The park path runs at the head's switch_accel (extruder.py:550, 1560-1561), and so
        # does this leg of it. The print's own acceleration is put back before the dock
        # command, which saves it and sets it again after the park (extruder.py:1526,
        # 1790-1791). SET_VELOCITY_LIMIT sets it for the moves queued after it without
        # waiting for the toolhead (toolhead.py:723-741).
        switch_accel = klipper.switch_accel
        if switch_accel != limits["max_accel"]:
            self.gcode.run_script_from_command(f"SET_VELOCITY_LIMIT ACCEL={switch_accel:.3f}")
        try:
            toolhead.manual_move(segment, speed)
            if part < leg:
                toolhead.manual_move([target[0], target[1], None, None], travel)
        finally:
            if switch_accel != limits["max_accel"]:
                self.gcode.run_script_from_command(
                    f"SET_VELOCITY_LIMIT ACCEL={limits['max_accel']:.3f}")
        afc.function.log_toolhead_pos("Parked swap move to the dock: ")
        afc.last_gcode_position[2] += rise
        afc.last_toolhead_position[2] += rise

    # Temperature, read only (design 6.7). No heater target is written anywhere in this file.

    def _heater_reading(self, extruder: AFCExtruder) -> Tuple[Any, float, float]:
        """
        Read an extruder's heater.

        :param extruder: the extruder
        :return tuple: the heater, its temperature and the target the print has set
        """
        heater: Any = extruder.get_heater()
        temp, target = heater.get_temp(self.reactor.monotonic())
        return heater, float(temp), float(target)

    def _check_can_extrude(self, extruder: AFCExtruder) -> str:
        """
        The release's temperature check: the head has just printed, so it must be able to
        extrude and be at the print's own target within AFC's tolerance. This is what
        `_check_extruder_temp` verifies (AFC.py:764, 807), without any of its writes.

        :param extruder: the active extruder
        :return str: why the tip cannot be formed, empty when the nozzle is at temperature
        """
        heater, temp, target = self._heater_reading(extruder)
        if (not heater.can_extrude
            or target <= 0
            or temp < target - self.afc.temp_wait_tolerance):
            return (f"{extruder.name} is at {temp:.1f}C with a target of {target:.1f}C, too "
                    "cold to form the tip. The parked swap sets no temperature.")
        return ""

    def _wait_for_print_temp(self, extruder: AFCExtruder) -> str:
        """
        The finish's temperature check: the head arrives preheated by the slicer. A nozzle
        still climbing is waited for, upward only, against the target the print owns; a
        target too low to extrude at is a failure. The wait loop is
        `_wait_for_temp_within_tolerance` (AFC.py:3033-3050), which writes nothing, with the
        target read again on every pass and no wait for a nozzle above its target.

        :param extruder: the picked extruder
        :return str: why the nozzle cannot take filament, empty once it is at temperature
        """
        while True:
            heater, temp, target = self._heater_reading(extruder)
            if (target <= 0
                or target < heater.min_extrude_temp):
                return (f"{extruder.name} has a target of {target:.1f}C, too low to extrude. "
                        "The parked swap sets no temperature: the print must preheat the "
                        "head before its pick.")
            if (heater.can_extrude
                and temp >= target - self.afc.temp_wait_tolerance):
                return ""
            if self.printer.is_shutdown():
                return "the printer shut down while the nozzle was heating"
            self.logger.debug(f"{extruder.name} temp: {temp:.2f}C (waiting for the print's "
                              f"target {target:.1f}C)")
            self.reactor.pause(self.reactor.monotonic() + TEMP_POLL_S)

    # The background job (design 5.2, 5.3)

    def _start_job(self, job: ParkedSwapJob) -> None:
        """
        Start the job's greenlet. From here the job owns its lanes and its extruder until
        the finish or a failure.

        :param job: the released job
        """
        job.phase = PHASE_PULL_BACK
        job.running = True
        job.started_in_print = bool(self.afc.function.in_print())
        self.reactor.register_callback(lambda eventtime: self._run_job(job))

    def _run_job(self, job: ParkedSwapJob) -> None:
        """
        The job: the rest of the tip form when the head forms it docked, the pull-back and,
        with the docked feed position, the feed. It runs in a
        reactor greenlet with the head docked and another head printing, so it runs no
        G-code, never touches the toolhead or AFC's single operation state and never
        pauses the print. A failure is kept for the finish command, as BMCU-Klipper keeps
        its background failure for the next tool change (manager.py:10481-10492).

        :param job: the job
        """
        self._guard_commands(job, gcmd="callback")
        try:
            try:
                reason = ""
                if job.tip_form == TIP_DOCKED:
                    job.doing = (f"forming the tip of {job.outgoing.name} on the docked "
                                 f"{job.extruder.name}")
                    reason = self._docked_tip_form(job)
                if not reason:
                    job.doing = f"pulling {job.outgoing.name} back"
                    reason = self._do_pull_back(job)
                if (not reason
                    and job.feed_position == FEED_DOCKED):
                    job.phase = PHASE_FEED
                    job.doing = f"feeding {job.incoming.name} to {job.extruder.name}"
                    reason = self._do_feed(job, gcmd="callback")
                    if not reason:
                        job.prestaged = True
                        job.doing = (f"feeding {job.incoming.name} into the gears of "
                                     f"{job.extruder.name}")
                        reason = self._gear_feed(job)
            except ForeignMove as e:
                # A move of a stepper a foreign move has claimed: its cause is the reason
                reason = str(e)
            except Exception as e:
                reason = f"unexpected error: {e}"
                self.logger.debug(f"Parked swap job on {job.key} raised:\n"
                                  f"{traceback.format_exc()}")
            finally:
                self._release_holds(job)
            if reason:
                self._job_fail(job, reason)
            else:
                job.phase = PHASE_READY
                self.logger.info(f"Parked swap on {job.key}: background work done, waiting "
                                 f"for CHANGE_TOOL_PARKED_FINISH for {job.incoming.name}")
        finally:
            self._release_commands(job)
            # Whatever the last write did, the finish must not wait for a job that is over
            job.running = False

    def _do_pull_back(self, job: ParkedSwapJob) -> str:
        """
        The unit's pull-back of the outgoing lane, then the state writes of design 5.3.

        :param job: the job
        :return str: why the pull-back failed or stopped, empty when the lane is parked
        """
        afc = self.afc
        outgoing = job.outgoing
        job.active_lane = outgoing
        reason = self._stop_check(job)
        if reason:
            return reason
        pull_back = self._unit_method(outgoing.unit_obj, PULL_BACK_METHOD)
        if pull_back is None:
            return f"unit {outgoing.unit_obj.name} lost its parked swap pull-back"
        ok, reason = pull_back(outgoing, job.extruder, lambda: self._should_stop(job))
        if not ok:
            if job.stop_reason:
                return job.stop_reason
            return f"pull-back of {outgoing.name}: {reason}"
        # The release wrote the lane out of the head (`_write_out_of_head`); the status
        # set_tool_unloaded writes (AFC_lane.py:1741) is the rest, its LED hook
        # (AFC_lane.py:1747) owed to the next foreground point. The buffer was switched off
        # in the foreground by the release (AFC.py:2503); a stepper unit's pull-back
        # switches its own drive off as it ends (AFC.py:2504).
        outgoing.status = AFCLaneState.NONE
        job.led_pending = True
        # AFC.py:2505-2506
        job.extruder.estats.tc_tool_unload.increase_count()
        afc.save_vars()
        return ""

    def _do_feed(self, job: ParkedSwapJob, *, gcmd: AFCGcmd) -> str:
        """
        The unit's feed of the incoming lane to the head. A fed lane is prestaged, not
        loaded: AFC's state keeps the head empty and the lane loaded in its unit, saved, so
        a restart or a tool change with no finish before it sees a head the stock load can
        act on. The job calls this with the head docked; with the forward feed position the
        finish calls it with the head picked up and moved forward.

        :param job: the job
        :param gcmd: command context AFC runs scripts and reports errors through
        :return str: why the feed failed or stopped, empty when the filament is at the head
        """
        afc = self.afc
        incoming = job.incoming
        job.active_lane = incoming
        reason = self._stop_check(job)
        if reason:
            return reason
        # AFC.py:1704 (TOOL_LOAD)
        if not incoming.load_state:
            return f"{incoming.name} is not ready to load"
        reason = self._hub_refusal(incoming)
        if reason:
            return reason
        feed = self._unit_method(incoming.unit_obj, FEED_METHOD)
        if not job.docked:
            # With the head picked up and the print held, a unit may feed with AFC's
            # ordinary lane moves (design 6.6)
            foreground_feed = self._unit_method(incoming.unit_obj, FOREGROUND_FEED_METHOD)
            if foreground_feed is not None:
                feed = functools.partial(foreground_feed, gcmd=gcmd)
        if feed is None:
            return f"unit {incoming.unit_obj.name} lost its parked swap feed"
        # AFC.py:1714-1716. The loading light is a unit LED hook, foreground only.
        incoming.status = AFCLaneState.TOOL_LOADING
        afc.save_vars()
        if not job.docked:
            incoming.unit_obj.lane_loading(incoming, gcmd=gcmd)
        ok, reason = feed(incoming, job.extruder, lambda: self._should_stop(job))
        if not ok:
            if job.stop_reason:
                return job.stop_reason
            return f"feed of {incoming.name}: {reason}"
        incoming.status = AFCLaneState.LOADED
        afc.save_vars()
        return ""

    def _extruder_stepper(self, extruder: AFCExtruder) -> Optional[Any]:
        """
        The MCU stepper of a head's extruder, as multiACE reaches it (ace_bg_swap.py:857).

        :param extruder: the AFC extruder
        :return Any: the stepper, None when the extruder has none to drive
        """
        toolhead_extruder = getattr(extruder, "toolhead_extruder", None)
        extruder_stepper = getattr(toolhead_extruder, "extruder_stepper", None)
        return getattr(extruder_stepper, "stepper", None)

    def _gear_feed(self, job: ParkedSwapJob) -> str:
        """
        Into the gears on the docked head (design 6.3): after a docked feed that reached
        the head's sensor the unit takes the filament up, then the head's own extruder
        draws it in by `gear_feed_distance` with the toolhead-free move, in multiACE's four
        moves at its grip speed (ace_bg_swap.py:2044-2050). A unit whose lane must feed
        with the gears names that lane's stepper, which is moved in step. The lane is still
        not loaded: AFC's state stays the prestaged one. Whatever keeps the feed from
        running leaves the lane at the sensor as before; a stop or a motor found switched
        off ends it early, and the unit is told what was fed either way.

        A unit that keeps a record of the grip for its own load (`parked_swap_gripped`,
        the BMCU) is fed only while the hub reads clear, so its stock load can take the
        lane over. For a unit whose lane the module moves (`parked_swap_gear_follower`, the
        ViViD) the module keeps the grip itself (`gear_fed`) and backs the lane out of the
        gears before it pulls it back (`_unstage`, `_back_out_of_gears`), so neither is
        needed; the head's sensor of a ramming toolhead is its buffer's advance switch
        (AFC_lane.py:1803-1804), which the ViViD's docked feed ends on.

        :param job: the job, its docked feed done
        :return str: why the job must fail, empty when it goes on to ready
        """
        lane = job.incoming
        extruder = job.extruder
        distance = self.options[job.key]["gear_feed_distance"]
        if distance <= 0:
            return ""
        skip = self.mover.unsupported()
        stepper: Any = self._extruder_stepper(extruder)
        follower = self._unit_method(lane.unit_obj, GEAR_FOLLOWER_METHOD)
        gripped = self._unit_method(lane.unit_obj, GRIPPED_METHOD)
        if not extruder.has_toolhead_sensor:
            skip = f"{extruder.name} has no toolhead sensor to tell where the filament is"
        elif not lane.get_toolhead_pre_sensor_state():
            # A feed that met resistance before the sensor is only part of the way
            skip = f"{lane.name} did not reach the toolhead sensor of {extruder.name}"
        elif stepper is None:
            skip = f"{extruder.name} has no extruder stepper to drive"
        elif (follower is None
              and self._prestage_blocks_hub(lane)):
            # The stock load could not take over a gripped lane behind an occupied hub
            skip = f"the hub of {lane.name} reads occupied"
        elif (follower is None
              and gripped is None):
            # Interface section 7: the unit's stock load continues from its grip record
            skip = f"unit {lane.unit_obj.name} keeps no record of a grip for its own load"
        if skip:
            self.logger.info(f"Parked swap on {job.key}: {lane.name} is not fed into the "
                             f"gears, {skip}")
            return ""

        engage = self._unit_method(lane.unit_obj, ENGAGE_METHOD)
        if engage is not None:
            ok, reason = engage(lane, extruder)
            if not ok:
                return f"{lane.unit_obj.name} could not take up {lane.name}: {reason}"
        # A lane the module moves is the module's to back out until the finish engages it;
        # every other unit's lane counts as taken up, as before
        if (follower is None
            or engage is not None):
            job.engaged = True

        steppers = [stepper]
        if follower is not None:
            steppers.append(follower(lane))
        held = self._hold(job, self._with_selector(lane, steppers))
        if held:
            return held
        segment = distance / GEAR_FEED_SEGMENTS
        for _ in range(GEAR_FEED_SEGMENTS):
            if self._should_stop(job):
                break
            start, end = self.mover.queue_moves(steppers, segment, GEAR_FEED_SPEED,
                                                GEAR_FEED_ACCEL)
            job.gear_fed += segment
            self.mover.wait_move(end)
            off = [each.get_name() for each in steppers
                   if self.mover.cut_short(each.get_name(), start, end)]
            if off:
                self.logger.info(f"Parked swap on {job.key}: {', '.join(off)} was switched "
                                 f"off during the feed into the gears, {lane.name} is left "
                                 f"{job.gear_fed:.0f}mm in")
                break
        job.gear_fed = min(job.gear_fed, distance)
        # A lane's drive that fed with the gears is switched off again, as it is docked
        for follower_stepper in steppers[1:]:
            self.mover.disable_motor(follower_stepper)
        if gripped is not None:
            gripped(lane, extruder, job.gear_fed)
        return job.stop_reason

    def _docked_tip_form(self, job: ParkedSwapJob) -> str:
        """
        The rest of AFC's tip form on the docked head, then `tool_stn_unload` and the head's
        sensor check (design 6.8), all on the head's own extruder with the toolhead-free
        move. A BMCU follows by itself in the mode its docked pre-tip set. A unit that names
        its lane's stepper (`parked_swap_gear_follower`, the ViViD's drive) has it moved in
        step with every move, as AFC syncs the lane for its tip (AFC.py:2285). AFC's
        handler of the next head's pick, seconds after the release in a print, would switch
        that stepper off (AFC_functions.py:670-677); the steppers are held from the release
        on (`_release_steps_docked`), so that switch-off is held back until the hand-back and
        the tip is formed at once. A move still cut under the tip, by anything else, fails
        the job (`_docked_cut`), as for every tip move. On a ramming toolhead the lane alone
        takes the buffer back between the tip and `tool_stn_unload`, and there is no sensor
        check after them, as in AFC's buffer branch (AFC.py:2293-2328,
        `_docked_buffer_retract`).
        The moves between two pauses are queued in one go, as AFC's tip form queues them
        without waiting (AFC_form_tip.py:60, AFC.py:1178-1193). A pause of the skinny dip
        (AFC_form_tip.py:208, 210) is timed from the end of the move before it: these
        moves start up to the toolhead's lead after they are queued, so a pause counted
        from the queueing would be that much shorter. The heater is read before each move
        is queued, as Klipper's check_move reads it as a move is queued
        (extruder.py:762-766), and nothing is written to it.

        The U1's filament entangle detector of the head reads its extruder's position
        every 0.1 s while a print runs, docked head or not, and pauses the print on an
        extrusion its feeder's wheel does not see (filament_entangle_detect.py:133-164,
        203-240). A move on the private queue puts the extruder's position back at once
        and its steps come later, so a queued retract reads as an extrusion until it has
        run. The detector is told to skip its check for the time of these moves, as the
        U1's own feeder does around its loads and unloads (filament_feed.py:1807-1808,
        1821-1822), and reads the position again once every move queued here has ended.

        :param job: the job, its head docked
        :return str: why the tip form failed or stopped, empty once the head's sensor reads
            clear
        """
        extruder = job.extruder
        lane = job.outgoing
        steppers = self._docked_tip_steppers(job)
        reason = self._hold(job, steppers)
        if reason:
            return reason
        # The extruder's stepper and the follower's; the selector is only held
        steppers = steppers[:2]
        detectors = self._entangle_detectors(extruder)
        for detector in detectors:
            detector.skip_entangle_check(True)
        try:
            spans: List[Tuple[float, float]] = []
            for kind, distance, value in self._docked_job_moves(extruder, lane):
                if kind == TIP_PAUSE:
                    if spans:
                        self.mover.wait_end(spans[-1][1])
                    self.reactor.pause(self.reactor.monotonic() + value)
                    continue
                if kind == TIP_BUFFER:
                    # The lane alone, once the tip has run (_follow_refusal: only a unit
                    # naming its stepper gets here)
                    if spans:
                        self.mover.wait_move(spans[-1][1])
                    reason = self._docked_cut(steppers, spans)
                    if reason:
                        return reason
                    spans = []
                    reason = self._docked_buffer_retract(job, steppers[1], distance,
                                                         int(value))
                    if reason:
                        return reason
                    continue
                reason, span = self._queue_docked(job, steppers, distance, value)
                if reason:
                    return reason
                spans.append(span)
            if spans:
                self.mover.wait_move(spans[-1][1])
            reason = self._docked_cut(steppers, spans)
            if reason:
                return reason
            if extruder.tool_start == "buffer":
                return ""
            return self._docked_clear_sensor(job, steppers)
        finally:
            # Every stepper it moved, the lane's too: a move of the drive the MCU stopped on
            # the trailing switch is only over at its planned end
            self.mover.wait_handed_back(steppers)
            for detector in detectors:
                detector.skip_entangle_check(False)

    def _docked_tip_steppers(self, job: ParkedSwapJob) -> List[Any]:
        """
        The steppers the docked tip form moves: the head's extruder, the lane's stepper of
        a unit that names it (`parked_swap_gear_follower`, the ViViD's drive), and that
        unit's selector, which holds the lane the drive moves.

        :param job: the job
        :return list: the MCU steppers, the extruder's first, then the follower's
        """
        lane = job.outgoing
        steppers: List[Any] = [self._extruder_stepper(job.extruder)]
        follower = self._unit_method(lane.unit_obj, GEAR_FOLLOWER_METHOD)
        if follower is None:
            return steppers
        return self._with_selector(lane, steppers + [follower(lane)])

    def _docked_buffer_retract(self, job: ParkedSwapJob, stepper: Any, distance: float,
                               attempts: int) -> str:
        """
        A ramming toolhead's buffer taken back on the docked head by the lane alone, as
        AFC's unload does it after the tip (AFC.py:2296-2319, the attached release's
        `_retract_buffer`): a short move of the lane while the buffer does not read
        trailing, a settle of 0.5 s after each, and a failure once one more than
        `tool_max_unload_attempts` moves have not brought it back; none at all when that is
        0. The moves are the lane's short ones on the toolhead-free queue. A move a pick
        switched off under it is made again, the rule of a background move that ends on a
        switch (`_background_move`), up to `GUARD_RETRIES` times. Where the trailing
        switch can stop the lane in the MCU, the same length is moved in one move armed on
        it first (`_docked_buffer_in_mcu`); the short moves go on from there only when that
        falls back to chunks.

        :param job: the job
        :param stepper: the lane's stepper
        :param distance: mm of one move, negative
        :param attempts: tool_max_unload_attempts
        :return str: why the buffer did not come back, empty when it did
        """
        lane = job.outgoing
        speed, accel = lane.get_speed_accel(SpeedMode.SHORT)
        name = stepper.get_name()
        tries = 0
        cuts = 0
        owner = getattr(lane, "drive_stepper", None)
        sensor = self._sensor(job.extruder, f"{lane.name} buffer",
                              self._stepper_endstop(owner, "buffer_trailing"), True,
                              lambda: bool(lane.get_trailing()), owner, stepper)
        if sensor.refusal:
            self._note_sensor_stop(sensor, f"{SENSOR_STOP_CHUNKS}: {sensor.refusal}")
        elif attempts > 0:
            tries, reason = self._docked_buffer_in_mcu(job, stepper, sensor, distance, attempts)
            if reason:
                return reason
        while (not lane.get_trailing()
               and attempts > 0):
            if tries > attempts:
                return (f"Buffer did not become compressed after {attempts} short moves on the "
                        "docked head.\nSetting and increasing 'tool_max_unload_attempts' in "
                        "AFC.cfg may improve unloading reliability")
            reason = self._stop_check(job)
            if reason:
                return reason
            start, end, _ = self.mover.queue_move(stepper, distance, speed, accel)
            self.mover.wait_move(end)
            if self.mover.cut_short(name, start, end):
                cuts += 1
                if cuts > GUARD_RETRIES:
                    return f"{name} was switched off {cuts} times during a background move"
                continue
            tries += 1
            self.logger.info(f"Parked swap: retracting the buffer of {job.extruder.name} on "
                             f"the docked head, try {tries}")
            self.reactor.pause(self.reactor.monotonic() + BUFFER_SETTLE_S)
            if tries > attempts:
                return (f"Buffer did not become compressed after {attempts} short moves on the "
                        "docked head.\nSetting and increasing 'tool_max_unload_attempts' in "
                        "AFC.cfg may improve unloading reliability")
        return ""

    def _docked_buffer_in_mcu(self, job: ParkedSwapJob, stepper: Any, sensor: SensorStop,
                              distance: float, attempts: int) -> Tuple[int, str]:
        """
        The buffer taken back on the docked head in one move of the lane that the MCU stops
        on the buffer's trailing switch (`_sensor_leg`), as long as every short move AFC
        may make (one more than its attempts, AFC.py:2297-2306), then AFC's settle of
        0.5 s. Its moves are over before the lane is left to the next step.

        :param job: the job
        :param stepper: the lane's stepper
        :param sensor: the trailing switch, which may stop the lane in the MCU
        :param distance: mm of one short move, negative
        :param attempts: tool_max_unload_attempts, above 0
        :return tuple: the short moves that length counts as, and why the job must stop
            (empty when it goes on)
        """
        lane = job.outgoing
        if lane.get_trailing():
            return 0, ""
        speed, accel = lane.get_speed_accel(SpeedMode.SHORT)
        limit = abs(distance) * (attempts + 1)
        self.logger.info(f"Parked swap: retracting the buffer of {job.extruder.name} on the "
                         f"docked head to its trailing switch, up to {limit:.0f}mm")
        try:
            moved, reason, left = self._sensor_leg(stepper, distance * (attempts + 1), speed,
                                                   accel, abs(distance),
                                                   lambda: self._should_stop(job),
                                                   lambda: bool(lane.get_trailing()), sensor)
        finally:
            self.mover.wait_handed_back([stepper])
        if reason:
            return 0, job.stop_reason or reason
        self.reactor.pause(self.reactor.monotonic() + BUFFER_SETTLE_S)
        if left > 0:
            return int(moved // abs(distance)), ""
        return attempts + 1, ""

    def _entangle_detectors(self, extruder: AFCExtruder) -> List[Any]:
        """
        The U1's filament entangle detectors that watch a head's extruder: each
        `[filament_entangle_detect <name>]` names its extruder (`extruder`,
        filament_entangle_detect.py:28) and starts only with its extruder, feeder and the
        print's objects found (`init_ok`, filament_entangle_detect.py:79-90); one that has
        not started has nothing to read.

        :param extruder: the docked head
        :return list: the detectors
        """
        found: List[Any] = []
        for _, detector in self.printer.lookup_objects("filament_entangle_detect"):
            if (getattr(detector, "extruder_name", None) == extruder.th_extruder_name
                and getattr(detector, "init_ok", False)):
                found.append(detector)
        return found

    def _queue_docked(self, job: ParkedSwapJob, steppers: List[Any], distance: float,
                      speed: float) -> Tuple[str, Tuple[float, float]]:
        """
        Queue one move of the docked tip form, after the stop check and the heater check,
        at the speed and acceleration Klipper would give it as an extrude only move.

        :param job: the job
        :param steppers: the extruder's stepper
        :param distance: mm, negative to retract
        :param speed: the requested mm/s
        :return tuple: why the move was not queued, empty when it was, and its start and
            end print times
        """
        reason = self._stop_check(job)
        if reason:
            return reason, (0.0, 0.0)
        reason = self._docked_heater_refusal(job.extruder)
        if reason:
            return reason, (0.0, 0.0)
        speed, accel = self._extrude_limits(job.extruder, speed)
        start, end = self.mover.queue_moves(steppers, distance, speed, accel)
        return "", (start, end)

    def _docked_heater_refusal(self, extruder: AFCExtruder) -> str:
        """
        The heater read before each docked move: Klipper's check_move does not see a move
        on the private queue, so its cold extrude check (extruder.py:762-766) is made here,
        read only.

        :param extruder: the docked head
        :return str: why the head must not move filament, empty when it may
        """
        heater, temp, _ = self._heater_reading(extruder)
        if (not heater.can_extrude
            or temp < heater.min_extrude_temp):
            return (f"{extruder.name} is at {temp:.1f}C, below its min_extrude_temp of "
                    f"{heater.min_extrude_temp:.1f}C, so the tip cannot be formed on the "
                    "docked head. The parked swap sets no temperature.")
        return ""

    def _docked_cut(self, steppers: List[Any], spans: List[Tuple[float, float]]) -> str:
        """
        Whether a motor was switched off under any move of the docked tip form. Such a move
        cannot be made again without changing the tip, so the job fails.

        :param steppers: the steppers moved
        :param spans: start and end print time of each move, in order
        :return str: why the tip form failed, empty when every move was made
        """
        off: List[str] = []
        for stepper in steppers:
            name = stepper.get_name()
            cut = False
            for start, end in spans:
                if self.mover.cut_short(name, start, end):
                    cut = True
            if cut:
                off.append(name)
        if off:
            return (f"{', '.join(off)} was switched off during the tip form on the docked "
                    "head, the tip is not formed as it should be")
        return ""

    def _docked_clear_sensor(self, job: ParkedSwapJob, steppers: List[Any]) -> str:
        """
        After the docked retract the head's sensor must read clear; filament still detected
        there fails the job. A few extra short retracts are tried first, on the docked
        head. Ported from the release's own `_clear_toolhead_sensor`, itself from the BMCU
        unit's (AFC_BMCU.py:3065-3092).

        :param job: the job
        :param steppers: the extruder's stepper
        :return str: why the sensor is not clear, empty when it reads clear or there is none
        """
        extruder = job.extruder
        lane = job.outgoing
        if not extruder.has_toolhead_sensor:
            return ""
        tries = 0
        attempts = lane.tool_max_unload_attempts or 0
        while lane.get_toolhead_pre_sensor_state():
            if tries >= attempts:
                return (f"filament of {lane.name} is still detected at the toolhead sensor "
                        f"after the tip form on the docked head, tool_stn_unload "
                        f"({extruder.tool_stn_unload:.0f}mm) and {tries} extra moves. Check "
                        "the toolhead for a jam before resuming.")
            tries += 1
            self.logger.info(f"Parked swap: toolhead sensor still triggered for {lane.name} "
                             f"on the docked head, extra retract {tries}/{attempts}")
            reason, span = self._queue_docked(job, steppers, lane.short_move_dis * -1,
                                              extruder.tool_unload_speed)
            if reason:
                return reason
            self.mover.wait_move(span[1])
            reason = self._docked_cut(steppers, [span])
            if reason:
                return reason
        return ""

    def _job_fail(self, job: ParkedSwapJob, reason: str) -> None:
        """
        A failed or stopped background job: stop the unit's own motor and keep the reason
        for the finish command. The print is not paused here.

        :param job: the job
        :param reason: why it failed
        """
        self._abort_unit(job.active_lane)
        job.error = reason
        job.report_at_finish = not job.reported
        if job.cancelled:
            job.phase = PHASE_CANCELLED
            job.result = RESULT_CANCELLED
            self.logger.info(f"Parked swap on {job.key} cancelled: {reason}")
        else:
            job.phase = PHASE_FAILED
            job.result = RESULT_FAILED
            self.logger.error(f"Parked swap on {job.key} failed in the background, the print "
                              f"goes on until the tool change for {job.incoming.name}: {reason}")

    def _abort_unit(self, lane: AFCLane) -> None:
        """
        Call the unit's `parked_swap_abort` for a lane, when the unit has one.

        :param lane: the lane whose motor to stop
        """
        abort = self._unit_method(lane.unit_obj, ABORT_METHOD)
        if abort is None:
            return
        try:
            abort(lane)
        except Exception as e:
            self.logger.debug(f"Parked swap: abort of {lane.name} raised: {e}")

    def _request_stop(self, job: ParkedSwapJob, reason: str) -> None:
        """
        Tell a job to stop at its next check. The first reason given is kept.

        :param job: the job
        :param reason: why it must stop
        """
        if not job.stop_reason:
            job.stop_reason = reason

    def _should_stop(self, job: ParkedSwapJob) -> bool:
        """
        The `should_stop` a unit method polls between operations and inside waits.

        :param job: the job
        :return bool: True once the job must stop
        """
        return bool(self._stop_check(job))

    def _stop_check(self, job: ParkedSwapJob) -> str:
        """
        Whether the job must stop, looking for a new cause when none is recorded yet.

        :param job: the job
        :return str: the stop reason, empty while the job may go on
        """
        if not job.stop_reason:
            job.stop_reason = self._stop_cause(job)
        return job.stop_reason

    def _stop_cause(self, job: ParkedSwapJob) -> str:
        """
        The events that stop a move (design section 8): a shutdown, the print cancelled,
        runout of the lane it is moving. A paused print stops nothing, and neither does a
        pick of the job's head: the picking command waits for the job instead.

        :param job: the job
        :return str: the cause, empty when there is none
        """
        if self.printer.is_shutdown():
            return "the printer shut down"
        if self._print_cancelled(job):
            job.cancelled = True
            job.print_cancelled = True
            return "the print was cancelled"
        lane = job.active_lane
        if not lane.prep_state:
            return f"runout: {lane.name} reports no filament"
        return ""

    def _print_cancelled(self, job: ParkedSwapJob) -> bool:
        """
        Whether the print the job was started in has been cancelled.

        :param job: the job
        :return bool: True when the job began in a print and print_stats now reads cancelled
        """
        if not job.started_in_print:
            return False
        print_stats = self.printer.lookup_object("print_stats")
        state = print_stats.get_status(self.reactor.monotonic())["state"]
        return bool(state == "cancelled")

    # The finish (design 6.4)

    def finish(self, lane: AFCLane, purge_length: Optional[float] = None, *, gcmd: AFCGcmd) -> None:
        """
        The finish command's work: wait for the job; after a failed job raise AFC's lane
        error; after a good one pick the head, load to the nozzle and purge. Without a job
        it does nothing, so the stock tool change that follows does the whole swap.

        :param lane: the lane the tool change that follows is for
        :param purge_length: length for the poop macro, None for AFC's default
        :param gcmd: command context AFC runs scripts and reports errors through
        """
        job = None
        key = self._extruder_key(lane.extruder_obj)
        if key is not None:
            job = self.jobs.get(key)
        if (job is not None
            and job.phase == PHASE_READY
            and self._ready_job_stale(job)):
            if self._close_stale(job, gcmd=gcmd):
                return
        if (job is None
            or not self._finish_pending(job)):
            self.logger.info(f"CHANGE_TOOL_PARKED_FINISH: no parked swap to finish for "
                             f"{lane.name}, the tool change does the swap")
            return
        if job.running:
            self._wait_for_job(job)
        if not job.running:
            self._flush_leds(job, gcmd=gcmd)
        if job.report_at_finish:
            self._report_job_failure(job, True, gcmd=gcmd)
            return
        if job.incoming is not lane:
            lost = self._close_without_finish(job, f"the job prepared {job.incoming.name} but "
                                                   f"the finish was asked for {lane.name}",
                                              False, gcmd=gcmd)
            if not lost:
                self.logger.info(f"CHANGE_TOOL_PARKED_FINISH: no parked swap to finish for "
                                 f"{lane.name}, the tool change does the swap")
            return
        job.phase = PHASE_FINISH
        job.docked = False
        self._finish_ready(job, purge_length, gcmd=gcmd)

    def _finish_pending(self, job: ParkedSwapJob) -> bool:
        """
        Whether a job record still needs the finish command.

        :param job: the record
        :return bool: True for a running job, a job waiting ready and an unreported failure
        """
        return (job.running
                or job.phase == PHASE_READY
                or job.report_at_finish)

    def _job_budget(self, job: ParkedSwapJob) -> float:
        """
        The finish's time budget for a job: `job_timeout`, or the worst case a unit states
        for its own pull-back plus feed (`parked_swap_time_budget`) when that is longer,
        and the module's own docked tip form and feed into the gears on top.

        :param job: the job
        :return float: seconds
        """
        budget = self.job_timeout
        for unit in (job.outgoing.unit_obj, job.incoming.unit_obj):
            unit_budget = self._unit_method(unit, TIME_BUDGET_METHOD)
            if unit_budget is not None:
                budget = max(budget, float(unit_budget()))
        budget += job.tip_form_time
        distance = self.options[job.key]["gear_feed_distance"]
        if (distance > 0
            and job.feed_position == FEED_DOCKED):
            budget += GEAR_FEED_SEGMENTS * self.mover.move_time(
                distance / GEAR_FEED_SEGMENTS, GEAR_FEED_SPEED, GEAR_FEED_ACCEL)
        return budget

    def _wait_for_job(self, job: ParkedSwapJob) -> None:
        """
        Wait for a running job, up to its time budget. A job still running past it is told
        to stop and is a failure. A job told to stop for any other reason, a cancelled
        print among them, is not waited for any longer: BMCU-Klipper's foreground wait
        gives up on a cancel request at once (manager.py:11016-11017). The budget is the
        job's current one: a leg that falls back from the stop in the MCU to chunks while
        the job runs grows it (`_note_sensor_stop`).

        :param job: the running job
        """
        base = self._job_budget(job)
        start = self.reactor.monotonic()
        while job.running:
            if job.stop_reason:
                break
            now = self.reactor.monotonic()
            budget = base + job.extra_time
            if now >= start + budget:
                self._request_stop(job, f"the background job did not end within {budget:.0f}s")
                self._abort_unit(job.active_lane)
                break
            self.reactor.pause(now + JOB_WAIT_POLL_S)
        self._wait_for_stop(job)

    def _wait_for_stop(self, job: ParkedSwapJob) -> None:
        """
        Wait for a job told to stop to end, so nothing the caller does next meets a move
        of the job: up to `STOP_WAIT_S` for the unit's method to return, and always until
        every move the module itself queued has ended. BMCU-Klipper's wait while
        cancelling (manager.py:9873-9882) waits its whole background budget again; that is
        not taken over, a stopped job owes no more than its last move.

        :param job: the job, told to stop or ended
        """
        deadline = self.reactor.monotonic() + STOP_WAIT_S
        while job.running:
            now = self.reactor.monotonic()
            if (now >= deadline
                and not self.mover.moving()):
                job.phase = PHASE_FAILED
                job.result = RESULT_FAILED
                job.error = (f"{job.stop_reason} and the unit did not stop within "
                             f"{STOP_WAIT_S:.0f}s")
                job.report_at_finish = True
                break
            self.reactor.pause(now + SHORT_POLL_S)

    def _report_job_failure(self, job: ParkedSwapJob, pause: bool, *, gcmd: AFCGcmd) -> None:
        """
        Report a background failure. At the finish it is AFC's normal lane error, which
        pauses a print, as BMCU-Klipper raises its background failure at the next tool
        change (manager.py:11052-11063); once the issue is resolved the stock tool change
        that follows does the rest. In a pick it is only logged, the tool change being
        already under way, and goes on from the true state the job left. After a cancelled
        print it is only logged.

        A job whose unit no longer holds the record of the lane its feed left at the head
        (`_record_lost`) is a failure like a lane left half way: the tool change cannot
        take the lane over, so it is said where the lane is and how to clear it.

        A job that stopped or failed with its incoming lane still fed past an occupied hub
        (`_left_past_hub`) is said so, and closed as a ready job no finish runs for is
        (`_close_without_finish`): the lane is pulled back to its unit, in the background
        at the finish (the head is still docked) and inline in a pick, so the stock change
        can load it. After a cancelled print the job leaves the state it reached (design
        section 8), and a job whose unit did not stop is still running, so for either that
        is only logged, with how to clear it.

        :param job: the failed or cancelled job
        :param pause: True for AFC's lane error, False to log only
        :param gcmd: command context AFC runs scripts and reports errors through
        """
        afc = self.afc
        job.report_at_finish = False
        job.reported = True
        extruder = job.extruder
        if self._left_past_hub(job):
            # A job whose unit did not stop is still running (`_wait_for_stop`)
            cleared = bool(not job.print_cancelled
                           and not job.running)
            where = self._past_hub_text(job, cleared, not pause)
            text = f"parked swap {job.result} in the background: {job.error}\n{where}"
            if (pause
                and job.running
                and not job.print_cancelled):
                # Nothing pulls the lane back: the finish raises AFC's lane error, so the
                # print does not run on into the hub error of the tool change
                afc.afc_stats.increase_load_error_count(afc)
                afc.error.handle_lane_failure(job.incoming, text, pause=afc.function.in_print(),
                                              gcmd=gcmd)
                return
            self.logger.info(f"Parked swap on {job.key}: {text}")
            if cleared:
                # The stop was asked of the job's own work, which has ended; a cause still
                # in force, a shutdown or a runout of the lane, is found again (`_stop_cause`)
                job.stop_reason = ""
                self._close_without_finish(job, f"it {job.result} with {job.incoming.name} "
                                                "fed past its hub", not pause, gcmd=gcmd)
            return
        message = f"parked swap {job.result} in the background: {job.error}\n"
        if self._record_lost(job):
            # The tool change cannot take the lane over from where the feed left it
            lane = job.incoming
            message += self._record_lost_text(job)
        elif job.active_lane.status not in (AFCLaneState.TOOL_UNLOADING,
                                            AFCLaneState.TOOL_LOADING):
            # Only a lane left half way is an error: "Tool Unloading" or "Tool Loading" is
            # the state design section 8 leaves it in. Anything else means nothing was half
            # done, or a tool change has dealt with the lane since.
            self.logger.info(f"CHANGE_TOOL_PARKED_FINISH: the parked swap on {job.key} "
                             f"{job.result} ({job.error}) and left no lane half way, the tool "
                             "change does the swap")
            return
        elif job.outgoing.status == AFCLaneState.TOOL_UNLOADING:
            # The release wrote the lane out of the head (`_write_out_of_head`). A stock load
            # then stops at the head's sensor or at its unit's own checks while filament is
            # still there, so the message says how to clear it (`_clear_advice`).
            lane = job.outgoing
            advice = self._clear_advice(lane)
            if job.tip_form == TIP_DOCKED:
                message += (f"{lane.name} is not set as loaded in {extruder.name}: its "
                            "filament was taken out of the nozzle on the docked head, but its "
                            "tip form, unload or pull-back did not end, so it may still be in "
                            "the extruder gears or in the tube. Retract it out of the gears "
                            f"with the extruder if it is still there, then {advice}.")
            else:
                message += (f"{lane.name} is not set as loaded in {extruder.name}: its tip "
                            "was formed and its filament retracted past the toolhead sensor, "
                            "but it was not pulled back to its unit, so it may still be in "
                            f"the tube. To clear it, {advice}.")
            message += (f" Then the tool change for {job.incoming.name} loads "
                        f"{job.incoming.name}.")
        else:
            lane = job.incoming
            message += (f"{job.outgoing.name} was pulled back and {lane.name} did not reach "
                        f"{extruder.name}. Check the filament path of {lane.name}, once the "
                        f"issue is resolved the tool change for {lane.name} loads it.")
        if job.print_cancelled:
            self.logger.info(f"Parked swap on {job.key}: {message}")
            return
        if lane is job.outgoing:
            # AFC.py:2671
            afc.afc_stats.increase_unload_error_count(afc)
        else:
            # AFC.py:2723
            afc.afc_stats.increase_load_error_count(afc)
        if not pause:
            self.logger.error(f"Parked swap on {job.key}: {message}\nThe tool change under "
                              "way goes on from this state.")
            return
        afc.error.handle_lane_failure(lane, message, pause=afc.function.in_print(), gcmd=gcmd)

    def _record_lost(self, job: ParkedSwapJob) -> bool:
        """
        Whether the unit of a job's incoming lane no longer holds the record of the lane
        its docked feed left at the head (`parked_swap_holds`, the BMCU's prestage and
        grip record, which AFC_BMCU_STOP and a restart forget): its stock load then cannot
        take the lane over and stops at the head's sensor. A unit without the method is
        taken to hold it, as before.

        :param job: the job
        :return bool: True when the lane is still where the feed left it and its unit says
            it no longer holds the record
        """
        lane = job.incoming
        holds = self._unit_method(lane.unit_obj, HOLDS_METHOD)
        return bool(job.prestaged
                    and not lane.tool_loaded
                    and holds is not None
                    and not holds(lane))

    def _record_lost_text(self, job: ParkedSwapJob) -> str:
        """
        Where a lane whose unit lost the record of its feed is, and how to clear it: out of
        the gears with the extruder first when the job fed it into them, then the unit's
        own advice (`_clear_advice`). The head's sensor is read: a feed that met resistance
        short of it left the lane in the tube, where the stock load does not stop at the
        sensor (the BMCU's advice follows the sensor as well).

        :param job: the job, its unit's record lost
        :return str: the text
        """
        lane = job.incoming
        extruder = job.extruder
        if not lane.get_toolhead_pre_sensor_state():
            return (f"{lane.name} is not set as loaded in {extruder.name}. Its filament is "
                    f"short of the toolhead sensor of {extruder.name}, in the tube, where the "
                    f"parked swap's feed stopped, and {lane.unit_obj.name} no longer holds the "
                    f"record of that feed. To clear it, {self._clear_advice(lane)}.")
        where = f"at the toolhead sensor of {extruder.name}"
        gears = ""
        if job.gear_fed > 0:
            where += f" and {job.gear_fed:.0f}mm into its gears"
            gears = "retract it out of the gears with the extruder first, then "
        return (f"{lane.name} is not set as loaded in {extruder.name}. Its filament is {where}, "
                f"where the parked swap fed it, but {lane.unit_obj.name} no longer holds the "
                f"record of that feed, so the tool change cannot take {lane.name} over and its "
                f"load stops at the toolhead sensor. To clear it, {gears}"
                f"{self._clear_advice(lane)}. Then the tool change for {lane.name} loads it.")

    def _left_past_hub(self, job: ParkedSwapJob) -> bool:
        """
        Whether a job's incoming lane is still where the docked feed left it, past a hub
        that reads occupied (`_prestage_blocks_hub`) and not loaded since: a stock load
        through that hub stops with AFC's hub error (AFC.py:1764-1770) until the lane is
        back in its unit.

        :param job: the job
        :return bool: True while the lane is left there
        """
        lane = job.incoming
        return bool(job.prestaged
                    and not lane.tool_loaded
                    and self._prestage_blocks_hub(lane))

    def _past_hub_text(self, job: ParkedSwapJob, cleared: bool, inline: bool) -> str:
        """
        Where a job left its incoming lane past an occupied hub, and what happens to it:
        the module pulls it back, now or in the background with a pick of the head waiting
        for it (`_close_without_finish`), its result logged after; or, when it does not,
        how to clear it: out of the gears with the extruder first when the job fed it into
        them, then the unit's own advice (`_clear_advice`).

        :param job: the job, its lane left past the hub
        :param cleared: True when the module pulls the lane back
        :param inline: True when it does so before the calling command goes on
        :return str: the text
        """
        lane = job.incoming
        extruder = job.extruder
        where = f"{lane.name} is fed past its hub, which reads occupied"
        if job.gear_fed > 0:
            where += f", and is {job.gear_fed:.0f}mm in the gears of {extruder.name}"
        text = (f"{where}, so a tool change through that hub stops with AFC's hub error until "
                "it is back in its unit.")
        if cleared:
            back = "pulls it back to its unit"
            if job.gear_fed > 0:
                back = "backs it out of the gears and pulls it back to its unit"
            when = "now"
            if not inline:
                when = f"in the background, a pick of {extruder.name} waits for that"
            return (f"{text} The parked swap {back} {when}, so the tool change for {lane.name} "
                    "can load it.")
        gears = ""
        if job.gear_fed > 0:
            gears = "retract it out of the gears with the extruder first, then "
        return f"{text} To clear it, {gears}{self._clear_advice(lane)}."

    def _clear_advice(self, lane: AFCLane) -> str:
        """
        How to clear a lane a failed job left in the path, out of the head in AFC's state:
        the unit's own advice when it has one (`parked_swap_clear_advice`, a clause that
        starts in lower case with no final period), else AFC's advice for filament left in
        the path (AFC.py:2308-2311).

        :param lane: the lane left in the path
        :return str: the advice, a clause
        """
        clear_advice = self._unit_method(lane.unit_obj, CLEAR_ADVICE_METHOD)
        if clear_advice is not None:
            advice = str(clear_advice(lane))
            if advice:
                return advice
        return (f"pull it back with LANE_MOVE for {lane.name} until the toolhead sensor and "
                f"the hub read clear, or run AFC_RESET and select {lane.name}")

    def _finish_fail(self, job: ParkedSwapJob, reason: str, *, gcmd: AFCGcmd) -> None:
        """
        A failure in the finish itself: AFC's normal lane error, which pauses a print.
        Nothing claims the lane is in the head: the extruder is still empty in AFC's state.
        A prestaged lane the unit has not taken up yet, past an occupied hub, is first
        pulled back to its unit, so the stock tool change that follows the resume can load
        it. A lane whose unit no longer holds the record of its feed (`_record_lost`) has
        to be cleared first, which the text says.

        :param job: the job
        :param reason: why the finish failed
        :param gcmd: command context AFC runs scripts and reports errors through
        """
        afc = self.afc
        lane = job.incoming
        job.phase = PHASE_FAILED
        job.result = RESULT_FAILED
        job.error = reason
        message = f"parked swap finish failed: {reason}\n"
        if self._record_lost(job):
            message += self._record_lost_text(job)
            afc.error.handle_lane_failure(lane, message, pause=afc.function.in_print(), gcmd=gcmd)
            return
        if job.engaged:
            # As a load_sequence failure past the toolhead sensor leaves it (AFC.py:1988-1993)
            message += (f"{lane.name} is not set as loaded, but its unit has taken it up and "
                        f"follows {job.extruder.name}: the tool change cannot load it again. "
                        f"To resolve set lane loaded with `SET_LANE_LOADED LANE={lane.name}` "
                        "macro, then load into the extruder gears with the extrude button "
                        "until the color fully changes.")
            if afc.function.in_print():
                message += "\nOnce filament is fully loaded click resume to continue printing"
            afc.error.handle_lane_failure(lane, message, pause=afc.function.in_print(), gcmd=gcmd)
            return
        why = ""
        unstaged = False
        if (job.prestaged
            and self._prestage_blocks_hub(lane)):
            why = self._unstage(job)
            unstaged = not why
        if self._prestage_blocks_hub(lane):
            if why:
                message += f"Pulling {lane.name} back to its unit failed: {why}\n"
            # AFC's own advice for filament left past the hub (AFC.py:2308-2311), after the
            # extruder's retract when the job fed it into the gears
            gears = ""
            if job.gear_fed > 0:
                gears = (f"It is still {job.gear_fed:.0f}mm in the gears of "
                         f"{job.extruder.name}: retract it out of them with the extruder "
                         "first. ")
            message += (f"{lane.name} is not set as loaded in {job.extruder.name}, but its "
                        "filament is past the hub and the hub reads occupied, so the tool "
                        f"change cannot load it from there. {gears}Retract it with LANE_MOVE "
                        f"for {lane.name} until the hub is no longer triggered, or run "
                        f"AFC_RESET and select {lane.name}, then resume.")
        elif unstaged:
            message += (f"{lane.name} was pulled back to its unit. Once the issue is "
                        f"resolved the tool change for {lane.name} loads it.")
        else:
            message += (f"{lane.name} is not set as loaded in {job.extruder.name}, its filament "
                        "may be at the toolhead sensor. Once the issue is resolved the tool "
                        f"change for {lane.name} loads it.")
        afc.error.handle_lane_failure(lane, message, pause=afc.function.in_print(), gcmd=gcmd)

    def _finish_ready(self, job: ParkedSwapJob, purge_length: Optional[float],
                      *, gcmd: AFCGcmd) -> None:
        """
        Finish a job whose background work is done, framed as CHANGE_TOOL frames a change
        (AFC.py:2606-2611, 2644-2654, 2713-2723, 2743) so the toolhead ends where the
        slicer expects and the stock `T<n>` that follows finds the lane already loaded.

        :param job: the ready job
        :param purge_length: length for the poop macro, None for AFC's default
        :param gcmd: command context AFC runs scripts and reports errors through
        """
        afc = self.afc
        lane = job.incoming
        job.active_lane = lane
        afc.afcDeltaTime.set_start_time()
        afc.next_lane_load = lane.name
        try:
            afc.save_pos()
            afc.in_toolchange = True
            self.logger.info(f"Parked swap finish - {lane.name} on {job.extruder.name}")
            if (not afc.error_state
                and afc.number_of_toolchanges != 0
                and afc.current_toolchange != afc.number_of_toolchanges):
                afc.current_toolchange += 1
                self.logger.raw(f"//      Change {afc.current_toolchange} out of "
                                f"{afc.number_of_toolchanges}")

            reason = self._finish_steps(job, purge_length, gcmd=gcmd)
            if reason:
                self._finish_fail(job, reason, gcmd=gcmd)
            else:
                job.phase = PHASE_DONE
                job.result = RESULT_OK
            if (not reason
                and not afc.error_state):
                # As AFC's own change: outside a print the toolhead stays where the load
                # ended unless restore_position_outside_print asks for the move back
                afc.restore_pos(move=bool(afc.restore_position_outside_print
                                          or afc.function.in_print()))
                total_time = afc.afcDeltaTime.log_total_time("Total change time:")
                afc.afc_stats.average_toolchange_time.average_time(total_time)
                afc.in_toolchange = False
                job.extruder.estats.increase_toolcount_change()
            else:
                afc.afc_stats.increase_load_error_count(afc)
        except Exception:
            self._unexpected_error(job, "CHANGE_TOOL_PARKED_FINISH", gcmd=gcmd)
            afc.afc_stats.increase_load_error_count(afc)
        finally:
            afc.next_lane_load = None

    def _finish_steps(self, job: ParkedSwapJob, purge_length: Optional[float],
                      *, gcmd: AFCGcmd) -> str:
        """
        The finish's steps in TOOL_LOAD's order: its checks and the pick (AFC.py:1651-1679),
        the load to the nozzle, then its tail from the purge to `post_load_macro`
        (AFC.py:1710-1756). TOOL_LOAD's capture and restore of the toolhead temperature are
        left out: the print owns every temperature.

        :param job: the job
        :param purge_length: length for the poop macro, None for AFC's default
        :param gcmd: command context AFC runs scripts and reports errors through
        :return str: why a step failed, empty when the lane is loaded and purged
        """
        afc = self.afc
        lane = job.incoming
        extruder = job.extruder

        if not afc.function.check_homed(gcmd=gcmd):
            return "the printer is not homed"
        error_str = afc.verify_macro_positions()
        if error_str:
            return f"macro positions are not set.\n{error_str}"
        afc.function.check_absolute_mode("CHANGE_TOOL_PARKED_FINISH")

        # Design 6.4 step 2: AFC's own pick
        if afc.function.get_current_extruder() != extruder.th_extruder_name:
            lane.tool_swap(gcmd=gcmd)
        if afc.function.get_current_extruder() != extruder.th_extruder_name:
            return f"{extruder.name} is not the active head after the tool swap"

        afc.current_state = State.LOADING
        afc.current_loading = lane.name
        afc._set_display_status('pushing', True, gcmd=gcmd)
        try:
            reason = self._finish_load(job, gcmd=gcmd)
        finally:
            afc._set_display_status('pushing', False, gcmd=gcmd)
        if reason:
            return reason

        lane.unit_obj.lane_tool_loaded(lane, gcmd=gcmd)
        lane.espooler.do_assist_move()
        self._poop_kick_wipe(job, purge_length, gcmd=gcmd)

        lane.enable_fault_detection()
        extruder.lane_loaded = lane.name
        afc.spool.set_active_spool(lane.spool_id)
        lane.unit_obj.lane_tool_loaded(lane, gcmd=gcmd)
        afc.save_vars()
        afc.current_state = State.IDLE
        lane.get_td1_data_load()
        load_time = afc.afcDeltaTime.log_major_delta(f"{lane.name} is now loaded in toolhead",
                                                     False)
        afc.afc_stats.average_tool_load_time.average_time(load_time)

        extruder.estats.tc_tool_load.increase_count()
        lane.lane_load_count.increase_count()
        lane.espooler.stats.update_database()

        if afc.post_load_macro is not None:
            afc.gcode.run_script_from_command(afc.post_load_macro)
        return ""

    def _poop_kick_wipe(self, job: ParkedSwapJob, purge_length: Optional[float],
                        *, gcmd: AFCGcmd) -> None:
        """
        The finish's purge. Without a `purge_cmd` it is AFC's own `do_poop_kick_wipe`. With
        one it is a port of it (AFC.py:1560-1598) with `purge_cmd` in the place of
        `poop_cmd`, everything else as AFC has it: `purge_cmd` is the command that purges
        the length the finish is given, where the U1 template's `SNAPMAKER_PURGE` reads its
        length as `params['purge_length']` (templates/u1_macros/Snapmaker_macros.cfg:44)
        and Klipper hands it the name in upper case (gcode.py:321), so it always purges its
        default 60 mm.

        :param job: the job, its lane loaded to the nozzle
        :param purge_length: length to purge, None for the command's default
        :param gcmd: command context AFC runs scripts and reports errors through
        """
        afc = self.afc
        lane = job.incoming
        extruder = job.extruder
        purge_cmd = self.purge_cmd_effective[job.key]
        if not purge_cmd:
            afc.do_poop_kick_wipe(cur_lane=lane, cur_extruder=extruder,
                                  purge_length=purge_length, gcmd=gcmd)
            return
        # AFC.py:1570-1574
        if afc.poop:
            if purge_length is not None:
                self.gcode.run_script_from_command(f"{purge_cmd} PURGE_LENGTH={purge_length} "
                                                   f"EXTRUDER={extruder.name}")
            else:
                self.gcode.run_script_from_command(f"{purge_cmd} EXTRUDER={extruder.name}")
            # AFC.py:1577-1578
            afc.afcDeltaTime.log_with_time("TOOL_LOAD: After poop")
            afc.function.log_toolhead_pos()
            # AFC.py:1580-1583
            if afc.wipe:
                self.gcode.run_script_from_command(f"{afc.wipe_cmd} EXTRUDER={extruder.name}")
                afc.afcDeltaTime.log_with_time("TOOL_LOAD: After first wipe")
                afc.function.log_toolhead_pos()
        # AFC.py:1585-1588
        if afc.kick:
            self.gcode.run_script_from_command(f"{afc.kick_cmd} EXTRUDER={extruder.name}")
            afc.afcDeltaTime.log_with_time("TOOL_LOAD: After kick")
            afc.function.log_toolhead_pos()
        # AFC.py:1590-1593
        if afc.wipe:
            self.gcode.run_script_from_command(f"{afc.wipe_cmd} EXTRUDER={extruder.name}")
            afc.afcDeltaTime.log_with_time("TOOL_LOAD: After second wipe")
            afc.function.log_toolhead_pos()
        # AFC.py:1595-1598
        afc.toolhead.wait_moves()
        lane.need_purge = False

    def _finish_load(self, job: ParkedSwapJob, *, gcmd: AFCGcmd) -> str:
        """
        From the pick to the nozzle, as TOOL_LOAD goes on from "Loading". With the forward
        feed position the straight move and the feed run first. Then the chute, the
        temperature check, the unit's engage, and the part of `load_sequence` that follows
        the filament reaching the head's sensor, copied because that function cannot be
        entered halfway (AFC.py:1970-1974, 1982-2031).

        :param job: the job
        :param gcmd: command context AFC runs scripts and reports errors through
        :return str: why the load failed, empty when the filament is at the nozzle
        """
        afc = self.afc
        lane = job.incoming
        extruder = job.extruder

        # A unit that lost the record of the feed cannot take the lane over: nothing is
        # loaded (`_finish_fail` says where the lane is)
        if self._record_lost(job):
            return (f"{lane.unit_obj.name} no longer holds the record of the parked swap feed "
                    f"of {lane.name}")

        if job.feed_position == FEED_FORWARD:
            reason = self._forward_feed(job, gcmd=gcmd)
            if reason:
                return reason

        # AFC.py:1714-1716 (TOOL_LOAD)
        lane.status = AFCLaneState.TOOL_LOADING
        afc.save_vars()
        lane.unit_obj.lane_loading(lane, gcmd=gcmd)

        # To the chute with AFC's park macro, as the tip step goes there (AFC.py:2220-2225)
        if afc.park:
            afc.gcode.run_script_from_command(f"{afc.park_cmd} EXTRUDER={extruder.name}")
            afc.afcDeltaTime.log_with_time("Parked swap: After park")
            afc.function.log_toolhead_pos()

        # Design 6.4 step 3
        reason = self._wait_for_print_temp(extruder)
        if reason:
            return reason

        # The unit takes the prestaged filament up and follows the extruder from here,
        # unless the job already had it do so to feed the gears
        if not job.engaged:
            engage = self._unit_method(lane.unit_obj, ENGAGE_METHOD)
            if engage is not None:
                ok, reason = engage(lane, extruder)
                if not ok:
                    return f"{lane.unit_obj.name} could not take up {lane.name}: {reason}"
            job.engaged = True

        # AFC.py:1970-1974. Every stock lane move selects the lane first (AFC_lane.py:1033),
        # the docked feed could not: it runs no selector homing.
        lane.status = AFCLaneState.TOOL_LOADED
        afc.save_vars()
        lane.select_lane(gcmd=gcmd)
        lane.sync_to_extruder(gcmd=gcmd)
        lane.unit_obj.lane_tool_loaded_gears(lane, gcmd=gcmd)

        # AFC.py:1982-1996
        tool_attempts = 0
        if extruder.tool_end:
            while not extruder.tool_end_state:
                tool_attempts += 1
                afc.move_e_pos(lane.short_move_dis, extruder.tool_load_speed, "Tool end",
                               wait_tool=True)
                if tool_attempts > 20:
                    return ("filament failed to trigger post extruder gear toolhead sensor, "
                            "CHECK FILAMENT PATH\nAlso might be a good idea to verify that "
                            "post extruder gear toolhead sensor is working.")
            afc.afcDeltaTime.log_with_time("Filament loaded to post-sensor")

        # AFC.py:1999-2001, less what a feed into the gears (stage 3) already moved
        afc.move_e_pos(max(extruder.tool_stn - job.gear_fed, 0.0), extruder.tool_load_speed,
                       "tool stn")
        afc.afcDeltaTime.log_with_time("Filament loaded to nozzle")

        # AFC.py:2006-2024, the buffer check of a ramming toolhead
        if extruder.tool_start == "buffer":
            lane.unsync_to_extruder(gcmd=gcmd)
            load_checks = 0
            while lane.get_toolhead_pre_sensor_state():
                lane.move_advanced(lane.short_move_dis * -1, SpeedMode.SHORT, gcmd=gcmd)
                load_checks += 1
                self.reactor.pause(self.reactor.monotonic() + 0.1)
                if load_checks > afc.tool_max_load_checks:
                    return (f"Buffer did not become compressed after {afc.tool_max_load_checks} "
                            "short moves.\nSetting and increasing 'tool_max_load_checks' in "
                            "AFC.cfg may improve loading reliability.")
            lane.sync_to_extruder(gcmd=gcmd)

        # AFC.py:2027-2031
        lane.set_tool_loaded(normal_toolchange=True, gcmd=gcmd)
        lane.enable_buffer(disable_fault=True)
        afc.save_vars()
        return ""

    def _forward_feed(self, job: ParkedSwapJob, *, gcmd: AFCGcmd) -> str:
        """
        The forward feed position (design 6.6): one straight move away from the dock, then
        the unit's feed to the gears, the same method the job calls for a docked feed.

        :param job: the job, whose background work was the pull-back only
        :param gcmd: command context AFC runs scripts and reports errors through
        :return str: why the feed failed, empty when the filament is at the head
        """
        self._forward_move(job)
        reason = self._do_feed(job, gcmd=gcmd)
        if reason:
            self._abort_unit(job.incoming)
        return reason

    def _forward_move(self, job: ParkedSwapJob) -> None:
        """
        One straight move from in front of the dock toward the front of the printer (Y
        down), at the configured speed and acceleration, moved as AFC moves the toolhead
        (AFC.py:1163-1169, move_z_pos). The print's own velocity limits are put back after
        it.

        :param job: the job
        """
        afc = self.afc
        options = self.options[job.key]
        limits = afc.toolhead.get_status(self.reactor.monotonic())
        velocity = max(limits["max_velocity"], options["forward_speed"])
        self.gcode.run_script_from_command(f"SET_VELOCITY_LIMIT VELOCITY={velocity:.0f} "
                                           f"ACCEL={options['forward_accel']:.0f}")
        try:
            newpos = list(afc.gcode_move.last_position)
            newpos[1] = max(limits["axis_minimum"][1] + 1, newpos[1] - options["forward_distance"])
            afc.gcode_move.move_with_transform(newpos, options["forward_speed"])
            afc.toolhead.wait_moves()
        finally:
            self.gcode.run_script_from_command(
                f"SET_VELOCITY_LIMIT VELOCITY={limits['max_velocity']:.0f} "
                f"ACCEL={limits['max_accel']:.0f}")
        afc.function.log_toolhead_pos("Parked swap forward move: ")

    # The toolhead-free moves of a stepper unit (design 6.2, 5.4)

    def _background_move(self, stepper: Any, distance: float, speed: float, accel: float,
                         chunk: float, should_stop: Callable[[], bool],
                         arrived: Optional[Callable[[], bool]] = None,
                         sensor: Optional[SensorStop] = None) -> Tuple[float, str]:
        """
        Move a stepper up to a distance in chunks, without the toolhead. Between chunks the
        sensor the move is going toward is read and `should_stop` is polled, so the stop
        overshoots by up to one chunk. Before each chunk the motor's enable is asserted
        again. A chunk whose motor was off for any part of it (AFC's handler of a pick
        switches lanes off, AFC_functions.py:670) is done again when the move has a sensor
        to stop on, up to `GUARD_RETRIES` times: the lane guard of design 5.4. A move of
        known length without a sensor is not done again, since how much of the chunk was
        made is not known: it ends with `CUT_SHORT`. A move toward a sensor the MCU can
        stop on is made that way first (`_sensor_leg`); only what that leaves runs in
        chunks.

        :param stepper: the MCU stepper
        :param distance: the most to move in mm, negative to reverse
        :param speed: mm/s
        :param accel: mm/s^2
        :param chunk: length of one chunk in mm
        :param should_stop: the job's stop poll
        :param arrived: reads the sensor, True ends the move; None moves the whole distance
        :param sensor: the sensor's endstop for the stop in the MCU, None for chunks only
        :return tuple: mm moved, and why the move ended early ("" when it did not: the
            whole distance was moved or the sensor was reached)
        """
        direction = 1.0
        if distance < 0:
            direction = -1.0
        remaining = abs(distance)
        name = stepper.get_name()
        moved = 0.0
        stops = 0
        if (sensor is not None
            and arrived is not None):
            moved, reason, remaining = self._sensor_leg(stepper, distance, speed, accel, chunk,
                                                        should_stop, arrived, sensor)
            if remaining <= 0:
                return moved, reason
        while remaining > 0:
            if (arrived is not None
                and arrived()):
                break
            if should_stop():
                return moved, "stopped"
            step = min(chunk, remaining)
            start, end, _ = self.mover.queue_move(stepper, step * direction, speed, accel)
            self.mover.wait_move(end)
            if self.mover.cut_short(name, start, end):
                if arrived is None:
                    return moved, CUT_SHORT
                stops += 1
                if stops > GUARD_RETRIES:
                    return moved, (f"{name} was switched off {stops} times during a "
                                   "background move")
                continue
            moved += step
            remaining -= step
        return moved, ""

    def _sensor_leg(self, stepper: Any, distance: float, speed: float, accel: float,
                    chunk: float, should_stop: Callable[[], bool], arrived: Callable[[], bool],
                    sensor: SensorStop) -> Tuple[float, str, float]:
        """
        The stop in the MCU for a leg that ends on a sensor (interfaces section 12): the
        sensor's endstop is armed and the leg's whole limit, or one `span` of it, queued
        with it (`ParkedStepperMover.sensor_move`), so the MCU stops the stepper on the
        trip. A move whose motor was switched off under it is armed again from where the
        motor stopped, up to `GUARD_RETRIES` times, the lane guard of design 5.4. A leg
        that cannot stop in the MCU, or whose stop there fails on the MCU side, or after
        whose trip the host does not read the sensor, has what is left of it moved in
        chunks; the job's budget grows by those chunks when the leg was budgeted for the
        MCU.

        :param stepper: the MCU stepper
        :param distance: the most to move in mm, negative to reverse
        :param speed: mm/s
        :param accel: mm/s^2
        :param chunk: length of one chunk of the leg in mm
        :param should_stop: the job's stop poll
        :param arrived: reads the sensor, True ends the move
        :param sensor: the sensor's endstop
        :return tuple: mm moved, why the leg ended early ("" when it did not), and the mm
            left for the chunks (0 when the leg is over)
        """
        remaining = abs(distance)
        direction = 1.0
        if distance < 0:
            direction = -1.0
        name = stepper.get_name()
        span = remaining
        if sensor.span > 0:
            span = sensor.span
        moved = 0.0
        offs = 0
        while remaining > 0:
            if arrived():
                return moved, "", 0.0
            if sensor.refusal:
                self._note_sensor_stop(sensor, f"{SENSOR_STOP_CHUNKS}: {sensor.refusal}")
                return moved, "", remaining
            if should_stop():
                return moved, "stopped", 0.0
            if sensor.job is not None:
                reason = self._wait_units_free(sensor.job)
                if reason:
                    return moved, reason, 0.0
            refusal = self._sensor_refusal_now(sensor)
            if refusal:
                self._note_sensor_stop(sensor, f"{SENSOR_STOP_CHUNKS}: {refusal}", remaining,
                                       speed, accel, chunk)
                return moved, "", remaining
            self._note_sensor_stop(sensor, SENSOR_STOP_MCU)
            length = min(span, remaining)
            result = self.mover.sensor_move(stepper, sensor.endstop, length * direction, speed,
                                            accel, sensor.triggered, should_stop)
            moved += result.moved
            if result.error:
                remaining = max(remaining - result.moved, 0.0)
                why = result.error
                if sensor.endstop.get_mcu() is not stepper.get_mcu():
                    why = f"two MCUs, {why}"
                self.logger.info(f"Parked swap: the stop in the MCU of {sensor.name} ended with "
                                 f"an error, the rest of it runs in chunks: {result.error}")
                self._note_sensor_stop(sensor, f"{SENSOR_STOP_CHUNKS}: {why}", remaining,
                                       speed, accel, chunk)
                return moved, "", remaining
            if result.ended == ENDED_STOPPED:
                return moved, "stopped", 0.0
            if result.ended == ENDED_OFF:
                remaining = max(remaining - result.moved, 0.0)
                offs += 1
                if offs > GUARD_RETRIES:
                    return moved, (f"{name} was switched off {offs} times during a "
                                   "background move"), 0.0
                continue
            if result.trigger_time > 0:
                self.logger.debug(f"Parked swap: {sensor.name} stopped in the MCU "
                                  f"{result.to_trip:.2f}mm after its start, "
                                  f"{result.overshoot:.2f}mm past the trip")
                if arrived():
                    return moved, "", 0.0
                remaining = max(remaining - result.moved, 0.0)
                self._note_sensor_stop(sensor, f"{SENSOR_STOP_CHUNKS}: the MCU stopped on the "
                                       "sensor and the host does not read it there",
                                       remaining, speed, accel, chunk)
                return moved, "", remaining
            remaining -= length
        return moved, "", 0.0

    def _note_sensor_stop(self, sensor: SensorStop, how: str, remaining: float = 0.0,
                          speed: float = 1.0, accel: float = 1.0, chunk: float = 1.0) -> None:
        """
        Keep how a leg stops in its job's `sensor_stops`. A leg that falls back to chunks
        as it runs grows the job's budget by the chunks of what is left of it, so the
        finish and a waiting pick allow for them (`_wait_for_job`).

        :param sensor: the leg's sensor
        :param how: "mcu", or "chunks: " and why
        :param remaining: mm left for the chunks, 0 when the budget stays
        :param speed: mm/s of the chunks
        :param accel: mm/s^2 of the chunks
        :param chunk: length of one chunk in mm
        """
        job = sensor.job
        if job is None:
            return
        job.sensor_stops[sensor.name] = how
        job.extra_time += self._chunks_time(remaining, speed, accel, chunk)

    def _sensor_refusal_now(self, sensor: SensorStop) -> str:
        """
        What keeps a leg from stopping in the MCU at the moment it moves (findings 7.2):
        its stepper synced to an extruder, whose steps a trip would stop as well; or the
        endstop's own switch already in the state the leg stops on, on which the MCU would
        stop at once. A paused or idle printer is no reason: AFC's own homing of a held
        stepper waits for the job to disarm and hand the stepper back (`_foreign_move`).

        :param sensor: the leg's sensor
        :return str: why it moves in chunks, empty when it may stop in the MCU
        """
        owner = sensor.owner
        if getattr(owner, "_synced_to_extruder", False):
            return f"{owner.name} is synced to an extruder"
        if sensor.read() == sensor.triggered:
            return "its endstop's switch already reads the state the leg stops on"
        return ""

    def _sensor(self, extruder: AFCExtruder, name: str, endstop: Any, triggered: bool,
                read: Callable[[], bool], owner: Any, stepper: Any, span: float = 0.0,
                refusal: str = "") -> SensorStop:
        """
        A leg's sensor for the stop in the MCU, with what keeps it from that before it
        moves (`_sensor_refusal`) and the job it is moved for.

        :param extruder: the extruder whose options apply
        :param name: the leg's name in the job's `sensor_stops`
        :param endstop: AFC's endstop of the sensor, None when it has none
        :param triggered: True to stop on the trip, False on the clear
        :param read: the endstop's switch as the host reads it
        :param owner: the AFC stepper object of the moved stepper
        :param stepper: the moved MCU stepper
        :param span: mm of one armed move, 0 for the whole leg in one
        :param refusal: a reason the leg moves in chunks found by the caller
        :return SensorStop: the sensor
        """
        key = self._extruder_key(extruder)
        if not refusal:
            refusal = self._sensor_refusal(key, endstop, stepper)
        sensor = SensorStop(name, endstop, triggered, read, owner, refusal, span)
        if key is not None:
            sensor.job = self.jobs.get(key)
        return sensor

    def _sensor_refusal(self, key: Optional[str], endstop: Any, stepper: Any) -> str:
        """
        What keeps a leg from stopping in the MCU whatever the moment (findings 7.2): the
        extruder's `sensor_stop`, a sensor that is not one of AFC's MCU endstops (made at
        config time, AFC_lane.py:560-585, AFC_stepper.py:662-709: one made at run time
        would never have its MCU config sent, AFC_stepper.py:512), or an endstop that
        stops another stepper as well. A sensor on another MCU than its stepper's runs in
        the MCU with Klipper's own 50 ms window (mcu.py:226-227, 262-264); a timeout
        there ends that try safely and the leg goes on in chunks.

        :param key: the extruder's name in `[AFC_parked_swap]`, None when it has none
        :param endstop: AFC's endstop of the sensor, None when it has none
        :param stepper: the moved MCU stepper
        :return str: why the leg moves in chunks, empty when it may stop in the MCU
        """
        if key is None:
            return "its extruder has no parked swap"
        if self.options[key]["sensor_stop"] != SENSOR_STOP_MCU:
            return f"sensor_stop is {SENSOR_STOP_CHUNKS}"
        # Any: isinstance against a class found at run time leaves mypy an object
        endstop_class: Any = mcu_endstop_class()
        if (endstop_class is None
            or not isinstance(endstop, endstop_class)):
            return "its sensor is not an MCU endstop"
        steppers = endstop.get_steppers()
        if (len(steppers) != 1
            or steppers[0] is not stepper):
            return "its endstop stops other steppers too"
        return ""

    def _lane_endstop(self, lane: Any, point: str) -> Any:
        """
        A lane's own endstop of one of its switches, as AFC made it (AFC_lane.py:585).

        :param lane: the lane
        :param point: `AFCHomingPoints.LOAD`, `PREP` or `SELECTOR`
        :return Any: the endstop, None when the lane has none there
        """
        return getattr(lane, "endstops", {}).get(point, {}).get("endstop")

    def _stepper_endstop(self, owner: Any, key: str) -> Any:
        """
        An endstop of a lane stepper, by the name AFC's own homing looks it up by
        (`_resolve_endstop_pin`, AFC_stepper.py:497-519).

        :param owner: the AFC stepper object
        :param key: endstop name, an alias of AFC's taken as AFC takes it
        :return Any: the endstop, None when the stepper has none of that name
        """
        found = getattr(owner, "_endstops", {}).get(ENDSTOP_ALIASES.get(key, key), (None, ""))
        return found[0]

    # The guard against a foreign move of a held stepper (interfaces section 13)

    def _job_of(self, extruder: AFCExtruder) -> Optional[ParkedSwapJob]:
        """
        :param extruder: an extruder
        :return ParkedSwapJob: its job record, None when it has none
        """
        key = self._extruder_key(extruder)
        if key is None:
            return None
        return self.jobs.get(key)

    def _with_selector(self, lane: Any, steppers: List[Any]) -> List[Any]:
        """
        The steppers a job moves for a lane, with its unit's selector when the unit has one:
        the ViViD's drive moves the lane the cam holds, so the cam is held with it.

        :param lane: the lane
        :param steppers: the MCU steppers moved
        :return list: those and the unit's selector stepper
        """
        selector = getattr(lane.unit_obj, "selector_stepper_obj", None)
        if selector is None:
            return steppers
        return steppers + [selector.extruder_stepper.stepper]

    def _afc_stepper_of(self, stepper: Any) -> Any:
        """
        The AFC stepper object whose MCU stepper this is: a lane's drive or a unit's
        selector (AFC_lane.py:836-864), where AFC's homing and enable writes enter.

        :param stepper: the MCU stepper
        :return Any: the AFC stepper object, None for one AFC does not wrap (a head's
            extruder)
        """
        for lane in self.afc.lanes.values():
            for owner in (getattr(lane, "drive_stepper", None),
                          getattr(lane.unit_obj, "selector_stepper_obj", None)):
                if getattr(getattr(owner, "extruder_stepper", None), "stepper", None) is stepper:
                    return owner
        return None

    def _hold(self, job: Optional[ParkedSwapJob], steppers: List[Any],
              wait: bool = True) -> str:
        """
        Hold the Klipper steppers a job is about to move, until its window ends
        (`_release_holds`): on each MCU stepper `set_trapq`, through which every step source
        passes first (u1-klipper stepper.py:220; AFC_stepper.py:223, 460; force_move.py:81;
        extruder.py:324), and its enable line's `motor_enable` and `motor_disable`
        (stepper_enable.py:55-68), which every enable write reaches; on its AFC stepper
        object `do_homing_move`, which every AFC homing of it enters before Klipper's homing
        reads its start time and arms (AFC_stepper.py:711-769; homing.py:85-89), and
        `do_enable`, AFC's own enable writes (AFC_stepper.py:270-289). Before a window opens
        it waits while the job's units are busy with an AFC operation (`_wait_units_free`).
        Nothing is held for a job that has none, or once a foreign move has claimed its
        steppers.

        :param job: the job, None for none
        :param steppers: the MCU steppers it moves
        :param wait: False to hold at once, without the wait for the units
        :return str: why the job must stop, empty once the steppers are held
        """
        if (job is None
            or job.foreign):
            return ""
        if wait:
            reason = self._wait_units_free(job)
            if reason:
                return reason
        for stepper in steppers:
            name = stepper.get_name()
            if name in job.held:
                continue
            job.held[name] = stepper
            self._wrap_set_trapq(job, stepper)
            line = self.printer.lookup_object('stepper_enable').lookup_enable(name)
            self._wrap_line_write(job, line, name, "motor_enable")
            self._wrap_line_write(job, line, name, "motor_disable")
            owner = self._afc_stepper_of(stepper)
            if owner is None:
                continue
            self._wrap_homing(job, owner, name)
            self._wrap_do_enable(job, owner, name)
        return ""

    def _wrap_set_trapq(self, job: ParkedSwapJob, stepper: Any) -> None:
        """
        The held stepper's `set_trapq`: a call that changes its motion queue is a foreign
        move, unless it is the mover's own (`own_call`). Putting the current queue back,
        as `set_stepper_kinematics` does (stepper.py:189), or none, as an unsync does
        (extruder.py:316), changes nothing that steps.

        :param job: the job
        :param stepper: the MCU stepper
        """
        name = stepper.get_name()
        wrap = InstanceWrap(stepper, "set_trapq", name)

        def set_trapq(trapq: Any) -> Any:
            """
            :param trapq: the new motion queue
            :return Any: the old one
            """
            if (not wrap.active
                or self.mover.own_call
                or trapq is None
                or trapq is stepper.get_trapq()):
                return wrap.original(trapq)
            refusal = self._foreign_move(job, f"a move of {name}")
            if refusal:
                # Its callers are G-code commands, AFC's moves and syncs, which turn an
                # error into a G-code error or a pause
                raise self.printer.command_error(refusal)
            return self._let_through(name, wrap.original, trapq)

        wrap.install(set_trapq)
        job.wraps.append(wrap)

    def _wrap_homing(self, job: ParkedSwapJob, owner: Any, name: str) -> None:
        """
        The held AFC stepper's `do_homing_move`: the module never calls it, so every call
        is a foreign homing move. Refused (`_foreign_move`), it returns what AFC's own homing
        returns when it did not home, `(False, distance)` (AFC_stepper.py:788-797) with no
        distance moved, instead of raising: prep homes the cam from a button callback
        (AFC_vivid.py:209, 244), where an error would leave the reactor and shut Klipper
        down (buttons.py:79-81, klippy.py:515-523). Its callers carry on with it:
        `select_lane` returns it (AFC_vivid.py:209-220), `AFC_SELECT_LANE` logs that it
        failed (AFC_unit.py:1112-1117), `home_to` returns it (AFC_stepper.py:846-857) and
        `move_to` reports it as a short move (AFC_lane.py:1033-1046), after which prep logs
        that the lane did not reach its load switch (AFC_vivid.py:257-274).

        :param job: the job
        :param owner: the AFC stepper object
        :param name: its MCU stepper's name
        """
        wrap = InstanceWrap(owner, "do_homing_move", owner.name)

        def do_homing_move(*args: Any, **kwargs: Any) -> Any:
            """
            :param args: AFC's arguments
            :param kwargs: AFC's keyword arguments
            :return Any: what AFC's homing move returns
            """
            if not wrap.active:
                return wrap.original(*args, **kwargs)
            if self._foreign_move(job, f"a homing move of {owner.name}"):
                return False, 0.0
            return self._let_through(name, wrap.original, *args, **kwargs)

        wrap.install(do_homing_move)
        job.wraps.append(wrap)

    def _wrap_do_enable(self, job: ParkedSwapJob, owner: Any, name: str) -> None:
        """
        The held AFC stepper's `do_enable`. AFC's handler of every pick switches the lanes
        of other heads off (AFC_functions.py:668-672), once per lane: four ViViD lanes are
        four calls on one drive. While the stepper is held the module owns its enable line,
        so the call is held back (logged at debug) and the module sets the last state AFC
        asked for itself at the hand-back (`_apply_afc_enable`). Held back, the pick
        neither cuts the job's move nor writes the line out of order.

        :param job: the job
        :param owner: the AFC stepper object
        :param name: its MCU stepper's name
        """
        wrap = InstanceWrap(owner, "do_enable", owner.name)

        def do_enable(enable: bool) -> Any:
            """
            :param enable: AFC's enable
            :return Any: what AFC's do_enable returns, None when held back
            """
            if not wrap.active:
                return wrap.original(enable)
            job.enable_asked[name] = (owner, enable)
            self.logger.debug(f"Parked swap: AFC's do_enable({enable}) of {owner.name} is held "
                              f"back while the parked swap on {job.key} holds it")
            return None

        wrap.install(do_enable)
        job.wraps.append(wrap)

    def _wrap_line_write(self, job: ParkedSwapJob, line: Any, name: str,
                         attribute: str) -> None:
        """
        A write on the held stepper's enable line, one level below AFC: FORCE_MOVE and
        STEPPER_BUZZ (`_force_enable`, force_move.py:56-64), M84, M18 and the idle timeout
        (`motor_off`, stepper_enable.py:90-97), SET_STEPPER_ENABLE (`motor_debug_enable`,
        stepper_enable.py:98-110). One that would change the line is a foreign move: the
        job is told to stop (`_foreign_enable`), and the write goes on at once, no earlier
        than just after the module's last change on that line, so it reaches the pin in
        order. It is not waited for: `motor_off` writes every line with one print time read
        before its loop, and a wait inside it would leave the later lines' writes in the
        past. The mover's own writes (`own_call`), and a write that changes nothing, pass.

        :param job: the job
        :param line: the stepper's enable tracking object
        :param name: the MCU stepper's name
        :param attribute: "motor_enable" or "motor_disable"
        """
        wrap = InstanceWrap(line, attribute, name)
        enable = attribute == "motor_enable"

        def write(print_time: float) -> Any:
            """
            :param print_time: when the caller wants the pin changed
            :return Any: what the enable tracking returns
            """
            if (not wrap.active
                or self.mover.own_call
                or line.is_motor_enabled() == enable):
                return wrap.original(print_time)
            after = self._foreign_enable(job, name)
            return wrap.original(max(print_time, after))

        wrap.install(write)
        job.wraps.append(wrap)

    def _let_through(self, name: str, original: Callable[..., Any], *args: Any,
                     **kwargs: Any) -> Any:
        """
        Run a foreign call the job has made way for, counted while it runs, so no window
        opens on its stepper meanwhile (`_unit_activity`).

        :param name: the MCU stepper's name
        :param original: the call
        :param args: its arguments
        :param kwargs: its keyword arguments
        :return Any: what it returns
        """
        running = self.mover.foreign_running
        running[name] = running.get(name, 0) + 1
        try:
            return original(*args, **kwargs)
        finally:
            running[name] -= 1
            if not running[name]:
                del running[name]

    def _foreign_move(self, job: ParkedSwapJob, what: str) -> str:
        """
        A foreign move of a stepper the job holds, in its caller's greenlet (foreign-move
        findings 4): the job's steppers are claimed, so the mover queues and arms nothing
        more on them and schedules no more enable writes, the job is told to stop with the
        true cause, and the call waits until no move of the job is armed and the MCU's time
        is past every planned end and enable change of those steppers, plus the settle.
        Then the wraps are removed and the caller goes on. The job fails at its next check,
        and its report says where its lanes are. Only a move still armed at the wait's bound
        keeps the call from going on (`_wait_released`); the caller then refuses it.

        :param job: the job
        :param what: the foreign move, as the job's error names it
        :return str: why the call must not go on, empty once it may
        """
        cause = self._claim(job, what)
        names = list(job.held)
        self.logger.info(f"Parked swap on {job.key}: {cause}. It goes on once the job's moves "
                         f"of {', '.join(names)} have ended.")
        refusal = self._wait_released(names)
        if refusal:
            return refusal
        self._remove_wraps(job)
        return ""

    def _claim(self, job: ParkedSwapJob, what: str) -> str:
        """
        Claim a job's steppers for a foreign move: the mover queues, arms and switches
        nothing more on them, and the job is told to stop with the true cause.

        :param job: the job
        :param what: the foreign move
        :return str: the cause
        """
        cause = f"{what} while the parked swap held it"
        for name in job.held:
            self.mover.claimed[name] = cause
        job.foreign = cause
        self._request_stop(job, cause)
        return cause

    def _foreign_enable(self, job: ParkedSwapJob, name: str) -> float:
        """
        A foreign write on a held enable line (`_wrap_line_write`): the job's steppers are
        claimed and the job told to stop; the write may go on once past the module's last
        change on that line.

        :param job: the job
        :param name: the MCU stepper's name
        :return float: print time the write may go at, at the earliest
        """
        cause = self._claim(job, f"an enable write of {name}")
        self.logger.info(f"Parked swap on {job.key}: {cause}. It is written after the job's "
                         "last change on that line.")
        return self.mover.line_time.get(name, 0.0) + SCHEDULE_EPS

    def _wait_released(self, names: List[str]) -> str:
        """
        Wait, with the reactor alone, until no move of these steppers is armed and the MCU's
        time is past their planned ends and enable changes, plus the settle. The job ends an
        armed move at its next poll once told to stop (`sensor_move`). The wait is bounded
        by `STOP_WAIT_S` past the planned ends. A move still armed then, which only an MCU
        that no longer answers leaves, is never let through, since a second arm on the
        stepper shuts the MCU down (trsync.c:86-90): the caller refuses the foreign call.

        :param names: the MCU steppers' names
        :return str: why the call must not go on, empty once it may
        """
        mover = self.mover
        toolhead = self.printer.lookup_object('toolhead')

        def target() -> float:
            """
            :return float: print time the steppers are free at
            """
            return max(max(mover.last_end.get(name, 0.0), mover.line_time.get(name, 0.0))
                       for name in names) + MOVE_SETTLE

        now = self.reactor.monotonic()
        est = toolhead.mcu.estimated_print_time(now)
        deadline = now + max(target() - est, 0.0) + STOP_WAIT_S
        while True:
            now = self.reactor.monotonic()
            est = toolhead.mcu.estimated_print_time(now)
            armed = any(name in mover.armed for name in names)
            if (not armed
                and est >= target()):
                return ""
            if now >= deadline:
                if armed:
                    refusal = (f"a move of {', '.join(names)} is still armed on a sensor "
                               f"{STOP_WAIT_S:.0f}s past its planned end, so the move that "
                               "would arm it again is refused")
                    self.logger.error(f"Parked swap: {refusal}")
                    return refusal
                self.logger.error(f"Parked swap: the moves of {', '.join(names)} did not end "
                                  f"within {STOP_WAIT_S:.0f}s of their planned ends, the "
                                  "foreign move goes on")
                return ""
            self.reactor.pause(now + MOVE_WAIT_POLL_S)

    def _remove_wraps(self, job: ParkedSwapJob) -> None:
        """
        Put every method the job's window wrapped back, each only while it is still the
        module's own wrapper.

        :param job: the job
        """
        for wrap in job.wraps:
            if not wrap.remove():
                self.logger.warning(f"AFC_parked_swap: {wrap.attribute} of {wrap.label} was "
                                    "replaced while the parked swap held it, it is left as "
                                    "it is")
        job.wraps.clear()

    def _release_holds(self, job: ParkedSwapJob) -> None:
        """
        End a job's held window: hand its steppers back once their moves have ended as
        planned (`wait_handed_back`), remove the wraps and the claims.

        :param job: the job
        """
        if not job.held:
            return
        steppers = list(job.held.values())
        if not job.foreign:
            for name, (owner, enable) in job.enable_asked.items():
                self._apply_afc_enable(owner, job.held[name], enable)
        job.enable_asked.clear()
        # Every planned end and every change scheduled on the lines, the hand-back's own
        # among them, passes before anyone else may write them unwrapped
        self.mover.wait_handed_back(steppers, True)
        self._remove_wraps(job)
        for name in job.held:
            self.mover.claimed.pop(name, None)
        job.held.clear()
        job.foreign = ""

    def _apply_afc_enable(self, owner: Any, stepper: Any, enable: bool) -> None:
        """
        At the hand-back, the last state AFC's held-back `do_enable` asked for, scheduled
        after the module's last move and change on the line (`enable_motor`,
        `disable_motor`). An off stays undone when one of the stepper's lanes is the active
        head's loaded lane now, as AFC's pick leaves that lane on (AFC_functions.py:668-697).
        After a foreign move the stepper is that move's, and nothing is written.

        :param owner: the AFC stepper object
        :param stepper: its MCU stepper
        :param enable: the last state asked for
        """
        if enable:
            self.mover.enable_motor(stepper)
            return
        current: Any = self.afc.function.get_current_lane_obj()
        if current is not None:
            if (getattr(current, "drive_stepper", None) is owner
                or getattr(current.unit_obj, "selector_stepper_obj", None) is owner):
                return
        self.mover.disable_motor(stepper)

    def _unit_activity(self, job: ParkedSwapJob) -> str:
        """
        Whether AFC is busy with an operation on the job's units: a prep of one of their
        lanes (`prep_active`, set for the whole prep, AFC_lane.py:1346-1427, so the
        several moves of a ViViD's `prep_load` are covered from its first to its last), a
        `HUB_LOAD` (`HUB Loading`, AFC.py:1445-1469), an eject (`Ejecting`,
        AFC.py:1527-1545) or a calibration (`Calibrating`, AFC_BoxTurtle.py:549) of one,
        or a foreign call the module let through on one of their steppers or the head's
        extruder, still running (`_let_through`). AFC sets those statuses back only once
        its command has ended, with no `finally`: after one that raised the lane keeps
        its status until `AFC_RECOVER_LANE` (AFC_lane.py:2428-2445), the lane's filament
        taken out (`set_unloaded`, AFC_lane.py:1480, 1510) or a new prep
        (AFC_lane.py:1382) clears it, which the text says. G-code operations cannot
        overlap a window opened from G-code, and the module refuses AFC's lane commands
        while its job runs (`_guard_commands`).

        :param job: the job
        :return str: the operation, empty when there is none
        """
        units = [job.outgoing.unit_obj, job.incoming.unit_obj]
        # What AFC does while a lane reads each status, and the command that sets it
        statuses = {AFCLaneState.HUB_LOADING: ("HUB_LOAD", "HUB_LOAD"),
                    AFCLaneState.EJECTING: ("eject", "LANE_UNLOAD"),
                    AFCLaneState.CALIBRATING: ("calibration", "calibration")}
        # The steppers a window of this job could hold: its units' drives and selectors,
        # and its head's extruder
        names = set(job.held)
        extruder_stepper = self._extruder_stepper(job.extruder)
        if extruder_stepper is not None:
            names.add(extruder_stepper.get_name())
        for lane in self.afc.lanes.values():
            if lane.unit_obj not in units:
                continue
            if getattr(lane, "prep_active", False):
                return f"AFC's prep of {lane.name}"
            if lane.status in statuses:
                what, command = statuses[lane.status]
                return (f"AFC's {what} of {lane.name} ({lane.name} reads {lane.status.value}; "
                        f"AFC keeps that status after a {command} that failed, until "
                        f"AFC_RECOVER_LANE LANE={lane.name}, taking its filament out or "
                        "loading it again clears it)")
            for owner in (getattr(lane, "drive_stepper", None),
                          getattr(lane.unit_obj, "selector_stepper_obj", None)):
                if owner is not None:
                    names.add(owner.extruder_stepper.stepper.get_name())
        for name in self.mover.foreign_running:
            if name in names:
                return f"a foreign move of {name}"
        return ""

    def _wait_units_free(self, job: ParkedSwapJob) -> str:
        """
        Wait while AFC is busy with an operation on the job's units (`_unit_activity`),
        bounded by the job's budget, before a window opens and before each arm: the guard
        sees a foreign move only once it reaches a held stepper, so one already under way
        is waited for instead. A stop request ends the wait.

        :param job: the job
        :return str: why the job must stop, empty once the units are free
        """
        activity = self._unit_activity(job)
        if not activity:
            return ""
        budget = self._job_budget(job) + job.extra_time
        deadline = self.reactor.monotonic() + budget
        self.logger.info(f"Parked swap on {job.key}: waiting for {activity} to end")
        while activity:
            reason = self._stop_check(job)
            if reason:
                return reason
            now = self.reactor.monotonic()
            if now >= deadline:
                return f"{activity} did not end within {budget:.0f}s"
            self.reactor.pause(now + JOB_WAIT_POLL_S)
            activity = self._unit_activity(job)
        return ""

    def _guard_commands(self, job: ParkedSwapJob, *, gcmd: AFCGcmd) -> None:
        """
        While the job runs, refuse AFC's own commands that move a lane or the steppers of a
        unit it holds (`GUARDED_*_COMMANDS`): its lanes' and units' entries of the mux
        commands, and the plain commands for those lanes, are swapped in Klipper's G-code
        registry for the time the job runs, and put back after (`_release_commands`). The
        mux commands AFC registers through `register_mux_command` carry a leading
        underscore with `show_macros` (AFC_functions.py:961-969); both names are swapped.
        Other lanes and units are not touched.

        :param job: the job
        :param gcmd: command context AFC runs scripts and reports errors through
        """
        units: List[Any] = []
        for unit in (job.outgoing.unit_obj, job.incoming.unit_obj):
            if unit not in units:
                units.append(unit)
        lanes = [lane.name for lane in self.afc.lanes.values() if lane.unit_obj in units]
        mux = getattr(self.gcode, "mux_commands", {})
        for command in GUARDED_LANE_COMMANDS:
            self._swap_mux(job, mux, command, lanes, gcmd=gcmd)
        for command in GUARDED_UNIT_COMMANDS:
            self._swap_mux(job, mux, command, [unit.name for unit in units], gcmd=gcmd)
        for lane_name in lanes:
            self.guarded_lanes[lane_name] = job
        handlers = getattr(self.gcode, "ready_gcode_handlers", {})
        for command in GUARDED_PLAIN_COMMANDS:
            if (command in handlers
                and command not in self.plain_swaps):
                swap = RegistrySwap(handlers, command, command)
                swap.install(self._plain_guard(command, swap, gcmd=gcmd))
                self.plain_swaps[command] = swap

    def _swap_mux(self, job: ParkedSwapJob, mux: Dict[str, Any], command: str,
                  values: List[str], *, gcmd: AFCGcmd) -> None:
        """
        Swap a mux command's entries for these values (gcode.py `register_mux_command`
        keeps them in `mux_commands[cmd][1]`, read at every call by `_cmd_mux`).

        :param job: the job
        :param mux: Klipper's `mux_commands`
        :param command: the command's name
        :param values: the lane or unit names held
        :param gcmd: command context AFC runs scripts and reports errors through
        """
        for name in (command, f"_{command}"):
            entry = mux.get(name)
            if entry is None:
                continue
            table = entry[1]
            for value in values:
                if value not in table:
                    continue
                swap = RegistrySwap(table, value, f"{name} {value}")
                swap.install(lambda gcmd, value=value: self._refuse_command(job, command,
                                                                           value, gcmd=gcmd))
                job.swaps.append(swap)

    def _plain_guard(self, command: str, swap: RegistrySwap,
                     *, gcmd: AFCGcmd) -> Callable[[Any], Any]:
        """
        The handler a plain command naming a lane has while a job runs: refused for a held
        lane, AFC's own otherwise. Klipper stores a non traditional command wrapped in its
        own extended parameter parsing (gcode.py:150-152), so that is run first to read
        `LANE`, as AFC's handler does (AFC_functions.py:2575).

        :param command: the command's name
        :param swap: the registry swap, which keeps AFC's handler
        :param gcmd: command context AFC runs scripts and reports errors through
        :return callable: the handler
        """
        def handler(gcmd: Any) -> Any:
            """
            :param gcmd: the raw command
            :return Any: what AFC's handler returns
            """
            gcode: Any = self.gcode
            gcode._get_extended_params(gcmd)
            lane = gcmd.get("LANE", None)
            job = self.guarded_lanes.get(lane)
            if job is None:
                return swap.original(gcmd)
            self._refuse_command(job, command, lane, gcmd=gcmd)
            return None

        return handler

    def _refuse_command(self, job: ParkedSwapJob, command: str, what: str,
                        *, gcmd: AFCGcmd) -> None:
        """
        Refuse an AFC command for a lane or a unit a running job holds, as AFC refuses its
        own commands (`AFC_error` without a pause, AFC.py:1114-1116).

        :param job: the job
        :param command: the command's name
        :param what: the lane or unit it names
        :param gcmd: command context AFC runs scripts and reports errors through
        """
        self.afc.error.AFC_error(f"{command} for {what} is refused: the parked swap on "
                                 f"{job.key} is {job.doing} in the background. Wait for it "
                                 "to end (AFC_PARKED_SWAP_STATUS), or stop it with "
                                 f"AFC_PARKED_SWAP_CANCEL, then run {command} again.",
                                 pause=False, gcmd=gcmd)

    def _release_commands(self, job: ParkedSwapJob) -> None:
        """
        Put back the registry entries the job swapped, each only while it is still the
        module's own; a plain command once no running job holds a lane any more.

        :param job: the job
        """
        for swap in job.swaps:
            self._restore_swap(swap)
        job.swaps.clear()
        for lane_name in [name for name, each in self.guarded_lanes.items() if each is job]:
            del self.guarded_lanes[lane_name]
        if self.guarded_lanes:
            return
        for command in list(self.plain_swaps):
            self._restore_swap(self.plain_swaps.pop(command))

    def _restore_swap(self, swap: RegistrySwap) -> None:
        """
        :param swap: a registry swap to put back
        """
        if not swap.restore():
            self.logger.warning(f"AFC_parked_swap: {swap.label} was replaced in the G-code "
                                "registry while the parked swap held it, it is left as it is")

    def _far_chunk(self, extruder: AFCExtruder, hub: Any) -> float:
        """
        The chunk length of the long part of a stepper unit's background move: the
        extruder's `far_chunk` when one is set, else the hub's `move_dis`, the length AFC
        itself moves between two looks at a sensor (AFC.py:1887-1890). Longer chunks are
        faster and overshoot a stop by more.

        :param extruder: the lane's extruder
        :param hub: the lane's hub
        :return float: mm
        """
        key = self._extruder_key(extruder)
        if (key is not None
            and self.options[key]["far_chunk"] > 0):
            return float(self.options[key]["far_chunk"])
        return float(hub.move_dis)

    def _chunks_time(self, distance: float, speed: float, accel: float, chunk: float) -> float:
        """
        How long `_background_move` takes for a distance at most.

        :param distance: mm
        :param speed: mm/s
        :param accel: mm/s^2
        :param chunk: length of one chunk in mm
        :return float: seconds
        """
        if distance <= 0:
            return 0.0
        return math.ceil(distance / chunk) * self.mover.move_time(chunk, speed, accel)

    def _vivid_refusal(self, unit: Any, cur_lane: AFCLane, cur_extruder: AFCExtruder) -> str:
        """
        What stops a ViViD lane from swapping parked.

        :param unit: the ViViD unit
        :param cur_lane: one of the swap's lanes
        :param cur_extruder: its extruder
        :return str: the refusal, empty when the lane can take part
        """
        reason = self.mover.unsupported()
        if reason:
            return reason
        reason = self._vivid_heads_refusal(unit)
        if reason:
            return reason
        if cur_lane.drive_stepper is None:
            return f"{cur_lane.name} has no drive stepper"
        hub: Any = cur_lane.hub_obj
        if (hub is None
            or cur_lane.is_direct_hub()):
            return f"{cur_lane.name} does not load through a hub"
        # The cut at the hub is a macro or toolhead moves (AFC.py:2457-2461)
        if hub.cut:
            return f"the hub of {cur_lane.name} cuts the filament on unload"
        if not cur_extruder.has_toolhead_sensor:
            return f"{cur_extruder.name} has no toolhead sensor to feed {cur_lane.name} to"
        return ""

    def _vivid_heads_refusal(self, unit: Any) -> str:
        """
        A ViViD whose lanes feed more than one head. AFC's handler of a pick syncs the
        picked head's loaded lane and homes the ViViD's selector to it (`select_lane`,
        AFC_functions.py:698-700), so a pick of the other head would move the shared
        drive and cam under a job, and home a stepper a move of the job may hold armed.

        :param unit: the ViViD unit
        :return str: the refusal, empty when every lane feeds the same head
        """
        heads = sorted({lane.extruder_obj.name for lane in unit.lanes.values()})
        if len(heads) > 1:
            return (f"{unit.name} feeds more than one head ({', '.join(heads)}), and AFC's "
                    "pick of one of them selects and homes it for that head's lane")
        return ""

    def _vivid_select(self, unit: Any, lane: Any, should_stop: Callable[[], bool]) -> str:
        """
        Turn the ViViD's cam to a lane. `AFC_vivid.select_lane` (AFC_vivid.py:190-221)
        homes the selector, which drives the toolhead's clock; here the cam is turned
        toward the lane's selector switch with the stop in the MCU, or in short moves with
        the switch read between them (`_vivid_cam_sensor`).

        :param unit: the ViViD unit
        :param lane: the lane to select
        :param should_stop: the job's stop poll
        :return str: why the lane is not selected, empty when it is
        """
        if not lane.selector_endstop_name:
            return ""
        selector_state = unit._get_lane_selector_state(lane)
        selector_enabled = unit._get_selector_enabled()
        if (selector_state
            and selector_enabled):
            return ""
        stepper = unit.selector_stepper_obj.extruder_stepper.stepper
        speed = unit.selector_homing_speed
        accel = unit.selector_homing_accel
        cut = f"the selector was switched off while it turned by a set distance for {lane.name}"
        if (not selector_enabled
            and selector_state):
            # unselect_lane, AFC_vivid.py:274-283
            _, reason = self._background_move(stepper, UNSELECT_DISTANCE, speed, accel,
                                              UNSELECT_DISTANCE, should_stop)
            if reason == CUT_SHORT:
                return cut
            if reason:
                return reason
        _, reason = self._background_move(stepper, unit.max_selector_movement, speed, accel,
                                          self.selector_chunk, should_stop,
                                          lambda: bool(unit._get_lane_selector_state(lane)),
                                          self._vivid_cam_sensor(unit, lane))
        if reason:
            return reason
        if not unit._get_lane_selector_state(lane):
            return (f"the selector did not find {lane.name} within "
                    f"{unit.max_selector_movement:.0f}mm")
        # _selector_cal_dis_adjust, AFC_unit.py:759-771
        if (lane.selector_cal_dis is not None
            and lane.selector_cal_dis != 0.0):
            _, reason = self._background_move(stepper, lane.selector_cal_dis,
                                              lane.short_moves_speed, lane.short_moves_accel,
                                              abs(lane.selector_cal_dis), should_stop)
            if reason == CUT_SHORT:
                return cut
        return reason

    def _vivid_legs(self, lane: Any, extruder: AFCExtruder) -> Dict[str, Tuple[float, ...]]:
        """
        Every leg of a ViViD lane's docked pull-back and feed as (most mm, speed, accel,
        chunk). The moves and the time budget are both made from this, so the budget
        counts the moves that can be made.

        :param lane: the ViViD lane
        :param extruder: its extruder
        :return dict: the legs by name
        """
        hub: Any = lane.hub_obj
        far_chunk = self._far_chunk(extruder, hub)
        long_speed, long_accel = lane.get_speed_accel(SpeedMode.LONG)
        short_speed, short_accel = lane.get_speed_accel(SpeedMode.SHORT)
        # AFC_stepper.py:255-256
        back_speed = long_speed * lane.drive_stepper.rev_long_moves_speed_factor
        unload = hub.afc_unload_bowden_length
        load = hub.afc_bowden_length
        if getattr(hub, "use_dist_hub", False):
            unload = lane.dist_hub
            load = lane.dist_hub
        far = max(load - lane.load_undershoot, 0.0)
        return {
            # AFC.py:2389-2392 with the homing move's own limit (AFC_lane.py:1030-1032).
            # Pulled too far a lane only parks further back, so the long chunk is used
            # all the way to the load switch.
            "back": (unload + lane.homing_overshoot, back_speed, long_accel, far_chunk),
            # AFC.py:2419-2448: up to the hub's unload length while the hub reads occupied
            "hub_clear": (hub.afc_unload_bowden_length, back_speed, long_accel, far_chunk),
            # AFC.py:2453-2455, one move
            "park": (hub.hub_clear_move_dis, short_speed, short_accel, hub.hub_clear_move_dis),
            # AFC.py:1856-1872 and AFC_lane.py:1030: a lane not staged, to its load switch
            "stage": (lane.dist_hub + hub.move_dis + lane.homing_overshoot, long_speed,
                      long_accel, far_chunk),
            # AFC.py:1887-1906: past the hub in the hub's own move length
            "hub": (hub.move_dis * (HUB_ATTEMPTS + 1), short_speed, short_accel, hub.move_dis),
            # AFC_unit.py:1041-1056: toward the head, all but load_undershoot in long chunks
            "tube": (far, long_speed, long_accel, far_chunk),
            # The rest, the homing move's overshoot (AFC_lane.py:1030) and AFC's short moves
            # after it (AFC.py:1928-1932), in short moves so the stop at the head is close
            "head": (load - far + lane.homing_overshoot + self.afc.tool_homing_distance,
                     short_speed, short_accel, lane.short_move_dis),
        }

    def _vivid_leg(self, lane: Any, extruder: AFCExtruder, legs: Dict[str, Tuple[float, ...]],
                   name: str, direction: float, should_stop: Callable[[], bool],
                   arrived: Optional[Callable[[], bool]]) -> Tuple[float, str]:
        """
        Move a ViViD lane's drive over one leg, a leg that ends on a sensor with the stop
        in the MCU where it can (`_vivid_sensor`).

        :param lane: the ViViD lane
        :param extruder: its extruder
        :param legs: the lane's legs (`_vivid_legs`)
        :param name: the leg's name
        :param direction: `MoveDirection.POS` or `MoveDirection.NEG`
        :param should_stop: the job's stop poll
        :param arrived: reads the sensor the leg goes toward, None for a leg without one
        :return tuple: mm moved, and why the leg ended early
        """
        distance, speed, accel, chunk = legs[name]
        stepper = lane.drive_stepper.extruder_stepper.stepper
        sensor = None
        if arrived is not None:
            sensor = self._vivid_sensor(lane, extruder, name)
        return self._background_move(stepper, distance * direction, speed, accel, chunk,
                                     should_stop, arrived, sensor)

    def _vivid_sensor(self, lane: Any, extruder: AFCExtruder, name: str) -> SensorStop:
        """
        The sensor a ViViD leg that ends on one stops on (`_vivid_legs`), for the stop in
        the MCU: the lane's own load switch to clear it ("back") and to reach it
        ("stage"); the head's sensor ("tube", "head"), found as AFC's own homing to the
        toolhead finds it (`get_toolhead_endstop`, AFC_lane.py:1811-1821, through
        AFC_stepper.py:497-519), on a ramming toolhead the buffer's advance switch. The
        ViViD's hub is its lanes' load switches (AFC_hub.py:158-167, AFC_Vivid_1.cfg:81-83),
        so the move to it ("hub") stops on the moving lane's own, in moves of the hub's
        `move_dis` as AFC homes to the hub (AFC.py:1887-1906), so a trip leaves the next
        leg waiting for one such move at most; its clear ("hub_clear") follows that lane's
        load switch, clear by then, so a hub that still reads occupied is held by another
        lane, which only the host sees. A hub with a switch of its own is stopped on by its
        own endstop.

        :param lane: the ViViD lane
        :param extruder: its extruder
        :param name: "back", "hub_clear", "stage", "hub", "tube" or "head"
        :return SensorStop: the leg's sensor
        """
        drive = lane.drive_stepper
        stepper = drive.extruder_stepper.stepper
        hub: Any = lane.hub_obj
        leg = f"{lane.name} {name}"
        load = self._lane_endstop(lane, AFCHomingPoints.LOAD)
        if name in ("back", "stage"):
            return self._sensor(extruder, leg, load, name == "stage",
                                lambda: bool(lane.raw_load_state), drive, stepper)
        if name in ("tube", "head"):
            endstop = self._stepper_endstop(drive, lane.get_toolhead_endstop())
            return self._sensor(extruder, leg, endstop, True,
                                lane.get_toolhead_pre_sensor_state, drive, stepper)
        span = 0.0
        if name == "hub":
            span = hub.move_dis
        if not hub.is_virtual_pin():
            return self._sensor(extruder, leg, self._stepper_endstop(drive, "hub"),
                                name == "hub", lambda: bool(hub.state), drive, stepper, span)
        if name == "hub_clear":
            return self._sensor(extruder, leg, None, False, lambda: bool(hub.state), drive,
                                stepper, refusal="the hub reads occupied from another lane's "
                                                 "load switch")
        return self._sensor(extruder, leg, load, True, lambda: bool(lane.raw_load_state), drive,
                            stepper, span)

    def _vivid_cam_sensor(self, unit: Any, lane: Any) -> SensorStop:
        """
        The lane's selector switch, which the turn of the ViViD's cam toward the lane
        stops on (AFC_vivid.py:209-215 homes to it), for the stop in the MCU. Its endstop
        stops the selector alone (AFC_lane.py:842-864).

        :param unit: the ViViD unit
        :param lane: the lane to select
        :return SensorStop: the cam's sensor
        """
        owner = unit.selector_stepper_obj
        return self._sensor(lane.extruder_obj, f"{lane.name} cam",
                            self._lane_endstop(lane, AFCHomingPoints.SELECTOR), True,
                            lambda: bool(unit._get_lane_selector_state(lane)), owner,
                            owner.extruder_stepper.stepper)

    def _vivid_pull_back(self, unit: Any, cur_lane: AFCLane, cur_extruder: AFCExtruder,
                         should_stop: Callable[[], bool]) -> Tuple[bool, str]:
        """
        The ViViD's `parked_swap_pull_back`: what unload_sequence does after the filament
        has left the extruder (AFC.py:2387-2455, 2477, 2504), with the toolhead-free move in
        place of AFC's homing and lane moves. The lane is pulled back until its load
        switch clears, the hub is checked clear, the lane goes on by `hub_clear_move_dis`
        to where it parks, and its drive is switched off.

        :param unit: the ViViD unit
        :param cur_lane: lane to pull back, unsynced from the extruder by the release
        :param cur_extruder: its extruder, docked
        :param should_stop: the job's stop poll
        :return tuple: ok and reason
        """
        lane: Any = cur_lane
        reason = self._hold(self._job_of(cur_extruder),
                            self._with_selector(lane,
                                                [lane.drive_stepper.extruder_stepper.stepper]))
        if reason:
            return False, reason
        try:
            return self._vivid_pull_back_steps(unit, cur_lane, cur_extruder, should_stop)
        finally:
            self._vivid_hand_back(unit, cur_lane)

    def _vivid_hand_back(self, unit: Any, lane: Any) -> None:
        """
        Before a ViViD's pull-back or feed returns, wait for every move of its drive and
        its selector to end as planned (`ParkedStepperMover.wait_handed_back`): a move
        the MCU stopped on a sensor is only over then, and AFC moves both steppers itself
        in the next tool change. A chunked move has always ended by then.

        :param unit: the ViViD unit
        :param lane: the lane moved
        """
        self.mover.wait_handed_back([lane.drive_stepper.extruder_stepper.stepper,
                                     unit.selector_stepper_obj.extruder_stepper.stepper])

    def _vivid_pull_back_steps(self, unit: Any, cur_lane: AFCLane, cur_extruder: AFCExtruder,
                               should_stop: Callable[[], bool]) -> Tuple[bool, str]:
        """
        The steps of `_vivid_pull_back`.

        :param unit: the ViViD unit
        :param cur_lane: lane to pull back
        :param cur_extruder: its extruder, docked
        :param should_stop: the job's stop poll
        :return tuple: ok and reason
        """
        lane: Any = cur_lane
        hub: Any = lane.hub_obj
        reason = self._vivid_select(unit, lane, should_stop)
        if reason:
            return False, reason
        legs = self._vivid_legs(lane, cur_extruder)
        stepper = lane.drive_stepper.extruder_stepper.stepper
        try:
            moved, reason = self._vivid_leg(lane, cur_extruder, legs, "back", MoveDirection.NEG,
                                            should_stop, lambda: not lane.raw_load_state)
            if reason:
                return False, reason
            if lane.raw_load_state:
                return False, (f"{lane.name} did not clear its load sensor after "
                               f"{moved:.0f}mm, check whether it is stuck in the tube")
            # AFC.py:2413-2415 writes the lane out of the tool here, before it looks at the
            # hub. The release already wrote it out of the head (`_write_out_of_head`), so
            # only the status is left, saved
            lane.status = AFCLaneState.NONE
            self.afc.save_vars()

            _, reason = self._vivid_leg(lane, cur_extruder, legs, "hub_clear",
                                        MoveDirection.NEG, should_stop, lambda: not hub.state)
            if reason:
                return False, reason
            if hub.state:
                return False, "Hub is not clearing, filament may be stuck in hub"
            _, reason = self._vivid_leg(lane, cur_extruder, legs, "park", MoveDirection.NEG,
                                        should_stop, None)
            if reason == CUT_SHORT:
                # Its load switch is clear, so the hub is: the lane only parks closer
                self.logger.info(f"Parked swap: {lane.name} was switched off while moving "
                                 "clear of the hub, it parks short of where it would")
            elif reason:
                return False, reason
            # AFC.py:2477
            lane.loaded_to_hub = True
            return True, ""
        finally:
            # AFC.py:2495, 2504
            self.mover.disable_motor(stepper)

    def _vivid_feed(self, unit: Any, cur_lane: AFCLane, cur_extruder: AFCExtruder,
                    should_stop: Callable[[], bool]) -> Tuple[bool, str]:
        """
        The ViViD's `parked_swap_feed` into a docked head: load_sequence from the lane to
        the head's sensor (AFC.py:1856-1966, `load_then_home` AFC_unit.py:1041-1056), with
        the toolhead-free move in place of AFC's homing and lane moves. It ends with the
        head's sensor (the buffer's advance switch on a ramming toolhead) triggered and the
        drive switched off, as every lane of a docked head is (AFC_functions.py:670).

        :param unit: the ViViD unit
        :param cur_lane: lane to feed
        :param cur_extruder: its extruder, docked
        :param should_stop: the job's stop poll
        :return tuple: ok and reason
        """
        lane: Any = cur_lane
        reason = self._hold(self._job_of(cur_extruder),
                            self._with_selector(lane,
                                                [lane.drive_stepper.extruder_stepper.stepper]))
        if reason:
            return False, reason
        try:
            return self._vivid_feed_steps(unit, cur_lane, cur_extruder, should_stop)
        finally:
            self._vivid_hand_back(unit, cur_lane)

    def _vivid_feed_steps(self, unit: Any, cur_lane: AFCLane, cur_extruder: AFCExtruder,
                          should_stop: Callable[[], bool]) -> Tuple[bool, str]:
        """
        The steps of `_vivid_feed`.

        :param unit: the ViViD unit
        :param cur_lane: lane to feed
        :param cur_extruder: its extruder, docked
        :param should_stop: the job's stop poll
        :return tuple: ok and reason
        """
        lane: Any = cur_lane
        hub: Any = lane.hub_obj
        # A sensor that already reads filament would end the feed before it began
        # (the BMCU's load makes the same check, AFC_BMCU.py `_load_inner`)
        if lane.get_toolhead_pre_sensor_state():
            return False, (f"the toolhead sensor of {cur_extruder.name} detects filament "
                           f"before the feed of {lane.name}")
        reason = self._vivid_select(unit, lane, should_stop)
        if reason:
            return False, reason
        legs = self._vivid_legs(lane, cur_extruder)
        stepper = lane.drive_stepper.extruder_stepper.stepper
        try:
            if not lane.loaded_to_hub:
                _, reason = self._vivid_leg(lane, cur_extruder, legs, "stage",
                                            MoveDirection.POS, should_stop,
                                            lambda: bool(lane.raw_load_state))
                if reason:
                    return False, reason
            # AFC.py:1883
            lane.loaded_to_hub = True

            _, reason = self._vivid_leg(lane, cur_extruder, legs, "hub", MoveDirection.POS,
                                        should_stop, lambda: bool(hub.state))
            if reason:
                return False, reason
            if not hub.state:
                return False, "filament did not trigger hub sensor, CHECK FILAMENT PATH"

            moved, reason = self._vivid_leg(lane, cur_extruder, legs, "tube", MoveDirection.POS,
                                            should_stop, lane.get_toolhead_pre_sensor_state)
            if reason:
                return False, reason
            more, reason = self._vivid_leg(lane, cur_extruder, legs, "head", MoveDirection.POS,
                                           should_stop, lane.get_toolhead_pre_sensor_state)
            if reason:
                return False, reason
            if not lane.get_toolhead_pre_sensor_state():
                return False, (f"filament of {lane.name} failed to trigger the toolhead "
                               f"sensor of {cur_extruder.name} after {moved + more:.0f}mm, "
                               "CHECK FILAMENT PATH")
            return True, ""
        finally:
            self.mover.disable_motor(stepper)

    def _vivid_feed_foreground(self, unit: Any, cur_lane: AFCLane, cur_extruder: AFCExtruder,
                               should_stop: Callable[[], bool],
                               *, gcmd: AFCGcmd) -> Tuple[bool, str]:
        """
        The ViViD's feed with the head picked up and moved forward (design 6.6). The print
        is held, so this is load_sequence's own code with AFC's ordinary lane moves, copied
        from the lane to the head's sensor (AFC.py:1850-1966), its failures returned
        instead of raised.

        :param unit: the ViViD unit
        :param cur_lane: lane to feed
        :param cur_extruder: its extruder, picked up
        :param should_stop: unused, AFC's lane moves cannot be stopped
        :param gcmd: command context AFC runs scripts and reports errors through
        :return tuple: ok and reason
        """
        afc = self.afc
        lane: Any = cur_lane
        hub: Any = lane.hub_obj
        if not lane.loaded_to_hub:
            dist_to_hub = lane.dist_hub
            if afc.homing_enabled:
                dist_to_hub += hub.move_dis
            _, _, warn = unit.move_to_hub(lane, dist_to_hub, MoveDirection.POS,
                                          afc.homing_enabled, speed_mode=SpeedMode.LONG, gcmd=gcmd)
            if warn == AFCMoveWarning.ERROR:
                return False, ("Homing error occurred when trying to move to hub sensor for "
                               f"{lane.name}")
        lane.loaded_to_hub = True

        hub_attempts = 0
        while not hub.state:
            _, _, warn = unit.move_to_hub(lane, hub.move_dis, MoveDirection.POS,
                                          afc.homing_enabled, gcmd=gcmd)
            if warn == AFCMoveWarning.ERROR:
                return False, ("Homing error occurred when trying to short move to hub sensor "
                               f"for {lane.name}")
            hub_attempts += 1
            if hub_attempts > HUB_ATTEMPTS:
                return False, "filament did not trigger hub sensor, CHECK FILAMENT PATH"

        distance = hub.afc_bowden_length
        if getattr(hub, "use_dist_hub", False):
            distance = lane.dist_hub
        _, _, warn = unit.load_then_home(lane, distance, AssistActive.DYNAMIC,
                                         lane.get_toolhead_endstop(), gcmd=gcmd)
        if warn == AFCMoveWarning.ERROR:
            return False, ("Homing error occurred when trying to move to toolhead for "
                           f"{lane.name}")

        tool_attempts = 0
        home_to_tool = bool(afc.homing_enabled
                            and afc.home_to_tool)
        while (not lane.get_toolhead_pre_sensor_state()
               or warn == AFCMoveWarning.WARN):
            tool_attempts += 1
            move_distance = lane.short_move_dis
            max_attempts = int(afc.tool_homing_distance / lane.short_move_dis)
            if home_to_tool:
                move_distance = distance
                max_attempts = 2
                self.logger.info("Distance stopped short of commanded distance to toolhead, "
                                 "backing up and retrying load.")
                lane.move_to(100 * MoveDirection.NEG, SpeedMode.SHORT, use_homing=False, gcmd=gcmd)
            _, dist, warn = lane.move_to(move_distance, SpeedMode.SHORT,
                                             endstop=lane.get_toolhead_endstop(),
                                             use_homing=home_to_tool, gcmd=gcmd)
            if warn == AFCMoveWarning.ERROR:
                return False, ("Homing error occurred when trying to slow move to toolhead "
                               f"for {lane.name}")
            if (dist > 50.0
                and afc.homing_enabled):
                warn = AFCMoveWarning.NONE
            if tool_attempts >= max_attempts:
                return False, (f"filament of {lane.name} failed to trigger pre extruder "
                               "gear toolhead sensor, CHECK FILAMENT PATH")
        return True, ""

    def _vivid_time_budget(self, unit: Any) -> float:
        """
        The ViViD's `parked_swap_time_budget`: the longest its pull-back, cam change and
        feed can take over its lanes when every leg runs to its limit while a print runs,
        from the legs the moves themselves are made from, and the lane guard's repeats.
        The cam turns once: the release selects the outgoing lane in the foreground
        (AFC_vivid.py:190-221) and nothing switches the selector off afterwards (AFC's
        handler of a pick switches the lanes' drive only, AFC_lane.py:1521-1523), so the
        pull-back finds it selected. A leg that can stop in the MCU costs its armed moves:
        its whole limit in one, the move to the hub one `move_dis` each
        (`_vivid_sensor`); each repeat after a motor was switched off under it costs one
        such move again, lead and travel, since it starts after the planned end of the
        move it repeats (`ParkedStepperMover.sensor_move`). A leg that falls back to
        chunks as it runs grows the job's budget by them (`_note_sensor_stop`). The
        hand-back waits for the drive's last switch-off, scheduled one lead after its last
        move (`_release_holds`), which costs one lead more.

        :param unit: the ViViD unit
        :return float: seconds
        """
        selector_speed = unit.selector_homing_speed
        selector_accel = unit.selector_homing_accel
        turn = 0.0
        pull_back = 0.0
        feed = 0.0
        longest = self.mover.move_time(self.selector_chunk, selector_speed, selector_accel)
        for lane in unit.lanes.values():
            if lane.hub_obj is None:
                continue
            extruder = lane.extruder_obj
            span = self.selector_chunk
            if not self._vivid_cam_sensor(unit, lane).refusal:
                span = unit.max_selector_movement
            turn = max(turn, self._chunks_time(unit.max_selector_movement, selector_speed,
                                               selector_accel, span))
            longest = max(longest, self.mover.move_time(span, selector_speed, selector_accel))
            legs = self._vivid_legs(lane, extruder)
            times: Dict[str, float] = {}
            for name, (distance, speed, accel, chunk) in legs.items():
                if name != "park":
                    sensor = self._vivid_sensor(lane, extruder, name)
                    if not sensor.refusal:
                        chunk = sensor.span or distance
                times[name] = self._chunks_time(distance, speed, accel, chunk)
                longest = max(longest, self.mover.move_time(chunk, speed, accel))
            pull_back = max(pull_back, times["back"] + times["hub_clear"] + times["park"])
            lane_feed = times["stage"] + times["hub"] + times["tube"] + times["head"]
            if lane.selector_cal_dis:
                lane_feed += self.mover.move_time(abs(lane.selector_cal_dis),
                                                  lane.short_moves_speed,
                                                  lane.short_moves_accel)
            feed = max(feed, lane_feed)
        hand_back = self.mover.move_time(0.0, selector_speed, selector_accel)
        return turn + pull_back + feed + GUARD_RETRIES * longest + hand_back

    def _vivid_gear_follower(self, unit: Any, cur_lane: AFCLane) -> Any:
        """
        The ViViD's `parked_swap_gear_follower`: its drive, the stepper that moves its lane
        and that AFC syncs to the extruder for the tip (AFC_lane.py:1528-1536, called at
        AFC.py:2285). The module moves it in step with the docked extruder for the docked
        tip form, which waits for the next head's pick in a print (`_docked_tip_form`), and
        for the feed into the gears and the back-out from them (`_gear_feed`,
        `_back_out_of_gears`); alone it takes a ramming toolhead's buffer back
        (`_docked_buffer_retract`). The drive moves the lane the selector holds: the release
        selected the outgoing lane (AFC.py:2287) and the docked feed the incoming one.

        :param unit: the ViViD unit
        :param cur_lane: the lane
        :return Any: the drive's MCU stepper
        """
        lane: Any = cur_lane
        return lane.drive_stepper.extruder_stepper.stepper


BUILTIN_ADAPTERS["ViViD"] = {
    PULL_BACK_METHOD: AFCParkedSwap._vivid_pull_back,
    FEED_METHOD: AFCParkedSwap._vivid_feed,
    FOREGROUND_FEED_METHOD: AFCParkedSwap._vivid_feed_foreground,
    REFUSAL_METHOD: AFCParkedSwap._vivid_refusal,
    TIME_BUDGET_METHOD: AFCParkedSwap._vivid_time_budget,
    GEAR_FOLLOWER_METHOD: AFCParkedSwap._vivid_gear_follower,
}


def load_config(config: ConfigWrapper) -> AFCParkedSwap:
    """
    Klipper entry point: construct the parked swap from its `[AFC_parked_swap]` section.

    :param config: ConfigWrapper for the section
    :return AFCParkedSwap: the configured module
    """
    return AFCParkedSwap(config)
