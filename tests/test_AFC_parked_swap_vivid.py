"""
Unit tests for stage 2 of extras/AFC_parked_swap.py: the toolhead-free stepper move and
the ViViD's built-in parked swap methods.

The Klipper side is the typed fakes of tests/parked_swap_helpers.py: an MCU stepper
whose queue can be borrowed, its enable line, chelper's motion queue and a toolhead on
which every flush, dwell and wait is recorded. The ViViD is modelled by where each lane's
filament tip is, in mm past the lane's load switch: the drive stepper moves the tip of
the lane the cam is on. These tests prove the module's own moves and their order, not
that a ViViD or the U1's Klipper behaves that way.
"""

from __future__ import annotations

import hashlib
import importlib.util
import sys
import types
from pathlib import Path
from typing import Any, Callable, Dict, List

import pytest

from extras.AFC_lane import AFCLaneState, AFCMoveWarning, AssistActive, SpeedMode
import extras.AFC_parked_swap as swap_module
from extras.AFC_parked_swap import (
    BUILTIN_ADAPTERS, CUT_SHORT, ENABLE_LEAD, GUARD_RETRIES, HUB_ATTEMPTS, LARGE_TIME_OFFSET,
    MOVE_SETTLE, MOVE_WAIT_POLL_S, PRINT_TIME_LEAD, SCHEDULE_DELAY, SCHEDULE_EPS,
    STOP_WAIT_S, UNSELECT_DISTANCE, AFCParkedSwap, ForeignMove, InstanceWrap,
    ParkedStepperMover, ParkedSwapJob, RegistrySwap, SensorStop, mcu_endstop_class,
)
from tests.parked_swap_helpers import (
    GCMD,
    FakeExtruder, FakeGcmd, FakeLane, FakeMcuEndstop, FakeTip, FakeUnit, MoverToolhead,
    VividRig, add_mcu_endstops, forbidden_events, install_mcu_module, klipper_calc_move_time,
    make_vivid, switch_off_in_move,
)

RELEASE_LOG = ("info", "Parked swap lane1 -> lane2 on extruder3: release")
READY_LOG = ("info", "Parked swap on extruder3: background work done, waiting for "
                     "CHANGE_TOOL_PARKED_FINISH for lane2")
DRIVE = "AFC_stepper Vivid_1_drive"
SELECTOR = "AFC_stepper Vivid_1_selector"
# The fake MCU's print time runs 90 s behind the reactor clock, which starts at 100
NOW_PRINT_TIME = 10.0


def never() -> bool:
    """
    :return bool: False, a stop poll that never stops
    """
    return False


def move_seconds(dist: float, speed: float, accel: float) -> float:
    """
    The time of one trapezoid, derived here and not through the module.

    :param dist: mm
    :param speed: mm/s
    :param accel: mm/s^2
    :return float: seconds
    """
    peak = min(speed, (dist * accel) ** 0.5)
    ramp = peak / accel
    return 2 * ramp + (dist - ramp * peak) / peak


def chunk_seconds(dist: float, speed: float, accel: float) -> float:
    """
    The most one chunk can take while a print runs: the toolhead's 2 s lead and the
    0.05 s margin before it starts, its trapezoid, 0.3 s to settle and one 0.1 s poll.

    :param dist: mm
    :param speed: mm/s
    :param accel: mm/s^2
    :return float: seconds
    """
    return 2.0 + 0.05 + move_seconds(dist, speed, accel) + 0.3 + 0.1


def chunks_seconds(distance: float, speed: float, accel: float, chunk: float) -> float:
    """
    :param distance: mm of a leg
    :param speed: mm/s
    :param accel: mm/s^2
    :param chunk: chunk length
    :return float: the most the leg can take, one chunk time per started chunk
    """
    return -(-distance // chunk) * chunk_seconds(chunk, speed, accel)


def job(rig: VividRig) -> Any:
    """
    :param rig: the rig
    :return ParkedSwapJob: extruder3's job record
    """
    return rig.job("extruder3")


def released(monkeypatch: Any, values: Any = None) -> VividRig:
    """
    :param monkeypatch: pytest's monkeypatch
    :param values: `[AFC_parked_swap]` options
    :return VividRig: a rig whose release of lane1 for lane2 has run, records cleared
    """
    rig = make_vivid(monkeypatch, values)
    rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
    assert job(rig).phase == "pull_back", rig.logger.messages
    rig.clear()
    return rig


def ready(monkeypatch: Any, values: Any = None) -> VividRig:
    """
    :param monkeypatch: pytest's monkeypatch
    :param values: `[AFC_parked_swap]` options
    :return VividRig: a rig whose background job has run to its end, records cleared
    """
    rig = released(monkeypatch, values)
    rig.reactor.run_callbacks()
    assert job(rig).phase == "ready", rig.logger.messages
    rig.clear()
    return rig


# The move primitive

class TestParkedStepperMoverInit:
    def test_takes_klippers_queue_functions_and_allocates_nothing_yet(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        mover = rig.swap.mover
        assert isinstance(mover, ParkedStepperMover)
        assert mover.trapq_append_fn == rig.lib.trapq_append
        assert mover.trapq_finalize_moves == rig.lib.trapq_finalize_moves
        assert mover.append_wrapper.snapmaker_trapq_append_sig is False
        assert mover.queues == {}
        assert mover.last_end == {}
        assert mover.line_time == {}
        assert mover.line_events == {}
        assert mover.max_lead == PRINT_TIME_LEAD
        assert mover.printer is rig.printer
        assert mover.reactor is rig.reactor
        assert mover.logger is rig.logger
        assert (rig.lib.trapqs, rig.lib.kinematics) == (0, 0)

    def test_sees_the_u1s_longer_trapq_append(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch, append_args=15)
        assert rig.swap.mover.append_wrapper.snapmaker_trapq_append_sig is True


class TestParkedStepperMoverPrivate:
    def test_each_stepper_gets_its_own_queue_and_kinematics(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        mover = rig.swap.mover
        assert mover._private(DRIVE) == ("private_trapq_1", "private_sk_x_1")
        assert mover._private(SELECTOR) == ("private_trapq_2", "private_sk_x_2")
        # And keeps them
        assert mover._private(DRIVE) == ("private_trapq_1", "private_sk_x_1")
        assert (rig.lib.trapqs, rig.lib.kinematics) == (2, 2)

    def test_the_first_use_starts_watching_the_enable_line_once(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        mover = rig.swap.mover
        mover._private(DRIVE)
        mover._private(DRIVE)
        assert len(rig.unit.drive.enable.callbacks) == 1
        rig.unit.drive.enable.motor_disable(42.0)
        assert mover.line_time == {DRIVE: 42.0}
        assert mover.line_events == {DRIVE: [(42.0, False)]}


class TestParkedStepperMoverNoteEnable:
    def test_keeps_the_latest_time_and_every_change(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        mover = rig.swap.mover
        mover._note_enable(DRIVE, 12.5, False)
        mover._note_enable(DRIVE, 13.0, True)
        assert mover.line_time == {DRIVE: 13.0}
        assert mover.line_events == {DRIVE: [(12.5, False), (13.0, True)]}

    def test_an_older_change_does_not_move_the_latest_time_back(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        mover = rig.swap.mover
        mover._note_enable(DRIVE, 13.0, False)
        mover._note_enable(DRIVE, 12.0, True)
        assert mover.line_time == {DRIVE: 13.0}
        assert mover.line_events[DRIVE] == [(13.0, False), (12.0, True)]


class TestParkedStepperMoverCutShort:
    def test_no_change_on_the_line_is_no_cut(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        assert rig.swap.mover.cut_short(DRIVE, 19.0, 20.0) is False

    def test_switched_off_inside_the_move(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.swap.mover._note_enable(DRIVE, 19.9, False)
        assert rig.swap.mover.cut_short(DRIVE, 19.0, 20.0) is True

    def test_switched_off_and_on_again_inside_the_move(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        mover = rig.swap.mover
        # AFC's handler of a pick: every other lane off, the loaded one on again
        mover._note_enable(DRIVE, 19.3, False)
        mover._note_enable(DRIVE, 19.5, True)
        assert mover.cut_short(DRIVE, 19.0, 20.0) is True

    def test_switched_off_for_a_time_after_the_moves_end(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.swap.mover._note_enable(DRIVE, 20.0, False)
        assert rig.swap.mover.cut_short(DRIVE, 19.0, 20.0) is False

    def test_off_when_the_move_started(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        mover = rig.swap.mover
        mover._note_enable(DRIVE, 18.9, True)
        mover._note_enable(DRIVE, 18.95, False)
        assert mover.cut_short(DRIVE, 19.0, 20.0) is True

    def test_switched_on_before_the_move_after_a_switch_off(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        mover = rig.swap.mover
        mover._note_enable(DRIVE, 18.0, False)
        mover._note_enable(DRIVE, 18.9, True)
        assert mover.cut_short(DRIVE, 19.0, 20.0) is False

    def test_a_switch_on_inside_the_move_does_not_count_as_a_cut(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        mover = rig.swap.mover
        mover._note_enable(DRIVE, 19.5, True)
        assert mover.cut_short(DRIVE, 19.0, 20.0) is False

    def test_changes_older_than_the_move_are_forgotten_but_the_last(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        mover = rig.swap.mover
        for time, is_enable in ((10.0, False), (11.0, True), (12.0, False), (12.5, True),
                                (21.0, False)):
            mover._note_enable(DRIVE, time, is_enable)
        mover.cut_short(DRIVE, 19.0, 20.0)
        assert mover.line_events[DRIVE] == [(12.5, True), (21.0, False)]


class TestParkedStepperMoverDisableMotor:
    def test_schedules_the_switch_off_for_a_time_a_move_could_start_at(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        mover = rig.swap.mover
        mover.last_end[DRIVE] = 30.0
        mover.disable_motor(rig.unit.drive)
        assert rig.events == [("motor_disable", DRIVE, 30.05)]
        assert rig.unit.drive.enable.enabled is False
        assert mover.last_end == {DRIVE: 30.0}
        assert mover.line_time == {DRIVE: 30.05}
        assert rig.forbidden() == []

    def test_never_before_the_last_change_on_the_line(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        mover = rig.swap.mover
        mover._private(DRIVE)
        rig.unit.drive.enable.motor_disable(40.0)
        rig.unit.drive.enable.motor_enable(40.0)
        mover.disable_motor(rig.unit.drive)
        assert rig.events[-1] == ("motor_disable", DRIVE, 40.15)

    def test_a_motor_already_off_is_left_alone(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.drive.enable.enabled = False
        rig.swap.mover.disable_motor(rig.unit.drive)
        assert rig.events == []
        assert rig.swap.mover.line_time == {}

    def test_a_move_straight_after_it_is_switched_on_after_the_switch_off(
            self, monkeypatch: Any) -> None:
        # The order the ViViD's feed and the feed into the gears meet in
        rig = make_vivid(monkeypatch)
        mover = rig.swap.mover
        drive = rig.unit.drive
        _, end, _ = mover.queue_move(drive, 5.0, 20.0, 100.0)
        mover.disable_motor(drive)
        mover.queue_move(drive, 5.0, 20.0, 100.0)
        line = [event for event in rig.events if event[0] in ("motor_enable", "motor_disable")]
        assert [event[0] for event in line] == ["motor_disable", "motor_enable"]
        assert line[1][2] >= line[0][2]
        assert drive.stepped == pytest.approx([5.0, 5.0])


class TestParkedStepperMoverMoving:
    def test_nothing_ever_queued(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        assert rig.swap.mover.moving() is False

    def test_until_the_last_move_has_settled_and_been_looked_at(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        mover = rig.swap.mover
        mover.last_end[DRIVE] = 9.0
        mover.last_end[SELECTOR] = NOW_PRINT_TIME
        assert mover.moving() is True
        rig.reactor.now += 0.39
        assert mover.moving() is True
        rig.reactor.now += 0.02
        assert mover.moving() is False


class TestParkedStepperMoverUnsupported:
    def test_a_klipper_without_motion_queuing_is_supported(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        assert rig.swap.mover.unsupported() == ""

    def test_a_klipper_with_motion_queuing_is_not(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.printer._objects["motion_queuing"] = object()
        assert rig.swap.mover.unsupported() == (
            "this Klipper generates steps through motion_queuing, the parked moves of a "
            "stepper unit need the Snapmaker U1's Klipper")


class TestParkedStepperMoverScheduleStart:
    def start(self, rig: VividRig) -> float:
        """
        :param rig: the rig
        :return float: the start time the mover gives the drive stepper
        """
        return rig.swap.mover._schedule_start(rig.afc.toolhead, DRIVE)

    def test_after_now_with_the_lead(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        assert self.start(rig) == pytest.approx(NOW_PRINT_TIME + 0.250 + 0.050)
        assert (SCHEDULE_DELAY, SCHEDULE_EPS) == (0.250, 0.050)

    def test_after_the_toolheads_print_time(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.afc.toolhead.print_time = 14.0
        assert self.start(rig) == pytest.approx(14.05)

    def test_after_what_the_flush_has_already_generated(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.afc.toolhead.step_gen_time = 13.0
        assert self.start(rig) == pytest.approx(13.05)

    def test_a_toolhead_without_step_gen_time(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        del rig.afc.toolhead.step_gen_time
        assert self.start(rig) == pytest.approx(10.3)

    def test_after_the_steppers_own_previous_move(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.swap.mover.last_end[DRIVE] = 20.0
        assert self.start(rig) == pytest.approx(20.05)
        assert rig.swap.mover._schedule_start(rig.afc.toolhead, SELECTOR) == pytest.approx(10.3)

    def test_late_enough_for_the_switch_on_to_follow_the_last_change(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.swap.mover.line_time[DRIVE] = 25.0
        assert self.start(rig) == pytest.approx(25.0 + 0.1 + 0.05)

    def test_measures_a_lead_over_the_bound_and_logs_it_once(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.afc.toolhead.print_time = NOW_PRINT_TIME + 3.5
        self.start(rig)
        self.start(rig)
        assert rig.swap.mover.max_lead == pytest.approx(3.5)
        assert rig.logger.messages == [
            ("debug", "Parked swap: the toolhead's print time leads the MCU's by 3.50s, "
                      "background moves are now budgeted with that lead")]

    def test_a_lead_within_the_bound_changes_nothing(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.afc.toolhead.print_time = NOW_PRINT_TIME + 1.5
        self.start(rig)
        assert rig.swap.mover.max_lead == PRINT_TIME_LEAD
        assert rig.logger.messages == []


class TestParkedStepperMoverEnsureEnabled:
    def ensure(self, rig: VividRig, start: float) -> bool:
        """
        :param rig: the rig
        :param start: print time of the move's start
        :return bool: what `_ensure_enabled` returns for the drive
        """
        return rig.swap.mover._ensure_enabled(rig.afc.toolhead, DRIVE, start)

    def test_a_motor_that_is_on_is_left_alone(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        assert self.ensure(rig, 12.0) is False
        assert rig.events == []

    def test_a_motor_that_is_off_is_switched_on_just_before_the_move(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.drive.enable.enabled = False
        assert self.ensure(rig, 12.0) is True
        assert rig.events == [("motor_enable", DRIVE, 12.0 - 0.100)]
        assert ENABLE_LEAD == 0.100
        assert rig.unit.drive.enable.enabled is True

    def test_never_before_the_toolheads_print_time(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.drive.enable.enabled = False
        rig.afc.toolhead.print_time = 11.95
        self.ensure(rig, 12.0)
        assert rig.events == [("motor_enable", DRIVE, 11.95)]

    def test_never_before_the_last_change_on_the_line(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.drive.enable.enabled = False
        rig.swap.mover.line_time[DRIVE] = 11.97
        self.ensure(rig, 12.0)
        assert rig.events == [("motor_enable", DRIVE, 11.97)]


class TestParkedStepperMoverQueueMove:
    def test_borrows_the_queue_generates_the_steps_and_gives_it_back(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        drive = rig.unit.drive
        start, end, enabled_now = rig.swap.mover.queue_move(drive, -30.0, 20.0, 100.0)
        duration = move_seconds(30.0, 20.0, 100.0)
        assert start == pytest.approx(10.3)
        assert end == pytest.approx(10.3 + duration)
        assert enabled_now is False
        assert rig.events == [
            ("trapq_append", 10.3, -30.0),
            ("generate_steps", DRIVE, round(end, 6), "private_trapq_1", "private_sk_x_1"),
            ("trapq_finalize_moves", "private_trapq_1"),
            ("toolhead.note_mcu_movequeue_activity", round(end, 6)),
        ]
        # The stepper's own queue, kinematics and position are back
        assert drive.trapq == f"{DRIVE}_own_trapq"
        assert drive.kinematics == f"{DRIVE}_own_sk"
        assert drive.positions == [(0.0, 0.0, 0.0), (12.5, 0.0, 0.0)]
        assert rig.swap.mover.last_end == {DRIVE: end}
        assert rig.old.tip == 395.0 - 30.0
        assert rig.forbidden() == []

    def test_the_trapezoid_handed_to_klipper(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.swap.mover.queue_move(rig.unit.drive, 30.0, 20.0, 100.0)
        args = rig.lib.append_args[0]
        # trapq, start, accel_t, cruise_t, decel_t, start position, axis ratios, start_v,
        # cruise_v, accel
        assert args[0] == "private_trapq_1"
        assert args[2:5] == pytest.approx((0.2, 30.0 / 20.0 - 0.2, 0.2))
        assert args[5:8] == (0.0, 0.0, 0.0)
        assert args[8:11] == (1.0, 0.0, 0.0)
        assert args[11:] == (0.0, 20.0, 100.0)
        assert LARGE_TIME_OFFSET == 99999.9

    def test_the_u1s_trapq_append_gets_its_extra_argument(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch, append_args=15)
        rig.swap.mover.queue_move(rig.unit.drive, 30.0, 20.0, 100.0)
        assert len(rig.lib.append_args[0]) == 15
        assert rig.lib.append_args[0][14] == 0

    def test_a_motor_that_is_off_is_switched_on_first(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.drive.enable.enabled = False
        start, _, enabled_now = rig.swap.mover.queue_move(rig.unit.drive, 5.0, 20.0, 100.0)
        assert enabled_now is True
        assert rig.events[0] == ("motor_enable", DRIVE, round(start - 0.1, 6))
        assert rig.old.tip == 400.0

    def test_the_next_move_starts_after_this_one(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        _, end, _ = rig.swap.mover.queue_move(rig.unit.drive, 5.0, 20.0, 100.0)
        start, _, _ = rig.swap.mover.queue_move(rig.unit.drive, 5.0, 20.0, 100.0)
        assert start == pytest.approx(end + 0.05)
        assert rig.unit.drive.stepped == pytest.approx([5.0, 5.0])

    def test_while_printing_a_move_waits_for_the_toolheads_print_time(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        # A print is running: the toolhead has queued moves two seconds ahead of the MCU
        rig.afc.toolhead.print_time = NOW_PRINT_TIME + 2.0
        start, end, _ = rig.swap.mover.queue_move(rig.unit.drive, 5.0, 20.0, 100.0)
        assert start == pytest.approx(NOW_PRINT_TIME + 2.0 + 0.05)
        rig.swap.mover.wait_move(end)
        # The chunk took its lead, its travel and its settle on the reactor's clock
        waited = rig.reactor.now - 100.0
        assert waited >= 2.05 + move_seconds(5.0, 20.0, 100.0) + 0.3
        assert waited <= rig.swap.mover.move_time(5.0, 20.0, 100.0)


class TestParkedStepperMoverWaitMove:
    def test_waits_with_the_reactor_until_the_move_has_settled(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.swap.mover.wait_move(NOW_PRINT_TIME + 0.25)
        # 0.25 s of move and 0.3 s of settle, looked at every 0.1 s
        assert rig.reactor.pauses == [0.1] * 6
        assert (MOVE_SETTLE, MOVE_WAIT_POLL_S) == (0.30, 0.10)
        assert rig.forbidden() == []

    def test_a_move_already_over_is_not_waited_for(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.swap.mover.wait_move(NOW_PRINT_TIME - 1.0)
        assert rig.reactor.pauses == []


class TestParkedStepperMoverMoveTime:
    def test_print_time_lead_trapezoid_settle_and_one_poll(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        expected = 2.0 + 0.05 + move_seconds(75.0, 120.0, 50.0) + 0.3 + 0.1
        assert rig.swap.mover.move_time(75.0, 120.0, 50.0) == pytest.approx(expected)
        assert PRINT_TIME_LEAD == 2.0

    def test_counts_a_larger_lead_once_one_was_measured(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.swap.mover.max_lead = 4.0
        expected = 4.0 + 0.05 + move_seconds(75.0, 120.0, 50.0) + 0.3 + 0.1
        assert rig.swap.mover.move_time(75.0, 120.0, 50.0) == pytest.approx(expected)


# Chunked moves and the lane guard

class TestBackgroundMove:
    def move(self, rig: VividRig, distance: float, chunk: float, **kwargs: Any) -> Any:
        """
        :param rig: the rig
        :param distance: mm for the drive stepper
        :param chunk: chunk length
        :return tuple: what `_background_move` returns
        """
        return rig.swap._background_move(rig.unit.drive, distance, 50.0, 400.0, chunk,
                                         kwargs.pop("should_stop", never), **kwargs)

    def test_the_whole_distance_in_chunks(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        assert self.move(rig, 25.0, 10.0) == (25.0, "")
        assert rig.moves(rig.unit.drive) == [10.0, 10.0, 5.0]
        assert rig.old.tip == 420.0
        assert rig.forbidden() == []

    def test_a_negative_distance_reverses(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        assert self.move(rig, -20.0, 10.0) == (20.0, "")
        assert rig.moves(rig.unit.drive) == [-10.0, -10.0]
        assert rig.old.tip == 375.0

    def test_no_distance_is_no_move(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        assert self.move(rig, 0.0, 10.0) == (0.0, "")
        assert rig.events == []

    def test_each_chunk_is_waited_for_before_the_next(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        self.move(rig, 20.0, 10.0)
        names = [event[0] for event in rig.events if event[0] == "generate_steps"]
        assert names == ["generate_steps", "generate_steps"]
        starts = [event[1] for event in rig.events if event[0] == "trapq_append"]
        # The second chunk was scheduled after the wait for the first one
        assert starts[1] > starts[0] + move_seconds(10.0, 50.0, 400.0) + 0.3

    def test_stops_when_the_sensor_is_reached(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        result = self.move(rig, -400.0, 10.0, arrived=lambda: rig.old.tip <= 370.0)
        # The stop is polled between chunks: it overshoots to the end of a chunk
        assert result == (30.0, "")
        assert rig.old.tip == 365.0

    def test_a_sensor_already_reached_moves_nothing(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        assert self.move(rig, -400.0, 10.0, arrived=lambda: True) == (0.0, "")
        assert rig.events == []

    def test_a_stop_request_ends_the_move_between_chunks(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        polls: List[bool] = [False, False, True]
        result = self.move(rig, 100.0, 10.0, should_stop=lambda: polls.pop(0))
        assert result == (20.0, "stopped")
        assert rig.moves(rig.unit.drive) == [10.0, 10.0]

    def test_the_enable_is_asserted_again_before_each_chunk(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        drive = rig.unit.drive
        # Something switches the motor off after every chunk is over
        drive.after_move = switch_off_in_move(rig, drive, after=1.0)
        assert self.move(rig, 30.0, 10.0, arrived=never) == (30.0, "")
        # Each chunk after the first found the motor off and switched it on again; none
        # was done twice, because none was cut
        enables = [event for event in rig.events if event[0] == "motor_enable"]
        assert len(enables) == 2
        assert rig.moves(drive) == [10.0, 10.0, 10.0]

    def test_a_chunk_its_motor_went_off_in_is_done_again(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        drive = rig.unit.drive
        drive.after_move = switch_off_in_move(rig, drive, times=1)
        assert self.move(rig, 20.0, 10.0, arrived=never) == (20.0, "")
        # Three chunks were queued for two chunks of distance
        assert rig.moves(drive) == [10.0, 10.0, 10.0]

    def test_a_chunk_its_motor_went_off_and_on_again_in_is_done_again(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        drive = rig.unit.drive
        done = [False]

        def off_and_on() -> None:
            # AFC's handler of a pick: off for the other lanes, on for the loaded one
            if done[0]:
                return
            done[0] = True
            start = rig.lib.appended[-1][0]
            drive.enable.motor_disable(start + 0.01)
            drive.enable.motor_enable(start + 0.02)

        drive.after_move = off_and_on
        assert self.move(rig, 20.0, 10.0, arrived=never) == (20.0, "")
        assert rig.moves(drive) == [10.0, 10.0, 10.0]

    def test_a_chunk_that_was_over_before_its_motor_went_off_is_not_repeated(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        drive = rig.unit.drive
        # The other head's pick switches the lane off at the toolhead's print time, which
        # lies after this chunk's end
        drive.after_move = switch_off_in_move(rig, drive, after=5.0)
        # A move with no sensor to stop on, as the move clear of the hub is
        assert self.move(rig, -65.0, 65.0) == (65.0, "")
        assert rig.moves(drive) == [-65.0]
        assert rig.old.tip == 395.0 - 65.0

    def test_a_move_of_known_length_is_not_done_again_when_cut(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        drive = rig.unit.drive
        drive.after_move = switch_off_in_move(rig, drive, times=1)
        assert self.move(rig, -65.0, 65.0) == (0.0, CUT_SHORT)
        assert rig.moves(drive) == [-65.0]
        assert CUT_SHORT == "cut short"

    def test_the_retries_have_their_own_bound(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        drive = rig.unit.drive
        drive.after_move = switch_off_in_move(rig, drive)
        assert GUARD_RETRIES == 20
        assert self.move(rig, 20.0, 10.0, arrived=never) == (
            0.0, f"{DRIVE} was switched off 21 times during a background move")
        assert len(rig.moves(drive)) == 21

    def test_the_bound_is_not_the_lanes_unload_attempts(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.old.tool_max_unload_attempts = 0
        drive = rig.unit.drive
        drive.after_move = switch_off_in_move(rig, drive, times=5)
        assert self.move(rig, 20.0, 10.0, arrived=never) == (20.0, "")
        assert len(rig.moves(drive)) == 7


class TestChunksTime:
    def test_one_move_time_per_chunk_rounded_up(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        per_chunk = chunk_seconds(10.0, 50.0, 400.0)
        assert rig.swap._chunks_time(25.0, 50.0, 400.0, 10.0) == pytest.approx(3 * per_chunk)

    def test_no_distance_takes_no_time(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        assert rig.swap._chunks_time(0.0, 50.0, 400.0, 10.0) == 0.0
        assert rig.swap._chunks_time(-5.0, 50.0, 400.0, 10.0) == 0.0


# The ViViD's built-in methods

class TestBuiltinAdapters:
    def test_the_vivid_is_registered_by_its_unit_type(self) -> None:
        assert BUILTIN_ADAPTERS["ViViD"] == {
            "parked_swap_pull_back": AFCParkedSwap._vivid_pull_back,
            "parked_swap_feed": AFCParkedSwap._vivid_feed,
            "parked_swap_feed_foreground": AFCParkedSwap._vivid_feed_foreground,
            "parked_swap_refusal": AFCParkedSwap._vivid_refusal,
            "parked_swap_time_budget": AFCParkedSwap._vivid_time_budget,
            "parked_swap_gear_follower": AFCParkedSwap._vivid_gear_follower,
        }

    def test_the_module_finds_them_for_a_vivid_unit(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        assert rig.swap._unit_able(rig.unit) is True
        assert rig.swap._unit_method(rig.unit, "parked_swap_abort") is None
        assert rig.swap._unit_method(rig.unit, "parked_swap_engage") is None
        assert rig.swap._unit_method(rig.unit, "parked_swap_pre_tip") is None
        assert rig.swap._unit_method(rig.unit, "parked_swap_pre_tip_docked") is None


class TestVividRefusal:
    def refusal(self, rig: VividRig) -> str:
        """
        :param rig: the rig
        :return str: what the ViViD says about lane2
        """
        return rig.swap._vivid_refusal(rig.unit, rig.new, rig.extruder)  # type: ignore[arg-type]

    def test_a_lane_that_can_take_part(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        assert self.refusal(rig) == ""

    def test_a_klipper_that_cannot_run_the_move(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.printer._objects["motion_queuing"] = object()
        assert self.refusal(rig).startswith("this Klipper generates steps through")

    def test_a_lane_without_a_drive_stepper(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.new.drive_stepper = None
        assert self.refusal(rig) == "lane2 has no drive stepper"

    def test_a_lane_without_a_hub(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.new.hub_obj = None
        assert self.refusal(rig) == "lane2 does not load through a hub"

    def test_a_direct_lane(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.new.direct = True
        assert self.refusal(rig) == "lane2 does not load through a hub"

    def test_a_hub_that_cuts(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.vhub.cut = True
        assert self.refusal(rig) == "the hub of lane2 cuts the filament on unload"

    def test_a_head_without_a_sensor(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.extruder.has_toolhead_sensor = False
        assert self.refusal(rig) == "extruder3 has no toolhead sensor to feed lane2 to"

    def test_the_release_asks_the_unit_and_refuses_cleanly(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.vhub.cut = True
        rig.swap.cmd_CHANGE_TOOL_PARKED(FakeGcmd(TOOL="2"))  # type: ignore[arg-type]
        assert rig.logger.messages == [
            ("info", "CHANGE_TOOL_PARKED refused: the hub of lane1 cuts the filament on "
                     "unload. The tool change does the swap instead.")]
        assert rig.events == []
        assert job(rig).result == "refused"
        assert rig.extruder.lane_loaded == "lane1"
        assert rig.old.status == AFCLaneState.TOOLED

    def test_the_incoming_lane_is_asked_too(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.new.drive_stepper = None
        reason, key = rig.swap._release_refusal(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert (reason, key) == ("lane2 has no drive stepper", "extruder3")


class TestVividSelect:
    def select(self, rig: VividRig, lane: Any, should_stop: Callable[[], bool] = never) -> str:
        """
        :param rig: the rig
        :param lane: lane to turn the cam to
        :param should_stop: the stop poll
        :return str: what `_vivid_select` returns
        """
        return rig.swap._vivid_select(rig.unit, lane, should_stop)

    def test_a_lane_already_selected_moves_nothing(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        assert self.select(rig, rig.old) == ""
        assert rig.events == []

    def test_a_lane_without_a_selector_switch_is_passed_over(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.new.selector_endstop_name = None
        assert self.select(rig, rig.new) == ""
        assert rig.events == []

    def test_turns_the_cam_in_short_moves_until_the_lanes_switch_closes(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        assert self.select(rig, rig.new) == ""
        # lane2's switch is 100 mm of cam travel on, read every 5 mm
        assert rig.moves(rig.unit.selector) == [5.0] * 20
        assert rig.unit.cam == 100.0
        assert rig.unit._get_lane_selector_state(rig.new) is True
        assert rig.moves(rig.unit.drive) == []
        assert rig.forbidden() == []

    def test_the_chunk_length_is_the_configured_one(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch, {"selector_chunk": 2.5})
        assert rig.swap.selector_chunk == 2.5
        assert self.select(rig, rig.new) == ""
        assert rig.moves(rig.unit.selector) == [2.5] * 40

    def test_a_selected_lane_whose_selector_is_off_is_freed_and_found_again(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.selector.enable.enabled = False
        assert self.select(rig, rig.old) == ""
        moves = rig.moves(rig.unit.selector)
        assert moves[0] == 50.0
        assert UNSELECT_DISTANCE == 50.0
        # A whole turn of the cam back to lane1's switch, less the 50 already made
        assert moves[1:] == [5.0] * 150
        assert rig.unit._get_lane_selector_state(rig.old) is True

    def test_a_selector_that_is_off_and_not_on_the_lane_is_only_turned(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.selector.enable.enabled = False
        assert self.select(rig, rig.new) == ""
        assert rig.moves(rig.unit.selector) == [5.0] * 20

    def test_a_stop_while_freeing_the_lane(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.selector.enable.enabled = False
        assert self.select(rig, rig.old, lambda: True) == "stopped"
        assert rig.moves(rig.unit.selector) == []

    def test_a_stop_while_turning(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        polls = [False, False, True]
        assert self.select(rig, rig.new, lambda: polls.pop(0)) == "stopped"
        assert rig.moves(rig.unit.selector) == [5.0, 5.0]

    def test_a_switch_that_never_closes(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.max_selector_movement = 60.0
        rig.unit.cam_at["lane2"] = 500.0
        assert self.select(rig, rig.new) == "the selector did not find lane2 within 60mm"
        assert rig.moves(rig.unit.selector) == [5.0] * 12

    def test_the_lanes_fine_adjustment_is_made_after_the_switch(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.new.selector_cal_dis = -3.0
        assert self.select(rig, rig.new) == ""
        assert rig.moves(rig.unit.selector) == [5.0] * 20 + [-3.0]

    def test_a_fine_adjustment_of_zero_is_no_move(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.new.selector_cal_dis = 0.0
        assert self.select(rig, rig.new) == ""
        assert rig.moves(rig.unit.selector) == [5.0] * 20

    def test_no_fine_adjustment_configured(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.new.selector_cal_dis = None
        assert self.select(rig, rig.new) == ""
        assert rig.moves(rig.unit.selector) == [5.0] * 20

    def test_a_selector_switched_off_while_freeing_the_lane(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        selector = rig.unit.selector
        selector.enable.enabled = False
        selector.after_move = switch_off_in_move(rig, selector, times=1)
        assert self.select(rig, rig.old) == (
            "the selector was switched off while it turned by a set distance for lane1")
        assert rig.moves(selector) == [50.0]

    def test_a_selector_switched_off_in_the_fine_adjustment(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.new.selector_cal_dis = 3.0
        selector = rig.unit.selector
        moves: List[int] = []

        def cut_the_last() -> None:
            moves.append(1)
            if len(moves) == 21:
                start = rig.lib.appended[-1][0]
                selector.enable.motor_disable(start + 0.01)

        selector.after_move = cut_the_last
        assert self.select(rig, rig.new) == (
            "the selector was switched off while it turned by a set distance for lane2")
        assert rig.moves(selector) == [5.0] * 20 + [3.0]

    def test_a_stop_before_the_fine_adjustment(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.new.selector_cal_dis = 3.0
        polls = [False] * 20 + [True]
        assert self.select(rig, rig.new, lambda: polls.pop(0)) == "stopped"
        assert rig.moves(rig.unit.selector) == [5.0] * 20


class TestVividLegs:
    def test_every_leg_from_afcs_own_lengths_and_speeds(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.drive_stepper_obj.rev_long_moves_speed_factor = 0.5
        legs = rig.swap._vivid_legs(rig.new, rig.extruder)  # type: ignore[arg-type]
        assert legs == {
            # afc_unload_bowden_length 400 and homing_overshoot 50, in the hub's 75 mm moves
            "back": (450.0, 60.0, 50.0, 75.0),
            "hub_clear": (400.0, 60.0, 50.0, 75.0),
            "park": (65.0, 50.0, 400.0, 65.0),
            # dist_hub 500, the hub's move 75 and homing_overshoot 50
            "stage": (625.0, 120.0, 50.0, 75.0),
            "hub": (75.0 * 21, 50.0, 400.0, 75.0),
            # afc_bowden_length 400 less load_undershoot 20
            "tube": (380.0, 120.0, 50.0, 75.0),
            # load_undershoot, homing_overshoot and tool_homing_distance 200
            "head": (270.0, 50.0, 400.0, 10.0),
        }

    def test_a_hub_that_uses_the_lanes_own_length(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.vhub.use_dist_hub = True  # type: ignore[attr-defined]
        rig.new.dist_hub = 170.0
        legs = rig.swap._vivid_legs(rig.new, rig.extruder)  # type: ignore[arg-type]
        assert legs["back"][0] == 220.0
        assert legs["tube"][0] == 150.0
        assert legs["head"][0] == 270.0
        # The hub's own unload length still bounds the clearing of the hub
        assert legs["hub_clear"][0] == 400.0

    def test_a_tube_shorter_than_load_undershoot_has_no_long_part(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.new.load_undershoot = 500.0
        legs = rig.swap._vivid_legs(rig.new, rig.extruder)  # type: ignore[arg-type]
        assert legs["tube"][0] == 0.0
        assert legs["head"][0] == 400.0 + 50.0 + 200.0

    def test_the_far_chunk_option_sets_the_long_chunks_only(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch, {"far_chunk": 300})
        legs = rig.swap._vivid_legs(rig.new, rig.extruder)  # type: ignore[arg-type]
        chunks = {name: leg[3] for name, leg in legs.items()}
        assert chunks == {"back": 300.0, "hub_clear": 300.0, "park": 65.0, "stage": 300.0,
                          "hub": 75.0, "tube": 300.0, "head": 10.0}


class TestVividLeg:
    def test_moves_the_lanes_drive_over_the_leg(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        legs = {"park": (30.0, 50.0, 400.0, 10.0)}
        result = rig.swap._vivid_leg(rig.old, rig.extruder, legs,  # type: ignore[arg-type]
                                     "park", -1.0, never, None)
        assert result == (30.0, "")
        assert rig.moves(rig.unit.drive) == [-10.0, -10.0, -10.0]
        assert rig.moves(rig.unit.selector) == []

    def test_stops_at_the_sensor(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        legs = {"head": (30.0, 50.0, 400.0, 10.0)}
        result = rig.swap._vivid_leg(rig.old, rig.extruder, legs,  # type: ignore[arg-type]
                                     "head", 1.0, never, lambda: rig.old.tip >= 400.0)
        assert result == (10.0, "")


class TestVividPullBack:
    def pull_back(self, rig: VividRig, should_stop: Callable[[], bool] = never) -> Any:
        """
        :param rig: the rig
        :param should_stop: the stop poll
        :return tuple: what the ViViD's pull-back of lane1 returns
        """
        return rig.swap._vivid_pull_back(rig.unit, rig.old, rig.extruder,  # type: ignore[arg-type]
                                         should_stop)

    def test_back_to_the_load_switch_then_on_to_where_the_lane_parks(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.old.loaded_to_hub = False
        assert self.pull_back(rig) == (True, "")
        # From 395 mm up the tube in the hub's 75 mm moves until the load switch clears
        # at 0, then hub_clear_move_dis in one move
        assert rig.moves(rig.unit.drive) == [-75.0] * 6 + [-65.0]
        assert rig.old.tip == 395.0 - 450.0 - 65.0
        assert rig.old.raw_load_state is False
        assert rig.old.loaded_to_hub is True
        assert rig.moves(rig.unit.selector) == []
        assert rig.forbidden() == []

    def test_the_status_is_written_once_its_load_switch_clears(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        # As the release leaves it: out of the head, still Tool Unloading
        rig.old.status = AFCLaneState.TOOL_UNLOADING
        rig.old.tool_loaded = False
        rig.extruder.lane_loaded = None
        assert self.pull_back(rig) == (True, "")
        saves = [index for index, event in enumerate(rig.events) if event[0] == "afc.save_vars"]
        assert len(saves) == 1
        assert rig.events[saves[0]][1:3] == ({"extruder3": None},
                                             {"lane1": "None", "lane2": "Loaded"})
        # Written after the long retract and before the move clear of the hub, as stock
        steps = [index for index, event in enumerate(rig.events)
                 if event[0] == "generate_steps"]
        assert steps[5] < saves[0] < steps[6]

    def test_it_writes_only_the_status(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        assert self.pull_back(rig) == (True, "")
        # The release writes the lane out of the head, not the pull-back
        assert (rig.old.tool_loaded, rig.extruder.lane_loaded) == (True, "lane1")
        assert rig.old.status == AFCLaneState.NONE

    def test_the_drive_is_switched_off_when_the_pull_back_ends(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        assert self.pull_back(rig) == (True, "")
        assert rig.events[-1][:2] == ("motor_disable", DRIVE)
        assert rig.unit.drive.enable.enabled is False
        # Scheduled after the last move's end
        last_end = [event[2] for event in rig.events if event[0] == "generate_steps"][-1]
        assert rig.events[-1][2] > last_end

    def test_the_drive_is_switched_off_when_the_pull_back_fails_too(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.old.tip = 2000.0
        assert self.pull_back(rig)[0] is False
        assert rig.events[-1][:2] == ("motor_disable", DRIVE)

    def test_the_speeds_are_the_lanes_own(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.drive_stepper_obj.rev_long_moves_speed_factor = 0.5
        assert self.pull_back(rig) == (True, "")
        speeds = [(args[12], args[13]) for args in rig.lib.append_args]
        # Long moves at the long speed times the reverse factor, capped by the chunk
        long_peak = min(120.0 * 0.5, (75.0 * 50.0) ** 0.5)
        assert speeds[0] == pytest.approx((long_peak, 50.0))
        assert speeds[-1] == pytest.approx((50.0, 400.0))

    def test_the_cam_is_turned_to_the_lane_first(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.cam = 700.0
        assert self.pull_back(rig) == (True, "")
        names = [event[1] for event in rig.events if event[0] == "generate_steps"]
        assert names[:20] == [SELECTOR] * 20
        assert set(names[20:]) == {DRIVE}

    def test_a_cam_that_does_not_find_the_lane(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.cam_at["lane1"] = 500.0
        rig.unit.max_selector_movement = 20.0
        assert self.pull_back(rig) == (False, "the selector did not find lane1 within 20mm")
        assert rig.moves(rig.unit.drive) == []
        assert "motor_disable" not in rig.names()

    def test_a_stop_on_the_way_back(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        polls = [False, True]
        assert self.pull_back(rig, lambda: polls.pop(0)) == (False, "stopped")
        assert rig.moves(rig.unit.drive) == [-75.0]
        assert rig.extruder.lane_loaded == "lane1"

    def test_a_load_switch_that_never_clears(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.old.tip = 2000.0
        assert self.pull_back(rig) == (
            False, "lane1 did not clear its load sensor after 450mm, check whether it is "
                   "stuck in the tube")
        # The homing move's own limit: the length plus homing_overshoot
        assert sum(rig.moves(rig.unit.drive)) == -(400.0 + 50.0)
        assert rig.extruder.lane_loaded == "lane1"
        assert "afc.save_vars" not in rig.names()

    def test_a_hub_another_lane_keeps_occupied(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.new.tip = 5.0
        assert self.pull_back(rig) == (
            False, "Hub is not clearing, filament may be stuck in hub")
        # Up to the hub's unload length more was tried: 400 mm in 75 mm moves
        assert rig.moves(rig.unit.drive) == [-75.0] * 6 + [-75.0] * 5 + [-25.0]
        # The lane itself is out of the tool, as stock has it when the hub does not clear:
        # its status is written and saved before the hub is looked at
        assert rig.old.status == AFCLaneState.NONE
        assert rig.names().count("afc.save_vars") == 1

    def test_a_stop_while_the_hub_is_being_cleared(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.new.tip = 5.0
        polls = [False] * 7 + [True]
        assert self.pull_back(rig, lambda: polls.pop(0)) == (False, "stopped")
        assert len(rig.moves(rig.unit.drive)) == 7

    def test_a_stop_before_the_move_clear_of_the_hub(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        polls = [False] * 6 + [True]
        assert self.pull_back(rig, lambda: polls.pop(0)) == (False, "stopped")
        assert rig.old.loaded_to_hub is True
        assert -65.0 not in rig.moves(rig.unit.drive)

    def test_a_drive_switched_off_in_the_move_clear_of_the_hub_parks_short(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        drive = rig.unit.drive
        moves: List[int] = []

        def cut_the_park() -> None:
            moves.append(1)
            if rig.lib.appended[-1][1] == -65.0:
                start = rig.lib.appended[-1][0]
                drive.enable.motor_disable(start + 0.01)

        drive.after_move = cut_the_park
        assert self.pull_back(rig) == (True, "")
        assert rig.logger.messages == [
            ("info", "Parked swap: lane1 was switched off while moving clear of the hub, it "
                     "parks short of where it would")]
        assert rig.old.loaded_to_hub is True
        assert rig.moves(drive)[-1] == -65.0

    def test_a_drive_switched_off_under_it_again_and_again(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        # Far up the tube: every chunk is cut before the load switch is reached
        rig.old.tip = 100000.0
        drive = rig.unit.drive
        drive.after_move = switch_off_in_move(rig, drive)
        assert self.pull_back(rig) == (
            False, f"{DRIVE} was switched off 21 times during a background move")


class TestVividFeed:
    def feed(self, rig: VividRig, should_stop: Callable[[], bool] = never) -> Any:
        """
        :param rig: a rig whose cam is on lane2
        :param should_stop: the stop poll
        :return tuple: what the ViViD's docked feed of lane2 returns
        """
        return rig.swap._vivid_feed(rig.unit, rig.new, rig.extruder,  # type: ignore[arg-type]
                                    should_stop)

    def fed(self, monkeypatch: Any) -> VividRig:
        """
        :param monkeypatch: pytest's monkeypatch
        :return VividRig: a rig with lane1 pulled back and the cam on lane2
        """
        rig = make_vivid(monkeypatch)
        rig.old.tip = -65.0
        rig.unit.cam = 100.0
        return rig

    def test_through_the_hub_and_the_tube_to_the_heads_sensor(self, monkeypatch: Any) -> None:
        rig = self.fed(monkeypatch)
        assert self.feed(rig) == (True, "")
        # From 65 mm behind the load switch: one hub move reaches the hub, then 400 mm
        # of tube less load_undershoot (20) in 75 mm moves, then 10 mm moves to the sensor
        assert rig.moves(rig.unit.drive) == [75.0] + [75.0] * 5 + [5.0] + [10.0]
        assert rig.new.tip == 400.0
        assert rig.new.get_toolhead_pre_sensor_state() is True
        assert rig.new.loaded_to_hub is True
        assert rig.forbidden() == []
        # The drive is switched off again, as every lane of a docked head is
        assert rig.events[-1][:2] == ("motor_disable", DRIVE)
        assert rig.unit.drive.enable.enabled is False

    def test_the_speeds_are_the_lanes_own(self, monkeypatch: Any) -> None:
        rig = self.fed(monkeypatch)
        assert self.feed(rig) == (True, "")
        speeds = [(args[12], args[13]) for args in rig.lib.append_args]
        assert speeds[0] == pytest.approx((50.0, 400.0))
        assert speeds[1] == pytest.approx(((75.0 * 50.0) ** 0.5, 50.0))
        assert speeds[-1] == pytest.approx((50.0, 400.0))

    def test_the_cam_is_turned_to_the_lane_first(self, monkeypatch: Any) -> None:
        rig = self.fed(monkeypatch)
        rig.unit.cam = 0.0
        assert self.feed(rig) == (True, "")
        assert rig.moves(rig.unit.selector) == [5.0] * 20
        # lane1 was not moved by the drive
        assert rig.old.tip == -65.0

    def test_a_cam_that_does_not_find_the_lane(self, monkeypatch: Any) -> None:
        rig = self.fed(monkeypatch)
        rig.unit.cam = 0.0
        rig.unit.max_selector_movement = 20.0
        assert self.feed(rig) == (False, "the selector did not find lane2 within 20mm")

    def test_a_head_sensor_that_already_reads_filament(self, monkeypatch: Any) -> None:
        rig = self.fed(monkeypatch)
        rig.new.tip = 400.0
        assert self.feed(rig) == (
            False, "the toolhead sensor of extruder3 detects filament before the feed of lane2")
        assert rig.events == []

    def test_a_lane_not_staged_is_first_taken_to_its_load_switch(self, monkeypatch: Any) -> None:
        rig = self.fed(monkeypatch)
        rig.new.loaded_to_hub = False
        rig.new.tip = -495.0
        assert self.feed(rig) == (True, "")
        moves = rig.moves(rig.unit.drive)
        # In the hub's 75 mm moves until the load switch closes at 0: seven of them.
        # The switch closed 30 mm in, so the hub needs no move of its own; five more
        # moves up the tube reach the head's sensor.
        assert moves == [75.0] * 12
        assert rig.new.loaded_to_hub is True
        assert rig.new.tip == 405.0

    def test_a_lane_that_never_reaches_its_load_switch(self, monkeypatch: Any) -> None:
        rig = self.fed(monkeypatch)
        rig.new.loaded_to_hub = False
        rig.new.tip = -5000.0
        assert self.feed(rig) == (False, "filament did not trigger hub sensor, CHECK "
                                         "FILAMENT PATH")
        # dist_hub, the hub's move and homing_overshoot, then the hub's own attempts
        assert sum(rig.moves(rig.unit.drive)) == pytest.approx(500.0 + 75.0 + 50.0 + 75.0 * 21)
        assert HUB_ATTEMPTS == 20
        assert rig.events[-1][:2] == ("motor_disable", DRIVE)

    def test_a_stop_on_the_way_to_the_load_switch(self, monkeypatch: Any) -> None:
        rig = self.fed(monkeypatch)
        rig.new.loaded_to_hub = False
        rig.new.tip = -495.0
        polls = [False, True]
        assert self.feed(rig, lambda: polls.pop(0)) == (False, "stopped")
        assert rig.new.loaded_to_hub is False

    def test_a_stop_before_the_hub(self, monkeypatch: Any) -> None:
        rig = self.fed(monkeypatch)
        assert self.feed(rig, lambda: True) == (False, "stopped")
        assert rig.moves(rig.unit.drive) == []

    def test_a_stop_in_the_tube(self, monkeypatch: Any) -> None:
        rig = self.fed(monkeypatch)
        polls = [False, False, True]
        assert self.feed(rig, lambda: polls.pop(0)) == (False, "stopped")
        assert rig.moves(rig.unit.drive) == [75.0, 75.0]

    def test_a_stop_in_the_short_moves_to_the_head(self, monkeypatch: Any) -> None:
        rig = self.fed(monkeypatch)
        polls = [False] * 7 + [True]
        assert self.feed(rig, lambda: polls.pop(0)) == (False, "stopped")
        assert rig.new.tip == 390.0

    def test_a_sensor_that_is_never_reached(self, monkeypatch: Any) -> None:
        rig = self.fed(monkeypatch)
        rig.new.HEAD_AT = 5000.0  # type: ignore[misc]
        ok, reason = self.feed(rig)
        assert ok is False
        # The tube's length plus homing_overshoot plus tool_homing_distance
        assert reason == ("filament of lane2 failed to trigger the toolhead sensor of "
                          "extruder3 after 650mm, CHECK FILAMENT PATH")
        assert sum(rig.moves(rig.unit.drive)) == 75.0 + 400.0 + 50.0 + 200.0

    def test_a_head_that_is_not_a_ramming_one_gets_the_same_long_first_part(
            self, monkeypatch: Any) -> None:
        rig = self.fed(monkeypatch)
        rig.extruder.tool_start = "PA1"
        rig.new.load_then_home_var = False
        assert self.feed(rig) == (True, "")
        assert rig.moves(rig.unit.drive) == [75.0] + [75.0] * 5 + [5.0] + [10.0]

    def test_a_hub_that_uses_the_lanes_own_length(self, monkeypatch: Any) -> None:
        rig = self.fed(monkeypatch)
        rig.vhub.use_dist_hub = True  # type: ignore[attr-defined]
        rig.new.dist_hub = 170.0
        rig.new.HEAD_AT = 160.0  # type: ignore[misc]
        assert self.feed(rig) == (True, "")
        # 170 less load_undershoot is 150 mm of fast moves
        assert rig.moves(rig.unit.drive) == [75.0, 75.0, 75.0]


class TestVividFeedForeground:
    def feed(self, rig: VividRig) -> Any:
        """
        :param rig: the rig
        :return tuple: what the ViViD's foreground feed of lane2 returns
        """
        # lane1 has been pulled back by the job
        rig.old.tip = -65.0
        return rig.swap._vivid_feed_foreground(  # type: ignore[arg-type]
            rig.unit, rig.new, rig.extruder, never, gcmd=GCMD)

    def test_afcs_own_moves_from_the_hub_to_the_head(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.home_results = [(390.0, AFCMoveWarning.NONE)]
        assert self.feed(rig) == (True, "")
        assert rig.events == [
            ("unit.move_to_hub", "lane2", 75.0, 1.0, True, None),
            ("unit.load_then_home", "lane2", 400.0, AssistActive.DYNAMIC, "buffer"),
        ]
        assert rig.new.loaded_to_hub is True
        assert rig.logger.messages == []

    def test_a_lane_not_staged_goes_to_the_hub_first(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.new.loaded_to_hub = False
        rig.new.tip = -570.0
        rig.unit.home_results = [(395.0, AFCMoveWarning.NONE)]
        assert self.feed(rig) == (True, "")
        # dist_hub plus the hub's move, as AFC adds it when homing
        assert rig.events[0] == ("unit.move_to_hub", "lane2", 575.0, 1.0, True, SpeedMode.LONG)
        assert rig.events[1][0] == "unit.load_then_home"

    def test_without_homing_the_hub_move_is_not_added(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.afc.homing_enabled = False  # type: ignore[attr-defined]
        rig.new.loaded_to_hub = False
        rig.new.tip = -495.0
        assert self.feed(rig) == (True, "")
        assert rig.events[0] == ("unit.move_to_hub", "lane2", 500.0, 1.0, False, SpeedMode.LONG)

    def test_a_homing_error_on_the_way_to_the_hub(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.new.loaded_to_hub = False
        rig.unit.hub_results = [AFCMoveWarning.ERROR]
        assert self.feed(rig) == (
            False, "Homing error occurred when trying to move to hub sensor for lane2")
        assert rig.new.loaded_to_hub is False

    def test_a_homing_error_in_the_hub(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.hub_results = [AFCMoveWarning.ERROR]
        assert self.feed(rig) == (
            False, "Homing error occurred when trying to short move to hub sensor for lane2")

    def test_a_hub_that_never_triggers(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.vhub.forced_state = False
        assert self.feed(rig) == (False, "filament did not trigger hub sensor, CHECK "
                                         "FILAMENT PATH")
        assert len(rig.events) == 21

    def test_a_homing_error_toward_the_head(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.home_results = [(100.0, AFCMoveWarning.ERROR)]
        assert self.feed(rig) == (
            False, "Homing error occurred when trying to move to toolhead for lane2")

    def test_a_hub_that_uses_the_lanes_own_length(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.vhub.use_dist_hub = True  # type: ignore[attr-defined]
        rig.new.HEAD_AT = 500.0  # type: ignore[misc]
        assert self.feed(rig) == (True, "")
        assert rig.events[-1] == ("unit.load_then_home", "lane2", 500.0, AssistActive.DYNAMIC,
                                  "buffer")

    def test_a_load_that_stopped_short_backs_up_and_homes_again(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.home_results = [(200.0, AFCMoveWarning.WARN)]
        rig.new.move_to_results = [(True, -100.0, AFCMoveWarning.NONE),
                                   (True, 290.0, AFCMoveWarning.NONE)]
        assert self.feed(rig) == (True, "")
        assert rig.new.move_to_calls == [
            (-100.0, SpeedMode.SHORT, None, False),
            (400.0, SpeedMode.SHORT, "buffer", True),
        ]
        assert rig.logger.messages == [
            ("info", "Distance stopped short of commanded distance to toolhead, backing up "
                     "and retrying load.")]

    def test_a_long_homing_move_clears_its_own_warning(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.home_results = [(390.0, AFCMoveWarning.WARN)]
        rig.new.move_to_results = [(True, -100.0, AFCMoveWarning.NONE),
                                   (True, 100.0, AFCMoveWarning.WARN)]
        assert self.feed(rig) == (True, "")
        assert len(rig.new.move_to_calls) == 2

    def test_a_homing_error_in_the_slow_moves(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.home_results = [(200.0, AFCMoveWarning.NONE)]
        rig.new.move_to_results = [(True, -100.0, AFCMoveWarning.NONE),
                                   (True, 10.0, AFCMoveWarning.ERROR)]
        assert self.feed(rig) == (
            False, "Homing error occurred when trying to slow move to toolhead for lane2")

    def test_two_homing_attempts_that_do_not_reach_the_sensor(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.new.HEAD_AT = 5000.0  # type: ignore[misc]
        rig.unit.home_results = [(200.0, AFCMoveWarning.NONE)]
        assert self.feed(rig) == (
            False, "filament of lane2 failed to trigger pre extruder gear toolhead sensor, "
                   "CHECK FILAMENT PATH")
        assert len(rig.new.move_to_calls) == 4

    def test_a_short_warned_move_keeps_trying(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.unit.home_results = [(395.0, AFCMoveWarning.NONE)]
        rig.new.move_to_results = [(True, -100.0, AFCMoveWarning.NONE),
                                   (True, 40.0, AFCMoveWarning.WARN),
                                   (True, -100.0, AFCMoveWarning.NONE),
                                   (True, 40.0, AFCMoveWarning.WARN)]
        rig.new.HEAD_AT = 395.0 + 65.0 + 5.0  # type: ignore[misc]
        ok, reason = self.feed(rig)
        assert ok is False
        assert reason.startswith("filament of lane2 failed to trigger pre extruder gear")

    def test_without_homing_to_the_tool_short_moves_are_made(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.afc.home_to_tool = False  # type: ignore[attr-defined]
        rig.unit.home_results = [(370.0, AFCMoveWarning.NONE)]
        assert self.feed(rig) == (True, "")
        assert rig.new.move_to_calls == [(10.0, SpeedMode.SHORT, "buffer", False)] * 2
        assert rig.logger.messages == []

    def test_short_moves_give_up_after_tool_homing_distance(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.afc.homing_enabled = False  # type: ignore[attr-defined]
        rig.new.HEAD_AT = 5000.0  # type: ignore[misc]
        ok, _ = self.feed(rig)
        assert ok is False
        # tool_homing_distance (200) in short moves of 10
        assert len(rig.new.move_to_calls) == 20

    def test_without_homing_a_long_move_does_not_clear_a_warning(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.afc.homing_enabled = False  # type: ignore[attr-defined]
        rig.new.short_move_dis = 60.0
        rig.unit.home_results = [(390.0, AFCMoveWarning.WARN)]
        rig.new.move_to_results = [(True, 60.0, AFCMoveWarning.WARN)] * 3
        ok, _ = self.feed(rig)
        # The sensor was reached, but the warning stood until the attempts ran out
        assert ok is False
        assert len(rig.new.move_to_calls) == 3


class TestVividTimeBudget:
    def test_every_leg_at_its_limit_while_a_print_runs(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        # One cam turn: the release leaves the outgoing lane selected
        selector = chunks_seconds(800.0, 150.0, 150.0, 5.0)
        pull_back = (chunks_seconds(450.0, 120.0, 50.0, 75.0)
                     + chunks_seconds(400.0, 120.0, 50.0, 75.0)
                     + chunks_seconds(65.0, 50.0, 400.0, 65.0))
        feed = (chunks_seconds(625.0, 120.0, 50.0, 75.0)
                + chunks_seconds(75.0 * 21, 50.0, 400.0, 75.0)
                + chunks_seconds(380.0, 120.0, 50.0, 75.0)
                + chunks_seconds(270.0, 50.0, 400.0, 10.0))
        # The guard's repeats, each at most the longest chunk: 75 mm at 120 mm/s, 50 mm/s^2
        guard = 20 * chunk_seconds(75.0, 120.0, 50.0)
        # The hand-back's wait for the drive's last switch-off, one lead after its last move
        hand_back = 2.0 + 0.05 + 0.3 + 0.1
        assert rig.swap._vivid_time_budget(rig.unit) == pytest.approx(
            selector + pull_back + feed + guard + hand_back)

    def test_a_lanes_fine_cam_adjustment_is_counted(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        before = rig.swap._vivid_time_budget(rig.unit)
        rig.new.selector_cal_dis = -4.0
        assert rig.swap._vivid_time_budget(rig.unit) == pytest.approx(
            before + chunk_seconds(4.0, 50.0, 400.0))

    @pytest.mark.parametrize("lead", [0.0, 2.0])
    def test_the_budget_covers_the_moves_a_whole_job_really_makes(
            self, monkeypatch: Any, lead: float) -> None:
        rig = released(monkeypatch)
        toolhead = rig.afc.toolhead
        budget = rig.swap._vivid_time_budget(rig.unit)
        started = rig.reactor.now
        # A print keeps the toolhead's print time ahead of the MCU's by its buffer
        rig.reactor.on_pause = lambda: setattr(
            toolhead, "print_time", rig.reactor.now - 90.0 + lead)
        toolhead.print_time = NOW_PRINT_TIME + lead
        rig.reactor.run_callbacks()
        assert job(rig).phase == "ready"
        # Derived from the recorded moves: each one's lead, travel, settle and poll
        speeds = [(args[12], args[13]) for args in rig.lib.append_args]
        distances = [abs(event[2]) for event in rig.events if event[0] == "trapq_append"]
        from_moves = sum(2.0 + 0.05 + move_seconds(distance, max(speed, 1e-9), accel) + 0.4
                         for distance, (speed, accel) in zip(distances, speeds))
        # And the hand-back's wait for the drive's last switch-off, one lead after its move
        from_moves += 2.0 + 0.05 + 0.4
        took = rig.reactor.now - started
        assert took <= from_moves <= budget
        # While printing, most of a chunk's time is the wait for the toolhead's print time
        assert (took > len(distances) * 2.0) is (lead == 2.0)

    def test_a_leg_run_to_its_limit_makes_the_chunks_the_budget_counts(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.old.tip = 5000.0
        rig.swap._vivid_pull_back(rig.unit, rig.old, rig.extruder, never)  # type: ignore[arg-type]
        distance, speed, accel, chunk = rig.swap._vivid_legs(  # type: ignore[arg-type]
            rig.old, rig.extruder)["back"]
        assert len(rig.moves(rig.unit.drive)) == -(-distance // chunk)
        assert rig.swap._chunks_time(distance, speed, accel, chunk) == pytest.approx(
            6 * chunk_seconds(75.0, 120.0, 50.0))

    def test_the_longest_lane_counts(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        before = rig.swap._vivid_time_budget(rig.unit)
        rig.old.homing_overshoot = 150.0
        assert rig.swap._vivid_time_budget(rig.unit) > before

    def test_a_lane_without_a_hub_is_left_out(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        before = rig.swap._vivid_time_budget(rig.unit)
        rig.old.hub_obj = None
        rig.old.homing_overshoot = 5000.0
        assert rig.swap._vivid_time_budget(rig.unit) == pytest.approx(before)
        assert rig.new.homing_overshoot == 50.0

    def test_the_finish_waits_for_the_units_budget(self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        budget = rig.swap._vivid_time_budget(rig.unit)
        assert budget > 135.0
        assert rig.swap._job_budget(job(rig)) == pytest.approx(budget)


# The release of a ramming toolhead

class TestRetractBuffer:
    def test_a_buffer_already_at_its_trailing_switch(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        assert rig.swap._retract_buffer(rig.old, gcmd=GCMD) == ""  # type: ignore[arg-type]
        assert rig.events == [("lane.unsync_to_extruder", "lane1"),
                              ("lane.sync_to_extruder", "lane1", False)]

    def test_short_lane_moves_until_the_trailing_switch(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.old.trailing_readings = [False, False, True]
        assert rig.swap._retract_buffer(rig.old, gcmd=GCMD) == ""  # type: ignore[arg-type]
        back = ("lane.move_advanced", "lane1", -10.0, SpeedMode.SHORT)
        assert rig.events == [
            ("lane.unsync_to_extruder", "lane1"),
            ("delta.log_with_time", "TOOL_UNLOAD: Retracting Buffer, Try:1"), back,
            ("delta.log_with_time", "TOOL_UNLOAD: Retracting Buffer, Try:2"), back,
            ("lane.sync_to_extruder", "lane1", False),
        ]
        assert rig.reactor.pauses == [0.5, 0.5]

    def test_a_buffer_that_never_comes_back(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.old.trailing = False
        assert rig.swap._retract_buffer(rig.old, gcmd=GCMD) == (  # type: ignore[arg-type]
            "Buffer did not become compressed after 2 short moves.\nSetting and increasing "
            "'tool_max_unload_attempts' in AFC.cfg may improve unloading reliability")
        moves = [event for event in rig.events if event[0] == "lane.move_advanced"]
        assert len(moves) == 3
        assert ("lane.sync_to_extruder", "lane1", False) not in rig.events

    def test_no_attempts_configured_means_no_lane_move(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.old.trailing = False
        rig.old.tool_max_unload_attempts = None
        assert rig.swap._retract_buffer(rig.old, gcmd=GCMD) == ""  # type: ignore[arg-type]
        assert rig.events == [("lane.unsync_to_extruder", "lane1"),
                              ("lane.sync_to_extruder", "lane1", False)]


class TestReleaseOfARammingToolhead:
    def test_the_buffer_is_taken_back_before_the_extruder_retracts(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages == [RELEASE_LOG]
        names = rig.names()
        tip = names.index("afc.do_tool_cut_tip_form")
        assert rig.events[tip + 1:tip + 8] == [
            ("lane.unsync_to_extruder", "lane1"),
            ("lane.sync_to_extruder", "lane1", False),
            ("lane.assist_move.start", "lane1", 26.0, True, True),
            ("afc.move_e_pos", -60.0, 26.0, "Buffer Move", False),
            ("lane.assist_move.end", "lane1"),
            ("function.log_toolhead_pos", "Buffer move after "),
            ("delta.log_with_time", "Unloaded from toolhead"),
        ]
        assert rig.scripts() == ["PARK_EXTRUDER3", "M400"]
        assert job(rig).phase == "pull_back"

    def test_no_tool_stn_unload_means_no_extruder_retract(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.extruder.tool_stn_unload = 0
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        moves = [event for event in rig.events if event[0] == "afc.move_e_pos"]
        assert moves == [("afc.move_e_pos", -2, 26.0, "Quick Pull", False)]
        assert job(rig).phase == "pull_back"

    def test_a_buffer_that_never_comes_back_fails_the_release(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.old.trailing = False
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert job(rig).phase == "failed"
        assert [failure[0] for failure in rig.afc.error.lane_failures] == ["lane1"]
        assert rig.afc.error.lane_failures[0][1].startswith(
            "parked swap release failed: Buffer did not become compressed after 2 short "
            "moves.")
        assert rig.scripts() == []
        assert rig.reactor.callbacks == []


# Whole swaps of a ViViD head

class TestVividSwap:
    def test_docked_release_background_finish(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.swap.cmd_CHANGE_TOOL_PARKED(FakeGcmd(TOOL="2"))  # type: ignore[arg-type]
        assert rig.logger.messages == [RELEASE_LOG]
        rig.clear()

        rig.reactor.run_callbacks()
        assert rig.logger.messages == [READY_LOG]
        # The pull-back of lane1, the cam to lane2, the feed of lane2
        assert rig.old.tip == -120.0
        assert rig.new.tip == 400.0
        assert rig.unit.cam == 100.0
        assert (rig.old.status, rig.old.tool_loaded) == (AFCLaneState.NONE, False)
        assert (rig.new.status, rig.new.tool_loaded) == (AFCLaneState.LOADED, False)
        assert rig.extruder.lane_loaded is None
        assert rig.forbidden() == []
        allowed = {"trapq_append", "generate_steps", "trapq_finalize_moves",
                   "toolhead.note_mcu_movequeue_activity", "afc.save_vars", "motor_disable",
                   "motor_enable"}
        assert set(rig.names()) == allowed
        rig.clear()

        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(  # type: ignore[arg-type]
            FakeGcmd(TOOL="2", PURGE_LENGTH="0.0"))
        assert job(rig).result == "ok"
        assert rig.extruder.lane_loaded == "lane2"
        assert (rig.new.status, rig.new.tool_loaded) == (AFCLaneState.TOOLED, True)
        names = rig.names()
        # The lane is selected before it is synced, and the ramming toolhead's buffer
        # check follows the move to the nozzle
        assert names.index("lane.select_lane") < names.index("lane.sync_to_extruder")
        assert ("lane.move_advanced", "lane2", -10.0, SpeedMode.SHORT) in rig.events
        assert ("afc.do_poop_kick_wipe", "lane2", "extruder3", 0.0) in rig.events
        assert rig.heater_writes() == []

    def test_forward_pulls_back_parked_and_feeds_at_the_finish_with_afcs_moves(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch, {"feed_position": "forward"})
        rig.swap.cmd_CHANGE_TOOL_PARKED(FakeGcmd(TOOL="2"))  # type: ignore[arg-type]
        rig.clear()
        rig.reactor.run_callbacks()
        assert rig.logger.messages == [READY_LOG]
        assert rig.old.tip == -120.0
        assert rig.new.tip == -65.0
        assert rig.moves(rig.unit.selector) == []
        assert rig.forbidden() == []
        rig.clear()

        rig.unit.home_results = [(390.0, AFCMoveWarning.NONE)]
        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(  # type: ignore[arg-type]
            FakeGcmd(TOOL="2", PURGE_LENGTH="0.0"))
        assert job(rig).result == "ok"
        names = rig.names()
        assert names.index("gcode_move.move") < names.index("unit.move_to_hub")
        assert names.index("unit.load_then_home") < names.index("lane.sync_to_extruder")
        # No toolhead-free move was queued in the foreground
        assert "trapq_append" not in names
        assert rig.extruder.lane_loaded == "lane2"

    def test_a_failed_forward_feed_is_the_finishs_lane_error(self, monkeypatch: Any) -> None:
        rig = ready(monkeypatch, {"feed_position": "forward"})
        rig.vhub.forced_state = False
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert job(rig).result == "failed"
        assert job(rig).error == ("feed of lane2: filament did not trigger hub sensor, CHECK "
                                  "FILAMENT PATH")
        assert [failure[0] for failure in rig.afc.error.lane_failures] == ["lane2"]
        assert rig.extruder.lane_loaded is None


class TestVividFailureTable:
    def test_job_fails_mid_pull_back(self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        rig.old.tip = 2000.0
        rig.reactor.run_callbacks()
        assert job(rig).phase == "failed"
        assert job(rig).error.startswith("pull-back of lane1: lane1 did not clear its load "
                                         "sensor")
        assert rig.old.status == AFCLaneState.TOOL_UNLOADING
        assert rig.extruder.lane_loaded is None
        assert rig.afc.error.lane_failures == []
        assert rig.forbidden() == []
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert [(failure[0], failure[2]) for failure in rig.afc.error.lane_failures] == [
            ("lane1", True)]

    def test_job_fails_mid_feed(self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        rig.new.HEAD_AT = 5000.0  # type: ignore[misc]
        rig.reactor.run_callbacks()
        assert job(rig).phase == "failed"
        assert rig.new.status == AFCLaneState.TOOL_LOADING
        assert rig.extruder.lane_loaded is None
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert [(failure[0], failure[2]) for failure in rig.afc.error.lane_failures] == [
            ("lane2", True)]

    def test_another_heads_pick_switches_the_lane_off_mid_move(self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        drive = rig.unit.drive
        # AFC's own handler disables the lanes of the docked head (design 5.4), for a print
        # time inside the first chunk
        drive.after_move = switch_off_in_move(rig, drive, times=1)
        rig.reactor.run_callbacks()
        # The guard switched the motor on again, after the switch-off, did the cut chunk
        # again and the job ran to its end
        assert job(rig).phase == "ready"
        assert rig.old.raw_load_state is False
        assert rig.new.tip == 400.0
        line = [event for event in rig.events
                if event[0] in ("motor_enable", "motor_disable")
                and event[1] == DRIVE]
        assert [event[0] for event in line[:2]] == ["motor_disable", "motor_enable"]
        assert line[1][2] >= line[0][2]

    def test_a_lane_switched_off_again_and_again_fails_the_job(self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        rig.old.tip = 100000.0
        drive = rig.unit.drive
        drive.after_move = switch_off_in_move(rig, drive)
        rig.reactor.run_callbacks()
        assert job(rig).phase == "failed"
        assert job(rig).error == (f"pull-back of lane1: {DRIVE} was switched off 21 times "
                                  "during a background move")

    def test_print_paused_and_the_job_runs_to_its_end(self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        rig.print_stats.state = "paused"
        rig.reactor.run_callbacks()
        assert job(rig).phase == "ready"

    def test_print_cancelled_stops_at_the_next_chunk(self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        drive = rig.unit.drive
        drive.after_move = lambda: setattr(rig.print_stats, "state", "cancelled")
        rig.reactor.run_callbacks()
        assert (job(rig).phase, job(rig).error) == ("cancelled", "the print was cancelled")
        assert rig.moves(drive) == [-75.0]
        assert rig.extruder.lane_loaded is None
        assert rig.old.status == AFCLaneState.TOOL_UNLOADING

    def test_the_cancel_command_stops_at_the_next_chunk(self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        drive = rig.unit.drive
        drive.after_move = lambda: rig.swap.cmd_AFC_PARKED_SWAP_CANCEL(  # type: ignore[arg-type]
            FakeGcmd())
        rig.reactor.run_callbacks()
        assert job(rig).phase == "cancelled"
        assert rig.moves(drive) == [-75.0]

    def test_klipper_restart_mid_job(self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        drive = rig.unit.drive
        drive.after_move = lambda: rig.printer.send_event("klippy:disconnect")
        rig.reactor.run_callbacks()
        assert job(rig).error == "Klipper disconnected"
        assert rig.moves(drive) == [-75.0]
        assert rig.old.status == AFCLaneState.TOOL_UNLOADING

    def test_runout_of_the_lane_being_moved(self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        drive = rig.unit.drive
        drive.after_move = lambda: setattr(rig.old, "prep_state", False)
        rig.reactor.run_callbacks()
        assert job(rig).error == "runout: lane1 reports no filament"
        assert rig.moves(drive) == [-75.0]

    def test_emergency_stop(self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        drive = rig.unit.drive
        drive.after_move = lambda: setattr(rig.printer, "shutdown", True)
        rig.reactor.run_callbacks()
        assert job(rig).error == "the printer shut down"
        assert rig.moves(drive) == [-75.0]


class TestVividJobHandsOff:
    @pytest.mark.parametrize("feed_position", ["docked", "forward"])
    def test_no_toolhead_flush_dwell_or_wait_no_gcode_no_heater_write(
            self, monkeypatch: Any, feed_position: str) -> None:
        rig = released(monkeypatch, {"feed_position": feed_position})
        rig.unit.led_gcode = rig.gcode
        rig.reactor.run_callbacks()
        assert job(rig).phase == "ready"
        assert rig.forbidden() == []
        assert rig.scripts() == []
        assert rig.extruder.heater.writes == []
        assert rig.heaters.calls == []
        assert rig.afc.forbidden_calls == []
        assert [name for name in rig.names() if name.startswith(("lane.", "unit."))] == []
        # The toolhead was only told that an MCU has moves queued
        toolhead_events = {name for name in rig.names() if name.startswith("toolhead.")}
        assert toolhead_events == {"toolhead.note_mcu_movequeue_activity"}
        assert set(MoverToolhead.FORBIDDEN) == {
            "toolhead.flush_step_generation", "toolhead.dwell", "toolhead.wait_moves",
            "toolhead.get_last_move_time"}

    def test_a_failing_job_is_hands_off_too(self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        rig.old.tip = 2000.0
        rig.reactor.run_callbacks()
        assert job(rig).phase == "failed"
        assert rig.forbidden() == []
        assert rig.afc.error.lane_failures == []

    def test_no_heater_write_across_a_whole_swap(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.swap.cmd_CHANGE_TOOL_PARKED(FakeGcmd(TOOL="2"))  # type: ignore[arg-type]
        rig.reactor.run_callbacks()
        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(  # type: ignore[arg-type]
            FakeGcmd(TOOL="2", PURGE_LENGTH="0.0"))
        assert job(rig).result == "ok"
        assert rig.heater_writes() == []
        assert rig.extruder.heater.writes == []
        assert rig.heaters.calls == []
        assert rig.afc.forbidden_calls == []
        for script in rig.scripts():
            for command in ("M104", "M109", "SET_HEATER_TEMPERATURE"):
                assert command not in script.upper()


class TestKlipperCalcMoveTime:
    def test_the_helpers_port_matches_a_hand_made_trapezoid(self) -> None:
        # 30 mm at 20 mm/s and 100 mm/s^2: 0.2 s up, 0.2 s down, 26 mm at speed
        assert klipper_calc_move_time(30.0, 20.0, 100.0) == pytest.approx(
            (1.0, 0.2, 1.3, 20.0))
        assert klipper_calc_move_time(-10.0, 50.0, 0.0) == (-1.0, 0.0, 0.2, 50.0)
        assert move_seconds(30.0, 20.0, 100.0) == pytest.approx(1.7)


# Stage 3 and the far chunk on a ViViD head

class TestParkedStepperMoverQueueMoves:
    def test_several_steppers_get_the_same_start(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        mover = rig.swap.mover
        extruder = rig.extruder.toolhead_extruder.stepper
        # The drive's own last move ended later than now plus the lead
        mover.last_end[DRIVE] = 14.0
        start, end = mover.queue_moves([extruder, rig.unit.drive], 2.0, 5.0, 300.0)
        assert start == pytest.approx(14.05)
        assert end == pytest.approx(14.05 + move_seconds(2.0, 5.0, 300.0))
        appended = [event for event in rig.events if event[0] == "trapq_append"]
        assert appended == [("trapq_append", 14.05, 2.0), ("trapq_append", 14.05, 2.0)]
        generated = [event[1] for event in rig.events if event[0] == "generate_steps"]
        assert generated == ["extruder3", DRIVE]
        assert mover.last_end == {"extruder3": end, DRIVE: end}
        # Both steppers really got steps: each has its own kinematics, so the second is
        # not skipped as already flushed
        assert extruder.stepped == pytest.approx([2.0])
        assert rig.unit.drive.stepped == pytest.approx([2.0])
        assert mover.queues["extruder3"] != mover.queues[DRIVE]
        assert rig.old.tip == 397.0
        assert rig.forbidden() == []

    def test_two_units_moving_over_the_same_time_both_get_steps(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        mover = rig.swap.mover
        # A move of the drive, then a move of the selector that ends before the drive's
        first = mover.queue_move(rig.unit.drive, 30.0, 5.0, 300.0)
        second = mover.queue_move(rig.unit.selector, 2.0, 5.0, 300.0)
        assert second[1] < first[1]
        assert rig.unit.selector.stepped == pytest.approx([2.0])

    def test_one_stepper(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        start, end = rig.swap.mover.queue_moves([rig.unit.drive], -3.0, 5.0, 300.0)
        assert start == pytest.approx(10.3)
        assert end == pytest.approx(10.3 + move_seconds(3.0, 5.0, 300.0))
        assert rig.old.tip == 392.0


class TestParkedStepperMoverQueueAt:
    def test_the_move_is_put_at_the_given_start(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        drive = rig.unit.drive
        drive.enable.enabled = False
        end, enabled_now = rig.swap.mover._queue_at(rig.afc.toolhead, drive, 20.0, 3.0, 5.0,
                                                    300.0)
        assert end == pytest.approx(20.0 + move_seconds(3.0, 5.0, 300.0))
        assert enabled_now is True
        assert rig.events[0] == ("motor_enable", DRIVE, 19.9)
        assert rig.events[1] == ("trapq_append", 20.0, 3.0)
        assert drive.trapq == f"{DRIVE}_own_trapq"
        assert drive.positions == [(0.0, 0.0, 0.0), (12.5, 0.0, 0.0)]
        assert rig.swap.mover.last_end == {DRIVE: end}

    def test_the_steppers_own_queue_is_put_back_when_klipper_raises(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        drive = rig.unit.drive
        drive.generate_raises = RuntimeError("Internal error in stepcompress")
        with pytest.raises(RuntimeError):
            rig.swap.mover._queue_at(rig.afc.toolhead, drive, 20.0, 3.0, 5.0, 300.0)
        assert drive.trapq == f"{DRIVE}_own_trapq"
        assert drive.kinematics == f"{DRIVE}_own_sk"
        assert drive.positions[-1] == (12.5, 0.0, 0.0)
        assert rig.swap.mover.last_end == {}
        assert "toolhead.note_mcu_movequeue_activity" not in rig.names()

    def test_a_speed_of_zero_is_refused_before_anything_is_borrowed(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        drive = rig.unit.drive
        with pytest.raises(ValueError) as exc_info:
            rig.swap.mover._queue_at(rig.afc.toolhead, drive, 20.0, 3.0, 0.0, 300.0)
        assert str(exc_info.value) == (f"a move of {DRIVE} needs a speed and an acceleration "
                                       "above 0")
        assert rig.events == []
        assert drive.positions == []

    def test_an_acceleration_of_zero_is_refused_too(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        with pytest.raises(ValueError):
            rig.swap.mover._queue_at(rig.afc.toolhead, rig.unit.drive, 20.0, 3.0, 5.0, 0.0)
        assert rig.events == []


class TestFarChunk:
    def test_the_hubs_own_move_length_by_default(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        assert rig.swap._far_chunk(rig.extruder, rig.vhub) == 75.0  # type: ignore[arg-type]

    def test_the_configured_length(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch, {"far_chunk": 300})
        assert rig.swap._far_chunk(rig.extruder, rig.vhub) == 300.0  # type: ignore[arg-type]

    def test_an_extruder_that_is_not_listed_gets_the_hubs(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch, {"far_chunk": 300, "extruders": "extruder9"})
        assert rig.swap._far_chunk(rig.extruder, rig.vhub) == 75.0  # type: ignore[arg-type]

    def test_the_pull_backs_long_part_uses_it(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch, {"far_chunk_extruder3": 40})
        assert rig.swap._vivid_pull_back(  # type: ignore[arg-type]
            rig.unit, rig.old, rig.extruder, never) == (True, "")
        moves = rig.moves(rig.unit.drive)
        assert moves[:-1] == [-40.0] * 10
        # The move clear of the hub keeps the hub's own length
        assert moves[-1] == -65.0

    def test_the_feeds_long_part_uses_it(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch, {"far_chunk": 190})
        rig.old.tip = -65.0
        rig.unit.cam = 100.0
        assert rig.swap._vivid_feed(  # type: ignore[arg-type]
            rig.unit, rig.new, rig.extruder, never) == (True, "")
        # Past the hub in the hub's own moves, then 380 mm in two chunks of 190, then
        # short moves to the sensor
        moves = rig.moves(rig.unit.drive)
        assert moves[:3] == [75.0, 190.0, 190.0]
        assert set(moves[3:]) == {10.0}

    def test_a_lane_not_staged_uses_it_on_the_way_to_the_load_switch(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch, {"far_chunk": 200})
        rig.old.tip = -65.0
        rig.unit.cam = 100.0
        rig.new.loaded_to_hub = False
        rig.new.tip = -495.0
        assert rig.swap._vivid_feed(  # type: ignore[arg-type]
            rig.unit, rig.new, rig.extruder, never) == (True, "")
        assert rig.moves(rig.unit.drive)[0] == 200.0

    def test_longer_chunks_shorten_the_units_budget(self, monkeypatch: Any) -> None:
        short = make_vivid(monkeypatch)
        short_budget = short.swap._vivid_time_budget(short.unit)
        long = make_vivid(monkeypatch, {"far_chunk": 300})
        assert long.swap._vivid_time_budget(long.unit) < short_budget


# A ViViD lane fed to the head with no finish to follow

class TestVividCloseWithoutFinish:
    def test_a_stray_pick_pulls_the_fed_lane_back_behind_its_load_switch(
            self, monkeypatch: Any) -> None:
        rig = ready(monkeypatch)
        assert rig.vhub.state is True
        rig.pick(rig.extruder)
        assert job(rig).result == "cancelled"
        assert job(rig).error == ("extruder3 was picked up without CHANGE_TOOL_PARKED_FINISH, "
                                  "lane2 was pulled back to its unit")
        # Stock TOOL_LOAD loads only through a clear hub: it is again
        assert rig.vhub.state is False
        assert rig.new.raw_load_state is False
        assert (rig.new.status, rig.new.loaded_to_hub) == (AFCLaneState.LOADED, True)
        assert rig.extruder.lane_loaded is None
        # The pull-back ran in the pick, without the toolhead, and switched the drive off
        assert rig.forbidden() == []
        steps = [index for index, event in enumerate(rig.events)
                 if event[:2] == ("generate_steps", DRIVE)]
        offs = [index for index, event in enumerate(rig.events)
                if event[:2] == ("motor_disable", DRIVE)]
        assert offs[-1] > steps[-1]
        assert rig.events[-1] == ("afc.save_vars", {"extruder3": None},
                                  {"lane1": "None", "lane2": "Loaded"}, [])

    def test_the_cancel_command_pulls_it_back_in_the_background(self, monkeypatch: Any) -> None:
        rig = ready(monkeypatch)
        gcmd = FakeGcmd()
        rig.swap.cmd_AFC_PARKED_SWAP_CANCEL(gcmd)  # type: ignore[arg-type]
        assert gcmd.responses == ["Parked swap: stopping the job on extruder3"]
        assert job(rig).running is True
        rig.reactor.run_callbacks()
        assert job(rig).result == "cancelled"
        assert rig.vhub.state is False
        assert rig.forbidden() == []

    def test_a_too_cold_finish_leaves_the_lane_in_its_unit(self, monkeypatch: Any) -> None:
        rig = ready(monkeypatch)
        rig.extruder.heater._target = 0.0
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert job(rig).result == "failed"
        assert rig.vhub.state is False
        assert "lane2 was pulled back to its unit" in rig.afc.error.lane_failures[0][1]
        assert rig.heater_writes() == []

    def test_a_cancelled_print_stops_the_pull_back(self, monkeypatch: Any) -> None:
        rig = ready(monkeypatch)
        rig.swap.cmd_AFC_PARKED_SWAP_CANCEL(FakeGcmd())  # type: ignore[arg-type]
        drive = rig.unit.drive
        drive.after_move = lambda: rig.printer.send_event("pause_resume:cancel")
        rig.reactor.run_callbacks()
        assert job(rig).phase == "failed"
        assert job(rig).error == "lane2 could not be pulled back: the print was cancelled"
        assert len(rig.moves(drive)) == 1


# Stage 5: the tip formed on a docked ViViD head

# The whole attached ViViD swap (release, background job, finish with a 12 mm purge) as
# recorded from the module before stage 5: its events, every G-code line, unit call and
# private motor move among them, by the SHA-256 of their repr. There were 213; one was added
# since on purpose, the owner's call: the save of the lane written out of the head once it is
# docked, the 27th, ("afc.save_vars", {"extruder3": None}, {"lane1": "Tool Unloading",
# "lane2": "Loaded"}, []).
VIVID_ATTACHED_GOLDEN = (214, "acfe3c7bbda8a522a4c137ca649438e9ccb7fff65f4b90d2a2464fd16859a9d7")


class TestVividAttachedGolden:
    def test_the_whole_attached_swap(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.clear()
        rig.swap.release(rig.new, gcmd=GCMD)
        rig.reactor.run_callbacks()
        rig.swap.finish(rig.new, 12.0, gcmd=GCMD)
        digest = hashlib.sha256(repr(rig.events).encode()).hexdigest()
        assert (len(rig.events), digest) == VIVID_ATTACHED_GOLDEN
        assert rig.events[26] == ("afc.save_vars", {"extruder3": None},
                                  {"lane1": "Tool Unloading", "lane2": "Loaded"}, [])
        assert rig.logger.messages == [RELEASE_LOG, READY_LOG,
                                       ("info", "Parked swap finish - lane2 on extruder3")]


def docked_vivid(monkeypatch: Any, values: Any = None, ramming: bool = False) -> VividRig:
    """
    A ViViD rig whose extruder3 forms its tip docked: an `[AFC_form_tip]` and the start-up
    check run. The rig's ViViD head is a ramming one; without `ramming` it gets a sensor of
    its own.

    :param monkeypatch: pytest's monkeypatch
    :param values: more `[AFC_parked_swap]` options
    :param ramming: keep the ramming toolhead (tool_start: buffer)
    :return VividRig: the rig, its events cleared
    """
    options = {"tip_form": "docked"}
    options.update(values or {})
    rig = make_vivid(monkeypatch, options)
    if not ramming:
        rig.extruder.tool_start = None
    rig.printer._objects["AFC_form_tip"] = FakeTip(0.0)
    rig.swap._handle_ready()
    rig.clear()
    return rig


def pick_another_head(rig: VividRig, after: int) -> List[int]:
    """
    Have another head picked up once the reactor has paused `after` times, as the
    engine's next `T<n>` does after the release: the activate event with extruder3 docked.

    :param rig: the rig
    :param after: pauses before the pick
    :return list: one entry per pause seen
    """
    other = FakeExtruder(rig.events, "extruder9")
    rig.afc.tools["extruder9"] = other
    pauses: List[int] = []

    def hook() -> None:
        pauses.append(1)
        if len(pauses) == after:
            rig.afc.function.toolhead_extruder = "extruder9"
            rig.printer.send_event("extruder:activate_extruder")

    rig.reactor.on_pause = hook
    return pauses


# A docked ViViD release of lane1 for lane2: no docked pre-tip, the drive synced for the
# opening retract (AFC.py:2285) and unsynced before the dock
VIVID_DOCKED_RELEASE_EVENTS: List[Any] = [
    ("delta.set_start_time",),
    ("afc.save_pos",),
    ("afc.save_vars", {"extruder3": "lane1"}, {"lane1": "Tool Unloading", "lane2": "Loaded"}, []),
    ("afc._set_display_status", "retraction", True),
    ("function.check_absolute_mode", "CHANGE_TOOL_PARKED"),
    ("unit.lane_unloading", "lane1"),
    ("afc.move_e_pos", -2, 26.0, "Quick Pull", False),
    ("function.log_toolhead_pos", "TOOL_UNLOAD quick pull: "),
    ("lane.disable_buffer", "lane1"),
    ("lane.sync_to_extruder", "lane1"),
    ("lane.select_lane", "lane1"),
    ("gcode", "SET_VELOCITY_LIMIT ACCEL=5000.000"),
    ("toolhead.manual_move", [137.496667, 150.0, 5.5, 285.0], 200.0),
    ("toolhead.manual_move", [208.0, 150.0, 5.5, 285.0], 200.0),
    ("gcode", "SET_VELOCITY_LIMIT ACCEL=8000.000"),
    ("function.log_toolhead_pos", "Parked swap move to the dock: "),
    ("lane.unsync_to_extruder", "lane1"),
    ("gcode", "PARK_EXTRUDER3"),
    ("gcode", "M400"),
    ("function.handle_activate_extruder",),
    ("spool.set_active_spool", ""),
    ("afc.save_vars", {"extruder3": None}, {"lane1": "Tool Unloading", "lane2": "Loaded"}, []),
    ("afc._set_display_status", "retraction", False),
    ("delta.log_with_time", "Parked swap: head docked, background job starts"),
    ("register_callback",),
]
# The docked tip form with FakeTip's values, then tool_stn_unload 60
VIVID_TIP_MOVES: List[float] = [-16.1, -4.6, -2.3, 8.0, -8.0, 8.0, -8.0, 8.0, -8.0, 8.0, -8.0]


class TestVividGearFollower:
    def test_the_drive_is_the_stepper_moved_in_step(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        follower = rig.swap._unit_method(rig.unit, "parked_swap_gear_follower")
        assert follower is not None
        assert follower(rig.old) is rig.unit.drive


class TestVividDockedTipForm:
    def test_a_vivid_head_forms_its_tip_docked(self, monkeypatch: Any) -> None:
        rig = docked_vivid(monkeypatch)
        assert rig.swap.tip_form_status == {"extruder3": "docked"}
        rig.swap._handle_ready()
        assert rig.logger.messages == []

    def test_a_ramming_vivid_head_too(self, monkeypatch: Any) -> None:
        rig = docked_vivid(monkeypatch, ramming=True)
        assert rig.swap.tip_form_status == {"extruder3": "docked"}

    def test_the_release_without_a_docked_pre_tip(self, monkeypatch: Any) -> None:
        rig = docked_vivid(monkeypatch)
        rig.swap.release(rig.new, gcmd=GCMD)
        assert rig.events == VIVID_DOCKED_RELEASE_EVENTS
        assert job(rig).tip_form == "docked"
        assert rig.extruder.lane_loaded is None

    def test_in_a_print_the_tip_is_formed_at_once(self, monkeypatch: Any) -> None:
        # Held from the release, the next pick's switch-off of the drive is held back, so
        # the tip does not wait for that pick
        rig = docked_vivid(monkeypatch)
        rig.swap.release(rig.new, gcmd=GCMD)
        rig.clear()
        pauses = pick_another_head(rig, 3)
        rig.reactor.run_callbacks()
        assert job(rig).phase == "ready", rig.logger.messages
        assert 0.25 not in rig.reactor.pauses
        assert len(pauses) > 3
        # Every tip move and tool_stn_unload with the extruder and the drive in step
        assert rig.moves(rig.extruder.toolhead_extruder.stepper) == VIVID_TIP_MOVES + [-60.0]
        assert rig.moves(rig.unit.drive)[:12] == VIVID_TIP_MOVES + [-60.0]
        starts = [event[1] for event in rig.events if event[0] == "trapq_append"]
        assert starts[:24:2] == starts[1:24:2]
        assert rig.forbidden() == []

    def test_not_in_a_print_it_starts_at_once(self, monkeypatch: Any) -> None:
        rig = docked_vivid(monkeypatch)
        rig.afc.function.printing = False
        rig.print_stats.state = "standby"
        rig.swap.release(rig.new, gcmd=GCMD)
        assert job(rig).started_in_print is False
        rig.clear()
        rig.reactor.run_callbacks()
        assert job(rig).phase == "ready", rig.logger.messages
        assert 0.25 not in rig.reactor.pauses
        assert rig.moves(rig.unit.drive)[:12] == VIVID_TIP_MOVES + [-60.0]

    def test_a_tip_move_cut_by_a_later_pick_fails_the_job(self, monkeypatch: Any) -> None:
        rig = docked_vivid(monkeypatch)
        rig.swap.release(rig.new, gcmd=GCMD)
        rig.clear()
        pick_another_head(rig, 1)
        drive = rig.unit.drive
        drive.after_move = switch_off_in_move(rig, drive, times=1)
        rig.reactor.run_callbacks()
        assert job(rig).phase == "failed"
        assert job(rig).error == (f"{DRIVE} was switched off during the tip form on the docked "
                                  "head, the tip is not formed as it should be")
        assert (rig.old.status, rig.extruder.lane_loaded) == (AFCLaneState.TOOL_UNLOADING, None)

    def test_a_ramming_head_takes_its_buffer_back_with_the_drive_alone(
            self, monkeypatch: Any) -> None:
        rig = docked_vivid(monkeypatch, ramming=True)
        rig.swap.release(rig.new, gcmd=GCMD)
        rig.clear()
        pick_another_head(rig, 1)
        rig.old.trailing_readings = [False, False, True]
        rig.reactor.run_callbacks()
        assert job(rig).phase == "ready", rig.logger.messages
        extruder = rig.moves(rig.extruder.toolhead_extruder.stepper)
        assert extruder == VIVID_TIP_MOVES + [-60.0]
        # The drive's short moves alone, then tool_stn_unload in step
        assert rig.moves(rig.unit.drive)[:14] == VIVID_TIP_MOVES + [-10.0, -10.0, -60.0]
        assert rig.logger.messages[:2] == [
            ("info", "Parked swap: retracting the buffer of extruder3 on the docked head, try "
                     "1"),
            ("info", "Parked swap: retracting the buffer of extruder3 on the docked head, try "
                     "2")]

    def test_a_buffer_that_does_not_come_back_fails_at_the_attempt_limit(
            self, monkeypatch: Any) -> None:
        rig = docked_vivid(monkeypatch, ramming=True)
        rig.swap.release(rig.new, gcmd=GCMD)
        rig.clear()
        pick_another_head(rig, 1)
        rig.old.trailing = False
        rig.reactor.run_callbacks()
        assert job(rig).phase == "failed"
        assert job(rig).error == (
            "Buffer did not become compressed after 2 short moves on the docked head.\n"
            "Setting and increasing 'tool_max_unload_attempts' in AFC.cfg may improve unloading "
            "reliability")
        assert rig.moves(rig.unit.drive) == VIVID_TIP_MOVES + [-10.0, -10.0, -10.0]

    def test_a_drive_alone_move_cut_by_a_pick_is_made_again(self, monkeypatch: Any) -> None:
        rig = docked_vivid(monkeypatch, ramming=True)
        rig.swap.release(rig.new, gcmd=GCMD)
        rig.clear()
        pick_another_head(rig, 1)
        rig.old.trailing_readings = [False, False, True]
        drive = rig.unit.drive
        moved: List[int] = []

        def cut_the_first_lone_move() -> None:
            moved.append(1)
            if len(moved) == len(VIVID_TIP_MOVES) + 1:
                switch_off_in_move(rig, drive, times=1)()

        drive.after_move = cut_the_first_lone_move
        rig.reactor.run_callbacks()
        assert job(rig).phase == "ready", rig.logger.messages
        assert rig.moves(drive)[:14] == VIVID_TIP_MOVES + [-10.0, -10.0, -60.0]
        assert rig.logger.messages[0] == (
            "info", "Parked swap: retracting the buffer of extruder3 on the docked head, try 1")


class TestVividGearFeedIntoTheGears:
    def test_the_drive_feeds_in_step_with_the_extruder(self, monkeypatch: Any) -> None:
        rig = ready(monkeypatch, {"gear_feed_distance": 4.0})
        assert (job(rig).gear_fed, job(rig).engaged) == (4.0, False)
        assert rig.swap.get_status()["jobs"]["extruder3"]["gear_fed"] == 4.0

    def test_the_finish_moves_tool_stn_less_what_was_fed(self, monkeypatch: Any) -> None:
        rig = ready(monkeypatch, {"gear_feed_distance": 4.0})
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert job(rig).result == "ok"
        moves = [event for event in rig.events if event[0] == "afc.move_e_pos"]
        assert moves == [("afc.move_e_pos", 46.0, 25.0, "tool stn", False)]
        assert rig.heater_writes() == []


def backed_out_then_pulled_back(rig: VividRig) -> None:
    """
    The fed lane was backed out of the gears with the extruder and the drive in step, by
    the longer of the 4 mm in the gears and tool_stn_unload 60, plus short_move_dis 10,
    then pulled back behind its load switch.

    :param rig: a rig whose job fed lane2 4 mm into the gears
    """
    assert rig.moves(rig.extruder.toolhead_extruder.stepper) == [-70.0]
    drive = rig.moves(rig.unit.drive)
    assert drive[0] == -70.0
    assert sum(drive[1:]) < 0.0
    assert job(rig).gear_fed == 0.0
    assert rig.vhub.state is False
    assert rig.new.raw_load_state is False


class TestVividBackOutBeforeThePullBack:
    def test_a_pick_with_no_finish(self, monkeypatch: Any) -> None:
        rig = ready(monkeypatch, {"gear_feed_distance": 4.0})
        rig.pick(rig.extruder)
        assert job(rig).result == "cancelled"
        backed_out_then_pulled_back(rig)
        assert rig.forbidden() == []

    def test_the_finish_asked_for_another_lane(self, monkeypatch: Any) -> None:
        rig = ready(monkeypatch, {"gear_feed_distance": 4.0})
        rig.swap.finish(rig.old, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert job(rig).running is True
        rig.reactor.run_callbacks()
        assert job(rig).result == "cancelled"
        backed_out_then_pulled_back(rig)

    def test_a_failed_finish(self, monkeypatch: Any) -> None:
        rig = ready(monkeypatch, {"gear_feed_distance": 4.0})
        rig.extruder.heater._target = 0.0
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert job(rig).result == "failed"
        assert "lane2 was pulled back to its unit" in rig.afc.error.lane_failures[0][1]
        backed_out_then_pulled_back(rig)

    def test_the_cancel_command(self, monkeypatch: Any) -> None:
        rig = ready(monkeypatch, {"gear_feed_distance": 4.0})
        rig.swap.cmd_AFC_PARKED_SWAP_CANCEL(FakeGcmd())  # type: ignore[arg-type]
        rig.reactor.run_callbacks()
        assert job(rig).result == "cancelled"
        backed_out_then_pulled_back(rig)


class TestParkedStepperMoverWaitEnd:
    def test_until_the_mcus_print_time_has_passed_the_end(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        # Print time is 10 now; the end 0.35 s on
        rig.swap.mover.wait_end(NOW_PRINT_TIME + 0.35)
        assert rig.reactor.pauses == [MOVE_WAIT_POLL_S] * 4
        assert forbidden_events(rig) == []

    def test_a_move_already_over_is_not_waited_for(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.swap.mover.wait_end(NOW_PRINT_TIME)
        assert rig.reactor.pauses == []


# A job stopped during its feed into the gears: lane2 is past the ViViD's hub, its load
# switches, and 1 mm in the gears of the docked head

STOPPED_IN_GEARS = ("Parked swap on extruder3: parked swap cancelled in the background: "
                    "cancelled by AFC_PARKED_SWAP_CANCEL\nlane2 is fed past its hub, which "
                    "reads occupied, and is 1mm in the gears of extruder3, so a tool change "
                    "through that hub stops with AFC's hub error until it is back in its unit.")
BACKING_OUT = ("info", "Parked swap on extruder3: backing lane2 70mm out of the gears of "
                       "extruder3")
CLOSED_IN_GEARS = ("info", "Parked swap on extruder3 closed: it cancelled with lane2 fed past "
                           "its hub, lane2 was pulled back to its unit")


def stopped_in_the_gears(monkeypatch: Any, stop: Callable[[VividRig], None]) -> VividRig:
    """
    A docked ViViD job feeding lane2 4 mm into the gears of extruder3, stopped once the
    first 1 mm of the four moves has been stepped.

    :param monkeypatch: pytest's monkeypatch
    :param stop: what stops the job, given the rig
    :return VividRig: the rig, its job ended, records cleared
    """
    rig = released(monkeypatch, {"gear_feed_distance": 4.0})
    stepper = rig.extruder.toolhead_extruder.stepper
    stepped: List[int] = []

    def hook() -> None:
        stepped.append(1)
        if len(stepped) == 1:
            stop(rig)

    stepper.after_move = hook
    rig.reactor.run_callbacks()
    stepper.after_move = None
    assert job(rig).running is False
    assert job(rig).gear_fed == 1.0
    assert rig.vhub.state is True
    rig.clear()
    return rig


def cancel_command(rig: VividRig) -> None:
    """
    :param rig: the rig
    """
    rig.swap.cmd_AFC_PARKED_SWAP_CANCEL(FakeGcmd())  # type: ignore[arg-type]


def cancel_print(rig: VividRig) -> None:
    """
    :param rig: the rig
    """
    rig.printer.send_event("pause_resume:cancel")


def out_of_the_gears_and_back(rig: VividRig) -> None:
    """
    lane2 was backed out of the gears by the longer of the 1 mm in them and
    tool_stn_unload 60, plus short_move_dis 10, then pulled back behind its load switch.

    :param rig: the rig, its pull-back done
    """
    assert rig.moves(rig.extruder.toolhead_extruder.stepper) == [-70.0]
    drive = rig.moves(rig.unit.drive)
    assert drive[0] == -70.0
    assert sum(drive[1:]) < 0.0
    assert job(rig).gear_fed == 0.0
    assert rig.vhub.state is False
    assert rig.new.raw_load_state is False
    assert (rig.new.status, rig.extruder.lane_loaded) == (AFCLaneState.LOADED, None)
    assert rig.forbidden() == []
    assert rig.heater_writes() == []


class TestVividStoppedInTheGears:
    def test_the_finish_backs_it_out_and_pulls_it_back(self, monkeypatch: Any) -> None:
        rig = stopped_in_the_gears(monkeypatch, cancel_command)
        assert job(rig).phase == "cancelled"
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert job(rig).running is True
        assert rig.afc.error.lane_failures == []
        assert rig.logger.messages == [
            ("info", STOPPED_IN_GEARS + " The parked swap backs it out of the gears and pulls "
                                        "it back to its unit in the background, a pick of "
                                        "extruder3 waits for that, so the tool change for "
                                        "lane2 can load it."),
            ("info", "Parked swap on extruder3: it cancelled with lane2 fed past its hub, "
                     "pulling lane2 back to its unit")]
        rig.clear()
        rig.reactor.run_callbacks()
        assert rig.logger.messages == [BACKING_OUT, CLOSED_IN_GEARS]
        assert (job(rig).running, job(rig).phase) == (False, "cancelled")
        out_of_the_gears_and_back(rig)

    def test_a_pick_with_no_finish_backs_it_out_in_the_pick(self, monkeypatch: Any) -> None:
        rig = stopped_in_the_gears(monkeypatch, cancel_command)
        rig.pick(rig.extruder)
        assert rig.logger.messages == [
            ("info", STOPPED_IN_GEARS + " The parked swap backs it out of the gears and pulls "
                                        "it back to its unit now, so the tool change for "
                                        "lane2 can load it."),
            BACKING_OUT, CLOSED_IN_GEARS]
        assert job(rig).picked is True
        out_of_the_gears_and_back(rig)

    def test_after_a_cancelled_print_it_is_only_logged(self, monkeypatch: Any) -> None:
        rig = stopped_in_the_gears(monkeypatch, cancel_print)
        assert job(rig).print_cancelled is True
        rig.pick(rig.extruder)
        assert rig.logger.messages == [
            ("info", "Parked swap on extruder3: parked swap cancelled in the background: the "
                     "print was cancelled\nlane2 is fed past its hub, which reads occupied, and "
                     "is 1mm in the gears of extruder3, so a tool change through that hub "
                     "stops with AFC's hub error until it is back in its unit. To clear it, "
                     "retract it out of the gears with the extruder first, then pull it back "
                     "with LANE_MOVE for lane2 until the toolhead sensor and the hub read "
                     "clear, or run AFC_RESET and select lane2.")]
        assert rig.moves(rig.extruder.toolhead_extruder.stepper) == []
        assert job(rig).gear_fed == 1.0
        assert rig.vhub.state is True
        assert rig.heater_writes() == []



# The sensor stop in the MCU (interfaces section 12)

def armed(monkeypatch: Any, values: Any = None) -> VividRig:
    """
    A ViViD rig with AFC's MCU endstops, lane1 pulled back, the cam on lane2 and a job
    record for extruder3, records cleared.

    :param monkeypatch: pytest's monkeypatch
    :param values: `[AFC_parked_swap]` options
    :return VividRig: the rig
    """
    rig = make_vivid(monkeypatch, values)
    add_mcu_endstops(rig, monkeypatch)
    rig.swap.jobs["extruder3"] = ParkedSwapJob("extruder3", rig.extruder, rig.old, rig.new,
                                               "docked")
    rig.swap.jobs["extruder3"].active_lane = rig.new
    rig.unit.cam = 100.0
    rig.old.tip = -65.0
    rig.clear()
    return rig


def endstop_events(rig: VividRig) -> List[Any]:
    """
    :param rig: the rig
    :return list: every arm and disarm of an endstop
    """
    return [event for event in rig.events if event[0].startswith("endstop.")]


# lane2's load switch armed for 100 mm at 50 mm/s and 400 mm/s^2: from 10.3, the move's
# ramps 0.125 s each, its end at 12.425; the switch trips once the tip is past 0, 66 mm in
LOAD_START = ("endstop.home_start", "lane2_load", 10.3, 1.5e-05, 4, 0.0002, True)
LOAD_END = 12.425
LOAD_TRIP = 10.3 + 2.125 * 0.66


def load_move(rig: VividRig, should_stop: Callable[[], bool] = never) -> Any:
    """
    :param rig: an armed rig
    :param should_stop: the stop poll
    :return SensorMove: lane2 fed 100 mm toward its load switch, stopped in the MCU
    """
    return rig.swap.mover.sensor_move(rig.unit.drive, rig.endstops["lane2_load"], 100.0, 50.0,
                                      400.0, True, should_stop)


class TestMcuEndstopClass:
    def test_none_without_klippys_mcu_module(self, monkeypatch: Any) -> None:
        monkeypatch.delitem(sys.modules, "mcu", raising=False)
        assert mcu_endstop_class() is None

    def test_none_when_the_module_has_no_such_class(self, monkeypatch: Any) -> None:
        module = types.ModuleType("mcu")
        setattr(module, "MCU_endstop", "not a class")
        monkeypatch.setitem(sys.modules, "mcu", module)
        assert mcu_endstop_class() is None

    def test_klippys_class(self, monkeypatch: Any) -> None:
        install_mcu_module(monkeypatch)
        assert mcu_endstop_class() is FakeMcuEndstop


class TestParkedStepperMoverOffDuring:
    def test_on_for_the_whole_move(self, monkeypatch: Any) -> None:
        mover = make_vivid(monkeypatch).swap.mover
        mover.line_events[DRIVE] = [(1.0, False), (1.5, True), (3.0, False)]
        assert mover.off_during(DRIVE, 2.0, 3.0) is None
        # Nothing is forgotten
        assert mover.line_events[DRIVE] == [(1.0, False), (1.5, True), (3.0, False)]

    def test_off_at_its_start(self, monkeypatch: Any) -> None:
        mover = make_vivid(monkeypatch).swap.mover
        mover.line_events[DRIVE] = [(1.0, False)]
        assert mover.off_during(DRIVE, 2.0, 3.0) == 2.0

    def test_switched_off_inside_it(self, monkeypatch: Any) -> None:
        mover = make_vivid(monkeypatch).swap.mover
        mover.line_events[DRIVE] = [(2.5, True), (2.6, False)]
        assert mover.off_during(DRIVE, 2.0, 3.0) == 2.6

    def test_a_stepper_never_seen(self, monkeypatch: Any) -> None:
        mover = make_vivid(monkeypatch).swap.mover
        assert mover.off_during(DRIVE, 2.0, 3.0) is None


class TestParkedStepperMoverSensorMove:
    def test_the_mcu_stops_the_move_on_the_trip(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        mover = rig.swap.mover
        result = load_move(rig)
        assert endstop_events(rig) == [LOAD_START, ("endstop.home_wait", "lane2_load", LOAD_END)]
        assert result.trigger_time == pytest.approx(LOAD_TRIP)
        assert (result.moved, result.to_trip, result.overshoot) == pytest.approx(
            (66.0, 66.0, 0.0))
        assert (result.ended, result.error) == ("", "")
        assert rig.new.tip == pytest.approx(1.0)
        # Queued as one move, its planned end kept for the next move of the drive
        assert rig.lib.appended == [(10.3, 100.0)]
        assert mover.last_end[DRIVE] == pytest.approx(LOAD_END)
        assert mover.armed == set()
        # Settled after the trip, with the reactor alone
        assert rig.afc.toolhead.mcu.estimated_print_time(rig.reactor.now) >= LOAD_TRIP + 0.3
        assert rig.forbidden() == []

    def test_the_overshoot_past_the_trip(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.endstops["lane2_load"].overshoot = 2.0
        result = load_move(rig)
        assert (result.moved, result.to_trip, result.overshoot) == pytest.approx(
            (68.0, 66.0, 2.0))
        assert rig.new.tip == pytest.approx(3.0)

    def test_a_sensor_that_never_trips_ends_at_the_limit(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.endstops["lane2_load"].read = lambda: False
        result = load_move(rig)
        assert endstop_events(rig) == [LOAD_START, ("endstop.home_wait", "lane2_load", LOAD_END)]
        assert (result.trigger_time, result.ended, result.error) == (0.0, "", "")
        assert result.moved == pytest.approx(100.0)
        assert rig.new.tip == pytest.approx(35.0)
        assert rig.afc.toolhead.mcu.estimated_print_time(rig.reactor.now) >= LOAD_END + 0.3

    def test_a_stop_ends_it_at_the_next_report(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        polls: List[int] = []

        def stop() -> bool:
            polls.append(1)
            return len(polls) == 11

        result = load_move(rig, stop)
        # The eleventh poll is at 11.0, 32 mm into the move
        assert endstop_events(rig) == [LOAD_START, ("endstop.home_wait", "lane2_load", 11.0)]
        assert (result.ended, result.trigger_time) == ("stopped", 0.0)
        assert result.moved == pytest.approx(32.0)
        assert rig.new.tip == pytest.approx(-33.0)

    @pytest.mark.parametrize("off_after, moved, tip", [
        # Off 0.05 s ahead of the poll that sees it: the move ends at that poll, 14 mm in
        (0.05, 14.0, -51.0),
        # Off 0.05 s before that poll: counted to the switch-off, 11.76 mm in whole steps;
        # the steps after it moved no filament
        (-0.05, 11.76, -54.0),
    ])
    def test_a_motor_switched_off_under_it_ends_it(self, monkeypatch: Any, off_after: float,
                                                   moved: float, tip: float) -> None:
        rig = armed(monkeypatch)
        drive = rig.unit.drive
        pauses: List[int] = []

        def pick() -> None:
            pauses.append(1)
            if len(pauses) == 6:
                # AFC's handler of a pick switches the drive off, the poll at 10.6 sees it
                est = rig.afc.toolhead.mcu.estimated_print_time(rig.reactor.now)
                drive.enable.motor_disable(est + off_after)

        rig.reactor.on_pause = pick
        result = load_move(rig)
        assert result.ended == "off"
        assert result.off_at == pytest.approx(10.6 + off_after)
        assert endstop_events(rig) == [LOAD_START, ("endstop.home_wait", "lane2_load", 10.6)]
        assert result.moved == pytest.approx(moved, abs=0.011)
        assert rig.new.tip == pytest.approx(tip)

    def test_an_error_of_the_mcu_side_is_returned(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.endstops["lane2_load"].wait_raises = RuntimeError(
            "Communication timeout during homing")
        result = load_move(rig)
        assert result.error == "Communication timeout during homing"
        assert result.trigger_time == 0.0
        assert result.moved == pytest.approx(66.0)
        assert rig.swap.mover.armed == set()

    def test_an_endstop_that_cannot_be_armed_moves_nothing(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.endstops["lane2_load"].start_raises = RuntimeError("no trsync")
        result = load_move(rig)
        assert result.error == "the sensor could not be armed: no trsync"
        assert result.moved == 0.0
        assert endstop_events(rig) == [LOAD_START]
        assert rig.lib.appended == []

    def test_a_move_that_cannot_be_queued_is_disarmed_at_once(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.unit.drive.generate_raises = RuntimeError("Internal error in stepcompress")
        with pytest.raises(RuntimeError, match="Internal error in stepcompress"):
            load_move(rig)
        assert endstop_events(rig) == [LOAD_START, ("endstop.home_wait", "lane2_load", 10.0)]
        assert rig.swap.mover.armed == set()

    def test_a_stepper_on_an_armed_move_cannot_be_armed_again(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.swap.mover.armed.add(DRIVE)
        with pytest.raises(ValueError) as exc_info:
            load_move(rig)
        assert str(exc_info.value) == ("AFC_stepper Vivid_1_drive is already on a move armed on "
                                       "a sensor")
        assert endstop_events(rig) == []

    def test_no_other_move_is_queued_on_an_armed_stepper(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.swap.mover.armed.add(DRIVE)
        with pytest.raises(ValueError) as exc_info:
            rig.swap.mover.queue_move(rig.unit.drive, 10.0, 50.0, 400.0)
        assert str(exc_info.value) == ("a move of AFC_stepper Vivid_1_drive was queued while it "
                                       "is armed on a sensor")


class TestParkedStepperMoverWaitHandedBack:
    def test_until_every_planned_end_has_passed_and_settled(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        mover = rig.swap.mover
        mover.last_end = {DRIVE: 12.0, SELECTOR: 13.0}
        mover.wait_handed_back([rig.unit.drive, rig.unit.selector])
        est = rig.afc.toolhead.mcu.estimated_print_time(rig.reactor.now)
        assert 13.3 <= est < 13.3 + MOVE_WAIT_POLL_S + 1e-9


def hub_leg(rig: VividRig, arrived: Any = None, should_stop: Callable[[], bool] = never) -> Any:
    """
    :param rig: an armed rig
    :param arrived: the sensor poll, the hub by default
    :param should_stop: the stop poll
    :return tuple: lane2 moved toward the hub, as `_vivid_leg` returns it
    """
    if arrived is None:
        arrived = lambda: bool(rig.vhub.state)  # noqa: E731
    legs = rig.swap._vivid_legs(rig.new, rig.extruder)  # type: ignore[arg-type]
    return rig.swap._vivid_leg(rig.new, rig.extruder, legs,  # type: ignore[arg-type]
                               "hub", 1.0, should_stop, arrived)


HUB_TRIP_LOG = ("debug", "Parked swap: lane2 hub stopped in the MCU 66.00mm after its start, "
                         "0.00mm past the trip")


class TestSensorLeg:
    def test_the_move_to_the_hub_stops_on_the_lanes_load_switch(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        assert hub_leg(rig) == (pytest.approx(66.0), "")
        assert rig.vhub.state is True
        # One move_dis armed: 75 mm
        assert rig.lib.appended == [(10.3, 75.0)]
        assert job(rig).sensor_stops == {"lane2 hub": "mcu"}
        assert job(rig).extra_time == 0.0
        assert rig.logger.messages == [HUB_TRIP_LOG]

    def test_a_lane_further_back_is_armed_again_for_the_next_move(
            self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.new.tip = -100.0
        assert hub_leg(rig) == (pytest.approx(101.0), "")
        assert [event[1] for event in endstop_events(rig)] == ["lane2_load"] * 4
        assert [move[1] for move in rig.lib.appended] == [75.0, 75.0]
        assert rig.logger.messages == [
            ("debug", "Parked swap: lane2 hub stopped in the MCU 26.00mm after its start, "
                      "0.00mm past the trip")]

    def test_a_leg_already_at_its_sensor_is_not_moved(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.new.tip = 5.0
        assert hub_leg(rig) == (0.0, "")
        assert rig.events == []
        assert job(rig).sensor_stops == {}

    def test_a_sensor_that_never_trips_runs_the_whole_leg(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.swap.options["extruder3"]["sensor_stop"] = "mcu"
        rig.endstops["lane2_load"].read = lambda: False
        sensor = rig.swap._vivid_sensor(rig.new, rig.extruder, "stage")  # type: ignore[arg-type]
        rig.new.tip = -1000.0
        moved, reason = rig.swap._background_move(rig.unit.drive, 100.0, 50.0, 400.0, 10.0,
                                                  never, lambda: False, sensor)
        assert (moved, reason) == (pytest.approx(100.0), "")
        assert [move[1] for move in rig.lib.appended] == [100.0]
        assert job(rig).sensor_stops == {"lane2 stage": "mcu"}

    def test_a_stop_before_the_leg(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        assert hub_leg(rig, should_stop=lambda: True) == (0.0, "stopped")
        assert rig.events == []

    def test_a_stop_during_the_armed_move(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        polls: List[int] = []

        def stop() -> bool:
            polls.append(1)
            return len(polls) == 6

        moved, reason = hub_leg(rig, should_stop=stop)
        assert reason == "stopped"
        assert moved == pytest.approx(rig.new.tip + 65.0)
        assert job(rig).sensor_stops == {"lane2 hub": "mcu"}

    def test_a_drive_synced_to_an_extruder_moves_in_chunks(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.unit.drive_stepper_obj._synced_to_extruder = True
        assert hub_leg(rig) == (75.0, "")
        assert endstop_events(rig) == []
        assert job(rig).sensor_stops == {
            "lane2 hub": "chunks: Vivid_1_drive is synced to an extruder"}
        # Budgeted for the MCU, the leg's chunks are added to the job's budget
        assert job(rig).extra_time == pytest.approx(chunks_seconds(75.0 * 21, 50.0, 400.0,
                                                                   75.0))

    def test_an_endstop_whose_switch_already_reads_the_stop(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.endstops["lane2_load"].read = lambda: True
        sensor = rig.swap._vivid_sensor(rig.new, rig.extruder, "hub")  # type: ignore[arg-type]
        sensor.read = lambda: True
        moved, reason = rig.swap._background_move(rig.unit.drive, 75.0, 50.0, 400.0, 75.0,
                                                  never, lambda: bool(rig.vhub.state), sensor)
        assert (moved, reason) == (75.0, "")
        assert endstop_events(rig) == []
        assert job(rig).sensor_stops == {
            "lane2 hub": "chunks: its endstop's switch already reads the state the leg stops "
                         "on"}

    def test_a_communication_timeout_across_two_mcus_goes_on_in_chunks(
            self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.endstops["lane2_load"].wait_raises = RuntimeError(
            "Communication timeout during homing")
        rig.new.tip = -100.0
        moved, reason = hub_leg(rig)
        # 75 mm armed, then chunks of 75 from where it stopped to the switch
        assert reason == ""
        assert moved == pytest.approx(150.0)
        assert rig.new.tip == pytest.approx(50.0)
        assert [move[1] for move in rig.lib.appended] == [75.0, 75.0]
        assert job(rig).sensor_stops == {
            "lane2 hub": "chunks: two MCUs, Communication timeout during homing"}
        assert job(rig).extra_time == pytest.approx(chunks_seconds(75.0 * 21 - 75.0, 50.0,
                                                                   400.0, 75.0))
        assert rig.logger.messages == [
            ("info", "Parked swap: the stop in the MCU of lane2 hub ended with an error, the "
                     "rest of it runs in chunks: Communication timeout during homing")]

    def test_a_timeout_on_one_mcu_says_so_without_the_two(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.endstops["lane2_load"].mcu = rig.unit.drive.mcu
        rig.endstops["lane2_load"].wait_raises = RuntimeError(
            "Communication timeout during homing")
        hub_leg(rig)
        assert job(rig).sensor_stops == {
            "lane2 hub": "chunks: Communication timeout during homing"}

    def test_a_trip_the_host_does_not_read_goes_on_in_chunks(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        reads = [False, False]
        moved, reason = hub_leg(rig, arrived=lambda: reads.pop(0) if reads else True)
        assert (moved, reason) == (pytest.approx(66.0), "")
        assert job(rig).sensor_stops == {
            "lane2 hub": "chunks: the MCU stopped on the sensor and the host does not read it "
                         "there"}
        assert job(rig).extra_time == pytest.approx(chunks_seconds(75.0 * 21 - 66.0, 50.0,
                                                                   400.0, 75.0))

    def test_a_motor_switched_off_under_it_is_armed_again(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        drive = rig.unit.drive
        pauses: List[int] = []

        def pick() -> None:
            pauses.append(1)
            if len(pauses) == 6:
                est = rig.afc.toolhead.mcu.estimated_print_time(rig.reactor.now)
                drive.enable.motor_disable(est + 0.05)

        rig.reactor.on_pause = pick
        assert hub_leg(rig) == (pytest.approx(66.0), "")
        # Armed again after the cut move's planned end, the motor switched back on first
        starts = [event for event in endstop_events(rig) if event[0] == "endstop.home_start"]
        assert len(starts) == 2
        assert starts[1][2] >= 11.95
        assert rig.vhub.state is True

    def test_switched_off_too_often(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        monkeypatch.setattr(swap_module, "GUARD_RETRIES", 1)
        drive = rig.unit.drive

        def pick() -> None:
            est = rig.afc.toolhead.mcu.estimated_print_time(rig.reactor.now)
            if drive.enable.enabled:
                drive.enable.motor_disable(max(est, drive.enable.line or 0.0) + 0.05)

        rig.reactor.on_pause = pick
        moved, reason = hub_leg(rig)
        assert reason == ("AFC_stepper Vivid_1_drive was switched off 2 times during a "
                          "background move")


class TestVividSensor:
    def test_the_pull_back_stops_on_the_load_switch_clearing(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        sensor = rig.swap._vivid_sensor(rig.old, rig.extruder, "back")  # type: ignore[arg-type]
        assert (sensor.name, sensor.endstop, sensor.triggered, sensor.owner, sensor.refusal,
                sensor.span) == ("lane1 back", rig.endstops["lane1_load"], False,
                                 rig.unit.drive_stepper_obj, "", 0.0)
        assert sensor.job is job(rig)
        assert sensor.read() is False
        rig.old.tip = 5.0
        assert sensor.read() is True

    def test_a_lane_not_staged_stops_on_its_load_switch(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        sensor = rig.swap._vivid_sensor(rig.new, rig.extruder, "stage")  # type: ignore[arg-type]
        assert (sensor.endstop, sensor.triggered, sensor.span) == (
            rig.endstops["lane2_load"], True, 0.0)

    @pytest.mark.parametrize("leg", ["tube", "head"])
    def test_the_head_is_the_buffers_advance_switch(self, monkeypatch: Any, leg: str) -> None:
        rig = armed(monkeypatch)
        sensor = rig.swap._vivid_sensor(rig.new, rig.extruder, leg)  # type: ignore[arg-type]
        assert (sensor.endstop, sensor.triggered, sensor.refusal) == (
            rig.endstops["buffer_advance"], True, "")
        assert sensor.read() is False
        rig.new.tip = 400.0
        assert sensor.read() is True

    def test_the_virtual_hub_is_the_moving_lanes_load_switch(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        sensor = rig.swap._vivid_sensor(rig.new, rig.extruder, "hub")  # type: ignore[arg-type]
        assert (sensor.endstop, sensor.triggered, sensor.span, sensor.refusal) == (
            rig.endstops["lane2_load"], True, 75.0, "")
        assert sensor.read() is False

    def test_the_virtual_hubs_clear_is_left_to_the_host(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        sensor = rig.swap._vivid_sensor(rig.old, rig.extruder,  # type: ignore[arg-type]
                                        "hub_clear")
        assert (sensor.endstop, sensor.triggered, sensor.refusal) == (
            None, False, "the hub reads occupied from another lane's load switch")
        assert sensor.job is job(rig)
        assert sensor.read() is False

    @pytest.mark.parametrize("leg, triggered, span", [("hub", True, 75.0),
                                                       ("hub_clear", False, 0.0)])
    def test_a_hub_with_a_switch_of_its_own(self, monkeypatch: Any, leg: str, triggered: bool,
                                            span: float) -> None:
        rig = armed(monkeypatch)
        rig.vhub.switch_pin = "PA1"
        rig.vhub.forced_state = True
        hub = FakeMcuEndstop(rig, "hub", lambda: bool(rig.vhub.state), "Vivid_1_buffer")
        hub.add_stepper(rig.unit.drive)
        rig.unit.drive_stepper_obj._endstops["hub"] = (hub, "hub")
        sensor = rig.swap._vivid_sensor(rig.new, rig.extruder, leg)  # type: ignore[arg-type]
        assert (sensor.endstop, sensor.triggered, sensor.span, sensor.refusal) == (
            hub, triggered, span, "")
        assert sensor.read() is True

    def test_the_cam_stops_on_the_lanes_selector_switch(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        sensor = rig.swap._vivid_cam_sensor(rig.unit, rig.new)
        assert (sensor.name, sensor.endstop, sensor.triggered, sensor.owner, sensor.refusal) == (
            "lane2 cam", rig.endstops["lane2_selector"], True, rig.unit.selector_stepper_obj,
            "")
        assert sensor.read() is True
        rig.unit.cam = 0.0
        assert sensor.read() is False


class TestSensorRefusal:
    def test_an_extruder_without_a_parked_swap(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        other = FakeExtruder(rig.events, "extruder9")
        sensor = rig.swap._vivid_sensor(rig.new, other, "stage")  # type: ignore[arg-type]
        assert sensor.refusal == "its extruder has no parked swap"
        assert sensor.job is None

    def test_sensor_stop_chunks(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch, {"sensor_stop": "chunks"})
        sensor = rig.swap._vivid_sensor(rig.new, rig.extruder, "stage")  # type: ignore[arg-type]
        assert sensor.refusal == "sensor_stop is chunks"

    def test_a_sensor_that_is_not_an_mcu_endstop(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        install_mcu_module(monkeypatch)
        sensor = rig.swap._vivid_sensor(rig.new, rig.extruder, "stage")  # type: ignore[arg-type]
        assert sensor.refusal == "its sensor is not an MCU endstop"

    def test_an_endstop_that_stops_another_stepper_too(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.endstops["lane2_load"].add_stepper(rig.unit.selector)
        sensor = rig.swap._vivid_sensor(rig.new, rig.extruder, "stage")  # type: ignore[arg-type]
        assert sensor.refusal == "its endstop stops other steppers too"

    def test_an_endstop_of_another_stepper(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        load = rig.endstops["lane2_load"]
        load.steppers = [rig.unit.selector]
        sensor = rig.swap._vivid_sensor(rig.new, rig.extruder, "stage")  # type: ignore[arg-type]
        assert sensor.refusal == "its endstop stops other steppers too"

    def test_a_leg_with_no_job_keeps_no_record(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        del rig.swap.jobs["extruder3"]
        sensor = rig.swap._vivid_sensor(rig.new, rig.extruder, "hub")  # type: ignore[arg-type]
        assert sensor.job is None
        rig.unit.drive_stepper_obj._synced_to_extruder = True
        assert hub_leg(rig) == (75.0, "")


def armed_ready(monkeypatch: Any, values: Any = None) -> VividRig:
    """
    :param monkeypatch: pytest's monkeypatch
    :param values: `[AFC_parked_swap]` options
    :return VividRig: a rig with AFC's MCU endstops whose background job has run to ready,
        records cleared
    """
    rig = make_vivid(monkeypatch, values)
    add_mcu_endstops(rig, monkeypatch)
    rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
    rig.clear()
    rig.reactor.run_callbacks()
    assert job(rig).phase == "ready", rig.logger.messages
    return rig


IN_THE_MCU = {"lane1 back": "mcu", "lane2 cam": "mcu", "lane2 hub": "mcu", "lane2 tube": "mcu",
              "lane2 head": "mcu"}


class TestVividSwapInTheMcu:
    def test_every_sensor_leg_stops_in_the_mcu(self, monkeypatch: Any) -> None:
        rig = armed_ready(monkeypatch)
        assert job(rig).sensor_stops == IN_THE_MCU
        assert rig.swap.get_status()["sensor_stops"] == {"extruder3": IN_THE_MCU}
        assert rig.old.tip == pytest.approx(-65.0)
        assert rig.new.tip == pytest.approx(400.0)
        assert rig.logger.messages == [
            ("debug", "Parked swap: lane1 back stopped in the MCU 395.00mm after its start, "
                      "0.00mm past the trip"),
            ("debug", "Parked swap: lane2 cam stopped in the MCU 100.00mm after its start, "
                      "0.00mm past the trip"),
            HUB_TRIP_LOG,
            ("debug", "Parked swap: lane2 head stopped in the MCU 19.00mm after its start, "
                      "0.00mm past the trip"),
            READY_LOG]
        assert rig.forbidden() == []
        assert rig.heater_writes() == []

    def test_the_drive_and_the_cam_are_handed_back_after_their_planned_ends(
            self, monkeypatch: Any) -> None:
        rig = armed_ready(monkeypatch)
        mover = rig.swap.mover
        est = rig.afc.toolhead.mcu.estimated_print_time(rig.reactor.now)
        assert est >= mover.last_end[DRIVE] + MOVE_SETTLE
        assert est >= mover.last_end[SELECTOR] + MOVE_SETTLE

    def test_the_status_command_prints_how_each_leg_stopped(self, monkeypatch: Any) -> None:
        rig = armed_ready(monkeypatch)
        gcmd = FakeGcmd()
        rig.swap.cmd_AFC_PARKED_SWAP_STATUS(gcmd)  # type: ignore[arg-type]
        assert gcmd.responses == [
            "AFC_parked_swap enabled: True\n"
            "extruder3: phase=ready outgoing=lane1 incoming=lane2 result= "
            "feed_position=docked error=\n"
            "extruder3 sensor stops: lane1 back=mcu, lane2 cam=mcu, lane2 hub=mcu, "
            "lane2 tube=mcu, lane2 head=mcu"]

    def test_a_timeout_falls_back_to_chunks_and_the_job_still_ends_ready(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        add_mcu_endstops(rig, monkeypatch)
        rig.endstops["buffer_advance"].wait_raises = RuntimeError(
            "Communication timeout during homing")
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.reactor.run_callbacks()
        assert job(rig).phase == "ready", rig.logger.messages
        assert job(rig).sensor_stops["lane2 tube"] == (
            "chunks: two MCUs, Communication timeout during homing")
        assert job(rig).extra_time > 0.0
        assert rig.new.get_toolhead_pre_sensor_state() is True

    def test_the_finish_waits_on_the_jobs_current_budget(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        add_mcu_endstops(rig, monkeypatch)
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        base = rig.swap._job_budget(job(rig))
        job(rig).running = True
        started = rig.reactor.now

        def fall_back() -> None:
            # A leg falls back to chunks once the wait has begun
            job(rig).extra_time = 30.0

        rig.reactor.on_pause = fall_back
        rig.swap._wait_for_job(job(rig))
        assert job(rig).stop_reason == (f"the background job did not end within "
                                        f"{base + 30.0:.0f}s")
        assert rig.reactor.now >= started + base + 30.0

    def test_the_golden_with_chunks_is_todays(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch, {"sensor_stop": "chunks"})
        add_mcu_endstops(rig, monkeypatch)
        rig.clear()
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.reactor.run_callbacks()
        rig.swap.finish(rig.new, 12.0, gcmd=GCMD)  # type: ignore[arg-type]
        digest = hashlib.sha256(repr(rig.events).encode()).hexdigest()
        assert (len(rig.events), digest) == VIVID_ATTACHED_GOLDEN
        assert job(rig).sensor_stops == {name: "chunks: sensor_stop is chunks"
                                         for name in IN_THE_MCU}

    def test_the_golden_in_the_mcu(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        add_mcu_endstops(rig, monkeypatch)
        rig.clear()
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.reactor.run_callbacks()
        rig.swap.finish(rig.new, 12.0, gcmd=GCMD)  # type: ignore[arg-type]
        digest = hashlib.sha256(repr(rig.events).encode()).hexdigest()
        assert (len(rig.events), digest) == VIVID_MCU_GOLDEN
        assert job(rig).result == "ok"


# The whole attached ViViD swap with every sensor leg stopped in the MCU, as recorded from
# the module when the stop in the MCU was added: its 108 events by the SHA-256 of their repr
VIVID_MCU_GOLDEN = (108, "dc71e6d3db70789697b91f7d7bf487e877aff49d58f36cf1e213ff7a5893dd24")


class TestVividTimeBudgetInTheMcu:
    def test_each_leg_that_stops_in_the_mcu_is_one_armed_move(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        add_mcu_endstops(rig, monkeypatch)
        # The cam in one 800 mm move
        selector = chunk_seconds(800.0, 150.0, 150.0)
        # The load switch's clear in one move; the virtual hub's clear left to the host
        pull_back = (chunk_seconds(450.0, 120.0, 50.0)
                     + chunks_seconds(400.0, 120.0, 50.0, 75.0)
                     + chunks_seconds(65.0, 50.0, 400.0, 65.0))
        # The load switch in one move, the hub one move_dis a move, the head's sensor in one
        # move for each of the two legs
        feed = (chunk_seconds(625.0, 120.0, 50.0)
                + chunks_seconds(75.0 * 21, 50.0, 400.0, 75.0)
                + chunk_seconds(380.0, 120.0, 50.0)
                + chunk_seconds(270.0, 50.0, 400.0))
        # A repeat after a pick waits for the planned end of the move it repeats: the
        # longest is the load switch's 625 mm at 120 mm/s, 50 mm/s^2
        guard = 20 * chunk_seconds(625.0, 120.0, 50.0)
        hand_back = 2.0 + 0.05 + 0.3 + 0.1
        assert rig.swap._vivid_time_budget(rig.unit) == pytest.approx(
            selector + pull_back + feed + guard + hand_back)

    def test_a_lane_whose_cam_cannot_stop_in_the_mcu_keeps_the_chunks(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        add_mcu_endstops(rig, monkeypatch)
        before = rig.swap._vivid_time_budget(rig.unit)
        rig.new.endstops["selector"]["endstop"] = None
        after = rig.swap._vivid_time_budget(rig.unit)
        assert after - before == pytest.approx(chunks_seconds(800.0, 150.0, 150.0, 5.0)
                                               - chunk_seconds(800.0, 150.0, 150.0))


def docked_in_the_mcu(monkeypatch: Any, values: Any = None,
                      trailing_at: float = 360.0) -> VividRig:
    """
    A docked ViViD rig on a ramming toolhead with AFC's MCU endstops, released, another
    head picked at the first pause. The buffer's trailing switch closes once lane1's tip is
    back at `trailing_at` (372 after the tip form).

    :param monkeypatch: pytest's monkeypatch
    :param values: `[AFC_parked_swap]` options
    :param trailing_at: tip position of the trailing switch
    :return VividRig: the rig, its job not yet run, records cleared
    """
    rig = docked_vivid(monkeypatch, values, ramming=True)
    add_mcu_endstops(rig, monkeypatch)
    monkeypatch.setattr(rig.old, "get_trailing", lambda: rig.old.tip <= trailing_at)
    rig.endstops["buffer_trailing"].read = lambda: rig.old.tip <= trailing_at
    rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
    rig.clear()
    pick_another_head(rig, 1)
    return rig


BUFFER_LOG = ("info", "Parked swap: retracting the buffer of extruder3 on the docked head to "
                      "its trailing switch, up to 30mm")


class TestDockedBufferInTheMcu:
    def test_the_drive_alone_stops_on_the_trailing_switch(self, monkeypatch: Any) -> None:
        rig = docked_in_the_mcu(monkeypatch)
        rig.reactor.run_callbacks()
        assert job(rig).phase == "ready", rig.logger.messages
        # One move as long as the three short ones AFC may make, then tool_stn_unload
        assert rig.moves(rig.unit.drive)[:13] == VIVID_TIP_MOVES + [-30.0, -60.0]
        assert endstop_events(rig)[:2] == [
            ("endstop.home_start", "buffer_trailing", 16.2, 1.5e-05, 4, 0.0002, True),
            ("endstop.home_wait", "buffer_trailing", 16.925)]
        assert rig.logger.messages[:2] == [
            BUFFER_LOG,
            ("debug", "Parked swap: lane1 buffer stopped in the MCU 12.00mm after its start, "
                      "0.00mm past the trip")]
        assert job(rig).sensor_stops["lane1 buffer"] == "mcu"
        assert rig.old.tip == pytest.approx(-65.0)

    def test_a_buffer_that_does_not_come_back_within_that_length(self, monkeypatch: Any) -> None:
        rig = docked_in_the_mcu(monkeypatch, trailing_at=0.0)
        rig.reactor.run_callbacks()
        assert job(rig).phase == "failed"
        assert job(rig).error == (
            "Buffer did not become compressed after 2 short moves on the docked head.\n"
            "Setting and increasing 'tool_max_unload_attempts' in AFC.cfg may improve unloading "
            "reliability")
        assert rig.moves(rig.unit.drive) == VIVID_TIP_MOVES + [-30.0]
        assert rig.old.tip == pytest.approx(342.0)

    def test_a_buffer_already_back_is_not_moved(self, monkeypatch: Any) -> None:
        rig = docked_in_the_mcu(monkeypatch, trailing_at=400.0)
        rig.reactor.run_callbacks()
        assert job(rig).phase == "ready", rig.logger.messages
        assert rig.moves(rig.unit.drive)[:12] == VIVID_TIP_MOVES + [-60.0]
        assert BUFFER_LOG not in rig.logger.messages
        assert "lane1 buffer" not in job(rig).sensor_stops

    def test_an_endstop_that_cannot_be_armed_leaves_it_to_the_short_moves(
            self, monkeypatch: Any) -> None:
        rig = docked_in_the_mcu(monkeypatch)
        rig.endstops["buffer_trailing"].start_raises = RuntimeError("no trsync")
        rig.reactor.run_callbacks()
        assert job(rig).phase == "ready", rig.logger.messages
        assert rig.moves(rig.unit.drive)[:14] == VIVID_TIP_MOVES + [-10.0, -10.0, -60.0]
        assert job(rig).sensor_stops["lane1 buffer"] == (
            "chunks: two MCUs, the sensor could not be armed: no trsync")
        assert rig.logger.messages[:4] == [
            BUFFER_LOG,
            ("info", "Parked swap: the stop in the MCU of lane1 buffer ended with an error, the "
                     "rest of it runs in chunks: the sensor could not be armed: no trsync"),
            ("info", "Parked swap: retracting the buffer of extruder3 on the docked head, try "
                     "1"),
            ("info", "Parked swap: retracting the buffer of extruder3 on the docked head, try "
                     "2")]

    def test_a_timeout_after_part_of_it_counts_the_short_moves_made(
            self, monkeypatch: Any) -> None:
        rig = docked_in_the_mcu(monkeypatch, trailing_at=355.0)
        # The MCU sees its switch 10 mm in, the host only 7 mm later
        rig.endstops["buffer_trailing"].read = lambda: rig.old.tip <= 362.0
        rig.endstops["buffer_trailing"].wait_raises = RuntimeError(
            "Communication timeout during homing")
        rig.reactor.run_callbacks()
        # The 10 mm made in the MCU count as the first of the three short moves AFC may make
        assert job(rig).phase == "ready", rig.logger.messages
        assert rig.moves(rig.unit.drive)[:14] == VIVID_TIP_MOVES + [-30.0, -10.0, -60.0]
        assert rig.logger.messages[1:3] == [
            ("info", "Parked swap: the stop in the MCU of lane1 buffer ended with an error, the "
                     "rest of it runs in chunks: Communication timeout during homing"),
            ("info", "Parked swap: retracting the buffer of extruder3 on the docked head, try "
                     "2")]
        assert job(rig).sensor_stops["lane1 buffer"] == (
            "chunks: two MCUs, Communication timeout during homing")

    def test_a_stop_while_it_moves(self, monkeypatch: Any) -> None:
        rig = docked_in_the_mcu(monkeypatch, trailing_at=0.0)
        trailing = rig.endstops["buffer_trailing"]
        other_head = rig.reactor.on_pause

        def cancel() -> None:
            if other_head is not None:
                other_head()
            if trailing.stepper is not None:
                rig.swap.cmd_AFC_PARKED_SWAP_CANCEL(FakeGcmd())  # type: ignore[arg-type]

        rig.reactor.on_pause = cancel
        rig.reactor.run_callbacks()
        assert job(rig).phase == "cancelled"
        assert job(rig).error == "cancelled by AFC_PARKED_SWAP_CANCEL"

    def test_sensor_stop_chunks_keeps_the_short_moves(self, monkeypatch: Any) -> None:
        rig = docked_in_the_mcu(monkeypatch, {"sensor_stop": "chunks"})
        rig.reactor.run_callbacks()
        assert job(rig).phase == "ready", rig.logger.messages
        assert rig.moves(rig.unit.drive)[:14] == VIVID_TIP_MOVES + [-10.0, -10.0, -60.0]
        assert job(rig).sensor_stops["lane1 buffer"] == "chunks: sensor_stop is chunks"

    def test_no_attempts_no_move(self, monkeypatch: Any) -> None:
        rig = docked_in_the_mcu(monkeypatch, trailing_at=0.0)
        rig.old.tool_max_unload_attempts = 0
        rig.reactor.run_callbacks()
        assert job(rig).phase == "ready", rig.logger.messages
        assert rig.moves(rig.unit.drive)[:12] == VIVID_TIP_MOVES + [-60.0]
        assert "lane1 buffer" not in job(rig).sensor_stops


# Review findings 1, 2 and 6: AFC's own homing of the ViViD, the docked tip's wait, the hand-back

class TestArmedInAnyPrintState:
    @pytest.mark.parametrize("state", ["paused", "standby", "printing"])
    def test_the_leg_stops_in_the_mcu_whatever_the_print_does(self, monkeypatch: Any,
                                                              state: str) -> None:
        # AFC's own homing of a held stepper waits for the job instead (`_foreign_move`)
        rig = armed(monkeypatch)
        rig.print_stats.state = state
        assert hub_leg(rig) == (pytest.approx(66.0), "")
        assert job(rig).sensor_stops == {"lane2 hub": "mcu"}
        assert job(rig).extra_time == 0.0


class TestVividFeedingTwoHeads:
    def test_a_vivid_whose_lanes_feed_two_heads_is_refused(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.old.extruder_obj = FakeExtruder(rig.events, "extruder1")
        assert rig.swap._vivid_refusal(rig.unit, rig.new, rig.extruder) == (
            "Vivid_1 feeds more than one head (extruder1, extruder3), and AFC's pick of one of "
            "them selects and homes it for that head's lane")

    def test_the_start_up_check_warns(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.old.extruder_obj = FakeExtruder(rig.events, "extruder1")
        rig.swap._handle_ready()
        assert ("warning", "AFC_parked_swap: Vivid_1 feeds more than one head (extruder1, "
                           "extruder3), and AFC's pick of one of them selects and homes it for "
                           "that head's lane. No parked swap runs on its lanes.") \
            in rig.logger.messages

    def test_a_vivid_feeding_one_head_is_not_warned_about(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.swap._handle_ready()
        assert [message for message in rig.logger.messages if "Vivid_1" in message[1]] == []
        assert rig.swap._vivid_heads_refusal(rig.unit) == ""


class TestDockedBufferHandedBackOnAnError:
    def test_an_error_after_the_armed_move_waits_for_its_planned_end(
            self, monkeypatch: Any) -> None:
        rig = docked_in_the_mcu(monkeypatch)
        trailing = rig.old.get_trailing
        reads: List[int] = []

        def read() -> bool:
            reads.append(1)
            if len(reads) == 3:
                raise RuntimeError("sensor gone")
            return trailing()

        monkeypatch.setattr(rig.old, "get_trailing", read)
        rig.reactor.run_callbacks()
        assert job(rig).phase == "failed"
        assert job(rig).error == "unexpected error: sensor gone"
        mover = rig.swap.mover
        est = rig.afc.toolhead.mcu.estimated_print_time(rig.reactor.now)
        assert est >= mover.last_end[DRIVE] + MOVE_SETTLE


# The guard against a foreign move of a held stepper (interfaces section 13)

def at_pause(rig: VividRig, number: int, action: Callable[[], None]) -> None:
    """
    Run an action at one pause of the job, as AFC or Klipper code in another greenlet would
    while the job waits for a move.

    :param rig: the rig
    :param number: which pause, from 1
    :param action: what to run
    """
    pauses: List[int] = []

    def hook() -> None:
        pauses.append(1)
        if len(pauses) == number:
            action()

    rig.reactor.on_pause = hook


def wrapped(rig: VividRig) -> Dict[str, List[str]]:
    """
    :param rig: a ViViD rig
    :return dict: the methods replaced on each of the ViViD's stepper objects now
    """
    targets = {"drive": rig.unit.drive, "selector": rig.unit.selector,
               "drive_obj": rig.unit.drive_stepper_obj,
               "selector_obj": rig.unit.selector_stepper_obj}
    return {name: sorted(attribute for attribute in ("set_trapq", "do_homing_move", "do_enable")
                         if attribute in vars(target))
            for name, target in targets.items()}


HELD_WRAPS = {"drive": ["set_trapq"], "selector": ["set_trapq"],
              "drive_obj": ["do_enable", "do_homing_move"],
              "selector_obj": ["do_enable", "do_homing_move"]}
NOT_WRAPPED: Dict[str, List[str]] = {"drive": [], "selector": [], "drive_obj": [],
                                     "selector_obj": []}
DRIVE_MOVED = "a move of AFC_stepper Vivid_1_drive while the parked swap held it"


def foreign_log(cause: str) -> Any:
    """
    :param cause: the job's stop cause
    :return tuple: the log line of a foreign move of the ViViD's steppers
    """
    return ("info", f"Parked swap on extruder3: {cause}. It goes on once the job's moves of "
                    "AFC_stepper Vivid_1_drive, AFC_stepper Vivid_1_selector have ended.")


def failed_log(cause: str) -> Any:
    """
    :param cause: the job's stop cause
    :return tuple: the log line of the job's failure
    """
    return ("error", "Parked swap on extruder3 failed in the background, the print goes on "
                     f"until the tool change for lane2: {cause}")


class TestHeldWindow:
    def test_the_vivids_steppers_are_wrapped_while_the_job_moves_them(
            self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        seen: List[Any] = []
        at_pause(rig, 3, lambda: seen.append(wrapped(rig)))
        rig.reactor.run_callbacks()
        assert seen == [HELD_WRAPS]
        assert job(rig).phase == "ready"
        # The mover's own queue swaps did not count
        assert rig.logger.messages == [READY_LOG]
        assert wrapped(rig) == NOT_WRAPPED
        assert (job(rig).held, job(rig).wraps, rig.swap.mover.claimed) == ({}, [], {})

    @pytest.mark.parametrize("how", ["cancel", "error", "failure"])
    def test_the_wraps_go_however_the_job_ends(self, monkeypatch: Any, how: str) -> None:
        rig = released(monkeypatch)
        if how == "cancel":
            at_pause(rig, 3, lambda: rig.swap.cmd_AFC_PARKED_SWAP_CANCEL(
                FakeGcmd()))  # type: ignore[arg-type]
        elif how == "error":
            at_pause(rig, 3, lambda: setattr(rig.unit.drive, "generate_raises",
                                             RuntimeError("Internal error in stepcompress")))
        else:
            rig.unit.drive.on_move = None
        rig.reactor.run_callbacks()
        assert job(rig).phase in ("cancelled", "failed")
        assert wrapped(rig) == NOT_WRAPPED
        assert (job(rig).held, job(rig).wraps, rig.swap.mover.claimed) == ({}, [], {})

    def test_harmless_calls_do_not_count(self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        drive = rig.unit.drive

        def harmless() -> None:
            # The same queue again, as set_stepper_kinematics does (stepper.py:189)
            drive.set_trapq(drive.get_trapq())
            # No queue, as an unsync does (extruder.py:316)
            previous = drive.set_trapq(None)
            drive.trapq = previous
            # AFC's unsync of a lane that is not synced sets no queue (AFC_stepper.py:325)
            rig.unit.drive_stepper_obj.unsync_to_extruder(gcmd=GCMD)

        at_pause(rig, 3, harmless)
        rig.reactor.run_callbacks()
        assert job(rig).phase == "ready"
        assert rig.logger.messages == [READY_LOG]

    def test_a_stepper_held_once_is_wrapped_once(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        record = ParkedSwapJob("extruder3", rig.extruder, rig.old, rig.new, "docked")
        rig.swap._hold(record, [rig.unit.drive])
        rig.swap._hold(record, [rig.unit.drive])
        # set_trapq, the enable line's two writes, do_homing_move and do_enable
        assert len(record.wraps) == 5
        rig.swap._release_holds(record)
        assert wrapped(rig) == NOT_WRAPPED

    def test_nothing_more_is_held_once_a_foreign_move_has_claimed_the_job(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        record = ParkedSwapJob("extruder3", rig.extruder, rig.old, rig.new, "docked")
        record.foreign = DRIVE_MOVED
        rig.swap._hold(record, [rig.unit.drive])
        assert (record.held, record.wraps) == ({}, [])

    def test_no_job_no_hold(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.swap._hold(None, [rig.unit.drive])
        assert wrapped(rig) == NOT_WRAPPED


class TestForeignMoveOfAHeldStepper:
    @pytest.mark.parametrize("trapq", ["force_move_trapq", "extruder3_trapq"])
    def test_a_new_queue_stops_the_job_and_waits_for_its_moves(self, monkeypatch: Any,
                                                              trapq: str) -> None:
        # FORCE_MOVE (force_move.py:81) or a sync to an extruder (extruder.py:324)
        rig = released(monkeypatch)
        drive = rig.unit.drive
        mover = rig.swap.mover
        seen: List[Any] = []

        def foreign() -> None:
            previous = drive.set_trapq(trapq)
            est = rig.afc.toolhead.mcu.estimated_print_time(rig.reactor.now)
            seen.append((drive.trapq, est >= mover.last_end[DRIVE] + MOVE_SETTLE,
                         wrapped(rig), dict(mover.claimed)))
            drive.set_trapq(previous)

        at_pause(rig, 3, foreign)
        rig.reactor.run_callbacks()
        assert seen == [(trapq, True, NOT_WRAPPED,
                         {DRIVE: DRIVE_MOVED, SELECTOR: DRIVE_MOVED})]
        assert (job(rig).phase, job(rig).error) == ("failed", DRIVE_MOVED)
        assert rig.logger.messages == [foreign_log(DRIVE_MOVED), failed_log(DRIVE_MOVED)]
        assert mover.claimed == {}

    def test_a_claimed_stepper_gets_no_more_moves_or_enable_writes(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        mover = rig.swap.mover
        mover.claimed[DRIVE] = DRIVE_MOVED
        with pytest.raises(ForeignMove, match=DRIVE_MOVED):
            mover.queue_move(rig.unit.drive, 10.0, 50.0, 400.0)
        with pytest.raises(ForeignMove, match=DRIVE_MOVED):
            mover.sensor_move(rig.unit.drive, None, 10.0, 50.0, 400.0, True, never)
        mover.disable_motor(rig.unit.drive)
        assert rig.events == []

    def test_a_move_still_armed_at_the_bound_is_never_let_through(
            self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        mover = rig.swap.mover
        drive = rig.unit.drive
        seen: List[Any] = []

        def foreign() -> None:
            # An armed move that never ends, as a stuck job's would
            mover.armed.add(DRIVE)
            start = rig.reactor.now
            try:
                drive.set_trapq("force_move_trapq")
            except Exception as e:
                seen.append((str(e), rig.reactor.now - start >= STOP_WAIT_S, drive.trapq))
            mover.armed.discard(DRIVE)

        at_pause(rig, 3, foreign)
        rig.reactor.run_callbacks()
        refusal = ("a move of AFC_stepper Vivid_1_drive, AFC_stepper Vivid_1_selector is still "
                   "armed on a sensor 10s past its planned end, so the move that would arm it "
                   "again is refused")
        assert seen == [(refusal, True, "AFC_stepper Vivid_1_drive_own_trapq")]
        assert ("error", f"Parked swap: {refusal}") in rig.logger.messages
        assert job(rig).error == DRIVE_MOVED

    def test_a_planned_end_that_keeps_moving_is_waited_for_up_to_the_bound(
            self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        mover = rig.swap.mover
        drive = rig.unit.drive
        clock = rig.afc.toolhead.mcu
        seen: List[float] = []
        moving: List[bool] = [False]

        def later() -> None:
            # Something keeps scheduling the line further ahead while the foreign call waits
            if moving[0]:
                mover.line_time[DRIVE] = clock.estimated_print_time(rig.reactor.now) + 5.0

        def foreign() -> None:
            moving[0] = True
            rig.reactor.on_pause = later
            start = rig.reactor.now
            previous = drive.set_trapq("force_move_trapq")
            moving[0] = False
            seen.append(rig.reactor.now - start)
            drive.set_trapq(previous)

        at_pause(rig, 3, foreign)
        rig.reactor.run_callbacks()
        assert seen[0] >= STOP_WAIT_S
        assert ("error", "Parked swap: the moves of AFC_stepper Vivid_1_drive, AFC_stepper "
                         "Vivid_1_selector did not end within 10s of their planned ends, the "
                         "foreign move goes on") in rig.logger.messages

    def test_a_wrap_someone_replaced_is_left_with_a_warning(self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        theirs = rig.unit.drive.set_trapq
        at_pause(rig, 3, lambda: setattr(rig.unit.drive, "set_trapq", theirs))
        rig.reactor.run_callbacks()
        assert vars(rig.unit.drive)["set_trapq"] is theirs
        assert ("warning", "AFC_parked_swap: set_trapq of AFC_stepper Vivid_1_drive was "
                           "replaced while the parked swap held it, it is left as it is") \
            in rig.logger.messages


class TestForeignHomingDuringAnArmedMove:
    def test_the_job_disarms_and_hands_back_before_afcs_homing_runs(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch, green=True)
        add_mcu_endstops(rig, monkeypatch)
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.clear()
        seen: List[Any] = []

        def prep(eventtime: float) -> None:
            # A spool put into lane1 while the pull-back is armed: AFC's prep homes the cam
            # (AFC_vivid.py:244, 209)
            rig.reactor.pause(rig.reactor.now + 1.0)
            seen.append(set(rig.swap.mover.armed))
            seen.append(rig.unit.selector_stepper_obj.do_homing_move(10.0, 50.0, 400.0,
                                                                    "lane1_selector"))
            est = rig.afc.toolhead.mcu.estimated_print_time(rig.reactor.now)
            seen.append(est >= rig.swap.mover.last_end[DRIVE] + MOVE_SETTLE)

        rig.reactor.register_callback(prep)
        rig.reactor.run_callbacks()
        homing = "a homing move of Vivid_1_selector while the parked swap held it"
        assert seen == [{DRIVE}, (True, 10.0), True]
        # The job ended its armed move at its next poll, AFC's homing ran after
        assert [event for event in rig.events if event[0].startswith(("endstop", "afc_stepper"))] \
            == [("endstop.home_start", "lane1_load", 10.3, 1.5e-05, 4, 8.3333e-05, False),
                ("endstop.home_wait", "lane1_load", 11.1),
                ("afc_stepper.do_homing_move", "Vivid_1_selector", 10.0, "lane1_selector",
                 True)]
        assert (job(rig).phase, job(rig).error) == ("failed", homing)
        assert rig.logger.messages == [foreign_log(homing), failed_log(homing)]
        assert wrapped(rig) == NOT_WRAPPED


class TestDoEnableOfAHeldStepper:
    def test_afcs_switch_off_is_held_back_and_made_at_the_hand_back(
            self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        drive = rig.unit.drive
        owner = rig.unit.drive_stepper_obj
        seen: List[Any] = []

        def pick() -> None:
            # AFC's pick of another head switches every lane off, once per lane
            # (AFC_functions.py:668-672): two ViViD lanes, two calls on one drive
            owner.do_enable(False)
            owner.do_enable(False)
            seen.append(drive.enable.enabled)

        at_pause(rig, 3, pick)
        rig.reactor.run_callbacks()
        # Not written in the pick: the job's move goes on, uncut
        assert seen == [True]
        assert job(rig).phase == "ready"
        assert [event for event in rig.events if event[0] == "afc_stepper.do_enable"] == []
        assert rig.logger.messages[:2] == [
            ("debug", "Parked swap: AFC's do_enable(False) of Vivid_1_drive is held back while "
                      "the parked swap on extruder3 holds it")] * 2
        # The drive is off after the job, as AFC's pick asked
        assert drive.enable.enabled is False
        assert owner.do_enable.__func__ is type(owner).do_enable  # type: ignore[attr-defined]

    def test_the_active_heads_loaded_lane_is_left_on(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        record = ParkedSwapJob("extruder3", rig.extruder, rig.old, rig.new, "docked")
        drive = rig.unit.drive
        rig.swap._hold(record, [drive])
        rig.unit.drive_stepper_obj.do_enable(False)
        rig.afc.function.current_lane = rig.old
        rig.swap._release_holds(record)
        assert drive.enable.enabled is True
        assert [event for event in rig.events if event[0] == "motor_disable"] == []

    def test_its_selectors_held_back_switch_off_too(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        record = ParkedSwapJob("extruder3", rig.extruder, rig.old, rig.new, "docked")
        selector = rig.unit.selector
        rig.swap._hold(record, [selector])
        rig.unit.selector_stepper_obj.do_enable(False)
        rig.afc.function.current_lane = FakeLane(rig.events, "lane7",
                                                 FakeUnit(rig.events, "Other_1", "Plain"),
                                                 rig.extruder, None)
        rig.swap._release_holds(record)
        assert selector.enable.enabled is False

    def test_after_a_foreign_move_nothing_is_written(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        record = ParkedSwapJob("extruder3", rig.extruder, rig.old, rig.new, "docked")
        drive = rig.unit.drive
        rig.swap._hold(record, [drive])
        rig.unit.drive_stepper_obj.do_enable(False)
        record.foreign = DRIVE_MOVED
        rig.swap._release_holds(record)
        assert drive.enable.enabled is True

    def test_outside_a_held_window_afcs_write_goes_through(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        drive = rig.unit.drive
        rig.unit.drive_stepper_obj.write_time = lambda: 20.0
        rig.unit.drive_stepper_obj.do_enable(False)
        assert drive.enable.enabled is False


class TestForeignEnableWriteOfAHeldStepper:
    @pytest.mark.parametrize("enable", [False, True])
    def test_it_stops_the_job_and_is_written_after_the_modules_last_change(
            self, monkeypatch: Any, enable: bool) -> None:
        # M84 / M18 / the idle timeout (motor_off), SET_STEPPER_ENABLE, or FORCE_MOVE's
        # _force_enable (force_move.py:56-64)
        rig = released(monkeypatch)
        drive = rig.unit.drive
        mover = rig.swap.mover
        clock = rig.afc.toolhead.mcu
        seen: List[Any] = []

        def write() -> None:
            now = clock.estimated_print_time(rig.reactor.now)
            if enable:
                # Its line off first, as a write that changes something
                drive.enable.enabled = False
                drive.enable.motor_enable(now)
            else:
                drive.enable.motor_disable(now)
            seen.append(drive.enable.line >= mover.line_time[DRIVE])

        at_pause(rig, 3, write)
        rig.reactor.run_callbacks()
        cause = "an enable write of AFC_stepper Vivid_1_drive while the parked swap held it"
        assert seen == [True]
        assert (job(rig).phase, job(rig).error) == ("failed", cause)
        assert rig.logger.messages[0] == (
            "info", f"Parked swap on extruder3: {cause}. It is written after the job's last "
                    "change on that line.")
        assert rig.swap.mover.claimed == {}

    def test_a_write_that_changes_nothing_passes(self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        drive = rig.unit.drive
        at_pause(rig, 3, lambda: drive.enable.motor_enable(0.0))
        rig.reactor.run_callbacks()
        assert job(rig).phase == "ready"

    def test_a_wrapper_kept_after_the_window_calls_the_line_itself(
            self, monkeypatch: Any) -> None:
        # Klipper keeps the line's re-enable as a step callback (stepper_enable.py:56, 69)
        rig = make_vivid(monkeypatch)
        record = ParkedSwapJob("extruder3", rig.extruder, rig.old, rig.new, "docked")
        drive = rig.unit.drive
        rig.swap._hold(record, [drive])
        kept = drive.enable.motor_disable
        rig.swap._release_holds(record)
        kept(20.0)
        assert drive.enable.enabled is False
        assert record.foreign == ""


def other_unit_lane(rig: VividRig) -> Any:
    """
    Add lane7 on another unit, which no job holds.

    :param rig: the rig
    :return FakeLane: the lane
    """
    unit = FakeUnit(rig.events, "Other_1", "Plain")
    lane = FakeLane(rig.events, "lane7", unit, rig.extruder, None)
    rig.afc.lanes["lane7"] = lane
    return lane


def register(rig: VividRig, name: str, key: str, values: List[str]) -> List[Any]:
    """
    Register an AFC mux command as gcode.py keeps it, each handler recording its calls.

    :param rig: the rig
    :param name: the registry name
    :param key: the mux key
    :param values: its values
    :return list: the calls the handlers got
    """
    calls: List[Any] = []
    for value in values:
        rig.gcode.register_mux_command(name, key, value,
                                       lambda gcmd, value=value: calls.append((name, value)))
    return calls


MUX_CASES = [
    # LANE_MOVE and LANE_UNLOAD on the lane (AFC.py:410-411)
    ("LANE_MOVE", "LANE_MOVE", "LANE", "lane2", "lane7", "lane2"),
    ("LANE_UNLOAD", "LANE_UNLOAD", "LANE", "lane1", "lane7", "lane1"),
    # AFC_SELECT_LANE on the lane, with show_macros' underscore (AFC_lane.py:346-350,
    # AFC_functions.py:968)
    ("AFC_SELECT_LANE", "_AFC_SELECT_LANE", "LANE", "lane2", "lane7", "lane2"),
    # AFC_UNSELECT_LANE on the unit (AFC_vivid.py:89-91)
    ("AFC_UNSELECT_LANE", "AFC_UNSELECT_LANE", "UNIT", "Vivid_1", "Other_1", "Vivid_1"),
]


def refused(command: str, what: str, doing: str = "pulling lane1 back") -> Any:
    """
    :param command: the command
    :param what: the lane or unit
    :param doing: what the job is doing
    :return tuple: AFC's error event of its refusal
    """
    return ("error.AFC_error", f"{command} for {what} is refused: the parked swap on extruder3 "
                               f"is {doing} in the background. Wait for it to end "
                               "(AFC_PARKED_SWAP_STATUS), or stop it with "
                               f"AFC_PARKED_SWAP_CANCEL, then run {command} again.", False)


class TestAfcCommandsRefusedForAHeldUnit:
    @pytest.mark.parametrize("command, name, key, held, other, label", MUX_CASES)
    def test_a_mux_command_for_the_held_unit_is_refused(self, monkeypatch: Any, command: str,
                                                        name: str, key: str, held: str,
                                                        other: str, label: str) -> None:
        rig = make_vivid(monkeypatch)
        other_unit_lane(rig)
        calls = register(rig, name, key, [held, other])
        table = rig.gcode.mux_commands[name][1]
        originals = dict(table)
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.clear()

        def run() -> None:
            table[held](FakeGcmd(**{key: held}))
            table[other](FakeGcmd(**{key: other}))

        at_pause(rig, 3, run)
        rig.reactor.run_callbacks()
        assert calls == [(name, other)]
        assert [event for event in rig.events if event[0] == "error.AFC_error"] == [
            refused(command, label)]
        # Put back once the job ends
        assert table == originals
        assert job(rig).phase == "ready"

    def test_afc_lane_reset_for_a_held_lane_is_refused(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        other_unit_lane(rig)
        calls: List[Any] = []

        def reset(gcmd: Any) -> None:
            calls.append(gcmd.get("LANE"))

        handlers = rig.gcode.ready_gcode_handlers
        handlers["AFC_LANE_RESET"] = reset
        # AFC_RESET is a prompt, which is left alone (AFC_functions.py:2467-2511)
        handlers["AFC_RESET"] = calls.append
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.clear()
        seen: List[Any] = []

        def run() -> None:
            seen.append(handlers["AFC_RESET"] == calls.append)
            handlers["AFC_LANE_RESET"](FakeGcmd(LANE="lane2"))
            handlers["AFC_LANE_RESET"](FakeGcmd(LANE="lane7"))

        at_pause(rig, 3, run)
        rig.reactor.run_callbacks()
        assert seen == [True]
        assert calls == ["lane7"]
        assert [event for event in rig.events if event[0] == "error.AFC_error"] == [
            refused("AFC_LANE_RESET", "lane2")]
        assert handlers["AFC_LANE_RESET"] is reset
        assert rig.swap.plain_swaps == {}
        assert rig.swap.guarded_lanes == {}

    def test_an_entry_someone_replaced_is_left_with_a_warning(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        calls = register(rig, "LANE_MOVE", "LANE", ["lane2"])
        handlers = rig.gcode.ready_gcode_handlers
        handlers["AFC_LANE_RESET"] = calls.append
        table = rig.gcode.mux_commands["LANE_MOVE"][1]
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.clear()

        def theirs(gcmd: Any) -> None:
            calls.append(gcmd)

        def replace() -> None:
            table["lane2"] = theirs
            handlers["AFC_LANE_RESET"] = theirs

        at_pause(rig, 3, replace)
        rig.reactor.run_callbacks()
        assert (table["lane2"], handlers["AFC_LANE_RESET"]) == (theirs, theirs)
        assert [message for message in rig.logger.messages if message[0] == "warning"] == [
            ("warning", "AFC_parked_swap: LANE_MOVE lane2 was replaced in the G-code registry "
                        "while the parked swap held it, it is left as it is"),
            ("warning", "AFC_parked_swap: AFC_LANE_RESET was replaced in the G-code registry "
                        "while the parked swap held it, it is left as it is")]

    def test_the_background_pull_back_holds_the_commands_too(self, monkeypatch: Any) -> None:
        rig = ready(monkeypatch)
        calls = register(rig, "LANE_MOVE", "LANE", ["lane2"])
        table = rig.gcode.mux_commands["LANE_MOVE"][1]
        original = table["lane2"]
        rig.swap.cmd_AFC_PARKED_SWAP_CANCEL(FakeGcmd())  # type: ignore[arg-type]
        at_pause(rig, 2, lambda: table["lane2"](FakeGcmd(LANE="lane2")))
        rig.reactor.run_callbacks()
        assert calls == []
        assert [event for event in rig.events if event[0] == "error.AFC_error"] == [
            refused("LANE_MOVE", "lane2",
                    "pulling lane2 back to its unit for the stock tool change")]
        assert table["lane2"] is original


def klippy_gcode() -> Any:
    """
    :return module: Klipper's own gcode.py from the fork's klipper checkout
    """
    path = Path(__file__).resolve().parents[1] / "klipper" / "klippy" / "gcode.py"
    spec = importlib.util.spec_from_file_location("klippy_gcode_for_the_guard", path)
    assert spec is not None
    assert spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class KlippyPrinter:
    """What Klipper's GCodeDispatch asks of the printer."""

    class Mutex:
        """The reactor mutex, never contended here."""

        def __enter__(self) -> None:
            """
            Take it.
            """

        def __exit__(self, *args: Any) -> None:
            """
            :param args: unused
            """

    def __init__(self) -> None:
        """
        No handlers yet.
        """
        self.handlers: Dict[str, Any] = {}

    def get_start_args(self) -> Dict[str, Any]:
        """
        :return dict: no debug input
        """
        return {}

    def register_event_handler(self, event: str, callback: Any) -> None:
        """
        :param event: the event
        :param callback: its handler
        """
        self.handlers[event] = callback

    def get_reactor(self) -> Any:
        """
        :return Any: a reactor with a mutex
        """
        return types.SimpleNamespace(mutex=KlippyPrinter.Mutex)

    def send_event(self, event: str, *args: Any) -> None:
        """
        :param event: the event
        :param args: its arguments
        """

    def invoke_shutdown(self, msg: str) -> None:
        """
        :param msg: the reason
        """
        raise AssertionError(msg)


@pytest.mark.skipif(not (Path(__file__).resolve().parents[1] / "klipper" / "klippy"
                         / "gcode.py").exists(), reason="no klipper checkout")
class TestTheSwapOnKlippersOwnRegistry:
    def test_swapped_and_restored_in_klippers_gcode_dispatch(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        other_unit_lane(rig)
        dispatch = klippy_gcode().GCodeDispatch(KlippyPrinter())
        calls: List[Any] = []
        for lane in ("lane2", "lane7"):
            dispatch.register_mux_command(
                "LANE_MOVE", "LANE", lane,
                lambda gcmd: calls.append(("LANE_MOVE", gcmd.get("LANE"), gcmd.get("DISTANCE"))))
        dispatch.register_command("AFC_LANE_RESET",
                                  lambda gcmd: calls.append(("AFC_LANE_RESET",
                                                             gcmd.get("LANE"))))
        dispatch._handle_ready()
        before = (dict(dispatch.mux_commands["LANE_MOVE"][1]),
                  dispatch.ready_gcode_handlers["AFC_LANE_RESET"])
        rig.swap.gcode = dispatch
        record = ParkedSwapJob("extruder3", rig.extruder, rig.old, rig.new, "docked")
        record.doing = "pulling lane1 back"
        rig.swap._guard_commands(record, gcmd=GCMD)
        for script in ("LANE_MOVE LANE=lane2 DISTANCE=5", "LANE_MOVE LANE=lane7 DISTANCE=5",
                       "AFC_LANE_RESET LANE=lane1", "AFC_LANE_RESET LANE=lane7"):
            dispatch.run_script_from_command(script)
        assert calls == [("LANE_MOVE", "lane7", "5"), ("AFC_LANE_RESET", "lane7")]
        assert [event for event in rig.events if event[0] == "error.AFC_error"] == [
            refused("LANE_MOVE", "lane2"), refused("AFC_LANE_RESET", "lane1")]
        rig.swap._release_commands(record)
        assert (dict(dispatch.mux_commands["LANE_MOVE"][1]),
                dispatch.ready_gcode_handlers["AFC_LANE_RESET"]) == before
        dispatch.run_script_from_command("LANE_MOVE LANE=lane2 DISTANCE=7")
        assert calls[-1] == ("LANE_MOVE", "lane2", "7")


class TestInstanceAndRegistryWraps:
    def test_an_instance_attribute_that_was_there_is_put_back(self) -> None:
        target = types.SimpleNamespace(set_trapq=print)
        wrap = InstanceWrap(target, "set_trapq", "target")
        wrap.install(len)
        assert target.set_trapq is len
        assert wrap.remove() is True
        assert target.set_trapq is print

    def test_a_class_method_is_uncovered_again(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        drive = rig.unit.drive
        wrap = InstanceWrap(drive, "set_trapq", "drive")
        wrap.install(len)
        assert wrap.remove() is True
        assert "set_trapq" not in vars(drive)

    def test_a_registry_entry_is_put_back_only_while_it_is_the_wrapper(self) -> None:
        table: Dict[str, Any] = {"lane2": print}
        swap = RegistrySwap(table, "lane2", "LANE_MOVE lane2")
        swap.install(len)
        table["lane2"] = repr
        assert swap.restore() is False
        assert table["lane2"] is repr


class TestGuardCorners:
    def test_a_move_queued_on_a_claimed_stepper_ends_the_job_with_the_cause(
            self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        at_pause(rig, 3, lambda: rig.swap.mover.claimed.update({DRIVE: DRIVE_MOVED}))
        rig.reactor.run_callbacks()
        assert (job(rig).phase, job(rig).error) == ("failed", DRIVE_MOVED)
        assert rig.swap.mover.claimed == {}

    def test_a_back_out_of_a_claimed_extruder_fails_the_pull_back_with_the_cause(
            self, monkeypatch: Any) -> None:
        rig = ready(monkeypatch, {"gear_feed_distance": 4.0})
        name = rig.extruder.toolhead_extruder.stepper.get_name()
        rig.swap.mover.claimed[name] = "a move of extruder3 while the parked swap held it"
        assert rig.swap._unstage(job(rig)) == "a move of extruder3 while the parked swap held it"
        assert rig.swap.mover.claimed == {}

    def test_an_extruder_with_no_parked_swap_has_no_job(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        assert rig.swap._job_of(FakeExtruder(rig.events, "extruder9")) is None

    def test_a_plain_command_stays_swapped_while_another_job_holds_a_lane(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        lane7 = other_unit_lane(rig)
        handlers = rig.gcode.ready_gcode_handlers
        handlers["AFC_LANE_RESET"] = print
        first = ParkedSwapJob("extruder3", rig.extruder, rig.old, rig.new, "docked")
        second = ParkedSwapJob("extruder9", rig.extruder, lane7, lane7, "docked")
        rig.swap._guard_commands(first, gcmd=GCMD)
        rig.swap._guard_commands(second, gcmd=GCMD)
        rig.swap._release_commands(first)
        assert handlers["AFC_LANE_RESET"] is not print
        assert rig.swap.guarded_lanes == {"lane7": second}
        rig.swap._release_commands(second)
        assert handlers["AFC_LANE_RESET"] is print


class TestUnitActivity:
    @pytest.mark.parametrize("busy, text", [
        ("prep", "AFC's prep of lane1"),
        (AFCLaneState.HUB_LOADING,
         "AFC's HUB_LOAD of lane1 (lane1 reads HUB Loading; AFC keeps that status after a "
         "HUB_LOAD that failed, until AFC_RECOVER_LANE LANE=lane1, taking its filament out or "
         "loading it again clears it)"),
        (AFCLaneState.EJECTING,
         "AFC's eject of lane1 (lane1 reads Ejecting; AFC keeps that status after a "
         "LANE_UNLOAD that failed, until AFC_RECOVER_LANE LANE=lane1, taking its filament out "
         "or loading it again clears it)"),
        (AFCLaneState.CALIBRATING,
         "AFC's calibration of lane1 (lane1 reads Calibrating; AFC keeps that status after a "
         "calibration that failed, until AFC_RECOVER_LANE LANE=lane1, taking its filament out "
         "or loading it again clears it)"),
    ])
    def test_an_afc_operation_on_a_lane_of_the_jobs_unit(self, monkeypatch: Any, busy: Any,
                                                        text: str) -> None:
        rig = armed(monkeypatch)
        if busy == "prep":
            rig.old.prep_active = True  # type: ignore[attr-defined]
        else:
            rig.old.status = busy
        assert rig.swap._unit_activity(job(rig)) == text

    def test_a_foreign_call_let_through_and_still_running(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.swap.mover.foreign_running[DRIVE] = 1
        assert rig.swap._unit_activity(job(rig)) == f"a foreign move of {DRIVE}"

    def test_another_units_lane_is_not_the_jobs_business(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        other_unit_lane(rig).prep_active = True  # type: ignore[attr-defined]
        assert rig.swap._unit_activity(job(rig)) == ""

    def test_a_let_through_call_is_counted_while_it_runs(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        seen: List[Any] = []
        result = rig.swap._let_through(DRIVE, lambda value: seen.append(
            dict(rig.swap.mover.foreign_running)) or value, 7)
        assert (result, seen, rig.swap.mover.foreign_running) == (7, [{DRIVE: 1}], {})


class TestWaitUnitsFree:
    def test_until_the_operation_has_ended(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.old.prep_active = True  # type: ignore[attr-defined]
        at_pause(rig, 3, lambda: setattr(rig.old, "prep_active", False))
        assert rig.swap._wait_units_free(job(rig)) == ""
        assert rig.reactor.pauses == [0.25, 0.25, 0.25]
        assert rig.logger.messages == [
            ("info", "Parked swap on extruder3: waiting for AFC's prep of lane1 to end")]

    def test_a_stop_ends_the_wait(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.old.prep_active = True  # type: ignore[attr-defined]
        job(rig).stop_reason = "cancelled by AFC_PARKED_SWAP_CANCEL"
        assert rig.swap._wait_units_free(job(rig)) == "cancelled by AFC_PARKED_SWAP_CANCEL"

    def test_an_operation_past_the_jobs_budget_fails_it(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.old.prep_active = True  # type: ignore[attr-defined]
        budget = rig.swap._job_budget(job(rig))
        assert rig.swap._wait_units_free(job(rig)) == (
            f"AFC's prep of lane1 did not end within {budget:.0f}s")

    def test_a_job_waits_for_a_prep_before_its_first_move(self, monkeypatch: Any) -> None:
        rig = released(monkeypatch)
        rig.old.prep_active = True  # type: ignore[attr-defined]
        at_pause(rig, 2, lambda: setattr(rig.old, "prep_active", False))
        rig.reactor.run_callbacks()
        assert job(rig).phase == "ready"
        assert rig.logger.messages[0] == (
            "info", "Parked swap on extruder3: waiting for AFC's prep of lane1 to end")
        assert rig.reactor.pauses[:2] == [0.25, 0.25]

    def test_before_each_arm(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        job(rig).held[DRIVE] = rig.unit.drive
        rig.old.prep_active = True  # type: ignore[attr-defined]
        job(rig).stop_reason = "the printer shut down"
        assert hub_leg(rig) == (0.0, "the printer shut down")
        assert endstop_events(rig) == []


class TestHoldWaitsForTheUnits:
    def busy(self, monkeypatch: Any, values: Any = None) -> VividRig:
        """
        :param monkeypatch: pytest's monkeypatch
        :param values: `[AFC_parked_swap]` options
        :return VividRig: an armed rig whose lane1 is in AFC's prep and whose job was told
            to stop
        """
        rig = armed(monkeypatch, values)
        rig.old.prep_active = True  # type: ignore[attr-defined]
        job(rig).stop_reason = "the printer shut down"
        return rig

    def test_the_pull_back(self, monkeypatch: Any) -> None:
        rig = self.busy(monkeypatch)
        assert rig.swap._vivid_pull_back(rig.unit, rig.old, rig.extruder,  # type: ignore[arg-type]
                                         never) == (False, "the printer shut down")

    def test_the_feed(self, monkeypatch: Any) -> None:
        rig = self.busy(monkeypatch)
        assert rig.swap._vivid_feed(rig.unit, rig.new, rig.extruder,  # type: ignore[arg-type]
                                    never) == (False, "the printer shut down")

    def test_the_feed_into_the_gears(self, monkeypatch: Any) -> None:
        rig = self.busy(monkeypatch, {"gear_feed_distance": 4.0})
        rig.new.tip = 400.0
        assert rig.swap._gear_feed(job(rig)) == "the printer shut down"

    def test_the_back_out(self, monkeypatch: Any) -> None:
        rig = self.busy(monkeypatch)
        job(rig).gear_fed = 4.0
        assert rig.swap._back_out_of_gears(job(rig)) == "the printer shut down"

    def test_the_docked_tip(self, monkeypatch: Any) -> None:
        rig = self.busy(monkeypatch, {"tip_form": "docked"})
        rig.printer._objects["AFC_form_tip"] = FakeTip(0.0)
        assert rig.swap._docked_tip_form(job(rig)) == "the printer shut down"

    def test_a_foreign_move_in_the_pull_back_of_an_unstage_is_its_cause(
            self, monkeypatch: Any) -> None:
        rig = ready(monkeypatch)
        rig.swap.mover.claimed[DRIVE] = DRIVE_MOVED
        assert rig.swap._unstage(job(rig)) == DRIVE_MOVED


class TestWrappersKeptAfterTheWindow:
    def test_they_call_afc_itself(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        record = ParkedSwapJob("extruder3", rig.extruder, rig.old, rig.new, "docked")
        owner = rig.unit.drive_stepper_obj
        rig.swap._hold(record, [rig.unit.drive])
        homing = owner.do_homing_move
        enable = owner.do_enable
        rig.swap._release_holds(record)
        assert homing(5.0, 50.0, 400.0, "lane1_load") == (True, 5.0)
        enable(False)
        assert [event[0] for event in rig.events] == ["afc_stepper.do_homing_move",
                                                      "afc_stepper.do_enable", "motor_disable"]
        assert record.foreign == ""


class TestGuardReview2:
    def test_a_homing_refused_at_the_bound_returns_afcs_not_homed(
            self, monkeypatch: Any) -> None:
        # From a button callback, as prep homes the cam (AFC_vivid.py:209, 244), a raise
        # would shut Klipper down
        rig = released(monkeypatch)
        mover = rig.swap.mover
        seen: List[Any] = []

        def prep() -> None:
            mover.armed.add(DRIVE)
            seen.append(rig.unit.selector_stepper_obj.do_homing_move(10.0, 50.0, 400.0,
                                                                    "lane1_selector"))
            mover.armed.discard(DRIVE)

        at_pause(rig, 3, prep)
        rig.reactor.run_callbacks()
        assert seen == [(False, 0.0)]
        assert ("error", "Parked swap: a move of AFC_stepper Vivid_1_drive, AFC_stepper "
                         "Vivid_1_selector is still armed on a sensor 10s past its planned "
                         "end, so the move that would arm it again is refused") \
            in rig.logger.messages
        assert "afc_stepper.do_homing_move" not in rig.names()

    def test_a_let_through_call_counts_only_for_its_own_unit(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.swap.mover.foreign_running["AFC_stepper Other_1_drive"] = 1
        assert rig.swap._unit_activity(job(rig)) == ""

    def test_a_let_through_call_on_the_jobs_head_counts(self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.swap.mover.foreign_running["extruder3"] = 1
        assert rig.swap._unit_activity(job(rig)) == "a foreign move of extruder3"

    def test_a_lane_left_ejecting_names_itself_in_the_jobs_failure(
            self, monkeypatch: Any) -> None:
        rig = armed(monkeypatch)
        rig.old.status = AFCLaneState.EJECTING
        budget = rig.swap._job_budget(job(rig))
        assert rig.swap._wait_units_free(job(rig)) == (
            "AFC's eject of lane1 (lane1 reads Ejecting; AFC keeps that status after a "
            "LANE_UNLOAD that failed, until AFC_RECOVER_LANE LANE=lane1, taking its filament "
            f"out or loading it again clears it) did not end within {budget:.0f}s")

    def test_a_lane_left_hub_loading_refuses_the_release_with_why(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        rig.new.status = AFCLaneState.HUB_LOADING
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages[0] == (
            "info", "CHANGE_TOOL_PARKED refused: AFC's HUB_LOAD of lane2 (lane2 reads HUB "
                    "Loading; AFC keeps that status after a HUB_LOAD that failed, until "
                    "AFC_RECOVER_LANE LANE=lane2, taking its filament out or loading it again "
                    "clears it) is under way. The tool change does the swap instead.")

    def test_the_hand_back_waits_for_its_switch_off_before_the_wraps_go(
            self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        record = ParkedSwapJob("extruder3", rig.extruder, rig.old, rig.new, "docked")
        drive = rig.unit.drive
        mover = rig.swap.mover
        rig.swap._hold(record, [drive])
        rig.unit.drive_stepper_obj.do_enable(False)
        rig.swap._release_holds(record)
        off = [event for event in rig.events if event[0] == "motor_disable"]
        assert off == [("motor_disable", DRIVE, 10.3)]
        est = rig.afc.toolhead.mcu.estimated_print_time(rig.reactor.now)
        assert est >= mover.line_time[DRIVE] + MOVE_SETTLE
        assert wrapped(rig) == NOT_WRAPPED

    @pytest.mark.parametrize("asked, enabled", [([True], True), ([False, True], True),
                                                ([True, False], False)])
    def test_the_last_state_afc_asked_for_is_the_one_made(self, monkeypatch: Any,
                                                         asked: List[bool],
                                                         enabled: bool) -> None:
        rig = make_vivid(monkeypatch)
        record = ParkedSwapJob("extruder3", rig.extruder, rig.old, rig.new, "docked")
        drive = rig.unit.drive
        drive.enable.enabled = False
        rig.swap._hold(record, [drive])
        for enable in asked:
            rig.unit.drive_stepper_obj.do_enable(enable)
        rig.swap._release_holds(record)
        assert drive.enable.enabled is enabled

    def test_an_on_for_a_claimed_stepper_is_not_written(self, monkeypatch: Any) -> None:
        rig = make_vivid(monkeypatch)
        drive = rig.unit.drive
        drive.enable.enabled = False
        rig.swap.mover.claimed[DRIVE] = DRIVE_MOVED
        rig.swap.mover.enable_motor(drive)
        assert drive.enable.enabled is False
