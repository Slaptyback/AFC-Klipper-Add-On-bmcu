"""
Unit tests for extras/AFC_parked_swap.py

Covers the `[AFC_parked_swap]` config, the four commands, the release with each of its
refusals and failures, the background job on a stepped reactor, the finish with both feed
positions, every row of the design's failure table, the fallback to the stock tool change
and the rule that the module never writes a heater target.

The printer, AFC and the units are the typed fakes of tests/parked_swap_helpers.py: these
tests prove the module's own order of calls and state writes, not that a printer or a unit
behaves that way.
"""

from __future__ import annotations

import configparser
import importlib.util
import math
import sys
from typing import Any, Callable, Dict, List, Tuple

import pytest

import extras.AFC_parked_swap as swap_module
from extras.AFC import State
from extras.AFC import afc as AFC
from extras.AFC_form_tip import afc_tip_form
from extras.AFC_lane import AFCLaneState, SpeedMode
from extras.AFC_parked_swap import (
    BUILTIN_ADAPTERS, DEFAULT_JOB_TIMEOUT, MOVE_SETTLE, MOVE_WAIT_POLL_S, SCHEDULE_EPS,
    STOP_WAIT_S, AFCParkedSwap, ParkedSwapJob, load_config,
)
from tests.conftest import MockConfig, MockLogger, MockPrinter
from tests.parked_swap_helpers import (
    GCMD,
    AbleUnit, DockedTipUnit, FakeDeltaTime, FakeEntangleDetect, FakeExtruder, FakeGcmd,
    FakeHeater, FakeHub, FakeLane, FakeMcuStepper, FakeTip, FakeUnit, FollowerUnit,
    FollowingUnit,
    HoldingUnit, SwapConfig, SwapRig, TwoMethodUnit, add_mover, docked_rig, forbidden_events,
    klipper_calc_move_time, make_swap, ready, released, stepper_moves, switch_off_in_move,
)

RELEASE_LOG = ("info", "Parked swap lane4 -> lane5 on extruder2: release")
READY_LOG = ("info", "Parked swap on extruder2: background work done, waiting for "
                     "CHANGE_TOOL_PARKED_FINISH for lane5")
FINISH_LOG = ("info", "Parked swap finish - lane5 on extruder2")
NOTHING_TO_FINISH_LOG = ("info", "CHANGE_TOOL_PARKED_FINISH: no parked swap to finish for "
                                 "lane5, the tool change does the swap")
WAIT_LOG = ("info", "Parked swap on extruder2: extruder2 was picked up without "
                    "CHANGE_TOOL_PARKED_FINISH while lane4 -> lane5 is still moving, the pick "
                    "waits for it")
NO_FINISH_PICK = "extruder2 was picked up without CHANGE_TOOL_PARKED_FINISH"
NO_FINISH_USE = "extruder2 was used without CHANGE_TOOL_PARKED_FINISH"

HEATER_COMMANDS = ("M104", "M109", "SET_HEATER_TEMPERATURE")


def refused(reason: str) -> Tuple[str, str]:
    """
    :param reason: the refusal reason
    :return tuple: the log line of a refused CHANGE_TOOL_PARKED
    """
    return ("info", "CHANGE_TOOL_PARKED refused: " + reason + ". The tool change does the "
                    "swap instead.")


def failed_log(reason: str) -> Tuple[str, str]:
    """
    :param reason: the failure reason
    :return tuple: the log line of a job that failed in the background
    """
    return ("error", "Parked swap on extruder2 failed in the background, the print goes on "
                     "until the tool change for lane5: " + reason)


def closed_log(reason: str) -> Tuple[str, str]:
    """
    :param reason: why the ready job was closed
    :return tuple: the log line
    """
    return ("info", "Parked swap on extruder2 closed: " + reason)


def saved(loaded: Any, lane4: str, lane5: str, purge: List[str]) -> Tuple[Any, ...]:
    """
    :param loaded: extruder2's lane_loaded at the save
    :param lane4: lane4's status at the save
    :param lane5: lane5's status at the save
    :param purge: lanes with need_purge set at the save
    :return tuple: the save_vars event
    """
    return ("afc.save_vars", {"extruder2": loaded}, {"lane4": lane4, "lane5": lane5}, purge)


# The release of lane4 for lane5, up to and including the start of the job
RELEASE_EVENTS: List[Tuple[Any, ...]] = [
    ("delta.set_start_time",),
    ("afc.save_pos",),
    saved("lane4", "Tool Unloading", "Loaded", []),
    ("afc._set_display_status", "retraction", True),
    ("function.check_absolute_mode", "CHANGE_TOOL_PARKED"),
    ("afc.move_z_pos", 5.5, "Parked swap quick pull", True),
    ("unit.lane_unloading", "lane4"),
    ("afc.move_e_pos", -2, 26.0, "Quick Pull", False),
    ("function.log_toolhead_pos", "TOOL_UNLOAD quick pull: "),
    ("lane.disable_buffer", "lane4"),
    ("lane.sync_to_extruder", "lane4"),
    ("lane.select_lane", "lane4"),
    ("unit.pre_tip", "lane4", "extruder2"),
    ("afc.do_tool_cut_tip_form", "lane4", "extruder2"),
    ("lane.sync_to_extruder", "lane4"),
    ("lane.assist_move.start", "lane4", 26.0, True, True),
    ("afc.move_e_pos", -60.0, 26.0, "Parked swap STN unload", True),
    ("lane.assist_move.end", "lane4"),
    ("function.log_toolhead_pos", "Parked swap STN unload after "),
    ("delta.log_with_time", "Unloaded from toolhead"),
    saved("lane4", "Tool Unloading", "Loaded", []),
    ("lane.unsync_to_extruder", "lane4"),
    ("gcode", "PARK_EXTRUDER2"),
    ("gcode", "M400"),
    ("function.handle_activate_extruder",),
    ("spool.set_active_spool", ""),
    # Docked: written out of the head, still Tool Unloading
    saved(None, "Tool Unloading", "Loaded", []),
    ("afc._set_display_status", "retraction", False),
    ("delta.log_with_time", "Parked swap: head docked, background job starts"),
    ("register_callback",),
]

# The background job calls no lane method and no unit LED hook: it writes fields and saves
PULL_BACK_EVENTS: List[Tuple[Any, ...]] = [
    ("unit.pull_back", "lane4", "extruder2"),
    saved(None, "None", "Loaded", []),
]

# A fed lane is prestaged: the head stays empty in AFC's state, the lane loaded in its unit
FEED_EVENTS: List[Tuple[Any, ...]] = [
    saved(None, "None", "Tool Loading", []),
    ("unit.feed", "lane5", "extruder2"),
    saved(None, "None", "Loaded", []),
]

# The same feed run by the finish in the foreground, where the loading light may be set
FORWARD_FEED_EVENTS: List[Tuple[Any, ...]] = [
    saved(None, "None", "Tool Loading", []),
    ("unit.lane_loading", "lane5"),
    ("unit.feed", "lane5", "extruder2"),
    saved(None, "None", "Loaded", []),
]

# The light the background pull-back owes, set at the next foreground point
LED_EVENT: Tuple[Any, ...] = ("unit.lane_tool_unloaded", "lane4")

FINISH_HEAD: List[Tuple[Any, ...]] = [
    ("delta.set_start_time",),
    ("afc.save_pos",),
    ("function.check_homed",),
    ("function.check_absolute_mode", "CHANGE_TOOL_PARKED_FINISH"),
    ("lane.tool_swap", "lane5"),
    ("afc._set_display_status", "pushing", True),
]

FORWARD_EVENTS: List[Tuple[Any, ...]] = [
    ("gcode", "SET_VELOCITY_LIMIT VELOCITY=500 ACCEL=20000"),
    ("gcode_move.move", [100.0, 150.0, 5.5, 0.0], 500.0),
    ("toolhead.wait_moves",),
    ("gcode", "SET_VELOCITY_LIMIT VELOCITY=300 ACCEL=8000"),
    ("function.log_toolhead_pos", "Parked swap forward move: "),
]

PARK_EVENTS: List[Tuple[Any, ...]] = [
    ("gcode", "MOVE_TO_DISCARD_FILAMENT_POSITION EXTRUDER=extruder2"),
    ("delta.log_with_time", "Parked swap: After park"),
    ("function.log_toolhead_pos", ""),
]

LOADING_EVENTS: List[Tuple[Any, ...]] = [
    saved(None, "None", "Tool Loading", []),
    ("unit.lane_loading", "lane5"),
]

ENGAGE_EVENT: Tuple[Any, ...] = ("unit.engage", "lane5", "extruder2")

TO_NOZZLE_EVENTS: List[Tuple[Any, ...]] = [
    ENGAGE_EVENT,
    saved(None, "None", "Tool Loaded", []),
    ("lane.select_lane", "lane5"),
    ("lane.sync_to_extruder", "lane5"),
    ("unit.lane_tool_loaded_gears", "lane5"),
    ("afc.move_e_pos", 50.0, 25.0, "tool stn", False),
    ("delta.log_with_time", "Filament loaded to nozzle"),
    ("lane.set_tool_loaded", "lane5", True),
    ("lane.enable_buffer", "lane5", True),
    saved("lane5", "None", "Tooled", []),
]


def tail_events(purge_length: Any) -> List[Tuple[Any, ...]]:
    """
    :param purge_length: the length the poop macro must get
    :return list: the finish's events from the purge to the restored position
    """
    return [
        ("afc._set_display_status", "pushing", False),
        ("unit.lane_tool_loaded", "lane5"),
        ("lane.espooler.do_assist_move", "lane5"),
        ("afc.do_poop_kick_wipe", "lane5", "extruder2", purge_length),
        ("lane.enable_fault_detection", "lane5"),
        ("spool.set_active_spool", 7),
        ("unit.lane_tool_loaded", "lane5"),
        saved("lane5", "None", "Tooled", []),
        ("lane.get_td1_data_load", "lane5"),
        ("delta.log_major_delta", "lane5 is now loaded in toolhead", False),
        ("lane.espooler.stats.update_database", "lane5"),
        ("afc.restore_pos",),
        ("delta.log_total_time", "Total change time:"),
    ]


def docked_finish_events(purge_length: Any) -> List[Tuple[Any, ...]]:
    """
    :param purge_length: the length the poop macro must get
    :return list: every event of a good finish after a docked feed
    """
    return (FINISH_HEAD + LOADING_EVENTS + PARK_EVENTS + TO_NOZZLE_EVENTS
            + tail_events(purge_length))


def forward_finish_events(purge_length: Any) -> List[Tuple[Any, ...]]:
    """
    :param purge_length: the length the poop macro must get
    :return list: every event of a good finish with the forward feed position
    """
    return (FINISH_HEAD + FORWARD_EVENTS + FORWARD_FEED_EVENTS + LOADING_EVENTS + PARK_EVENTS
            + TO_NOZZLE_EVENTS + tail_events(purge_length))


def assert_no_heater_write(rig: SwapRig) -> None:
    """
    The rule of design 6.7: no heater target written by any route, no heater G-code, none
    of AFC's own temperature helpers called.

    :param rig: the rig
    """
    assert rig.heater_writes() == []
    assert rig.extruder.heater.writes == []
    assert rig.heaters.calls == []
    assert rig.afc.forbidden_calls == []
    for script in rig.scripts():
        for command in HEATER_COMMANDS:
            assert command not in script.upper()


def add_other_head(rig: SwapRig) -> FakeExtruder:
    """
    A second head with its own lane on its own unit, docked.

    :param rig: the rig
    :return FakeExtruder: the other head
    """
    other = FakeExtruder(rig.events, "extruder3")
    other.park_detector_obj.state = "PARKED"
    rig.afc.tools["extruder3"] = other
    rig.add_lane("lane9", "T9", unit=AbleUnit(rig.events, "BMCU_2"), extruder=other,
                 hub=FakeHub("hub3"))
    return other


def finishing(rig: SwapRig) -> ParkedSwapJob:
    """
    :param rig: a rig whose job is ready
    :return ParkedSwapJob: the job as finish() hands it on: in the finish phase, its head
        the finish's to pick
    """
    job = rig.job()
    job.phase = "finish"
    job.docked = False
    job.led_pending = False
    return job


FEED_FAILED_TEXT = ("lane4 was pulled back and lane5 did not reach extruder2. Check the filament "
                    "path of lane5, once the issue is resolved the tool change for lane5 loads "
                    "it.")
PULL_BACK_FAILED_TEXT = ("lane4 is not set as loaded in extruder2: its tip was formed and its "
                         "filament retracted past the toolhead sensor, but it was not pulled back "
                         "to its unit, so it may still be in the tube. To clear it, pull it back "
                         "with LANE_MOVE for lane4 until the toolhead sensor and the hub read "
                         "clear, or run AFC_RESET and select lane4. Then the tool change for "
                         "lane5 loads lane5.")
# What a unit with its own advice for clearing a lane says (`parked_swap_clear_advice`)
UNIT_ADVICE = ("eject it with LANE_UNLOAD LANE=lane4, or load it again with its own tool "
               "change, which feeds it from where it is")
UNSYNC_EVENTS: List[Tuple[Any, ...]] = [("lane.unsync_to_extruder", "lane4"),
                                        ("lane.unsync_to_extruder", "lane5")]


def pick_report(error: str, text: str) -> Tuple[str, str]:
    """
    :param error: the job's error
    :param text: what the report says about the lanes
    :return tuple: the log line of a background failure found in a pick
    """
    return ("error", "Parked swap on extruder2: parked swap failed in the background: "
                     + error + "\n" + text + "\nThe tool change under way goes on from this "
                     "state.")


PULLED_BACK = ", lane5 was pulled back to its unit"
UNSTAGE_EVENTS: List[Tuple[Any, ...]] = [("unit.pull_back", "lane5", "extruder2"),
                                         saved(None, "None", "Loaded", [])]


def occupied(values: Any = None, rig: Any = None) -> SwapRig:
    """
    A ready rig whose docked feed left lane5 past a real hub switch, so the hub reads
    occupied, as a ViViD's or any hub with a switch does. The unit's pull-back of lane5
    takes it back behind the switch.

    :param values: `[AFC_parked_swap]` options
    :param rig: a rig prepared by the test
    :return SwapRig: the rig, records cleared
    """
    if rig is None:
        rig = SwapRig()

    def feed(lane: Any, extruder: Any, should_stop: Any) -> Tuple[bool, str]:
        lane.sensor = True
        rig.hub.state = True
        return True, ""

    def pull_back(lane: Any, extruder: Any, should_stop: Any) -> Tuple[bool, str]:
        if lane is rig.new:
            lane.sensor = False
            rig.hub.state = False
        return True, ""

    rig.unit.feed_script = feed
    rig.unit.pull_back_script = pull_back
    return ready(values, rig)


def waited_pick(seconds: int) -> str:
    """
    :param seconds: how long the pick waited, in whole seconds
    :return str: why a job is closed after a pick that waited for it
    """
    return (f"extruder2 was picked up without CHANGE_TOOL_PARKED_FINISH, the pick waited "
            f"{seconds}s for the background work")


def job_ends_at(rig: SwapRig, when: float) -> None:
    """
    Let the queued job greenlet run to its end once the clock reaches `when`, while
    something else waits in reactor pauses.

    :param rig: the rig
    :param when: reactor time at which the background work ends
    """
    def step() -> None:
        if rig.reactor.now >= when:
            rig.reactor.run_callbacks()
    rig.reactor.on_pause = step


def stop_aware(result_when_free: Tuple[bool, str],
               before: Callable[[], None]) -> Callable[..., Tuple[bool, str]]:
    """
    A unit move that runs `before` (an event in the middle of the move), then polls
    should_stop as a real unit does and answers "stopped" when told to stop.

    :param result_when_free: what the move returns when it is not stopped
    :param before: the event that happens during the move
    :return callable: the scripted move
    """
    def move(lane: Any, extruder: Any, should_stop: Callable[[], bool]) -> Tuple[bool, str]:
        before()
        if should_stop():
            return False, "stopped"
        return result_when_free
    return move


# Module import guards

def _exec_with_blocked_dependency(blocked_module_name: str) -> None:
    """
    Execute a throw-away copy of extras/AFC_parked_swap.py with one dependency forced to
    fail import, restoring the exact module object afterwards.

    :param blocked_module_name: module made to raise ImportError
    """
    fresh_name = "extras.AFC_parked_swap_import_guard_probe"
    original = sys.modules.get(blocked_module_name)
    sys.modules[blocked_module_name] = None  # type: ignore[assignment]
    try:
        spec = importlib.util.spec_from_file_location(fresh_name, swap_module.__file__)
        assert spec is not None and spec.loader is not None
        fresh = importlib.util.module_from_spec(spec)
        sys.modules[fresh_name] = fresh
        try:
            spec.loader.exec_module(fresh)
        finally:
            sys.modules.pop(fresh_name, None)
    finally:
        if original is not None:
            sys.modules[blocked_module_name] = original
        else:
            sys.modules.pop(blocked_module_name, None)


class TestModuleImportGuards:
    def test_afc_utils_import_failure_raises_configparser_error(self) -> None:
        with pytest.raises(configparser.Error) as exc_info:
            _exec_with_blocked_dependency("extras.AFC_utils")
        assert str(exc_info.value).startswith("Error when trying to import AFC_utils.ERROR_STR")

    def test_afc_lane_import_failure_raises_configparser_error(self) -> None:
        with pytest.raises(configparser.Error) as exc_info:
            _exec_with_blocked_dependency("extras.AFC_lane")
        assert str(exc_info.value).startswith(
            "Error trying to import AFC_lane, please rerun install-afc.sh")

    def test_afc_stepper_import_failure_raises_configparser_error(self) -> None:
        with pytest.raises(configparser.Error) as exc_info:
            _exec_with_blocked_dependency("extras.AFC_stepper")
        assert str(exc_info.value).startswith(
            "Error trying to import AFC_stepper, please rerun install-afc.sh")

    def test_afc_import_failure_raises_configparser_error(self) -> None:
        with pytest.raises(configparser.Error) as exc_info:
            _exec_with_blocked_dependency("extras.AFC")
        assert str(exc_info.value).startswith(
            "Error trying to import AFC, please rerun install-afc.sh")

    def test_unblocked_copy_loads(self) -> None:
        _exec_with_blocked_dependency("extras.AFC_parked_swap_no_such_module")


class TestLoadConfig:
    def test_builds_the_module_from_its_section(self) -> None:
        rig = SwapRig()
        config = SwapConfig(rig.printer, {"extruders": "extruder2"})
        swap = load_config(config)
        assert isinstance(swap, AFCParkedSwap)
        assert swap.extruders == ["extruder2"]


# ParkedSwapJob

class TestParkedSwapJobInit:
    def test_starts_in_the_release_phase_owning_nothing_yet(self) -> None:
        rig = SwapRig()
        job = ParkedSwapJob("extruder2", rig.extruder, rig.old, rig.new, "forward")
        assert job.key == "extruder2"
        assert job.extruder is rig.extruder
        assert job.outgoing is rig.old
        assert job.incoming is rig.new
        assert job.feed_position == "forward"
        assert job.phase == "release"
        assert job.result == ""
        assert job.error == ""
        assert job.running is False
        assert job.stop_reason == ""
        assert job.cancelled is False
        assert job.docked is True
        assert job.started_in_print is False
        assert job.report_at_finish is False
        assert job.reported is False
        assert job.active_lane is None
        assert job.gear_fed == 0.0
        assert job.picked is False
        assert job.engaged is False
        assert job.led_pending is False


class TestParkedSwapJobGetStatus:
    def test_names_both_lanes(self) -> None:
        rig = SwapRig()
        job = ParkedSwapJob("extruder2", rig.extruder, rig.old, rig.new, "docked")
        job.phase = "feed"
        job.result = "failed"
        job.error = "why"
        assert job.get_status() == {"phase": "feed", "outgoing": "lane4", "incoming": "lane5",
                                    "result": "failed", "error": "why",
                                    "feed_position": "docked", "gear_fed": 0.0,
                                    "tip_form": "attached", "tip_form_time": 0.0}

    def test_a_record_without_lanes_shows_none(self) -> None:
        job = ParkedSwapJob("extruder2", None, None, None, "forward")
        assert job.get_status() == {"phase": "release", "outgoing": None, "incoming": None,
                                    "result": "", "error": "", "feed_position": "forward",
                                    "gear_fed": 0.0, "tip_form": "attached",
                                    "tip_form_time": 0.0}


# Config

class TestAFCParkedSwapInit:
    def test_defaults(self) -> None:
        rig = make_swap()
        swap = rig.swap
        assert swap.enabled is True
        assert swap.extruders == ["extruder2"]
        assert swap.dock_command == "PARK_{EXTRUDER}"
        assert swap.dock_timeout == 20.0
        assert swap.job_timeout == 135.0
        assert swap.selector_chunk == 5.0
        assert rig.config.float_limits["selector_chunk"] == {"above": 0.0}
        assert DEFAULT_JOB_TIMEOUT == 60.0 + 45.0 + 20.0 + 10.0
        # forward_speed and forward_accel default to the [printer] section's limits
        assert swap.options == {"extruder2": {"feed_position": "docked",
                                              "forward_distance": 150.0,
                                              "forward_speed": 500.0,
                                              "forward_accel": 20000.0,
                                              "gear_feed_distance": 0.0,
                                              "far_chunk": 0.0,
                                              "tip_form": "attached",
                                              "purge_cmd": "",
                                              "sensor_stop": "mcu"}}
        assert swap.tip_form_status == {"extruder2": "attached"}
        assert swap.purge_cmd_effective == {"extruder2": ""}
        assert swap.jobs == {}
        assert swap.afc is rig.afc
        assert swap.gcode is rig.gcode
        assert swap.logger is rig.logger
        assert swap.reactor is rig.reactor
        assert rig.logger.messages == []

    def test_dock_timeout_is_read_with_the_reference_limits(self) -> None:
        rig = make_swap()
        assert rig.config.float_limits["dock_timeout"] == {"minval": 1.0, "maxval": 60.0}
        assert rig.config.float_limits["job_timeout"] == {"above": 0.0}
        assert rig.config.float_limits["gear_feed_distance"] == {"minval": 0.0}

    def test_section_values(self) -> None:
        rig = make_swap({"enabled": False, "extruders": " extruder2 ,extruder3,",
                         "dock_command": "DOCK_{EXTRUDER}", "dock_timeout": 12.5,
                         "job_timeout": 90, "feed_position": "forward",
                         "forward_distance": 120, "forward_speed": 250,
                         "forward_accel": 9000})
        swap = rig.swap
        assert swap.enabled is False
        assert swap.extruders == ["extruder2", "extruder3"]
        assert swap.dock_command == "DOCK_{EXTRUDER}"
        assert swap.dock_timeout == 12.5
        assert swap.job_timeout == 90.0
        expected = {"feed_position": "forward", "forward_distance": 120.0,
                    "forward_speed": 250.0, "forward_accel": 9000.0,
                    "gear_feed_distance": 0.0, "far_chunk": 0.0, "tip_form": "attached",
                    "purge_cmd": "", "sensor_stop": "mcu"}
        assert swap.options == {"extruder2": expected, "extruder3": expected}

    def test_per_extruder_keys_override_the_section_for_that_extruder_only(self) -> None:
        rig = make_swap({"extruders": "extruder2, extruder3",
                         "feed_position_extruder3": "forward",
                         "forward_distance_extruder3": 80,
                         "forward_speed_extruder3": 200,
                         "forward_accel_extruder3": 5000})
        assert rig.swap.options["extruder2"] == {"feed_position": "docked",
                                                 "forward_distance": 150.0,
                                                 "forward_speed": 500.0,
                                                 "forward_accel": 20000.0,
                                                 "gear_feed_distance": 0.0,
                                                 "far_chunk": 0.0,
                                                 "tip_form": "attached",
                                                 "purge_cmd": "",
                                                 "sensor_stop": "mcu"}
        assert rig.swap.options["extruder3"] == {"feed_position": "forward",
                                                 "forward_distance": 80.0,
                                                 "forward_speed": 200.0,
                                                 "forward_accel": 5000.0,
                                                 "gear_feed_distance": 0.0,
                                                 "far_chunk": 0.0,
                                                 "tip_form": "attached",
                                                 "purge_cmd": "",
                                                 "sensor_stop": "mcu"}

    def test_extruders_is_required(self) -> None:
        rig = SwapRig()
        with pytest.raises(configparser.Error) as exc_info:
            AFCParkedSwap(SwapConfig(rig.printer, {}))
        assert "extruders" in str(exc_info.value)

    def test_an_empty_extruder_list_is_a_config_error(self) -> None:
        rig = SwapRig()
        with pytest.raises(configparser.Error) as exc_info:
            AFCParkedSwap(SwapConfig(rig.printer, {"extruders": " , "}))
        assert str(exc_info.value) == ("[AFC_parked_swap] extruders must name at least one AFC "
                                       "extruder")

    def test_registers_the_four_commands_with_their_help(self) -> None:
        rig = make_swap()
        swap = rig.swap
        assert rig.gcode.commands == {
            "CHANGE_TOOL_PARKED": swap.cmd_CHANGE_TOOL_PARKED,
            "CHANGE_TOOL_PARKED_FINISH": swap.cmd_CHANGE_TOOL_PARKED_FINISH,
            "AFC_PARKED_SWAP_STATUS": swap.cmd_AFC_PARKED_SWAP_STATUS,
            "AFC_PARKED_SWAP_CANCEL": swap.cmd_AFC_PARKED_SWAP_CANCEL,
        }
        assert rig.gcode.descriptions == {
            "CHANGE_TOOL_PARKED": "Release a head's lane, dock the head and swap lanes parked",
            "CHANGE_TOOL_PARKED_FINISH": "Finish a parked lane swap at the head's next pick",
            "AFC_PARKED_SWAP_STATUS": "Report the parked swap job of each extruder",
            "AFC_PARKED_SWAP_CANCEL": "Stop running parked swap jobs",
        }

    def test_registers_its_event_handlers(self) -> None:
        rig = make_swap()
        swap = rig.swap
        handlers = rig.printer._event_handlers
        assert handlers["klippy:ready"] == [swap._handle_ready]
        assert handlers["klippy:disconnect"] == [swap._handle_disconnect]
        assert handlers["extruder:activate_extruder"] == [swap._handle_activate_extruder]
        assert "pause_resume:pause" not in handlers


class TestReadOptions:
    def test_reads_the_section_values_when_the_extruder_has_no_key(self) -> None:
        rig = make_swap()
        defaults = {"feed_position": "forward", "forward_distance": 10.0, "forward_speed": 20.0,
                    "forward_accel": 30.0, "gear_feed_distance": 2.0, "far_chunk": 90.0,
                    "tip_form": "docked", "purge_cmd": "AFC_PARKED_SWAP_PURGE",
                    "sensor_stop": "chunks"}
        assert rig.swap._read_options(rig.config, "extruder9", defaults) == defaults

    def test_sensor_stop_for_the_section_and_for_one_extruder(self) -> None:
        rig = make_swap({"extruders": "extruder2, extruder3", "sensor_stop": "chunks",
                         "sensor_stop_extruder3": "mcu"})
        assert rig.swap.options["extruder2"]["sensor_stop"] == "chunks"
        assert rig.swap.options["extruder3"]["sensor_stop"] == "mcu"

    def test_an_unknown_sensor_stop_is_a_config_error(self) -> None:
        rig = SwapRig()
        with pytest.raises(configparser.Error) as exc_info:
            make_swap({"sensor_stop_extruder2": "host"}, rig)
        assert str(exc_info.value) == ("[AFC_parked_swap] sensor_stop for extruder2 must be "
                                       "mcu or chunks, not host")

    def test_an_unknown_feed_position_is_a_config_error(self) -> None:
        rig = SwapRig()
        with pytest.raises(configparser.Error) as exc_info:
            make_swap({"feed_position": "sideways"}, rig)
        assert str(exc_info.value) == ("[AFC_parked_swap] feed_position for extruder2 must be "
                                       "docked or forward, not sideways")

    def test_gear_feed_distance_and_far_chunk_are_read_for_the_section(self) -> None:
        rig = make_swap({"gear_feed_distance": 4.5, "far_chunk": 300})
        assert rig.swap.options["extruder2"]["gear_feed_distance"] == 4.5
        assert rig.swap.options["extruder2"]["far_chunk"] == 300.0
        assert rig.config.float_limits["far_chunk"] == {"minval": 0.0}
        assert rig.config.float_limits["far_chunk_extruder2"] == {"minval": 0.0}
        assert rig.config.float_limits["gear_feed_distance_extruder2"] == {"minval": 0.0}

    def test_gear_feed_distance_and_far_chunk_for_one_extruder(self) -> None:
        rig = make_swap({"extruders": "extruder2, extruder3",
                         "gear_feed_distance_extruder3": 3, "far_chunk_extruder3": 250})
        assert rig.swap.options["extruder2"]["gear_feed_distance"] == 0.0
        assert rig.swap.options["extruder2"]["far_chunk"] == 0.0
        assert rig.swap.options["extruder3"]["gear_feed_distance"] == 3.0
        assert rig.swap.options["extruder3"]["far_chunk"] == 250.0


# Events

class TestHandleReady:
    def test_known_extruder_and_no_tip_object_logs_nothing(self) -> None:
        rig = make_swap()
        rig.swap._handle_ready()
        assert rig.logger.messages == []

    def test_an_extruder_listed_by_its_klipper_name_is_known(self) -> None:
        rig = SwapRig()
        rig.extruder.name = "e2"
        make_swap({"extruders": "extruder2"}, rig)
        rig.swap._handle_ready()
        assert rig.logger.messages == []

    def test_an_unknown_extruder_is_warned_about(self) -> None:
        rig = make_swap({"extruders": "extruder2, extruder7"})
        rig.swap._handle_ready()
        assert rig.logger.messages == [
            ("warning", "AFC_parked_swap: extruder extruder7 is not an AFC extruder, no parked "
                        "swap will run on it")]

    def test_a_tip_forming_temperature_is_warned_about(self) -> None:
        rig = make_swap()
        rig.printer._objects["AFC_form_tip"] = FakeTip(215.0)
        rig.swap._handle_ready()
        assert rig.logger.messages == [
            ("warning", "AFC_parked_swap: [AFC_form_tip] toolchange_temp is 215, so AFC's tip "
                        "forming would set the nozzle temperature. Every parked swap is "
                        "refused while it is set: set toolchange_temp to 0 to leave every "
                        "temperature to the print.")]

    def test_no_warning_when_tip_forming_is_off(self) -> None:
        rig = make_swap()
        rig.afc.form_tip = False
        rig.printer._objects["AFC_form_tip"] = FakeTip(215.0)
        rig.swap._handle_ready()
        assert rig.logger.messages == []

    def test_no_warning_when_the_tip_is_formed_by_a_macro_of_the_users(self) -> None:
        rig = make_swap()
        rig.afc.form_tip_cmd = "SNAPMAKER_MOVE_THEN_UNLOAD"
        rig.printer._objects["AFC_form_tip"] = FakeTip(215.0)
        rig.swap._handle_ready()
        assert rig.logger.messages == []

    def test_a_tip_forming_temperature_of_zero_is_not_warned_about(self) -> None:
        rig = make_swap()
        rig.printer._objects["AFC_form_tip"] = FakeTip(0.0)
        rig.swap._handle_ready()
        assert rig.logger.messages == []


class TestTipTemperatureRefusal:
    REASON = ("[AFC_form_tip] toolchange_temp is 215, so AFC's tip forming would set the "
              "nozzle temperature")

    def test_no_tip_section(self) -> None:
        rig = make_swap()
        assert rig.swap._tip_temperature_refusal() == ""

    def test_a_tip_temperature_of_afcs_own_routine(self) -> None:
        rig = make_swap()
        rig.printer._objects["AFC_form_tip"] = FakeTip(215.0)
        assert rig.swap._tip_temperature_refusal() == self.REASON

    def test_no_tip_temperature(self) -> None:
        rig = make_swap()
        rig.printer._objects["AFC_form_tip"] = FakeTip(0.0)
        assert rig.swap._tip_temperature_refusal() == ""

    def test_tip_forming_switched_off(self) -> None:
        rig = make_swap()
        rig.afc.form_tip = False
        rig.printer._objects["AFC_form_tip"] = FakeTip(215.0)
        assert rig.swap._tip_temperature_refusal() == ""

    def test_a_tip_formed_by_a_macro_of_the_users(self) -> None:
        rig = make_swap()
        rig.afc.form_tip_cmd = "SNAPMAKER_MOVE_THEN_UNLOAD"
        rig.printer._objects["AFC_form_tip"] = FakeTip(215.0)
        assert rig.swap._tip_temperature_refusal() == ""

    def test_the_swap_is_refused_and_nothing_moves_or_heats(self) -> None:
        rig = make_swap()
        tip = FakeTip(0.0)
        rig.printer._objects["AFC_form_tip"] = tip
        # Set after start-up, as SET_TIP_FORMING would
        tip.toolchange_temp = 215.0
        rig.swap.cmd_CHANGE_TOOL_PARKED(FakeGcmd(TOOL="5"))  # type: ignore[arg-type]
        assert rig.logger.messages == [refused(self.REASON)]
        assert rig.events == []
        assert rig.job().result == "refused"
        # The stock tool change does the swap: AFC still has lane4 in the head
        assert rig.extruder.lane_loaded == "lane4"
        assert rig.old.status == AFCLaneState.TOOLED
        assert "afc.do_tool_cut_tip_form" not in rig.names()
        assert_no_heater_write(rig)


class TestHandleDisconnect:
    def test_a_running_job_is_told_to_stop_and_its_unit_aborted(self) -> None:
        rig = released()
        rig.swap._handle_disconnect()
        assert rig.job().stop_reason == "Klipper disconnected"
        assert rig.unit.aborted == ["lane4"]
        assert rig.logger.messages == []

    def test_a_job_that_is_not_running_is_left_alone(self) -> None:
        rig = ready()
        rig.swap._handle_disconnect()
        assert rig.job().stop_reason == ""
        assert rig.unit.aborted == []
        assert rig.job().phase == "ready"


class TestHandleActivateExtruder:
    def test_another_head_picked_leaves_a_running_job_alone(self) -> None:
        rig = released()
        other = add_other_head(rig)
        rig.pick(other)
        job = rig.job()
        assert job.stop_reason == ""
        assert job.running is True
        assert rig.unit.aborted == []
        assert rig.afc.error.lane_failures == []

    def test_the_jobs_head_picked_while_it_runs_waits_for_the_job(self) -> None:
        rig = released()
        job_ends_at(rig, 101.0)
        rig.pick(rig.extruder)
        job = rig.job()
        assert rig.reactor.pauses == [0.25] * 4
        assert job.picked is True
        assert job.stop_reason == ""
        assert rig.unit.aborted == []
        assert rig.afc.error.lane_failures == []
        assert (job.phase, job.result, job.error) == ("cancelled", "cancelled", waited_pick(1))
        assert rig.logger.messages == [WAIT_LOG, READY_LOG, closed_log(waited_pick(1))]

    def test_a_second_event_during_the_wait_starts_no_second_wait(self) -> None:
        rig = released()

        def step() -> None:
            # Klipper sends the event again while the first handler is still waiting
            rig.printer.send_event("extruder:activate_extruder")
            if rig.reactor.now >= 100.5:
                rig.reactor.run_callbacks()

        rig.reactor.on_pause = step
        rig.pick(rig.extruder)
        assert rig.reactor.pauses == [0.25, 0.25]
        assert rig.logger.messages == [WAIT_LOG, READY_LOG, closed_log(waited_pick(0))]
        assert rig.job().result == "cancelled"

    def test_the_jobs_head_picked_while_ready_closes_the_job(self) -> None:
        rig = ready()
        rig.pick(rig.extruder)
        job = rig.job()
        assert (job.phase, job.result, job.error) == ("cancelled", "cancelled", NO_FINISH_PICK)
        assert rig.logger.messages == [closed_log(NO_FINISH_PICK)]
        assert rig.afc.error.lane_failures == []

    def test_a_ready_job_whose_head_is_still_docked_stays_ready(self) -> None:
        rig = ready()
        rig.printer.send_event("extruder:activate_extruder")
        assert rig.job().phase == "ready"
        assert rig.logger.messages == []

    def test_the_finishs_own_pick_is_not_a_foreign_pick(self) -> None:
        rig = ready()
        rig.job().docked = False
        rig.pick(rig.extruder)
        assert rig.job().phase == "ready"
        assert rig.logger.messages == []

    def test_a_refusal_record_has_no_head_to_look_at(self) -> None:
        rig = make_swap({"enabled": True})
        rig.swap._refuse("why", "extruder2", rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.clear()
        rig.printer.send_event("extruder:activate_extruder")
        assert rig.job().result == "refused"
        assert rig.logger.messages == []

    def test_a_job_that_already_ended_is_not_touched_by_a_pick(self) -> None:
        rig = ready()
        rig.job().phase = "done"
        rig.pick(rig.extruder)
        assert rig.job().phase == "done"
        assert rig.logger.messages == []


class TestPickedWhileRunning:
    def test_waits_then_closes_a_job_that_ended_good_after_a_docked_feed(self) -> None:
        rig = released()
        job = rig.job()
        job_ends_at(rig, 103.0)
        rig.swap._picked_while_running(job, gcmd=GCMD)
        assert rig.reactor.pauses == [0.25] * 12
        # The lanes left out of the head are unsynced again, as AFC's handler does
        assert rig.events == PULL_BACK_EVENTS + FEED_EVENTS + [LED_EVENT] + UNSYNC_EVENTS
        assert rig.logger.messages == [WAIT_LOG, READY_LOG, closed_log(waited_pick(3))]
        assert (job.phase, job.result, job.error) == ("cancelled", "cancelled", waited_pick(3))
        assert job.picked is True
        assert job.running is False
        # The job was neither stopped nor failed, and nothing paused
        assert job.stop_reason == ""
        assert rig.unit.aborted == []
        assert rig.afc.error.lane_failures == []
        assert rig.afc.error.afc_errors == []
        assert rig.scripts() == []
        # The stock change that is picking goes on from the prestaged lane
        assert rig.extruder.lane_loaded is None
        assert (rig.old.status, rig.old.tool_loaded) == (AFCLaneState.NONE, False)
        assert (rig.new.status, rig.new.tool_loaded) == (AFCLaneState.LOADED, False)
        assert (rig.old.need_purge, rig.new.need_purge) == (False, False)
        assert rig.swap._active_job("extruder2", gcmd=GCMD) is None

    def test_waits_then_closes_after_a_pull_back_only(self) -> None:
        rig = released({"feed_position": "forward"})
        job = rig.job()
        job_ends_at(rig, 100.5)
        rig.swap._picked_while_running(job, gcmd=GCMD)
        assert rig.reactor.pauses == [0.25, 0.25]
        assert rig.events == PULL_BACK_EVENTS + [LED_EVENT] + UNSYNC_EVENTS
        assert rig.logger.messages == [WAIT_LOG, READY_LOG, closed_log(waited_pick(0))]
        assert job.result == "cancelled"
        assert rig.afc.error.lane_failures == []
        # The stock change goes on from an empty head
        assert rig.extruder.lane_loaded is None
        assert (rig.new.status, rig.new.tool_loaded) == (AFCLaneState.LOADED, False)

    def test_a_lane_left_half_way_is_unsynced_too(self) -> None:
        # The release wrote lane4 out of the head: neither lane is the head's
        rig = released()
        rig.unit.pull_back_result = (False, "timeout")
        job = rig.job()
        job_ends_at(rig, 100.25)
        rig.swap._picked_while_running(job, gcmd=GCMD)
        unsyncs = [event for event in rig.events if event[0] == "lane.unsync_to_extruder"]
        assert unsyncs == UNSYNC_EVENTS
        assert rig.extruder.lane_loaded is None
        assert rig.old.status == AFCLaneState.TOOL_UNLOADING

    def test_a_lane_the_head_has_loaded_stays_synced(self) -> None:
        rig = released()
        rig.unit.pull_back_result = (False, "timeout")
        job = rig.job()
        job_ends_at(rig, 100.25)
        # Loaded by hand while the job ran
        rig.extruder.lane_loaded = "lane4"
        rig.swap._picked_while_running(job, gcmd=GCMD)
        unsyncs = [event for event in rig.events if event[0] == "lane.unsync_to_extruder"]
        assert unsyncs == [("lane.unsync_to_extruder", "lane5")]

    def test_a_job_that_fails_during_the_wait_is_only_logged(self) -> None:
        rig = released()
        rig.unit.feed_result = (False, "contact")
        job = rig.job()
        job_ends_at(rig, 100.25)
        rig.swap._picked_while_running(job, gcmd=GCMD)
        assert rig.reactor.pauses == [0.25]
        assert (job.phase, job.result, job.error) == ("failed", "failed",
                                                      "feed of lane5: contact")
        assert rig.logger.messages == [
            WAIT_LOG, failed_log("feed of lane5: contact"),
            pick_report("feed of lane5: contact", FEED_FAILED_TEXT)]
        # No lane error: the tool change under way goes on from the true state
        assert rig.afc.error.lane_failures == []
        assert rig.afc.error_state is False
        assert rig.new.status == AFCLaneState.TOOL_LOADING
        assert rig.afc.afc_stats.load_errors == [rig.afc]
        assert (job.report_at_finish, job.reported) == (False, True)
        assert LED_EVENT in rig.events

    def test_a_job_past_its_budget_is_stopped_and_logged(self) -> None:
        rig = released({"job_timeout": 1.0})
        job = rig.job()
        reason = "the background job did not end within 1s"

        def step() -> None:
            if job.stop_reason:
                rig.reactor.run_callbacks()

        rig.unit.pull_back_script = stop_aware((True, ""), lambda: None)
        rig.reactor.on_pause = step
        rig.swap._picked_while_running(job, gcmd=GCMD)
        assert rig.reactor.pauses == [0.25, 0.25, 0.25, 0.25, 0.05]
        assert (job.phase, job.result, job.error) == ("failed", "failed", reason)
        assert rig.logger.messages == [WAIT_LOG, failed_log(reason),
                                       pick_report(reason, PULL_BACK_FAILED_TEXT)]
        assert rig.afc.error.lane_failures == []
        assert rig.afc.afc_stats.unload_errors == [rig.afc]
        assert rig.extruder.lane_loaded is None

    def test_a_unit_that_never_stops_is_logged_while_still_running(self) -> None:
        rig = released({"job_timeout": 1.0})
        job = rig.job()
        rig.swap._picked_while_running(job, gcmd=GCMD)
        assert job.running is True
        assert job.phase == "failed"
        assert (job.report_at_finish, job.reported) == (False, True)
        assert LED_EVENT not in rig.events
        assert rig.afc.error.lane_failures == []
        assert rig.logger.messages == [
            WAIT_LOG, ("error", "Parked swap on extruder2: the background job is still "
                                "running after 11s, the tool change goes on")]
        # The job ending later reports nothing more
        rig.reactor.on_pause = None
        rig.reactor.run_callbacks()
        assert job.report_at_finish is False

    def test_a_cancelled_print_stops_the_wait_at_once(self) -> None:
        rig = released()
        job = rig.job()

        def cancel_then_end() -> None:
            if not job.stop_reason:
                rig.printer.send_event("pause_resume:cancel")
                return
            rig.reactor.run_callbacks()

        rig.unit.pull_back_script = stop_aware((True, ""), lambda: None)
        rig.reactor.on_pause = cancel_then_end
        rig.swap._picked_while_running(job, gcmd=GCMD)
        assert rig.reactor.pauses == [0.25, 0.05]
        assert (job.phase, job.result) == ("cancelled", "cancelled")
        assert job.print_cancelled is True
        assert rig.afc.error.lane_failures == []
        assert rig.logger.messages[-1] == (
            "info", "Parked swap on extruder2: parked swap cancelled in the background: the "
                    "print was cancelled\n" + PULL_BACK_FAILED_TEXT)


class TestCloseReadyJob:
    def test_closes_the_record_and_leaves_afcs_state(self) -> None:
        rig = ready()
        rig.swap._close_ready_job(rig.job(), "because", gcmd=GCMD)
        job = rig.job()
        assert (job.phase, job.result, job.error) == ("cancelled", "cancelled", "because")
        assert rig.logger.messages == [closed_log("because")]
        # Still the prestaged state: nothing claims the lane is in the head
        assert rig.extruder.lane_loaded is None
        assert rig.new.tool_loaded is False
        assert rig.new.need_purge is False
        assert rig.new.status == AFCLaneState.LOADED
        # Only the light the background pull-back owed is set
        assert rig.events == [LED_EVENT]
        assert rig.job().led_pending is False


class TestFlushLeds:
    def test_sets_the_owed_light_once(self) -> None:
        rig = ready()
        job = rig.job()
        assert job.led_pending is True
        rig.swap._flush_leds(job, gcmd=GCMD)
        rig.swap._flush_leds(job, gcmd=GCMD)
        assert rig.events == [LED_EVENT]
        assert job.led_pending is False

    def test_nothing_owed(self) -> None:
        rig = released()
        rig.swap._flush_leds(rig.job(), gcmd=GCMD)
        assert rig.events == []

    def test_a_lane_loaded_again_since_keeps_its_own_light(self) -> None:
        rig = ready()
        rig.old.tool_loaded = True
        rig.swap._flush_leds(rig.job(), gcmd=GCMD)
        assert rig.events == []
        assert rig.job().led_pending is False


class TestHandlePrintCancel:
    def test_a_running_job_is_stopped_at_once_and_told_the_print_was_cancelled(self) -> None:
        rig = released()
        rig.printer.send_event("pause_resume:cancel")
        job = rig.job()
        assert (job.cancelled, job.print_cancelled) == (True, True)
        assert job.stop_reason == "the print was cancelled"
        assert rig.unit.aborted == ["lane4"]
        assert rig.logger.messages == []

    def test_a_job_that_is_not_running_is_left_alone(self) -> None:
        rig = ready()
        rig.swap._handle_print_cancel()
        job = rig.job()
        assert (job.cancelled, job.print_cancelled, job.stop_reason) == (False, False, "")
        assert rig.unit.aborted == []
        assert job.phase == "ready"

    def test_it_listens_for_the_cancel_sent_before_cancel_print(self) -> None:
        rig = make_swap()
        assert rig.printer._event_handlers["pause_resume:cancel"] == [
            rig.swap._handle_print_cancel]


class TestPrestageBlocksHub:
    def test_a_clear_hub(self) -> None:
        rig = make_swap()
        assert rig.swap._prestage_blocks_hub(rig.new) is False  # type: ignore[arg-type]

    def test_an_occupied_hub(self) -> None:
        rig = make_swap()
        rig.hub.state = True
        assert rig.swap._prestage_blocks_hub(rig.new) is True  # type: ignore[arg-type]

    def test_a_direct_lane_does_not_load_through_it(self) -> None:
        rig = make_swap()
        rig.hub.state = True
        rig.new.direct = True
        assert rig.swap._prestage_blocks_hub(rig.new) is False  # type: ignore[arg-type]

    def test_a_lane_without_a_hub(self) -> None:
        rig = make_swap()
        rig.new.hub_obj = None
        assert rig.swap._prestage_blocks_hub(rig.new) is False  # type: ignore[arg-type]


class TestCloseWithoutFinish:
    def test_a_prestage_behind_a_clear_hub_is_closed_as_it_is(self) -> None:
        rig = ready()
        assert rig.job().prestaged is True
        rig.swap._close_without_finish(rig.job(), "because", True, gcmd=GCMD)
        assert rig.job().result == "cancelled"
        assert rig.logger.messages == [closed_log("because")]
        assert "unit.pull_back" not in rig.names()

    def test_a_lane_not_fed_is_closed_as_it_is_even_with_the_hub_occupied(self) -> None:
        rig = ready({"feed_position": "forward"})
        rig.hub.state = True
        assert rig.job().prestaged is False
        rig.swap._close_without_finish(rig.job(), "because", True, gcmd=GCMD)
        assert rig.logger.messages == [closed_log("because")]
        assert "unit.pull_back" not in rig.names()

    def test_inline_the_lane_is_pulled_back_then_the_job_closed(self) -> None:
        rig = occupied()
        rig.swap._close_without_finish(rig.job(), "because", True, gcmd=GCMD)
        job = rig.job()
        assert (job.phase, job.result, job.error) == ("cancelled", "cancelled",
                                                      "because" + PULLED_BACK)
        assert rig.events == UNSTAGE_EVENTS + [LED_EVENT]
        assert rig.logger.messages == [closed_log("because" + PULLED_BACK)]
        assert rig.hub.state is False
        assert (job.running, job.prestaged) == (False, False)

    def test_inline_a_pull_back_that_fails_is_recorded(self) -> None:
        rig = occupied()
        rig.unit.pull_back_script = None
        rig.unit.pull_back_result = (False, "jam")
        rig.swap._close_without_finish(rig.job(), "because", True, gcmd=GCMD)
        job = rig.job()
        assert (job.phase, job.result) == ("failed", "failed")
        assert job.error == "lane5 could not be pulled back: jam"
        assert rig.hub.state is True

    def test_otherwise_the_lane_is_pulled_back_in_the_background(self) -> None:
        rig = occupied()
        rig.swap._close_without_finish(rig.job(), "because", False, gcmd=GCMD)
        job = rig.job()
        assert (job.running, job.phase, job.close_reason) == (True, "pull_back", "because")
        assert rig.events == [("register_callback",)]
        rig.reactor.run_callbacks()
        assert job.result == "cancelled"
        assert job.error == "because" + PULLED_BACK


class TestUnstage:
    def test_the_unit_pulls_the_lane_back_and_it_is_in_its_unit_again(self) -> None:
        rig = occupied()
        job = rig.job()
        assert rig.swap._unstage(job) == ""
        assert rig.events == UNSTAGE_EVENTS
        assert job.active_lane is rig.new
        assert job.prestaged is False
        assert (rig.new.status, rig.new.tool_loaded) == (AFCLaneState.LOADED, False)
        assert rig.extruder.lane_loaded is None
        assert rig.logger.messages == []

    def test_a_unit_that_cannot_is_stopped(self) -> None:
        rig = occupied()
        rig.unit.pull_back_script = None
        rig.unit.pull_back_result = (False, "jam")
        assert rig.swap._unstage(rig.job()) == "jam"
        assert rig.unit.aborted == ["lane5"]
        assert rig.job().prestaged is True
        assert "afc.save_vars" not in rig.names()

    def test_a_stop_gives_the_stop_reason(self) -> None:
        rig = occupied()
        job = rig.job()
        rig.unit.pull_back_script = stop_aware((True, ""), lambda: setattr(
            rig.printer, "shutdown", True))
        assert rig.swap._unstage(job) == "the printer shut down"

    def test_a_unit_that_raises_is_a_failure_not_a_crash(self) -> None:
        rig = occupied()

        def explode(*args: Any) -> Tuple[bool, str]:
            raise RuntimeError("link down")

        rig.unit.pull_back_script = explode
        assert rig.swap._unstage(rig.job()) == "unexpected error: link down"
        assert rig.unit.aborted == ["lane5"]
        level, text = rig.logger.messages[0]
        assert level == "debug"
        assert text.startswith("Parked swap: pulling lane5 back raised:\nTraceback")


class TestUnstageFailed:
    def test_records_it_and_says_the_hub_stays_occupied(self) -> None:
        rig = occupied()
        rig.swap._unstage_failed(rig.job(), "jam", gcmd=GCMD)
        job = rig.job()
        assert (job.phase, job.result, job.error) == ("failed", "failed",
                                                      "lane5 could not be pulled back: jam")
        assert (job.report_at_finish, job.reported) == (False, True)
        assert rig.events == [LED_EVENT]
        assert rig.logger.messages == [
            ("error", "Parked swap on extruder2: lane5 could not be pulled back: jam. Its "
                      "filament is past the hub, so a tool change through that hub stops "
                      "with AFC's hub error until it is pulled back.")]
        assert rig.afc.error.lane_failures == []


class TestStartUnstage:
    def test_the_job_runs_again_and_a_greenlet_is_queued(self) -> None:
        rig = occupied()
        rig.swap._start_unstage(rig.job(), "because")
        job = rig.job()
        assert (job.running, job.phase, job.close_reason) == (True, "pull_back", "because")
        assert rig.events == [("register_callback",)]
        assert len(rig.reactor.callbacks) == 1
        assert rig.logger.messages == [
            ("info", "Parked swap on extruder2: because, pulling lane5 back to its unit")]
        # A later swap on the head or the unit is refused while it runs
        assert rig.swap._active_job("extruder2", gcmd=GCMD) is job


class TestRunUnstage:
    def test_a_good_pull_back_closes_the_job(self) -> None:
        rig = occupied()
        rig.swap._start_unstage(rig.job(), "because")
        rig.clear()
        rig.reactor.run_callbacks()
        job = rig.job()
        assert (job.running, job.result, job.error) == (False, "cancelled",
                                                        "because" + PULLED_BACK)
        assert rig.events == UNSTAGE_EVENTS + [LED_EVENT]

    def test_a_failed_pull_back_is_recorded(self) -> None:
        rig = occupied()
        rig.unit.pull_back_script = None
        rig.unit.pull_back_result = (False, "jam")
        rig.swap._start_unstage(rig.job(), "because")
        rig.reactor.run_callbacks()
        job = rig.job()
        assert (job.running, job.result) == (False, "failed")
        assert job.error == "lane5 could not be pulled back: jam"

    def test_the_job_ends_whatever_happens(self) -> None:
        rig = occupied()
        job = rig.job()

        def broken(job: Any) -> str:
            raise RuntimeError("logger gone")

        rig.swap._unstage = broken  # type: ignore[method-assign]
        job.running = True
        with pytest.raises(RuntimeError):
            rig.swap._run_unstage(job)
        assert job.running is False


class TestClosingAJobWithALaneBehindAnOccupiedHub:
    def test_a_stray_pick_pulls_the_lane_back_before_the_stock_change_looks(self) -> None:
        rig = occupied()
        rig.pick(rig.extruder)
        job = rig.job()
        reason = "extruder2 was picked up without CHANGE_TOOL_PARKED_FINISH" + PULLED_BACK
        assert (job.result, job.error) == ("cancelled", reason)
        # TOOL_LOAD's own check now finds the hub clear
        assert rig.hub.state is False
        assert rig.events == [LED_EVENT] + UNSTAGE_EVENTS

    def test_a_second_event_during_that_pull_back_starts_no_second_one(self) -> None:
        rig = SwapRig()
        occupied(rig=rig)

        def pull_back(lane: Any, extruder: Any, should_stop: Any) -> Tuple[bool, str]:
            # Klipper sends the event again while the lane is being pulled back
            rig.printer.send_event("extruder:activate_extruder")
            rig.hub.state = False
            return True, ""

        rig.unit.pull_back_script = pull_back
        rig.pick(rig.extruder)
        assert rig.names().count("unit.pull_back") == 1
        assert rig.job().picked is True
        assert rig.job().result == "cancelled"

    def test_a_pick_that_waited_for_the_job_pulls_it_back_too(self) -> None:
        rig = SwapRig()
        occupied(rig=rig)
        job = rig.job()
        # Put back as it was before the job ended, then pick while it runs
        job.phase = "feed"
        job.running = True
        rig.reactor.register_callback(lambda eventtime: (
            setattr(job, "running", False), setattr(job, "phase", "ready")))
        rig.clear()
        job_ends_at(rig, 100.25)
        rig.pick(rig.extruder)
        assert job.result == "cancelled"
        assert job.error == waited_pick(0) + PULLED_BACK
        assert rig.hub.state is False

    def test_a_pick_during_the_background_pull_back_waits_for_it(self) -> None:
        rig = occupied()
        rig.swap.cmd_AFC_PARKED_SWAP_CANCEL(FakeGcmd())  # type: ignore[arg-type]
        job = rig.job()
        assert job.running is True
        rig.clear()
        job_ends_at(rig, 100.25)
        rig.pick(rig.extruder)
        # Closed by the pull-back, the pick adds nothing
        assert (job.running, job.result) == (False, "cancelled")
        assert job.error == "cancelled by AFC_PARKED_SWAP_CANCEL" + PULLED_BACK
        assert rig.hub.state is False
        assert [message for message in rig.logger.messages if "closed" in message[1]] == [
            closed_log("cancelled by AFC_PARKED_SWAP_CANCEL" + PULLED_BACK)]

    def test_a_finish_for_another_lane_pulls_it_back_in_the_background(self) -> None:
        rig = SwapRig()
        lane6 = rig.add_lane("lane6", "T6")
        occupied(rig=rig)
        rig.swap.finish(lane6, gcmd=GCMD)  # type: ignore[arg-type]
        job = rig.job()
        assert (job.running, job.phase) == (True, "pull_back")
        assert rig.logger.messages[-1] == (
            "info", "CHANGE_TOOL_PARKED_FINISH: no parked swap to finish for lane6, the tool "
                    "change does the swap")
        rig.reactor.run_callbacks()
        assert job.result == "cancelled"
        assert rig.hub.state is False


class TestReadyJobStale:
    def test_a_docked_empty_head_is_not_stale(self) -> None:
        rig = ready()
        assert rig.extruder.lane_loaded is None
        assert rig.swap._ready_job_stale(rig.job()) is False

    def test_a_head_on_the_shuttle_is_stale(self) -> None:
        rig = ready()
        rig.extruder.park_detector_obj.state = "ACTIVATE"
        assert rig.swap._ready_job_stale(rig.job()) is True

    def test_a_lane_loaded_into_the_docked_head_since_is_stale(self) -> None:
        rig = ready()
        rig.extruder.lane_loaded = "lane4"
        assert rig.swap._ready_job_stale(rig.job()) is True

    def test_the_jobs_own_lane_loaded_by_a_tool_change_is_stale_too(self) -> None:
        rig = ready({"feed_position": "forward"})
        rig.extruder.lane_loaded = "lane5"
        assert rig.swap._ready_job_stale(rig.job()) is True


# Lookups

class TestExtruderKey:
    def test_found_by_its_afc_name(self) -> None:
        rig = SwapRig()
        rig.extruder.th_extruder_name = "klipper2"
        make_swap({"extruders": "extruder2"}, rig)
        assert rig.swap._extruder_key(rig.extruder) == "extruder2"  # type: ignore[arg-type]

    def test_found_by_its_klipper_name(self) -> None:
        rig = SwapRig()
        rig.extruder.name = "e2"
        make_swap({"extruders": "extruder2"}, rig)
        assert rig.swap._extruder_key(rig.extruder) == "extruder2"  # type: ignore[arg-type]

    def test_not_listed(self) -> None:
        rig = make_swap({"extruders": "extruder3"})
        assert rig.swap._extruder_key(rig.extruder) is None  # type: ignore[arg-type]


class TestUnitMethod:
    def test_found_on_the_unit_object(self) -> None:
        rig = make_swap()
        assert rig.swap._unit_method(rig.unit, "parked_swap_feed") == rig.unit.parked_swap_feed

    def test_an_attribute_that_is_not_callable_does_not_count(self) -> None:
        rig = make_swap()
        unit = FakeUnit(rig.events, "Other_1", "Other")
        unit.parked_swap_feed = "not a method"  # type: ignore[attr-defined]
        assert rig.swap._unit_method(unit, "parked_swap_feed") is None

    def test_no_method_and_no_adapter(self) -> None:
        rig = make_swap()
        unit = FakeUnit(rig.events, "Other_1", "Other")
        assert "Other" not in BUILTIN_ADAPTERS
        assert rig.swap._unit_method(unit, "parked_swap_feed") is None

    def test_a_unit_without_a_type_has_no_adapter(self) -> None:
        rig = make_swap()
        unit = FakeUnit(rig.events, "Other_1", "Other")
        del unit.type
        assert rig.swap._unit_method(unit, "parked_swap_feed") is None

    def test_a_built_in_adapter_is_called_with_the_module_and_the_unit(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_swap()
        unit = FakeUnit(rig.events, "Other_1", "Other")
        seen: List[Any] = []

        def adapter(*args: Any) -> Tuple[bool, str]:
            seen.append(args)
            return True, "adapted"

        monkeypatch.setitem(BUILTIN_ADAPTERS, "Other", {"parked_swap_feed": adapter})
        method = rig.swap._unit_method(unit, "parked_swap_feed")
        assert method is not None
        assert method("lane", "extruder") == (True, "adapted")
        assert seen == [(rig.swap, unit, "lane", "extruder")]
        assert rig.swap._unit_method(unit, "parked_swap_pull_back") is None


class TestUnitAble:
    def test_both_methods(self) -> None:
        rig = make_swap()
        assert rig.swap._unit_able(TwoMethodUnit(rig.events)) is True

    def test_the_feed_alone_is_not_enough(self) -> None:
        rig = make_swap()
        unit = FakeUnit(rig.events, "Half_1", "Half")
        unit.parked_swap_feed = lambda *args: (True, "")  # type: ignore[attr-defined]
        assert rig.swap._unit_able(unit) is False

    def test_the_pull_back_alone_is_not_enough(self) -> None:
        rig = make_swap()
        unit = FakeUnit(rig.events, "Half_1", "Half")
        unit.parked_swap_pull_back = lambda *args: (True, "")  # type: ignore[attr-defined]
        assert rig.swap._unit_able(unit) is False


class TestActiveJob:
    def test_no_record(self) -> None:
        rig = make_swap()
        assert rig.swap._active_job("extruder2", gcmd=GCMD) is None

    def test_a_running_job(self) -> None:
        rig = released()
        assert rig.swap._active_job("extruder2", gcmd=GCMD) is rig.job()

    def test_a_running_job_is_active_whatever_its_phase_says(self) -> None:
        rig = released()
        rig.job().phase = "failed"
        assert rig.swap._active_job("extruder2", gcmd=GCMD) is rig.job()

    def test_a_ready_job_with_its_head_docked(self) -> None:
        rig = ready()
        assert rig.swap._active_job("extruder2", gcmd=GCMD) is rig.job()
        assert rig.logger.messages == []

    def test_a_job_that_ended_is_not_active(self) -> None:
        rig = ready()
        rig.job().phase = "done"
        assert rig.swap._active_job("extruder2", gcmd=GCMD) is None

    def test_a_ready_job_overtaken_by_a_pick_is_closed(self) -> None:
        rig = ready()
        rig.extruder.park_detector_obj.state = "ACTIVATE"
        assert rig.swap._active_job("extruder2", gcmd=GCMD) is None
        job = rig.job()
        assert (job.phase, job.result, job.error) == ("cancelled", "cancelled", NO_FINISH_USE)
        assert rig.logger.messages == [closed_log(NO_FINISH_USE)]


class TestUnitBusy:
    def test_no_jobs(self) -> None:
        rig = make_swap()
        assert rig.swap._unit_busy(rig.unit, gcmd=GCMD) is False

    def test_the_unit_of_a_jobs_outgoing_lane(self) -> None:
        rig = released()
        other_unit = AbleUnit(rig.events, "BMCU_9")
        rig.new.unit_obj = other_unit
        assert rig.swap._unit_busy(rig.unit, gcmd=GCMD) is True

    def test_the_unit_of_a_jobs_incoming_lane(self) -> None:
        rig = released()
        other_unit = AbleUnit(rig.events, "BMCU_9")
        rig.old.unit_obj = other_unit
        assert rig.swap._unit_busy(rig.unit, gcmd=GCMD) is True

    def test_a_unit_no_job_touches(self) -> None:
        rig = released()
        assert rig.swap._unit_busy(AbleUnit(rig.events, "BMCU_9"), gcmd=GCMD) is False

    def test_a_job_that_ended_frees_its_unit(self) -> None:
        rig = ready()
        rig.job().phase = "done"
        assert rig.swap._unit_busy(rig.unit, gcmd=GCMD) is False


class TestLaneFromGcmd:
    def test_lane_by_name(self) -> None:
        rig = make_swap()
        assert rig.swap._lane_from_gcmd(FakeGcmd(LANE="lane5")) == (  # type: ignore[arg-type]
            rig.new, "")

    def test_tool_number_through_afcs_tool_map(self) -> None:
        rig = make_swap()
        rig.afc.tool_cmds["T3"] = "lane5"
        assert rig.swap._lane_from_gcmd(FakeGcmd(TOOL="3")) == (  # type: ignore[arg-type]
            rig.new, "")

    def test_lane_wins_over_tool(self) -> None:
        rig = make_swap()
        gcmd = FakeGcmd(LANE="lane4", TOOL="5")
        assert rig.swap._lane_from_gcmd(gcmd) == (rig.old, "")  # type: ignore[arg-type]

    def test_neither_given(self) -> None:
        rig = make_swap()
        assert rig.swap._lane_from_gcmd(FakeGcmd()) == (  # type: ignore[arg-type]
            None, "neither LANE nor TOOL was given")

    def test_a_tool_that_is_not_mapped(self) -> None:
        rig = make_swap()
        assert rig.swap._lane_from_gcmd(FakeGcmd(TOOL="3")) == (  # type: ignore[arg-type]
            None, "T3 is not mapped to a lane")

    def test_an_unknown_lane(self) -> None:
        rig = make_swap()
        assert rig.swap._lane_from_gcmd(FakeGcmd(LANE="lane77")) == (  # type: ignore[arg-type]
            None, "lane lane77 is unknown")

    def test_a_tool_mapped_to_a_lane_that_does_not_exist(self) -> None:
        rig = make_swap()
        rig.afc.tool_cmds["T8"] = "lane88"
        assert rig.swap._lane_from_gcmd(FakeGcmd(TOOL="8")) == (  # type: ignore[arg-type]
            None, "lane lane88 is unknown")


class TestPurgeLength:
    def test_absent_is_none(self) -> None:
        rig = make_swap()
        assert rig.swap._purge_length(FakeGcmd()) is None  # type: ignore[arg-type]
        assert rig.afc.error.afc_errors == []

    def test_zero_is_zero_not_absent(self) -> None:
        rig = make_swap()
        length = rig.swap._purge_length(FakeGcmd(PURGE_LENGTH="0.0"))  # type: ignore[arg-type]
        assert length == 0.0
        assert length is not None

    def test_a_leading_equals_sign_is_dropped(self) -> None:
        rig = make_swap()
        assert rig.swap._purge_length(  # type: ignore[arg-type]
            FakeGcmd(PURGE_LENGTH="=35.5")) == 35.5

    def test_not_a_number_is_reported_and_the_default_purge_used(self) -> None:
        rig = make_swap()
        assert rig.swap._purge_length(  # type: ignore[arg-type]
            FakeGcmd(PURGE_LENGTH="lots")) is None
        assert rig.afc.error.afc_errors == [
            ("PURGE_LENGTH must be a numeric value, using the default purge length", False)]


# Commands

class TestCmdChangeToolParked:
    def test_the_engines_line_releases_the_tools_lane(self) -> None:
        # CHANGE_TOOL_PARKED TOOL=3
        rig = make_swap()
        rig.afc.tool_cmds["T3"] = "lane5"
        rig.swap.cmd_CHANGE_TOOL_PARKED(FakeGcmd(TOOL="3"))  # type: ignore[arg-type]
        assert rig.events == RELEASE_EVENTS
        assert rig.logger.messages == [RELEASE_LOG]
        assert rig.job().incoming is rig.new
        assert rig.job().phase == "pull_back"

    def test_the_lane_form_by_hand(self) -> None:
        rig = make_swap()
        rig.swap.cmd_CHANGE_TOOL_PARKED(FakeGcmd(LANE="lane5"))  # type: ignore[arg-type]
        assert rig.events == RELEASE_EVENTS
        assert rig.logger.messages == [RELEASE_LOG]

    def test_lane_wins_when_both_are_given(self) -> None:
        rig = make_swap()
        rig.afc.tool_cmds["T3"] = "lane4"
        rig.swap.cmd_CHANGE_TOOL_PARKED(  # type: ignore[arg-type]
            FakeGcmd(LANE="lane5", TOOL="3"))
        assert rig.job().incoming is rig.new
        assert rig.logger.messages == [RELEASE_LOG]

    def test_an_unmapped_tool_is_a_logged_refusal(self) -> None:
        rig = make_swap()
        rig.swap.cmd_CHANGE_TOOL_PARKED(FakeGcmd(TOOL="3"))  # type: ignore[arg-type]
        assert rig.logger.messages == [refused("T3 is not mapped to a lane")]
        assert rig.events == []
        assert rig.swap.jobs == {}


class TestCmdChangeToolParkedFinish:
    def test_the_engines_line_finishes_with_a_purge_length_of_zero(self) -> None:
        # CHANGE_TOOL_PARKED_FINISH TOOL=3 PURGE_LENGTH=0.0
        rig = SwapRig()
        rig.afc.tool_cmds["T3"] = "lane5"
        ready(rig=rig)
        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(  # type: ignore[arg-type]
            FakeGcmd(TOOL="3", PURGE_LENGTH="0.0"))
        assert rig.events == [LED_EVENT] + docked_finish_events(0.0)
        poop = [event for event in rig.events if event[0] == "afc.do_poop_kick_wipe"]
        assert poop[0][3] == 0.0
        assert poop[0][3] is not None
        assert rig.logger.messages == [FINISH_LOG]
        assert rig.job().result == "ok"

    def test_without_a_purge_length_afcs_default_applies(self) -> None:
        rig = ready()
        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(FakeGcmd(LANE="lane5"))  # type: ignore[arg-type]
        assert rig.events == [LED_EVENT] + docked_finish_events(None)

    def test_lane_wins_when_both_are_given(self) -> None:
        rig = SwapRig()
        rig.afc.tool_cmds["T3"] = "lane4"
        ready(rig=rig)
        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(  # type: ignore[arg-type]
            FakeGcmd(LANE="lane5", TOOL="3", PURGE_LENGTH="12"))
        assert rig.events == [LED_EVENT] + docked_finish_events(12.0)

    def test_an_unmapped_tool_is_a_logged_no_op(self) -> None:
        rig = ready()
        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(  # type: ignore[arg-type]
            FakeGcmd(TOOL="3", PURGE_LENGTH="0.0"))
        assert rig.logger.messages == [
            ("info", "CHANGE_TOOL_PARKED_FINISH: T3 is not mapped to a lane, nothing to "
                     "finish")]
        assert rig.events == []
        assert rig.job().phase == "ready"


class TestCmdAfcParkedSwapStatus:
    def test_reports_every_extruder(self) -> None:
        rig = SwapRig()
        add_other_head(rig)
        released({"extruders": "extruder2, extruder3", "feed_position_extruder3": "forward"},
                 rig)
        gcmd = FakeGcmd()
        rig.swap.cmd_AFC_PARKED_SWAP_STATUS(gcmd)  # type: ignore[arg-type]
        assert gcmd.responses == [
            "AFC_parked_swap enabled: True\n"
            "extruder2: phase=pull_back outgoing=lane4 incoming=lane5 result= "
            "feed_position=docked error=\n"
            "extruder3: phase=idle outgoing=None incoming=None result= "
            "feed_position=forward error="]

    def test_reports_one_extruder(self) -> None:
        rig = make_swap({"extruders": "extruder2, extruder3", "enabled": False})
        gcmd = FakeGcmd(EXTRUDER="extruder3")
        rig.swap.cmd_AFC_PARKED_SWAP_STATUS(gcmd)  # type: ignore[arg-type]
        assert gcmd.responses == [
            "AFC_parked_swap enabled: False\n"
            "extruder3: phase=idle outgoing=None incoming=None result= "
            "feed_position=docked error="]

    def test_an_unknown_extruder_gets_only_the_answer_about_the_name(self) -> None:
        rig = make_swap()
        gcmd = FakeGcmd(EXTRUDER="extruder9")
        rig.swap.cmd_AFC_PARKED_SWAP_STATUS(gcmd)  # type: ignore[arg-type]
        assert gcmd.responses == ["Parked swap: extruder9 is not one of extruder2"]


class TestCmdAfcParkedSwapCancel:
    def test_a_running_job_is_told_to_stop(self) -> None:
        rig = released()
        gcmd = FakeGcmd()
        rig.swap.cmd_AFC_PARKED_SWAP_CANCEL(gcmd)  # type: ignore[arg-type]
        job = rig.job()
        assert job.cancelled is True
        assert job.stop_reason == "cancelled by AFC_PARKED_SWAP_CANCEL"
        assert gcmd.responses == ["Parked swap: stopping the job on extruder2"]
        # The unit is not touched here: the job stops at its next check
        assert rig.unit.aborted == []

    def test_no_record_at_all(self) -> None:
        rig = make_swap()
        gcmd = FakeGcmd()
        rig.swap.cmd_AFC_PARKED_SWAP_CANCEL(gcmd)  # type: ignore[arg-type]
        assert gcmd.responses == ["Parked swap: no job is running"]

    def test_a_ready_job_is_closed_and_its_lane_stays_prestaged(self) -> None:
        rig = ready()
        gcmd = FakeGcmd(EXTRUDER="extruder2")
        rig.swap.cmd_AFC_PARKED_SWAP_CANCEL(gcmd)  # type: ignore[arg-type]
        assert gcmd.responses == ["Parked swap: stopping the job on extruder2"]
        job = rig.job()
        assert (job.phase, job.result, job.error) == (
            "cancelled", "cancelled", "cancelled by AFC_PARKED_SWAP_CANCEL")
        assert rig.logger.messages == [closed_log("cancelled by AFC_PARKED_SWAP_CANCEL")]
        assert rig.unit.aborted == []
        assert rig.extruder.lane_loaded is None
        assert rig.new.status == AFCLaneState.LOADED
        assert rig.new.tool_loaded is False
        # The stock tool change takes over: the finish is a no-op and the extruder is free
        rig.clear()
        rig.swap.finish(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages == [NOTHING_TO_FINISH_LOG]
        assert rig.swap._active_job("extruder2", gcmd=GCMD) is None

    def test_a_job_that_ended_is_not_cancelled(self) -> None:
        rig = ready()
        rig.job().phase = "done"
        gcmd = FakeGcmd(EXTRUDER="extruder2")
        rig.swap.cmd_AFC_PARKED_SWAP_CANCEL(gcmd)  # type: ignore[arg-type]
        assert gcmd.responses == ["Parked swap: no job is running"]
        assert rig.job().phase == "done"

    def test_an_unknown_extruder_cancels_nothing(self) -> None:
        rig = released()
        gcmd = FakeGcmd(EXTRUDER="extruder9")
        rig.swap.cmd_AFC_PARKED_SWAP_CANCEL(gcmd)  # type: ignore[arg-type]
        assert gcmd.responses == ["Parked swap: extruder9 is not one of extruder2"]
        assert rig.job().cancelled is False


class TestKeysFromGcmd:
    def test_all_extruders_without_the_parameter(self) -> None:
        rig = make_swap({"extruders": "extruder2, extruder3"})
        keys = rig.swap._keys_from_gcmd(FakeGcmd())  # type: ignore[arg-type]
        assert keys == ["extruder2", "extruder3"]
        assert keys is not rig.swap.extruders

    def test_the_named_extruder(self) -> None:
        rig = make_swap({"extruders": "extruder2, extruder3"})
        assert rig.swap._keys_from_gcmd(  # type: ignore[arg-type]
            FakeGcmd(EXTRUDER="extruder3")) == ["extruder3"]

    def test_an_unknown_name_is_answered(self) -> None:
        rig = make_swap({"extruders": "extruder2, extruder3"})
        gcmd = FakeGcmd(EXTRUDER="e9")
        assert rig.swap._keys_from_gcmd(gcmd) is None  # type: ignore[arg-type]
        assert gcmd.responses == ["Parked swap: e9 is not one of extruder2, extruder3"]


class TestGetStatus:
    def test_idle_entries_carry_each_extruders_feed_position(self) -> None:
        rig = make_swap({"extruders": "extruder2, extruder3", "enabled": False,
                         "feed_position_extruder3": "forward"})
        idle = {"phase": "idle", "outgoing": None, "incoming": None, "result": "", "error": "",
                "gear_fed": 0.0, "tip_form": "attached", "tip_form_time": 0.0}
        assert rig.swap.get_status(0.0) == {
            "enabled": False,
            "extruders": ["extruder2", "extruder3"],
            "tip_form": {"extruder2": "attached", "extruder3": "attached"},
            "purge_chute": {"extruder2": False, "extruder3": False},
            "sensor_stops": {"extruder2": {}, "extruder3": {}},
            "jobs": {"extruder2": dict(idle, feed_position="docked"),
                     "extruder3": dict(idle, feed_position="forward")},
        }

    def test_a_job_shows_its_own_state(self) -> None:
        rig = ready()
        status = rig.swap.get_status()
        assert status["enabled"] is True
        assert status["jobs"] == {"extruder2": {"phase": "ready", "outgoing": "lane4",
                                                "incoming": "lane5", "result": "",
                                                "error": "", "feed_position": "docked",
                                                "gear_fed": 0.0, "tip_form": "attached",
                                                "tip_form_time": 0.0}}
        assert status["extruders"] is not rig.swap.extruders
        assert status["tip_form"] == {"extruder2": "attached"}
        assert status["tip_form"] is not rig.swap.tip_form_status
        assert status["sensor_stops"] == {"extruder2": {}}

    def test_the_sensor_stops_of_a_job_are_a_copy(self) -> None:
        rig = ready()
        rig.job().sensor_stops["lane5 hub"] = "mcu"
        stops = rig.swap.get_status()["sensor_stops"]
        assert stops == {"extruder2": {"lane5 hub": "mcu"}}
        assert stops["extruder2"] is not rig.job().sensor_stops


# The release

class TestRefuse:
    def test_without_an_extruder_it_only_logs(self) -> None:
        rig = make_swap()
        rig.swap._refuse("no reason", gcmd=GCMD)
        assert rig.logger.messages == [refused("no reason")]
        assert rig.swap.jobs == {}

    def test_notes_the_refusal_in_the_extruders_status(self) -> None:
        rig = make_swap({"feed_position": "forward"})
        rig.swap._refuse("some reason", "extruder2", rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages == [refused("some reason")]
        assert rig.job().get_status() == {"phase": "idle", "outgoing": None,
                                          "incoming": "lane5", "result": "refused",
                                          "error": "some reason", "feed_position": "forward",
                                          "gear_fed": 0.0, "tip_form": "attached",
                                          "tip_form_time": 0.0}
        assert rig.job().extruder is None

    def test_does_not_overwrite_an_active_job(self) -> None:
        rig = released()
        job = rig.job()
        rig.swap._refuse("busy", "extruder2", rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages == [refused("busy")]
        assert rig.job() is job
        assert job.result == ""


class TestReleaseRefusal:
    def refusal(self, rig: SwapRig) -> Tuple[str, Any]:
        """
        :param rig: the rig
        :return tuple: what `_release_refusal` says about loading lane5
        """
        return rig.swap._release_refusal(rig.new, gcmd=GCMD)  # type: ignore[arg-type]

    def test_nothing_in_the_way(self) -> None:
        rig = make_swap()
        assert self.refusal(rig) == ("", "extruder2")

    def test_disabled(self) -> None:
        rig = make_swap({"enabled": False})
        assert self.refusal(rig) == ("the parked swap is disabled", None)

    def test_not_a_u1(self) -> None:
        rig = make_swap()
        rig.afc.snapmaker_printer = False
        assert self.refusal(rig) == ("this printer is not a Snapmaker U1", None)

    def test_extruder_not_listed(self) -> None:
        rig = make_swap({"extruders": "extruder3"})
        assert self.refusal(rig) == (
            "extruder2 is not listed in [AFC_parked_swap] extruders", None)

    def test_no_park_detector(self) -> None:
        rig = make_swap()
        rig.extruder.park_detector_obj = None
        assert self.refusal(rig) == ("extruder2 has no U1 park detector", "extruder2")

    def test_a_park_detector_that_cannot_be_read(self) -> None:
        rig = make_swap()
        rig.extruder.park_detector_obj = object()
        assert self.refusal(rig) == ("extruder2 has no U1 park detector", "extruder2")

    def test_a_job_already_on_this_extruder(self) -> None:
        rig = released()
        assert self.refusal(rig) == ("a parked swap is already running on extruder2",
                                     "extruder2")

    def test_afc_in_a_tool_change(self) -> None:
        rig = make_swap()
        rig.afc.in_toolchange = True
        assert self.refusal(rig) == ("AFC is in the middle of a tool change", "extruder2")

    def test_a_position_saved_before_the_release_is_not_taken_as_saved_now(self) -> None:
        rig = make_swap()
        rig.afc.position_saved = True
        assert self.refusal(rig) == ("AFC already holds a saved toolhead position", "extruder2")

    def test_filament_in_the_bypass(self) -> None:
        rig = make_swap()
        rig.afc.bypass_state = True
        assert self.refusal(rig) == ("filament is loaded in the bypass", "extruder2")

    def test_an_incoming_lane_with_a_custom_load_command(self) -> None:
        rig = make_swap()
        rig.new.custom_load_cmd = "MY_LOAD"
        assert self.refusal(rig) == ("lane5 uses a custom load or unload command", "extruder2")

    def test_an_incoming_lane_with_a_custom_unload_command(self) -> None:
        rig = make_swap()
        rig.new.custom_unload_cmd = "MY_UNLOAD"
        assert self.refusal(rig) == ("lane5 uses a custom load or unload command", "extruder2")

    def test_an_outgoing_lane_with_a_custom_load_command(self) -> None:
        rig = make_swap()
        rig.old.custom_load_cmd = "MY_LOAD"
        assert self.refusal(rig) == ("lane4 uses a custom load or unload command", "extruder2")

    def test_an_outgoing_lane_with_a_custom_unload_command(self) -> None:
        rig = make_swap()
        rig.old.custom_unload_cmd = "MY_UNLOAD"
        assert self.refusal(rig) == ("lane4 uses a custom load or unload command", "extruder2")

    def test_an_incoming_lane_that_has_not_finished_prep(self) -> None:
        rig = make_swap()
        rig.new._afc_prep_done = False
        assert self.refusal(rig) == ("lane5 has not finished PREP", "extruder2")

    def test_the_head_is_docked(self) -> None:
        rig = make_swap()
        rig.extruder.park_detector_obj.state = "PARKED"
        assert self.refusal(rig) == ("extruder2 is not the active head", "extruder2")

    def test_another_head_is_the_active_one(self) -> None:
        rig = make_swap()
        other = add_other_head(rig)
        rig.pick(other)
        assert self.refusal(rig) == ("extruder2 is not the active head", "extruder2")

    def test_nothing_loaded_in_the_head(self) -> None:
        rig = make_swap()
        rig.extruder.lane_loaded = None
        assert self.refusal(rig) == ("no lane is loaded in extruder2", "extruder2")

    def test_the_lane_asked_for_is_already_in_the_head(self) -> None:
        rig = make_swap()
        rig.extruder.lane_loaded = "lane5"
        assert self.refusal(rig) == ("lane5 is already loaded in extruder2", "extruder2")

    def test_the_loaded_lane_is_unknown(self) -> None:
        rig = make_swap()
        rig.extruder.lane_loaded = "lane99"
        assert self.refusal(rig) == ("lane lane99 loaded in extruder2 is unknown", "extruder2")

    def test_the_outgoing_lanes_unit_has_no_support(self) -> None:
        rig = make_swap()
        rig.old.unit_obj = FakeUnit(rig.events, "Other_1", "Other")
        assert self.refusal(rig) == ("unit Other_1 (Other) has no parked swap support",
                                     "extruder2")

    def test_the_incoming_lanes_unit_has_no_support(self) -> None:
        rig = make_swap()
        rig.new.unit_obj = FakeUnit(rig.events, "Other_1", "Other")
        assert self.refusal(rig) == ("unit Other_1 (Other) has no parked swap support",
                                     "extruder2")

    def test_a_job_already_on_the_unit(self) -> None:
        rig = SwapRig()
        other = add_other_head(rig)
        lane8 = rig.add_lane("lane8", "T8", extruder=other, hub=FakeHub("hub3"))
        lane9 = rig.afc.lanes["lane9"]
        lane9.unit_obj = rig.unit
        other.lane_loaded = "lane9"
        make_swap({"extruders": "extruder2, extruder3"}, rig)
        # A job on extruder3 owns the unit both heads' lanes are on
        job = ParkedSwapJob("extruder3", other, lane9, lane8, "docked")  # type: ignore[arg-type]
        job.phase = "pull_back"
        rig.swap.jobs["extruder3"] = job
        assert self.refusal(rig) == ("a parked swap is already running on unit BMCU_1",
                                     "extruder2")

    def test_the_incoming_lane_is_not_ready(self) -> None:
        rig = make_swap()
        rig.new.load_state = False
        assert self.refusal(rig) == ("lane5 is not ready to load", "extruder2")

    def test_the_shared_hub_is_occupied_by_the_outgoing_lane_and_not_checked_yet(self) -> None:
        rig = make_swap()
        rig.hub.state = True
        assert self.refusal(rig) == ("", "extruder2")

    def test_a_hub_of_its_own_that_is_not_clear(self) -> None:
        rig = make_swap()
        rig.new.hub_obj = FakeHub("hub9", state=True)
        assert self.refusal(rig) == ("the hub of lane5 is not clear", "extruder2")

    def test_a_hub_of_its_own_that_is_clear(self) -> None:
        rig = make_swap()
        rig.new.hub_obj = FakeHub("hub9", state=False)
        assert self.refusal(rig) == ("", "extruder2")


class TestHubRefusal:
    def test_a_clear_hub(self) -> None:
        rig = make_swap()
        assert rig.swap._hub_refusal(rig.new) == ""  # type: ignore[arg-type]

    def test_a_hub_that_is_not_clear(self) -> None:
        rig = make_swap()
        rig.hub.state = True
        assert rig.swap._hub_refusal(rig.new) == (  # type: ignore[arg-type]
            "the hub of lane5 is not clear")

    def test_a_direct_lane_does_not_need_a_clear_hub(self) -> None:
        rig = make_swap()
        rig.hub.state = True
        rig.new.direct = True
        assert rig.swap._hub_refusal(rig.new) == ""  # type: ignore[arg-type]

    def test_a_lane_without_a_hub(self) -> None:
        rig = make_swap()
        rig.new.hub_obj = None
        assert rig.swap._hub_refusal(rig.new) == ""  # type: ignore[arg-type]


class TestRelease:
    def test_releases_docks_and_starts_the_job(self) -> None:
        rig = make_swap()
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.events == RELEASE_EVENTS
        assert rig.logger.messages == [RELEASE_LOG]
        job = rig.job()
        assert job.phase == "pull_back"
        assert job.running is True
        assert job.outgoing is rig.old
        assert job.incoming is rig.new
        assert job.extruder is rig.extruder
        assert job.active_lane is rig.old
        assert job.feed_position == "docked"
        assert len(rig.reactor.callbacks) == 1
        # AFC's single operation state is back to idle, with the position still saved for
        # the tool change that follows
        assert rig.afc.current_state == State.IDLE
        assert rig.afc.current_loading is None
        assert rig.afc.in_toolchange is False
        assert rig.afc.position_saved is True
        # The state the stock change would see: the old lane out of the head, still in
        # Tool Unloading
        assert rig.extruder.lane_loaded is None
        assert rig.old.tool_loaded is False
        assert rig.old.status == AFCLaneState.TOOL_UNLOADING
        assert rig.extruder.park_detector_obj.state == "PARKED"
        assert rig.extruder.status == State.IDLE
        assert rig.afc.error.lane_failures == []
        assert_no_heater_write(rig)

    def test_the_saved_position_is_the_lifted_one_not_the_print_height(self) -> None:
        rig = make_swap()
        rig.afc.gcode_move.last_position = [120.0, 80.0, 12.4, 33.0]
        rig.afc.toolhead_z_offset = 0.25
        rig.afc.z_hop = 2.0
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert ("afc.move_z_pos", 12.4 + 2.0, "Parked swap quick pull", True) in rig.events
        # restore_pos lifts to the saved Z plus z_hop and comes down to the saved Z: with
        # the lifted height saved it ends 2 mm above the print, not on it
        assert rig.afc.last_gcode_position == [120.0, 80.0, 12.4 + 2.0, 33.0]
        assert rig.afc.last_toolhead_position == [120.0, 80.0, 12.4 + 0.25 + 2.0, 33.0]
        assert rig.afc.position_saved is True

    def test_a_lift_cut_short_at_the_top_of_the_axis_is_what_gets_saved(self) -> None:
        rig = make_swap()
        rig.afc.gcode_move.last_position = [1.0, 2.0, 269.8, 0.0]
        # As move_z_pos stops one millimetre under the axis maximum
        rig.afc.move_z_pos = lambda z, text, wait_moves=False: 269.0  # type: ignore[method-assign]
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.afc.last_gcode_position[2] == 269.0
        assert rig.afc.last_toolhead_position[2] == pytest.approx(269.0)

    def test_a_step_that_raises_is_caught_as_change_tool_catches_it(self) -> None:
        rig = make_swap()

        def tip_macro_error(cur_lane: Any, cur_extruder: Any, *, gcmd: Any) -> None:
            raise RuntimeError("tip forming macro failed")

        rig.afc.do_tool_cut_tip_form = tip_macro_error  # type: ignore[method-assign]
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        afc = rig.afc
        job = rig.job()
        assert (job.phase, job.result, job.error) == (
            "failed", "failed", "unexpected error during CHANGE_TOOL_PARKED")
        assert job.running is False
        assert job.report_at_finish is False
        assert rig.reactor.callbacks == []
        # The unit's pre-tip state is undone
        assert rig.unit.aborted == ["lane4"]
        assert rig.events[-4:] == [
            ("unit.pre_tip", "lane4", "extruder2"),
            ("unit.abort", "lane4"),
            ("error.AFC_error", "An unexpected error occurred during CHANGE_TOOL_PARKED. Please "
                                "check the logs and report this issue to developers.", True),
            ("afc._set_display_status", "retraction", False),
        ]
        assert rig.logger.messages == [
            RELEASE_LOG, ("error", "Unexpected error during CHANGE_TOOL_PARKED:\n")]
        assert afc.error.lane_failures == []
        # The print is paused with its position saved; the tool change flags are given back
        assert afc.in_toolchange is False
        assert afc.current_loading is None
        assert afc.error_state is True
        assert afc.current_state == "Error"
        assert afc.position_saved is True
        # AFC still has the old lane in the head, and the extruder and unit are free again
        assert rig.extruder.lane_loaded == "lane4"
        assert rig.swap._active_job("extruder2", gcmd=GCMD) is None
        assert rig.swap._unit_busy(rig.unit, gcmd=GCMD) is False
        assert_no_heater_write(rig)

    def test_a_step_that_raises_outside_a_print_gives_afc_back_whole(self) -> None:
        rig = make_swap()
        rig.afc.function.printing = False

        def dock_error(extruder: Any, *, gcmd: Any) -> str:
            raise ValueError("dock went wrong")

        rig.swap._dock = dock_error  # type: ignore[method-assign]
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        afc = rig.afc
        assert rig.job().phase == "failed"
        assert afc.error.afc_errors == [
            ("An unexpected error occurred during CHANGE_TOOL_PARKED. Please check the logs and "
             "report this issue to developers.", False)]
        assert afc.in_toolchange is False
        assert afc.current_loading is None
        assert afc.error_state is False
        assert afc.current_state == State.IDLE
        assert afc.position_saved is False
        # So a later swap is not refused
        rig.clear()
        rig.swap._dock = AFCParkedSwap._dock.__get__(rig.swap)  # type: ignore[method-assign]
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages == [RELEASE_LOG]
        assert rig.job().phase == "pull_back"

    def test_the_job_takes_the_extruders_feed_position(self) -> None:
        rig = make_swap({"feed_position_extruder2": "forward"})
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.job().feed_position == "forward"

    def test_a_refusal_moves_nothing_and_changes_no_afc_state(self) -> None:
        rig = make_swap()
        rig.new.load_state = False
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.events == []
        assert rig.logger.messages == [refused("lane5 is not ready to load")]
        assert rig.job().get_status() == {"phase": "idle", "outgoing": None,
                                          "incoming": "lane5", "result": "refused",
                                          "error": "lane5 is not ready to load",
                                          "feed_position": "docked", "gear_fed": 0.0,
                                          "tip_form": "attached", "tip_form_time": 0.0}
        assert rig.reactor.callbacks == []
        assert rig.afc.position_saved is False
        assert rig.afc.in_toolchange is False

    def test_a_refusal_for_an_extruder_that_is_not_ours_leaves_no_record(self) -> None:
        rig = make_swap({"extruders": "extruder3"})
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages == [
            refused("extruder2 is not listed in [AFC_parked_swap] extruders")]
        assert rig.swap.jobs == {}

    def test_a_position_that_cannot_be_saved_is_a_refusal(self) -> None:
        rig = make_swap()
        rig.afc.can_save_pos = False
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        reason = ("AFC could not save the toolhead position (not homed, paused or in an error "
                  "state)")
        assert rig.events == [("delta.set_start_time",), ("afc.save_pos",)]
        assert rig.logger.messages == [refused(reason)]
        assert rig.job().result == "refused"
        assert rig.job().error == reason
        assert rig.afc.in_toolchange is False
        assert rig.old.status == AFCLaneState.TOOLED
        assert rig.reactor.callbacks == []

    def test_a_failed_step_raises_the_lane_error_and_starts_no_job(self) -> None:
        rig = make_swap()
        rig.extruder.heater.temp = 150.0
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.events == [
            ("delta.set_start_time",),
            ("afc.save_pos",),
            saved("lane4", "Tool Unloading", "Loaded", []),
            ("afc._set_display_status", "retraction", True),
            ("afc._set_display_status", "retraction", False),
            ("unit.abort", "lane4"),
            ("error.handle_lane_failure", "lane4", True),
        ]
        assert rig.logger.messages == [RELEASE_LOG]
        assert rig.reactor.callbacks == []
        job = rig.job()
        assert (job.phase, job.result, job.running) == ("failed", "failed", False)
        # Left as a failed stock unload leaves AFC, for the resume
        assert rig.afc.in_toolchange is True
        assert rig.afc.current_state == State.UNLOADING
        assert rig.afc.current_loading == "lane4"
        assert rig.afc.position_saved is True


class TestUnexpectedError:
    def raised(self, rig: SwapRig, job: ParkedSwapJob) -> None:
        """
        Call `_unexpected_error` from inside an except block, as its callers do.

        :param rig: the rig
        :param job: the job
        """
        try:
            raise RuntimeError("boom")
        except RuntimeError:
            rig.swap._unexpected_error(job, "SOME_COMMAND", gcmd=GCMD)

    def test_stops_the_unit_closes_the_job_and_reports_through_afcs_error(self) -> None:
        rig = released()
        job = rig.job()
        rig.afc.in_toolchange = True
        rig.afc.current_loading = "lane4"
        self.raised(rig, job)
        assert (job.phase, job.result, job.error) == (
            "failed", "failed", "unexpected error during SOME_COMMAND")
        assert rig.events == [
            ("unit.abort", "lane4"),
            ("error.AFC_error", "An unexpected error occurred during SOME_COMMAND. Please check "
                                "the logs and report this issue to developers.", True)]
        assert rig.logger.messages == [("error", "Unexpected error during SOME_COMMAND:\n")]
        assert rig.afc.in_toolchange is False
        assert rig.afc.current_loading is None
        assert rig.afc.current_state == "Error"
        assert rig.afc.position_saved is True

    def test_a_unit_that_has_taken_the_filament_up_is_not_stopped(self) -> None:
        rig = released()
        job = rig.job()
        job.engaged = True
        self.raised(rig, job)
        assert rig.unit.aborted == []
        assert job.phase == "failed"

    def test_without_a_pause_the_state_and_the_saved_position_are_given_back(self) -> None:
        rig = released()
        rig.afc.function.printing = False
        rig.afc.current_state = State.UNLOADING
        self.raised(rig, rig.job())
        assert rig.afc.current_state == State.IDLE
        assert rig.afc.position_saved is False
        assert rig.afc.error_state is False


class TestReleaseSteps:
    def job(self, rig: SwapRig) -> ParkedSwapJob:
        """
        :param rig: the rig
        :return ParkedSwapJob: a job for lane4 -> lane5 as release() makes it
        """
        job = ParkedSwapJob("extruder2", rig.extruder, rig.old, rig.new,  # type: ignore[arg-type]
                            "docked")
        job.active_lane = rig.old
        rig.old.status = AFCLaneState.TOOL_UNLOADING
        return job

    def test_all_steps_in_afcs_unload_order(self) -> None:
        rig = make_swap()
        assert rig.swap._release_steps(self.job(rig), gcmd=GCMD) == ""
        assert rig.events == RELEASE_EVENTS[4:27]
        assert rig.logger.messages == []

    def test_a_cold_nozzle_stops_before_anything_moves(self) -> None:
        rig = make_swap()
        rig.extruder.heater.temp = 150.0
        assert rig.swap._release_steps(self.job(rig), gcmd=GCMD) == (
            "extruder2 is at 150.0C with a target of 220.0C, too cold to form the tip. The "
            "parked swap sets no temperature.")
        assert rig.events == []

    def test_a_unit_without_a_pre_tip_method_goes_straight_to_the_tip(self) -> None:
        rig = SwapRig()
        rig.unit = TwoMethodUnit(rig.events)
        rig.old.unit_obj = rig.unit
        rig.new.unit_obj = rig.unit
        make_swap(rig=rig)
        assert rig.swap._release_steps(self.job(rig), gcmd=GCMD) == ""
        expected = [event for event in RELEASE_EVENTS[4:27] if event[0] != "unit.pre_tip"]
        assert rig.events == expected

    def test_a_failed_pre_tip_stops_before_the_tip(self) -> None:
        rig = make_swap()
        rig.unit.pre_tip_result = (False, "BMCU not connected")
        assert rig.swap._release_steps(self.job(rig), gcmd=GCMD) == (
            "BMCU_1 could not prepare the tip: BMCU not connected")
        assert rig.events == RELEASE_EVENTS[4:13]

    def test_no_tool_stn_unload_means_no_extruder_retract(self) -> None:
        rig = make_swap()
        rig.extruder.tool_stn_unload = 0
        assert rig.swap._release_steps(self.job(rig), gcmd=GCMD) == ""
        assert rig.events == RELEASE_EVENTS[4:14] + RELEASE_EVENTS[19:27]

    @staticmethod
    def clear_head(rig: SwapRig, result: Any) -> None:
        """
        Give the rig's unit a `parked_swap_clear_head` that records its call.

        :param rig: the rig
        :param result: what the method returns
        """
        def method(lane: Any, extruder: Any, *, gcmd: Any) -> Any:
            rig.events.append(("unit.clear_head", lane.name, extruder.name))
            return result
        rig.unit.parked_swap_clear_head = method  # type: ignore[attr-defined]

    def test_a_unit_that_clears_the_head_itself_replaces_tool_stn_unload(self) -> None:
        rig = make_swap()
        self.clear_head(rig, (True, ""))
        assert rig.swap._release_steps(self.job(rig), gcmd=GCMD) == ""
        assert rig.events == (RELEASE_EVENTS[4:14]
                              + [("unit.clear_head", "lane4", "extruder2")]
                              + RELEASE_EVENTS[19:27])

    def test_a_unit_that_leaves_the_head_to_afc_gets_tool_stn_unload(self) -> None:
        rig = make_swap()
        self.clear_head(rig, None)
        assert rig.swap._release_steps(self.job(rig), gcmd=GCMD) == ""
        assert rig.events == (RELEASE_EVENTS[4:14]
                              + [("unit.clear_head", "lane4", "extruder2")]
                              + RELEASE_EVENTS[14:27])

    def test_a_unit_that_cannot_clear_the_head_stops_before_the_dock(self) -> None:
        rig = make_swap()
        self.clear_head(rig, (False, "the head sensor still reads filament"))
        assert rig.swap._release_steps(self.job(rig),
                                       gcmd=GCMD) == "the head sensor still reads filament"
        assert rig.events == (RELEASE_EVENTS[4:14]
                              + [("unit.clear_head", "lane4", "extruder2")])
        assert rig.scripts() == []
        assert (rig.extruder.lane_loaded, rig.old.tool_loaded) == ("lane4", True)

    def test_a_sensor_that_does_not_clear_stops_before_the_dock(self) -> None:
        rig = make_swap()
        rig.old.sensor = True
        rig.old.tool_max_unload_attempts = 0
        reason = rig.swap._release_steps(self.job(rig), gcmd=GCMD)
        assert reason == ("filament of lane4 is still detected at the toolhead sensor after "
                          "retracting tool_stn_unload (60mm) and 0 extra moves. Check the "
                          "toolhead for a jam before resuming.")
        assert rig.events == RELEASE_EVENTS[4:19]
        assert rig.scripts() == []

    def test_a_dock_that_is_not_confirmed(self) -> None:
        rig = make_swap({"dock_timeout": 1.0})
        del rig.gcode.hooks["PARK_EXTRUDER2"]
        reason = rig.swap._release_steps(self.job(rig), gcmd=GCMD)
        assert reason == ("extruder2 did not read PARKED within 1.0s after PARK_EXTRUDER2 (park "
                          "detector reads ACTIVATE)")
        assert rig.events == RELEASE_EVENTS[4:24]
        # Not docked: the lane stays loaded in AFC's state
        assert (rig.extruder.lane_loaded, rig.old.tool_loaded) == ("lane4", True)


class TestWriteOutOfHead:
    def test_the_lane_leaves_the_head_and_keeps_its_status(self) -> None:
        rig = make_swap()
        job = ParkedSwapJob("extruder2", rig.extruder, rig.old, rig.new, "docked")
        rig.old.status = AFCLaneState.TOOL_UNLOADING
        rig.swap._write_out_of_head(job)
        assert (rig.old.tool_loaded, rig.extruder.lane_loaded) == (False, None)
        assert rig.old.status == AFCLaneState.TOOL_UNLOADING
        # Saved at once; no LED hook: the light is owed to the pull-back
        assert rig.events == [saved(None, "Tool Unloading", "Loaded", [])]
        assert job.led_pending is False
        assert rig.logger.messages == []


class TestReleaseFail:
    def test_aborts_the_unit_and_raises_afcs_lane_error(self) -> None:
        rig = make_swap()
        job = ParkedSwapJob("extruder2", rig.extruder, rig.old, rig.new,  # type: ignore[arg-type]
                            "docked")
        rig.swap._release_fail(job, "it broke", gcmd=GCMD)
        assert (job.phase, job.result, job.error) == ("failed", "failed", "it broke")
        assert job.report_at_finish is False
        assert rig.events == [("unit.abort", "lane4"),
                              ("error.handle_lane_failure", "lane4", True)]
        assert rig.afc.error.lane_failures == [
            ("lane4", "parked swap release failed: it broke\nlane4 is still set as loaded in "
                      "extruder2. Once the issue is resolved the tool change for lane5 unloads "
                      "it and loads lane5.", True)]
        assert rig.afc.afc_stats.unload_errors == [rig.afc]
        assert rig.afc.afc_stats.load_errors == []
        assert rig.logger.messages == []

    def test_outside_a_print_the_lane_error_does_not_pause(self) -> None:
        rig = make_swap()
        rig.afc.function.printing = False
        job = ParkedSwapJob("extruder2", rig.extruder, rig.old, rig.new,  # type: ignore[arg-type]
                            "docked")
        rig.swap._release_fail(job, "it broke", gcmd=GCMD)
        assert [failure[2] for failure in rig.afc.error.lane_failures] == [False]


class TestClearToolheadSensor:
    def clear(self, rig: SwapRig) -> str:
        """
        :param rig: the rig
        :return str: the sensor check's answer for lane4
        """
        return rig.swap._clear_toolhead_sensor(rig.old, rig.extruder)  # type: ignore[arg-type]

    def test_no_sensor_means_no_check(self) -> None:
        rig = make_swap()
        rig.extruder.has_toolhead_sensor = False
        rig.old.sensor = True
        assert self.clear(rig) == ""
        assert rig.events == []

    def test_a_clear_sensor(self) -> None:
        rig = make_swap()
        assert self.clear(rig) == ""
        assert rig.events == []
        assert rig.logger.messages == []

    def test_extra_retracts_until_the_sensor_clears(self) -> None:
        rig = make_swap()
        rig.old.sensor_readings = [True, True, False]
        assert self.clear(rig) == ""
        retry = ("afc.move_e_pos", -10.0, 26.0, "Parked swap STN unload retry", True)
        assert rig.events == [retry, retry]
        assert rig.logger.messages == [
            ("info", "Parked swap: toolhead sensor still triggered for lane4, extra retract "
                     "1/2"),
            ("info", "Parked swap: toolhead sensor still triggered for lane4, extra retract "
                     "2/2")]

    def test_still_triggered_after_every_attempt(self) -> None:
        rig = make_swap()
        rig.old.sensor = True
        assert self.clear(rig) == (
            "filament of lane4 is still detected at the toolhead sensor after retracting "
            "tool_stn_unload (60mm) and 2 extra moves. Check the toolhead for a jam before "
            "resuming.")
        assert len(rig.events) == 2

    def test_no_attempts_configured(self) -> None:
        rig = make_swap()
        rig.old.sensor = True
        rig.old.tool_max_unload_attempts = None
        assert "and 0 extra moves" in self.clear(rig)
        assert rig.events == []
        assert rig.logger.messages == []


class TestDock:
    def dock(self, rig: SwapRig) -> str:
        """
        :param rig: the rig
        :return str: the dock's answer for the rig's extruder
        """
        return rig.swap._dock(rig.extruder, gcmd=GCMD)  # type: ignore[arg-type]

    def test_docks_and_confirms_parked(self) -> None:
        rig = make_swap()
        assert self.dock(rig) == ""
        assert rig.events == [("gcode", "PARK_EXTRUDER2"), ("gcode", "M400"),
                              ("function.handle_activate_extruder",),
                              ("spool.set_active_spool", "")]
        assert rig.reactor.pauses == []
        assert rig.extruder.status == State.IDLE
        assert rig.afc.current_state == State.TOOL_DOCK

    def test_the_command_uses_the_klipper_extruder_name_in_upper_case(self) -> None:
        rig = SwapRig()
        rig.extruder.name = "e2"
        make_swap({"dock_command": "MY_DOCK_{EXTRUDER} FAST=1"}, rig)
        rig.gcode.hooks["MY_DOCK_EXTRUDER2 FAST=1"] = rig.dock
        assert self.dock(rig) == ""
        assert rig.scripts() == ["MY_DOCK_EXTRUDER2 FAST=1", "M400"]

    def test_waits_for_the_detector_to_read_parked(self) -> None:
        rig = make_swap()
        detector = rig.extruder.park_detector_obj

        def slow_dock() -> None:
            detector.states = ["ACTIVATE", "unknown", "parked"]

        rig.gcode.hooks["PARK_EXTRUDER2"] = slow_dock
        assert self.dock(rig) == ""
        assert rig.reactor.pauses == [0.05, 0.05]
        assert rig.extruder.status == State.IDLE

    def test_never_parked_within_the_timeout(self) -> None:
        rig = make_swap({"dock_timeout": 0.1})
        del rig.gcode.hooks["PARK_EXTRUDER2"]
        assert self.dock(rig) == ("extruder2 did not read PARKED within 0.1s after "
                                  "PARK_EXTRUDER2 (park detector reads ACTIVATE)")
        assert rig.reactor.pauses[0] == 0.05
        assert rig.reactor.now >= 100.1
        assert rig.extruder.status == State.IDLE
        assert rig.events == [("gcode", "PARK_EXTRUDER2"), ("gcode", "M400")]

    def test_a_detector_with_no_status_reads_as_not_parked(self) -> None:
        rig = make_swap({"dock_timeout": 0.1})
        detector = rig.extruder.park_detector_obj

        def broken_dock() -> None:
            detector.states = [None] * 10

        rig.gcode.hooks["PARK_EXTRUDER2"] = broken_dock
        assert self.dock(rig) == ("extruder2 did not read PARKED within 0.1s after "
                                  "PARK_EXTRUDER2 (park detector reads )")

    def test_a_dock_command_that_errors(self) -> None:
        rig = make_swap()
        rig.gcode.raises["PARK_EXTRUDER2"] = Exception("code 0042")
        assert self.dock(rig) == "the dock command PARK_EXTRUDER2 failed: code 0042"
        assert rig.scripts() == ["PARK_EXTRUDER2"]
        assert rig.extruder.status == State.IDLE
        assert rig.events == [("gcode", "PARK_EXTRUDER2")]


# Temperature

class TestHeaterReading:
    def test_reads_temperature_and_target_and_writes_nothing(self) -> None:
        rig = make_swap()
        rig.extruder.heater.temp = 201.5
        heater, temp, target = rig.swap._heater_reading(rig.extruder)  # type: ignore[arg-type]
        assert heater is rig.extruder.heater
        assert (temp, target) == (201.5, 220.0)
        assert_no_heater_write(rig)


class TestCheckCanExtrude:
    def check(self, rig: SwapRig) -> str:
        """
        :param rig: the rig
        :return str: the release's temperature check for the rig's extruder
        """
        return rig.swap._check_can_extrude(rig.extruder)  # type: ignore[arg-type]

    def test_at_the_prints_target(self) -> None:
        rig = make_swap()
        assert self.check(rig) == ""

    def test_just_inside_the_tolerance(self) -> None:
        rig = make_swap()
        rig.extruder.heater.temp = 215.0
        assert self.check(rig) == ""

    def test_below_the_tolerance(self) -> None:
        rig = make_swap()
        rig.extruder.heater.temp = 214.9
        assert self.check(rig) == ("extruder2 is at 214.9C with a target of 220.0C, too cold to "
                                   "form the tip. The parked swap sets no temperature.")

    def test_no_target(self) -> None:
        rig = make_swap()
        rig.extruder.heater.temp = 0.0
        rig.extruder.heater._target = 0.0
        assert "with a target of 0.0C" in self.check(rig)

    def test_a_heater_that_cannot_extrude(self) -> None:
        rig = make_swap()
        rig.extruder.heater.can_extrude = False
        assert "too cold to form the tip" in self.check(rig)

    def test_writes_nothing_either_way(self) -> None:
        rig = make_swap()
        self.check(rig)
        rig.extruder.heater.temp = 20.0
        self.check(rig)
        assert_no_heater_write(rig)


class TestWaitForPrintTemp:
    def wait(self, rig: SwapRig) -> str:
        """
        :param rig: the rig
        :return str: the finish's temperature check for the rig's extruder
        """
        return rig.swap._wait_for_print_temp(rig.extruder)  # type: ignore[arg-type]

    def test_at_temperature_there_is_no_wait(self) -> None:
        rig = make_swap()
        assert self.wait(rig) == ""
        assert rig.reactor.pauses == []
        assert rig.logger.messages == []

    def test_above_the_target_there_is_no_wait_downward(self) -> None:
        rig = make_swap()
        rig.extruder.heater.temp = 260.0
        assert self.wait(rig) == ""
        assert rig.reactor.pauses == []

    def test_waits_upward_for_the_prints_own_target(self) -> None:
        rig = make_swap()
        # The print raises its own target while the module waits
        rig.extruder.heater.readings = [(200.0, 220.0, True), (214.0, 230.0, True),
                                        (225.0, 230.0, True)]
        assert self.wait(rig) == ""
        assert rig.reactor.pauses == [1.0, 1.0]
        assert rig.logger.messages == [
            ("debug", "extruder2 temp: 200.00C (waiting for the print's target 220.0C)"),
            ("debug", "extruder2 temp: 214.00C (waiting for the print's target 230.0C)")]
        assert_no_heater_write(rig)

    def test_waits_while_the_heater_cannot_extrude(self) -> None:
        rig = make_swap()
        rig.extruder.heater.readings = [(220.0, 220.0, False), (220.0, 220.0, True)]
        assert self.wait(rig) == ""
        assert rig.reactor.pauses == [1.0]

    def test_no_target_is_a_failure_not_a_temperature_of_the_modules_choosing(self) -> None:
        rig = make_swap()
        rig.extruder.heater._target = 0.0
        rig.extruder.heater.min_extrude_temp = 0.0
        assert self.wait(rig) == (
            "extruder2 has a target of 0.0C, too low to extrude. The parked swap sets no "
            "temperature: the print must preheat the head before its pick.")
        assert rig.reactor.pauses == []
        assert_no_heater_write(rig)

    def test_a_target_below_the_minimum_extrude_temperature(self) -> None:
        rig = make_swap()
        rig.extruder.heater._target = 150.0
        assert "has a target of 150.0C, too low to extrude" in self.wait(rig)
        assert rig.reactor.pauses == []

    def test_a_shutdown_ends_the_wait(self) -> None:
        rig = make_swap()
        rig.extruder.heater.temp = 100.0
        rig.printer.shutdown = True
        assert self.wait(rig) == "the printer shut down while the nozzle was heating"
        assert rig.reactor.pauses == []


# The background job

class TestStartJob:
    def test_registers_one_greenlet_and_does_not_run_it(self) -> None:
        rig = make_swap()
        job = ParkedSwapJob("extruder2", rig.extruder, rig.old, rig.new,  # type: ignore[arg-type]
                            "docked")
        rig.swap._start_job(job)
        assert job.phase == "pull_back"
        assert job.running is True
        assert job.started_in_print is True
        assert rig.events == [("register_callback",)]
        assert len(rig.reactor.callbacks) == 1

    def test_notes_a_job_started_outside_a_print(self) -> None:
        rig = make_swap()
        rig.afc.function.printing = False
        job = ParkedSwapJob("extruder2", rig.extruder, rig.old, rig.new,  # type: ignore[arg-type]
                            "docked")
        rig.swap._start_job(job)
        assert job.started_in_print is False

    def test_the_greenlet_runs_the_job(self) -> None:
        rig = released()
        rig.reactor.run_callbacks()
        assert rig.job().phase == "ready"
        assert rig.job().running is False


class TestRunJob:
    def test_docked_pulls_back_then_feeds_with_the_state_writes_in_order(self) -> None:
        rig = released()
        rig.swap._run_job(rig.job())
        assert rig.events == PULL_BACK_EVENTS + FEED_EVENTS
        assert rig.logger.messages == [READY_LOG]
        job = rig.job()
        assert (job.phase, job.result, job.error) == ("ready", "", "")
        assert job.running is False
        assert job.report_at_finish is False
        # Prestaged, not loaded: the head is empty in AFC's state
        assert rig.extruder.lane_loaded is None
        assert rig.new.status == AFCLaneState.LOADED
        assert rig.new.tool_loaded is False
        assert rig.new.need_purge is False
        assert rig.old.tool_loaded is False
        assert rig.old.status == AFCLaneState.NONE
        assert rig.extruder.estats.tc_tool_unload.count == 1
        assert rig.unit.aborted == []

    def test_the_job_touches_nothing_of_the_foreground(self) -> None:
        rig = released()
        afc = rig.afc
        afc.current_state = "Printing"
        afc.current_loading = "lane1"
        before = (afc.current_state, afc.current_loading, afc.in_toolchange, afc.position_saved,
                  afc.error_state, afc.next_lane_load)
        rig.swap._run_job(rig.job())
        after = (afc.current_state, afc.current_loading, afc.in_toolchange, afc.position_saved,
                 afc.error_state, afc.next_lane_load)
        assert after == before
        # Only the unit's two moves and AFC's save: no lane method, no unit LED hook
        assert set(rig.names()) == {"unit.pull_back", "unit.feed", "afc.save_vars"}
        assert rig.scripts() == []
        assert rig.afc.error.lane_failures == []
        assert rig.afc.error.afc_errors == []
        assert rig.reactor.pauses == []
        assert_no_heater_write(rig)

    @pytest.mark.parametrize("feed_position", ["docked", "forward"])
    def test_no_gcode_from_led_hooks_in_the_background(self, feed_position: str) -> None:
        # A unit with LED effects runs SET_LED_EFFECT from every LED hook
        rig = SwapRig()
        rig.unit.led_gcode = rig.gcode
        released({"feed_position": feed_position}, rig)
        rig.swap._run_job(rig.job())
        assert rig.job().phase == "ready"
        assert rig.scripts() == []
        assert [name for name in rig.names() if name.startswith("unit.lane_")] == []
        assert rig.job().led_pending is True
        # The lights catch up at the finish, in the foreground
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.scripts()[0] == "SET_LED_EFFECT EFFECT=lane4_lane_tool_unloaded"
        assert "SET_LED_EFFECT EFFECT=lane5_lane_loading" in rig.scripts()
        assert rig.job().result == "ok"

    def test_no_gcode_from_led_hooks_when_the_job_fails(self) -> None:
        rig = SwapRig()
        rig.unit.led_gcode = rig.gcode
        released(rig=rig)
        rig.unit.feed_result = (False, "contact")
        rig.swap._run_job(rig.job())
        assert rig.job().phase == "failed"
        assert rig.scripts() == []

    def test_forward_pulls_back_only_and_leaves_the_head_empty(self) -> None:
        rig = released({"feed_position": "forward"})
        rig.swap._run_job(rig.job())
        assert rig.events == PULL_BACK_EVENTS
        assert rig.logger.messages == [READY_LOG]
        assert rig.job().phase == "ready"
        assert rig.extruder.lane_loaded is None
        assert rig.new.status == AFCLaneState.LOADED
        assert rig.new.need_purge is False

    def test_a_failed_pull_back_does_not_feed(self) -> None:
        rig = released()
        rig.unit.pull_back_result = (False, "timeout")
        rig.swap._run_job(rig.job())
        assert rig.events == [("unit.pull_back", "lane4", "extruder2"), ("unit.abort", "lane4")]
        assert rig.logger.messages == [failed_log("pull-back of lane4: timeout")]
        job = rig.job()
        assert (job.phase, job.result) == ("failed", "failed")
        assert job.running is False

    def test_a_failed_feed(self) -> None:
        rig = released()
        rig.unit.feed_result = (False, "contact")
        rig.swap._run_job(rig.job())
        assert rig.events == PULL_BACK_EVENTS + FEED_EVENTS[:2] + [("unit.abort", "lane5")]
        assert rig.logger.messages == [failed_log("feed of lane5: contact")]
        assert rig.job().phase == "failed"

    def test_a_unit_that_raises_is_a_failure_not_a_crash(self) -> None:
        rig = released()

        def explode(*args: Any) -> Tuple[bool, str]:
            raise RuntimeError("serial gone")

        rig.unit.pull_back_script = explode
        rig.swap._run_job(rig.job())
        job = rig.job()
        assert (job.phase, job.error) == ("failed", "unexpected error: serial gone")
        assert job.running is False
        assert rig.unit.aborted == ["lane4"]
        assert len(rig.logger.messages) == 2
        level, text = rig.logger.messages[0]
        assert level == "debug"
        assert text.startswith("Parked swap job on extruder2 raised:\nTraceback")
        assert "RuntimeError: serial gone" in text
        assert rig.logger.messages[1] == failed_log("unexpected error: serial gone")


class TestRunJobEndsWhateverHappens:
    def test_a_failure_write_that_raises_still_ends_the_job(self) -> None:
        rig = released()
        rig.unit.pull_back_result = (False, "timeout")

        def broken(job: Any, reason: str) -> None:
            raise RuntimeError("logger gone")

        rig.swap._job_fail = broken  # type: ignore[method-assign]
        with pytest.raises(RuntimeError):
            rig.swap._run_job(rig.job())
        # The finish does not wait out its budget for a job that is over
        assert rig.job().running is False


class TestDoPullBack:
    def test_pulls_back_and_writes_the_unloaded_state(self) -> None:
        rig = released()
        assert rig.swap._do_pull_back(rig.job()) == ""
        assert rig.events == PULL_BACK_EVENTS
        assert rig.unit.stop_polls == [False]
        assert rig.extruder.lane_loaded is None
        assert rig.old.status == AFCLaneState.NONE
        assert rig.old.tool_loaded is False
        assert rig.extruder.estats.tc_tool_unload.count == 1
        assert rig.job().active_lane is rig.old
        assert rig.job().led_pending is True

    def test_a_stop_before_the_move_moves_nothing(self) -> None:
        rig = released()
        rig.job().stop_reason = "told to stop"
        assert rig.swap._do_pull_back(rig.job()) == "told to stop"
        assert rig.events == []
        assert rig.extruder.lane_loaded is None
        assert rig.old.status == AFCLaneState.TOOL_UNLOADING

    def test_a_unit_that_lost_its_method(self) -> None:
        rig = released()
        rig.old.unit_obj = FakeUnit(rig.events, "Other_1", "Other")
        assert rig.swap._do_pull_back(rig.job()) == (
            "unit Other_1 lost its parked swap pull-back")
        assert rig.events == []

    def test_a_failure_names_the_units_reason(self) -> None:
        rig = released()
        rig.unit.pull_back_result = (False, "no_filament")
        assert rig.swap._do_pull_back(rig.job()) == "pull-back of lane4: no_filament"
        assert rig.events == [("unit.pull_back", "lane4", "extruder2")]
        # As the release left it: out of the head, still Tool Unloading
        assert rig.extruder.lane_loaded is None
        assert rig.old.status == AFCLaneState.TOOL_UNLOADING
        assert rig.old.tool_loaded is False
        assert rig.extruder.estats.tc_tool_unload.count == 0
        assert rig.job().led_pending is False

    def test_a_stopped_move_gives_the_stop_reason_not_the_units(self) -> None:
        rig = released()
        job = rig.job()
        rig.unit.pull_back_script = stop_aware(
            (True, ""), lambda: rig.swap._request_stop(job, "stop now"))
        assert rig.swap._do_pull_back(job) == "stop now"
        assert rig.old.status == AFCLaneState.TOOL_UNLOADING


class TestDoFeed:
    def fed(self, values: Any = None) -> SwapRig:
        """
        :param values: `[AFC_parked_swap]` options
        :return SwapRig: a rig whose job has done its pull-back, events cleared
        """
        rig = released(values)
        assert rig.swap._do_pull_back(rig.job()) == ""
        rig.clear()
        return rig

    def test_feeds_and_writes_the_prestaged_state(self) -> None:
        rig = self.fed()
        rig.new.status = AFCLaneState.NONE
        assert rig.swap._do_feed(rig.job(), gcmd=GCMD) == ""
        assert rig.events == [
            saved(None, "None", "Tool Loading", []),
            ("unit.feed", "lane5", "extruder2"),
            saved(None, "None", "Loaded", []),
        ]
        assert rig.unit.stop_polls == [False, False]
        assert rig.extruder.lane_loaded is None
        assert rig.new.status == AFCLaneState.LOADED
        assert rig.new.tool_loaded is False
        assert rig.new.need_purge is False
        assert rig.job().active_lane is rig.new

    def test_in_the_foreground_the_loading_light_is_set(self) -> None:
        rig = self.fed()
        rig.job().docked = False
        assert rig.swap._do_feed(rig.job(), gcmd=GCMD) == ""
        assert rig.events == FORWARD_FEED_EVENTS

    def test_a_stop_before_the_feed_moves_nothing(self) -> None:
        rig = self.fed()
        rig.job().stop_reason = "told to stop"
        assert rig.swap._do_feed(rig.job(), gcmd=GCMD) == "told to stop"
        assert rig.events == []
        assert rig.new.status == AFCLaneState.LOADED

    def test_a_lane_that_is_no_longer_ready(self) -> None:
        rig = self.fed()
        rig.new.load_state = False
        assert rig.swap._do_feed(rig.job(), gcmd=GCMD) == "lane5 is not ready to load"
        assert rig.events == []
        assert rig.new.status == AFCLaneState.LOADED

    def test_a_hub_that_did_not_clear_after_the_pull_back(self) -> None:
        rig = self.fed()
        rig.hub.state = True
        assert rig.swap._do_feed(rig.job(), gcmd=GCMD) == "the hub of lane5 is not clear"
        assert rig.events == []
        assert rig.new.status == AFCLaneState.LOADED

    def test_a_unit_that_lost_its_method(self) -> None:
        rig = self.fed()
        rig.new.unit_obj = FakeUnit(rig.events, "Other_1", "Other")
        assert rig.swap._do_feed(rig.job(), gcmd=GCMD) == "unit Other_1 lost its parked swap feed"
        assert rig.events == []

    def test_a_failure_names_the_units_reason_and_leaves_the_lane_tool_loading(self) -> None:
        rig = self.fed()
        rig.unit.feed_result = (False, "distance_limit")
        assert rig.swap._do_feed(rig.job(), gcmd=GCMD) == "feed of lane5: distance_limit"
        assert rig.events == FEED_EVENTS[:2]
        assert rig.new.status == AFCLaneState.TOOL_LOADING
        assert rig.extruder.lane_loaded is None
        assert rig.new.need_purge is False

    def test_a_stopped_feed_gives_the_stop_reason_not_the_units(self) -> None:
        rig = self.fed()
        job = rig.job()
        rig.unit.feed_script = stop_aware(
            (True, ""), lambda: rig.swap._request_stop(job, "stop now"))
        assert rig.swap._do_feed(job, gcmd=GCMD) == "stop now"
        assert rig.new.status == AFCLaneState.TOOL_LOADING


class TestJobFail:
    def test_a_failure_is_kept_for_the_finish_and_does_not_pause(self) -> None:
        rig = released()
        rig.swap._job_fail(rig.job(), "why")
        job = rig.job()
        assert (job.phase, job.result, job.error) == ("failed", "failed", "why")
        assert job.report_at_finish is True
        assert rig.events == [("unit.abort", "lane4")]
        assert rig.logger.messages == [failed_log("why")]
        assert rig.afc.error.lane_failures == []
        assert rig.afc.error.afc_errors == []
        assert rig.scripts() == []

    def test_a_cancelled_job_ends_cancelled(self) -> None:
        rig = released()
        rig.job().cancelled = True
        rig.swap._job_fail(rig.job(), "cancelled by hand")
        job = rig.job()
        assert (job.phase, job.result, job.error) == ("cancelled", "cancelled",
                                                      "cancelled by hand")
        assert job.report_at_finish is True
        assert rig.logger.messages == [
            ("info", "Parked swap on extruder2 cancelled: cancelled by hand")]

    def test_a_failure_already_raised_is_not_kept_for_the_finish(self) -> None:
        rig = released()
        rig.job().reported = True
        rig.swap._job_fail(rig.job(), "why")
        assert rig.job().report_at_finish is False
        assert rig.job().phase == "failed"


class TestAbortUnit:
    def test_calls_the_units_abort(self) -> None:
        rig = make_swap()
        rig.swap._abort_unit(rig.old)  # type: ignore[arg-type]
        assert rig.unit.aborted == ["lane4"]
        assert rig.logger.messages == []

    def test_a_unit_without_an_abort(self) -> None:
        rig = make_swap()
        rig.old.unit_obj = TwoMethodUnit(rig.events)
        rig.swap._abort_unit(rig.old)  # type: ignore[arg-type]
        assert rig.events == []
        assert rig.logger.messages == []

    def test_an_abort_that_raises_is_logged_and_swallowed(self) -> None:
        rig = make_swap()
        rig.unit.abort_raises = RuntimeError("link down")
        rig.swap._abort_unit(rig.old)  # type: ignore[arg-type]
        assert rig.unit.aborted == ["lane4"]
        assert rig.logger.messages == [
            ("debug", "Parked swap: abort of lane4 raised: link down")]


class TestRequestStop:
    def test_the_first_reason_is_kept(self) -> None:
        rig = released()
        job = rig.job()
        rig.swap._request_stop(job, "first")
        assert job.stop_reason == "first"
        rig.swap._request_stop(job, "second")
        assert job.stop_reason == "first"


class TestShouldStop:
    def test_false_while_nothing_stops_the_job(self) -> None:
        rig = released()
        assert rig.swap._should_stop(rig.job()) is False

    def test_true_once_a_stop_was_requested(self) -> None:
        rig = released()
        rig.swap._request_stop(rig.job(), "stop")
        assert rig.swap._should_stop(rig.job()) is True


class TestStopCheck:
    def test_no_cause(self) -> None:
        rig = released()
        assert rig.swap._stop_check(rig.job()) == ""
        assert rig.job().stop_reason == ""

    def test_a_new_cause_is_recorded(self) -> None:
        rig = released()
        rig.printer.shutdown = True
        assert rig.swap._stop_check(rig.job()) == "the printer shut down"
        assert rig.job().stop_reason == "the printer shut down"

    def test_a_recorded_reason_is_not_replaced_by_a_new_cause(self) -> None:
        rig = released()
        rig.job().stop_reason = "first"
        rig.printer.shutdown = True
        assert rig.swap._stop_check(rig.job()) == "first"
        assert rig.job().stop_reason == "first"


class TestStopCause:
    def test_nothing(self) -> None:
        rig = released()
        assert rig.swap._stop_cause(rig.job()) == ""
        assert rig.job().cancelled is False

    def test_a_paused_print_stops_nothing(self) -> None:
        rig = released()
        rig.print_stats.state = "paused"
        assert rig.swap._stop_cause(rig.job()) == ""

    def test_a_shutdown(self) -> None:
        rig = released()
        rig.printer.shutdown = True
        assert rig.swap._stop_cause(rig.job()) == "the printer shut down"

    def test_the_head_picked_up_is_no_cause(self) -> None:
        # The picking command waits for the job instead
        rig = released()
        rig.extruder.park_detector_obj.state = "ACTIVATE"
        assert rig.swap._stop_cause(rig.job()) == ""

    def test_the_print_cancelled(self) -> None:
        rig = released()
        rig.print_stats.state = "cancelled"
        assert rig.swap._stop_cause(rig.job()) == "the print was cancelled"
        assert rig.job().cancelled is True

    def test_runout_of_the_lane_being_moved(self) -> None:
        rig = released()
        rig.old.prep_state = False
        assert rig.swap._stop_cause(rig.job()) == "runout: lane4 reports no filament"

    def test_runout_of_the_other_lane_is_not_this_steps_cause(self) -> None:
        rig = released()
        rig.new.prep_state = False
        assert rig.swap._stop_cause(rig.job()) == ""


class TestPrintCancelled:
    def test_cancelled_print(self) -> None:
        rig = released()
        rig.print_stats.state = "cancelled"
        assert rig.swap._print_cancelled(rig.job()) is True

    def test_print_still_going(self) -> None:
        rig = released()
        assert rig.swap._print_cancelled(rig.job()) is False

    def test_a_job_started_outside_a_print_ignores_an_old_cancelled_state(self) -> None:
        rig = released()
        rig.job().started_in_print = False
        rig.print_stats.state = "cancelled"
        assert rig.swap._print_cancelled(rig.job()) is False


# The finish

class TestFinish:
    def test_finishes_a_ready_job(self) -> None:
        rig = ready()
        rig.swap.finish(rig.new, 35.5, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.events == [LED_EVENT] + docked_finish_events(35.5)
        assert rig.logger.messages == [FINISH_LOG]
        job = rig.job()
        assert (job.phase, job.result, job.error) == ("done", "ok", "")
        assert job.docked is False

    def test_no_record_is_a_logged_no_op(self) -> None:
        rig = make_swap()
        rig.swap.finish(rig.new, 10.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages == [NOTHING_TO_FINISH_LOG]
        assert rig.events == []

    def test_an_extruder_that_is_not_ours_is_a_logged_no_op(self) -> None:
        rig = make_swap({"extruders": "extruder3"})
        rig.swap.finish(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages == [NOTHING_TO_FINISH_LOG]
        assert rig.events == []

    def test_a_refused_swap_is_a_logged_no_op(self) -> None:
        rig = make_swap()
        rig.new.load_state = False
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.clear()
        rig.swap.finish(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages == [NOTHING_TO_FINISH_LOG]
        assert rig.events == []
        assert rig.job().result == "refused"

    def test_a_failed_release_is_not_raised_a_second_time(self) -> None:
        rig = make_swap()
        rig.extruder.heater.temp = 150.0
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.clear()
        rig.swap.finish(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages == [NOTHING_TO_FINISH_LOG]
        assert rig.events == []

    def test_a_finished_job_is_not_finished_twice(self) -> None:
        rig = ready()
        rig.swap.finish(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.clear()
        rig.swap.finish(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages == [NOTHING_TO_FINISH_LOG]
        assert rig.events == []

    def test_waits_for_a_running_job_then_finishes_it(self) -> None:
        rig = released()
        rig.reactor.on_pause = rig.reactor.run_callbacks
        rig.swap.finish(rig.new, 5.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.reactor.pauses == [0.25]
        assert rig.events == (PULL_BACK_EVENTS + FEED_EVENTS + [LED_EVENT]
                              + docked_finish_events(5.0))
        assert rig.logger.messages == [READY_LOG, FINISH_LOG]
        assert rig.job().result == "ok"

    def test_a_failed_job_is_raised_as_the_lane_error(self) -> None:
        rig = released()
        rig.unit.pull_back_result = (False, "timeout")
        rig.reactor.run_callbacks()
        rig.clear()
        rig.swap.finish(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.events == [("error.handle_lane_failure", "lane4", True)]
        assert rig.logger.messages == []
        assert rig.job().phase == "failed"
        assert rig.job().report_at_finish is False

    def test_a_job_still_running_after_the_wait_gets_no_light_set(self) -> None:
        rig = released({"job_timeout": 1.0})
        rig.swap.finish(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.job().running is True
        assert LED_EVENT not in rig.events
        assert [failure[0] for failure in rig.afc.error.lane_failures] == ["lane4"]

    def test_a_finish_for_another_lane_closes_the_job_and_does_nothing(self) -> None:
        rig = SwapRig()
        lane6 = rig.add_lane("lane6", "T6")
        ready(rig=rig)
        rig.swap.finish(lane6, gcmd=GCMD)  # type: ignore[arg-type]
        reason = "the job prepared lane5 but the finish was asked for lane6"
        job = rig.job()
        assert (job.phase, job.result, job.error) == ("cancelled", "cancelled", reason)
        assert job.docked is True
        assert rig.events == [LED_EVENT]
        assert rig.logger.messages == [
            closed_log(reason),
            ("info", "CHANGE_TOOL_PARKED_FINISH: no parked swap to finish for lane6, the tool "
                     "change does the swap")]
        assert rig.afc.error.lane_failures == []
        assert rig.extruder.lane_loaded is None
        assert rig.new.status == AFCLaneState.LOADED

    def test_a_ready_job_overtaken_by_a_tool_change_is_closed_and_a_no_op(self) -> None:
        rig = ready()
        # A stock tool change loaded another lane into the head and docked it again
        rig.extruder.lane_loaded = "lane4"
        rig.swap.finish(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages == [closed_log(NO_FINISH_USE), NOTHING_TO_FINISH_LOG]
        assert rig.events == [LED_EVENT]
        assert rig.job().result == "cancelled"


class TestFinishPending:
    def record(self, rig: SwapRig) -> ParkedSwapJob:
        """
        :param rig: the rig
        :return ParkedSwapJob: a record that needs nothing from the finish
        """
        job = ParkedSwapJob("extruder2", rig.extruder, rig.old, rig.new,  # type: ignore[arg-type]
                            "docked")
        job.phase = "done"
        return job

    def test_an_ended_job_needs_nothing(self) -> None:
        rig = make_swap()
        assert rig.swap._finish_pending(self.record(rig)) is False

    def test_a_running_job(self) -> None:
        rig = make_swap()
        job = self.record(rig)
        job.running = True
        assert rig.swap._finish_pending(job) is True

    def test_a_ready_job(self) -> None:
        rig = make_swap()
        job = self.record(rig)
        job.phase = "ready"
        assert rig.swap._finish_pending(job) is True

    def test_an_unreported_failure(self) -> None:
        rig = make_swap()
        job = self.record(rig)
        job.report_at_finish = True
        assert rig.swap._finish_pending(job) is True


class TestJobBudget:
    def test_job_timeout_when_no_unit_states_a_budget(self) -> None:
        rig = SwapRig()
        rig.unit = TwoMethodUnit(rig.events)
        rig.old.unit_obj = rig.unit
        rig.new.unit_obj = rig.unit
        released({"job_timeout": 90}, rig)
        assert rig.swap._job_budget(rig.job()) == 90.0

    def test_job_timeout_when_the_units_budget_is_shorter(self) -> None:
        rig = released()
        rig.unit.time_budget = 100.0
        assert rig.swap._job_budget(rig.job()) == 135.0

    def test_the_units_budget_when_it_is_longer(self) -> None:
        rig = released()
        rig.unit.time_budget = 169.0
        assert rig.swap._job_budget(rig.job()) == 169.0

    def test_the_longer_of_two_units(self) -> None:
        rig = released()
        other_unit = AbleUnit(rig.events, "BMCU_9")
        other_unit.time_budget = 200.0
        rig.unit.time_budget = 150.0
        rig.new.unit_obj = other_unit
        assert rig.swap._job_budget(rig.job()) == 200.0
        rig.new.unit_obj = rig.unit
        rig.old.unit_obj = other_unit
        assert rig.swap._job_budget(rig.job()) == 200.0


class TestJobBudgetOfAGearFeed:
    def test_the_feed_into_the_gears_is_counted_on_top(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = SwapRig()
        add_mover(rig, monkeypatch)
        released({"gear_feed_distance": 4.0}, rig)
        # Four 1 mm moves at 5 mm/s and 300 mm/s^2, each with the 2 s lead, 0.05 s margin,
        # 0.3 s settle and one 0.1 s poll
        ramp = 5.0 / 300.0
        one = 2.0 + 0.05 + (2 * ramp + (1.0 - ramp * 5.0) / 5.0) + 0.3 + 0.1
        assert rig.swap._job_budget(rig.job()) == pytest.approx(135.0 + 4 * one)

    def test_not_for_a_forward_feed(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = SwapRig()
        add_mover(rig, monkeypatch)
        released({"gear_feed_distance": 4.0, "feed_position": "forward"}, rig)
        assert rig.swap._job_budget(rig.job()) == 135.0


class TestWaitForJob:
    @pytest.mark.parametrize("feed_position", ["docked", "forward"])
    def test_waits_for_the_units_own_budget_when_it_is_longer(self, feed_position: str) -> None:
        rig = released({"job_timeout": 1.0, "feed_position": feed_position})
        rig.unit.time_budget = 2.0
        job = rig.job()

        def step() -> None:
            # The job ends after 1.5 s: past job_timeout, inside the unit's budget
            if rig.reactor.now >= 101.5:
                rig.reactor.run_callbacks()

        rig.reactor.on_pause = step
        rig.swap._wait_for_job(job)
        assert rig.reactor.pauses == [0.25] * 6
        assert job.phase == "ready"
        assert job.stop_reason == ""
        assert rig.unit.aborted == []

    def test_the_units_budget_also_ends(self) -> None:
        rig = released({"job_timeout": 1.0})
        rig.unit.time_budget = 2.0
        rig.swap._wait_for_job(rig.job())
        assert rig.reactor.pauses[:8] == [0.25] * 8
        assert set(rig.reactor.pauses[8:]) == {0.05}
        assert rig.job().error == ("the background job did not end within 2s and the unit did "
                                   "not stop within 10s")

    def test_a_job_told_to_stop_for_another_reason_is_not_waited_for_any_longer(self) -> None:
        rig = released()
        job = rig.job()
        rig.swap._request_stop(job, "Klipper disconnected")
        rig.swap._wait_for_job(job)
        # Straight to the wait for the stop, never the budget's poll
        assert set(rig.reactor.pauses) == {0.05}
        assert rig.reactor.now == pytest.approx(110.0, abs=0.06)
        assert job.error == "Klipper disconnected and the unit did not stop within 10s"

    def test_returns_as_soon_as_the_job_ends(self) -> None:
        rig = released()
        rig.reactor.on_pause = rig.reactor.run_callbacks
        rig.swap._wait_for_job(rig.job())
        assert rig.reactor.pauses == [0.25]
        assert rig.job().phase == "ready"
        assert rig.job().stop_reason == ""

    def test_a_job_past_its_budget_is_stopped_and_fails(self) -> None:
        rig = released({"job_timeout": 1.0})
        job = rig.job()
        reason = "the background job did not end within 1s"

        def step() -> None:
            # The unit notices the stop on its next poll, as a real unit does
            if job.stop_reason:
                rig.reactor.run_callbacks()

        rig.unit.pull_back_script = stop_aware((True, ""), lambda: None)
        rig.reactor.on_pause = step
        rig.swap._wait_for_job(job)
        assert rig.reactor.pauses == [0.25, 0.25, 0.25, 0.25, 0.05]
        assert job.stop_reason == reason
        assert job.running is False
        assert (job.phase, job.result, job.error) == ("failed", "failed", reason)
        assert job.report_at_finish is True
        # Aborted once by the finish at the timeout and once by the job as it failed
        assert rig.unit.aborted == ["lane4", "lane4"]
        assert rig.logger.messages == [failed_log(reason)]

    def test_a_unit_that_never_stops_is_given_up_on_after_the_stop_wait(self) -> None:
        rig = released({"job_timeout": 1.0})
        job = rig.job()
        rig.swap._wait_for_job(job)
        assert rig.reactor.pauses[:4] == [0.25, 0.25, 0.25, 0.25]
        assert set(rig.reactor.pauses[4:]) == {0.05}
        # 1 s of budget, then 10 s for the unit to stop: not a second budget
        assert rig.reactor.now == pytest.approx(111.0, abs=0.06)
        assert job.running is True
        assert (job.phase, job.result) == ("failed", "failed")
        assert job.error == ("the background job did not end within 1s and the unit did not "
                             "stop within 10s")
        assert job.report_at_finish is True
        assert rig.unit.aborted == ["lane4"]


class TestReportJobFailure:
    def failed(self, feed: bool) -> SwapRig:
        """
        :param feed: True for a job that failed in its feed, False for its pull-back
        :return SwapRig: a rig whose job has failed in the background, events cleared
        """
        rig = released()
        if feed:
            rig.unit.feed_result = (False, "contact")
        else:
            rig.unit.pull_back_result = (False, "timeout")
        rig.reactor.run_callbacks()
        rig.clear()
        return rig

    def test_a_failed_pull_back_is_the_outgoing_lanes_error(self) -> None:
        rig = self.failed(feed=False)
        rig.swap._report_job_failure(rig.job(), True, gcmd=GCMD)
        assert rig.afc.error.lane_failures == [
            ("lane4", "parked swap failed in the background: pull-back of lane4: timeout\n"
                      + PULL_BACK_FAILED_TEXT, True)]
        assert rig.afc.afc_stats.unload_errors == [rig.afc]
        assert rig.afc.afc_stats.load_errors == []
        job = rig.job()
        assert job.report_at_finish is False
        assert job.reported is True
        assert rig.logger.messages == []

    def test_a_unit_with_its_own_advice_gives_it(self) -> None:
        rig = self.failed(feed=False)
        rig.unit.parked_swap_clear_advice = lambda lane: UNIT_ADVICE  # type: ignore[attr-defined]
        rig.swap._report_job_failure(rig.job(), True, gcmd=GCMD)
        assert rig.afc.error.lane_failures == [
            ("lane4", "parked swap failed in the background: pull-back of lane4: timeout\n"
                      "lane4 is not set as loaded in extruder2: its tip was formed and its "
                      "filament retracted past the toolhead sensor, but it was not pulled back "
                      "to its unit, so it may still be in the tube. To clear it, eject it with "
                      "LANE_UNLOAD LANE=lane4, or load it again with its own tool change, "
                      "which feeds it from where it is. Then the tool change for lane5 loads "
                      "lane5.", True)]

    def test_a_failed_feed_is_the_incoming_lanes_error(self) -> None:
        rig = self.failed(feed=True)
        rig.swap._report_job_failure(rig.job(), True, gcmd=GCMD)
        assert rig.afc.error.lane_failures == [
            ("lane5", "parked swap failed in the background: feed of lane5: contact\n"
                      "lane4 was pulled back and lane5 did not reach extruder2. Check the "
                      "filament path of lane5, once the issue is resolved the tool change for "
                      "lane5 loads it.", True)]
        assert rig.afc.afc_stats.load_errors == [rig.afc]
        assert rig.afc.afc_stats.unload_errors == []

    def test_outside_a_print_the_lane_error_does_not_pause(self) -> None:
        rig = self.failed(feed=False)
        rig.afc.function.printing = False
        rig.swap._report_job_failure(rig.job(), True, gcmd=GCMD)
        assert [failure[2] for failure in rig.afc.error.lane_failures] == [False]

    def test_in_a_pick_it_is_only_logged(self) -> None:
        rig = self.failed(feed=True)
        rig.swap._report_job_failure(rig.job(), False, gcmd=GCMD)
        assert rig.afc.error.lane_failures == []
        assert rig.logger.messages == [pick_report("feed of lane5: contact", FEED_FAILED_TEXT)]
        assert rig.afc.afc_stats.load_errors == [rig.afc]
        assert (rig.job().report_at_finish, rig.job().reported) == (False, True)

    def test_after_a_cancelled_print_it_is_only_logged_and_counts_nothing(self) -> None:
        rig = self.failed(feed=True)
        rig.job().print_cancelled = True
        rig.swap._report_job_failure(rig.job(), True, gcmd=GCMD)
        assert rig.afc.error.lane_failures == []
        assert rig.afc.afc_stats.load_errors == []
        assert rig.logger.messages == [
            ("info", "Parked swap on extruder2: parked swap failed in the background: feed of "
                     "lane5: contact\n" + FEED_FAILED_TEXT)]

    def test_a_cancelled_job_says_cancelled(self) -> None:
        rig = released()
        rig.job().cancelled = True
        rig.swap._request_stop(rig.job(), "cancelled by AFC_PARKED_SWAP_CANCEL")
        rig.reactor.run_callbacks()
        rig.clear()
        rig.swap._report_job_failure(rig.job(), True, gcmd=GCMD)
        assert rig.afc.error.lane_failures == [
            ("lane4", "parked swap cancelled in the background: cancelled by "
                      "AFC_PARKED_SWAP_CANCEL\n" + PULL_BACK_FAILED_TEXT, True)]

    def test_a_failure_that_left_no_lane_half_way_is_only_logged(self) -> None:
        # The feed was never started: the hub did not clear after the pull-back
        rig = released()
        rig.unit.pull_back_script = lambda *args: (setattr(rig.hub, "state", True), (True, ""))[1]
        rig.reactor.run_callbacks()
        assert rig.job().error == "the hub of lane5 is not clear"
        rig.clear()
        rig.swap._report_job_failure(rig.job(), True, gcmd=GCMD)
        assert rig.afc.error.lane_failures == []
        assert rig.logger.messages == [
            ("info", "CHANGE_TOOL_PARKED_FINISH: the parked swap on extruder2 failed (the hub of "
                     "lane5 is not clear) and left no lane half way, the tool change does the "
                     "swap")]
        assert rig.job().report_at_finish is False
        assert rig.afc.afc_stats.load_errors == []


class TestClearAdvice:
    DEFAULT = ("pull it back with LANE_MOVE for lane4 until the toolhead sensor and the hub "
               "read clear, or run AFC_RESET and select lane4")

    def test_the_units_own(self) -> None:
        rig = make_swap()
        asked: List[str] = []

        def advice(lane: Any) -> str:
            asked.append(lane.name)
            return UNIT_ADVICE

        rig.unit.parked_swap_clear_advice = advice  # type: ignore[attr-defined]
        assert rig.swap._clear_advice(rig.old) == UNIT_ADVICE  # type: ignore[arg-type]
        assert asked == ["lane4"]

    def test_afcs_own_without_the_method(self) -> None:
        rig = make_swap()
        assert rig.swap._clear_advice(rig.old) == self.DEFAULT  # type: ignore[arg-type]

    def test_afcs_own_when_the_unit_has_none_to_give(self) -> None:
        rig = make_swap()
        rig.unit.parked_swap_clear_advice = lambda lane: ""  # type: ignore[attr-defined]
        assert rig.swap._clear_advice(rig.old) == self.DEFAULT  # type: ignore[arg-type]


class TestFinishFail:
    def test_raises_the_lane_error_and_claims_nothing_is_in_the_head(self) -> None:
        rig = ready()
        rig.swap._finish_fail(rig.job(), "too cold", gcmd=GCMD)
        job = rig.job()
        assert (job.phase, job.result, job.error) == ("failed", "failed", "too cold")
        assert rig.afc.error.lane_failures == [
            ("lane5", "parked swap finish failed: too cold\nlane5 is not set as loaded in "
                      "extruder2, its filament may be at the toolhead sensor. Once the issue is "
                      "resolved the tool change for lane5 loads it.", True)]
        assert rig.new.status == AFCLaneState.ERROR
        assert rig.extruder.lane_loaded is None
        assert rig.new.tool_loaded is False
        assert rig.new.need_purge is False
        assert rig.unit.aborted == []

    def test_outside_a_print_the_lane_error_does_not_pause(self) -> None:
        rig = ready({"feed_position": "forward"})
        rig.afc.function.printing = False
        rig.swap._finish_fail(rig.job(), "feed failed", gcmd=GCMD)
        assert [failure[2] for failure in rig.afc.error.lane_failures] == [False]

    def test_after_the_engage_the_message_says_the_unit_holds_the_filament(self) -> None:
        rig = ready()
        rig.job().engaged = True
        rig.swap._finish_fail(rig.job(), "sensor", gcmd=GCMD)
        assert rig.afc.error.lane_failures == [
            ("lane5", "parked swap finish failed: sensor\nlane5 is not set as loaded, but its "
                      "unit has taken it up and follows extruder2: the tool change cannot load "
                      "it again. To resolve set lane loaded with `SET_LANE_LOADED LANE=lane5` "
                      "macro, then load into the extruder gears with the extrude button until "
                      "the color fully changes.\nOnce filament is fully loaded click resume to "
                      "continue printing", True)]
        assert rig.unit.aborted == []

    def test_after_the_engage_outside_a_print_there_is_no_resume_line(self) -> None:
        rig = ready()
        rig.afc.function.printing = False
        rig.job().engaged = True
        rig.swap._finish_fail(rig.job(), "sensor", gcmd=GCMD)
        text = rig.afc.error.lane_failures[0][1]
        assert text.endswith("until the color fully changes.")
        assert "resume" not in text


class TestFinishReady:
    def test_frames_the_finish_as_a_tool_change(self) -> None:
        rig = ready()
        rig.afc.position_saved = False
        rig.swap._finish_ready(finishing(rig), 20.0, gcmd=GCMD)
        assert rig.events == docked_finish_events(20.0)
        assert rig.logger.messages == [FINISH_LOG]
        afc = rig.afc
        # next_lane_load was set for the steps and cleared at the end
        assert afc.next_lane_load_seen == ["lane5"]
        assert afc.next_lane_load is None
        assert afc.in_toolchange is False
        assert afc.position_saved is False
        assert afc.current_state == State.IDLE
        assert afc.afc_stats.average_toolchange_time.times == [FakeDeltaTime.TOTAL_TIME]
        assert afc.afc_stats.load_errors == []
        assert rig.extruder.estats.toolcount_change == 1
        assert afc.current_toolchange == -1
        job = rig.job()
        assert (job.phase, job.result) == ("done", "ok")
        # What the stock T<n> that follows needs to take its "already loaded" branch
        assert rig.extruder.lane_loaded == "lane5"
        assert rig.new.status == AFCLaneState.TOOLED
        assert rig.new.need_purge is False
        assert rig.afc.function.get_current_extruder() == "extruder2"
        assert_no_heater_write(rig)

    def test_outside_a_print_the_toolhead_stays_where_the_load_ended(self) -> None:
        rig = ready()
        rig.afc.function.printing = False
        rig.swap._finish_ready(finishing(rig), 20.0, gcmd=GCMD)
        # AFC's default on a Snapmaker: the gcode state is restored, nothing moves back
        assert ("afc.restore_pos", False) in rig.events
        assert ("afc.restore_pos",) not in rig.events
        assert rig.afc.position_saved is False
        assert (rig.job().phase, rig.job().result) == ("done", "ok")

    def test_outside_a_print_it_moves_back_when_asked_to(self) -> None:
        rig = ready()
        rig.afc.function.printing = False
        rig.afc.restore_position_outside_print = True
        rig.swap._finish_ready(finishing(rig), 20.0, gcmd=GCMD)
        assert ("afc.restore_pos",) in rig.events
        assert ("afc.restore_pos", False) not in rig.events

    def test_in_a_print_it_always_moves_back(self) -> None:
        rig = ready()
        assert rig.afc.function.in_print() is True
        assert rig.afc.restore_position_outside_print is False
        rig.swap._finish_ready(finishing(rig), 20.0, gcmd=GCMD)
        assert ("afc.restore_pos",) in rig.events
        assert ("afc.restore_pos", False) not in rig.events

    def test_counts_the_change_when_the_print_has_a_change_count(self) -> None:
        rig = ready()
        rig.afc.number_of_toolchanges = 12
        rig.afc.current_toolchange = 3
        rig.swap._finish_ready(finishing(rig), None, gcmd=GCMD)
        assert rig.afc.current_toolchange == 4
        assert rig.logger.messages == [FINISH_LOG, ("raw", "//      Change 4 out of 12")]

    def test_does_not_count_past_the_last_change(self) -> None:
        rig = ready()
        rig.afc.number_of_toolchanges = 12
        rig.afc.current_toolchange = 12
        rig.swap._finish_ready(finishing(rig), None, gcmd=GCMD)
        assert rig.afc.current_toolchange == 12
        assert rig.logger.messages == [FINISH_LOG]

    def test_does_not_count_in_an_error_state(self) -> None:
        rig = ready()
        rig.afc.number_of_toolchanges = 12
        rig.afc.current_toolchange = 3
        rig.afc.error_state = True
        rig.swap._finish_ready(finishing(rig), None, gcmd=GCMD)
        assert rig.afc.current_toolchange == 3
        assert rig.logger.messages == [FINISH_LOG]

    def test_a_failed_step_raises_the_lane_error_and_keeps_the_position_saved(self) -> None:
        rig = ready()
        rig.extruder.heater._target = 0.0
        rig.swap._finish_ready(finishing(rig), None, gcmd=GCMD)
        job = rig.job()
        assert (job.phase, job.result) == ("failed", "failed")
        assert job.error.startswith("extruder2 has a target of 0.0C, too low to extrude")
        assert [failure[0] for failure in rig.afc.error.lane_failures] == ["lane5"]
        assert rig.afc.afc_stats.load_errors == [rig.afc]
        assert "afc.restore_pos" not in rig.names()
        assert rig.afc.in_toolchange is True
        assert rig.afc.next_lane_load is None
        assert rig.extruder.estats.toolcount_change == 0
        assert rig.afc.afc_stats.average_toolchange_time.times == []
        # Nothing claims the lane is in the head
        assert rig.extruder.lane_loaded is None
        assert rig.new.tool_loaded is False
        assert rig.new.need_purge is False
        assert rig.new.status == AFCLaneState.ERROR

    def test_an_error_state_raised_by_a_macro_skips_the_restore_as_change_tool_does(self) -> None:
        rig = ready()
        rig.afc.on_poop = lambda: setattr(rig.afc, "error_state", True)
        rig.swap._finish_ready(finishing(rig), None, gcmd=GCMD)
        job = rig.job()
        assert (job.phase, job.result) == ("done", "ok")
        assert rig.afc.error.lane_failures == []
        assert rig.afc.afc_stats.load_errors == [rig.afc]
        assert "afc.restore_pos" not in rig.names()
        assert rig.afc.in_toolchange is True

    def test_next_lane_load_is_cleared_even_when_a_step_raises(self) -> None:
        rig = ready()

        def explode() -> None:
            raise RuntimeError("macro error")

        rig.afc.on_poop = explode
        rig.swap._finish_ready(finishing(rig), None, gcmd=GCMD)
        afc = rig.afc
        assert afc.next_lane_load is None
        job = rig.job()
        assert (job.phase, job.result, job.error) == (
            "failed", "failed", "unexpected error during CHANGE_TOOL_PARKED_FINISH")
        assert job.report_at_finish is False
        assert rig.swap._active_job("extruder2", gcmd=GCMD) is None
        level, text = rig.logger.messages[-1]
        assert (level, text) == ("error", "Unexpected error during CHANGE_TOOL_PARKED_FINISH:\n")
        assert afc.error.afc_errors == [
            ("An unexpected error occurred during CHANGE_TOOL_PARKED_FINISH. Please check the "
             "logs and report this issue to developers.", True)]
        assert afc.error.lane_failures == []
        assert afc.afc_stats.load_errors == [afc]
        # The print is paused: its position stays saved for the resume
        assert afc.in_toolchange is False
        assert afc.current_loading is None
        assert afc.error_state is True
        assert afc.current_state == "Error"
        assert afc.position_saved is True
        assert "afc.restore_pos" not in rig.names()
        # The unit had taken the filament up: it is left following, as a stock load failure
        # at this point leaves it
        assert job.engaged is True
        assert rig.unit.aborted == []
        assert rig.new.tool_loaded is True

    def test_a_step_that_raises_before_the_engage_stops_the_unit(self) -> None:
        rig = ready({"feed_position": "forward"})
        rig.afc.function.printing = False
        rig.afc.gcode_move.move_raises = RuntimeError("move out of range")
        rig.swap._finish_ready(finishing(rig), None, gcmd=GCMD)
        afc = rig.afc
        job = rig.job()
        assert (job.phase, job.result) == ("failed", "failed")
        assert job.engaged is False
        assert rig.unit.aborted == ["lane5"]
        assert afc.error.afc_errors == [
            ("An unexpected error occurred during CHANGE_TOOL_PARKED_FINISH. Please check the "
             "logs and report this issue to developers.", False)]
        # Nothing paused, so nothing will resume: AFC is given back whole
        assert afc.in_toolchange is False
        assert afc.current_loading is None
        assert afc.error_state is False
        assert afc.current_state == State.IDLE
        assert afc.position_saved is False
        assert afc.next_lane_load is None
        assert rig.extruder.lane_loaded is None
        assert rig.new.tool_loaded is False


class TestFinishSteps:
    def test_all_steps_in_tool_loads_order(self) -> None:
        rig = ready()
        assert rig.swap._finish_steps(finishing(rig), 7.5, gcmd=GCMD) == ""
        assert rig.events == docked_finish_events(7.5)[2:-2]
        assert rig.afc.afc_stats.average_tool_load_time.times == [FakeDeltaTime.LOAD_TIME]
        assert rig.extruder.estats.tc_tool_load.count == 1
        assert rig.new.lane_load_count.count == 1
        assert rig.afc.current_state == State.IDLE
        assert rig.afc.current_loading == "lane5"

    def test_a_printer_that_is_not_homed(self) -> None:
        rig = ready()
        rig.afc.function.homed = False
        assert rig.swap._finish_steps(rig.job(), None, gcmd=GCMD) == "the printer is not homed"
        assert rig.events == [("function.check_homed",)]

    def test_macro_positions_that_are_not_set(self) -> None:
        rig = ready()
        rig.afc.macro_position_error = "park is set to True\n"
        assert rig.swap._finish_steps(rig.job(), None, gcmd=GCMD) == (
            "macro positions are not set.\npark is set to True\n")
        assert rig.events == [("function.check_homed",)]

    def test_a_head_that_is_already_the_active_one_is_not_picked_again(self) -> None:
        rig = ready()
        rig.job().docked = False
        rig.pick(rig.extruder)
        assert rig.swap._finish_steps(rig.job(), None, gcmd=GCMD) == ""
        assert "lane.tool_swap" not in rig.names()

    def test_a_pick_that_did_not_bring_the_head(self) -> None:
        rig = ready()
        rig.new.on_tool_swap = None
        assert rig.swap._finish_steps(finishing(rig), None, gcmd=GCMD) == (
            "extruder2 is not the active head after the tool swap")
        assert rig.events == FINISH_HEAD[2:5]
        assert rig.scripts() == []

    def test_a_failed_load_stops_before_the_purge(self) -> None:
        rig = ready()
        rig.extruder.heater._target = 0.0
        reason = rig.swap._finish_steps(finishing(rig), None, gcmd=GCMD)
        assert reason.startswith("extruder2 has a target of 0.0C")
        assert rig.events == FINISH_HEAD[2:] + LOADING_EVENTS + PARK_EVENTS + [
            ("afc._set_display_status", "pushing", False)]
        assert rig.afc.current_state == State.LOADING

    def test_the_post_load_macro_runs_last(self) -> None:
        rig = ready()
        rig.afc.post_load_macro = "MY_POST_LOAD"
        assert rig.swap._finish_steps(finishing(rig), None, gcmd=GCMD) == ""
        assert rig.events[-1] == ("gcode", "MY_POST_LOAD")
        assert rig.events[:-1] == docked_finish_events(None)[2:-2]


class TestFinishLoad:
    def picked(self, values: Any = None) -> SwapRig:
        """
        :param values: `[AFC_parked_swap]` options
        :return SwapRig: a ready rig whose head the finish has picked up, events cleared
        """
        rig = ready(values)
        rig.job().docked = False
        rig.pick(rig.extruder)
        rig.clear()
        return rig

    def test_docked_goes_to_the_chute_then_to_the_nozzle(self) -> None:
        rig = self.picked()
        assert rig.swap._finish_load(rig.job(), gcmd=GCMD) == ""
        assert rig.events == LOADING_EVENTS + PARK_EVENTS + TO_NOZZLE_EVENTS
        assert rig.new.status == AFCLaneState.TOOLED
        assert rig.new.tool_loaded is True
        assert rig.extruder.lane_loaded == "lane5"

    def test_forward_moves_and_feeds_first(self) -> None:
        rig = self.picked({"feed_position": "forward"})
        assert rig.swap._finish_load(rig.job(), gcmd=GCMD) == ""
        assert rig.events == (FORWARD_EVENTS + FORWARD_FEED_EVENTS + LOADING_EVENTS
                              + PARK_EVENTS + TO_NOZZLE_EVENTS)

    def test_a_failed_forward_feed_stops_there(self) -> None:
        rig = self.picked({"feed_position": "forward"})
        rig.unit.feed_result = (False, "contact")
        assert rig.swap._finish_load(rig.job(), gcmd=GCMD) == "feed of lane5: contact"
        assert rig.events == FORWARD_EVENTS + FORWARD_FEED_EVENTS[:3] + [
            ("unit.abort", "lane5")]

    def test_without_afcs_park_the_head_is_not_sent_to_the_chute(self) -> None:
        rig = self.picked()
        rig.afc.park = False
        assert rig.swap._finish_load(rig.job(), gcmd=GCMD) == ""
        assert rig.events == LOADING_EVENTS + TO_NOZZLE_EVENTS
        assert rig.scripts() == []

    def test_a_nozzle_with_no_target_moves_no_filament(self) -> None:
        rig = self.picked()
        rig.extruder.heater._target = 0.0
        assert rig.swap._finish_load(rig.job(),
                                     gcmd=GCMD).startswith("extruder2 has a target of 0.0C")
        # Not even the unit's engage runs before the nozzle is at temperature
        assert rig.events == LOADING_EVENTS + PARK_EVENTS
        assert rig.new.status == AFCLaneState.TOOL_LOADING
        assert rig.extruder.lane_loaded is None

    def test_the_unit_takes_the_prestaged_filament_up_before_the_lane_is_synced(self) -> None:
        rig = self.picked()
        assert rig.swap._finish_load(rig.job(), gcmd=GCMD) == ""
        names = rig.names()
        assert names.index("unit.engage") < names.index("lane.sync_to_extruder")
        assert names.index("unit.engage") < names.index("afc.move_e_pos")
        assert names.index("unit.engage") > names.index("gcode")

    def test_a_failed_engage_fails_the_load_before_any_extruder_move(self) -> None:
        rig = self.picked()
        rig.unit.engage_result = (False, "BMCU not connected")
        assert rig.swap._finish_load(rig.job(), gcmd=GCMD) == (
            "BMCU_1 could not take up lane5: BMCU not connected")
        assert rig.events == LOADING_EVENTS + PARK_EVENTS + [ENGAGE_EVENT]
        assert rig.extruder.lane_loaded is None
        assert rig.new.tool_loaded is False
        assert rig.job().engaged is False

    def test_a_failed_engage_after_a_forward_feed(self) -> None:
        rig = self.picked({"feed_position": "forward"})
        rig.unit.engage_result = (False, "no_filament")
        assert rig.swap._finish_load(rig.job(), gcmd=GCMD) == (
            "BMCU_1 could not take up lane5: no_filament")
        assert rig.events == (FORWARD_EVENTS + FORWARD_FEED_EVENTS + LOADING_EVENTS
                              + PARK_EVENTS + [ENGAGE_EVENT])
        assert rig.job().engaged is False

    def test_a_unit_without_an_engage_method_needs_nothing(self) -> None:
        rig = SwapRig()
        rig.unit = TwoMethodUnit(rig.events)
        rig.old.unit_obj = rig.unit
        rig.new.unit_obj = rig.unit
        ready(rig=rig)
        rig.job().docked = False
        rig.pick(rig.extruder)
        rig.clear()
        assert rig.swap._finish_load(rig.job(), gcmd=GCMD) == ""
        assert rig.events == LOADING_EVENTS + PARK_EVENTS + TO_NOZZLE_EVENTS[1:]

    def test_less_what_a_feed_into_the_gears_already_moved(self) -> None:
        rig = self.picked()
        rig.job().gear_fed = 12.5
        assert rig.swap._finish_load(rig.job(), gcmd=GCMD) == ""
        assert ("afc.move_e_pos", 50.0 - 12.5, 25.0, "tool stn", False) in rig.events

    def test_a_post_extruder_sensor_is_moved_to_first(self) -> None:
        rig = self.picked()
        rig.afc.park = False
        rig.extruder.tool_end = "PA1"
        states = [False, False, True]

        def read_tool_end() -> bool:
            return states.pop(0)

        type(rig.extruder).tool_end_state = property(  # type: ignore[assignment]
            lambda self: read_tool_end())
        try:
            assert rig.swap._finish_load(rig.job(), gcmd=GCMD) == ""
        finally:
            del type(rig.extruder).tool_end_state
        step = ("afc.move_e_pos", 10.0, 25.0, "Tool end", True)
        assert rig.events == LOADING_EVENTS + TO_NOZZLE_EVENTS[:5] + [
            step, step, ("delta.log_with_time", "Filament loaded to post-sensor"),
        ] + TO_NOZZLE_EVENTS[5:]

    def test_a_post_extruder_sensor_that_never_triggers(self) -> None:
        rig = self.picked()
        rig.extruder.tool_end = "PA1"
        reason = rig.swap._finish_load(rig.job(), gcmd=GCMD)
        assert reason == ("filament failed to trigger post extruder gear toolhead sensor, CHECK "
                          "FILAMENT PATH\nAlso might be a good idea to verify that post "
                          "extruder gear toolhead sensor is working.")
        moves = [event for event in rig.events if event[0] == "afc.move_e_pos"]
        assert moves == [("afc.move_e_pos", 10.0, 25.0, "Tool end", True)] * 21
        # What a stock load_sequence failure at this point leaves: the unit following, the
        # lane not set as loaded
        assert rig.new.status == AFCLaneState.TOOL_LOADED
        assert rig.job().engaged is True
        assert rig.unit.aborted == []
        assert rig.extruder.lane_loaded is None
        assert rig.new.tool_loaded is False

    def test_a_ramming_toolhead_gets_afcs_buffer_check(self) -> None:
        rig = self.picked()
        rig.afc.park = False
        rig.extruder.tool_start = "buffer"
        rig.new.sensor_readings = [True, True, False]
        assert rig.swap._finish_load(rig.job(), gcmd=GCMD) == ""
        back = ("lane.move_advanced", "lane5", -10.0, SpeedMode.SHORT)
        assert rig.events == LOADING_EVENTS + TO_NOZZLE_EVENTS[:7] + [
            ("lane.unsync_to_extruder", "lane5"), back, back,
            ("lane.sync_to_extruder", "lane5"),
        ] + TO_NOZZLE_EVENTS[7:]
        assert rig.reactor.pauses == [0.1, 0.1]

    def test_a_buffer_that_never_compresses(self) -> None:
        rig = self.picked()
        rig.extruder.tool_start = "buffer"
        rig.new.sensor = True
        assert rig.swap._finish_load(rig.job(), gcmd=GCMD) == (
            "Buffer did not become compressed after 2 short moves.\nSetting and increasing "
            "'tool_max_load_checks' in AFC.cfg may improve loading reliability.")
        moves = [event for event in rig.events if event[0] == "lane.move_advanced"]
        assert len(moves) == 3
        assert rig.new.status == AFCLaneState.TOOL_LOADED


class TestForwardFeed:
    def test_moves_forward_then_feeds(self) -> None:
        rig = ready({"feed_position": "forward"})
        rig.job().docked = False
        assert rig.swap._forward_feed(rig.job(), gcmd=GCMD) == ""
        assert rig.events == FORWARD_EVENTS + FORWARD_FEED_EVENTS
        assert rig.unit.aborted == []
        assert rig.extruder.lane_loaded is None
        assert rig.new.status == AFCLaneState.LOADED

    def test_a_failed_feed_aborts_the_unit(self) -> None:
        rig = ready({"feed_position": "forward"})
        rig.job().docked = False
        rig.unit.feed_result = (False, "contact")
        assert rig.swap._forward_feed(rig.job(), gcmd=GCMD) == "feed of lane5: contact"
        assert rig.unit.aborted == ["lane5"]
        assert rig.new.status == AFCLaneState.TOOL_LOADING


class TestForwardMove:
    def test_one_straight_move_toward_the_front_at_the_configured_speed(self) -> None:
        rig = ready({"feed_position": "forward", "forward_distance": 120,
                     "forward_speed": 400, "forward_accel": 15000})
        rig.afc.gcode_move.last_position = [10.0, 320.0, 3.0, 1.0]
        rig.swap._forward_move(rig.job())
        assert rig.events == [
            ("gcode", "SET_VELOCITY_LIMIT VELOCITY=400 ACCEL=15000"),
            ("gcode_move.move", [10.0, 320.0 - 120.0, 3.0, 1.0], 400.0),
            ("toolhead.wait_moves",),
            ("gcode", "SET_VELOCITY_LIMIT VELOCITY=300 ACCEL=8000"),
            ("function.log_toolhead_pos", "Parked swap forward move: "),
        ]
        # The module's own copy moved, not gcode_move's list
        assert rig.afc.gcode_move.last_position == [10.0, 320.0, 3.0, 1.0]

    def test_a_speed_below_the_current_limit_keeps_the_limit(self) -> None:
        rig = ready({"feed_position": "forward", "forward_speed": 200})
        rig.swap._forward_move(rig.job())
        assert rig.scripts() == ["SET_VELOCITY_LIMIT VELOCITY=300 ACCEL=20000",
                                 "SET_VELOCITY_LIMIT VELOCITY=300 ACCEL=8000"]
        assert rig.events[1] == ("gcode_move.move", [100.0, 150.0, 5.5, 0.0], 200.0)

    def test_the_move_stops_short_of_the_axis_minimum(self) -> None:
        rig = ready({"feed_position": "forward"})
        rig.afc.gcode_move.last_position = [10.0, 100.0, 3.0, 1.0]
        rig.afc.toolhead.status["axis_minimum"] = [0.0, 4.0, 0.0, 0.0]
        rig.swap._forward_move(rig.job())
        assert rig.events[1] == ("gcode_move.move", [10.0, 5.0, 3.0, 1.0], 500.0)

    def test_the_prints_limits_are_put_back_when_the_move_raises(self) -> None:
        rig = ready({"feed_position": "forward"})
        rig.afc.gcode_move.move_raises = RuntimeError("move out of range")
        with pytest.raises(RuntimeError):
            rig.swap._forward_move(rig.job())
        assert rig.scripts() == ["SET_VELOCITY_LIMIT VELOCITY=500 ACCEL=20000",
                                 "SET_VELOCITY_LIMIT VELOCITY=300 ACCEL=8000"]


# Design section 8, row by row

class TestFailureTable:
    def test_job_fails_mid_pull_back(self) -> None:
        rig = released()
        rig.unit.pull_back_result = (False, "motion_stopped")
        rig.reactor.run_callbacks()
        # Its motor is stopped, the lane is left in Tool Unloading with the reason, and
        # the print is not paused
        assert rig.unit.aborted == ["lane4"]
        assert rig.old.status == AFCLaneState.TOOL_UNLOADING
        assert rig.job().error == "pull-back of lane4: motion_stopped"
        assert rig.swap.get_status()["jobs"]["extruder2"]["phase"] == "failed"
        assert rig.afc.error.lane_failures == []
        assert rig.scripts() == []
        # The finish raises AFC's lane error and pauses there
        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(  # type: ignore[arg-type]
            FakeGcmd(TOOL="5", PURGE_LENGTH="0.0"))
        assert [(failure[0], failure[2]) for failure in rig.afc.error.lane_failures] == [
            ("lane4", True)]
        assert "lane.tool_swap" not in rig.names()

    def test_job_fails_mid_feed(self) -> None:
        rig = released()
        rig.unit.feed_result = (False, "contact")
        rig.reactor.run_callbacks()
        assert rig.unit.aborted == ["lane5"]
        assert rig.new.status == AFCLaneState.TOOL_LOADING
        assert rig.job().error == "feed of lane5: contact"
        assert rig.afc.error.lane_failures == []
        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(  # type: ignore[arg-type]
            FakeGcmd(TOOL="5", PURGE_LENGTH="0.0"))
        assert [(failure[0], failure[2]) for failure in rig.afc.error.lane_failures] == [
            ("lane5", True)]
        assert "lane.tool_swap" not in rig.names()

    def test_the_head_is_picked_while_the_job_runs(self) -> None:
        rig = released()
        job_ends_at(rig, 102.0)
        rig.pick(rig.extruder)
        job = rig.job()
        # The pick waited for the job, which ran to its end: nothing stopped, nothing
        # failed, nothing paused
        assert rig.reactor.pauses == [0.25] * 8
        assert (job.phase, job.result) == ("cancelled", "cancelled")
        assert job.error == waited_pick(2)
        assert rig.unit.aborted == []
        assert rig.afc.error.lane_failures == []
        assert rig.events == PULL_BACK_EVENTS + FEED_EVENTS + [LED_EVENT] + UNSYNC_EVENTS

    def test_a_head_leaving_its_dock_does_not_stop_the_job(self) -> None:
        # The park detector reads ACTIVATE while the pick is still moving, before
        # Klipper sends its activate event
        rig = released()

        def leave_dock() -> None:
            rig.extruder.park_detector_obj.state = "ACTIVATE"

        rig.unit.pull_back_script = stop_aware((True, ""), leave_dock)
        rig.reactor.run_callbacks()
        job = rig.job()
        assert (job.phase, job.error, job.stop_reason) == ("ready", "", "")
        assert "unit.feed" in rig.names()

    def test_print_paused_and_the_job_runs_to_its_end(self) -> None:
        rig = released()
        rig.print_stats.state = "paused"
        rig.reactor.run_callbacks()
        assert rig.job().phase == "ready"
        assert rig.new.status == AFCLaneState.LOADED
        assert rig.events == PULL_BACK_EVENTS + FEED_EVENTS
        assert rig.unit.stop_polls == [False, False]

    def test_print_cancelled_stops_the_job_at_its_next_check(self) -> None:
        rig = released()
        rig.unit.pull_back_script = stop_aware(
            (True, ""), lambda: setattr(rig.print_stats, "state", "cancelled"))
        rig.reactor.run_callbacks()
        job = rig.job()
        assert (job.phase, job.result, job.error) == ("cancelled", "cancelled",
                                                      "the print was cancelled")
        # It leaves the lane state it has reached
        assert rig.extruder.lane_loaded is None
        assert rig.old.status == AFCLaneState.TOOL_UNLOADING
        assert rig.unit.aborted == ["lane4"]
        assert rig.logger.messages == [
            ("info", "Parked swap on extruder2 cancelled: the print was cancelled")]

    def test_the_cancel_command_stops_the_job_between_its_two_halves(self) -> None:
        rig = released()

        def cancel() -> None:
            rig.swap.cmd_AFC_PARKED_SWAP_CANCEL(FakeGcmd())  # type: ignore[arg-type]

        def pull_back(lane: Any, extruder: Any, should_stop: Any) -> Tuple[bool, str]:
            # The pull-back had already finished when the cancel came
            cancel()
            return True, ""

        rig.unit.pull_back_script = pull_back
        rig.reactor.run_callbacks()
        job = rig.job()
        assert (job.phase, job.result) == ("cancelled", "cancelled")
        assert job.error == "cancelled by AFC_PARKED_SWAP_CANCEL"
        # The completed half is written, the feed never started
        assert rig.extruder.lane_loaded is None
        assert rig.old.status == AFCLaneState.NONE
        assert rig.new.status == AFCLaneState.LOADED
        assert "unit.feed" not in rig.names()

    def test_klipper_restart_mid_pull_back(self) -> None:
        rig = released()
        rig.printer.send_event("klippy:disconnect")
        assert rig.unit.aborted == ["lane4"]
        assert rig.job().stop_reason == "Klipper disconnected"
        # What AFC saved last: the lane out of the head, which PREP restores (AFC_prep.py
        # 137-141, 221); its Tool Unloading status is not restored
        assert rig.extruder.lane_loaded is None
        assert rig.old.tool_loaded is False
        assert rig.old.status == AFCLaneState.TOOL_UNLOADING
        # After the restart the module remembers no job, the finish is a no-op
        fresh = make_swap(rig=rig)
        rig.clear()
        fresh.swap.finish(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages == [NOTHING_TO_FINISH_LOG]

    def test_klipper_restart_after_the_pull_back_was_saved(self) -> None:
        rig = released()
        seen: List[Any] = []

        def feed(lane: Any, extruder: Any, should_stop: Any) -> Tuple[bool, str]:
            rig.printer.send_event("klippy:disconnect")
            seen.append(should_stop())
            return False, "stopped"

        rig.unit.feed_script = feed
        rig.reactor.run_callbacks()
        assert seen == [True]
        saves = [event for event in rig.events if event[0] == "afc.save_vars"]
        # The completed half was saved before the feed began
        assert saves == [saved(None, "None", "Loaded", []),
                         saved(None, "None", "Tool Loading", [])]
        assert rig.job().error == "Klipper disconnected"

    def test_runout_of_the_outgoing_lane(self) -> None:
        rig = released()
        rig.old.prep_state = False
        rig.reactor.run_callbacks()
        assert rig.job().error == "runout: lane4 reports no filament"
        assert rig.job().phase == "failed"
        # Nothing is re-routed in the background
        assert rig.names() == ["unit.abort"]

    def test_runout_of_the_incoming_lane_during_its_feed(self) -> None:
        rig = released()
        rig.unit.feed_script = stop_aware(
            (True, ""), lambda: setattr(rig.new, "prep_state", False))
        rig.reactor.run_callbacks()
        assert rig.job().error == "runout: lane5 reports no filament"
        assert rig.job().phase == "failed"
        assert rig.new.status == AFCLaneState.TOOL_LOADING
        assert rig.unit.aborted == ["lane5"]

    def test_emergency_stop_is_seen_between_operations(self) -> None:
        rig = released()
        rig.unit.pull_back_script = stop_aware(
            (True, ""), lambda: setattr(rig.printer, "shutdown", True))
        rig.reactor.run_callbacks()
        assert rig.job().error == "the printer shut down"
        assert rig.job().phase == "failed"
        assert "unit.feed" not in rig.names()

    def test_a_unit_stopped_from_outside_fails_the_job(self) -> None:
        # AFC_BMCU_STOP stops the channel, the unit's method then reports it
        rig = released()
        rig.unit.pull_back_result = (False, "aborted")
        rig.reactor.run_callbacks()
        assert rig.job().error == "pull-back of lane4: aborted"
        assert rig.job().phase == "failed"


# The stock tool change as the fallback (design section 4)

class TestFallbackToStockChange:
    def test_after_a_refused_swap_afc_still_has_the_old_lane_in_the_head(self) -> None:
        rig = make_swap()
        rig.new.unit_obj = FakeUnit(rig.events, "Other_1", "Other")
        rig.swap.cmd_CHANGE_TOOL_PARKED(FakeGcmd(TOOL="5"))  # type: ignore[arg-type]
        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(  # type: ignore[arg-type]
            FakeGcmd(TOOL="5", PURGE_LENGTH="0.0"))
        assert rig.logger.messages == [
            refused("unit Other_1 (Other) has no parked swap support"), NOTHING_TO_FINISH_LOG]
        assert rig.events == []
        # The stock CHANGE_TOOL unloads lane4 and loads lane5
        assert rig.extruder.lane_loaded == "lane4"
        assert rig.old.status == AFCLaneState.TOOLED
        assert rig.old.tool_loaded is True
        assert rig.new.status == AFCLaneState.LOADED
        assert (rig.old.need_purge, rig.new.need_purge) == (False, False)
        assert rig.afc.position_saved is False
        assert rig.afc.in_toolchange is False
        assert rig.afc.error.lane_failures == []

    def test_an_able_unit_is_not_refused(self) -> None:
        rig = make_swap()
        rig.swap.cmd_CHANGE_TOOL_PARKED(FakeGcmd(TOOL="5"))  # type: ignore[arg-type]
        assert rig.job().phase == "pull_back"

    def test_after_a_failed_pull_back_the_stock_change_finds_the_head_empty(self) -> None:
        rig = released()
        rig.unit.pull_back_result = (False, "timeout")
        rig.reactor.run_callbacks()
        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(  # type: ignore[arg-type]
            FakeGcmd(TOOL="5", PURGE_LENGTH="0.0"))
        # The print is paused on lane4, which is out of the head in AFC's state. After the
        # resume the stock CHANGE_TOOL does not unload lane4 itself: its load of lane5
        # stops at the unit's own checks while lane4's filament is still in the path.
        assert rig.afc.error.lane_failures == [
            ("lane4", "parked swap failed in the background: pull-back of lane4: timeout\n"
                      + PULL_BACK_FAILED_TEXT, True)]
        assert rig.extruder.lane_loaded is None
        assert rig.old.tool_loaded is False
        assert rig.old.status == AFCLaneState.ERROR
        assert rig.new.status == AFCLaneState.LOADED
        assert rig.new.tool_loaded is False
        assert (rig.old.need_purge, rig.new.need_purge) == (False, False)
        assert rig.extruder.park_detector_obj.state == "PARKED"

    def test_after_a_failed_feed_the_stock_change_loads_into_an_empty_head(self) -> None:
        rig = released()
        rig.unit.feed_result = (False, "contact")
        rig.reactor.run_callbacks()
        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(  # type: ignore[arg-type]
            FakeGcmd(TOOL="5", PURGE_LENGTH="0.0"))
        assert rig.extruder.lane_loaded is None
        assert rig.old.status == AFCLaneState.NONE
        assert rig.old.tool_loaded is False
        assert rig.new.status == AFCLaneState.ERROR
        assert rig.new.tool_loaded is False
        assert (rig.old.need_purge, rig.new.need_purge) == (False, False)

    def test_after_a_failed_release_the_stock_change_does_everything(self) -> None:
        rig = make_swap()
        rig.old.sensor = True
        rig.swap.cmd_CHANGE_TOOL_PARKED(FakeGcmd(TOOL="5"))  # type: ignore[arg-type]
        assert [failure[0] for failure in rig.afc.error.lane_failures] == ["lane4"]
        assert rig.extruder.lane_loaded == "lane4"
        assert rig.old.status == AFCLaneState.ERROR
        assert rig.new.status == AFCLaneState.LOADED
        assert (rig.old.need_purge, rig.new.need_purge) == (False, False)
        assert rig.reactor.callbacks == []

    def test_a_failure_before_any_filament_moved_needs_no_error_at_the_finish(self) -> None:
        rig = released()
        rig.unit.pull_back_script = lambda *args: (setattr(rig.hub, "state", True), (True, ""))[1]
        rig.reactor.run_callbacks()
        rig.clear()
        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(  # type: ignore[arg-type]
            FakeGcmd(TOOL="5", PURGE_LENGTH="0.0"))
        assert rig.afc.error.lane_failures == []
        assert rig.events == [LED_EVENT]
        # The head is empty and lane5 untouched: the stock CHANGE_TOOL just loads it
        assert rig.extruder.lane_loaded is None
        assert rig.new.status == AFCLaneState.LOADED
        assert (rig.old.need_purge, rig.new.need_purge) == (False, False)

    def test_after_a_good_finish_the_stock_change_finds_the_lane_already_loaded(self) -> None:
        rig = ready()
        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(  # type: ignore[arg-type]
            FakeGcmd(TOOL="5", PURGE_LENGTH="0.0"))
        assert rig.afc.function.get_current_extruder() == "extruder2"
        assert rig.extruder.lane_loaded == "lane5"
        assert rig.new.status == AFCLaneState.TOOLED
        assert rig.new.need_purge is False
        assert rig.afc.in_toolchange is False
        assert rig.afc.error_state is False


# A head picked by a stock tool change with no finish command before it

class TestPickWithoutFinish:
    def test_ready_docked_feed_and_the_old_resident_is_asked_for(self) -> None:
        # CHANGE_TOOL_PARKED TOOL=5, then no finish and a stock T4 onto the same head
        rig = ready()
        rig.pick(rig.extruder)
        job = rig.job()
        assert (job.phase, job.result, job.error) == ("cancelled", "cancelled", NO_FINISH_PICK)
        assert rig.logger.messages == [closed_log(NO_FINISH_PICK)]
        # Still the prestaged state: the head empty, lane5 loaded in its unit. Nothing
        # claims a lane is in the head, so the stock change runs a whole load of lane4.
        assert rig.extruder.lane_loaded is None
        assert rig.new.tool_loaded is False
        assert rig.new.status == AFCLaneState.LOADED
        assert rig.new.need_purge is False
        assert rig.old.status == AFCLaneState.NONE
        assert rig.old.tool_loaded is False
        assert rig.old.need_purge is False
        assert rig.afc.error.lane_failures == []
        assert rig.unit.aborted == []
        assert rig.events == [LED_EVENT]

    def test_ready_docked_feed_and_a_third_lane_is_asked_for(self) -> None:
        rig = SwapRig()
        lane6 = rig.add_lane("lane6", "T6")
        ready(rig=rig)
        rig.pick(rig.extruder)
        assert rig.job().result == "cancelled"
        assert rig.extruder.lane_loaded is None
        assert rig.new.status == AFCLaneState.LOADED
        assert (rig.new.tool_loaded, rig.new.need_purge) == (False, False)
        assert lane6.status == AFCLaneState.LOADED
        assert lane6.tool_loaded is False

    def test_ready_forward_and_the_stock_change_just_loads(self) -> None:
        rig = ready({"feed_position": "forward"})
        rig.pick(rig.extruder)
        assert rig.job().result == "cancelled"
        assert rig.logger.messages == [closed_log(NO_FINISH_PICK)]
        # The head is empty after the pull-back
        assert rig.extruder.lane_loaded is None
        assert rig.old.status == AFCLaneState.NONE
        assert rig.new.status == AFCLaneState.LOADED
        assert (rig.old.need_purge, rig.new.need_purge) == (False, False)

    def test_a_later_parked_swap_on_the_extruder_is_not_refused(self) -> None:
        rig = ready()
        rig.pick(rig.extruder)
        # The stock change put lane4 back into the head
        rig.old.set_tool_loaded(gcmd=GCMD)
        rig.afc.position_saved = False
        rig.clear()
        rig.swap.cmd_CHANGE_TOOL_PARKED(FakeGcmd(TOOL="5"))  # type: ignore[arg-type]
        assert rig.logger.messages == [RELEASE_LOG]
        assert rig.job().phase == "pull_back"
        assert rig.job().result == ""

    def test_a_later_swap_is_not_refused_when_the_pick_sent_no_event(self) -> None:
        rig = ready()
        # The same state reached with no activate event seen
        rig.extruder.park_detector_obj.state = "ACTIVATE"
        rig.old.set_tool_loaded(gcmd=GCMD)
        rig.afc.position_saved = False
        rig.clear()
        rig.swap.cmd_CHANGE_TOOL_PARKED(FakeGcmd(TOOL="5"))  # type: ignore[arg-type]
        assert rig.logger.messages == [closed_log(NO_FINISH_USE), RELEASE_LOG]
        assert rig.job().phase == "pull_back"

    def test_a_stray_later_finish_for_the_lane_is_a_logged_no_op(self) -> None:
        rig = ready()
        rig.pick(rig.extruder)
        rig.clear()
        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(  # type: ignore[arg-type]
            FakeGcmd(TOOL="5", PURGE_LENGTH="0.0"))
        assert rig.logger.messages == [NOTHING_TO_FINISH_LOG]
        assert rig.events == []
        assert rig.afc.error.lane_failures == []

    @pytest.mark.parametrize("feed_position", ["docked", "forward"])
    def test_running_job_is_waited_for_and_closed_by_the_pick(self, feed_position: str) -> None:
        rig = released({"feed_position": feed_position})
        job_ends_at(rig, 100.75)
        rig.pick(rig.extruder)
        job = rig.job()
        assert (job.phase, job.result, job.error) == ("cancelled", "cancelled", waited_pick(1))
        assert rig.afc.error.lane_failures == []
        assert rig.unit.aborted == []
        # A later swap on the extruder is not blocked by the closed record
        assert rig.swap._active_job("extruder2", gcmd=GCMD) is None
        # And a stray later finish is a logged no-op
        rig.clear()
        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(  # type: ignore[arg-type]
            FakeGcmd(TOOL="5", PURGE_LENGTH="0.0"))
        assert rig.logger.messages == [NOTHING_TO_FINISH_LOG]
        assert rig.afc.error.lane_failures == []


# AFC's state at each point of a swap (interface revision 2)

class TestStateTable:
    def state(self, rig: SwapRig) -> Tuple[Any, ...]:
        """
        :param rig: the rig
        :return tuple: lane4 status and tool_loaded, lane5 status and tool_loaded, the
            extruder's lane_loaded, need_purge of both lanes
        """
        return (rig.old.status, rig.old.tool_loaded, rig.new.status, rig.new.tool_loaded,
                rig.extruder.lane_loaded, rig.old.need_purge, rig.new.need_purge)

    def last_save(self, rig: SwapRig) -> Tuple[Any, ...]:
        """
        :param rig: the rig
        :return tuple: the last save_vars event
        """
        return [event for event in rig.events if event[0] == "afc.save_vars"][-1]

    def test_after_the_release(self) -> None:
        rig = make_swap()
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert self.state(rig) == (AFCLaneState.TOOL_UNLOADING, False, AFCLaneState.LOADED,
                                   False, None, False, False)
        assert self.last_save(rig) == saved(None, "Tool Unloading", "Loaded", [])

    @pytest.mark.parametrize("feed_position", ["docked", "forward"])
    def test_after_the_pull_back(self, feed_position: str) -> None:
        rig = released({"feed_position": feed_position})
        assert rig.swap._do_pull_back(rig.job()) == ""
        assert self.state(rig) == (AFCLaneState.NONE, False, AFCLaneState.LOADED, False, None,
                                   False, False)
        assert rig.events[-1] == saved(None, "None", "Loaded", [])

    def test_ready_after_a_good_docked_feed(self) -> None:
        rig = released()
        rig.reactor.run_callbacks()
        assert rig.job().phase == "ready"
        assert self.state(rig) == (AFCLaneState.NONE, False, AFCLaneState.LOADED, False, None,
                                   False, False)
        # Saved right after the writes, and it was the feed that wrote it
        assert rig.events[-1] == saved(None, "None", "Loaded", [])
        assert rig.events[-2] == ("unit.feed", "lane5", "extruder2")

    def test_ready_after_a_pull_back_only(self) -> None:
        rig = released({"feed_position": "forward"})
        rig.reactor.run_callbacks()
        assert rig.job().phase == "ready"
        assert self.state(rig) == (AFCLaneState.NONE, False, AFCLaneState.LOADED, False, None,
                                   False, False)
        assert "unit.feed" not in rig.names()

    @pytest.mark.parametrize("feed_position", ["docked", "forward"])
    def test_after_the_finish(self, feed_position: str) -> None:
        rig = ready({"feed_position": feed_position})
        rig.new.need_purge = True
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.job().result == "ok"
        # The purge cleared need_purge, as do_poop_kick_wipe always does
        assert self.state(rig) == (AFCLaneState.NONE, False, AFCLaneState.TOOLED, True,
                                   "lane5", False, False)
        assert self.last_save(rig) == saved("lane5", "None", "Tooled", [])

    @pytest.mark.parametrize("feed_position", ["docked", "forward"])
    def test_head_picked_without_a_finish(self, feed_position: str) -> None:
        rig = ready({"feed_position": feed_position})
        rig.pick(rig.extruder)
        assert rig.job().result == "cancelled"
        assert self.state(rig) == (AFCLaneState.NONE, False, AFCLaneState.LOADED, False, None,
                                   False, False)

    @pytest.mark.parametrize("feed_position", ["docked", "forward"])
    def test_head_picked_without_a_finish_while_the_job_runs(self, feed_position: str) -> None:
        rig = released({"feed_position": feed_position})
        job_ends_at(rig, 100.5)
        rig.pick(rig.extruder)
        assert rig.job().result == "cancelled"
        # What AFC's tool change reads once its tool_swap returns
        assert self.state(rig) == (AFCLaneState.NONE, False, AFCLaneState.LOADED, False, None,
                                   False, False)

    @pytest.mark.parametrize("feed_position", ["docked", "forward"])
    def test_a_failed_finish(self, feed_position: str) -> None:
        rig = ready({"feed_position": feed_position})
        rig.unit.engage_result = (False, "no_filament")
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.job().result == "failed"
        assert rig.job().engaged is False
        assert "the tool change for lane5 loads it" in rig.afc.error.lane_failures[0][1]
        # AFC's lane error marks the lane; nothing claims it is in the head
        assert self.state(rig) == (AFCLaneState.NONE, False, AFCLaneState.ERROR, False, None,
                                   False, False)
        assert [failure[0] for failure in rig.afc.error.lane_failures] == ["lane5"]
        assert "afc.move_e_pos" not in rig.names()
        assert "afc.do_poop_kick_wipe" not in rig.names()


class TestFinishFailBehindAnOccupiedHub:
    def test_a_prestaged_lane_is_pulled_back_and_the_message_says_so(self) -> None:
        rig = occupied()
        rig.swap._finish_fail(rig.job(), "too cold", gcmd=GCMD)
        assert rig.afc.error.lane_failures == [
            ("lane5", "parked swap finish failed: too cold\nlane5 was pulled back to its "
                      "unit. Once the issue is resolved the tool change for lane5 loads it.",
             True)]
        assert rig.hub.state is False
        assert rig.events[:2] == UNSTAGE_EVENTS

    def test_a_pull_back_that_fails_is_said_with_afcs_own_advice(self) -> None:
        rig = occupied()
        rig.unit.pull_back_script = None
        rig.unit.pull_back_result = (False, "jam")
        rig.swap._finish_fail(rig.job(), "too cold", gcmd=GCMD)
        assert rig.afc.error.lane_failures == [
            ("lane5", "parked swap finish failed: too cold\nPulling lane5 back to its unit "
                      "failed: jam\nlane5 is not set as loaded in extruder2, but its filament "
                      "is past the hub and the hub reads occupied, so the tool change cannot "
                      "load it from there. Retract it with LANE_MOVE for lane5 until the hub "
                      "is no longer triggered, or run AFC_RESET and select lane5, then resume.",
             True)]

    def test_a_lane_not_prestaged_behind_an_occupied_hub_gets_the_advice_only(self) -> None:
        rig = ready({"feed_position": "forward"})
        rig.hub.state = True
        rig.swap._finish_fail(rig.job(), "feed failed", gcmd=GCMD)
        text = rig.afc.error.lane_failures[0][1]
        assert text.startswith("parked swap finish failed: feed failed\nlane5 is not set as "
                               "loaded in extruder2, but its filament is past the hub")
        assert "unit.pull_back" not in rig.names()

    def test_the_finish_of_a_too_cold_head_ends_with_the_lane_in_its_unit(self) -> None:
        rig = occupied()
        rig.extruder.heater._target = 0.0
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.job().result == "failed"
        assert rig.hub.state is False
        assert (rig.new.status, rig.extruder.lane_loaded) == (AFCLaneState.ERROR, None)
        assert "was pulled back to its unit" in rig.afc.error.lane_failures[0][1]


class TestWaitForStop:
    def test_returns_when_the_job_ends(self) -> None:
        rig = released()
        rig.reactor.on_pause = rig.reactor.run_callbacks
        rig.swap._wait_for_stop(rig.job())
        assert rig.reactor.pauses == [0.05]
        assert rig.job().phase == "ready"

    def test_a_job_already_ended_is_not_waited_for(self) -> None:
        rig = ready()
        rig.swap._wait_for_stop(rig.job())
        assert rig.reactor.pauses == []

    def test_gives_up_after_the_stop_wait(self) -> None:
        rig = released()
        job = rig.job()
        job.stop_reason = "stop"
        rig.swap._wait_for_stop(job)
        assert rig.reactor.now == pytest.approx(110.0, abs=0.06)
        assert (job.phase, job.result, job.report_at_finish) == ("failed", "failed", True)
        assert job.error == "stop and the unit did not stop within 10s"
        assert STOP_WAIT_S == 10.0

    def test_never_while_a_move_of_the_module_is_still_running(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = SwapRig()
        add_mover(rig, monkeypatch)
        released(rig=rig)
        job = rig.job()
        job.stop_reason = "stop"
        # A chunk of the module's own ends at print time 25, 15 s from now
        rig.swap.mover.last_end["lane_drive"] = 25.0
        rig.swap._wait_for_stop(job)
        assert rig.reactor.now - 90.0 >= 25.0 + 0.3 + 0.1
        assert job.phase == "failed"


class TestFinishFailsAfterTheEngage:
    @pytest.mark.parametrize("feed_position", ["docked", "forward"])
    def test_the_message_does_not_promise_a_stock_load(self, feed_position: str) -> None:
        rig = ready({"feed_position": feed_position})
        rig.extruder.tool_end = "PA1"
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        job = rig.job()
        assert (job.phase, job.result, job.engaged) == ("failed", "failed", True)
        lane_name, text, pause = rig.afc.error.lane_failures[0]
        assert (lane_name, pause) == ("lane5", True)
        assert "SET_LANE_LOADED LANE=lane5" in text
        assert "loads it" not in text
        assert rig.unit.aborted == []
        assert rig.extruder.lane_loaded is None
        assert rig.new.tool_loaded is False
        assert rig.new.status == AFCLaneState.ERROR
        assert "afc.do_poop_kick_wipe" not in rig.names()
        assert "afc.restore_pos" not in rig.names()


# Design 6.7: the module writes no heater target, ever

class TestNoHeaterTargetWritten:
    @pytest.mark.parametrize("feed_position", ["docked", "forward"])
    def test_release_job_and_finish(self, feed_position: str) -> None:
        rig = make_swap({"feed_position": feed_position})
        rig.swap.cmd_CHANGE_TOOL_PARKED(FakeGcmd(TOOL="5"))  # type: ignore[arg-type]
        rig.reactor.run_callbacks()
        # The head arrives still climbing to the print's target
        rig.extruder.heater.readings = [(190.0, 220.0, True), (219.0, 220.0, True)]
        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(  # type: ignore[arg-type]
            FakeGcmd(TOOL="5", PURGE_LENGTH="0.0"))
        assert rig.job().result == "ok"
        assert rig.extruder.heater.reads >= 3
        assert rig.extruder.heater.target_temp == 220.0
        assert len(rig.scripts()) >= 3
        assert_no_heater_write(rig)

    def test_a_cold_release(self) -> None:
        rig = make_swap()
        rig.extruder.heater.temp = 25.0
        rig.extruder.heater._target = 0.0
        rig.swap.cmd_CHANGE_TOOL_PARKED(FakeGcmd(TOOL="5"))  # type: ignore[arg-type]
        assert rig.job().result == "failed"
        assert rig.extruder.heater.target_temp == 0.0
        assert_no_heater_write(rig)

    def test_a_failed_job_and_its_error_at_the_finish(self) -> None:
        rig = make_swap()
        rig.swap.cmd_CHANGE_TOOL_PARKED(FakeGcmd(TOOL="5"))  # type: ignore[arg-type]
        rig.unit.feed_result = (False, "contact")
        rig.reactor.run_callbacks()
        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(  # type: ignore[arg-type]
            FakeGcmd(TOOL="5", PURGE_LENGTH="0.0"))
        assert rig.job().result == "failed"
        assert_no_heater_write(rig)

    @pytest.mark.parametrize("feed_position", ["docked", "forward"])
    def test_a_finish_with_no_preheat(self, feed_position: str) -> None:
        rig = ready({"feed_position": feed_position})
        rig.extruder.heater.temp = 30.0
        rig.extruder.heater._target = 0.0
        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(  # type: ignore[arg-type]
            FakeGcmd(TOOL="5", PURGE_LENGTH="0.0"))
        assert rig.job().result == "failed"
        assert rig.extruder.heater.target_temp == 0.0
        assert "afc.do_poop_kick_wipe" not in rig.names()
        assert_no_heater_write(rig)

    def test_a_failed_forward_feed_a_cancel_and_a_foreign_pick(self) -> None:
        rig = ready({"feed_position": "forward"})
        rig.unit.feed_result = (False, "contact")
        rig.swap.cmd_CHANGE_TOOL_PARKED_FINISH(  # type: ignore[arg-type]
            FakeGcmd(TOOL="5", PURGE_LENGTH="0.0"))
        assert_no_heater_write(rig)

        rig = released()
        rig.swap.cmd_AFC_PARKED_SWAP_CANCEL(FakeGcmd())  # type: ignore[arg-type]
        rig.reactor.run_callbacks()
        rig.swap.cmd_AFC_PARKED_SWAP_STATUS(FakeGcmd())  # type: ignore[arg-type]
        assert rig.job().result == "cancelled"
        assert_no_heater_write(rig)

        rig = released()
        job_ends_at(rig, 100.5)
        rig.pick(rig.extruder)
        assert rig.job().result == "cancelled"
        assert_no_heater_write(rig)

    def test_the_source_names_no_heater_write(self) -> None:
        with open(swap_module.__file__) as handle:
            source = handle.read()
        code = [line.split("#")[0] for line in source.splitlines()]
        text = "\n".join(code)
        for name in ("set_temperature", "set_temp(", "M104", "M109", "SET_HEATER_TEMPERATURE",
                     "capture_toolhead_temp(", "restore_toolhead_temp(", "_heat_next_extruder",
                     "_cooldown_last_extruder", "._check_extruder_temp("):
            assert name not in text


# Stage 3: into the gears on the docked head

EXTRUDER_STEPPER = "extruder2"
# The fake MCU's print time runs 90 s behind the reactor clock, which starts at 100
GEAR_START = 10.0 + 0.25 + 0.05


def gear_rig(monkeypatch: pytest.MonkeyPatch, values: Any = None, rig: Any = None) -> SwapRig:
    """
    A released rig whose extruder2 has a stepper the mover can drive and whose unit feeds
    lane5 to the head's sensor. `gear_feed_distance` is 4 mm unless given: tool_stn is 50
    and the margin short of the hot end 45.

    :param monkeypatch: pytest's monkeypatch
    :param values: `[AFC_parked_swap]` options
    :param rig: a rig prepared by the test
    :return SwapRig: the rig, its job greenlet queued
    """
    if rig is None:
        rig = SwapRig()
    if not hasattr(rig, "lib"):
        add_mover(rig, monkeypatch)
    options = {"gear_feed_distance": 4.0}
    options.update(values or {})
    released(options, rig)

    def feed(lane: Any, extruder: Any, should_stop: Any) -> Tuple[bool, str]:
        lane.sensor = True
        return True, ""

    rig.unit.feed_script = feed
    return rig


def gear_segment_events(start: float, names: Any = (EXTRUDER_STEPPER,)) -> List[Tuple[Any, ...]]:
    """
    :param start: print time at which the segment starts
    :param names: the steppers moved in step
    :return list: the events of one 1 mm segment at 5 mm/s and 300 mm/s^2
    """
    ramp = 5.0 / 300.0
    end = start + 2 * ramp + (1.0 - ramp * 5.0) / 5.0
    events: List[Tuple[Any, ...]] = []
    for name in names:
        events += [
            ("trapq_append", round(start, 6), 1.0),
            ("generate_steps", name, round(end, 6), "private_trapq_1", "private_sk_x_1"),
            ("trapq_finalize_moves", "private_trapq_1"),
            ("toolhead.note_mcu_movequeue_activity", round(end, 6)),
        ]
    return events


class TestHotEndMargin:
    def test_afcs_tip_forming_defaults_without_the_section(self) -> None:
        rig = make_swap()
        assert rig.swap._hot_end_margin() == 35.0 + 10.0

    def test_the_sections_own_values(self) -> None:
        rig = make_swap()
        rig.printer._objects["AFC_form_tip"] = FakeTip(0.0)
        assert rig.swap._hot_end_margin() == 30.0 + 8.0


class TestGearFeedRefusal:
    def refusal(self, distance: float) -> str:
        """
        :param distance: gear_feed_distance for extruder2, whose tool_stn is 50
        :return str: what the limit check says
        """
        rig = make_swap({"gear_feed_distance": distance})
        return rig.swap._gear_feed_refusal("extruder2", rig.extruder)  # type: ignore[arg-type]

    def test_off(self) -> None:
        assert self.refusal(0.0) == ""

    def test_below_the_limit(self) -> None:
        assert self.refusal(4.9) == ""

    def test_at_the_limit(self) -> None:
        assert self.refusal(5.0) == ("gear_feed_distance 5 for extruder2 must be below its "
                                     "tool_stn (50) less 45mm short of the hot end")

    def test_above_the_limit(self) -> None:
        assert self.refusal(60.0).startswith("gear_feed_distance 60 for extruder2 must be")

    def test_a_docked_swap_over_the_limit_is_refused_cleanly(self) -> None:
        rig = make_swap({"gear_feed_distance": 20})
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages == [
            refused("gear_feed_distance 20 for extruder2 must be below its tool_stn (50) less "
                    "45mm short of the hot end")]
        assert rig.events == []
        assert rig.job().result == "refused"

    def test_a_forward_swap_does_not_use_the_distance(self) -> None:
        rig = make_swap({"gear_feed_distance": 20, "feed_position": "forward"})
        assert rig.swap._release_refusal(rig.new,
                                         gcmd=GCMD) == ("", "extruder2")  # type: ignore[arg-type]


class TestHandleReadyGearFeed:
    def test_a_distance_within_the_limit_is_not_warned_about(self) -> None:
        rig = make_swap({"gear_feed_distance": 4})
        rig.swap._handle_ready()
        assert rig.logger.messages == []

    def test_a_distance_over_the_limit_is_warned_about(self) -> None:
        rig = make_swap({"gear_feed_distance": 20})
        rig.swap._handle_ready()
        assert rig.logger.messages == [
            ("warning", "AFC_parked_swap: gear_feed_distance 20 for extruder2 must be below "
                        "its tool_stn (50) less 45mm short of the hot end. Every parked swap "
                        "on extruder2 is refused until it is.")]

    def test_forward_ignores_the_distance_with_one_warning(self) -> None:
        rig = make_swap({"gear_feed_distance": 20, "feed_position": "forward"})
        rig.swap._handle_ready()
        assert rig.logger.messages == [
            ("warning", "AFC_parked_swap: gear_feed_distance for extruder2 is ignored, its "
                        "feed_position is forward and the head is picked up when it is fed")]

    def test_an_extruder_that_is_not_listed_is_not_looked_at(self) -> None:
        rig = SwapRig()
        add_other_head(rig)
        make_swap({"gear_feed_distance": 20, "feed_position": "forward"}, rig)
        rig.swap._handle_ready()
        assert len(rig.logger.messages) == 1


class TestExtruderStepper:
    def test_the_klipper_extruders_stepper(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = SwapRig()
        add_mover(rig, monkeypatch)
        make_swap(rig=rig)
        stepper = rig.swap._extruder_stepper(rig.extruder)  # type: ignore[arg-type]
        assert stepper is rig.extruder.toolhead_extruder.stepper
        assert stepper.get_name() == "extruder2"

    def test_no_klipper_extruder(self) -> None:
        rig = make_swap()
        assert rig.swap._extruder_stepper(rig.extruder) is None  # type: ignore[arg-type]

    def test_an_extruder_without_an_extruder_stepper(self) -> None:
        rig = make_swap()
        rig.extruder.toolhead_extruder = object()
        assert rig.swap._extruder_stepper(rig.extruder) is None  # type: ignore[arg-type]


class TestGearFeed:
    def test_off_by_default(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = gear_rig(monkeypatch, {"gear_feed_distance": 0})
        rig.reactor.run_callbacks()
        assert rig.events == PULL_BACK_EVENTS + FEED_EVENTS
        assert rig.logger.messages == [READY_LOG]
        assert rig.job().gear_fed == 0.0
        assert rig.job().engaged is False

    def test_the_unit_engages_then_the_extruder_draws_the_filament_in(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = gear_rig(monkeypatch)
        job = rig.job()
        job.phase = "feed"
        rig.new.sensor = True
        assert rig.swap._gear_feed(job) == ""
        # Four 1 mm moves; each is waited for, then the next starts 0.3 s after now
        starts = [event[1] for event in rig.events if event[0] == "trapq_append"]
        assert starts[0] == pytest.approx(GEAR_START)
        assert len(starts) == 4
        assert rig.events[0] == ENGAGE_EVENT
        assert rig.events[1:5] == gear_segment_events(starts[0])
        assert rig.extruder.toolhead_extruder.stepper.kinematics == "extruder2_own_sk"
        assert rig.events[-1] == ("unit.gripped", "lane5", "extruder2", 4.0)
        assert stepper_moves(rig, rig.extruder.toolhead_extruder.stepper) == [1.0] * 4
        speeds = {(args[12], args[13]) for args in rig.lib.append_args}
        assert speeds == {(5.0, 300.0)}
        assert job.engaged is True
        assert job.gear_fed == 4.0
        assert rig.unit.gripped == [("lane5", "extruder2", 4.0)]
        assert rig.logger.messages == []
        assert forbidden_events(rig) == []

    def test_the_job_ends_ready_with_the_lane_still_only_prestaged(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = gear_rig(monkeypatch)
        rig.reactor.run_callbacks()
        job = rig.job()
        assert (job.phase, job.engaged, job.gear_fed) == ("ready", True, 4.0)
        assert rig.logger.messages == [READY_LOG]
        assert rig.swap.get_status()["jobs"]["extruder2"] == {
            "phase": "ready", "outgoing": "lane4", "incoming": "lane5", "result": "",
            "error": "", "feed_position": "docked", "gear_fed": 4.0, "tip_form": "attached",
            "tip_form_time": 0.0}
        # AFC's state: not loaded, the head empty, as saved when the feed ended
        assert (rig.new.status, rig.new.tool_loaded) == (AFCLaneState.LOADED, False)
        assert rig.extruder.lane_loaded is None
        assert rig.new.need_purge is False
        saves = [event for event in rig.events if event[0] == "afc.save_vars"]
        assert saves[-1] == saved(None, "None", "Loaded", [])
        assert forbidden_events(rig) == []
        assert rig.extruder.heater.writes == []
        assert rig.afc.forbidden_calls == []
        allowed = {"unit.pull_back", "unit.feed", "unit.engage", "unit.gripped",
                   "afc.save_vars", "trapq_append", "generate_steps", "trapq_finalize_moves",
                   "toolhead.note_mcu_movequeue_activity"}
        assert set(rig.names()) == allowed

    def test_a_klipper_that_cannot_run_the_move_leaves_the_lane_at_the_sensor(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = gear_rig(monkeypatch)
        rig.printer._objects["motion_queuing"] = object()
        rig.reactor.run_callbacks()
        assert rig.logger.messages == [
            ("info", "Parked swap on extruder2: lane5 is not fed into the gears, this Klipper "
                     "generates steps through motion_queuing, the parked moves of a stepper "
                     "unit need the Snapmaker U1's Klipper"),
            READY_LOG]
        assert rig.events == PULL_BACK_EVENTS + FEED_EVENTS
        assert (rig.job().phase, rig.job().engaged, rig.job().gear_fed) == ("ready", False, 0.0)

    def test_a_head_without_a_sensor(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = gear_rig(monkeypatch)
        rig.extruder.has_toolhead_sensor = False
        rig.new.sensor = True
        assert rig.swap._gear_feed(rig.job()) == ""
        assert rig.logger.messages == [
            ("info", "Parked swap on extruder2: lane5 is not fed into the gears, extruder2 has "
                     "no toolhead sensor to tell where the filament is")]
        assert rig.events == []

    def test_a_partial_prestage_is_not_fed_into_the_gears(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = gear_rig(monkeypatch)
        # The unit's feed met resistance before the sensor and still said ok
        rig.unit.feed_script = None
        rig.reactor.run_callbacks()
        assert rig.logger.messages == [
            ("info", "Parked swap on extruder2: lane5 is not fed into the gears, lane5 did not "
                     "reach the toolhead sensor of extruder2"),
            READY_LOG]
        assert rig.events == PULL_BACK_EVENTS + FEED_EVENTS
        assert rig.job().engaged is False

    def test_an_extruder_whose_stepper_cannot_be_driven(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = gear_rig(monkeypatch)
        rig.extruder.toolhead_extruder = None
        rig.reactor.run_callbacks()
        assert rig.logger.messages == [
            ("info", "Parked swap on extruder2: lane5 is not fed into the gears, extruder2 has "
                     "no extruder stepper to drive"),
            READY_LOG]
        assert rig.job().phase == "ready"
        assert rig.job().gear_fed == 0.0

    def test_a_unit_that_cannot_take_the_filament_up_fails_the_job(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = gear_rig(monkeypatch)
        rig.unit.engage_result = (False, "BMCU not connected")
        rig.reactor.run_callbacks()
        job = rig.job()
        reason = "BMCU_1 could not take up lane5: BMCU not connected"
        assert (job.phase, job.error, job.engaged, job.gear_fed) == ("failed", reason, False, 0.0)
        assert rig.logger.messages == [failed_log(reason)]
        assert "trapq_append" not in rig.names()
        assert rig.unit.gripped == []

    def test_a_unit_with_neither_engage_nor_gripped(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = SwapRig()
        rig.unit = TwoMethodUnit(rig.events)
        rig.old.unit_obj = rig.unit
        rig.new.unit_obj = rig.unit
        gear_rig(monkeypatch, rig=rig)
        rig.reactor.run_callbacks()
        job = rig.job()
        # Without a grip record the unit's own load could not take a gripped lane over
        assert (job.phase, job.engaged, job.gear_fed) == ("ready", False, 0.0)
        assert stepper_moves(rig, rig.extruder.toolhead_extruder.stepper) == []
        assert rig.logger.messages == [
            ("info", "Parked swap on extruder2: lane5 is not fed into the gears, unit Plain_1 "
                     "keeps no record of a grip for its own load"),
            READY_LOG]

    def test_a_unit_that_keeps_a_grip_record_without_an_engage(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = SwapRig()
        rig.unit = TwoMethodUnit(rig.events)
        gripped: List[float] = []
        rig.unit.parked_swap_gripped = (  # type: ignore[attr-defined]
            lambda lane, extruder, mm: gripped.append(mm))
        rig.old.unit_obj = rig.unit
        rig.new.unit_obj = rig.unit
        gear_rig(monkeypatch, rig=rig)
        rig.reactor.run_callbacks()
        assert (rig.job().engaged, rig.job().gear_fed) == (True, 4.0)
        assert gripped == [4.0]
        assert "unit.engage" not in rig.names()

    def test_a_lane_behind_an_occupied_hub_is_not_fed_into_the_gears(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = gear_rig(monkeypatch)

        def feed(lane: Any, extruder: Any, should_stop: Any) -> Tuple[bool, str]:
            # A real hub switch sees the filament pass
            lane.sensor = True
            rig.hub.state = True
            return True, ""

        rig.unit.feed_script = feed
        rig.reactor.run_callbacks()
        job = rig.job()
        assert (job.phase, job.engaged, job.gear_fed) == ("ready", False, 0.0)
        assert "unit.engage" not in rig.names()
        assert rig.logger.messages == [
            ("info", "Parked swap on extruder2: lane5 is not fed into the gears, the hub of "
                     "lane5 reads occupied"),
            READY_LOG]

    def test_a_follower_turns_in_step_and_is_switched_off_after(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = SwapRig()
        add_mover(rig, monkeypatch)
        follower = FakeMcuStepper(rig.events, "lane_drive", rig.lib,
                                  rig.enables.lookup_enable("lane_drive"))
        rig.steppers.append(follower)
        rig.unit = FollowerUnit(rig.events, follower)
        rig.old.unit_obj = rig.unit
        rig.new.unit_obj = rig.unit
        gear_rig(monkeypatch, rig=rig)
        rig.reactor.run_callbacks()
        assert rig.job().gear_fed == 4.0
        # Both really got steps, each on its own private queue
        assert follower.stepped == pytest.approx([1.0] * 4)
        assert stepper_moves(rig, rig.extruder.toolhead_extruder.stepper) == [1.0] * 4
        assert rig.events[-2][:2] == ("motor_disable", "lane_drive")
        assert rig.events[-1] == ("unit.gripped", "lane5", "extruder2", 4.0)
        assert follower.enable.enabled is False

    def test_a_cancel_between_two_moves_leaves_what_was_fed(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = gear_rig(monkeypatch)
        stepper = rig.extruder.toolhead_extruder.stepper
        moves: List[int] = []

        def cancel_after_two() -> None:
            moves.append(1)
            if len(moves) == 2:
                rig.swap.cmd_AFC_PARKED_SWAP_CANCEL(FakeGcmd())  # type: ignore[arg-type]

        stepper.after_move = cancel_after_two
        rig.reactor.run_callbacks()
        job = rig.job()
        assert (job.phase, job.result) == ("cancelled", "cancelled")
        assert job.error == "cancelled by AFC_PARKED_SWAP_CANCEL"
        assert job.gear_fed == 2.0
        assert job.engaged is True
        # The unit is told what was fed, and its abort leaves an engaged lane as it is
        assert rig.unit.gripped == [("lane5", "extruder2", 2.0)]
        assert rig.unit.aborted == ["lane5"]
        assert (rig.new.status, rig.new.tool_loaded) == (AFCLaneState.LOADED, False)
        assert rig.extruder.lane_loaded is None

    def test_a_stop_before_the_first_move(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = gear_rig(monkeypatch)
        job = rig.job()
        rig.new.sensor = True
        rig.swap._request_stop(job, "stop now")
        assert rig.swap._gear_feed(job) == "stop now"
        assert job.gear_fed == 0.0
        assert rig.events == [ENGAGE_EVENT, ("unit.gripped", "lane5", "extruder2", 0.0)]

    def test_a_motor_found_switched_off_ends_the_feed_and_the_job_still_ends_ready(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = gear_rig(monkeypatch)
        stepper = rig.extruder.toolhead_extruder.stepper
        stepper.after_move = switch_off_in_move(rig, stepper)
        rig.reactor.run_callbacks()
        job = rig.job()
        assert rig.logger.messages == [
            ("info", "Parked swap on extruder2: extruder2 was switched off during the feed "
                     "into the gears, lane5 is left 1mm in"),
            READY_LOG]
        # The cut move counts as commanded
        assert (job.phase, job.gear_fed) == ("ready", 1.0)
        assert rig.unit.gripped == [("lane5", "extruder2", 1.0)]
        assert stepper_moves(rig, stepper) == [1.0]

    def test_forward_never_feeds_the_gears(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = gear_rig(monkeypatch, {"feed_position": "forward"})
        rig.reactor.run_callbacks()
        assert rig.events == PULL_BACK_EVENTS
        assert rig.job().gear_fed == 0.0


class TestFinishAfterAGearFeed:
    def test_no_second_engage_and_tool_stn_less_what_was_fed(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = gear_rig(monkeypatch)
        rig.reactor.run_callbacks()
        rig.clear()
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.job().result == "ok"
        assert "unit.engage" not in rig.names()
        moves = [event for event in rig.events if event[0] == "afc.move_e_pos"]
        assert moves == [("afc.move_e_pos", 50.0 - 4.0, 25.0, "tool stn", False)]
        # The temperature check comes before that move through the hot end
        assert rig.extruder.heater.reads >= 2
        assert (rig.new.status, rig.new.tool_loaded) == (AFCLaneState.TOOLED, True)
        assert rig.extruder.lane_loaded == "lane5"
        assert_no_heater_write(rig)

    def test_a_cold_head_moves_nothing_through_the_hot_end(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = gear_rig(monkeypatch)
        rig.reactor.run_callbacks()
        rig.clear()
        rig.extruder.heater._target = 0.0
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.job().result == "failed"
        assert "afc.move_e_pos" not in rig.names()
        # The unit holds the filament: the message says so
        assert "SET_LANE_LOADED LANE=lane5" in rig.afc.error.lane_failures[0][1]
        assert rig.extruder.lane_loaded is None

    def test_the_move_to_the_nozzle_is_never_negative(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = gear_rig(monkeypatch)
        rig.reactor.run_callbacks()
        rig.clear()
        rig.job().gear_fed = 80.0
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        moves = [event for event in rig.events if event[0] == "afc.move_e_pos"]
        assert moves == [("afc.move_e_pos", 0.0, 25.0, "tool stn", False)]

    def test_a_job_cancelled_in_the_gear_feed_is_only_logged_at_the_finish(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = gear_rig(monkeypatch)
        stepper = rig.extruder.toolhead_extruder.stepper
        stepper.after_move = lambda: rig.swap.cmd_AFC_PARKED_SWAP_CANCEL(  # type: ignore[arg-type]
            FakeGcmd())
        rig.reactor.run_callbacks()
        rig.clear()
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        # No lane was left half way: the stock tool change takes over from the unit's record
        assert rig.afc.error.lane_failures == []
        assert rig.logger.messages == [
            ("info", "CHANGE_TOOL_PARKED_FINISH: the parked swap on extruder2 cancelled "
                     "(cancelled by AFC_PARKED_SWAP_CANCEL) and left no lane half way, the "
                     "tool change does the swap")]


# Stage 5: the tip formed on the docked head (design 6.8)

# A whole swap with `tip_form: attached` as recorded from the module before stage 5: the
# release, the background job and the finish with a purge of 12 mm. Every G-code line, every
# unit call and every other call the module makes must stay exactly this. One event was added
# since on purpose, the owner's call: the save of the lane written out of the head once it is
# docked (the 27th, after the spool is cleared).
ATTACHED_SWAP_GOLDEN: List[Tuple[Any, ...]] = [
    ("delta.set_start_time",),
    ("afc.save_pos",),
    ("afc.save_vars", {"extruder2": "lane4"}, {"lane4": "Tool Unloading", "lane5": "Loaded"}, []),
    ("afc._set_display_status", "retraction", True),
    ("function.check_absolute_mode", "CHANGE_TOOL_PARKED"),
    ("afc.move_z_pos", 5.5, "Parked swap quick pull", True),
    ("unit.lane_unloading", "lane4"),
    ("afc.move_e_pos", -2, 26.0, "Quick Pull", False),
    ("function.log_toolhead_pos", "TOOL_UNLOAD quick pull: "),
    ("lane.disable_buffer", "lane4"),
    ("lane.sync_to_extruder", "lane4"),
    ("lane.select_lane", "lane4"),
    ("unit.pre_tip", "lane4", "extruder2"),
    ("afc.do_tool_cut_tip_form", "lane4", "extruder2"),
    ("lane.sync_to_extruder", "lane4"),
    ("lane.assist_move.start", "lane4", 26.0, True, True),
    ("afc.move_e_pos", -60.0, 26.0, "Parked swap STN unload", True),
    ("lane.assist_move.end", "lane4"),
    ("function.log_toolhead_pos", "Parked swap STN unload after "),
    ("delta.log_with_time", "Unloaded from toolhead"),
    ("afc.save_vars", {"extruder2": "lane4"}, {"lane4": "Tool Unloading", "lane5": "Loaded"}, []),
    ("lane.unsync_to_extruder", "lane4"),
    ("gcode", "PARK_EXTRUDER2"),
    ("gcode", "M400"),
    ("function.handle_activate_extruder",),
    ("spool.set_active_spool", ""),
    ("afc.save_vars", {"extruder2": None}, {"lane4": "Tool Unloading", "lane5": "Loaded"}, []),
    ("afc._set_display_status", "retraction", False),
    ("delta.log_with_time", "Parked swap: head docked, background job starts"),
    ("register_callback",),
    ("unit.pull_back", "lane4", "extruder2"),
    ("afc.save_vars", {"extruder2": None}, {"lane4": "None", "lane5": "Loaded"}, []),
    ("afc.save_vars", {"extruder2": None}, {"lane4": "None", "lane5": "Tool Loading"}, []),
    ("unit.feed", "lane5", "extruder2"),
    ("afc.save_vars", {"extruder2": None}, {"lane4": "None", "lane5": "Loaded"}, []),
    ("unit.lane_tool_unloaded", "lane4"),
    ("delta.set_start_time",),
    ("afc.save_pos",),
    ("function.check_homed",),
    ("function.check_absolute_mode", "CHANGE_TOOL_PARKED_FINISH"),
    ("lane.tool_swap", "lane5"),
    ("afc._set_display_status", "pushing", True),
    ("afc.save_vars", {"extruder2": None}, {"lane4": "None", "lane5": "Tool Loading"}, []),
    ("unit.lane_loading", "lane5"),
    ("gcode", "MOVE_TO_DISCARD_FILAMENT_POSITION EXTRUDER=extruder2"),
    ("delta.log_with_time", "Parked swap: After park"),
    ("function.log_toolhead_pos", ""),
    ("unit.engage", "lane5", "extruder2"),
    ("afc.save_vars", {"extruder2": None}, {"lane4": "None", "lane5": "Tool Loaded"}, []),
    ("lane.select_lane", "lane5"),
    ("lane.sync_to_extruder", "lane5"),
    ("unit.lane_tool_loaded_gears", "lane5"),
    ("afc.move_e_pos", 50.0, 25.0, "tool stn", False),
    ("delta.log_with_time", "Filament loaded to nozzle"),
    ("lane.set_tool_loaded", "lane5", True),
    ("lane.enable_buffer", "lane5", True),
    ("afc.save_vars", {"extruder2": "lane5"}, {"lane4": "None", "lane5": "Tooled"}, []),
    ("afc._set_display_status", "pushing", False),
    ("unit.lane_tool_loaded", "lane5"),
    ("lane.espooler.do_assist_move", "lane5"),
    ("afc.do_poop_kick_wipe", "lane5", "extruder2", 12.0),
    ("lane.enable_fault_detection", "lane5"),
    ("spool.set_active_spool", 7),
    ("unit.lane_tool_loaded", "lane5"),
    ("afc.save_vars", {"extruder2": "lane5"}, {"lane4": "None", "lane5": "Tooled"}, []),
    ("lane.get_td1_data_load", "lane5"),
    ("delta.log_major_delta", "lane5 is now loaded in toolhead", False),
    ("lane.espooler.stats.update_database", "lane5"),
    ("afc.restore_pos",),
    ("delta.log_total_time", "Total change time:"),
]


# The docked rig's move toward the dock: from X 100, below the idle line, along X to
# 200 + (10 - 1.5) - 0.5 = 208 at 200 mm/s. The retract rides on the first
# 15 x 200 / 80 = 37.5 mm of it, of which the Z hop takes 0.5 mm.
DOCK_PART_X = round(100.0 + math.sqrt(37.5 ** 2 - 0.5 ** 2), 6)

# The docked release of lane4 for lane5, up to and including the start of the job
DOCKED_RELEASE_EVENTS: List[Tuple[Any, ...]] = [
    ("delta.set_start_time",),
    ("afc.save_pos",),
    saved("lane4", "Tool Unloading", "Loaded", []),
    ("afc._set_display_status", "retraction", True),
    ("function.check_absolute_mode", "CHANGE_TOOL_PARKED"),
    ("unit.lane_unloading", "lane4"),
    ("afc.move_e_pos", -2, 26.0, "Quick Pull", False),
    ("function.log_toolhead_pos", "TOOL_UNLOAD quick pull: "),
    ("lane.disable_buffer", "lane4"),
    ("lane.sync_to_extruder", "lane4"),
    ("lane.select_lane", "lane4"),
    ("unit.pre_tip_docked", "lane4", "extruder2"),
    # The park path's own acceleration for its first leg, the print's put back after it
    ("gcode", "SET_VELOCITY_LIMIT ACCEL=5000.000"),
    ("toolhead.manual_move", [DOCK_PART_X, 150.0, 5.5, 285.0], 200.0),
    ("toolhead.manual_move", [208.0, 150.0, 5.5, 285.0], 200.0),
    ("gcode", "SET_VELOCITY_LIMIT ACCEL=8000.000"),
    ("function.log_toolhead_pos", "Parked swap move to the dock: "),
    ("lane.unsync_to_extruder", "lane4"),
    ("gcode", "PARK_EXTRUDER2"),
    ("gcode", "M400"),
    ("function.handle_activate_extruder",),
    ("spool.set_active_spool", ""),
    # Written out of the head, still Tool Unloading
    saved(None, "Tool Unloading", "Loaded", []),
    ("afc._set_display_status", "retraction", False),
    ("delta.log_with_time", "Parked swap: head docked, background job starts"),
    ("register_callback",),
]

# What the job moves on the docked head with FakeTip's values (cooling tube 30 + 8, so 23 mm
# after the opening 15; unloading_speed 18; four cooling moves from 10 to 50 mm/s, the step
# 40 / 7), then tool_stn_unload 60 at 26 mm/s, as (mm, mm/s). All are below the 120 mm/s of
# max_extrude_only_velocity.
DOCKED_JOB_MOVES: List[Tuple[float, float]] = [
    (-16.1, 18.0), (-4.6, 9.0), (-2.3, 5.4),
    (8.0, 10.0), (-8.0, 15.714286), (8.0, 21.428571), (-8.0, 27.142857),
    (8.0, 32.857143), (-8.0, 38.571429), (8.0, 44.285714), (-8.0, 50.0),
    (-60.0, 26.0),
]
EXTRUDE_ACCEL = 1500.0

COLD_TEXT = ("extruder2 is at 150.0C, below its min_extrude_temp of 170.0C, so the tip cannot "
             "be formed on the docked head. The parked swap sets no temperature.")
DOCKED_HALF_WAY_TEXT = (
    "lane4 is not set as loaded in extruder2: its filament was taken out of the nozzle on the "
    "docked head, but its tip form, unload or pull-back did not end, so it may still be in "
    "the extruder gears or in the tube. Retract it out of the gears with the extruder if it is "
    "still there, then pull it back with LANE_MOVE for lane4 until the toolhead sensor and "
    "the hub read clear, or run AFC_RESET and select lane4. Then the tool change for lane5 "
    "loads lane5.")


def record_queue(rig: SwapRig, monkeypatch: pytest.MonkeyPatch,
                 after: Any = None) -> List[Tuple[Any, ...]]:
    """
    Record every queue_moves call of the module's mover, then make it.

    :param rig: a rig with the mover's fakes
    :param monkeypatch: pytest's monkeypatch
    :param after: called with the number of calls so far after each one
    :return list: (stepper names, mm, mm/s, mm/s^2, pauses so far) of each call
    """
    calls: List[Tuple[Any, ...]] = []
    original = rig.swap.mover.queue_moves

    def queue(steppers: List[Any], dist: float, speed: float,
              accel: float) -> Tuple[float, float]:
        calls.append((tuple(stepper.get_name() for stepper in steppers), round(dist, 6),
                      round(speed, 6), accel, len(rig.reactor.pauses)))
        result = original(steppers, dist, speed, accel)
        if after is not None:
            after(len(calls))
        return result

    monkeypatch.setattr(rig.swap.mover, "queue_moves", queue)
    return calls


def docked_job(rig: SwapRig) -> ParkedSwapJob:
    """
    :param rig: a docked rig
    :return ParkedSwapJob: a job of lane4 for lane5 that forms its tip docked, the outgoing
        lane its active one
    """
    job = ParkedSwapJob("extruder2", rig.extruder, rig.old, rig.new, "docked", "docked")
    job.active_lane = rig.old
    rig.swap.jobs["extruder2"] = job
    return job


def lane_stepper(rig: Any, name: str) -> FakeMcuStepper:
    """
    :param rig: a rig with the mover's fakes
    :param name: the stepper's name
    :return FakeMcuStepper: a lane's MCU stepper the mover can drive
    """
    return FakeMcuStepper(rig.events, name, rig.lib, rig.enables.lookup_enable(name))


def travel(distance: float, speed: float, accel: float) -> float:
    """
    :param distance: mm
    :param speed: mm/s
    :param accel: mm/s^2
    :return float: how long Klipper's trapezoid of the move lasts
    """
    _, accel_t, cruise_t, _ = klipper_calc_move_time(distance, speed, accel)
    return accel_t + cruise_t + accel_t


class TipRecorder:
    """AFC as AFC_form_tip uses it: its logger, the toolhead's extruder and move_e_pos."""

    def __init__(self) -> None:
        """
        Start with nothing recorded.
        """
        self.logger = MockLogger()
        self.toolhead = self
        self.heater = FakeHeater([])
        self.recorded: List[Tuple[str, float, float]] = []

    def get_extruder(self) -> "TipRecorder":
        """
        :return TipRecorder: itself, as the toolhead's extruder
        """
        return self

    def get_heater(self) -> FakeHeater:
        """
        :return FakeHeater: the extruder's heater
        """
        return self.heater

    def move_e_pos(self, e_amount: float, speed: float, log_string: str = "",
                   wait_tool: bool = False) -> None:
        """
        :param e_amount: mm
        :param speed: mm/s
        :param log_string: log text
        :param wait_tool: wait flag
        """
        assert (log_string, wait_tool) == ("form tip", False)
        self.recorded.append(("move", e_amount, speed))


class PauseRecorder:
    """A reactor whose pauses land in the same record as the moves."""

    def __init__(self, recorded: List[Tuple[str, float, float]]) -> None:
        """
        :param recorded: the record
        """
        self.recorded = recorded

    def monotonic(self) -> float:
        """
        :return float: a clock that stands still
        """
        return 100.0

    def pause(self, waketime: float) -> float:
        """
        :param waketime: when to wake
        :return float: the wake time
        """
        self.recorded.append(("pause", 0.0, waketime - 100.0))
        return waketime


class TestAttachedGolden:
    @pytest.mark.parametrize("sensor_stop", ["mcu", "chunks"])
    def test_the_whole_attached_swap_is_what_it_was_before_stage_5(self,
                                                                   sensor_stop: str) -> None:
        # The BMCU moves no Klipper stepper: the stop in the MCU changes nothing for it
        rig = make_swap({"sensor_stop": sensor_stop})
        rig.clear()
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.reactor.run_callbacks()
        rig.swap.finish(rig.new, 12.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.events == ATTACHED_SWAP_GOLDEN
        assert rig.logger.messages == [RELEASE_LOG, READY_LOG, FINISH_LOG]
        assert rig.job().tip_form == "attached"
        assert rig.job().tip_form_time == 0.0

    def test_attached_for_one_extruder_while_the_section_says_docked(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = SwapRig()
        add_mover(rig, monkeypatch)
        rig.printer._objects["AFC_form_tip"] = FakeTip(0.0)
        make_swap({"tip_form": "docked", "tip_form_extruder2": "attached"}, rig)
        rig.swap._handle_ready()
        rig.clear()
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.reactor.run_callbacks()
        rig.swap.finish(rig.new, 12.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.events == ATTACHED_SWAP_GOLDEN
        assert rig.logger.messages == [RELEASE_LOG, READY_LOG, FINISH_LOG]

    def test_a_docked_head_refused_at_the_release_makes_the_same_attached_swap(self) -> None:
        # No [AFC_form_tip] and no stepper to drive: the swap falls back to attached
        rig = make_swap({"tip_form": "docked"})
        rig.clear()
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.reactor.run_callbacks()
        rig.swap.finish(rig.new, 12.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.events == ATTACHED_SWAP_GOLDEN
        assert rig.logger.messages == [
            RELEASE_LOG,
            ("info", "Parked swap on extruder2: the tip is formed with the head picked up, "
                     "not docked, there is no [AFC_form_tip] section"),
            READY_LOG, FINISH_LOG]
        assert rig.job().tip_form == "attached"


class TestReadOptionsTipForm:
    def test_tip_form_for_the_section_and_for_one_extruder(self) -> None:
        rig = make_swap({"extruders": "extruder2, extruder3", "tip_form": "docked",
                         "tip_form_extruder3": "attached"})
        assert rig.swap.options["extruder2"]["tip_form"] == "docked"
        assert rig.swap.options["extruder3"]["tip_form"] == "attached"

    def test_an_unknown_tip_form_is_a_config_error(self) -> None:
        rig = SwapRig()
        with pytest.raises(configparser.Error) as exc_info:
            make_swap({"tip_form_extruder2": "both"}, rig)
        assert str(exc_info.value) == ("[AFC_parked_swap] tip_form for extruder2 must be "
                                       "attached or docked, not both")


class TestHandleReadyTipForm:
    def test_the_status_map_shows_the_effective_value(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        assert rig.swap.tip_form_status == {"extruder2": "docked"}
        status = rig.swap.get_status()
        assert status["tip_form"] == {"extruder2": "docked"}
        assert status["jobs"]["extruder2"]["tip_form"] == "docked"
        assert status["jobs"]["extruder2"]["tip_form_time"] == 0.0

    def test_a_docked_head_refused_at_start_up_reads_attached_with_one_warning(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.afc.tool_cut = True
        rig.swap._handle_ready()
        assert rig.swap.get_status()["tip_form"] == {"extruder2": "attached"}
        assert rig.logger.messages == [
            ("warning", "AFC_parked_swap: tip_form docked for extruder2 falls back to "
                        "attached, AFC cuts the filament at the head (tool_cut) instead of "
                        "forming a tip")]


class TestStartupTipForm:
    def test_attached_is_attached(self) -> None:
        rig = make_swap()
        assert rig.swap._startup_tip_form("extruder2") == "attached"
        assert rig.logger.messages == []

    def test_docked_when_nothing_refuses_it(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        # Another head in AFC is passed over
        rig.afc.tools["extruder3"] = FakeExtruder(rig.events, "extruder3")
        assert rig.swap._startup_tip_form("extruder2") == "docked"
        assert rig.logger.messages == []

    def test_an_extruder_afc_does_not_know_reads_attached(self) -> None:
        rig = make_swap({"extruders": "extruder2, extruder9", "tip_form": "docked"})
        assert rig.swap._startup_tip_form("extruder9") == "attached"
        assert rig.logger.messages == []

    def test_every_lane_of_the_head_is_checked(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.add_lane("lane6", "T6", unit=TwoMethodUnit(rig.events))
        assert rig.swap._startup_tip_form("extruder2") == "attached"
        assert rig.logger.messages == [
            ("warning", "AFC_parked_swap: tip_form docked for extruder2 falls back to "
                        "attached, unit Plain_1 cannot follow the docked extruder: it has "
                        "neither parked_swap_pre_tip_docked nor parked_swap_gear_follower")]

    def test_a_lane_of_another_head_is_not(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        other = FakeExtruder(rig.events, "extruder3")
        rig.afc.tools["extruder3"] = other
        rig.add_lane("lane9", "T9", unit=TwoMethodUnit(rig.events), extruder=other)
        assert rig.swap._startup_tip_form("extruder2") == "docked"


class TestSwapTipForm:
    def test_attached_is_attached(self) -> None:
        rig = make_swap()
        assert rig.swap._swap_tip_form("extruder2", rig.extruder,  # type: ignore[arg-type]
                                       rig.old) == "attached"  # type: ignore[arg-type]
        assert rig.logger.messages == []

    def test_docked(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        assert rig.swap._swap_tip_form("extruder2", rig.extruder,  # type: ignore[arg-type]
                                       rig.old) == "docked"  # type: ignore[arg-type]
        assert rig.logger.messages == []

    def test_a_value_changed_since_start_up_falls_back_for_this_swap(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        # SET_TIP_FORMING RAMMING_VOLUME=10
        rig.tip.ramming_volume = 10.0  # type: ignore[attr-defined]
        assert rig.swap._swap_tip_form("extruder2", rig.extruder,  # type: ignore[arg-type]
                                       rig.old) == "attached"  # type: ignore[arg-type]
        assert rig.logger.messages == [
            ("info", "Parked swap on extruder2: the tip is formed with the head picked up, not "
                     "docked, [AFC_form_tip] ramming_volume is 10, the ramming is not done on "
                     "a docked head")]
        # The status map keeps what start-up found
        assert rig.swap.tip_form_status == {"extruder2": "docked"}


class TestDockedRefusal:
    def refusal(self, rig: SwapRig, lanes: Any = None) -> str:
        """
        :param rig: a docked rig
        :param lanes: the lanes to check, both of the rig's when None
        :return str: the refusal for extruder2
        """
        if lanes is None:
            lanes = [rig.old, rig.new]
        return rig.swap._docked_refusal(rig.extruder, lanes)  # type: ignore[arg-type]

    def test_none(self, monkeypatch: pytest.MonkeyPatch) -> None:
        assert self.refusal(docked_rig(monkeypatch)) == ""

    def test_a_cutter(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.afc.tool_cut = True
        assert self.refusal(rig) == ("AFC cuts the filament at the head (tool_cut) instead of "
                                     "forming a tip")

    def test_no_tip_forming(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.afc.form_tip = False
        assert self.refusal(rig) == "AFC forms no tip (form_tip is off)"

    def test_a_tip_macro_of_the_users(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.afc.form_tip_cmd = "SNAPMAKER_MOVE_THEN_UNLOAD"
        assert self.refusal(rig) == ("the tip is formed by the macro SNAPMAKER_MOVE_THEN_UNLOAD, "
                                     "whose moves cannot be made on a docked head")

    def test_no_tip_section(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        del rig.printer._objects["AFC_form_tip"]
        assert self.refusal(rig) == "there is no [AFC_form_tip] section"

    def test_ramming(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.tip.ramming_volume = 20.0  # type: ignore[attr-defined]
        assert self.refusal(rig) == ("[AFC_form_tip] ramming_volume is 20, the ramming is not "
                                     "done on a docked head")

    def test_a_tip_forming_temperature(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.tip.toolchange_temp = 215.0  # type: ignore[attr-defined]
        assert self.refusal(rig) == ("[AFC_form_tip] toolchange_temp is 215, AFC's tip forming "
                                     "would set the nozzle temperature")

    def test_an_opening_retract_without_a_speed(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.tip.unloading_speed_start = 0.0  # type: ignore[attr-defined]
        assert self.refusal(rig) == "a tip form move of 15.0mm has a speed of 0.0mm/s"

    def test_a_retract_through_the_cooling_tube_without_a_speed(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.tip.unloading_speed = 0.0  # type: ignore[attr-defined]
        assert self.refusal(rig) == "a tip form move of 16.1mm has a speed of 0.0mm/s"

    def test_a_cooling_move_whose_speed_comes_out_at_zero(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        # From 10 down by 2 a move: the sixth cooling move, a retract of 8, gets 0
        rig.tip.final_cooling_speed = -4.0  # type: ignore[attr-defined]
        assert self.refusal(rig) == "a tip form move of 8.0mm has a speed of 0.0mm/s"

    def test_a_retract_out_of_the_gears_without_a_speed(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.extruder.tool_unload_speed = 0.0
        assert self.refusal(rig) == "a tip form move of 60.0mm has a speed of 0.0mm/s"

    def test_extra_retracts_without_a_speed(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.extruder.tool_stn_unload = 0.0
        rig.extruder.tool_unload_speed = -1.0
        assert self.refusal(rig) == ("tool_unload_speed of extruder2 is -1.0, the retracts out "
                                     "of the gears have no speed")

    def test_a_lane_moved_in_step_is_accepted(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.new.unit_obj = FollowingUnit(rig.events, lane_stepper(rig, "lane5_drive"))
        assert self.refusal(rig) == ""

    def test_a_klipper_with_motion_queuing(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.printer._objects["motion_queuing"] = object()
        assert self.refusal(rig) == ("this Klipper generates steps through motion_queuing, the "
                                     "parked moves of a stepper unit need the Snapmaker U1's "
                                     "Klipper")

    def test_no_extruder_stepper(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.extruder.toolhead_extruder = None
        assert self.refusal(rig) == "extruder2 has no extruder stepper to drive"

    def test_a_ramming_toolhead_whose_unit_names_no_stepper(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.extruder.tool_start = "buffer"
        assert self.refusal(rig) == ("extruder2 is a ramming toolhead (tool_start: buffer), "
                                     "whose buffer AFC takes back with the lane's own moves, "
                                     "and unit BMCU_1 names no stepper to make them with")

    def test_a_ramming_toolhead_whose_lanes_are_moved_in_step(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.extruder.tool_start = "buffer"
        unit = FollowingUnit(rig.events, lane_stepper(rig, "lane_drive"))
        rig.old.unit_obj = unit
        rig.new.unit_obj = unit
        assert self.refusal(rig) == ""

    def test_a_dock_command_that_is_not_the_u1s_park(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch, {"dock_command": "DOCK_{EXTRUDER}"})
        assert self.refusal(rig) == ("the dock command DOCK_EXTRUDER2 is not the U1's "
                                     "PARK_EXTRUDER2, whose path the move to the dock follows")

    def test_the_u1s_park_written_out(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch, {"dock_command": "PARK_EXTRUDER2"})
        assert self.refusal(rig) == ""

    def test_no_park_position(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.extruder.toolhead_extruder.xy_park_position = None
        assert self.refusal(rig) == "the U1 has no park position for extruder2"

    def test_an_opening_retract_longer_than_an_extrude_only_move_may_be(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.extruder.toolhead_extruder.max_e_dist = 14.0
        assert self.refusal(rig) == ("a tip form move of 15.0mm is longer than the "
                                     "max_extrude_only_distance of extruder2 (14.0mm)")

    def test_a_retract_out_of_the_gears_longer_than_that(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.extruder.toolhead_extruder.max_e_dist = 50.0
        assert self.refusal(rig) == ("a tip form move of 60.0mm is longer than the "
                                     "max_extrude_only_distance of extruder2 (50.0mm)")

    def test_the_pauses_of_a_skinny_dip_are_no_moves(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.tip.use_skinnydip = True  # type: ignore[attr-defined]
        rig.tip.melt_zone_pause = 999.0  # type: ignore[attr-defined]
        assert self.refusal(rig) == ""

    def test_a_unit_that_cannot_follow(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.new.unit_obj = AbleUnit(rig.events, "BMCU_2")
        assert self.refusal(rig) == ("unit BMCU_2 has parked_swap_pre_tip without "
                                     "parked_swap_pre_tip_docked, its pause would hold the move "
                                     "to the dock")

    def test_no_lanes_to_check(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.old.unit_obj = TwoMethodUnit(rig.events)
        assert self.refusal(rig, []) == ""


class TestFollowRefusal:
    def follow(self, rig: SwapRig, unit: Any) -> str:
        """
        :param rig: a rig
        :param unit: lane4's unit
        :return str: what the check says about it
        """
        rig.old.unit_obj = unit
        return rig.swap._follow_refusal(rig.old)  # type: ignore[arg-type]

    def test_a_unit_with_the_docked_pre_tip_follows_by_itself(self) -> None:
        rig = make_swap()
        assert self.follow(rig, DockedTipUnit(rig.events)) == ""

    def test_a_unit_with_only_the_paused_pre_tip(self) -> None:
        rig = make_swap()
        assert self.follow(rig, AbleUnit(rig.events)) == (
            "unit BMCU_1 has parked_swap_pre_tip without parked_swap_pre_tip_docked, its pause "
            "would hold the move to the dock")

    def test_a_unit_whose_lane_is_moved_in_step(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = SwapRig()
        add_mover(rig, monkeypatch)
        make_swap(None, rig)
        stepper = lane_stepper(rig, "lane4_drive")
        assert self.follow(rig, FollowingUnit(rig.events, stepper)) == ""

    def test_a_lane_stepper_with_the_docked_pre_tip_too(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = SwapRig()
        add_mover(rig, monkeypatch)
        make_swap(None, rig)
        unit = DockedTipUnit(rig.events)
        stepper = lane_stepper(rig, "lane4_drive")
        unit.parked_swap_gear_follower = lambda lane: stepper  # type: ignore[attr-defined]
        assert self.follow(rig, unit) == ""

    def test_a_ramming_toolhead_with_a_lane_stepper(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = SwapRig()
        add_mover(rig, monkeypatch)
        make_swap(None, rig)
        rig.extruder.tool_start = "buffer"
        stepper = lane_stepper(rig, "lane4_drive")
        assert self.follow(rig, FollowingUnit(rig.events, stepper)) == ""

    def test_a_ramming_toolhead_with_a_lane_stepper_but_no_short_speed(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = SwapRig()
        add_mover(rig, monkeypatch)
        make_swap(None, rig)
        rig.extruder.tool_start = "buffer"
        rig.old.short_moves = (0.0, 400.0)
        stepper = lane_stepper(rig, "lane4_drive")
        assert self.follow(rig, FollowingUnit(rig.events, stepper)) == (
            "lane4 has no short move speed to take the buffer of extruder2 back with")

    def test_a_ramming_toolhead_with_a_lane_stepper_but_no_short_accel(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = SwapRig()
        add_mover(rig, monkeypatch)
        make_swap(None, rig)
        rig.extruder.tool_start = "buffer"
        rig.old.short_moves = (25.0, 0.0)
        stepper = lane_stepper(rig, "lane4_drive")
        assert self.follow(rig, FollowingUnit(rig.events, stepper)) == (
            "lane4 has no short move speed to take the buffer of extruder2 back with")

    def test_a_ramming_toolhead_without_a_lane_stepper(self) -> None:
        rig = make_swap()
        rig.extruder.tool_start = "buffer"
        assert self.follow(rig, DockedTipUnit(rig.events)) == (
            "extruder2 is a ramming toolhead (tool_start: buffer), whose buffer AFC takes back "
            "with the lane's own moves, and unit BMCU_1 names no stepper to make them with")

    def test_a_unit_with_neither(self) -> None:
        rig = make_swap()
        assert self.follow(rig, TwoMethodUnit(rig.events)) == (
            "unit Plain_1 cannot follow the docked extruder: it has neither "
            "parked_swap_pre_tip_docked nor parked_swap_gear_follower")


class TestTipFormMoves:
    def test_the_rigs_values(self) -> None:
        rig = make_swap()
        moves = rig.swap._tip_form_moves(FakeTip(0.0))
        assert [(kind, round(distance, 6), round(value, 6)) for kind, distance, value in moves] \
            == [("move", -15.0, 80.0)] + [("move", distance, speed)
                                           for distance, speed in DOCKED_JOB_MOVES[:-1]]

    def test_a_skinny_dip_with_its_pauses(self) -> None:
        tip = FakeTip(0.0)
        tip.use_skinnydip = True
        tip.cooling_moves = 0
        tip.melt_zone_pause = 3.0
        tip.cooling_zone_pause = 2.5
        moves = make_swap().swap._tip_form_moves(tip)
        assert moves[4:] == [("move", 4.0, 4.0), ("pause", 0.0, 3.0), ("move", -4.0, 4.0),
                             ("pause", 0.0, 2.5)]

    def test_a_cooling_tube_no_longer_than_the_opening_retract(self) -> None:
        tip = FakeTip(0.0)
        tip.cooling_tube_position = 10.0
        tip.cooling_tube_length = 5.0
        tip.cooling_moves = 0
        assert make_swap().swap._tip_form_moves(tip) == [("move", -15.0, 80.0)]

    @pytest.mark.parametrize("values", [
        {},
        {"use_skinnydip": True, "melt_zone_pause": 3.0, "cooling_zone_pause": 2.5,
         "skinnydip_distance": 5.0, "dip_insertion_speed": 6.0, "dip_extraction_speed": 7.0},
        {"cooling_moves": 6, "initial_cooling_speed": 5.0, "final_cooling_speed": 40.0,
         "cooling_tube_length": 12.0, "cooling_tube_position": 28.0},
        {"unloading_speed_start": 40.0, "unloading_speed": 15.0, "cooling_tube_position": 35.0,
         "cooling_tube_length": 10.0},
        {"cooling_tube_position": 10.0, "cooling_tube_length": 5.0, "cooling_moves": 0},
    ], ids=["defaults", "skinnydip", "other_cooling", "u1_template", "short_tube"])
    def test_move_for_move_what_afcs_own_tip_form_does(self, values: Dict[str, Any]) -> None:
        afc = TipRecorder()
        printer = MockPrinter(afc=afc)
        reactor = PauseRecorder(afc.recorded)
        printer._reactor = reactor  # type: ignore[assignment]
        printer.reactor = reactor  # type: ignore[assignment]
        config: Any = MockConfig(name="AFC_form_tip", printer=printer, values=values)
        tip = afc_tip_form(config)
        tip.tip_form()
        assert afc.recorded
        assert make_swap().swap._tip_form_moves(tip) == afc.recorded
        # AFC's own routine wrote no target either: toolchange_temp is 0
        assert afc.heater.writes == []


class TestUnloadMoves:
    def test_tool_stn_unload(self) -> None:
        rig = make_swap()
        assert rig.swap._unload_moves(rig.extruder) == [  # type: ignore[arg-type]
            ("move", -60.0, 26.0)]

    def test_none_without_it(self) -> None:
        rig = make_swap()
        rig.extruder.tool_stn_unload = 0.0
        assert rig.swap._unload_moves(rig.extruder) == []  # type: ignore[arg-type]


class TestDockedJobMoves:
    def test_the_tip_after_its_opening_retract_then_out_of_the_gears(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        extruder: Any = rig.extruder
        lane: Any = rig.old
        moves = rig.swap._docked_job_moves(extruder, lane)
        assert [(kind, round(distance, 6), round(value, 6)) for kind, distance, value in moves] \
            == [("move", distance, speed) for distance, speed in DOCKED_JOB_MOVES]

    def test_a_ramming_toolhead_takes_its_buffer_back_before_the_retract(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.extruder.tool_start = "buffer"
        rig.old.tool_max_unload_attempts = 3
        extruder: Any = rig.extruder
        lane: Any = rig.old
        moves = rig.swap._docked_job_moves(extruder, lane)
        assert moves[-2:] == [("buffer", -10.0, 3.0), ("move", -60.0, 26.0)]
        assert len(moves) == len(DOCKED_JOB_MOVES) + 1

    def test_no_attempts_set(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.extruder.tool_start = "buffer"
        rig.old.tool_max_unload_attempts = None
        extruder: Any = rig.extruder
        lane: Any = rig.old
        assert rig.swap._docked_job_moves(extruder, lane)[-2] == ("buffer", -10.0, 0.0)


class TestExtrudeLimits:
    def test_the_requested_speed_within_the_extruders_limits(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        extruder: Any = rig.extruder
        assert rig.swap._extrude_limits(extruder, 80.0) == (80.0, 1500.0)
        assert rig.swap._extrude_limits(extruder, 150.0) == (120.0, 1500.0)


class TestDockedTime:
    def test_three_retracts_and_two_extra_retracts(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.tip.cooling_moves = 0  # type: ignore[attr-defined]
        rig.extruder.tool_stn_unload = 0.0
        lead = 2.0 + SCHEDULE_EPS
        expected = (lead + travel(-.7 * 23, 18.0, 1500.0) + travel(-.2 * 23, 9.0, 1500.0)
                    + travel(-.1 * 23, 0.3 * 18.0, 1500.0) + MOVE_SETTLE + MOVE_WAIT_POLL_S
                    + 2 * (lead + travel(10.0, 26.0, 1500.0) + MOVE_SETTLE + MOVE_WAIT_POLL_S))
        extruder: Any = rig.extruder
        lane: Any = rig.old
        assert rig.swap._docked_time(extruder, lane) == pytest.approx(expected, abs=1e-9)

    def test_each_pause_and_the_lead_after_it(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.tip.cooling_moves = 0  # type: ignore[attr-defined]
        # 5 + 8 is not past the opening 15 mm: no retract after it
        rig.tip.cooling_tube_position = 5.0  # type: ignore[attr-defined]
        rig.tip.use_skinnydip = True  # type: ignore[attr-defined]
        rig.tip.melt_zone_pause = 3.0  # type: ignore[attr-defined]
        rig.tip.cooling_zone_pause = 2.5  # type: ignore[attr-defined]
        rig.extruder.tool_stn_unload = 0.0
        rig.extruder.has_toolhead_sensor = False
        # Each pause after the wait for the move before it to end
        expected = (3 * (2.0 + SCHEDULE_EPS) + travel(4.0, 4.0, 1500.0) + MOVE_WAIT_POLL_S
                    + 3.0 + travel(-4.0, 4.0, 1500.0) + MOVE_WAIT_POLL_S + 2.5 + MOVE_SETTLE
                    + MOVE_WAIT_POLL_S)
        extruder: Any = rig.extruder
        lane: Any = rig.old
        assert rig.swap._docked_time(extruder, lane) == pytest.approx(expected, abs=1e-9)

    def test_no_extra_retracts_without_attempts(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.tip.cooling_moves = 0  # type: ignore[attr-defined]
        rig.tip.cooling_tube_position = 5.0  # type: ignore[attr-defined]
        rig.extruder.tool_unload_speed = 200.0
        rig.old.tool_max_unload_attempts = None
        # tool_stn_unload at max_extrude_only_velocity, not at the 200 asked for
        expected = (2.0 + SCHEDULE_EPS + travel(-60.0, 120.0, 1500.0) + MOVE_SETTLE
                    + MOVE_WAIT_POLL_S)
        extruder: Any = rig.extruder
        lane: Any = rig.old
        assert rig.swap._docked_time(extruder, lane) == pytest.approx(expected, abs=1e-9)


class TestReleaseDocked:
    def test_the_docked_release(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.afc.last_gcode_position = [100.0, 150.0, 5.0, 0.0]
        rig.afc.last_toolhead_position = [100.0, 150.0, 5.0, 0.0]
        rig.afc.toolhead.commanded_pos = [100.0, 150.0, 5.0, 300.0]
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        job = rig.job()
        assert rig.events == DOCKED_RELEASE_EVENTS
        assert job.tip_form == "docked"
        extruder: Any = rig.extruder
        lane: Any = rig.old
        assert job.tip_form_time == rig.swap._docked_time(extruder, lane)
        assert rig.logger.messages == [
            RELEASE_LOG,
            ("info", f"Parked swap on extruder2: the tip is formed on the docked head, "
                     f"{job.tip_form_time:.0f}s of the background work")]
        assert job.phase == "pull_back"
        # The saved position is lifted by the hop, as an attached release lifts it
        assert rig.afc.last_gcode_position[2] == 5.5
        assert rig.afc.last_toolhead_position[2] == 5.5
        assert rig.afc.in_toolchange is False
        assert rig.afc.current_loading is None
        assert_no_heater_write(rig)

    def test_the_status_shows_the_job_docked(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        entry = rig.swap.get_status()["jobs"]["extruder2"]
        assert entry["tip_form"] == "docked"
        assert entry["tip_form_time"] == rig.job().tip_form_time
        assert entry["tip_form_time"] > 0.0

    def test_a_refusal_at_the_release_makes_the_attached_release(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.afc.tool_cut = True
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.events == RELEASE_EVENTS
        assert rig.logger.messages == [
            RELEASE_LOG,
            ("info", "Parked swap on extruder2: the tip is formed with the head picked up, "
                     "not docked, AFC cuts the filament at the head (tool_cut) instead of "
                     "forming a tip")]
        assert (rig.job().tip_form, rig.job().tip_form_time) == ("attached", 0.0)


class TestReleaseStepsDocked:
    def test_the_lane_is_written_out_of_the_head(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.extruder.lane_loaded is None
        assert rig.old.tool_loaded is False
        assert rig.old.status == AFCLaneState.TOOL_UNLOADING
        saves = [event for event in rig.events if event[0] == "afc.save_vars"]
        assert saves[-1] == saved(None, "Tool Unloading", "Loaded", [])

    def test_a_cold_head_moves_nothing(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.extruder.heater.temp = 150.0
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert "toolhead.manual_move" not in rig.names()
        assert "afc.move_e_pos" not in rig.names()
        assert rig.afc.error.lane_failures == [
            ("lane4", "parked swap release failed: extruder2 is at 150.0C with a target of "
                      "220.0C, too cold to form the tip. The parked swap sets no temperature.\n"
                      "lane4 is still set as loaded in extruder2. Once the issue is resolved "
                      "the tool change for lane5 unloads it and loads lane5.", True)]
        assert rig.extruder.lane_loaded == "lane4"

    def test_a_failed_docked_pre_tip(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.unit.pre_tip_docked_result = (False, "no link")
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert "toolhead.manual_move" not in rig.names()
        assert rig.afc.error.lane_failures[0][1].startswith(
            "parked swap release failed: BMCU_1 could not prepare the tip: no link\n")
        assert ("unit.abort", "lane4") in rig.events
        assert rig.extruder.lane_loaded == "lane4"

    def test_a_dock_that_fails_leaves_the_lane_in_the_head(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        del rig.gcode.hooks["PARK_EXTRUDER2"]
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.afc.error.lane_failures[0][1].startswith(
            "parked swap release failed: extruder2 did not read PARKED within 20.0s after "
            "PARK_EXTRUDER2 (park detector reads ACTIVATE)\nlane4 is still set as loaded in "
            "extruder2.")
        # As AFC's own unload that fails before its long retract
        assert rig.extruder.lane_loaded == "lane4"
        assert rig.old.tool_loaded is True
        assert rig.job().phase == "failed"

    def test_a_unit_whose_lane_moves_in_step_has_no_pre_tip(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = SwapRig()
        add_mover(rig, monkeypatch)
        stepper = lane_stepper(rig, "lane4_drive")
        unit = FollowingUnit(rig.events, stepper)
        rig.unit = unit
        rig.old.unit_obj = unit
        rig.new.unit_obj = unit
        rig.printer._objects["AFC_form_tip"] = FakeTip(0.0)
        make_swap({"tip_form": "docked"}, rig)
        rig.clear()
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.job().tip_form == "docked"
        # The docked release without the unit's docked pre-tip
        assert rig.events == [event for event in DOCKED_RELEASE_EVENTS
                              if event[0] != "unit.pre_tip_docked"]


class TestDockLeg:
    def leg(self, rig: SwapRig, start: List[float]) -> Tuple[List[float], float]:
        """
        :param rig: a docked rig
        :param start: the toolhead's position
        :return tuple: the leg's end and speed
        """
        return rig.swap._dock_leg(rig.extruder, start)  # type: ignore[arg-type]

    def test_below_the_idle_line_along_x_first(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        assert self.leg(rig, [100.0, 150.0, 5.0, 300.0]) == ([208.0, 150.0, 5.0, 300.0], 200.0)

    def test_on_the_idle_line_along_x_first(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        assert self.leg(rig, [100.0, 260.0, 5.0, 300.0]) == ([208.0, 260.0, 5.0, 300.0], 200.0)

    def test_the_other_grab_direction(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.extruder.toolhead_extruder.grab_dir = False
        # 200 - (10 - 1.5) = 191.5, approached from 0.5 mm the other side
        assert self.leg(rig, [100.0, 150.0, 5.0, 300.0]) == ([192.0, 150.0, 5.0, 300.0], 200.0)

    def test_above_the_idle_line_out_to_it_first(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        assert self.leg(rig, [100.0, 265.0, 5.0, 300.0]) == ([100.0, 260.0, 5.0, 300.0], 200.0)

    def test_the_parks_speed_within_the_toolheads(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.extruder.toolhead_extruder.fast_move_speed = 400.0
        assert self.leg(rig, [100.0, 150.0, 5.0, 300.0])[1] == 300.0


class TestMoveToDock:
    def move(self, rig: SwapRig, start: List[float]) -> List[Tuple[Any, ...]]:
        """
        :param rig: a docked rig
        :param start: the toolhead's position
        :return list: the toolhead moves made
        """
        rig.afc.toolhead.commanded_pos = list(start)
        rig.swap._move_to_dock(docked_job(rig))
        return [event for event in rig.events if event[0] == "toolhead.manual_move"]

    def test_the_retract_and_the_hop_ride_on_the_first_part(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.afc.last_gcode_position = [100.0, 150.0, 5.0, 0.0]
        rig.afc.last_toolhead_position = [100.0, 150.0, 5.2, 0.0]
        assert self.move(rig, [100.0, 150.0, 5.0, 300.0]) == [
            ("toolhead.manual_move", [DOCK_PART_X, 150.0, 5.5, 285.0], 200.0),
            ("toolhead.manual_move", [208.0, 150.0, 5.5, 285.0], 200.0)]
        assert rig.events[-1] == ("function.log_toolhead_pos", "Parked swap move to the dock: ")
        assert rig.logger.messages == []
        assert rig.afc.last_gcode_position[2] == 5.5
        assert rig.afc.last_toolhead_position[2] == pytest.approx(5.7)
        # The opening retract at 80 mm/s: 15 mm over the 37.5 mm of the first part at 200
        part = math.sqrt((DOCK_PART_X - 100.0) ** 2 + 0.5 ** 2)
        assert 15.0 / (part / 200.0) == pytest.approx(80.0, rel=1e-6)

    def test_a_short_leg_runs_slower_so_the_retract_keeps_its_speed(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        speed = math.sqrt(18.0 ** 2 + 0.5 ** 2) * 80.0 / 15.0
        assert self.move(rig, [190.0, 150.0, 5.0, 300.0]) == [
            ("toolhead.manual_move", [208.0, 150.0, 5.5, 285.0], round(speed, 6))]
        assert rig.logger.messages == [
            ("info", f"Parked swap on extruder2: the move toward the dock is 18.0mm, shorter "
                     f"than the 37.5mm the opening retract rides on at 200mm/s, so it runs at "
                     f"{speed:.1f}mm/s for the retract to keep 80mm/s")]

    def test_above_the_idle_line_the_leg_is_in_y(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        speed = math.sqrt(5.0 ** 2 + 0.5 ** 2) * 80.0 / 15.0
        assert self.move(rig, [100.0, 265.0, 5.0, 300.0]) == [
            ("toolhead.manual_move", [100.0, 260.0, 5.5, 285.0], round(speed, 6))]

    def test_with_no_leg_and_no_hop_the_retract_is_an_extrude_only_move(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.afc.z_hop = 0.0
        assert self.move(rig, [208.0, 150.0, 5.0, 300.0]) == [
            ("toolhead.manual_move", [208.0, 150.0, 5.0, 285.0], 80.0)]
        assert rig.logger.messages == [
            ("info", "Parked swap on extruder2: the move toward the dock is 0.0mm, shorter "
                     "than the 37.5mm the opening retract rides on at 200mm/s, so it runs at "
                     "80.0mm/s for the retract to keep 80mm/s")]

    def test_a_low_extrude_only_velocity_is_logged(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.extruder.toolhead_extruder.max_e_velocity = 60.0
        self.move(rig, [100.0, 150.0, 5.0, 300.0])
        assert rig.logger.messages == [
            ("info", "Parked swap on extruder2: max_extrude_only_velocity of extruder2 "
                     "(60.0mm/s) is below unloading_speed_start (80mm/s), the opening retract "
                     "runs at that velocity")]

    def test_within_a_millimetre_of_the_top_there_is_no_hop_and_no_descent(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.afc.last_gcode_position = [100.0, 150.0, 269.5, 0.0]
        rig.afc.last_toolhead_position = [100.0, 150.0, 269.5, 0.0]
        moves = self.move(rig, [100.0, 150.0, 269.5, 300.0])
        # move_z_pos would go to min(axis_maximum - 1, z + z_hop) = 269 (AFC.py:1167)
        assert [move[1][2] for move in moves] == [269.5, 269.5]
        assert rig.afc.last_gcode_position[2] == 269.5
        assert rig.afc.last_toolhead_position[2] == 269.5
        assert rig.logger.messages == [
            ("info", "Parked swap on extruder2: the toolhead is within 1mm of its Z maximum, "
                     "the move toward the dock makes no hop")]

    def test_near_the_top_the_hop_is_capped_as_afcs_is(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.afc.last_gcode_position = [100.0, 150.0, 268.8, 0.0]
        moves = self.move(rig, [100.0, 150.0, 268.8, 300.0])
        assert [move[1][2] for move in moves] == [269.0, 269.0]
        assert rig.afc.last_gcode_position[2] == pytest.approx(269.0)
        assert rig.logger.messages == []

    def test_the_leg_runs_at_the_parks_own_acceleration(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        self.move(rig, [100.0, 150.0, 5.0, 300.0])
        assert [event[0] for event in rig.events] == [
            "gcode", "toolhead.manual_move", "toolhead.manual_move", "gcode",
            "function.log_toolhead_pos"]
        assert rig.scripts() == ["SET_VELOCITY_LIMIT ACCEL=5000.000",
                                 "SET_VELOCITY_LIMIT ACCEL=8000.000"]

    def test_no_velocity_limit_when_the_print_already_has_that_acceleration(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.extruder.toolhead_extruder.switch_accel = 8000.0
        self.move(rig, [100.0, 150.0, 5.0, 300.0])
        assert rig.scripts() == []

    def test_the_prints_acceleration_is_put_back_when_a_move_raises(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)

        def refuse(coord: Any, speed: float) -> None:
            raise rig.printer.command_error("Move out of range")

        monkeypatch.setattr(rig.afc.toolhead, "manual_move", refuse)
        with pytest.raises(Exception) as exc_info:
            self.move(rig, [100.0, 150.0, 5.0, 300.0])
        assert str(exc_info.value) == "Move out of range"
        assert rig.scripts() == ["SET_VELOCITY_LIMIT ACCEL=5000.000",
                                 "SET_VELOCITY_LIMIT ACCEL=8000.000"]

    def test_a_faster_park_is_held_to_the_toolheads_limit(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.extruder.toolhead_extruder.fast_move_speed = 400.0
        moves = self.move(rig, [0.0, 150.0, 5.0, 300.0])
        # 15 x 300 / 80 = 56.25 mm, the hop 0.5 of it
        assert moves[0] == ("toolhead.manual_move",
                            [round(math.sqrt(56.25 ** 2 - 0.25), 6), 150.0, 5.5, 285.0], 300.0)
        assert moves[1] == ("toolhead.manual_move", [208.0, 150.0, 5.5, 285.0], 300.0)


class TestRunJobDocked:
    def test_the_tip_form_then_the_pull_back_and_the_feed(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.clear()
        rig.extruder.heater.reads = 0
        calls = record_queue(rig, monkeypatch)
        rig.reactor.run_callbacks()
        assert rig.job().phase == "ready"
        assert [(call[1], call[2]) for call in calls] == DOCKED_JOB_MOVES
        assert {call[0] for call in calls} == {("extruder2",)}
        assert {call[3] for call in calls} == {EXTRUDE_ACCEL}
        names = rig.names()
        last_move = len(names) - 1 - names[::-1].index("trapq_append")
        assert names.index("unit.pull_back") > last_move
        assert rig.logger.messages == [READY_LOG]
        # No toolhead flush, dwell or wait, no G-code and no heater write from the job
        assert forbidden_events(rig) == []
        assert_no_heater_write(rig)
        # The heater was read before each of the twelve moves
        assert rig.extruder.heater.reads == 12

    def test_a_failed_tip_form_leaves_the_pull_back_out(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.clear()
        rig.extruder.heater.temp = 150.0
        rig.reactor.run_callbacks()
        job = rig.job()
        assert (job.phase, job.error, job.report_at_finish) == ("failed", COLD_TEXT, True)
        assert "unit.pull_back" not in rig.names()
        assert ("unit.abort", "lane4") in rig.events
        # AFC's state stays what the release wrote: out of the head, Tool Unloading
        assert rig.extruder.lane_loaded is None
        assert (rig.old.tool_loaded, rig.old.status) == (False, AFCLaneState.TOOL_UNLOADING)
        assert rig.logger.messages == [
            ("error", "Parked swap on extruder2 failed in the background, the print goes on "
                      f"until the tool change for lane5: {COLD_TEXT}")]


class TestDockedTipForm:
    def test_the_moves_on_the_docked_extruder(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        job = docked_job(rig)
        calls = record_queue(rig, monkeypatch)
        assert rig.swap._docked_tip_form(job) == ""
        assert [(call[1], call[2]) for call in calls] == DOCKED_JOB_MOVES
        # Queued in one go, then one wait for the last to end
        assert {call[4] for call in calls} == {0}
        end = rig.swap.mover.last_end["extruder2"]
        assert rig.afc.toolhead.mcu.estimated_print_time(rig.reactor.now) >= end + MOVE_SETTLE
        assert stepper_moves(rig, rig.extruder.toolhead_extruder.stepper) == [
            distance for distance, _ in DOCKED_JOB_MOVES]

    def test_a_skinny_dip_pause_is_timed_from_the_end_of_the_move_before_it(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.tip.use_skinnydip = True  # type: ignore[attr-defined]
        rig.tip.melt_zone_pause = 3.0  # type: ignore[attr-defined]
        rig.tip.cooling_zone_pause = 2.5  # type: ignore[attr-defined]
        job = docked_job(rig)
        # (mm, reactor time it was queued at, print time it ends at)
        moves: List[Tuple[float, float, float]] = []
        original = rig.swap.mover.queue_moves

        def queue(steppers: List[Any], dist: float, speed: float,
                  accel: float) -> Tuple[float, float]:
            start, end = original(steppers, dist, speed, accel)
            moves.append((round(dist, 6), rig.reactor.now, end))
            return start, end

        monkeypatch.setattr(rig.swap.mover, "queue_moves", queue)
        assert rig.swap._docked_tip_form(job) == ""
        insertion, extraction, unload = moves[-3:]
        assert (insertion[0], extraction[0], unload[0]) == (4.0, -4.0, -60.0)
        # The fake MCU's print time runs 90 s behind the reactor clock. The pause starts
        # once the move before it has ended, up to one poll late.
        assert extraction[1] >= insertion[2] + 90.0 + 3.0
        assert extraction[1] <= insertion[2] + 90.0 + 3.0 + MOVE_WAIT_POLL_S
        assert unload[1] >= extraction[2] + 90.0 + 2.5
        assert unload[1] <= extraction[2] + 90.0 + 2.5 + MOVE_WAIT_POLL_S

    def test_a_pause_with_no_move_before_it_is_not_waited_on(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        job = docked_job(rig)
        monkeypatch.setattr(rig.swap, "_docked_job_moves",
                            lambda extruder, lane: [("pause", 0.0, 2.5), ("move", -5.0, 10.0)])
        assert rig.swap._docked_tip_form(job) == ""
        assert rig.reactor.pauses[0] == 2.5

    def test_the_entangle_detector_of_the_head_skips_while_the_moves_run(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.printer._objects["filament_entangle_detect e2_filament"] = FakeEntangleDetect(
            rig.events, "extruder2", clock=rig.reactor)
        job = docked_job(rig)
        assert rig.swap._docked_tip_form(job) == ""
        skips = [event for event in rig.events if event[0] == "entangle.skip"]
        assert [event[1:3] for event in skips] == [("extruder2", True), ("extruder2", False)]
        names = rig.names()
        assert names.index("entangle.skip") < names.index("trapq_append")
        assert names[-1] == "entangle.skip"
        # Checked again only once the last move has run and settled
        last_end = rig.swap.mover.last_end["extruder2"]
        assert skips[1][3] >= last_end + 90.0 + MOVE_SETTLE

    def test_a_stopped_tip_form_lets_its_moves_end_before_the_check_is_back(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.printer._objects["filament_entangle_detect e2_filament"] = FakeEntangleDetect(
            rig.events, "extruder2", clock=rig.reactor)
        job = docked_job(rig)

        def stop(count: int) -> None:
            if count == 3:
                rig.swap._request_stop(job, "the print was cancelled")

        record_queue(rig, monkeypatch, stop)
        assert rig.swap._docked_tip_form(job) == "the print was cancelled"
        skips = [event for event in rig.events if event[0] == "entangle.skip"]
        assert [event[2] for event in skips] == [True, False]
        assert skips[1][3] >= rig.swap.mover.last_end["extruder2"] + 90.0 + MOVE_SETTLE

    def test_a_stop_between_two_moves(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        job = docked_job(rig)

        def stop(count: int) -> None:
            if count == 2:
                rig.swap._request_stop(job, "the print was cancelled")

        calls = record_queue(rig, monkeypatch, stop)
        assert rig.swap._docked_tip_form(job) == "the print was cancelled"
        assert len(calls) == 2

    def test_a_head_that_cools_on_the_way(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        job = docked_job(rig)
        rig.extruder.heater.readings = [(220.0, 220.0, True), (220.0, 220.0, True),
                                        (150.0, 220.0, True)]
        calls = record_queue(rig, monkeypatch)
        assert rig.swap._docked_tip_form(job) == COLD_TEXT
        assert len(calls) == 2
        assert rig.extruder.heater.writes == []

    def test_nothing_to_move(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.tip.cooling_moves = 0  # type: ignore[attr-defined]
        rig.tip.cooling_tube_position = 5.0  # type: ignore[attr-defined]
        rig.extruder.tool_stn_unload = 0.0
        job = docked_job(rig)
        calls = record_queue(rig, monkeypatch)
        assert rig.swap._docked_tip_form(job) == ""
        assert calls == []
        assert rig.reactor.pauses == []

    def test_a_motor_switched_off_under_a_move_fails_it(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        stepper = rig.extruder.toolhead_extruder.stepper
        stepper.after_move = switch_off_in_move(rig, stepper, times=1)
        job = docked_job(rig)
        assert rig.swap._docked_tip_form(job) == (
            "extruder2 was switched off during the tip form on the docked head, the tip is not "
            "formed as it should be")

    def test_the_head_sensor_must_read_clear(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.old.sensor = True
        job = docked_job(rig)
        assert rig.swap._docked_tip_form(job).startswith(
            "filament of lane4 is still detected at the toolhead sensor after the tip form")


class TestEntangleDetectors:
    def test_those_of_the_head_that_have_started(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        mine = FakeEntangleDetect(rig.events, "extruder2")
        rig.printer._objects["filament_entangle_detect e2_filament"] = mine
        rig.printer._objects["filament_entangle_detect e3_filament"] = FakeEntangleDetect(
            rig.events, "extruder3")
        rig.printer._objects["filament_entangle_detect spare"] = FakeEntangleDetect(
            rig.events, "extruder2", init_ok=False)
        extruder: Any = rig.extruder
        assert rig.swap._entangle_detectors(extruder) == [mine]

    def test_none_on_a_printer_without_them(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        extruder: Any = rig.extruder
        assert rig.swap._entangle_detectors(extruder) == []


class TestQueueDocked:
    def test_queued_at_klippers_extrude_only_limits(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        job = docked_job(rig)
        calls = record_queue(rig, monkeypatch)
        steppers = [rig.extruder.toolhead_extruder.stepper]
        reason, span = rig.swap._queue_docked(job, steppers, -30.0, 200.0)
        assert reason == ""
        assert calls == [(("extruder2",), -30.0, 120.0, EXTRUDE_ACCEL, 0)]
        assert span == (10.3, rig.swap.mover.last_end["extruder2"])

    def test_a_stop_queues_nothing(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        job = docked_job(rig)
        calls = record_queue(rig, monkeypatch)
        rig.swap._request_stop(job, "the printer shut down")
        steppers = [rig.extruder.toolhead_extruder.stepper]
        assert rig.swap._queue_docked(job, steppers, -5.0, 10.0) == (
            "the printer shut down", (0.0, 0.0))
        assert calls == []
        assert rig.extruder.heater.reads == 0

    def test_a_cold_head_queues_nothing(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        job = docked_job(rig)
        calls = record_queue(rig, monkeypatch)
        rig.extruder.heater.temp = 150.0
        steppers = [rig.extruder.toolhead_extruder.stepper]
        assert rig.swap._queue_docked(job, steppers, -5.0, 10.0) == (
            COLD_TEXT, (0.0, 0.0))
        assert calls == []


class TestDockedHeaterRefusal:
    def test_a_head_that_can_extrude(self) -> None:
        rig = make_swap()
        assert rig.swap._docked_heater_refusal(rig.extruder) == ""  # type: ignore[arg-type]

    def test_klipper_says_it_cannot(self) -> None:
        rig = make_swap()
        rig.extruder.heater.can_extrude = False
        assert rig.swap._docked_heater_refusal(rig.extruder) == (  # type: ignore[arg-type]
            "extruder2 is at 220.0C, below its min_extrude_temp of 170.0C, so the tip cannot "
            "be formed on the docked head. The parked swap sets no temperature.")

    def test_below_min_extrude_temp(self) -> None:
        rig = make_swap()
        rig.extruder.heater.temp = 150.0
        assert rig.swap._docked_heater_refusal(rig.extruder) == COLD_TEXT  # type: ignore[arg-type]
        assert rig.extruder.heater.writes == []


class TestDockedCut:
    def test_no_moves(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        steppers = [rig.extruder.toolhead_extruder.stepper]
        assert rig.swap._docked_cut(steppers, []) == ""

    def test_every_motor_named_that_was_off(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        follower = lane_stepper(rig, "lane4_drive")
        extruder = rig.extruder.toolhead_extruder.stepper
        mover = rig.swap.mover
        mover._private("extruder2")
        mover._private("lane4_drive")
        spans = [(10.0, 11.0), (11.0, 12.0)]
        assert rig.swap._docked_cut([extruder, follower], spans) == ""
        mover._note_enable("lane4_drive", 11.5, False)
        assert rig.swap._docked_cut([extruder, follower], spans) == (
            "lane4_drive was switched off during the tip form on the docked head, the tip is "
            "not formed as it should be")
        mover._note_enable("extruder2", 10.5, False)
        assert rig.swap._docked_cut([extruder, follower], spans) == (
            "extruder2, lane4_drive was switched off during the tip form on the docked head, "
            "the tip is not formed as it should be")


class TestDockedClearSensor:
    def clear(self, rig: SwapRig, monkeypatch: pytest.MonkeyPatch,
              after: Any = None) -> Tuple[str, List[Tuple[Any, ...]]]:
        """
        :param rig: a docked rig
        :param monkeypatch: pytest's monkeypatch
        :param after: called after each queued move
        :return tuple: what the check says, and the moves it queued
        """
        job = docked_job(rig)
        calls = record_queue(rig, monkeypatch, after)
        return rig.swap._docked_clear_sensor(job, [rig.extruder.toolhead_extruder.stepper]), calls

    def test_no_sensor(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.extruder.has_toolhead_sensor = False
        rig.old.sensor = True
        assert self.clear(rig, monkeypatch) == ("", [])

    def test_clear_at_once(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        assert self.clear(rig, monkeypatch) == ("", [])
        assert rig.logger.messages == []

    def test_clear_after_one_extra_retract(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.old.sensor_readings = [True, False]
        reason, calls = self.clear(rig, monkeypatch)
        assert reason == ""
        assert calls == [(("extruder2",), -10.0, 26.0, EXTRUDE_ACCEL, 0)]
        assert rig.logger.messages == [
            ("info", "Parked swap: toolhead sensor still triggered for lane4 on the docked "
                     "head, extra retract 1/2")]

    def test_still_triggered_after_every_attempt(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.old.sensor = True
        reason, calls = self.clear(rig, monkeypatch)
        assert reason == ("filament of lane4 is still detected at the toolhead sensor after the "
                          "tip form on the docked head, tool_stn_unload (60mm) and 2 extra "
                          "moves. Check the toolhead for a jam before resuming.")
        assert len(calls) == 2

    def test_no_attempts_set(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.old.sensor = True
        rig.old.tool_max_unload_attempts = None
        reason, calls = self.clear(rig, monkeypatch)
        assert "tool_stn_unload (60mm) and 0 extra moves" in reason
        assert calls == []

    def test_a_stop_before_an_extra_retract(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.old.sensor = True
        rig.printer.shutdown = True
        assert self.clear(rig, monkeypatch) == ("the printer shut down", [])

    def test_a_motor_switched_off_under_an_extra_retract(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.old.sensor = True
        stepper = rig.extruder.toolhead_extruder.stepper
        stepper.after_move = switch_off_in_move(rig, stepper, times=1)
        reason, calls = self.clear(rig, monkeypatch)
        assert reason == ("extruder2 was switched off during the tip form on the docked head, "
                          "the tip is not formed as it should be")
        assert len(calls) == 1


class TestJobBudgetOfADockedTipForm:
    def test_the_docked_tip_form_is_added(self) -> None:
        rig = released()
        job = rig.job()
        job.tip_form_time = 33.0
        assert rig.swap._job_budget(job) == 135.0 + 33.0


class TestReportJobFailureDocked:
    def failed(self, monkeypatch: pytest.MonkeyPatch) -> SwapRig:
        """
        :param monkeypatch: pytest's monkeypatch
        :return SwapRig: a docked rig whose job failed in its tip form, events cleared
        """
        rig = docked_rig(monkeypatch)
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.extruder.heater.temp = 150.0
        rig.reactor.run_callbacks()
        rig.clear()
        return rig

    def test_at_the_finish_the_outgoing_lanes_error(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = self.failed(monkeypatch)
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.afc.error.lane_failures == [
            ("lane4", f"parked swap failed in the background: {COLD_TEXT}\n"
                      f"{DOCKED_HALF_WAY_TEXT}", True)]
        assert rig.afc.afc_stats.unload_errors == [rig.afc]
        assert rig.afc.afc_stats.load_errors == []

    def test_in_a_pick_it_is_only_logged(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = self.failed(monkeypatch)
        rig.swap._report_job_failure(rig.job(), False, gcmd=GCMD)
        assert rig.afc.error.lane_failures == []
        assert rig.logger.messages == [pick_report(COLD_TEXT, DOCKED_HALF_WAY_TEXT)]

    def test_a_unit_with_its_own_advice_gives_it(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = self.failed(monkeypatch)
        rig.unit.parked_swap_clear_advice = lambda lane: UNIT_ADVICE  # type: ignore[attr-defined]
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.afc.error.lane_failures == [
            ("lane4", f"parked swap failed in the background: {COLD_TEXT}\n"
                      "lane4 is not set as loaded in extruder2: its filament was taken out of "
                      "the nozzle on the docked head, but its tip form, unload or pull-back did "
                      "not end, so it may still be in the extruder gears or in the tube. "
                      "Retract it out of the gears with the extruder if it is still there, then "
                      "eject it with LANE_UNLOAD LANE=lane4, or load it again with its own tool "
                      "change, which feeds it from where it is. Then the tool change for lane5 "
                      "loads lane5.", True)]


class TestDockedFallbackStates:
    """
    What a stock `T<n>` finds after a docked tip form that failed half way, and after a
    restart. AFC's change takes the head's lane as loaded when `lane_loaded` names it
    (AFC.py:1699, 2155-2161, 2642); it never reads the `Tool Unloading` status, and PREP
    restores `lane_loaded` and `tool_loaded` from the saved variables, not the status
    (AFC_prep.py:137-141, 221-224).
    """

    def failed(self, monkeypatch: pytest.MonkeyPatch) -> SwapRig:
        """
        :param monkeypatch: pytest's monkeypatch
        :return SwapRig: a docked rig whose tip form failed after its third move
        """
        rig = docked_rig(monkeypatch)
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.extruder.heater.readings = [(220.0, 220.0, True)] * 3 + [(150.0, 220.0, True)]
        rig.reactor.run_callbacks()
        assert rig.job().error == COLD_TEXT
        return rig

    def test_the_same_lane_asked_for_again_is_not_taken_as_loaded(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = self.failed(monkeypatch)
        # A stock T4 compares lane4 with the head's lane: they differ, so it loads lane4
        # from its unit, which stops at the head's sensor while filament is still there
        assert rig.extruder.lane_loaded != "lane4"
        assert rig.old.tool_loaded is False

    def test_another_lane_of_the_head_finds_the_head_empty(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = self.failed(monkeypatch)
        assert rig.extruder.lane_loaded is None
        # lane4 still reads half done, so the finish reports it
        assert rig.old.status == AFCLaneState.TOOL_UNLOADING
        assert rig.job().report_at_finish is True

    def test_after_a_restart_the_saved_state_has_the_lane_out_of_the_head(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = self.failed(monkeypatch)
        saves = [event for event in rig.events if event[0] == "afc.save_vars"]
        assert saves[-1] == saved(None, "Tool Unloading", "Loaded", [])


PULL_EVENT: Tuple[Any, ...] = ("afc.move_e_pos", -2, 26.0, "Quick Pull", False)
PULL_LOG = ("info", "Parked swap on extruder2: quick pull of 2mm for the refused swap, the file "
                    "leaves the retract to the parked swap on this head")


class TestRefusalPull:
    def test_a_refused_swap_on_a_docked_head_makes_the_quick_pull(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.new.load_state = False
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.events == [PULL_EVENT]
        assert rig.logger.messages == [refused("lane5 is not ready to load"), PULL_LOG]
        # Nothing else: AFC's state, the saved position and the tool change are untouched
        assert rig.afc.position_saved is False
        assert rig.afc.in_toolchange is False
        assert rig.extruder.lane_loaded == "lane4"
        assert_no_heater_write(rig)

    def test_a_refusal_after_the_checks_makes_it_too(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.afc.can_save_pos = False
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.events == [("delta.set_start_time",), ("afc.save_pos",), PULL_EVENT]

    def test_a_command_naming_no_lane_makes_it_for_the_active_head(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.swap.cmd_CHANGE_TOOL_PARKED(FakeGcmd(LANE="lane99"))  # type: ignore[arg-type]
        assert rig.events == [PULL_EVENT]

    def test_a_head_shown_attached_keeps_the_engines_retract(self) -> None:
        rig = make_swap()
        rig.new.load_state = False
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.events == []

    def test_a_cold_head_gets_none(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.new.load_state = False
        rig.extruder.heater.temp = 150.0
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.events == []
        assert rig.logger.messages == [
            refused("lane5 is not ready to load"),
            ("info", "Parked swap on extruder2: no quick pull for the refused swap, extruder2 "
                     "is at 150.0C with a target of 220.0C, too cold to form the tip. The "
                     "parked swap sets no temperature.")]

    def test_no_head_picked_up_gets_none(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.dock()
        rig.swap._refuse("some reason", gcmd=GCMD)
        assert rig.events == []

    def test_a_head_that_is_not_ours_gets_none(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        other = add_other_head(rig)
        other.park_detector_obj.state = "ACTIVATE"
        rig.dock()
        rig.afc.function.toolhead_extruder = "extruder3"
        rig.clear()
        rig.swap._refuse("some reason", gcmd=GCMD)
        assert rig.events == []


class TestReleaseDockedRaises:
    def test_working_out_the_tip_forms_time_is_inside_the_release(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)

        def divide(extruder: Any, lane: Any) -> float:
            raise ZeroDivisionError("float division by zero")

        monkeypatch.setattr(rig.swap, "_docked_time", divide)
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        job = rig.job()
        assert (job.phase, job.result) == ("failed", "failed")
        assert job.error == "unexpected error during CHANGE_TOOL_PARKED"
        assert rig.afc.in_toolchange is False
        assert rig.afc.error.afc_errors == [
            ("An unexpected error occurred during CHANGE_TOOL_PARKED. Please check the logs and "
             "report this issue to developers.", True)]
        assert "toolhead.manual_move" not in rig.names()


# The chute purge (interface section 10)

PURGE_TAIL: List[Tuple[Any, ...]] = [
    ("delta.log_with_time", "TOOL_LOAD: After poop"),
    ("function.log_toolhead_pos", ""),
    ("gcode", "ROUGHLY_CLEAN_NOZZLE_WITH_DISCARD EXTRUDER=extruder2"),
    ("delta.log_with_time", "TOOL_LOAD: After first wipe"),
    ("function.log_toolhead_pos", ""),
    ("gcode", "ROUGHLY_CLEAN_NOZZLE_WITH_DISCARD EXTRUDER=extruder2"),
    ("delta.log_with_time", "TOOL_LOAD: After second wipe"),
    ("function.log_toolhead_pos", ""),
    ("toolhead.wait_moves",),
]


def purge_rig(values: Any = None) -> SwapRig:
    """
    :param values: more `[AFC_parked_swap]` options
    :return SwapRig: a rig with `purge_cmd: AFC_PARKED_SWAP_PURGE`, its start-up check run
        and its records cleared
    """
    options = {"purge_cmd": "AFC_PARKED_SWAP_PURGE"}
    options.update(values or {})
    rig = make_swap(options)
    rig.swap._handle_ready()
    rig.clear()
    return rig


def purge_ready() -> SwapRig:
    """
    :return SwapRig: a rig with `purge_cmd: AFC_PARKED_SWAP_PURGE` whose job is ready, its
        start-up check run and its records cleared
    """
    rig = ready({"purge_cmd": "AFC_PARKED_SWAP_PURGE"})
    rig.swap._handle_ready()
    rig.clear()
    return rig


class TestReadOptionsPurgeCmd:
    def test_for_the_section_and_for_one_extruder(self) -> None:
        rig = make_swap({"extruders": "extruder2, extruder3",
                         "purge_cmd": " AFC_PARKED_SWAP_PURGE ", "purge_cmd_extruder3": ""})
        assert rig.swap.options["extruder2"]["purge_cmd"] == "AFC_PARKED_SWAP_PURGE"
        assert rig.swap.options["extruder3"]["purge_cmd"] == ""


class TestStartupPurgeCmd:
    def test_none_set(self) -> None:
        rig = make_swap()
        assert rig.swap._startup_purge_cmd("extruder2") == ""
        assert rig.logger.messages == []

    def test_a_command_klipper_has(self) -> None:
        rig = make_swap({"purge_cmd": "AFC_PARKED_SWAP_PURGE"})
        assert rig.swap._startup_purge_cmd("extruder2") == "AFC_PARKED_SWAP_PURGE"
        assert rig.logger.messages == []

    def test_its_name_is_looked_up_as_klipper_reads_it(self) -> None:
        # Klipper upper-cases the line it runs (gcode.py:214); the parameters stay
        rig = make_swap({"purge_cmd": "afc_parked_swap_purge SPEED=300"})
        assert rig.swap._startup_purge_cmd("extruder2") == "afc_parked_swap_purge SPEED=300"

    def test_a_command_klipper_does_not_have(self) -> None:
        rig = make_swap({"purge_cmd": "NO_SUCH_PURGE"})
        assert rig.swap._startup_purge_cmd("extruder2") == ""
        assert rig.logger.messages == [
            ("warning", "AFC_parked_swap: purge_cmd NO_SUCH_PURGE for extruder2 names no G-code "
                        "command, the finish purges with AFC's poop command")]


class TestHandleReadyPurgeCmd:
    def test_the_status_map_shows_a_purge_into_the_chute(self) -> None:
        rig = purge_rig({"extruders": "extruder2, extruder3", "purge_cmd_extruder3": ""})
        assert rig.swap.purge_cmd_effective == {"extruder2": "AFC_PARKED_SWAP_PURGE",
                                                "extruder3": ""}
        assert rig.swap.get_status()["purge_chute"] == {"extruder2": True, "extruder3": False}

    def test_not_with_afcs_poop_off(self) -> None:
        rig = purge_rig()
        rig.afc.poop = False
        assert rig.swap.get_status()["purge_chute"] == {"extruder2": False}

    def test_not_for_a_command_klipper_does_not_have(self) -> None:
        rig = make_swap({"purge_cmd": "NO_SUCH_PURGE"})
        rig.swap._handle_ready()
        assert rig.swap.purge_cmd_effective == {"extruder2": ""}
        assert rig.swap.get_status()["purge_chute"] == {"extruder2": False}
        assert len(rig.logger.messages) == 1


class TestPoopKickWipe:
    def purge(self, rig: SwapRig, purge_length: Any) -> None:
        """
        :param rig: a rig
        :param purge_length: the length the finish was given
        """
        rig.new.need_purge = True
        rig.swap._poop_kick_wipe(rig.job(), purge_length, gcmd=GCMD)

    def test_without_a_purge_cmd_it_is_afcs_own(self) -> None:
        rig = ready()
        self.purge(rig, 12.0)
        assert rig.events == [("afc.do_poop_kick_wipe", "lane5", "extruder2", 12.0)]
        assert rig.new.need_purge is False

    def test_the_purge_cmd_gets_the_length(self) -> None:
        rig = purge_ready()
        self.purge(rig, 12.0)
        assert rig.events == [("gcode", "AFC_PARKED_SWAP_PURGE PURGE_LENGTH=12.0 "
                                        "EXTRUDER=extruder2")] + PURGE_TAIL
        assert rig.new.need_purge is False
        assert rig.logger.messages == []

    def test_no_length_when_the_finish_got_none(self) -> None:
        rig = purge_ready()
        self.purge(rig, None)
        assert rig.events == [("gcode", "AFC_PARKED_SWAP_PURGE EXTRUDER=extruder2")] + PURGE_TAIL

    @pytest.mark.parametrize("poop", [True, False])
    @pytest.mark.parametrize("kick", [True, False])
    @pytest.mark.parametrize("wipe", [True, False])
    @pytest.mark.parametrize("purge_length", [12.0, None])
    def test_the_same_as_afcs_own_with_the_purge_cmd_as_its_poop_cmd(
            self, poop: bool, kick: bool, wipe: bool, purge_length: Any) -> None:
        rig = purge_ready()
        rig.afc.poop = poop
        rig.afc.kick = kick
        rig.afc.wipe = wipe
        self.purge(rig, purge_length)
        ported = list(rig.events)
        assert rig.new.need_purge is False
        rig.clear()
        rig.new.need_purge = True
        # AFC's own routine with that command as its poop command
        rig.afc.poop_cmd = "AFC_PARKED_SWAP_PURGE"
        afc: Any = rig.afc
        AFC.do_poop_kick_wipe(afc, rig.new, rig.extruder, purge_length=purge_length,
                              gcmd=GCMD)  # type: ignore[arg-type]
        assert ported == rig.events
        assert rig.new.need_purge is False


class TestFinishWithAPurgeCmd:
    def test_the_finish_purges_the_length_it_is_given_into_the_chute(self) -> None:
        rig = purge_ready()
        rig.swap.finish(rig.new, 12.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.job().result == "ok"
        names = rig.names()
        assert "afc.do_poop_kick_wipe" not in names
        start = rig.events.index(("gcode", "AFC_PARKED_SWAP_PURGE PURGE_LENGTH=12.0 "
                                           "EXTRUDER=extruder2"))
        assert rig.events[start - 1] == ("lane.espooler.do_assist_move", "lane5")
        assert rig.events[start + 1:start + 1 + len(PURGE_TAIL)] == PURGE_TAIL
        assert rig.events[start + 1 + len(PURGE_TAIL)] == ("lane.enable_fault_detection",
                                                           "lane5")


# Section 11: a unit whose lane the module moves (the ViViD's form, on the shared methods)

def follow_rig(monkeypatch: pytest.MonkeyPatch, values: Any = None) -> SwapRig:
    """
    A docked rig whose lanes belong to a unit that names its lane's stepper
    (`parked_swap_gear_follower`), the stepper at `rig.drive`, the start-up check run.

    :param monkeypatch: pytest's monkeypatch
    :param values: more `[AFC_parked_swap]` options
    :return SwapRig: the rig, records cleared
    """
    rig = docked_rig(monkeypatch, values)
    drive = lane_stepper(rig, "lane_drive")
    rig.steppers.append(drive)
    rig.drive = drive  # type: ignore[attr-defined]
    unit = FollowingUnit(rig.events, drive)
    rig.unit = unit
    rig.old.unit_obj = unit
    rig.new.unit_obj = unit
    rig.swap._handle_ready()
    rig.clear()
    return rig


def drive_of(rig: SwapRig) -> FakeMcuStepper:
    """
    :param rig: a rig from follow_rig
    :return FakeMcuStepper: the lane's stepper
    """
    drive: FakeMcuStepper = rig.drive  # type: ignore[attr-defined]
    return drive


BUFFER_FAIL_TEXT = ("Buffer did not become compressed after 2 short moves on the docked head.\n"
                    "Setting and increasing 'tool_max_unload_attempts' in AFC.cfg may improve "
                    "unloading reliability")


class TestDockedBufferRetract:
    def retract(self, rig: SwapRig, attempts: int = 2) -> str:
        """
        :param rig: a rig from follow_rig
        :param attempts: tool_max_unload_attempts
        :return str: what the buffer retract says
        """
        return rig.swap._docked_buffer_retract(docked_job(rig), drive_of(rig), -10.0, attempts)

    def test_a_buffer_already_trailing_moves_nothing(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = follow_rig(monkeypatch)
        assert self.retract(rig) == ""
        assert rig.events == []

    def test_the_lane_alone_until_the_buffer_reads_trailing(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = follow_rig(monkeypatch)
        rig.old.trailing_readings = [False, False, True]
        calls: List[Tuple[Any, ...]] = []
        original = rig.swap.mover.queue_move

        def queue(stepper: Any, dist: float, speed: float,
                  accel: float) -> Tuple[float, float, bool]:
            calls.append((stepper.get_name(), dist, speed, accel))
            return original(stepper, dist, speed, accel)

        monkeypatch.setattr(rig.swap.mover, "queue_move", queue)
        assert self.retract(rig) == ""
        # The lane's short moves, the extruder still
        assert calls == [("lane_drive", -10.0, 25.0, 400.0)] * 2
        assert stepper_moves(rig, drive_of(rig)) == [-10.0, -10.0]
        assert stepper_moves(rig, rig.extruder.toolhead_extruder.stepper) == []
        assert rig.reactor.pauses.count(0.5) == 2
        assert rig.logger.messages == [
            ("info", "Parked swap: retracting the buffer of extruder2 on the docked head, try "
                     "1"),
            ("info", "Parked swap: retracting the buffer of extruder2 on the docked head, try "
                     "2")]

    def test_one_more_move_than_the_attempts_then_it_fails(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = follow_rig(monkeypatch)
        rig.old.trailing = False
        assert self.retract(rig) == BUFFER_FAIL_TEXT
        assert stepper_moves(rig, drive_of(rig)) == [-10.0, -10.0, -10.0]

    def test_no_attempts_no_moves(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = follow_rig(monkeypatch)
        rig.old.trailing = False
        assert self.retract(rig, 0) == ""
        assert rig.events == []

    def test_a_move_switched_off_under_it_is_made_again(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = follow_rig(monkeypatch)
        rig.old.trailing_readings = [False, False, True]
        drive = drive_of(rig)
        drive.after_move = switch_off_in_move(rig, drive, times=1)
        assert self.retract(rig) == ""
        assert stepper_moves(rig, drive) == [-10.0, -10.0]
        # Only the move that ran counts as a try
        assert rig.logger.messages == [
            ("info", "Parked swap: retracting the buffer of extruder2 on the docked head, try "
                     "1")]

    def test_switched_off_again_and_again(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = follow_rig(monkeypatch)
        rig.old.trailing = False
        drive = drive_of(rig)
        drive.after_move = switch_off_in_move(rig, drive)
        assert self.retract(rig) == ("lane_drive was switched off 21 times during a background "
                                     "move")
        assert len(stepper_moves(rig, drive)) == 21

    def test_a_stop(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = follow_rig(monkeypatch)
        rig.old.trailing = False
        rig.printer.shutdown = True
        assert self.retract(rig) == "the printer shut down"
        assert rig.events == []


class TestBackOutOfGears:
    def gripped(self, rig: SwapRig, gear_fed: float) -> ParkedSwapJob:
        """
        :param rig: a rig with the mover's fakes
        :param gear_fed: mm the job fed into the gears
        :return ParkedSwapJob: a job whose incoming lane is that far in the gears
        """
        job = docked_job(rig)
        job.gear_fed = gear_fed
        return job

    def test_the_extruder_and_the_lane_in_step(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = follow_rig(monkeypatch)
        job = self.gripped(rig, 4.0)
        calls = record_queue(rig, monkeypatch)
        assert rig.swap._back_out_of_gears(job) == ""
        # The longer of 4 in the gears and tool_stn_unload 60, plus short_move_dis 10
        assert calls == [(("extruder2", "lane_drive"), -70.0, 26.0, EXTRUDE_ACCEL, 0)]
        assert job.gear_fed == 0.0
        assert rig.logger.messages == [
            ("info", "Parked swap on extruder2: backing lane5 70mm out of the gears of "
                     "extruder2")]
        assert forbidden_events(rig) == []

    def test_a_grip_longer_than_the_unload(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = follow_rig(monkeypatch)
        job = self.gripped(rig, 80.0)
        calls = record_queue(rig, monkeypatch)
        assert rig.swap._back_out_of_gears(job) == ""
        assert calls[0][1] == -90.0

    def test_the_extruder_alone_for_a_unit_without_a_lane_stepper(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        job = self.gripped(rig, 4.0)
        calls = record_queue(rig, monkeypatch)
        assert rig.swap._back_out_of_gears(job) == ""
        assert calls[0][0] == ("extruder2",)

    def test_a_move_switched_off_under_it(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = follow_rig(monkeypatch)
        job = self.gripped(rig, 4.0)
        drive = drive_of(rig)
        drive.after_move = switch_off_in_move(rig, drive, times=1)
        assert rig.swap._back_out_of_gears(job) == ("lane_drive was switched off while backing "
                                                    "lane5 out of the gears")
        assert job.gear_fed == 4.0


class TestUnstageOfAGrippedLane:
    def test_the_lane_is_backed_out_of_the_gears_first(self) -> None:
        rig = occupied()
        job = rig.job()
        job.gear_fed = 4.0
        backed: List[float] = []

        def back_out(job: Any) -> str:
            backed.append(job.gear_fed)
            rig.events.append(("back_out",))
            return ""

        rig.swap._back_out_of_gears = back_out  # type: ignore[method-assign]
        assert rig.swap._unstage(job) == ""
        assert backed == [4.0]
        assert rig.events == [("back_out",)] + UNSTAGE_EVENTS

    def test_a_lane_that_does_not_come_out_is_not_pulled_back(self) -> None:
        rig = occupied()
        job = rig.job()
        job.gear_fed = 4.0
        rig.swap._back_out_of_gears = lambda job: "cut"  # type: ignore[method-assign]
        assert rig.swap._unstage(job) == "cut"
        assert "unit.pull_back" not in rig.names()
        assert job.prestaged is True


class TestUnstageFailedInTheGears:
    def test_says_to_retract_it_out_of_the_gears_first(self) -> None:
        rig = occupied()
        rig.job().gear_fed = 4.0
        rig.swap._unstage_failed(rig.job(), "cut", gcmd=GCMD)
        assert rig.logger.messages == [
            ("error", "Parked swap on extruder2: lane5 could not be pulled back: cut. Its "
                      "filament is past the hub, so a tool change through that hub stops "
                      "with AFC's hub error until it is pulled back. It is still 4mm in the "
                      "gears of extruder2: retract it out of them with the extruder first.")]


class TestFinishFailInTheGears:
    def test_says_to_retract_it_out_of_the_gears_first(self) -> None:
        rig = occupied()
        job = rig.job()
        job.gear_fed = 4.0
        rig.swap._back_out_of_gears = lambda job: "cut"  # type: ignore[method-assign]
        rig.swap._finish_fail(job, "too cold", gcmd=GCMD)
        assert rig.afc.error.lane_failures == [
            ("lane5", "parked swap finish failed: too cold\nPulling lane5 back to its unit "
                      "failed: cut\nlane5 is not set as loaded in extruder2, but its filament "
                      "is past the hub and the hub reads occupied, so the tool change cannot "
                      "load it from there. It is still 4mm in the gears of extruder2: retract "
                      "it out of them with the extruder first. Retract it with LANE_MOVE for "
                      "lane5 until the hub is no longer triggered, or run AFC_RESET and select "
                      "lane5, then resume.", True)]


class TestDockedTimeOfARammingToolhead:
    def test_the_buffer_retracts_at_the_attempt_limit(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = follow_rig(monkeypatch)
        rig.extruder.tool_start = "buffer"
        rig.tip.cooling_moves = 0  # type: ignore[attr-defined]
        rig.tip.cooling_tube_position = 5.0  # type: ignore[attr-defined]
        rig.extruder.tool_stn_unload = 0.0
        lead = 2.0 + SCHEDULE_EPS
        retract = lead + travel(10.0, 25.0, 400.0) + MOVE_SETTLE + MOVE_WAIT_POLL_S
        # Two bursts; the tip waited for; three retracts (attempts 2, one more to fail); no
        # sensor check after them
        expected = (2 * lead + MOVE_SETTLE + MOVE_WAIT_POLL_S + MOVE_SETTLE
                    + MOVE_WAIT_POLL_S + 3 * (retract + 0.5))
        extruder: Any = rig.extruder
        lane: Any = rig.old
        assert rig.swap._docked_time(extruder, lane) == pytest.approx(expected, abs=1e-9)


class TestDockedTipFormMovedInStep:
    def test_not_in_a_print_it_starts_at_once_with_both_in_step(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = follow_rig(monkeypatch)
        job = docked_job(rig)
        job.started_in_print = False
        calls = record_queue(rig, monkeypatch)
        assert rig.swap._docked_tip_form(job) == ""
        assert [(call[1], call[2]) for call in calls] == DOCKED_JOB_MOVES
        assert {call[0] for call in calls} == {("extruder2", "lane_drive")}
        assert rig.reactor.pauses[0] != 0.25

    def test_in_a_print_it_starts_at_once_too(self, monkeypatch: pytest.MonkeyPatch) -> None:
        # Its steppers are held from the release: the next pick's switch-off of the lane is
        # held back, so there is no pick to wait for
        rig = follow_rig(monkeypatch)
        job = docked_job(rig)
        job.started_in_print = True
        calls = record_queue(rig, monkeypatch)
        assert rig.swap._docked_tip_form(job) == ""
        assert calls[0][4] == 0
        assert len(calls) == len(DOCKED_JOB_MOVES)
        assert 0.25 not in rig.reactor.pauses

    def test_a_stop_before_it_moves_nothing(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = follow_rig(monkeypatch)
        job = docked_job(rig)
        job.started_in_print = True
        rig.printer.shutdown = True
        assert rig.swap._docked_tip_form(job) == "the printer shut down"
        assert rig.events == []

    def test_a_cut_lane_move_fails_the_tip_form(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = follow_rig(monkeypatch)
        job = docked_job(rig)
        drive = drive_of(rig)
        drive.after_move = switch_off_in_move(rig, drive, times=1)
        assert rig.swap._docked_tip_form(job) == (
            "lane_drive was switched off during the tip form on the docked head, the tip is "
            "not formed as it should be")

    def test_a_ramming_toolhead_takes_its_buffer_back_with_no_sensor_check(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = follow_rig(monkeypatch)
        rig.extruder.tool_start = "buffer"
        rig.old.trailing_readings = [False, True]
        # AFC's buffer branch has no sensor check
        rig.old.sensor = True
        job = docked_job(rig)
        assert rig.swap._docked_tip_form(job) == ""
        drive = stepper_moves(rig, drive_of(rig))
        extruder = stepper_moves(rig, rig.extruder.toolhead_extruder.stepper)
        tip = [distance for distance, _ in DOCKED_JOB_MOVES[:-1]]
        assert extruder == tip + [-60.0]
        assert drive == tip + [-10.0, -60.0]

    def test_a_cut_tip_move_fails_before_the_buffer(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = follow_rig(monkeypatch)
        rig.extruder.tool_start = "buffer"
        rig.old.trailing = False
        drive = drive_of(rig)
        drive.after_move = switch_off_in_move(rig, drive, times=1)
        job = docked_job(rig)
        assert rig.swap._docked_tip_form(job).startswith("lane_drive was switched off")
        assert len(stepper_moves(rig, drive)) == len(DOCKED_JOB_MOVES) - 1

    def test_a_buffer_that_does_not_come_back_fails_it(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = follow_rig(monkeypatch)
        rig.extruder.tool_start = "buffer"
        rig.old.trailing = False
        job = docked_job(rig)
        assert rig.swap._docked_tip_form(job) == BUFFER_FAIL_TEXT
        # tool_stn_unload is not made
        assert stepper_moves(rig, rig.extruder.toolhead_extruder.stepper)[-1] == -8.0


    def test_a_buffer_taken_back_with_no_tip_move_before_it(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = follow_rig(monkeypatch)
        rig.extruder.tool_start = "buffer"
        rig.tip.cooling_moves = 0  # type: ignore[attr-defined]
        rig.tip.cooling_tube_position = 5.0  # type: ignore[attr-defined]
        rig.old.trailing_readings = [False, True]
        job = docked_job(rig)
        assert rig.swap._docked_tip_form(job) == ""
        assert stepper_moves(rig, drive_of(rig)) == [-10.0, -60.0]
        assert stepper_moves(rig, rig.extruder.toolhead_extruder.stepper) == [-60.0]


class TestGearFeedOfALaneMovedInStep:
    def test_fed_past_an_occupied_hub_without_a_grip_record(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = SwapRig()
        add_mover(rig, monkeypatch)
        drive = lane_stepper(rig, "lane_drive")
        unit = FollowingUnit(rig.events, drive)
        rig.unit = unit
        rig.old.unit_obj = unit
        rig.new.unit_obj = unit
        gear_rig(monkeypatch, rig=rig)

        def feed(lane: Any, extruder: Any, should_stop: Any) -> Tuple[bool, str]:
            lane.sensor = True
            rig.hub.state = True
            return True, ""

        rig.unit.feed_script = feed
        rig.reactor.run_callbacks()
        job = rig.job()
        assert (job.phase, job.gear_fed) == ("ready", 4.0)
        # The module keeps the grip: not engaged, so a failed finish backs it out
        assert job.engaged is False
        assert stepper_moves(rig, drive) == [1.0] * 4
        assert stepper_moves(rig, rig.extruder.toolhead_extruder.stepper) == [1.0] * 4
        assert "unit.gripped" not in rig.names()


# A job stopped or failed with its lane left past an occupied hub

PAST_HUB = ("lane5 is fed past its hub, which reads occupied, so a tool change through that "
            "hub stops with AFC's hub error until it is back in its unit.")
PAST_HUB_GEARS = ("lane5 is fed past its hub, which reads occupied, and is 4mm in the gears of "
                  "extruder2, so a tool change through that hub stops with AFC's hub error "
                  "until it is back in its unit.")
CLEAR_DEFAULT = ("pull it back with LANE_MOVE for lane5 until the toolhead sensor and the hub "
                 "read clear, or run AFC_RESET and select lane5")
PAST_HUB_STOPPED = ("Parked swap on extruder2: parked swap cancelled in the background: "
                    "cancelled by AFC_PARKED_SWAP_CANCEL\n")
PULLS_BACK_NOW = (" The parked swap pulls it back to its unit now, so the tool change for lane5 "
                  "can load it.")
PULLS_BACK_LATER = (" The parked swap pulls it back to its unit in the background, a pick of "
                    "extruder2 waits for that, so the tool change for lane5 can load it.")
PAST_HUB_CLOSED = ("info", "Parked swap on extruder2 closed: it cancelled with lane5 fed past "
                           "its hub, lane5 was pulled back to its unit")


def stopped_past_hub(gear_fed: float = 0.0, cancelled_print: bool = False) -> SwapRig:
    """
    :param gear_fed: mm the job had fed lane5 into the gears
    :param cancelled_print: True when the job stopped because the print was cancelled
    :return SwapRig: a rig whose job stopped after its docked feed left lane5 past a real
        hub switch, the stop kept for the finish, records cleared
    """
    rig = occupied()
    job = rig.job()
    job.phase = "cancelled"
    job.result = "cancelled"
    job.error = "cancelled by AFC_PARKED_SWAP_CANCEL"
    job.stop_reason = "cancelled by AFC_PARKED_SWAP_CANCEL"
    job.report_at_finish = True
    job.gear_fed = gear_fed
    job.print_cancelled = cancelled_print
    return rig


class TestLeftPastHub:
    def test_prestaged_past_an_occupied_hub(self) -> None:
        rig = stopped_past_hub()
        assert rig.swap._left_past_hub(rig.job()) is True

    def test_not_prestaged(self) -> None:
        rig = stopped_past_hub()
        rig.job().prestaged = False
        assert rig.swap._left_past_hub(rig.job()) is False

    def test_loaded_since(self) -> None:
        rig = stopped_past_hub()
        rig.new.tool_loaded = True
        assert rig.swap._left_past_hub(rig.job()) is False

    def test_a_hub_that_reads_clear(self) -> None:
        rig = stopped_past_hub()
        rig.hub.state = False
        assert rig.swap._left_past_hub(rig.job()) is False


class TestPastHubText:
    def test_pulled_back_now(self) -> None:
        rig = stopped_past_hub()
        assert rig.swap._past_hub_text(rig.job(), True, True) == PAST_HUB + PULLS_BACK_NOW

    def test_pulled_back_in_the_background(self) -> None:
        rig = stopped_past_hub()
        assert rig.swap._past_hub_text(rig.job(), True, False) == PAST_HUB + PULLS_BACK_LATER

    def test_backed_out_of_the_gears_and_pulled_back(self) -> None:
        rig = stopped_past_hub(4.0)
        assert rig.swap._past_hub_text(rig.job(), True, True) == (
            PAST_HUB_GEARS + " The parked swap backs it out of the gears and pulls it back to "
                             "its unit now, so the tool change for lane5 can load it.")

    def test_how_to_clear_it(self) -> None:
        rig = stopped_past_hub()
        assert rig.swap._past_hub_text(rig.job(), False, True) == (
            f"{PAST_HUB} To clear it, {CLEAR_DEFAULT}.")

    def test_out_of_the_gears_first_then_the_units_own_advice(self) -> None:
        rig = stopped_past_hub(4.0)
        rig.unit.parked_swap_clear_advice = lambda lane: UNIT_ADVICE  # type: ignore[attr-defined]
        assert rig.swap._past_hub_text(rig.job(), False, False) == (
            f"{PAST_HUB_GEARS} To clear it, retract it out of the gears with the extruder "
            f"first, then {UNIT_ADVICE}.")


class TestReportJobFailurePastHub:
    def test_at_the_finish_it_is_pulled_back_in_the_background(self) -> None:
        rig = stopped_past_hub()
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        job = rig.job()
        assert job.running is True
        assert rig.afc.error.lane_failures == []
        assert rig.logger.messages == [
            ("info", PAST_HUB_STOPPED + PAST_HUB + PULLS_BACK_LATER),
            ("info", "Parked swap on extruder2: it cancelled with lane5 fed past its hub, "
                     "pulling lane5 back to its unit")]
        rig.clear()
        assert job.stop_reason == ""
        rig.reactor.run_callbacks()
        assert rig.events == UNSTAGE_EVENTS
        assert rig.logger.messages == [PAST_HUB_CLOSED]
        assert (job.running, job.phase) == (False, "cancelled")
        assert rig.hub.state is False
        assert rig.afc.afc_stats.load_errors == []

    def test_in_a_pick_it_is_pulled_back_before_the_pick_goes_on(self) -> None:
        rig = stopped_past_hub()
        rig.swap._report_job_failure(rig.job(), False, gcmd=GCMD)
        assert rig.events == UNSTAGE_EVENTS + [LED_EVENT]
        assert rig.logger.messages == [("info", PAST_HUB_STOPPED + PAST_HUB + PULLS_BACK_NOW),
                                       PAST_HUB_CLOSED]
        assert rig.hub.state is False

    def test_after_a_cancelled_print_it_is_only_logged(self) -> None:
        rig = stopped_past_hub(4.0, cancelled_print=True)
        rig.swap._report_job_failure(rig.job(), True, gcmd=GCMD)
        assert rig.events == []
        assert rig.afc.error.lane_failures == []
        assert rig.logger.messages == [
            ("info", f"{PAST_HUB_STOPPED}{PAST_HUB_GEARS} To clear it, retract it out of the "
                     f"gears with the extruder first, then {CLEAR_DEFAULT}.")]
        assert (rig.job().report_at_finish, rig.job().reported) == (False, True)
        assert rig.hub.state is True

    def test_at_the_finish_a_job_whose_unit_did_not_stop_is_afcs_lane_error(self) -> None:
        rig = stopped_past_hub()
        job = rig.job()
        job.running = True
        rig.swap._report_job_failure(job, True, gcmd=GCMD)
        assert rig.afc.error.lane_failures == [
            ("lane5", "parked swap cancelled in the background: cancelled by "
                      f"AFC_PARKED_SWAP_CANCEL\n{PAST_HUB} To clear it, {CLEAR_DEFAULT}.", True)]
        assert rig.afc.afc_stats.load_errors == [rig.afc]
        assert rig.logger.messages == []
        assert job.stop_reason == "cancelled by AFC_PARKED_SWAP_CANCEL"
        assert "unit.pull_back" not in rig.names()

    def test_in_a_pick_a_job_whose_unit_did_not_stop_is_only_logged(self) -> None:
        rig = stopped_past_hub()
        job = rig.job()
        job.running = True
        rig.swap._report_job_failure(job, False, gcmd=GCMD)
        assert rig.afc.error.lane_failures == []
        assert rig.logger.messages == [
            ("info", f"{PAST_HUB_STOPPED}{PAST_HUB} To clear it, {CLEAR_DEFAULT}.")]
        assert "unit.pull_back" not in rig.names()


class TestHandleActivateExtruderPastHub:
    def test_a_later_pick_with_no_finish_pulls_the_lane_back_in_it(self) -> None:
        rig = stopped_past_hub()
        rig.pick(rig.extruder)
        assert rig.job().picked is True
        assert rig.events == [LED_EVENT] + UNSTAGE_EVENTS
        assert rig.logger.messages == [("info", PAST_HUB_STOPPED + PAST_HUB + PULLS_BACK_NOW),
                                       PAST_HUB_CLOSED]
        assert rig.hub.state is False

    def test_a_stopped_job_with_no_lane_past_the_hub_is_left_to_its_finish(self) -> None:
        rig = stopped_past_hub()
        rig.hub.state = False
        rig.pick(rig.extruder)
        assert (rig.job().report_at_finish, rig.job().picked) == (True, False)
        assert rig.events == [LED_EVENT]
        assert rig.logger.messages == []



# A unit that no longer holds the record of the lane its feed left at the head

def holding(holds: bool, gear_fed: float = 0.0) -> SwapRig:
    """
    :param holds: whether lane5's unit still holds the record of its feed
    :param gear_fed: mm the job fed lane5 into the gears
    :return SwapRig: a ready rig whose lane5 is on a unit that says whether it holds that
        record, records cleared
    """
    rig = ready()
    unit = HoldingUnit(rig.events)
    unit.holds_record = holds
    rig.new.unit_obj = unit
    rig.job().gear_fed = gear_fed
    # The feed left lane5 at the head's sensor
    rig.new.sensor = True
    return rig


LOST = ("lane5 is not set as loaded in extruder2. Its filament is at the toolhead sensor of "
        "extruder2, where the parked swap fed it, but BMCU_1 no longer holds the record of "
        "that feed, so the tool change cannot take lane5 over and its load stops at the "
        "toolhead sensor. To clear it, pull it back with LANE_MOVE for lane5 until the "
        "toolhead sensor and the hub read clear, or run AFC_RESET and select lane5. Then the "
        "tool change for lane5 loads it.")
LOST_IN_GEARS = ("lane5 is not set as loaded in extruder2. Its filament is at the toolhead "
                 "sensor of extruder2 and 4mm into its gears, where the parked swap fed it, but "
                 "BMCU_1 no longer holds the record of that feed, so the tool change cannot "
                 "take lane5 over and its load stops at the toolhead sensor. To clear it, "
                 "retract it out of the gears with the extruder first, then pull it back with "
                 "LANE_MOVE for lane5 until the toolhead sensor and the hub read clear, or run "
                 "AFC_RESET and select lane5. Then the tool change for lane5 loads it.")


LOST_SHORT = ("lane5 is not set as loaded in extruder2. Its filament is short of the toolhead "
              "sensor of extruder2, in the tube, where the parked swap's feed stopped, and "
              "BMCU_1 no longer holds the record of that feed. To clear it, pull it back with "
              "LANE_MOVE for lane5 until the toolhead sensor and the hub read clear, or run "
              "AFC_RESET and select lane5.")


class TestRecordLost:
    def test_a_unit_that_no_longer_holds_it(self) -> None:
        rig = holding(False)
        assert rig.swap._record_lost(rig.job()) is True
        assert rig.new.unit_obj.asked == ["lane5"]

    def test_a_unit_that_holds_it(self) -> None:
        rig = holding(True)
        assert rig.swap._record_lost(rig.job()) is False

    def test_a_unit_without_the_method_keeps_todays_behaviour(self) -> None:
        rig = ready()
        assert rig.swap._record_lost(rig.job()) is False

    def test_a_lane_not_fed_by_the_job(self) -> None:
        rig = holding(False)
        rig.job().prestaged = False
        assert rig.swap._record_lost(rig.job()) is False
        assert rig.new.unit_obj.asked == []

    def test_a_lane_loaded_since(self) -> None:
        rig = holding(False)
        rig.new.tool_loaded = True
        assert rig.swap._record_lost(rig.job()) is False


class TestRecordLostText:
    def test_at_the_toolhead_sensor(self) -> None:
        rig = holding(False)
        assert rig.swap._record_lost_text(rig.job()) == LOST

    def test_in_the_gears_it_is_retracted_with_the_extruder_first(self) -> None:
        rig = holding(False, 4.0)
        assert rig.swap._record_lost_text(rig.job()) == LOST_IN_GEARS

    def test_short_of_the_toolhead_sensor_in_the_tube(self) -> None:
        rig = holding(False)
        rig.new.sensor = False
        assert rig.swap._record_lost_text(rig.job()) == LOST_SHORT

    def test_short_of_it_with_the_units_own_advice(self) -> None:
        rig = holding(False)
        rig.new.sensor = False
        rig.new.unit_obj.parked_swap_clear_advice = (  # type: ignore[attr-defined]
            lambda lane: "eject it with LANE_UNLOAD LANE=lane5, or load it again with its own "
                         "tool change, which feeds it from where it is")
        assert rig.swap._record_lost_text(rig.job()) == (
            "lane5 is not set as loaded in extruder2. Its filament is short of the toolhead "
            "sensor of extruder2, in the tube, where the parked swap's feed stopped, and BMCU_1 "
            "no longer holds the record of that feed. To clear it, eject it with LANE_UNLOAD "
            "LANE=lane5, or load it again with its own tool change, which feeds it from where it "
            "is.")


class TestFinishWithTheRecordLost:
    def test_the_finish_fails_and_loads_nothing(self) -> None:
        rig = holding(False)
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.job().result == "failed"
        assert rig.job().error == ("BMCU_1 no longer holds the record of the parked swap "
                                   "feed of lane5")
        assert rig.afc.error.lane_failures == [
            ("lane5", "parked swap finish failed: BMCU_1 no longer holds the record of the "
                      f"parked swap feed of lane5\n{LOST}", True)]
        names = rig.names()
        assert "unit.engage" not in names
        assert "afc.move_e_pos" not in names
        assert "unit.lane_loading" not in names
        assert rig.new.tool_loaded is False

    def test_a_lane_already_taken_up_is_said_to_be_in_the_gears(self) -> None:
        rig = holding(False, 4.0)
        rig.job().engaged = True
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.afc.error.lane_failures == [
            ("lane5", "parked swap finish failed: BMCU_1 no longer holds the record of the "
                      f"parked swap feed of lane5\n{LOST_IN_GEARS}", True)]
        assert "afc.move_e_pos" not in rig.names()

    def test_a_unit_that_holds_it_loads_as_before(self) -> None:
        rig = holding(True)
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.job().result == "ok"
        assert rig.new.unit_obj.asked == ["lane5"]

    def test_another_failure_says_to_clear_the_lane_first(self) -> None:
        rig = holding(False)
        rig.swap._finish_fail(rig.job(), "too cold", gcmd=GCMD)
        assert rig.afc.error.lane_failures == [
            ("lane5", f"parked swap finish failed: too cold\n{LOST}", True)]

    def test_another_failure_with_the_record_held_is_as_before(self) -> None:
        rig = holding(True)
        rig.swap._finish_fail(rig.job(), "too cold", gcmd=GCMD)
        assert rig.afc.error.lane_failures == [
            ("lane5", "parked swap finish failed: too cold\nlane5 is not set as loaded in "
                      "extruder2, its filament may be at the toolhead sensor. Once the issue is "
                      "resolved the tool change for lane5 loads it.", True)]


def stopped_with_the_record_lost(holds: bool = False) -> SwapRig:
    """
    :param holds: whether lane5's unit still holds the record of its feed
    :return SwapRig: a rig whose job was cancelled after its feed, the cancel kept for the
        finish, lane5's unit saying whether it holds the record
    """
    rig = holding(holds)
    job = rig.job()
    job.phase = "cancelled"
    job.result = "cancelled"
    job.error = "cancelled by AFC_PARKED_SWAP_CANCEL"
    job.report_at_finish = True
    return rig


class TestReportJobFailureRecordLost:
    def test_at_the_finish_it_is_afcs_lane_error(self) -> None:
        rig = stopped_with_the_record_lost()
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.afc.error.lane_failures == [
            ("lane5", "parked swap cancelled in the background: cancelled by "
                      f"AFC_PARKED_SWAP_CANCEL\n{LOST}", True)]
        assert rig.afc.afc_stats.load_errors == [rig.afc]
        assert rig.logger.messages == []

    def test_in_a_pick_it_is_logged(self) -> None:
        rig = stopped_with_the_record_lost()
        rig.swap._report_job_failure(rig.job(), False, gcmd=GCMD)
        assert rig.afc.error.lane_failures == []
        assert rig.logger.messages == [
            ("error", "Parked swap on extruder2: parked swap cancelled in the background: "
                      f"cancelled by AFC_PARKED_SWAP_CANCEL\n{LOST}\nThe tool change under way "
                      "goes on from this state.")]

    def test_after_a_cancelled_print_it_is_only_logged(self) -> None:
        rig = stopped_with_the_record_lost()
        rig.job().print_cancelled = True
        rig.swap._report_job_failure(rig.job(), True, gcmd=GCMD)
        assert rig.afc.error.lane_failures == []
        assert rig.afc.afc_stats.load_errors == []
        assert rig.logger.messages == [
            ("info", "Parked swap on extruder2: parked swap cancelled in the background: "
                     f"cancelled by AFC_PARKED_SWAP_CANCEL\n{LOST}")]

    def test_with_the_record_held_no_lane_was_left_half_way(self) -> None:
        rig = stopped_with_the_record_lost(True)
        rig.swap._report_job_failure(rig.job(), True, gcmd=GCMD)
        assert rig.afc.error.lane_failures == []
        assert rig.logger.messages == [
            ("info", "CHANGE_TOOL_PARKED_FINISH: the parked swap on extruder2 cancelled "
                     "(cancelled by AFC_PARKED_SWAP_CANCEL) and left no lane half way, the "
                     "tool change does the swap")]


LOST_LOG = ("error", f"Parked swap on extruder2: {LOST}")
PICKED_CLOSED = closed_log("extruder2 was picked up without CHANGE_TOOL_PARKED_FINISH")
OTHER_LANE_CLOSED = closed_log("the job prepared lane5 but the finish was asked for lane4")
OTHER_LANE_SWAP = ("info", "CHANGE_TOOL_PARKED_FINISH: no parked swap to finish for lane4, the "
                           "tool change does the swap")


class TestCloseWithoutFinishRecordLost:
    def test_a_pick_with_no_finish_says_where_the_lane_is(self) -> None:
        rig = holding(False)
        rig.pick(rig.extruder)
        assert rig.job().result == "cancelled"
        assert rig.logger.messages == [PICKED_CLOSED, LOST_LOG]
        assert rig.afc.error.lane_failures == []

    def test_a_pick_with_the_record_held_closes_as_before(self) -> None:
        rig = holding(True)
        rig.pick(rig.extruder)
        assert rig.logger.messages == [PICKED_CLOSED]

    def test_a_pick_on_a_unit_without_the_method_closes_as_before(self) -> None:
        rig = ready()
        rig.pick(rig.extruder)
        assert rig.logger.messages == [PICKED_CLOSED]

    def test_a_finish_for_another_lane_says_where_the_lane_is(self) -> None:
        rig = holding(False)
        rig.swap.finish(rig.old, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.job().result == "cancelled"
        assert rig.logger.messages == [OTHER_LANE_CLOSED, LOST_LOG]
        assert rig.afc.error.lane_failures == []

    def test_a_finish_for_another_lane_with_the_record_held(self) -> None:
        rig = holding(True)
        rig.swap.finish(rig.old, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages == [OTHER_LANE_CLOSED, OTHER_LANE_SWAP]

    def test_a_finish_for_another_lane_on_a_unit_without_the_method(self) -> None:
        rig = ready()
        rig.swap.finish(rig.old, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages == [OTHER_LANE_CLOSED, OTHER_LANE_SWAP]

    @pytest.mark.parametrize("holds", [False, True])
    def test_the_close_returns_whether_it_said_so(self, holds: bool) -> None:
        rig = holding(holds)
        assert rig.swap._close_without_finish(rig.job(), "closed", True, gcmd=GCMD) is not holds


# A ready job whose head was used without its finish (review finding 5)

STALE_CLOSED = closed_log("extruder2 was used without CHANGE_TOOL_PARKED_FINISH")
STALE_SWAP = ("info", "CHANGE_TOOL_PARKED_FINISH: no parked swap to finish for lane5, the tool "
                      "change does the swap")


def on_the_shuttle(rig: SwapRig) -> None:
    """
    Put extruder2 on the shuttle without the activate event, as a pick the module did not
    see.

    :param rig: the rig
    """
    rig.extruder.park_detector_obj.state = "ACTIVATE"


class TestCloseStale:
    def test_a_lane_past_its_hub_is_pulled_back_in_the_command(self) -> None:
        rig = occupied()
        on_the_shuttle(rig)
        assert rig.swap._active_job("extruder2", gcmd=GCMD) is None
        assert rig.events == UNSTAGE_EVENTS + [LED_EVENT]
        assert rig.logger.messages == [
            closed_log("extruder2 was used without CHANGE_TOOL_PARKED_FINISH" + PULLED_BACK)]
        assert rig.hub.state is False

    def test_the_finish_then_leaves_the_swap_to_the_tool_change(self) -> None:
        rig = occupied()
        on_the_shuttle(rig)
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages == [
            closed_log("extruder2 was used without CHANGE_TOOL_PARKED_FINISH" + PULLED_BACK),
            STALE_SWAP]

    def test_a_pull_back_that_fails_is_said_and_the_finish_says_no_more(self) -> None:
        rig = occupied()
        rig.unit.pull_back_script = None
        rig.unit.pull_back_result = (False, "jam")
        on_the_shuttle(rig)
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.job().error == "lane5 could not be pulled back: jam"
        assert rig.logger.messages == [
            ("error", "Parked swap on extruder2: lane5 could not be pulled back: jam. Its "
                      "filament is past the hub, so a tool change through that hub stops with "
                      "AFC's hub error until it is pulled back.")]

    def test_a_unit_that_lost_the_record_is_said(self) -> None:
        rig = holding(False)
        on_the_shuttle(rig)
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages == [STALE_CLOSED, LOST_LOG]

    def test_the_jobs_own_lane_loaded_since_leaves_nothing_to_clear(self) -> None:
        rig = occupied()
        rig.new.tool_loaded = True
        rig.extruder.lane_loaded = "lane5"
        assert rig.swap._close_stale(rig.job(), gcmd=GCMD) is False
        assert "unit.pull_back" not in rig.names()
        assert rig.logger.messages == [STALE_CLOSED]

    def test_another_lane_loaded_since_leaves_the_lane_past_its_hub_where_it_is(self) -> None:
        rig = occupied()
        rig.job().gear_fed = 4.0
        rig.extruder.lane_loaded = "lane4"
        assert rig.swap._close_stale(rig.job(), gcmd=GCMD) is True
        assert "unit.pull_back" not in rig.names()
        assert rig.logger.messages == [
            STALE_CLOSED,
            ("error", "Parked swap on extruder2: lane4 is loaded in extruder2, so lane5 is left "
                      f"where it is. {PAST_HUB_GEARS} To clear it, retract it out of the gears "
                      f"with the extruder first, then {CLEAR_DEFAULT}.")]

    def test_another_lane_loaded_since_with_the_record_lost(self) -> None:
        rig = holding(False)
        rig.extruder.lane_loaded = "lane4"
        assert rig.swap._close_stale(rig.job(), gcmd=GCMD) is True
        assert rig.logger.messages == [
            STALE_CLOSED,
            ("error", "Parked swap on extruder2: lane4 is loaded in extruder2, so lane5 is left "
                      f"where it is. {LOST}")]

    def test_another_lane_loaded_since_with_nothing_left_to_clear(self) -> None:
        rig = ready()
        rig.extruder.lane_loaded = "lane4"
        rig.swap.finish(rig.new, 0.0, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages == [STALE_CLOSED, STALE_SWAP]


class TestBmcuDockedHeadHeld:
    def test_the_docked_heads_extruder_stepper_is_held_through_the_tip_form(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.clear()
        stepper = rig.extruder.toolhead_extruder.stepper
        seen: List[bool] = []
        rig.reactor.on_pause = lambda: seen.append("set_trapq" in vars(stepper))
        rig.reactor.run_callbacks()
        assert seen[0] is True
        assert rig.job().phase == "ready"
        assert "set_trapq" not in vars(stepper)

    def test_a_foreign_move_of_it_stops_the_job(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = docked_rig(monkeypatch)
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.clear()
        stepper = rig.extruder.toolhead_extruder.stepper
        done: List[int] = []

        def sync() -> None:
            # SYNC_EXTRUDER_MOTION, or FORCE_MOVE of the docked head (extruder.py:324)
            if not done:
                done.append(1)
                previous = stepper.set_trapq("other_trapq")
                stepper.set_trapq(previous)

        rig.reactor.on_pause = sync
        rig.reactor.run_callbacks()
        cause = "a move of extruder2 while the parked swap held it"
        assert (rig.job().phase, rig.job().error) == ("failed", cause)
        assert rig.logger.messages[:2] == [
            ("info", f"Parked swap on extruder2: {cause}. It goes on once the job's moves of "
                     "extruder2 have ended."),
            failed_log(cause)]
        assert "set_trapq" not in vars(stepper)


class TestHubLoadRefusedForAHeldBmcuLane:
    def test_hub_load_of_the_jobs_unit_is_refused_another_units_passes(self) -> None:
        rig = make_swap()
        other = FakeLane(rig.events, "lane9", FakeUnit(rig.events, "Other_1", "Plain"),
                         rig.extruder, None)
        rig.afc.lanes["lane9"] = other
        calls: List[str] = []
        for lane in ("lane5", "lane9"):
            rig.gcode.register_mux_command("HUB_LOAD", "LANE", lane,
                                           lambda gcmd, lane=lane: calls.append(lane))
        table = rig.gcode.mux_commands["HUB_LOAD"][1]
        originals = dict(table)

        def pull_back(lane: Any, extruder: Any, should_stop: Any) -> Tuple[bool, str]:
            table["lane5"](FakeGcmd(LANE="lane5"))
            table["lane9"](FakeGcmd(LANE="lane9"))
            return True, ""

        rig.unit.pull_back_script = pull_back
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        rig.reactor.run_callbacks()
        assert calls == ["lane9"]
        assert rig.afc.error.afc_errors == [
            ("HUB_LOAD for lane5 is refused: the parked swap on extruder2 is pulling lane4 "
             "back in the background. Wait for it to end (AFC_PARKED_SWAP_STATUS), or stop it "
             "with AFC_PARKED_SWAP_CANCEL, then run HUB_LOAD again.", False)]
        assert table == originals


class TestReleaseRefusedWhileAfcIsBusy:
    def test_a_prep_of_a_lane_of_the_unit_refuses_the_swap(self) -> None:
        rig = make_swap()
        rig.old.prep_active = True  # type: ignore[attr-defined]
        rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert rig.logger.messages[0] == refused("AFC's prep of lane4 is under way")
        assert (rig.job().result, rig.job().error) == ("refused",
                                                       "AFC's prep of lane4 is under way")


class TestOutgoingTemperatureRefusal:
    @staticmethod
    def _rig(temps: Any = None, current_map: Any = "", lane_temp: float = 235.0,
             target: float = 220.0, printing: bool = True) -> SwapRig:
        """
        A swap whose outgoing lane has `current_map`, during a print with `temps`.
        """
        rig = make_swap()
        rig.afc.function.is_printing = lambda: printing  # type: ignore[method-assign]
        rig.afc.print_tool_temperatures = [230] if temps is None else temps
        rig.afc.temp_wait_tolerance = 5.0
        rig.afc._get_default_material_temps = (  # type: ignore[attr-defined]
            lambda lane: (lane_temp, False))
        rig.old.current_map = current_map
        rig.extruder.heater.target_temp = target
        return rig

    @staticmethod
    def refusal(rig: SwapRig) -> str:
        return rig.swap._outgoing_temperature_refusal(rig.extruder,  # type: ignore[arg-type]
                                                      rig.old)  # type: ignore[arg-type]

    def test_a_lane_left_from_an_earlier_print_is_refused_at_the_prints_target(self) -> None:
        rig = self._rig()
        # The rig's own set-up wrote the target; the check itself must write nothing more.
        writes = (list(rig.heater_writes()), list(rig.extruder.heater.writes),
                  list(rig.heaters.calls))
        assert self.refusal(rig) == (
            "lane4 is not a lane of this print and extruder2 has a target of 220C, not the "
            "235C of lane4. The parked swap sets no temperature.")
        assert (list(rig.heater_writes()), list(rig.extruder.heater.writes),
                list(rig.heaters.calls)) == writes
        assert rig.extruder.heater.target_temp == 220.0

    def test_a_target_within_tolerance_of_the_lanes_temperature_is_accepted(self) -> None:
        assert self.refusal(self._rig(lane_temp=225.0)) == ""
        assert self.refusal(self._rig(lane_temp=215.0)) == ""

    def test_a_target_just_outside_the_tolerance_is_refused(self) -> None:
        assert self.refusal(self._rig(lane_temp=225.5)) != ""
        assert self.refusal(self._rig(lane_temp=214.5)) != ""

    def test_a_lane_the_print_has_a_temperature_for_is_accepted(self) -> None:
        assert self.refusal(self._rig(temps=[230, 260], current_map="T1")) == ""

    def test_outside_a_print_nothing_is_refused(self) -> None:
        assert self.refusal(self._rig(printing=False)) == ""

    def test_a_print_without_temperatures_refuses_nothing(self) -> None:
        rig = self._rig()
        rig.afc.print_tool_temperatures = []
        assert self.refusal(rig) == ""

    @pytest.mark.parametrize("temps, current_map", [
        ([230], "T3"),              # no entry for the tool
        ([None, 230], "T0"),        # an entry without a temperature
        ([230], "T-1"),             # a negative tool number
        ([230], "custom"),          # no tool number at all
        ({230}, "T0"),              # temperatures that cannot be indexed
    ])
    def test_every_way_the_print_can_lack_a_temperature_is_refused(
            self, temps: Any, current_map: str) -> None:
        assert self.refusal(self._rig(temps=temps, current_map=current_map)).startswith(
            "lane4 is not a lane of this print")

    def test_a_map_that_cannot_be_read_counts_as_no_temperature(self) -> None:
        class _Raises:
            def __str__(self) -> str:
                raise AttributeError("boom")
        assert self.refusal(self._rig(current_map=_Raises())) != ""

    def test_the_release_is_refused_for_it(self) -> None:
        rig = self._rig()
        reason, key = rig.swap._release_refusal(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
        assert key == "extruder2"
        assert reason.startswith("lane4 is not a lane of this print")
