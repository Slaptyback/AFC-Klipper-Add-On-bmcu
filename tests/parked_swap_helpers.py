"""
Typed test fakes and a real-construction builder for the parked swap tests.

Every fake declares its attribute set explicitly, so a typo'd or missing attribute fails
the test instead of returning a truthy MagicMock. Everything the module can do to the
printer lands in one ordered event list on the rig (`rig.events`): G-code scripts, AFC
calls, lane and unit calls, heater writes. The tests assert on that list, so an extra or
out of order action is seen.

The background job runs on StepReactor: `register_callback` only queues the greenlet,
and the test steps it with `run_callbacks()` or lets a scripted `pause` hook run it while
the finish waits.
"""

from __future__ import annotations

import contextlib
import sys
import types
from typing import Any, Callable, Dict, Iterator, List, Optional, Tuple

import greenlet

from extras.AFC_lane import AFCLaneState
from extras.AFC_parked_swap import AFCParkedSwap
from tests.conftest import MockConfig, MockLogger, MockPrinter

Event = Tuple[Any, ...]


class StepReactor:
    """Reactor whose callbacks and pauses the test steps by hand."""

    def __init__(self, events: List[Event]) -> None:
        """
        :param events: the rig's event list
        """
        self.events = events
        self.now = 100.0
        self.callbacks: List[Callable[[float], Any]] = []
        self.pauses: List[float] = []
        # Called on every pause, after the clock moved
        self.on_pause: Optional[Callable[[], None]] = None

    def monotonic(self) -> float:
        """
        :return float: the clock
        """
        return self.now

    def pause(self, waketime: float) -> float:
        """
        Move the clock to the wake time and run the pause hook.

        :param waketime: when to wake
        :return float: the clock
        """
        self.pauses.append(round(waketime - self.now, 6))
        self.now = max(self.now, waketime)
        if self.on_pause is not None:
            self.on_pause()
        return self.now

    def register_callback(self, callback: Callable[[float], Any],
                          waketime: Optional[float] = None) -> None:
        """
        Queue a greenlet, it runs when the test steps it.

        :param callback: the greenlet body
        :param waketime: unused
        """
        self.events.append(("register_callback",))
        self.callbacks.append(callback)

    def run_callbacks(self) -> None:
        """
        Run every queued greenlet to its end.
        """
        while self.callbacks:
            self.callbacks.pop(0)(self.now)


class GreenReactor(StepReactor):
    """
    A reactor whose greenlets run side by side, as Klipper's do (reactor.py:208-215): each
    callback is a greenlet, and a pause in one lets the others run, the earliest wake time
    first. A pause outside `run_callbacks` behaves as StepReactor's.
    """

    def __init__(self, events: List[Event]) -> None:
        """
        :param events: the rig's event list
        """
        super().__init__(events)
        # (wake time, order, greenlet) of every greenlet waiting to run
        self.waiting: List[Tuple[float, int, Any]] = []
        self.order = 0
        self.main: Any = None

    def _wake(self, waketime: float, glet: Any) -> None:
        """
        :param waketime: when it runs again
        :param glet: the greenlet
        """
        self.order += 1
        self.waiting.append((waketime, self.order, glet))

    def register_callback(self, callback: Callable[[float], Any],
                          waketime: Optional[float] = None) -> None:
        """
        Start a greenlet; it runs once `run_callbacks` gets to it.

        :param callback: the greenlet body
        :param waketime: unused
        """
        self.events.append(("register_callback",))
        self._wake(self.now, greenlet.greenlet(lambda: callback(self.now)))

    def pause(self, waketime: float) -> float:
        """
        Let the other greenlets run until the wake time.

        :param waketime: when to wake
        :return float: the clock
        """
        current = greenlet.getcurrent()
        if (self.main is None
            or current is self.main):
            return super().pause(waketime)
        self.pauses.append(round(waketime - self.now, 6))
        self._wake(waketime, current)
        self.main.switch()
        return self.now

    def run_callbacks(self) -> None:
        """
        Run every greenlet, the earliest wake time first, until none is left.
        """
        self.main = greenlet.getcurrent()
        try:
            while self.waiting:
                self.waiting.sort(key=lambda entry: (entry[0], entry[1]))
                waketime, _, glet = self.waiting.pop(0)
                self.now = max(self.now, waketime)
                glet.switch()
        finally:
            self.main = None


class ScriptGcode:
    """Gcode dispatch that records every script the module runs."""

    def __init__(self, events: List[Event]) -> None:
        """
        :param events: the rig's event list
        """
        self.events = events
        self.scripts: List[str] = []
        self.commands: Dict[str, Callable[..., Any]] = {}
        self.descriptions: Dict[str, Optional[str]] = {}
        # script -> exception to raise, or a callable to run when the script is seen
        self.raises: Dict[str, BaseException] = {}
        self.hooks: Dict[str, Callable[[], None]] = {}
        # Klipper's registry as gcode.py keeps it: a mux command's key and handlers by
        # value, and the handlers of plain commands once ready
        self.mux_commands: Dict[str, Tuple[str, Dict[Any, Any]]] = {}
        self.ready_gcode_handlers: Dict[str, Any] = {}

    def register_command(self, name: str, func: Callable[..., Any],
                         desc: Optional[str] = None) -> None:
        """
        :param name: command name
        :param func: handler
        :param desc: help text
        """
        self.commands[name] = func
        self.descriptions[name] = desc

    def register_mux_command(self, name: str, key: str, value: str,
                             func: Callable[..., Any]) -> None:
        """
        As gcode.register_mux_command, for AFC's commands in the tests: the handler kept by
        the key's value.

        :param name: command name
        :param key: the parameter the handlers are chosen by
        :param value: its value
        :param func: handler
        """
        self.mux_commands.setdefault(name, (key, {}))[1][value] = func

    def _get_extended_params(self, gcmd: Any) -> Any:
        """
        :param gcmd: a command whose parameters the fake already holds by name
        :return Any: the same command
        """
        return gcmd

    def run_script_from_command(self, script: str) -> None:
        """
        :param script: the G-code
        """
        self.scripts.append(script)
        self.events.append(("gcode", script))
        if script in self.raises:
            raise self.raises[script]
        if script in self.hooks:
            self.hooks[script]()


class FakeGcmd:
    """Gcode command stand-in: params plus the responses it got."""

    def __init__(self, **params: Any) -> None:
        """
        :param params: the command's parameters, as the strings Klipper would hand over
        """
        self._params = params
        self.responses: List[str] = []

    def get(self, name: str, default: Any = None) -> Any:
        """
        :return Any: the parameter
        """
        return self._params.get(name, default)

    def respond_info(self, msg: str) -> None:
        """
        :param msg: the response
        """
        self.responses.append(msg)


# The command context the tests pass where the module only hands it on
GCMD = FakeGcmd()


class FakeHeater:
    """Heater that records every write to its target."""

    def __init__(self, events: List[Event], temp: float = 220.0, target: float = 220.0) -> None:
        """
        :param events: the rig's event list
        :param temp: current temperature
        :param target: the target the print has set
        """
        self.events = events
        self.temp = temp
        self._target = target
        self.can_extrude = True
        self.min_extrude_temp = 170.0
        self.writes: List[Tuple[str, float]] = []
        # (temp, target, can_extrude) readings handed out before the fixed values
        self.readings: List[Tuple[float, float, bool]] = []
        self.reads = 0

    @property
    def target_temp(self) -> float:
        """
        :return float: the target
        """
        return self._target

    @target_temp.setter
    def target_temp(self, value: float) -> None:
        self.writes.append(("target_temp", value))
        self.events.append(("heater_write", "target_temp", value))
        self._target = value

    def set_temp(self, degrees: float) -> None:
        """
        :param degrees: new target
        """
        self.writes.append(("set_temp", degrees))
        self.events.append(("heater_write", "set_temp", degrees))
        self._target = degrees

    def alter_target(self, degrees: float) -> None:
        """
        :param degrees: new target
        """
        self.writes.append(("alter_target", degrees))
        self.events.append(("heater_write", "alter_target", degrees))
        self._target = degrees

    def get_temp(self, eventtime: float) -> Tuple[float, float]:
        """
        :param eventtime: unused
        :return tuple: temperature and target
        """
        self.reads += 1
        if self.readings:
            self.temp, self._target, self.can_extrude = self.readings.pop(0)
        return self.temp, self._target


class FakeHeaters:
    """Klipper's `heaters` object: records set_temperature."""

    def __init__(self, events: List[Event]) -> None:
        """
        :param events: the rig's event list
        """
        self.events = events
        self.calls: List[Tuple[Any, ...]] = []

    def set_temperature(self, heater: Any, temp: float, wait: bool = False) -> None:
        """
        :param heater: the heater
        :param temp: target
        :param wait: whether to wait
        """
        self.calls.append((heater, temp, wait))
        self.events.append(("heater_write", "set_temperature", temp))


class FakeParkDetector:
    """The U1's park detector."""

    def __init__(self, state: str = "ACTIVATE") -> None:
        """
        :param state: ACTIVATE (on the shuttle), PARKED or UNKNOWN
        """
        self.state = state
        # States handed out, one per read, before the fixed one
        self.states: List[Any] = []
        self.reads = 0

    def get_park_detector_status(self) -> Any:
        """
        :return dict: the detector's status
        """
        self.reads += 1
        if self.states:
            value = self.states.pop(0)
            if not isinstance(value, str):
                return value
            self.state = value
        return {"state": self.state}


class Counter:
    """An AFC stats counter."""

    def __init__(self) -> None:
        """
        Start at zero.
        """
        self.count = 0

    def increase_count(self) -> None:
        """
        Add one.
        """
        self.count += 1


class FakeExtruderStats:
    """AFCExtruderStats stand-in."""

    def __init__(self) -> None:
        """
        All counters at zero.
        """
        self.tc_tool_unload = Counter()
        self.tc_tool_load = Counter()
        self.toolcount_change = 0

    def increase_toolcount_change(self) -> None:
        """
        Add one tool change.
        """
        self.toolcount_change += 1


class FakeExtruder:
    """AFC_extruder stand-in with the attributes the parked swap reads."""

    def __init__(self, events: List[Event], name: str = "extruder2",
                 th_extruder_name: Optional[str] = None) -> None:
        """
        :param events: the rig's event list
        :param name: AFC extruder name
        :param th_extruder_name: Klipper extruder name, the AFC name when None
        """
        self.name = name
        self.th_extruder_name = th_extruder_name if th_extruder_name is not None else name
        self.lane_loaded: Optional[str] = None
        self.park_detector_obj: Any = FakeParkDetector()
        self.heater = FakeHeater(events)
        self.tool_stn = 50.0
        self.tool_stn_unload = 60.0
        self.tool_load_speed = 25.0
        self.tool_unload_speed = 26.0
        self.tool_start: Optional[str] = None
        self.tool_end: Optional[str] = None
        self.tool_end_state = False
        self.tool_end_states: List[bool] = []
        self.has_toolhead_sensor = True
        self.status: Any = None
        self.estats = FakeExtruderStats()
        # The Klipper extruder, set by add_mover when a test drives its stepper
        self.toolhead_extruder: Any = None

    def get_heater(self) -> FakeHeater:
        """
        :return FakeHeater: the extruder's heater
        """
        return self.heater

    def on_shuttle(self) -> bool:
        """
        As AFCExtruder.on_shuttle for a U1 head: the park detector reads ACTIVATE.

        :return bool: True when the head is picked up
        """
        return bool(self.park_detector_obj.get_park_detector_status().get("state") == "ACTIVATE")


class FakeHub:
    """AFC_hub stand-in."""

    def __init__(self, name: str = "hub", state: bool = False) -> None:
        """
        :param name: hub name
        :param state: the hub sensor
        """
        self.name = name
        self.state = state


class FakeUnit:
    """A unit with no parked swap methods: only AFC's LED hooks."""

    def __init__(self, events: List[Event], name: str, unit_type: str) -> None:
        """
        :param events: the rig's event list
        :param name: unit name
        :param unit_type: the unit's type string
        """
        self.events = events
        self.name = name
        self.type = unit_type
        # Set to a gcode dispatch to make every LED hook run a script, as a unit with LED
        # effects configured does
        self.led_gcode: Any = None

    def _led(self, hook: str, lane: Any) -> None:
        """
        :param hook: hook name
        :param lane: the lane
        """
        self.events.append((f"unit.{hook}", lane.name))
        if self.led_gcode is not None:
            self.led_gcode.run_script_from_command(f"SET_LED_EFFECT EFFECT={lane.name}_{hook}")

    def lane_tool_unloaded(self, lane: Any, *, gcmd: Any) -> None:
        """
        :param lane: the lane
        """
        self._led("lane_tool_unloaded", lane)

    def lane_unloading(self, lane: Any, *, gcmd: Any) -> None:
        """
        :param lane: the lane
        """
        self._led("lane_unloading", lane)

    def lane_loading(self, lane: Any, *, gcmd: Any) -> None:
        """
        :param lane: the lane
        """
        self._led("lane_loading", lane)

    def lane_tool_loaded(self, lane: Any, *, gcmd: Any) -> None:
        """
        :param lane: the lane
        """
        self._led("lane_tool_loaded", lane)

    def lane_tool_loaded_gears(self, lane: Any, *, gcmd: Any) -> None:
        """
        :param lane: the lane
        """
        self._led("lane_tool_loaded_gears", lane)

    def lane_fault(self, lane: Any, *, gcmd: Any) -> None:
        """
        :param lane: the lane
        """
        self._led("lane_fault", lane)


MoveScript = Callable[[Any, Any, Callable[[], bool]], Tuple[bool, str]]


class TwoMethodUnit(FakeUnit):
    """An able unit with only the two required methods (no pre-tip, no abort)."""

    def __init__(self, events: List[Event], name: str = "Plain_1",
                 unit_type: str = "Plain") -> None:
        """
        :param events: the rig's event list
        :param name: unit name
        :param unit_type: the unit's type string
        """
        super().__init__(events, name, unit_type)
        self.pull_back_script: Optional[MoveScript] = None
        self.feed_script: Optional[MoveScript] = None
        self.pull_back_result: Tuple[bool, str] = (True, "")
        self.feed_result: Tuple[bool, str] = (True, "")
        # should_stop() as read at the start of each move
        self.stop_polls: List[bool] = []

    def parked_swap_pull_back(self, cur_lane: Any, cur_extruder: Any,
                              should_stop: Callable[[], bool]) -> Tuple[bool, str]:
        """
        :param cur_lane: lane to pull back
        :param cur_extruder: its extruder
        :param should_stop: the module's stop poll
        :return tuple: ok and reason
        """
        self.events.append(("unit.pull_back", cur_lane.name, cur_extruder.name))
        if self.pull_back_script is not None:
            return self.pull_back_script(cur_lane, cur_extruder, should_stop)
        self.stop_polls.append(should_stop())
        return self.pull_back_result

    def parked_swap_feed(self, cur_lane: Any, cur_extruder: Any,
                         should_stop: Callable[[], bool]) -> Tuple[bool, str]:
        """
        :param cur_lane: lane to feed
        :param cur_extruder: its extruder
        :param should_stop: the module's stop poll
        :return tuple: ok and reason
        """
        self.events.append(("unit.feed", cur_lane.name, cur_extruder.name))
        if self.feed_script is not None:
            return self.feed_script(cur_lane, cur_extruder, should_stop)
        self.stop_polls.append(should_stop())
        return self.feed_result


class AbleUnit(TwoMethodUnit):
    """An able unit with all four methods, standing for the BMCU."""

    def __init__(self, events: List[Event], name: str = "BMCU_1",
                 unit_type: str = "BMCU") -> None:
        """
        :param events: the rig's event list
        :param name: unit name
        :param unit_type: the unit's type string
        """
        super().__init__(events, name, unit_type)
        self.pre_tip_result: Tuple[bool, str] = (True, "")
        self.engage_result: Tuple[bool, str] = (True, "")
        # (lane, extruder, mm) of every grip the module reported
        self.gripped: List[Tuple[str, str, float]] = []
        self.time_budget = 0.0
        self.abort_raises: Optional[BaseException] = None
        self.aborted: List[str] = []

    def parked_swap_pre_tip(self, cur_lane: Any, cur_extruder: Any) -> Tuple[bool, str]:
        """
        :param cur_lane: lane about to have its tip formed
        :param cur_extruder: its extruder
        :return tuple: ok and reason
        """
        self.events.append(("unit.pre_tip", cur_lane.name, cur_extruder.name))
        return self.pre_tip_result

    def parked_swap_engage(self, cur_lane: Any, cur_extruder: Any) -> Tuple[bool, str]:
        """
        :param cur_lane: prestaged lane to take up
        :param cur_extruder: its extruder
        :return tuple: ok and reason
        """
        self.events.append(("unit.engage", cur_lane.name, cur_extruder.name))
        return self.engage_result

    def parked_swap_time_budget(self) -> float:
        """
        :return float: the unit's worst case seconds for a pull-back plus a feed
        """
        return self.time_budget

    def parked_swap_gripped(self, cur_lane: Any, cur_extruder: Any, fed_mm: float) -> None:
        """
        :param cur_lane: the engaged lane
        :param cur_extruder: extruder whose gears hold it
        :param fed_mm: mm the extruder turned
        """
        self.events.append(("unit.gripped", cur_lane.name, cur_extruder.name, fed_mm))
        self.gripped.append((cur_lane.name, cur_extruder.name, fed_mm))

    def parked_swap_abort(self, cur_lane: Any) -> None:
        """
        :param cur_lane: lane whose motor to stop
        """
        self.events.append(("unit.abort", cur_lane.name))
        self.aborted.append(cur_lane.name)
        if self.abort_raises is not None:
            raise self.abort_raises


class HoldingUnit(AbleUnit):
    """
    An able unit that says whether it still holds the record of a lane a parked swap fed to
    the head (`parked_swap_holds`), as the BMCU's prestage and grip record, which
    AFC_BMCU_STOP and a restart forget.
    """

    def __init__(self, events: List[Event]) -> None:
        """
        :param events: the rig's event list
        """
        super().__init__(events)
        self.holds_record = True
        # Every lane it was asked about
        self.asked: List[str] = []

    def parked_swap_holds(self, cur_lane: Any) -> bool:
        """
        :param cur_lane: the lane fed to the head
        :return bool: True while the unit holds the record of that feed
        """
        self.asked.append(cur_lane.name)
        return self.holds_record


class FakeEspooler:
    """Lane espooler stand-in."""

    def __init__(self, events: List[Event], lane_name: str) -> None:
        """
        :param events: the rig's event list
        :param lane_name: owner lane
        """
        self.events = events
        self.lane_name = lane_name
        self.stats = self

    def do_assist_move(self) -> None:
        """
        Record the assist move.
        """
        self.events.append(("lane.espooler.do_assist_move", self.lane_name))

    def update_database(self) -> None:
        """
        Record the stats write.
        """
        self.events.append(("lane.espooler.stats.update_database", self.lane_name))


class FakeLane:
    """AFCLane stand-in with the explicit state the parked swap touches."""

    def __init__(self, events: List[Event], name: str, unit: Any, extruder: FakeExtruder,
                 hub: Optional[FakeHub]) -> None:
        """
        :param events: the rig's event list
        :param name: lane name
        :param unit: the lane's unit
        :param extruder: the lane's extruder
        :param hub: the lane's hub
        """
        self.events = events
        self.name = name
        self.unit_obj = unit
        self.extruder_obj = extruder
        self.hub_obj = hub
        self.status: Any = AFCLaneState.LOADED
        self.tool_loaded = False
        self.need_purge = False
        self.prep_state = True
        self.load_state = True
        self.direct = False
        self.short_move_dis = 10.0
        self.short_moves: Tuple[float, float] = (25.0, 400.0)
        self.tool_max_unload_attempts: Optional[int] = 2
        self.assisted_unload = True
        self.spool_id = 7
        self.lane_load_count = Counter()
        self.espooler = FakeEspooler(events, name)
        self.sensor = False
        self.sensor_readings: List[bool] = []
        self.trailing = True
        self.trailing_readings: List[bool] = []
        self.custom_load_cmd: Optional[str] = None
        self.custom_unload_cmd: Optional[str] = None
        self._afc_prep_done = True
        # Run when the lane's tool_swap is called: the rig picks the head up
        self.on_tool_swap: Optional[Callable[[], None]] = None

    def is_direct_hub(self) -> bool:
        """
        :return bool: whether the lane loads direct
        """
        return self.direct

    def get_toolhead_pre_sensor_state(self) -> bool:
        """
        :return bool: the next scripted sensor reading, else the fixed one
        """
        if self.sensor_readings:
            self.sensor = self.sensor_readings.pop(0)
        return self.sensor

    def set_tool_unloaded(self, normal_toolchange: bool = False, *, gcmd: Any) -> None:
        """
        As AFCLane.set_tool_unloaded.

        :param normal_toolchange: True inside a foreground change
        """
        self.events.append(("lane.set_tool_unloaded", self.name, normal_toolchange))
        self.tool_loaded = False
        self.extruder_obj.lane_loaded = None
        self.status = AFCLaneState.NONE

    def set_tool_loaded(self, normal_toolchange: bool = False, *, gcmd: Any) -> None:
        """
        As AFCLane.set_tool_loaded.

        :param normal_toolchange: True inside a foreground change
        """
        self.events.append(("lane.set_tool_loaded", self.name, normal_toolchange))
        self.tool_loaded = True
        self.extruder_obj.lane_loaded = self.name
        self.status = AFCLaneState.TOOLED

    def disable_buffer(self) -> None:
        """
        Record the call.
        """
        self.events.append(("lane.disable_buffer", self.name))

    def enable_buffer(self, disable_fault: bool = False) -> None:
        """
        :param disable_fault: forwarded flag
        """
        self.events.append(("lane.enable_buffer", self.name, disable_fault))

    def enable_fault_detection(self) -> None:
        """
        Record the call.
        """
        self.events.append(("lane.enable_fault_detection", self.name))

    def sync_to_extruder(self, update_current: bool = True, *, gcmd: Any) -> None:
        """
        :param update_current: whether the print current is set
        """
        if update_current:
            self.events.append(("lane.sync_to_extruder", self.name))
        else:
            self.events.append(("lane.sync_to_extruder", self.name, False))

    def get_speed_accel(self, mode: Any) -> Tuple[float, float]:
        """
        :param mode: AFC speed mode
        :return tuple: the lane's short move speed and acceleration
        """
        return self.short_moves

    def get_trailing(self) -> bool:
        """
        :return bool: the next scripted reading of the buffer's trailing switch, else the
            fixed one
        """
        if self.trailing_readings:
            self.trailing = self.trailing_readings.pop(0)
        return self.trailing

    def unsync_to_extruder(self, *, gcmd: Any) -> None:
        """
        Record the call.
        """
        self.events.append(("lane.unsync_to_extruder", self.name))

    def select_lane(self, *, gcmd: Any) -> None:
        """
        Record the call.
        """
        self.events.append(("lane.select_lane", self.name))

    def do_enable(self, enable: bool) -> None:
        """
        :param enable: stepper enable
        """
        self.events.append(("lane.do_enable", self.name, enable))

    def move_advanced(self, distance: float, speed_mode: Any, *, gcmd: Any) -> None:
        """
        :param distance: mm
        :param speed_mode: AFC speed mode
        """
        self.events.append(("lane.move_advanced", self.name, distance, speed_mode))

    def get_td1_data_load(self) -> None:
        """
        Record the call.
        """
        self.events.append(("lane.get_td1_data_load", self.name))

    def tool_swap(self, *, gcmd: Any) -> None:
        """
        Record the pick and let the rig pick the head up.
        """
        self.events.append(("lane.tool_swap", self.name))
        if self.on_tool_swap is not None:
            self.on_tool_swap()

    @contextlib.contextmanager
    def assist_move(self, speed: float, rewind: bool, assist_active: bool = True) -> Iterator[None]:
        """
        :param speed: move speed
        :param rewind: True for a rewind
        :param assist_active: whether to assist
        """
        self.events.append(("lane.assist_move.start", self.name, speed, rewind, assist_active))
        try:
            yield
        finally:
            self.events.append(("lane.assist_move.end", self.name))


class FakeFunction:
    """afcFunction stand-in."""

    def __init__(self, events: List[Event], afc: "FakeAFC") -> None:
        """
        :param events: the rig's event list
        :param afc: owner
        """
        self.events = events
        self.afc = afc
        self.printing = True
        self.homed = True
        # Klipper extruder currently on the toolhead object
        self.toolhead_extruder: Optional[str] = None
        # The G-code commands Klipper has, as check_macro_present reads them
        self.commands: List[str] = ["SNAPMAKER_PURGE", "AFC_PARKED_SWAP_PURGE"]
        # The lane loaded in the active head, as get_current_lane_obj reads it
        self.current_lane: Optional[Any] = None

    def get_current_lane_obj(self) -> Optional[Any]:
        """
        :return Any: the lane loaded in the active head, None when it has none
        """
        return self.current_lane

    def get_current_extruder(self) -> Optional[str]:
        """
        As afcFunction.get_current_extruder: the toolhead's extruder, when its head is on
        the shuttle.

        :return str: the active Klipper extruder name, else None
        """
        tool = self.afc.tools.get(self.toolhead_extruder)
        if (tool is not None
            and tool.on_shuttle()):
            return self.toolhead_extruder
        return None

    def in_print(self) -> bool:
        """
        :return bool: whether a print is running
        """
        return self.printing

    def is_printing(self) -> bool:
        """
        :return bool: whether a print is running (afcFunction.is_printing)
        """
        return self.printing

    def check_macro_present(self, macro_name: str) -> bool:
        """
        As afcFunction.check_macro_present: whether Klipper has the command.

        :param macro_name: the command's name
        :return bool: True when present
        """
        return macro_name in self.commands

    def check_homed(self, *, gcmd: Any) -> bool:
        """
        :return bool: whether the printer is homed
        """
        self.events.append(("function.check_homed",))
        return self.homed

    def check_absolute_mode(self, func_name: str = "") -> None:
        """
        :param func_name: caller name
        """
        self.events.append(("function.check_absolute_mode", func_name))

    def log_toolhead_pos(self, move_pre: str = "") -> None:
        """
        :param move_pre: prefix
        """
        self.events.append(("function.log_toolhead_pos", move_pre))

    def handle_activate_extruder(self, eventtime: float, gcmd: Any) -> None:
        """
        Record the call.
        """
        self.events.append(("function.handle_activate_extruder",))


class FakeError:
    """afcError stand-in."""

    def __init__(self, events: List[Event]) -> None:
        """
        :param events: the rig's event list
        """
        self.events = events
        self.afc: Any = None
        self.lane_failures: List[Tuple[str, str, bool]] = []
        self.afc_errors: List[Tuple[str, bool]] = []

    def handle_lane_failure(self, cur_lane: Any, message: str, pause: bool = True,
                            *, gcmd: Any) -> None:
        """
        As afcError.handle_lane_failure: the lane goes to Error.

        :param cur_lane: the lane
        :param message: the failure text
        :param pause: whether the print pauses
        """
        self.events.append(("error.handle_lane_failure", cur_lane.name, pause))
        self.lane_failures.append((cur_lane.name, message, pause))
        cur_lane.status = AFCLaneState.ERROR

    def AFC_error(self, msg: str, pause: bool = True, *, gcmd: Any) -> None:
        """
        As afcError.AFC_error: a pause puts AFC in its error state.

        :param msg: the error text
        :param pause: whether the print pauses
        """
        self.events.append(("error.AFC_error", msg, pause))
        self.afc_errors.append((msg, pause))
        if (pause
            and self.afc is not None):
            self.afc.error_state = True
            self.afc.current_state = "Error"


class FakeTimeStat:
    """An AFC average time stat."""

    def __init__(self) -> None:
        """
        No times yet.
        """
        self.times: List[float] = []

    def average_time(self, value: float) -> None:
        """
        :param value: a time to add
        """
        self.times.append(value)


class FakeStats:
    """AFCStats stand-in."""

    def __init__(self) -> None:
        """
        All counters at zero.
        """
        self.unload_errors: List[Any] = []
        self.load_errors: List[Any] = []
        self.average_tool_load_time = FakeTimeStat()
        self.average_toolchange_time = FakeTimeStat()

    def increase_unload_error_count(self, afc: Any) -> None:
        """
        :param afc: the AFC object
        """
        self.unload_errors.append(afc)

    def increase_load_error_count(self, afc: Any) -> None:
        """
        :param afc: the AFC object
        """
        self.load_errors.append(afc)


class FakeDeltaTime:
    """afcDeltaTime stand-in."""

    LOAD_TIME = 1.5
    TOTAL_TIME = 9.25

    def __init__(self, events: List[Event]) -> None:
        """
        :param events: the rig's event list
        """
        self.events = events

    def set_start_time(self) -> None:
        """
        Record the call.
        """
        self.events.append(("delta.set_start_time",))

    def log_with_time(self, msg: str, debug: bool = True) -> None:
        """
        :param msg: text
        :param debug: unused
        """
        self.events.append(("delta.log_with_time", msg))

    def log_major_delta(self, msg: str, debug: bool = True) -> float:
        """
        :param msg: text
        :param debug: log level flag
        :return float: the delta
        """
        self.events.append(("delta.log_major_delta", msg, debug))
        return self.LOAD_TIME

    def log_total_time(self, msg: str) -> float:
        """
        :param msg: text
        :return float: the total
        """
        self.events.append(("delta.log_total_time", msg))
        return self.TOTAL_TIME


class FakeGcodeMove:
    """gcode_move stand-in."""

    def __init__(self, events: List[Event]) -> None:
        """
        :param events: the rig's event list
        """
        self.events = events
        self.last_position = [100.0, 300.0, 5.0, 0.0]
        self.move_raises: Optional[BaseException] = None

    def move_with_transform(self, newpos: List[float], speed: float) -> None:
        """
        :param newpos: target
        :param speed: mm/s
        """
        self.events.append(("gcode_move.move", list(newpos), speed))
        if self.move_raises is not None:
            raise self.move_raises


class FakeToolhead:
    """Toolhead stand-in."""

    def __init__(self, events: List[Event]) -> None:
        """
        :param events: the rig's event list
        """
        self.events = events
        self.status: Dict[str, Any] = {"max_velocity": 300.0, "max_accel": 8000.0,
                                       "axis_minimum": [0.0, 0.0, 0.0, 0.0]}

    def get_status(self, eventtime: float) -> Dict[str, Any]:
        """
        :param eventtime: unused
        :return dict: the limits
        """
        return self.status

    def wait_moves(self) -> None:
        """
        Record the call.
        """
        self.events.append(("toolhead.wait_moves",))


class FakeSpool:
    """AFCSpool stand-in."""

    def __init__(self, events: List[Event]) -> None:
        """
        :param events: the rig's event list
        """
        self.events = events

    def set_active_spool(self, spool_id: Any) -> None:
        """
        :param spool_id: the spool
        """
        self.events.append(("spool.set_active_spool", spool_id))


class FakeAFC:
    """The afc object, with only what the parked swap uses and every call recorded."""

    FORBIDDEN = ("_check_extruder_temp", "capture_toolhead_temp", "restore_toolhead_temp",
                 "_heat_next_extruder", "_cooldown_last_extruder")

    def __init__(self, events: List[Event], gcode: ScriptGcode) -> None:
        """
        :param events: the rig's event list
        :param gcode: the gcode dispatch
        """
        self.events = events
        self.logger = MockLogger()
        self.gcode = gcode
        self.lanes: Dict[str, Any] = {}
        self.tools: Dict[str, Any] = {}
        self.tool_cmds: Dict[str, str] = {}
        self.snapmaker_printer = True
        # AFC's default on a Snapmaker: outside a print the toolhead stays where a load ended
        self.restore_position_outside_print = False
        self.in_toolchange = False
        self.position_saved = False
        self.can_save_pos = True
        self.error_state = False
        self.current_state: Any = "Idle"
        self.current_loading: Optional[str] = None
        self.next_lane_load: Optional[str] = None
        self.next_lane_load_seen: List[Optional[str]] = []
        self.z_hop = 0.5
        self.temp_wait_tolerance = 5.0
        # Per-tool temperatures of the running print (AFC.py), none outside a print
        self.print_tool_temperatures: List[Any] = []
        self.park = True
        self.park_cmd = "MOVE_TO_DISCARD_FILAMENT_POSITION"
        self.post_load_macro: Optional[str] = None
        self.number_of_toolchanges = 0
        self.current_toolchange = -1
        self.tool_max_load_checks = 2
        self.macro_position_error = ""
        self.bypass_state = False
        self.form_tip = True
        self.form_tip_cmd = "AFC"
        self.tool_cut = False
        # The owner's U1 (deploy/u1-afc/config/AFC.cfg): poop and wipe on, kick off
        self.poop = True
        self.poop_cmd = "SNAPMAKER_PURGE"
        self.kick = False
        self.kick_cmd = "AFC_KICK"
        self.wipe = True
        self.wipe_cmd = "ROUGHLY_CLEAN_NOZZLE_WITH_DISCARD"
        self.last_gcode_position: List[float] = [0.0, 0.0, 0.0, 0.0]
        self.last_toolhead_position: List[float] = [0.0, 0.0, 0.0, 0.0]
        # Toolhead position minus gcode position, as a gcode offset makes it
        self.toolhead_z_offset = 0.0
        self.forbidden_calls: List[str] = []
        self.function = FakeFunction(events, self)
        self.error = FakeError(events)
        self.error.afc = self
        self.afc_stats = FakeStats()
        self.afcDeltaTime = FakeDeltaTime(events)
        self.gcode_move = FakeGcodeMove(events)
        self.toolhead = FakeToolhead(events)
        self.spool = FakeSpool(events)
        # Run inside do_poop_kick_wipe, to stand for a macro that errors
        self.on_poop: Optional[Callable[[], None]] = None
        for name in self.FORBIDDEN:
            setattr(self, name, self._forbidden(name))

    def _forbidden(self, name: str) -> Callable[..., None]:
        """
        :param name: an AFC method the parked swap must never call
        :return callable: a recorder for it
        """
        def call(*args: Any, **kwargs: Any) -> None:
            self.forbidden_calls.append(name)
        return call

    def run_script(self, script: str, gcmd: Any = None) -> None:
        """
        AFC's run_script inside a command: the script goes through the gcode dispatch.

        :param script: gcode script to run
        :param gcmd: unused
        """
        self.gcode.run_script_from_command(script)

    def save_pos(self) -> None:
        """
        As afc.save_pos: saves unless it cannot.
        """
        self.events.append(("afc.save_pos",))
        if (self.can_save_pos
            and not self.position_saved):
            self.position_saved = True
            self.last_gcode_position = list(self.gcode_move.last_position)
            self.last_toolhead_position = list(self.gcode_move.last_position)
            self.last_toolhead_position[2] += self.toolhead_z_offset

    def restore_pos(self, move_z_first: bool = True, move: bool = True) -> None:
        """
        As afc.restore_pos. A restore that leaves the toolhead where it is is recorded
        with False.

        :param move_z_first: as afc.restore_pos
        :param move: False to restore the gcode state only
        """
        self.events.append(("afc.restore_pos",) if move else ("afc.restore_pos", False))
        self.position_saved = False

    def save_vars(self) -> None:
        """
        Record the save together with the state it would write.
        """
        loaded = {tool.name: tool.lane_loaded for tool in self.tools.values()}
        status = {lane.name: getattr(lane.status, "value", lane.status)
                  for lane in self.lanes.values()}
        purge = sorted(lane.name for lane in self.lanes.values() if lane.need_purge)
        self.events.append(("afc.save_vars", loaded, status, purge))

    def _set_display_status(self, variable: str, value: bool, *, gcmd: Any) -> None:
        """
        :param variable: display variable
        :param value: its value
        """
        self.events.append(("afc._set_display_status", variable, value))

    def move_z_pos(self, z_amount: float, string: str = "", wait_moves: bool = False) -> float:
        """
        :param z_amount: target z
        :param string: log text
        :param wait_moves: wait flag
        :return float: the z moved to
        """
        self.events.append(("afc.move_z_pos", z_amount, string, wait_moves))
        return z_amount

    def move_e_pos(self, e_amount: float, speed: float, log_string: str = "",
                   wait_tool: bool = False) -> None:
        """
        :param e_amount: mm
        :param speed: mm/s
        :param log_string: log text
        :param wait_tool: wait flag
        """
        self.events.append(("afc.move_e_pos", e_amount, speed, log_string, wait_tool))

    def do_tool_cut_tip_form(self, cur_lane: Any, cur_extruder: Any, *, gcmd: Any) -> None:
        """
        :param cur_lane: the lane
        :param cur_extruder: its extruder
        """
        self.events.append(("afc.do_tool_cut_tip_form", cur_lane.name, cur_extruder.name))

    def do_poop_kick_wipe(self, cur_lane: Any, cur_extruder: Any, *,
                          purge_length: Optional[float] = None, gcmd: Any) -> None:
        """
        As afc.do_poop_kick_wipe: clears need_purge.

        :param cur_lane: the lane
        :param cur_extruder: its extruder
        :param purge_length: purge length
        """
        self.events.append(("afc.do_poop_kick_wipe", cur_lane.name, cur_extruder.name,
                            purge_length))
        self.next_lane_load_seen.append(self.next_lane_load)
        if self.on_poop is not None:
            self.on_poop()
        cur_lane.need_purge = False

    def get_bypass_state(self) -> bool:
        """
        :return bool: whether the bypass sensor sees filament
        """
        return self.bypass_state

    def verify_macro_positions(self) -> str:
        """
        :return str: the configured macro position error
        """
        return self.macro_position_error


class FakePrintStats:
    """print_stats stand-in."""

    def __init__(self) -> None:
        """
        Start printing.
        """
        self.state = "printing"

    def get_status(self, eventtime: float) -> Dict[str, Any]:
        """
        :param eventtime: unused
        :return dict: the print state
        """
        return {"state": self.state}


class FakeTip:
    """AFC_form_tip stand-in: AFC's defaults (AFC_form_tip.py:33-47) but the cooling tube."""

    def __init__(self, toolchange_temp: float) -> None:
        """
        :param toolchange_temp: the tip forming temperature
        """
        self.toolchange_temp = toolchange_temp
        self.cooling_tube_position = 30.0
        self.cooling_tube_length = 8.0
        self.ramming_volume = 0.0
        self.unloading_speed_start = 80.0
        self.unloading_speed = 18.0
        self.initial_cooling_speed = 10.0
        self.final_cooling_speed = 50.0
        self.cooling_moves = 4
        self.use_skinnydip = False
        self.skinnydip_distance = 4.0
        self.dip_insertion_speed = 4.0
        self.dip_extraction_speed = 4.0
        self.melt_zone_pause = 4.0
        self.cooling_zone_pause = 4.0


class SwapPrinter(MockPrinter):
    """MockPrinter with the shutdown flag the module polls."""

    def __init__(self, afc: FakeAFC, gcode: ScriptGcode, reactor: StepReactor) -> None:
        """
        :param afc: the AFC fake
        :param gcode: the gcode dispatch
        :param reactor: the step reactor
        """
        super().__init__(afc=afc)  # type: ignore[arg-type]
        self._gcode = gcode  # type: ignore[assignment]
        self._reactor = reactor  # type: ignore[assignment]
        self.reactor = reactor  # type: ignore[assignment]
        self.shutdown = False

    def is_shutdown(self) -> bool:
        """
        :return bool: whether the printer is shut down
        """
        return self.shutdown

    def lookup_objects(self, module: Optional[str] = None) -> List[Tuple[str, Any]]:
        """
        As printer.lookup_objects: the objects of a config section prefix.

        :param module: the prefix, every object when None
        :return list: (name, object) pairs
        """
        if module is None:
            return list(self._objects.items())
        prefix = module + " "
        return [(name, obj) for name, obj in self._objects.items() if name.startswith(prefix)]


class SwapConfig(MockConfig):
    """MockConfig that can hand out the `[printer]` section."""

    def __init__(self, printer: SwapPrinter, values: Dict[str, Any]) -> None:
        """
        :param printer: the printer
        :param values: the section's options
        """
        super().__init__(name="AFC_parked_swap", printer=printer, values=values)
        self.printer_values: Dict[str, Any] = {"max_velocity": 500.0, "max_accel": 20000.0}
        self.float_limits: Dict[str, Dict[str, Any]] = {}

    def getfloat(self, option: str, default: Any = None, **kwargs: Any) -> Any:
        """
        Record the limits each option was read with.

        :param option: option name
        :param default: default value
        :return Any: the value
        """
        self.float_limits[option] = kwargs
        if default is None:
            return super().getfloat(option)
        return super().getfloat(option, default)

    def getsection(self, section: str) -> MockConfig:
        """
        :param section: section name, only `printer` is known
        :return MockConfig: the section
        """
        assert section == "printer"
        return MockConfig(name="printer", printer=self._printer, values=self.printer_values)


class SwapRig:
    """Everything make_swap built, for assertions."""

    def __init__(self) -> None:
        """
        Build the printer, AFC, one extruder with two lanes on an able unit.
        """
        self.events: List[Event] = []
        self.reactor = StepReactor(self.events)
        self.gcode = ScriptGcode(self.events)
        self.afc = FakeAFC(self.events, self.gcode)
        self.printer = SwapPrinter(self.afc, self.gcode, self.reactor)
        self.heaters = FakeHeaters(self.events)
        self.print_stats = FakePrintStats()
        self.printer._objects["heaters"] = self.heaters
        self.printer._objects["print_stats"] = self.print_stats
        self.logger: MockLogger = self.afc.logger
        self.extruder = FakeExtruder(self.events, "extruder2")
        self.hub = FakeHub("hub2")
        self.unit: Any = AbleUnit(self.events)
        self.afc.tools["extruder2"] = self.extruder
        self.old = self.add_lane("lane4", "T4")
        self.new = self.add_lane("lane5", "T5")
        # lane4 is in the active head
        self.old.tool_loaded = True
        self.old.status = AFCLaneState.TOOLED
        self.extruder.lane_loaded = "lane4"
        self.afc.function.toolhead_extruder = "extruder2"
        self.gcode.hooks["PARK_EXTRUDER2"] = self.dock
        self.swap: AFCParkedSwap = None  # type: ignore[assignment]
        self.config: Any = None
        # Every MCU stepper a test can move, so clear() can forget their moves
        self.steppers: List[Any] = []

    def add_lane(self, name: str, tool: str, unit: Any = None,
                 extruder: Optional[FakeExtruder] = None,
                 hub: Optional[FakeHub] = None) -> FakeLane:
        """
        :param name: lane name
        :param tool: its T command
        :param unit: its unit, the rig's when None
        :param extruder: its extruder, the rig's when None
        :param hub: its hub, the rig's when None
        :return FakeLane: the new lane
        """
        lane = FakeLane(self.events, name, unit if unit is not None else self.unit,
                        extruder if extruder is not None else self.extruder,
                        hub if hub is not None else self.hub)
        lane.on_tool_swap = lambda: self.pick(lane.extruder_obj)
        self.afc.lanes[name] = lane
        self.afc.tool_cmds[tool] = name
        return lane

    def dock(self) -> None:
        """
        The rig's extruder reads PARKED, as after its dock command.
        """
        self.extruder.park_detector_obj.state = "PARKED"

    def pick(self, extruder: FakeExtruder) -> None:
        """
        Pick a head up as the printer does: its detector reads ACTIVATE, it becomes the
        toolhead's extruder and Klipper sends the activate event.

        :param extruder: the head to pick
        """
        extruder.park_detector_obj.state = "ACTIVATE"
        self.afc.function.toolhead_extruder = extruder.th_extruder_name
        self.printer.send_event("extruder:activate_extruder")

    def job(self, key: str = "extruder2") -> Any:
        """
        :param key: configured extruder name
        :return ParkedSwapJob: the extruder's job record
        """
        return self.swap.jobs[key]

    def scripts(self) -> List[str]:
        """
        :return list: every G-code script run so far
        """
        return list(self.gcode.scripts)

    def names(self) -> List[str]:
        """
        :return list: the name of every recorded event, in order
        """
        return [event[0] for event in self.events]

    def clear(self) -> None:
        """
        Forget the events, scripts and log lines so far.
        """
        del self.events[:]
        del self.gcode.scripts[:]
        del self.logger.messages[:]
        for stepper in self.steppers:
            del stepper.stepped[:]

    def heater_writes(self) -> List[Event]:
        """
        :return list: every write to a heater target, by any route
        """
        return [event for event in self.events if event[0] == "heater_write"]


def make_swap(values: Optional[Dict[str, Any]] = None, rig: Optional[SwapRig] = None) -> SwapRig:
    """
    Build the module through its real __init__ on a rig.

    :param values: `[AFC_parked_swap]` options, `extruders: extruder2` when not given
    :param rig: a rig prepared by the test, a fresh one when None
    :return SwapRig: the rig with `swap` set
    """
    if rig is None:
        rig = SwapRig()
    options: Dict[str, Any] = {"extruders": "extruder2"}
    options.update(values or {})
    rig.config = SwapConfig(rig.printer, options)
    rig.swap = AFCParkedSwap(rig.config)
    return rig


def released(values: Optional[Dict[str, Any]] = None, rig: Optional[SwapRig] = None) -> SwapRig:
    """
    A rig whose release of lane4 for lane5 has run: the head is docked and the job's
    greenlet is queued, not yet run. Events, scripts and log lines are cleared.

    :param values: `[AFC_parked_swap]` options
    :param rig: a rig prepared by the test
    :return SwapRig: the rig
    """
    rig = make_swap(values, rig)
    rig.swap.release(rig.new, gcmd=GCMD)  # type: ignore[arg-type]
    assert rig.job().phase == "pull_back", rig.logger.messages
    rig.clear()
    return rig


def ready(values: Optional[Dict[str, Any]] = None, rig: Optional[SwapRig] = None) -> SwapRig:
    """
    A rig whose background job has run to its end. Events, scripts and log lines are
    cleared.

    :param values: `[AFC_parked_swap]` options
    :param rig: a rig prepared by the test
    :return SwapRig: the rig
    """
    rig = released(values, rig)
    rig.reactor.run_callbacks()
    assert rig.job().phase == "ready", rig.logger.messages
    rig.clear()
    return rig


# Stage 2: a stepper unit (the ViViD) moved without the toolhead

def klipper_calc_move_time(dist: float, speed: float, accel: float) -> Tuple[float, ...]:
    """
    Klipper's force_move.calc_move_time, which conftest replaces with a constant.

    :param dist: mm, negative to reverse
    :param speed: mm/s
    :param accel: mm/s^2
    :return tuple: axis_r, accel_t, cruise_t, cruise_v
    """
    axis_r = 1.0
    if dist < 0.0:
        axis_r = -1.0
        dist = -dist
    if not accel or not dist:
        return axis_r, 0.0, dist / speed, speed
    max_cruise_v2 = dist * accel
    if max_cruise_v2 < speed ** 2:
        speed = max_cruise_v2 ** 0.5
    accel_t = speed / accel
    cruise_t = (dist - accel_t * speed) / speed
    return axis_r, accel_t, cruise_t, speed


class FakeFfiLib:
    """
    chelper's C library: records what is put on each private motion queue, and keeps for
    each stepper kinematics the time its steps were last generated up to, as itersolve does.
    """

    def __init__(self, events: List[Event]) -> None:
        """
        :param events: the rig's event list
        """
        self.events = events
        # (start print time, signed distance) of every move appended
        self.appended: List[Tuple[float, float]] = []
        self.append_args: List[Tuple[Any, ...]] = []
        # The moves waiting on each queue as (start, end, signed distance)
        self.queued: Dict[Any, List[Tuple[float, float, float]]] = {}
        # itersolve's last_flush_time of each kinematics object
        self.flushed: Dict[Any, float] = {}
        self.trapqs = 0
        self.kinematics = 0
        self.trapq_free = "trapq_free"
        self.free = "free"

    def trapq_alloc(self) -> str:
        """
        :return str: a new private queue
        """
        self.trapqs += 1
        return f"private_trapq_{self.trapqs}"

    def cartesian_stepper_alloc(self, axis: bytes) -> str:
        """
        :param axis: the axis letter
        :return str: a new private kinematics
        """
        self.kinematics += 1
        return f"private_sk_{axis.decode()}_{self.kinematics}"

    def trapq_append(self, *args: Any) -> None:
        """
        :param args: trapq, print_time, accel_t, cruise_t, decel_t, three start
            positions, three axis ratios, start_v, cruise_v, accel
        """
        self.append_args.append(args)
        trapq, start, accel_t, cruise_t, decel_t = args[0], args[1], args[2], args[3], args[4]
        axis_r, cruise_v = args[8], args[12]
        distance = axis_r * cruise_v * (accel_t / 2 + cruise_t + decel_t / 2)
        self.appended.append((start, distance))
        self.queued.setdefault(trapq, []).append(
            (start, start + accel_t + cruise_t + decel_t, distance))
        self.events.append(("trapq_append", round(start, 6), round(distance, 6)))

    def trapq_finalize_moves(self, trapq: Any, print_time: float, clear_time: float) -> None:
        """
        Moves that end by `print_time` leave the queue.

        :param trapq: the queue
        :param print_time: finalize time
        :param clear_time: history clear time
        """
        self.queued[trapq] = [move for move in self.queued.get(trapq, [])
                              if move[1] > print_time]
        self.events.append(("trapq_finalize_moves", trapq))

    def generate(self, trapq: Any, kinematics: Any,
                 flush_time: float) -> List[Tuple[float, float, float]]:
        """
        itersolve_generate_steps: the kinematics object's last flush time moves to
        `flush_time`, and every move on the queue that ended by the previous flush time
        is skipped.

        :param trapq: the queue the stepper is on
        :param kinematics: the stepper kinematics the stepper is on
        :param flush_time: print time up to which steps are generated
        :return list: start, end and signed distance of every move steps were generated for
        """
        last = self.flushed.get(kinematics, 0.0)
        self.flushed[kinematics] = flush_time
        return [move for move in self.queued.get(trapq, [])
                if move[1] > last]


class FakeFfiMain:
    """chelper's ffi object."""

    def __init__(self, append_args: int = 14) -> None:
        """
        :param append_args: argument count of trapq_append, 15 on the Snapmaker U1
        """
        self.append_args = append_args

    def gc(self, obj: Any, free: Any) -> Any:
        """
        :return Any: the object itself
        """
        return obj

    def typeof(self, function: Any) -> Any:
        """
        :return Any: a signature with the configured argument count
        """
        class Signature:
            args = [None] * self.append_args
        return Signature()


class FakeEnable:
    """A stepper's enable line (EnableTracking)."""

    def __init__(self, events: List[Event], name: str) -> None:
        """
        :param events: the rig's event list
        :param name: stepper name
        """
        self.events = events
        self.name = name
        self.enabled = True
        self.callbacks: List[Callable[[float, bool], None]] = []
        # Print time of the last change on the pin
        self.line: Optional[float] = None
        # Every change on the pin, as (print time, on)
        self.history: List[Tuple[float, bool]] = []

    def register_state_callback(self, callback: Callable[[float, bool], None]) -> None:
        """
        :param callback: called with the print time and the new state on every change
        """
        self.callbacks.append(callback)

    def is_motor_enabled(self) -> bool:
        """
        :return bool: whether the motor is on
        """
        return self.enabled

    def motor_enable(self, print_time: float) -> None:
        """
        :param print_time: when to switch on
        """
        self._change(print_time)
        self.history.append((print_time, True))
        self.events.append(("motor_enable", self.name, round(print_time, 6)))
        for callback in self.callbacks:
            callback(print_time, True)
        self.enabled = True

    def on_at(self, print_time: float) -> bool:
        """
        :param print_time: a print time
        :return bool: whether the pin had the motor on then, on before any change
        """
        state = True
        for when, on in self.history:
            if when <= print_time:
                state = on
        return state

    def _change(self, print_time: float) -> None:
        """
        A change on the pin. Its commands go out in order of their time (`minclock`,
        mcu.py:394-398): one scheduled before the last change reaches the MCU late, which
        shuts it down. The fake fails the test there instead.

        :param print_time: when the pin changes
        """
        if (self.line is not None
            and print_time < self.line):
            error_str = (f"enable line of {self.name} scheduled for {print_time:.6f}, before "
                         f"its last change at {self.line:.6f}")
            raise AssertionError(error_str)
        self.line = print_time

    def motor_disable(self, print_time: float) -> None:
        """
        As EnableTracking.motor_disable: the host state flips at once, the pin changes at
        `print_time`.

        :param print_time: when to switch off
        """
        if not self.enabled:
            return
        self._change(print_time)
        self.history.append((print_time, False))
        self.events.append(("motor_disable", self.name, round(print_time, 6)))
        for callback in self.callbacks:
            callback(print_time, False)
        self.enabled = False


class FakeStepperEnable:
    """Klipper's stepper_enable object."""

    def __init__(self, events: List[Event]) -> None:
        """
        :param events: the rig's event list
        """
        self.events = events
        self.lines: Dict[str, FakeEnable] = {}

    def lookup_enable(self, name: str) -> FakeEnable:
        """
        :param name: stepper name
        :return FakeEnable: its enable line
        """
        if name not in self.lines:
            self.lines[name] = FakeEnable(self.events, name)
        return self.lines[name]

    def get_status(self, eventtime: float) -> Dict[str, Any]:
        """
        :param eventtime: unused
        :return dict: enable state by stepper name
        """
        return {"steppers": {name: line.enabled for name, line in self.lines.items()}}


class FakeMcuStepper:
    """An MCU stepper whose queue the mover borrows."""

    def __init__(self, events: List[Event], name: str, lib: FakeFfiLib,
                 enable: FakeEnable) -> None:
        """
        :param events: the rig's event list
        :param name: stepper name
        :param lib: the ffi library, to learn the move that was appended
        :param enable: the stepper's enable line
        """
        self.events = events
        self.name = name
        self.lib = lib
        self.enable = enable
        self.trapq: Any = f"{name}_own_trapq"
        self.kinematics: Any = f"{name}_own_sk"
        self.commanded = 12.5
        self.positions: List[Any] = []
        # The signed distance of every move steps were really generated for
        self.stepped: List[float] = []
        # The MCU it is on, its step length and its position in steps as the host knows it
        self.mcu = FakeChip("Vivid_1")
        self.step_dist = 0.01
        self.mcu_pos = 0
        # The endstop a move of this stepper is armed on, which then makes the move
        self.armed_by: Optional[FakeMcuEndstop] = None
        # The last armed move as (start, end, start position, signed distance)
        self.armed_move: Optional[Tuple[float, float, int, float]] = None
        # Called with the signed distance of every move the motor really makes
        self.on_move: Optional[Callable[[float], None]] = None
        # Called after the steps of every move were generated, moved or not
        self.after_move: Optional[Callable[[], None]] = None
        # Raised by generate_steps, to stand for an error inside Klipper
        self.generate_raises: Optional[BaseException] = None

    def get_name(self) -> str:
        """
        :return str: the stepper's name
        """
        return self.name

    def get_commanded_position(self) -> float:
        """
        :return float: the commanded position
        """
        return self.commanded

    def set_stepper_kinematics(self, kinematics: Any) -> Any:
        """
        :param kinematics: new kinematics
        :return Any: the previous one
        """
        previous, self.kinematics = self.kinematics, kinematics
        return previous

    def set_trapq(self, trapq: Any) -> Any:
        """
        :param trapq: new queue
        :return Any: the previous one
        """
        previous, self.trapq = self.trapq, trapq
        return previous

    def get_trapq(self) -> Any:
        """
        :return Any: the queue the stepper is on
        """
        return self.trapq

    def set_position(self, coord: Any) -> None:
        """
        :param coord: new position
        """
        self.positions.append(tuple(coord))

    def generate_steps(self, flush_time: float) -> None:
        """
        Steps are generated for the moves on the queue the stepper is on, as itersolve
        would for the kinematics it is on; the motor makes a move when it is enabled. A
        move armed on an endstop is made by the endstop over time instead, as the MCU
        steps it and stops it on the trip.

        :param flush_time: print time up to which steps are generated
        """
        self.events.append(("generate_steps", self.name, round(flush_time, 6),
                            self.trapq, self.kinematics))
        if self.generate_raises is not None:
            raise self.generate_raises
        for start, end, distance in self.lib.generate(self.trapq, self.kinematics, flush_time):
            self.stepped.append(distance)
            if self.armed_by is not None:
                self.armed_move = (start, end, self.mcu_pos, distance)
                self.armed_by.take_move(self)
            elif (self.enable.enabled
                  and self.on_move is not None):
                self.on_move(distance)
            self.mcu_pos += round(distance / self.step_dist)
        if self.after_move is not None:
            self.after_move()

    def get_mcu(self) -> FakeChip:
        """
        :return FakeChip: the MCU the stepper is on
        """
        return self.mcu

    def get_step_dist(self) -> float:
        """
        :return float: mm per step
        """
        return self.step_dist

    def get_mcu_position(self) -> int:
        """
        :return int: the position in steps as the host knows it
        """
        return self.mcu_pos

    def get_past_mcu_position(self, print_time: float) -> int:
        """
        The position the steps generated for the last armed move put the stepper at, at a
        print time (stepcompress_find_past_position).

        :param print_time: a print time
        :return int: the position in steps
        """
        assert self.armed_move is not None
        start, end, start_pos, distance = self.armed_move
        share = min(max((print_time - start) / (end - start), 0.0), 1.0)
        return start_pos + round(distance * share / self.step_dist)


class FakeChip:
    """An MCU by name, as a stepper and an endstop name the one they are on."""

    def __init__(self, name: str) -> None:
        """
        :param name: the MCU's name
        """
        self.name = name


class FakeCompletion:
    """The reactor completion of an armed endstop: done once the fake MCU has tripped."""

    def __init__(self, endstop: FakeMcuEndstop) -> None:
        """
        :param endstop: the armed endstop
        """
        self.endstop = endstop

    def test(self) -> bool:
        """
        :return bool: whether the switch has tripped by the MCU's time now
        """
        endstop = self.endstop
        endstop.advance(endstop.now())
        return endstop.trip_time is not None

    def wait(self, waketime: float) -> bool:
        """
        :param waketime: when to wake at the latest
        :return bool: whether it has tripped by then
        """
        self.endstop.rig.reactor.pause(waketime)
        return self.test()


class FakeMcuEndstop:
    """
    One of AFC's MCU endstops (mcu.py:288-349) on a switch the rig reads. Armed, it makes
    its stepper's move over print time in 1 mm steps, the motor's enable line read at
    each, and stops it where the switch reaches the armed state, as the MCU does.
    """

    STEP = 1.0

    def __init__(self, rig: Any, name: str, read: Callable[[], bool],
                 mcu: str = "Vivid_1") -> None:
        """
        :param rig: the rig
        :param name: the endstop's name
        :param read: the switch
        :param mcu: the name of the MCU it is on
        """
        self.rig = rig
        self.name = name
        self.read = read
        self.mcu = FakeChip(mcu)
        self.steppers: List[FakeMcuStepper] = []
        self.triggered = True
        self.stepper: Optional[FakeMcuStepper] = None
        # mm made of the armed move so far, and when the switch tripped
        self.made = 0.0
        self.trip_time: Optional[float] = None
        # mm the stepper runs on past the trip before it stops
        self.overshoot = 0.0
        # Raised by home_start or home_wait, for an error of the MCU side
        self.start_raises: Optional[BaseException] = None
        self.wait_raises: Optional[BaseException] = None

    def get_mcu(self) -> FakeChip:
        """
        :return FakeChip: the MCU it is on
        """
        return self.mcu

    def add_stepper(self, stepper: FakeMcuStepper) -> None:
        """
        :param stepper: a stepper it stops
        """
        self.steppers.append(stepper)

    def get_steppers(self) -> List[FakeMcuStepper]:
        """
        :return list: the steppers it stops
        """
        return list(self.steppers)

    def now(self) -> float:
        """
        :return float: the MCU's print time now
        """
        return float(self.rig.afc.toolhead.mcu.estimated_print_time(self.rig.reactor.monotonic()))

    def home_start(self, print_time: float, sample_time: float, sample_count: int,
                   rest_time: float, triggered: bool = True) -> FakeCompletion:
        """
        Arm: the next move of each of its steppers is made by this endstop.

        :param print_time: when sampling starts
        :param sample_time: seconds between the samples of a trip
        :param sample_count: samples of a trip
        :param rest_time: seconds between two looks at the switch
        :param triggered: True to stop on the trip, False on the clear
        :return FakeCompletion: done on the trip
        """
        self.rig.events.append(("endstop.home_start", self.name, round(print_time, 6),
                                sample_time, sample_count, round(rest_time, 9), triggered))
        if self.start_raises is not None:
            raise self.start_raises
        self.triggered = triggered
        self.made = 0.0
        self.trip_time = None
        for stepper in self.steppers:
            stepper.armed_by = self
        return FakeCompletion(self)

    def take_move(self, stepper: FakeMcuStepper) -> None:
        """
        :param stepper: the stepper whose armed move was just generated
        """
        self.stepper = stepper

    def advance(self, until: float) -> None:
        """
        Make the armed move up to a print time, stopping on the trip.

        :param until: print time
        """
        stepper = self.stepper
        if (stepper is None
            or stepper.armed_move is None
            or self.trip_time is not None):
            return
        start, end, _, distance = stepper.armed_move
        total = abs(distance)
        sign = 1.0
        if distance < 0:
            sign = -1.0
        while self.made < total:
            step = min(self.STEP, total - self.made)
            when = start + (end - start) * (self.made + step) / total
            if when > until:
                return
            self.made += step
            if (stepper.enable.on_at(when)
                and stepper.on_move is not None):
                stepper.on_move(sign * step)
            if self.read() == self.triggered:
                self.trip_time = when
                self.made = min(self.made + self.overshoot, total)
                if stepper.on_move is not None:
                    stepper.on_move(sign * self.overshoot)
                return

    def home_wait(self, home_end_time: float) -> float:
        """
        Disarm: the move ends at `home_end_time` unless it tripped, and the stepper's
        position is the one the MCU reached (note_homing_end).

        :param home_end_time: print time the move ends at
        :return float: print time of the trip, 0 when it did not trip
        """
        self.rig.events.append(("endstop.home_wait", self.name, round(home_end_time, 6)))
        stepper = self.stepper
        if stepper is not None:
            assert stepper.armed_move is not None
            self.advance(home_end_time)
            _, _, start_pos, distance = stepper.armed_move
            sign = 1.0
            if distance < 0:
                sign = -1.0
            stepper.mcu_pos = start_pos + round(sign * self.made / stepper.step_dist)
        for each in self.steppers:
            each.armed_by = None
        self.stepper = None
        if self.wait_raises is not None:
            raise self.wait_raises
        if self.trip_time is None:
            return 0.0
        return self.trip_time


def install_mcu_module(monkeypatch: Any) -> None:
    """
    Put klippy's `mcu` module in place with FakeMcuEndstop as its MCU_endstop class.

    :param monkeypatch: pytest's monkeypatch
    """
    module = types.ModuleType("mcu")
    setattr(module, "MCU_endstop", FakeMcuEndstop)
    monkeypatch.setitem(sys.modules, "mcu", module)


class FakeMcu:
    """The main MCU: print time runs 90 s behind the reactor clock."""

    OFFSET = 90.0

    def estimated_print_time(self, eventtime: float) -> float:
        """
        :param eventtime: reactor time
        :return float: print time
        """
        return eventtime - self.OFFSET


class MoverToolhead(FakeToolhead):
    """The toolhead as the mover may read it, with everything it must not call recorded."""

    FORBIDDEN = ("toolhead.flush_step_generation", "toolhead.dwell", "toolhead.wait_moves",
                 "toolhead.get_last_move_time")

    def __init__(self, events: List[Event]) -> None:
        """
        :param events: the rig's event list
        """
        super().__init__(events)
        self.mcu = FakeMcu()
        self.print_time = 0.0
        self.step_gen_time = 0.0
        # The toolhead's own position, X Y Z E, in the print area below the idle line
        self.commanded_pos: List[float] = [100.0, 150.0, 5.0, 300.0]
        self.status["axis_maximum"] = [270.0, 270.0, 270.0, 0.0]

    def note_mcu_movequeue_activity(self, mq_time: float) -> None:
        """
        :param mq_time: print time up to which the MCU has moves
        """
        self.events.append(("toolhead.note_mcu_movequeue_activity", round(mq_time, 6)))

    def flush_step_generation(self) -> None:
        """
        Record the call.
        """
        self.events.append(("toolhead.flush_step_generation",))

    def dwell(self, delay: float) -> None:
        """
        :param delay: seconds
        """
        self.events.append(("toolhead.dwell", delay))

    def get_last_move_time(self) -> float:
        """
        :return float: the print time
        """
        self.events.append(("toolhead.get_last_move_time",))
        return self.print_time

    def get_position(self) -> List[float]:
        """
        :return list: the commanded position, X Y Z E
        """
        return list(self.commanded_pos)

    def get_max_velocity(self) -> Tuple[float, float]:
        """
        :return tuple: max_velocity and max_accel
        """
        return self.status["max_velocity"], self.status["max_accel"]

    def manual_move(self, coord: List[Optional[float]], speed: float) -> None:
        """
        As toolhead.manual_move: a None keeps that axis.

        :param coord: X Y Z E
        :param speed: mm/s
        """
        for index, value in enumerate(coord):
            if value is not None:
                self.commanded_pos[index] = value
        self.events.append(("toolhead.manual_move", [round(value, 6) for value in
                                                     self.commanded_pos], round(speed, 6)))


class FakeAfcStepper:
    """
    An AFC_stepper object: the wrapper around an MCU stepper. As a head's Klipper extruder
    it also carries the U1's park path (extruder.py:520-547) and the extrude only limits
    (extruder.py:463-470).
    """

    def __init__(self, name: str, stepper: FakeMcuStepper) -> None:
        """
        :param name: the AFC_stepper's name
        :param stepper: its MCU stepper
        """
        self.name = name
        self.extruder_stepper = self
        self.stepper = stepper
        self.rev_long_moves_speed_factor = 1.0
        # AFC's endstops of the stepper by name (AFC_stepper.py:709) and its sync state
        self._endstops: Dict[str, Tuple[Any, str]] = {}
        self._synced_to_extruder = False
        # The print time AFC's enable write lands at, the toolhead's after its dwell
        self.write_time: Callable[[], float] = lambda: 0.0
        self.xy_park_position: Optional[List[float]] = [200.0, 300.0]
        self.y_idle_position = 260.0
        self.grab_dir = True
        self.horizontal_move_x = 10.0
        self.retract_x_dist = 1.5
        self.fast_move_speed = 200.0
        self.switch_accel = 5000.0
        self.max_e_velocity = 120.0
        self.max_e_accel = 1500.0
        self.max_e_dist = 100.0

    def do_homing_move(self, movepos: float, speed: float, accel: float, endstop_spec: str,
                       triggered: bool = True, check_trigger: bool = True,
                       assist_active: bool = True) -> Tuple[bool, float]:
        """
        AFC's homing move of this stepper, recorded.

        :param movepos: target position
        :param speed: mm/s
        :param accel: mm/s^2
        :param endstop_spec: the endstop
        :param triggered: home until triggered
        :param check_trigger: whether a missed trigger is an error
        :param assist_active: whether the espooler assists
        :return tuple: homed, distance moved
        """
        self.stepper.events.append(("afc_stepper.do_homing_move", self.name, movepos,
                                    endstop_spec, triggered))
        return True, movepos

    def do_enable(self, enable: bool) -> None:
        """
        AFC's enable write (AFC_stepper.py:270-289): the line changes at the toolhead's
        print time after a dwell (stepper_enable.py:99-110), which `write_time` gives.

        :param enable: on or off
        """
        self.stepper.events.append(("afc_stepper.do_enable", self.name, enable))
        line = self.stepper.enable
        if line.enabled == enable:
            return
        if enable:
            line.motor_enable(self.write_time())
        else:
            line.motor_disable(self.write_time())

    def unsync_to_extruder(self, update_current: bool = True, *, gcmd: Any) -> None:
        """
        AFC's unsync (AFC_stepper.py:319-328): the queue changes only while synced.

        :param update_current: unused
        """
        if self._synced_to_extruder:
            self.stepper.set_trapq(None)
            self._synced_to_extruder = False


class VividHub:
    """The ViViD's virtual hub: occupied while any lane's load switch is triggered."""

    def __init__(self) -> None:
        """
        Lengths short enough to follow by hand.
        """
        self.name = "Vivid_1"
        self.lanes: List[Any] = []
        self.afc_bowden_length = 400.0
        self.afc_unload_bowden_length = 400.0
        self.move_dis = 75.0
        self.hub_clear_move_dis = 65.0
        self.cut = False
        self.forced_state: Optional[bool] = None
        self.switch_pin = "virtual"

    def is_virtual_pin(self) -> bool:
        """
        :return bool: whether the hub is its lanes' load switches (AFC_hub.py:100-108)
        """
        return self.switch_pin == "virtual"

    @property
    def state(self) -> bool:
        """
        :return bool: the hub's virtual switch
        """
        if self.forced_state is not None:
            return self.forced_state
        return any(lane.raw_load_state for lane in self.lanes)


class VividLane(FakeLane):
    """A ViViD lane: the filament's tip is tracked in mm past the lane's load switch."""

    HEAD_AT = 400.0

    def __init__(self, events: List[Event], name: str, unit: Any, extruder: FakeExtruder,
                 hub: VividHub) -> None:
        """
        :param events: the rig's event list
        :param name: lane name
        :param unit: the ViViD unit
        :param extruder: the lane's extruder
        :param hub: the ViViD's hub
        """
        super().__init__(events, name, unit, extruder, hub)  # type: ignore[arg-type]
        # Parked: behind the load switch by the hub's clear distance
        self.tip = -65.0
        self.drive_stepper: Any = unit.drive_stepper_obj
        self.dist_hub = 500.0
        self.homing_delta = 300.0
        self.homing_overshoot = 50.0
        self.load_then_home_var = True
        self.load_undershoot = 20.0
        self.selector_endstop_name: Optional[str] = f"{name}_selector"
        self.selector_cal_dis: Optional[float] = 0.0
        self.short_moves_speed = 50.0
        self.short_moves_accel = 400.0
        self.loaded_to_hub = True
        self.speeds: Dict[Any, Tuple[float, float]] = {}
        self.move_to_results: List[Tuple[bool, float, Any]] = []
        self.move_to_calls: List[Tuple[Any, ...]] = []
        # AFC's own endstops of the lane's switches (AFC_lane.py:585), none until given
        self.endstops: Dict[str, Dict[str, Any]] = {}
        hub.lanes.append(self)

    @property
    def raw_load_state(self) -> bool:
        """
        :return bool: the lane's load switch
        """
        return self.tip > 0.0

    def get_toolhead_pre_sensor_state(self) -> bool:
        """
        :return bool: the head's sensor, reached when the tip is that far up the tube
        """
        return self.tip >= self.HEAD_AT

    def get_toolhead_endstop(self) -> str:
        """
        :return str: the endstop a stock load homes to
        """
        return "buffer"

    def get_speed_accel(self, mode: Any) -> Tuple[float, float]:
        """
        :param mode: AFC speed mode
        :return tuple: speed and accel
        """
        from extras.AFC_lane import SpeedMode
        if mode == SpeedMode.LONG:
            return 120.0, 50.0
        return 50.0, 400.0

    def move_advanced(self, distance: float, speed_mode: Any, *, gcmd: Any) -> None:
        """
        A stock lane move in the foreground: the tip moves with it.

        :param distance: mm
        :param speed_mode: AFC speed mode
        """
        super().move_advanced(distance, speed_mode, gcmd=GCMD)
        self.tip += distance

    def move_to(self, distance: float, speed_mode: Any, endstop: Any = None,
                use_homing: bool = True, *, gcmd: Any) -> Tuple[bool, float, Any]:
        """
        A stock lane move or homing move in the foreground, answered from the script.

        :param distance: mm
        :param speed_mode: AFC speed mode
        :param endstop: endstop homed to
        :param use_homing: whether the move homes
        :return tuple: homed, distance moved, warning
        """
        from extras.AFC_lane import AFCMoveWarning
        self.move_to_calls.append((distance, speed_mode, endstop, use_homing))
        self.events.append(("lane.move_to", self.name, distance, use_homing))
        if self.move_to_results:
            result = self.move_to_results.pop(0)
            self.tip += result[1]
            return result
        self.tip += distance
        return True, abs(distance), AFCMoveWarning.NONE


class VividUnit(FakeUnit):
    """AFC_vivid stand-in: a drive stepper, a selector cam and nothing parked-swap of its own."""

    # Cam position at which each lane's selector switch closes, and for how long
    CAM_WINDOW = 12.0

    def __init__(self, events: List[Event], lib: FakeFfiLib, enables: FakeStepperEnable) -> None:
        """
        :param events: the rig's event list
        :param lib: the ffi library
        :param enables: Klipper's stepper_enable
        """
        super().__init__(events, "Vivid_1", "ViViD")
        self.enables = enables
        self.drive = FakeMcuStepper(events, "AFC_stepper Vivid_1_drive", lib,
                                    enables.lookup_enable("AFC_stepper Vivid_1_drive"))
        self.selector = FakeMcuStepper(events, "AFC_stepper Vivid_1_selector", lib,
                                       enables.lookup_enable("AFC_stepper Vivid_1_selector"))
        self.drive_stepper_obj = FakeAfcStepper("Vivid_1_drive", self.drive)
        self.selector_stepper_obj = FakeAfcStepper("Vivid_1_selector", self.selector)
        self.selector_homing_speed = 150.0
        self.selector_homing_accel = 150.0
        self.max_selector_movement = 800.0
        self.lanes: Dict[str, Any] = {}
        self.cam = 0.0
        self.cam_at: Dict[str, float] = {}
        self.drive.on_move = self._drive_moved
        self.selector.on_move = self._cam_moved
        self.hub_results: List[Any] = []
        self.home_results: List[Any] = []

    def _selected(self) -> Optional[Any]:
        """
        :return VividLane: the lane the cam is on, None between lanes
        """
        for name, position in self.cam_at.items():
            if position <= self.cam % self.max_selector_movement < position + self.CAM_WINDOW:
                return self.lanes[name]
        return None

    def _drive_moved(self, distance: float) -> None:
        """
        The drive turns: the filament of the selected lane moves.

        :param distance: mm
        """
        lane = self._selected()
        if lane is not None:
            lane.tip += distance

    def _cam_moved(self, distance: float) -> None:
        """
        :param distance: how far the cam turned
        """
        self.cam += distance

    def _get_lane_selector_state(self, lane: Any) -> bool:
        """
        :param lane: the lane
        :return bool: whether the cam closes the lane's selector switch
        """
        return self._selected() is lane

    def _get_selector_enabled(self) -> bool:
        """
        :return bool: whether the selector's motor is on
        """
        return self.selector.enable.enabled

    def select_lane(self, lane: Any, *, gcmd: Any) -> None:
        """
        The stock selector homing, in the foreground: the cam ends on the lane.

        :param lane: the lane
        """
        self.cam = self.cam_at[lane.name]
        self.selector.enable.enabled = True

    def move_to_hub(self, lane: Any, dist: float, direction: Any, use_homing: bool = True,
                    speed_mode: Any = None, *, gcmd: Any) -> Tuple[bool, float, Any]:
        """
        The stock move to the hub, answered from the script.

        :return tuple: homed, distance moved, warning
        """
        from extras.AFC_lane import AFCMoveWarning
        self.events.append(("unit.move_to_hub", lane.name, dist, float(direction), use_homing,
                            speed_mode))
        warn = AFCMoveWarning.NONE
        if self.hub_results:
            warn = self.hub_results.pop(0)
        if warn != AFCMoveWarning.ERROR:
            lane.tip += dist * direction
        return True, dist, warn

    def load_then_home(self, lane: Any, distance: float, assist_active: Any,
                       endstop: Any, *, gcmd: Any) -> Tuple[bool, float, Any]:
        """
        The stock load toward the toolhead, answered from the script: each entry is the
        distance really moved and the warning.

        :return tuple: homed, distance moved, warning
        """
        from extras.AFC_lane import AFCMoveWarning
        self.events.append(("unit.load_then_home", lane.name, distance, assist_active, endstop))
        moved, warn = distance, AFCMoveWarning.NONE
        if self.home_results:
            moved, warn = self.home_results.pop(0)
        lane.tip += moved
        return True, moved, warn


def add_mover(rig: Any, monkeypatch: Any, append_args: int = 14) -> None:
    """
    Give a rig the Klipper side of the toolhead-free move: chelper's motion queue, a
    toolhead that records what must not be called, stepper_enable, and a stepper for the
    rig's extruder. To be called before the module is built.

    :param rig: a SwapRig
    :param monkeypatch: pytest's monkeypatch, for chelper and the move time maths
    :param append_args: argument count of trapq_append, 15 on the Snapmaker U1
    """
    import chelper
    import extras.AFC_parked_swap as swap_module
    rig.lib = FakeFfiLib(rig.events)
    rig.ffi = FakeFfiMain(append_args)
    monkeypatch.setattr(chelper, "get_ffi", lambda: (rig.ffi, rig.lib))
    monkeypatch.setattr(swap_module, "calc_move_time", klipper_calc_move_time)
    rig.afc.toolhead = MoverToolhead(rig.events)
    rig.enables = FakeStepperEnable(rig.events)
    rig.printer._objects["toolhead"] = rig.afc.toolhead
    rig.printer._objects["stepper_enable"] = rig.enables
    add_extruder_stepper(rig, rig.extruder)


def add_extruder_stepper(rig: Any, extruder: FakeExtruder) -> FakeMcuStepper:
    """
    Give an extruder its Klipper extruder with an MCU stepper the mover can drive.

    :param rig: a rig add_mover has prepared
    :param extruder: the AFC extruder
    :return FakeMcuStepper: the extruder's stepper
    """
    stepper = FakeMcuStepper(rig.events, extruder.th_extruder_name, rig.lib,
                             rig.enables.lookup_enable(extruder.th_extruder_name))
    extruder.toolhead_extruder = FakeAfcStepper(extruder.th_extruder_name, stepper)
    rig.steppers.append(stepper)
    return stepper


def forbidden_events(rig: Any) -> List[Event]:
    """
    :param rig: a rig
    :return list: every toolhead flush, dwell or wait, every G-code script and every heater
        write recorded so far
    """
    names = MoverToolhead.FORBIDDEN + ("gcode", "heater_write")
    return [event for event in rig.events if event[0] in names]


def stepper_moves(rig: Any, stepper: FakeMcuStepper) -> List[float]:
    """
    :param rig: a rig
    :param stepper: an MCU stepper
    :return list: the signed distance of every move steps were really generated for since
        the rig's records were last cleared
    """
    return [round(distance, 6) for distance in stepper.stepped]


class VividRig(SwapRig):
    """A U1 whose extruder3 is fed by a ViViD with two lanes, lane1 in the head."""

    def __init__(self, monkeypatch: Any, append_args: int = 14) -> None:
        """
        :param monkeypatch: pytest's monkeypatch, for chelper and the move time maths
        :param append_args: argument count of trapq_append, 15 on the Snapmaker U1
        """
        super().__init__()
        add_mover(self, monkeypatch, append_args)
        self.afc.tool_homing_distance = 200.0  # type: ignore[attr-defined]
        self.afc.homing_enabled = True  # type: ignore[attr-defined]
        self.afc.home_to_tool = True  # type: ignore[attr-defined]

        # The rig's BMCU head and lanes make way for the ViViD's
        self.afc.tools.clear()
        self.afc.lanes.clear()
        self.afc.tool_cmds.clear()
        self.extruder = FakeExtruder(self.events, "extruder3")
        self.extruder.tool_start = "buffer"
        add_extruder_stepper(self, self.extruder)
        self.afc.tools["extruder3"] = self.extruder
        self.afc.function.toolhead_extruder = "extruder3"
        self.gcode.hooks["PARK_EXTRUDER3"] = self.dock
        self.vhub = VividHub()
        self.unit = VividUnit(self.events, self.lib, self.enables)
        self.steppers += [self.unit.drive, self.unit.selector]
        self.old = self.add_vivid_lane("lane1", "T1", 0.0)
        self.new = self.add_vivid_lane("lane2", "T2", 100.0)
        # lane1 is in the head, the cam on it; after the release its tip is just short
        # of the head's sensor
        self.old.tool_loaded = True
        self.old.status = AFCLaneState.TOOLED
        self.old.tip = 395.0
        self.extruder.lane_loaded = "lane1"
        # The MCU endstops `add_mcu_endstops` gives the rig, by name
        self.endstops: Dict[str, FakeMcuEndstop] = {}

    def add_vivid_lane(self, name: str, tool: str, cam_at: float) -> VividLane:
        """
        :param name: lane name
        :param tool: its T command
        :param cam_at: cam position of the lane's selector switch
        :return VividLane: the new lane
        """
        lane = VividLane(self.events, name, self.unit, self.extruder, self.vhub)
        lane.on_tool_swap = lambda: self.pick(lane.extruder_obj)
        self.unit.lanes[name] = lane
        self.unit.cam_at[name] = cam_at
        self.afc.lanes[name] = lane
        self.afc.tool_cmds[tool] = name
        return lane

    def forbidden(self) -> List[Event]:
        """
        :return list: every toolhead flush, dwell or wait, every G-code script and every
            heater write recorded so far
        """
        return forbidden_events(self)

    def moves(self, stepper: FakeMcuStepper) -> List[float]:
        """
        :param stepper: one of the unit's steppers
        :return list: the signed distance of every move queued for it, in order
        """
        return stepper_moves(self, stepper)


def add_mcu_endstops(rig: VividRig, monkeypatch: Any) -> None:
    """
    Give a ViViD rig AFC's MCU endstops as the owner's ViViD has them (sensor-stop findings
    4.3): each lane's load switch on Vivid_1_buffer and its selector switch on Vivid_1, the
    head's sensor (the buffer's advance switch, tool_start: buffer) and the buffer's
    trailing switch on Vivid_1_buffer; the drive on Vivid_1 stopped by all but the
    selector switches, which stop the selector (AFC_lane.py:842-864, AFC_stepper.py:701-709).

    :param rig: the rig
    :param monkeypatch: pytest's monkeypatch, for klippy's `mcu` module
    """
    install_mcu_module(monkeypatch)
    drive = rig.unit.drive
    selector = rig.unit.selector
    lanes = list(rig.unit.lanes.values())
    for lane in lanes:
        load = FakeMcuEndstop(rig, f"{lane.name}_load",
                              lambda lane=lane: bool(lane.raw_load_state), "Vivid_1_buffer")
        load.add_stepper(drive)
        cam = FakeMcuEndstop(rig, f"{lane.name}_selector",
                             lambda lane=lane: rig.unit._get_lane_selector_state(lane))
        cam.add_stepper(selector)
        lane.endstops = {"load": {"endstop": load, "endstop_name": f"{lane.name}_load"},
                         "selector": {"endstop": cam, "endstop_name": f"{lane.name}_selector"}}
        rig.endstops[f"{lane.name}_load"] = load
        rig.endstops[f"{lane.name}_selector"] = cam
    advance = FakeMcuEndstop(rig, "buffer_advance",
                             lambda: any(lane.get_toolhead_pre_sensor_state() for lane in lanes),
                             "Vivid_1_buffer")
    advance.add_stepper(drive)
    trailing = FakeMcuEndstop(rig, "buffer_trailing", lambda: rig.old.trailing,
                              "Vivid_1_buffer")
    trailing.add_stepper(drive)
    rig.unit.drive_stepper_obj._endstops = {
        "buffer_advance": (advance, "buffer_advance"),
        "buffer_trailing": (trailing, "buffer_trailing")}
    rig.endstops["buffer_advance"] = advance
    rig.endstops["buffer_trailing"] = trailing


def make_vivid(monkeypatch: Any, values: Optional[Dict[str, Any]] = None,
               append_args: int = 14, green: bool = False) -> VividRig:
    """
    Build the module through its real __init__ on a ViViD rig.

    :param monkeypatch: pytest's monkeypatch
    :param values: `[AFC_parked_swap]` options, `extruders: extruder3` when not given
    :param append_args: argument count of trapq_append
    :param green: give the rig a GreenReactor, whose greenlets run side by side
    :return VividRig: the rig with `swap` set
    """
    rig = VividRig(monkeypatch, append_args)
    if green:
        reactor = GreenReactor(rig.events)
        rig.reactor = reactor
        rig.printer._reactor = reactor  # type: ignore[assignment]
        rig.printer.reactor = reactor  # type: ignore[assignment]
    options: Dict[str, Any] = {"extruders": "extruder3"}
    options.update(values or {})
    make_swap(options, rig)
    return rig


def switch_off_in_move(rig: Any, stepper: FakeMcuStepper, after: float = 0.01,
                       times: int = -1) -> Callable[[], None]:
    """
    A hook for `after_move` that switches a stepper's motor off, as AFC's handler of a
    pick does, for a print time `after` seconds past the start of the move just made.

    :param rig: a rig with the mover's fakes
    :param stepper: the MCU stepper
    :param after: seconds past the move's start; past its length for a switch-off after it
    :param times: how many moves to do it for, -1 for every one
    :return callable: the hook
    """
    left = [times]

    def hook() -> None:
        if left[0] == 0:
            return
        left[0] -= 1
        start = rig.lib.appended[-1][0]
        line = stepper.enable.line
        if line is None:
            line = start
        stepper.enable.motor_disable(max(start + after, line))
    return hook


class DockedTipUnit(AbleUnit):
    """An able unit with the docked pre-tip, standing for the BMCU of stage 5."""

    def __init__(self, events: List[Event], name: str = "BMCU_1",
                 unit_type: str = "BMCU") -> None:
        """
        :param events: the rig's event list
        :param name: unit name
        :param unit_type: the unit's type string
        """
        super().__init__(events, name, unit_type)
        self.pre_tip_docked_result: Tuple[bool, str] = (True, "")

    def parked_swap_pre_tip_docked(self, cur_lane: Any, cur_extruder: Any) -> Tuple[bool, str]:
        """
        :param cur_lane: lane about to have its tip formed docked
        :param cur_extruder: its extruder
        :return tuple: ok and reason
        """
        self.events.append(("unit.pre_tip_docked", cur_lane.name, cur_extruder.name))
        return self.pre_tip_docked_result


def docked_rig(monkeypatch: Any, values: Optional[Dict[str, Any]] = None,
               unit: Any = None) -> SwapRig:
    """
    A rig whose head forms its tip docked: the mover's fakes, an `[AFC_form_tip]` with
    AFC's defaults, both lanes on a unit with the docked pre-tip, and the module built with
    `tip_form: docked` and its start-up check run.

    :param monkeypatch: pytest's monkeypatch
    :param values: more `[AFC_parked_swap]` options
    :param unit: the lanes' unit, a DockedTipUnit when None
    :return SwapRig: the rig with `swap` set, its events cleared
    """
    rig = SwapRig()
    add_mover(rig, monkeypatch)
    rig.unit = unit if unit is not None else DockedTipUnit(rig.events)
    rig.old.unit_obj = rig.unit
    rig.new.unit_obj = rig.unit
    rig.tip = FakeTip(0.0)  # type: ignore[attr-defined]
    rig.printer._objects["AFC_form_tip"] = rig.tip
    options: Dict[str, Any] = {"tip_form": "docked"}
    options.update(values or {})
    make_swap(options, rig)
    rig.swap._handle_ready()
    rig.clear()
    return rig


class FollowerUnit(AbleUnit):
    """An able unit whose lane has a stepper that must turn with the head's gears."""

    def __init__(self, events: List[Event], stepper: FakeMcuStepper) -> None:
        """
        :param events: the rig's event list
        :param stepper: the lane's MCU stepper
        """
        super().__init__(events, "Follow_1", "Follow")
        self.stepper = stepper

    def parked_swap_gear_follower(self, cur_lane: Any) -> FakeMcuStepper:
        """
        :param cur_lane: the prestaged lane
        :return FakeMcuStepper: the lane's stepper
        """
        return self.stepper


class FollowingUnit(TwoMethodUnit):
    """A unit with no pre-tip whose lane has a stepper that must turn with the head's gears."""

    def __init__(self, events: List[Event], stepper: FakeMcuStepper) -> None:
        """
        :param events: the rig's event list
        :param stepper: the lane's MCU stepper
        """
        super().__init__(events, "Follow_2", "Follow")
        self.stepper = stepper

    def parked_swap_gear_follower(self, cur_lane: Any) -> FakeMcuStepper:
        """
        :param cur_lane: the lane
        :return FakeMcuStepper: the lane's stepper
        """
        return self.stepper


class FakeEntangleDetect:
    """The U1's filament_entangle_detect: only the skip it offers its feeder is recorded."""

    def __init__(self, events: List[Event], extruder_name: str, init_ok: bool = True,
                 clock: Any = None) -> None:
        """
        :param events: the rig's event list
        :param extruder_name: its `extruder` option
        :param init_ok: whether it found its objects at start-up
        :param clock: a reactor whose time each skip is recorded with
        """
        self.events = events
        self.extruder_name = extruder_name
        self.init_ok = init_ok
        self.clock = clock

    def skip_entangle_check(self, skip: bool = False) -> None:
        """
        :param skip: True to stop checking, False to check again from the position now
        """
        now = None
        if self.clock is not None:
            now = round(self.clock.monotonic(), 6)
        self.events.append(("entangle.skip", self.extruder_name, skip, now))
