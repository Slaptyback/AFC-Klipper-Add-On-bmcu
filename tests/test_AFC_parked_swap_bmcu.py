"""
Integration tests: the real AFCParkedSwap module driving the real afcBMCU unit.

tests/test_AFC_parked_swap.py proves the module against fake units and
tests/test_AFC_BMCU.py proves the unit's parked_swap_* methods one at a time. Here the
two run together in one world: the module's lanes belong to a real afcBMCU whose serial
link is the BMCU test rig's fake wire (BmcuWire), so every frame a swap sends is seen.

What is real: AFCParkedSwap, afcBMCU with its BMCUConnection, afcUnit's lane hooks, and
the AFCLane and afc_hub members the two halves meet at (`load_state`, `raw_load_state`,
`set_tool_loaded`, `set_tool_unloaded`, `get_toolhead_pre_sensor_state`, the hub's
`state`), which are taken from the real classes. What is fake: AFC itself (the typed
fakes of tests/parked_swap_helpers.py), the toolhead, the heaters and the firmware.
Three pieces of AFC are small ports, each named where it stands: the activate extruder
handler, the tool swap and the part of TOOL_LOAD that reaches the unit.

The head is a Snapmaker U1 head: no `pin_tool_start`, its own filament sensor
(`u1_filament_sensor_name`) and a park detector.
"""

from __future__ import annotations

import contextlib
import struct
from typing import Any, Callable, Dict, Iterator, List, Optional, Tuple

import pytest

from extras.AFC import State
from extras.AFC_BMCU import (
    MOTION_BEFORE_PULL_BACK, MOTION_IDLE, MOTION_ON_USE, MOTION_PULL_BACK, MSG_ABORT_OP,
    MSG_CHANNEL_RETRACT,
    MSG_FEED_DISTANCE, MSG_FEED_TO_CONTACT, MSG_MARK_LOADED,
    MSG_MARK_UNLOADED, MSG_RESET_ERROR, MSG_RUNTIME_SYNC, MSG_SET_MOTION, MSG_SET_SLOT_INFO,
    MSG_STOP_ALL, OP_STATE_DONE, ROUTE_EMPTY, ROUTE_LOADED, afcBMCU, pack_runtime_sync,
)
from extras.AFC_hub import afc_hub
from extras.AFC_lane import AFCLane, AFCLaneState
from extras.AFC_parked_swap import AFCParkedSwap, ParkedSwapJob
from tests.bmcu_helpers import FakeGcmd as BmcuGcmd
from tests.bmcu_helpers import (
    BmcuReactor, BmcuWire, FakeGcmd as BmcuGcmd, FakeHub, FakeSerialModule, Recorder,
    install_serial,
)
from tests.conftest import MockAFC, MockConfig
from tests.test_AFC_parked_swap_template import MODULE_TEMPLATE, _macro, _render
from tests.parked_swap_helpers import (
    GCMD,
    Counter, FakeAFC, FakeError, FakeEspooler, FakeExtruder, FakeFunction, FakeGcmd,
    FakeHeaters, FakePrintStats, FakeSpool, FakeTip, MoverToolhead, ScriptGcode, SwapConfig,
    SwapPrinter, add_mover, stepper_moves,
)

Event = Tuple[Any, ...]

HEATER_COMMANDS = ("M104", "M109", "SET_HEATER_TEMPERATURE")
WIRE_NAMES = {
    MSG_RUNTIME_SYNC: "RUNTIME_SYNC", MSG_SET_MOTION: "SET_MOTION",
    MSG_MARK_LOADED: "MARK_LOADED", MSG_MARK_UNLOADED: "MARK_UNLOADED",
    MSG_FEED_TO_CONTACT: "FEED_TO_CONTACT", MSG_FEED_DISTANCE: "FEED_DISTANCE",
    MSG_ABORT_OP: "ABORT_OP", MSG_STOP_ALL: "STOP_ALL", MSG_RESET_ERROR: "RESET_ERROR",
}
# The events a stage's order is asserted on. Status polls and LED slot pushes are left
# out: how many of them a wait sends is the unit's own business.
TRACED = ("wire", "gcode", "afc.do_tool_cut_tip_form", "afc.move_e_pos",
          "afc.do_poop_kick_wipe", "lane.set_tool_unloaded", "lane.set_tool_loaded",
          "error.handle_lane_failure", "pause", "gcode_move.move")
# What the background greenlet must never reach (design 5.2).
FOREGROUND_ONLY = ("gcode", "afc.move_e_pos", "afc.move_z_pos", "gcode_move.move",
                   "toolhead.wait_moves", "afc.save_pos", "afc.restore_pos",
                   "afc.do_tool_cut_tip_form", "afc.do_poop_kick_wipe",
                   "error.handle_lane_failure", "error.AFC_error", "pause",
                   "delta.set_start_time")
IDLE_STATUS = {"phase": "idle", "outgoing": None, "incoming": None, "result": "",
               "error": "", "feed_position": "docked", "gear_fed": 0.0,
               "tip_form": "attached", "tip_form_time": 0.0}
HELD_BY_LANE4 = (True, 1, {0})
RELEASED = (False, 0, set())
# The unit's settings as RUNTIME_SYNC carries them, with the config defaults written out:
# the pull-back length of every channel is unload_retract (200) unless overridden.
DEFAULT_SYNC = pack_runtime_sync(82, 80.0, 80.0, 12.0, 20000.0, 40, [200.0] * 4,
                                 [120.0] * 4, (255, 255, 255))


def sync_with_pull_back(channel: int, millimeters: float) -> bytes:
    """
    :param channel: channel whose pull-back length is overridden
    :param millimeters: the length
    :return bytes: the RUNTIME_SYNC payload of that override
    """
    retract = [200.0] * 4
    retract[channel] = millimeters
    return pack_runtime_sync(82, 80.0, 80.0, 12.0, 20000.0, 40, retract, [120.0] * 4,
                             (255, 255, 255))


# The outgoing lane's retract to the merger on the wire, as the unit's own unload makes it:
# the follower brought to rest, the retract's own length, the pull-back, the swap's length
# back. MERGER_MM is the world's hub: 900 mm of bowden and the 30 mm clear move.
MERGER_MM = 930.0
PULL_TO_MERGER: List[Tuple[Any, ...]] = [
    ("wire", "SET_MOTION", 0, MOTION_IDLE),
    ("wire", "RUNTIME_SYNC"),
    ("wire", "SET_MOTION", 0, MOTION_PULL_BACK),
    ("wire", "RUNTIME_SYNC"),
]


class WorldWire(BmcuWire):
    """
    The fake firmware plus the one piece of the physical world both halves read: which
    channel's filament is at the head's sensor. A feed that reaches the head puts its
    channel there, a pull-back of that channel takes it away. Every frame the driver
    sends is also written to the world's event list.
    """

    def __init__(self, events: List[Event]) -> None:
        """
        :param events: the world's event list
        """
        super().__init__()
        self.events = events
        self.present = [1, 1, 1, 0]
        self.head_channel: Optional[int] = None
        self.feed_reaches = True

    def reply(self, msg_type: int, seq: int, cmd_id: int, payload: bytes) -> List[bytes]:
        """
        Record the frame, then answer it.

        :return list: the firmware's frames
        """
        name = WIRE_NAMES.get(msg_type)
        if msg_type == MSG_SET_MOTION:
            self.events.append(("wire", name, payload[0], payload[1]))
        elif msg_type in (MSG_MARK_LOADED, MSG_MARK_UNLOADED):
            self.events.append(("wire", name, payload[0]))
        elif msg_type in (MSG_FEED_TO_CONTACT, MSG_FEED_DISTANCE):
            channel, millimeters, pct, _timeout = struct.unpack("<BfBI", payload)
            self.events.append(("wire", name, channel, millimeters, pct))
        elif name is not None:
            self.events.append(("wire", name))
        return super().reply(msg_type, seq, cmd_id, payload)

    def _start_op(self, msg_type: int, cmd_id: int, channel: int, op_type: int,
                  target_mm: float) -> List[bytes]:
        """
        A feed to contact that reaches the head trips the head's sensor. An eject pulls the
        channel's filament back until its switch releases (`start_channel_retract`): off the
        head's sensor and out of the channel.

        :return list: frames to send
        """
        if (msg_type == MSG_FEED_TO_CONTACT
            and self.feed_reaches):
            self.head_channel = channel
        if msg_type == MSG_CHANNEL_RETRACT:
            if self.head_channel == channel:
                self.head_channel = None
            self.present[channel] = 0
        return super()._start_op(msg_type, cmd_id, channel, op_type, target_mm)

    def _advance_pullback(self) -> None:
        """A pull-back that ends takes its filament off the head's sensor."""
        channel = self._pullback_channel
        super()._advance_pullback()
        if (channel is not None
            and self._pullback_channel is None
            and self.head_channel == channel):
            self.head_channel = None


class HeadSensor:
    """The U1 head's filament sensor as AFCLane reads it (`runout_buttun_state`)."""

    def __init__(self, wire: WorldWire) -> None:
        """
        :param wire: the world's wire
        """
        self.wire = wire

    @property
    def runout_buttun_state(self) -> bool:
        """
        :return bool: filament at the head's sensor
        """
        return self.wire.head_channel is not None


class WorldGcode(ScriptGcode):
    """The script recorder plus the mux registration units use."""

    def __init__(self, events: List[Event]) -> None:
        """
        :param events: the world's event list
        """
        super().__init__(events)
        self.mux: Dict[Tuple[str, str], Callable[..., Any]] = {}
        # Every script ever run, kept when the world's records are cleared
        self.all_scripts: List[str] = []

    def run_script_from_command(self, script: str) -> None:
        """
        :param script: the G-code
        """
        self.all_scripts.append(script)
        super().run_script_from_command(script)

    def register_mux_command(self, cmd: str, key: str, value: str, func: Callable[..., Any],
                             desc: Optional[str] = None) -> None:
        """
        :param cmd: command name
        :param key: mux key
        :param value: mux value
        :param func: handler
        :param desc: help text
        """
        self.mux[(cmd, value)] = func


class WorldFunction(FakeFunction):
    """afcFunction stand-in with the handler AFC ties to every head pick."""

    def HexConvert(self, value: str) -> str:
        """
        :param value: a colour
        :return str: the same colour
        """
        return value

    def afc_led(self, status: Any, idx: Any = None) -> None:
        """
        :param status: colour
        :param idx: led index, None on these lanes
        """
        if idx is not None:
            self.events.append(("function.afc_led", idx))

    def is_printing(self, check_movement: bool = False) -> bool:
        """
        :return bool: whether a print is running
        """
        return self.printing

    def get_current_lane(self) -> Optional[str]:
        """
        :return str: the lane loaded in the active head, as afcFunction.get_current_lane
        """
        current = self.get_current_extruder()
        if current is None:
            return None
        loaded: Optional[str] = self.afc.tools[current].lane_loaded
        return loaded

    def get_current_lane_obj(self) -> Any:
        """
        :return AFCLane: the lane loaded in the active head, else None
        """
        return self.afc.lanes.get(self.get_current_lane())

    def handle_activate_extruder_cb(self) -> None:
        """As afcFunction.handle_activate_extruder_cb, Klipper's activate event."""
        self.handle_activate_extruder(0, gcmd="sub_command")

    def handle_activate_extruder(self, eventtime: float, gcmd: Any) -> None:
        """Record the call and run the handler, as afcFunction.handle_activate_extruder."""
        self.events.append(("function.handle_activate_extruder",))
        self._handle_activate_extruder(0)

    def _handle_activate_extruder(self, eventtime: float) -> None:
        """
        Port of afcFunction._handle_activate_extruder: every lane that is not the active
        head's loaded lane is disabled, unsynced and gets its LED set; the active one is
        enabled and synced. This is the collision of design 5.4.

        :param eventtime: unused
        """
        afc = self.afc
        current = self.get_current_lane_obj()
        afc.spool.set_active_spool('')
        for key, obj in afc.lanes.items():
            if (current is None
                or key != current.name):
                obj.do_enable(False)
                obj.disable_buffer()
                if (current is None
                    or obj.unit_obj.name != current.unit_obj.name):
                    obj.unit_obj.return_to_home(gcmd=GCMD)
                obj.unsync_to_extruder(gcmd=GCMD)
                if (obj.prep_state
                    and obj.load_state):
                    if obj.tool_loaded:
                        obj.unit_obj.lane_tool_loaded_idle(obj, gcmd=GCMD)
                    else:
                        obj.unit_obj.lane_loaded(obj, gcmd=GCMD)
                else:
                    obj.unit_obj.lane_not_ready(obj, gcmd=GCMD)
        if current is None:
            return
        afc.spool.set_active_spool(current.spool_id)
        current.unit_obj.lane_tool_loaded(current, gcmd=GCMD)
        current.do_enable(True)
        current.enable_buffer()
        current.sync_to_extruder(gcmd=GCMD)
        current.unit_obj.select_lane(current, gcmd=GCMD)


class WorldError(FakeError):
    """afcError stand-in that pauses as the real one does."""

    def __init__(self, events: List[Event], afc: Any) -> None:
        """
        :param events: the world's event list
        :param afc: owner
        """
        super().__init__(events)
        self.afc = afc

    def handle_lane_failure(self, cur_lane: Any, message: str, pause: bool = True,
                            *, gcmd: Any) -> None:
        """
        As afcError.handle_lane_failure: the lane disabled and in Error, the print paused
        when asked, the unit's fault LED.

        :param cur_lane: the lane
        :param message: the failure text
        :param pause: whether the print pauses
        """
        cur_lane.do_enable(False)
        super().handle_lane_failure(cur_lane, message, pause, gcmd=GCMD)
        if pause:
            self.afc.error_state = True
            self.events.append(("pause",))
        cur_lane.unit_obj.lane_fault(cur_lane, gcmd=GCMD)


class WorldSpool(FakeSpool):
    """AFCSpool stand-in with the call AFCLane.set_tool_loaded makes."""

    def set_snapmaker_filament_params(self, lane: Any) -> None:
        """
        :param lane: the lane
        """
        self.events.append(("spool.set_snapmaker_filament_params", lane.name))


class WorldAFC(FakeAFC):
    """
    The parked swap rig's AFC with what afcUnit and afcBMCU read from it added: the
    plain defaults come from conftest's MockAFC, the behaviour stays the typed fakes'.
    """

    def __init__(self, events: List[Event], gcode: WorldGcode, reactor: BmcuReactor,
                 wire: WorldWire) -> None:
        """
        :param events: the world's event list
        :param gcode: the gcode dispatch
        :param reactor: the one reactor of the world
        :param wire: the world's wire
        """
        super().__init__(events, gcode)
        self.function = WorldFunction(events, self)
        self.error = WorldError(events, self)
        self.spool = WorldSpool(events)
        for key, value in vars(MockAFC()).items():
            if not hasattr(self, key):
                setattr(self, key, value)
        self.reactor = reactor
        self.wire = wire
        self.post_unload_macro: Optional[str] = None

    @property
    def current(self) -> Optional[str]:
        """
        :return str: the lane loaded in the active head, as afc.current
        """
        return self.function.get_current_lane()

    def move_e_pos(self, e_amount: float, speed: float, log_string: str = "",
                   wait_tool: bool = False) -> None:
        """
        Record the move. The extruder's retract of tool_stn_unload takes the filament
        out of the gears and off the head's sensor.

        :param e_amount: mm
        :param speed: mm/s
        :param log_string: log text
        :param wait_tool: wait flag
        """
        super().move_e_pos(e_amount, speed, log_string, wait_tool)
        if e_amount <= -10.0:
            self.wire.head_channel = None


class WorldHub(FakeHub):
    """The BMCU's virtual hub with the real afc_hub `state`."""

    state = afc_hub.state

    def __init__(self) -> None:
        """A virtual hub, 900 mm from the BMCU to the head."""
        super().__init__(name="BMCU_1_hub", virtual=True, bowden=900.0)
        self._state = False
        self.lanes: Dict[str, Any] = {}


class WorldToolchanger:
    """Port of AFC_Toolchanger.tool_swap, reduced to what the two halves can see."""

    def __init__(self, world: "World") -> None:
        """
        :param world: the world
        """
        self.world = world

    def tool_swap(self, lane: Any, set_start_time: bool = True, gcmd: Any = None) -> None:
        """
        Pick the lane's head: the select script, the activate event, AFC's second call
        of its handler, the wait, and the states tool_swap writes.

        :param lane: lane whose head to pick
        :param set_start_time: unused
        :param gcmd: unused
        """
        afc = self.world.afc
        extruder = lane.extruder_obj
        afc.current_state = State.TOOL_SWAP
        index = int(extruder.th_extruder_name.replace("extruder", "") or 0)
        afc.gcode.run_script_from_command(f"SELECT_TOOL T={index}")
        lane.activate_toolhead_extruder()
        afc.function._handle_activate_extruder(0)
        afc.toolhead.wait_moves()
        extruder.status = afc.current_state = State.IDLE


class WorldExtruder(FakeExtruder):
    """A U1 head fed by the BMCU: its own filament sensor, no pin_tool_start."""

    def __init__(self, events: List[Event], name: str, wire: WorldWire) -> None:
        """
        :param events: the world's event list
        :param name: extruder name
        :param wire: the world's wire
        """
        super().__init__(events, name)
        self.fila_tool_start: Any = HeadSensor(wire)
        self.tool_start_state = False
        self.tc_unit_obj: Any = None
        # AFCExtruder's own members the BMCU unit reads. No u1_filament_sensor_name: the
        # world drives AFC's stock load and unload through the unit's plain head path, the
        # U1 one (feeder takeover, coil check, unload assist) has its own unit tests.
        self.th_extruder_name = name
        self.filament_sensor_name: Optional[str] = None
        self.custom_unselect: Optional[str] = None
        self.lanes: Dict[str, Any] = {}
        self.set_status_led = Recorder()


class WorldLane:
    """
    A BMCU lane. The members the module and the unit meet at are AFCLane's own; the
    rest records its calls, as a stepperless lane has nothing behind them.
    """

    load_state = AFCLane.load_state
    raw_load_state = AFCLane.raw_load_state
    get_toolhead_pre_sensor_state = AFCLane.get_toolhead_pre_sensor_state
    tool_swap = AFCLane.tool_swap

    def __init__(self, world: "World", name: str, index: int) -> None:
        """
        :param world: the world
        :param name: lane name
        :param index: 1-based BMCU channel
        """
        self.world = world
        self.events = world.events
        self.afc = world.afc
        self.printer = world.printer
        self.name = name
        self.index = index
        self.unit_obj: Any = world.unit
        self.extruder_obj: Any = world.extruder
        self.hub_obj: Any = world.hub
        self.hub = world.hub.name
        self.buffer_obj: Any = None
        self.buffer_name: Optional[str] = None
        self.afc_extruder_name = world.extruder.name
        self.status: Any = AFCLaneState.NONE
        self.tool_loaded = False
        self.need_purge = False
        self.prep_state = False
        self.loaded_to_hub = False
        self._load_state = True
        self.load_to_hub = True
        self.dist_hub = 60.0
        self.short_move_dis = 10.0
        self.tool_max_unload_attempts: Optional[int] = 2
        self.assisted_unload = True
        self.spool_id = 7
        self.color = "FF0000"
        self.material = "PLA"
        self.extruder_temp: Optional[int] = None
        self.map = [f"T{name[-1]}"]
        self.led_index: Optional[str] = None
        self.led_spool_index: Optional[str] = None
        self.led_use_filament_color = False
        self.led_ready = "0,1,0,0"
        self.led_not_ready = "0,0,0,0.25"
        self.led_fault = "1,0,0,0"
        self.led_tool_loaded = "0,1,0,0"
        self.led_tool_loaded_idle = "0.4,0.4,0,0"
        self.led_tool_unloaded = "1,0,0,0"
        self.led_spool_illum = "1,1,1,1"
        self.led_loading = "0,0,1,0"
        self.led_unloading = "0,0,1,0"
        self.current_led_state = ""
        self.lane_load_count = Counter()
        self.espooler = FakeEspooler(world.events, name)
        self.handle_load_runout = Recorder()

    def is_direct_hub(self) -> bool:
        """
        :return bool: False, the lanes share the unit's hub
        """
        return False

    def set_tool_unloaded(self, normal_toolchange: bool = False, *, gcmd: Any) -> None:
        """
        Record the call, then AFCLane.set_tool_unloaded.

        :param normal_toolchange: True inside a foreground change
        """
        self.events.append(("lane.set_tool_unloaded", self.name, normal_toolchange))
        AFCLane.set_tool_unloaded(self, normal_toolchange, gcmd=GCMD)  # type: ignore[arg-type]

    def set_tool_loaded(self, normal_toolchange: bool = False, *, gcmd: Any) -> None:
        """
        Record the call, then AFCLane.set_tool_loaded.

        :param normal_toolchange: True inside a foreground change
        """
        self.events.append(("lane.set_tool_loaded", self.name, normal_toolchange))
        AFCLane.set_tool_loaded(self, normal_toolchange, gcmd=GCMD)  # type: ignore[arg-type]

    def activate_toolhead_extruder(self) -> None:
        """As AFCLane.activate_toolhead_extruder: Klipper's activate event."""
        self.printer.send_event("extruder:activate_extruder")

    def disable_buffer(self) -> None:
        """Record the call."""
        self.events.append(("lane.disable_buffer", self.name))

    def enable_buffer(self, disable_fault: bool = False) -> None:
        """
        :param disable_fault: forwarded flag
        """
        self.events.append(("lane.enable_buffer", self.name, disable_fault))

    def enable_fault_detection(self) -> None:
        """Record the call."""
        self.events.append(("lane.enable_fault_detection", self.name))

    def sync_to_extruder(self, update_current: bool = True, *, gcmd: Any) -> None:
        """
        :param update_current: unused
        """
        self.events.append(("lane.sync_to_extruder", self.name))

    def unsync_to_extruder(self, update_current: bool = True, *, gcmd: Any) -> None:
        """
        :param update_current: unused
        """
        self.events.append(("lane.unsync_to_extruder", self.name))

    def select_lane(self, *, gcmd: Any) -> None:
        """Record the call."""
        self.events.append(("lane.select_lane", self.name))

    def do_enable(self, enable: bool) -> None:
        """
        :param enable: stepper enable
        """
        self.events.append(("lane.do_enable", self.name, enable))

    def send_lane_data(self) -> None:
        """As AFCLane.send_lane_data without Moonraker: nothing to send."""

    def map_to_string(self) -> str:
        """
        :return str: the lane's T(n) map, as AFCLane.map_to_string
        """
        return ",".join(self.map)

    def set_afc_prep_done(self) -> None:
        """As AFCLane.set_afc_prep_done."""
        self._afc_prep_done = True

    def get_td1_data_load(self) -> None:
        """Record the call."""
        self.events.append(("lane.get_td1_data_load", self.name))

    @contextlib.contextmanager
    def assist_move(self, speed: float, rewind: bool, assist_active: bool = True) -> Iterator[None]:
        """
        :param speed: move speed
        :param rewind: True for a rewind
        :param assist_active: whether to assist
        """
        yield


class World:
    """One printer: AFC, a U1 head on a real afcBMCU with three lanes, the module."""

    def __init__(self, monkeypatch: pytest.MonkeyPatch,
                 values: Optional[Dict[str, Any]] = None, mover: bool = False) -> None:
        """
        Build it as it stands in the middle of a print: lane4 loaded in extruder2 and
        printing, lane5 and lane6 staged at the BMCU's hub.

        :param monkeypatch: pytest monkeypatch
        :param values: `[AFC_parked_swap]` options over `extruders: extruder2`
        :param mover: give the printer the Klipper side of the toolhead-free move and
            extruder2 a stepper, for the feed into the gears
        """
        self.events: List[Event] = []
        self.steppers: List[Any] = []
        self.reactor = BmcuReactor()
        self.gcode = WorldGcode(self.events)
        self.wire = WorldWire(self.events)
        self.afc = WorldAFC(self.events, self.gcode, self.reactor, self.wire)
        self.printer = SwapPrinter(self.afc, self.gcode, self.reactor)  # type: ignore[arg-type]
        self.logger = self.afc.logger
        self.heaters = FakeHeaters(self.events)
        self.print_stats = FakePrintStats()
        self.printer._objects["heaters"] = self.heaters
        self.printer._objects["print_stats"] = self.print_stats

        self.extruder = WorldExtruder(self.events, "extruder2", self.wire)
        self.extruder.tc_unit_obj = WorldToolchanger(self)
        self.other = FakeExtruder(self.events, "extruder1")
        self.other.park_detector_obj.state = "PARKED"
        self.afc.tools["extruder2"] = self.extruder
        self.afc.tools["extruder1"] = self.other
        self.hub = WorldHub()
        self.printer._objects["AFC_hub BMCU_1_hub"] = self.hub
        self.printer._objects["AFC_extruder extruder2"] = self.extruder
        self.gcode.hooks["PARK_EXTRUDER2"] = self._docked
        self.gcode.hooks["SELECT_TOOL T=2"] = lambda: self._picked(self.extruder)
        # AFC ties its own handler to the event first (AFC.__init__), the module after it.
        self.printer.register_event_handler("extruder:activate_extruder",
                                            self.afc.function.handle_activate_extruder_cb)

        unit_config = MockConfig(name="AFC_BMCU BMCU_1", printer=self.printer,
                                 values={"serial_port": "/dev/ttyACM0", "hub": "BMCU_1_hub",
                                         "extruder": "extruder2"})
        self.unit = afcBMCU(unit_config)
        self.lanes: Dict[str, WorldLane] = {}
        for name, index in (("lane4", 1), ("lane5", 2), ("lane6", 3)):
            lane = WorldLane(self, name, index)
            self.lanes[name] = lane
            self.unit.lanes[name] = lane  # type: ignore[assignment]
            self.hub.lanes[name] = lane
            self.extruder.lanes[name] = lane
            self.afc.lanes[name] = lane
            self.afc.tool_cmds[lane.map[0]] = name
        self.old, self.new, self.third = (self.lanes["lane4"], self.lanes["lane5"],
                                          self.lanes["lane6"])

        self.serial = FakeSerialModule(self.wire)
        install_serial(monkeypatch, self.serial)
        self.reactor.idle_hooks.append(self._deliver)
        self.unit.handle_connect()
        self.unit.handle_ready()
        self.run_background()
        assert self.unit._conn is not None and self.unit._conn.connected, self.logger.messages

        # PREP's outcome: each lane with filament is LOADED and staged at the merger
        # (prep_post_load, load_to_hub on as AFC defaults it); lane4, in the head, is not fed.
        for lane in self.lanes.values():
            lane.status = AFCLaneState.LOADED
            if not lane.tool_loaded:
                self.wire.op_script.append({"state": OP_STATE_DONE, "reason": 1,
                                            "measured_mm": 60.0})
            self.unit.prep_post_load(lane, gcmd=GCMD)  # type: ignore[arg-type]
        # AFC's PREP is done (AFC_prep.py sets prep_done): the unit's records are saved.
        self.afc.prep_done = True
        # lane4 loaded the stock way and printing.
        self.wire.op_script.append({"state": OP_STATE_DONE, "reason": 10,
                                    "measured_mm": 870.0})
        assert self.stock_tool_load(self.old) == ""
        self.run_background()

        options: Dict[str, Any] = {"extruders": "extruder2"}
        options.update(values or {})
        self.extruder_stepper: Any = None
        if mover:
            add_mover(self, monkeypatch)
            self.extruder_stepper = self.steppers[0]
            # AFC's own tip routine, read by the docked tip form and never called
            self.printer._objects["AFC_form_tip"] = FakeTip(0.0)
        self.config = SwapConfig(self.printer, options)
        self.swap = AFCParkedSwap(self.config)
        self.swap._handle_ready()
        self.clear()

    # The printer

    def _deliver(self) -> None:
        """Hand the wire's answers to the driver's fd callback."""
        for opened in self.serial.ports:
            callback = self.reactor.fd_callbacks.get(opened.fileno())
            if (callback is not None
                and (opened.inbox or opened.unsolicited)):
                callback(self.reactor.monotonic())

    def _docked(self) -> None:
        """extruder2's park detector reads PARKED, as after its dock command."""
        self.extruder.park_detector_obj.state = "PARKED"

    def _picked(self, extruder: FakeExtruder) -> None:
        """
        A head is on the shuttle and is the toolhead's extruder.

        :param extruder: the head
        """
        for tool in self.afc.tools.values():
            tool.park_detector_obj.state = "PARKED"
        extruder.park_detector_obj.state = "ACTIVATE"
        self.afc.function.toolhead_extruder = extruder.th_extruder_name

    def pick_other_head(self) -> None:
        """The print goes on with extruder1: picked up, Klipper's activate event sent."""
        self._picked(self.other)
        self.printer.send_event("extruder:activate_extruder")

    def stock_tool_load(self, lane: WorldLane) -> str:
        """
        Port of the part of afc.TOOL_LOAD and load_sequence that reaches a unit with
        `unit_load_lane`: the pick, the readiness test, the unit's load, the lane set
        loaded. Temperature handling is left out; the stock change owns its own.

        :param lane: lane to load
        :return str: why the stock load stopped, empty when the lane is loaded
        """
        afc = self.afc
        extruder = lane.extruder_obj
        if afc.function.get_current_extruder() != extruder.th_extruder_name:
            lane.tool_swap(gcmd=GCMD)
        if extruder.lane_loaded not in (None, lane.name):
            return f"{extruder.lane_loaded} is loaded, TOOL_LOAD would unload it first"
        if not lane.load_state:
            return "Current lane not loaded, LOAD TRIGGER NOT TRIGGERED"
        if (lane.hub_obj.state
            and not lane.is_direct_hub()):
            return "Hub not clear when trying to load"
        lane.status = AFCLaneState.TOOL_LOADING
        afc.save_vars()
        lane.unit_obj.lane_loading(lane, gcmd=GCMD)
        if not lane.unit_obj.unit_load_lane(lane, extruder, gcmd=GCMD):
            return "unit_load_lane failed"
        lane.set_tool_loaded(normal_toolchange=True, gcmd=GCMD)
        lane.enable_buffer(disable_fault=True)
        afc.save_vars()
        extruder.lane_loaded = lane.name
        return ""

    def push_status(self) -> None:
        """The firmware's unsolicited STATUS of its current state, delivered."""
        for opened in self.serial.ports:
            opened.unsolicited.append(self.wire.status())
        self._deliver()
        self.run_background()

    def restart_unit(self) -> None:
        """
        A Klipper restart: a new afcBMCU on the same firmware, AFC's lanes as they were
        saved, and PREP's test of each lane (AFC_prep.py, system_Test per lane).
        """
        # klippy:disconnect: the old unit ends its writer thread once its saves are written
        # (afcBMCU._handle_klippy_disconnect), and the new AFC has not run PREP yet.
        self.unit._handle_klippy_disconnect()
        self.afc.prep_done = False
        unit_config = MockConfig(name="AFC_BMCU BMCU_1", printer=self.printer,
                                 values={"serial_port": "/dev/ttyACM0", "hub": "BMCU_1_hub",
                                         "extruder": "extruder2"})
        self.unit = afcBMCU(unit_config)
        for lane in self.lanes.values():
            lane.unit_obj = self.unit
            self.unit.lanes[lane.name] = lane  # type: ignore[assignment]
        self.unit.handle_connect()
        self.unit.handle_ready()
        self.run_background()
        for lane in self.lanes.values():
            self.unit.system_Test(lane, 0.0, False, True, gcmd=GCMD)  # type: ignore[arg-type]
        self.afc.prep_done = True
        self.run_background()

    def run_background(self) -> None:
        """Run every queued reactor greenlet, also the ones they queue, to the end."""
        while self.reactor.callbacks:
            self.reactor.run_callbacks()

    def during_pull_back(self, action: Callable[[], None]) -> None:
        """
        Run an action once, from the first reactor pause in which lane4's channel is
        pulling back.

        :param action: what happens while the pull-back waits
        """
        def hook(now: float) -> None:
            if self.wire.motion[0] == MOTION_PULL_BACK:
                self.reactor.on_pause = None
                action()
        self.reactor.on_pause = hook

    # Commands and readings

    def cmd(self, name: str, **params: str) -> FakeGcmd:
        """
        Run one of the module's commands as Klipper hands it over.

        :param name: command name
        :param params: its parameters, as strings
        :return FakeGcmd: the command, with its responses
        """
        gcmd = FakeGcmd(**params)
        self.gcode.commands[name](gcmd)
        return gcmd

    def status(self) -> Dict[str, Any]:
        """
        :return dict: extruder2's entry of `printer["AFC_parked_swap"]`
        """
        status = self.swap.get_status()
        assert status["enabled"] is True
        assert status["extruders"] == ["extruder2"]
        job: Dict[str, Any] = status["jobs"]["extruder2"]
        return job

    def trace(self) -> List[Event]:
        """
        :return list: the traced events so far, in order
        """
        return [event for event in self.events if event[0] in TRACED]

    def sent(self) -> List[int]:
        """
        :return list: message types the driver sent, LED slot pushes left out
        """
        return [item[0] for item in self.wire.received if item[0] != MSG_SET_SLOT_INFO]

    def channel(self, index: int) -> Tuple[int, int]:
        """
        :param index: 0-based channel
        :return tuple: the firmware's route and motion of the channel
        """
        return self.wire.route[index], self.wire.motion[index]

    def hold(self) -> Tuple[bool, int, set]:
        """
        :return tuple: the unit's status sync hold: active flag, count, holding channels
        """
        return (self.unit._operation_active, self.unit._operation_holds,
                set(self.unit._parked_swap_held))

    def afc_globals(self) -> Tuple[Any, ...]:
        """
        :return tuple: AFC's single operation state
        """
        afc = self.afc
        return (afc.current_state, afc.current_loading, afc.in_toolchange, afc.position_saved,
                afc.error_state)

    def clear(self) -> None:
        """Forget the events, scripts, log lines and frames so far."""
        del self.events[:]
        del self.gcode.scripts[:]
        del self.logger.messages[:]
        del self.wire.received[:]
        del self.wire.runtime_payloads[:]

    def assert_hands_off(self) -> None:
        """
        Scenario 8, over everything since the world was built: no heater target written
        by any route, none of AFC's temperature functions called, no temperature script.
        """
        assert self.extruder.heater.writes == []
        assert self.other.heater.writes == []
        assert self.heaters.calls == []
        assert self.afc.forbidden_calls == []
        for script in self.gcode.all_scripts:
            assert not any(command in script.upper() for command in HEATER_COMMANDS), script


def lane_state(lane: WorldLane) -> Tuple[Any, bool, bool, bool, bool]:
    """
    :param lane: a lane
    :return tuple: status, tool_loaded, loaded_to_hub, the raw virtual hub signal, and
        `load_state` as AFC reads it
    """
    return (lane.status, lane.tool_loaded, lane.loaded_to_hub, lane.raw_load_state,
            lane.load_state)


@pytest.fixture(autouse=True)
def _isolated_var_dir(monkeypatch: pytest.MonkeyPatch, tmp_path: Any) -> None:
    """
    Point every MockAFC's VarFile into the test's own directory, so the BMCU unit's state
    file (next to the var file) never leaks between tests or onto the machine.
    """
    original = MockAFC.__init__
    # AFC's variables folder exists on a printer; the units' state file is written into it.
    (tmp_path / "vars").mkdir(exist_ok=True)

    def init(self: Any, *args: Any, **kwargs: Any) -> None:
        original(self, *args, **kwargs)
        self.VarFile = str(tmp_path / "vars" / "AFC.var")
    monkeypatch.setattr(MockAFC, "__init__", init)


@pytest.fixture
def make_world(monkeypatch: pytest.MonkeyPatch) -> Iterator[Callable[..., World]]:
    """
    Build worlds, and hold every one of them to scenario 8 when the test is over: no
    heater target write, no M104, M109 or SET_HEATER_TEMPERATURE.
    """
    worlds: List[World] = []

    def build(values: Optional[Dict[str, Any]] = None, mover: bool = False) -> World:
        world = World(monkeypatch, values, mover)
        worlds.append(world)
        return world
    yield build
    for world in worlds:
        world.assert_hands_off()


def released(world: World) -> None:
    """
    `CHANGE_TOOL_PARKED TOOL=5` as the engine writes it, then the print goes on with
    extruder1. The job's greenlet is queued, not yet run.

    :param world: a fresh world
    """
    world.cmd("CHANGE_TOOL_PARKED", TOOL="5")
    assert world.status()["phase"] == "pull_back", world.logger.messages
    world.pick_other_head()


def prestaged(world: World) -> None:
    """
    A good docked feed: the release, then the background job to its end. Records are
    cleared.

    :param world: a fresh world
    """
    released(world)
    world.run_background()
    assert world.status()["phase"] == "ready", world.logger.messages
    world.clear()


class TestTheWorld:
    def test_it_starts_as_a_print_with_lane4_in_the_head(
            self, make_world: Callable[..., World]) -> None:
        world = make_world()
        assert lane_state(world.old) == (AFCLaneState.TOOLED, True, True, True, True)
        assert lane_state(world.new) == (AFCLaneState.LOADED, False, True, False, True)
        assert lane_state(world.third) == (AFCLaneState.LOADED, False, True, False, True)
        assert world.extruder.lane_loaded == "lane4"
        assert world.afc.current == "lane4"
        assert world.channel(0) == (ROUTE_LOADED, MOTION_ON_USE)
        assert world.channel(1) == (ROUTE_EMPTY, MOTION_IDLE)
        assert world.hub.state is True
        assert world.wire.head_channel == 0
        assert world.hold() == RELEASED
        assert world.status() == IDLE_STATUS
        assert sorted(world.gcode.commands) == [
            "AFC_PARKED_SWAP_CANCEL", "AFC_PARKED_SWAP_STATUS", "CHANGE_TOOL_PARKED",
            "CHANGE_TOOL_PARKED_FINISH"]
        # Both required unit methods are found on the real unit, and its own budget is
        # longer than the module's default: 4 + 60 + (100 + 5) + 10.
        assert world.swap._unit_able(world.unit) is True
        assert world.swap._job_budget(_job_stub(world)) == 179.0


def _job_stub(world: World) -> Any:
    """
    :param world: the world
    :return ParkedSwapJob: a record with the world's two lanes, for `_job_budget`
    """
    return ParkedSwapJob("extruder2", world.extruder, world.old, world.new,  # type: ignore
                         "docked")


class TestDockedHappyPath:
    def test_release_background_finish(self, make_world: Callable[..., World]) -> None:
        world = make_world()

        # The release, in the G-code stream
        world.cmd("CHANGE_TOOL_PARKED", TOOL="5")
        assert world.status() == {"phase": "pull_back", "outgoing": "lane4",
                                  "incoming": "lane5", "result": "", "error": "",
                                  "feed_position": "docked", "gear_fed": 0.0,
                                  "tip_form": "attached", "tip_form_time": 0.0}
        assert world.trace() == [
            ("afc.move_e_pos", -2, 26.0, "Quick Pull", False),
            ("wire", "RUNTIME_SYNC"),
            ("wire", "SET_MOTION", 0, MOTION_BEFORE_PULL_BACK),
            ("afc.do_tool_cut_tip_form", "lane4", "extruder2"),
            ("afc.move_e_pos", -60.0, 26.0, "Parked swap STN unload", True),
            ("gcode", "PARK_EXTRUDER2"),
            ("gcode", "M400"),
        ]
        # The pull-back length of this unload: the retract to the merger
        assert world.wire.runtime_payloads == [sync_with_pull_back(0, MERGER_MM)]
        # Out of the head in AFC's state from the dock on, half way until the pull-back
        assert lane_state(world.old) == (AFCLaneState.TOOL_UNLOADING, False, True, True, True)
        assert lane_state(world.new) == (AFCLaneState.LOADED, False, True, False, True)
        assert world.extruder.lane_loaded is None
        assert world.extruder.status == State.IDLE
        assert world.extruder.on_shuttle() is False
        assert world.channel(0) == (ROUTE_LOADED, MOTION_BEFORE_PULL_BACK)
        assert world.wire.head_channel is None
        assert world.hold() == HELD_BY_LANE4
        assert world.unit._parked_swap_tail == {0: True}
        assert world.afc_globals() == (State.IDLE, None, False, True, False)
        assert world.afc.error.lane_failures == []

        # Another head prints. Its pick runs AFC's handler over the job's lanes and the
        # module's own handler; neither touches the job.
        world.pick_other_head()
        assert world.status()["phase"] == "pull_back"
        assert world.hold() == HELD_BY_LANE4
        assert world.afc.error.lane_failures == []
        world.clear()

        # The background job: pull-back, then the docked feed. The other head is picked
        # once more while lane4 is being pulled back.
        world.wire.pullback = {"polls": 3, "meters": 0.15, "present": None}
        world.wire.abort_measured_mm = 870.0
        seen: List[Any] = []

        def another_pick() -> None:
            seen.append((world.status()["phase"], world.hold()))
            world.printer.send_event("extruder:activate_extruder")
        world.during_pull_back(another_pick)
        world.run_background()
        assert seen == [("pull_back", HELD_BY_LANE4)]
        assert world.status() == {"phase": "ready", "outgoing": "lane4", "incoming": "lane5",
                                  "result": "", "error": "", "feed_position": "docked",
                                  "gear_fed": 0.0,
                                  "tip_form": "attached", "tip_form_time": 0.0}
        assert world.trace() == [
            *PULL_TO_MERGER,
            ("wire", "MARK_UNLOADED", 0),
            ("wire", "RUNTIME_SYNC"),
            # 900 mm from the hub plus bowden_overshoot 100, at the parked 63 %
            ("wire", "FEED_TO_CONTACT", 1, 1000.0, 63),
            ("wire", "ABORT_OP"),
            ("wire", "SET_MOTION", 1, MOTION_IDLE),
        ]
        # the retract's own length, the swap's again, then the standing lengths
        assert world.wire.runtime_payloads == [sync_with_pull_back(0, MERGER_MM)] * 2 + [
            DEFAULT_SYNC]
        # Design 5.2: nothing of the foreground was reached
        assert [event for event in world.events if event[0] in FOREGROUND_ONLY] == []
        assert world.gcode.scripts == []
        assert world.afc_globals() == (State.IDLE, None, False, True, False)
        # REVISION 2: head empty, lane4 back in its unit, lane5 loaded in its unit
        # pulled back and ready to load again: its channel still holds filament
        assert lane_state(world.old) == (AFCLaneState.NONE, False, True, False, True)
        assert lane_state(world.new) == (AFCLaneState.LOADED, False, True, False, True)
        assert world.new.need_purge is False
        assert world.extruder.lane_loaded is None
        saves = [event for event in world.events if event[0] == "afc.save_vars"]
        assert saves[-1][1] == {"extruder2": None, "extruder1": None}
        assert saves[-1][2]["lane5"] == AFCLaneState.LOADED.value
        # The unit: both channels idle with the route EMPTY, lane5 prestaged at the head
        assert world.channel(0) == (ROUTE_EMPTY, MOTION_IDLE)
        assert world.channel(1) == (ROUTE_EMPTY, MOTION_IDLE)
        assert world.wire.sent(MSG_MARK_LOADED) == []
        assert world.wire.head_channel == 1
        assert world.unit._parked_swap_prestaged == {1: {
            "lane": "lane5", "extruder": "extruder2", "at_entry": True, "distance_mm": 870.0,
            "buffer_pct": 50, "engaged": False, "gripped_mm": 0.0}}
        assert world.hold() == RELEASED
        assert world.unit._parked_swap_tail == {}
        assert world.unit._parked_swap_running == set()
        assert world.unit._parked_swap_aborted == set()
        assert world.extruder.estats.tc_tool_unload.count == 1
        assert ("info", "Parked swap on extruder2: background work done, waiting for "
                        "CHANGE_TOOL_PARKED_FINISH for lane5") in world.logger.messages
        world.clear()

        # The finish, in the G-code stream
        world.cmd("CHANGE_TOOL_PARKED_FINISH", TOOL="5", PURGE_LENGTH="0.0")
        assert world.status() == {"phase": "done", "outgoing": "lane4", "incoming": "lane5",
                                  "result": "ok", "error": "", "feed_position": "docked",
                                  "gear_fed": 0.0,
                                  "tip_form": "attached", "tip_form_time": 0.0}
        assert world.trace() == [
            ("gcode", "SELECT_TOOL T=2"),
            ("gcode", "MOVE_TO_DISCARD_FILAMENT_POSITION EXTRUDER=extruder2"),
            ("wire", "MARK_LOADED", 1),
            ("wire", "SET_MOTION", 1, MOTION_ON_USE),
            ("afc.move_e_pos", 50.0, 25.0, "tool stn", False),
            ("lane.set_tool_loaded", "lane5", True),
            ("afc.do_poop_kick_wipe", "lane5", "extruder2", 0.0),
        ]
        assert lane_state(world.new) == (AFCLaneState.TOOLED, True, True, True, True)
        assert world.new.need_purge is False
        assert world.extruder.lane_loaded == "lane5"
        assert world.channel(1) == (ROUTE_LOADED, MOTION_ON_USE)
        assert world.channel(0) == (ROUTE_EMPTY, MOTION_IDLE)
        # The unit keeps its record, engaged, until the lane is unloaded
        record = world.unit._parked_swap_prestaged[1]
        assert (record["lane"], record["engaged"], record["gripped_mm"]) == ("lane5", True, 0.0)
        assert world.hold() == RELEASED
        assert world.afc_globals() == (State.IDLE, None, False, False, False)
        assert world.afc.error.lane_failures == []
        assert world.extruder.estats.tc_tool_load.count == 1
        assert world.extruder.estats.toolcount_change == 1
        # The stock T5 that follows finds the lane loaded (CHANGE_TOOL's test)
        assert world.afc.current == "lane5"
        world.assert_hands_off()

    def test_the_finish_waits_for_a_job_that_still_runs(
            self, make_world: Callable[..., World]) -> None:
        world = make_world()
        released(world)
        world.clear()
        ran: List[str] = []

        def run_the_job(now: float) -> None:
            # The finish is waiting in the G-code stream: the reactor runs the job.
            world.reactor.on_pause = None
            ran.append(world.status()["phase"])
            world.run_background()
            ran.append(world.status()["phase"])
        world.reactor.on_pause = run_the_job
        world.cmd("CHANGE_TOOL_PARKED_FINISH", TOOL="5", PURGE_LENGTH="0.0")
        assert ran == ["pull_back", "ready"]
        assert world.status()["phase"] == "done"
        assert world.status()["result"] == "ok"
        assert world.extruder.lane_loaded == "lane5"
        assert world.channel(1) == (ROUTE_LOADED, MOTION_ON_USE)
        assert world.hold() == RELEASED
        world.assert_hands_off()


class TestTheChutePurge:
    """
    `purge_cmd` (interfaces note section 10): the engine's finish line, through the real
    BMCU unit and the module, to the purge command, and that command rendered with the
    module template's macro as Klipper renders it.
    """

    def test_without_it_the_finish_purges_with_afcs_poop(
            self, make_world: Callable[..., World]) -> None:
        world = make_world()
        assert world.swap.get_status()["purge_chute"] == {"extruder2": False}
        prestaged(world)
        world.cmd("CHANGE_TOOL_PARKED_FINISH", TOOL="5", PURGE_LENGTH="35.5")
        assert world.trace()[-1] == ("afc.do_poop_kick_wipe", "lane5", "extruder2", 35.5)
        assert [s for s in world.gcode.all_scripts if "PURGE" in s] == []

    def test_with_it_the_finish_purges_the_engines_length(
            self, make_world: Callable[..., World]) -> None:
        world = make_world({"purge_cmd": "AFC_PARKED_SWAP_PURGE"})
        assert world.swap.get_status()["purge_chute"] == {"extruder2": True}
        prestaged(world)
        # The line the engine writes for a head in `rosetta_swap_purge_chute`
        world.cmd("CHANGE_TOOL_PARKED_FINISH", TOOL="5", PURGE_LENGTH="35.5")
        assert world.status()["result"] == "ok"
        assert world.trace() == [
            ("gcode", "SELECT_TOOL T=2"),
            ("gcode", "MOVE_TO_DISCARD_FILAMENT_POSITION EXTRUDER=extruder2"),
            ("wire", "MARK_LOADED", 1),
            ("wire", "SET_MOTION", 1, MOTION_ON_USE),
            ("afc.move_e_pos", 50.0, 25.0, "tool stn", False),
            ("lane.set_tool_loaded", "lane5", True),
            ("gcode", "AFC_PARKED_SWAP_PURGE PURGE_LENGTH=35.5 EXTRUDER=extruder2"),
            ("gcode", "ROUGHLY_CLEAN_NOZZLE_WITH_DISCARD EXTRUDER=extruder2"),
            ("gcode", "ROUGHLY_CLEAN_NOZZLE_WITH_DISCARD EXTRUDER=extruder2"),
        ]
        assert world.new.need_purge is False
        assert world.extruder.lane_loaded == "lane5"
        assert world.channel(1) == (ROUTE_LOADED, MOTION_ON_USE)
        assert world.afc.error.lane_failures == []
        # The template's macro, given that line, extrudes 35.5 mm
        purge = [s for s in world.gcode.all_scripts if s.startswith("AFC_PARKED_SWAP_PURGE")]
        assert purge == ["AFC_PARKED_SWAP_PURGE PURGE_LENGTH=35.5 EXTRUDER=extruder2"]
        lines = _render(_macro(MODULE_TEMPLATE, "AFC_PARKED_SWAP_PURGE"), purge[0])
        assert [line for line in lines if line.startswith("G1 E")] == ["G1 E35.5 F360"]

    def test_a_finish_with_no_length_leaves_the_macro_its_default(
            self, make_world: Callable[..., World]) -> None:
        world = make_world({"purge_cmd": "AFC_PARKED_SWAP_PURGE"})
        prestaged(world)
        world.cmd("CHANGE_TOOL_PARKED_FINISH", TOOL="5")
        purge = [s for s in world.gcode.all_scripts if s.startswith("AFC_PARKED_SWAP_PURGE")]
        assert purge == ["AFC_PARKED_SWAP_PURGE EXTRUDER=extruder2"]
        lines = _render(_macro(MODULE_TEMPLATE, "AFC_PARKED_SWAP_PURGE"), purge[0])
        assert [line for line in lines if line.startswith("G1 E")] == ["G1 E60.0 F360"]


class TestABmcuStopBeforeTheFinish:
    """
    `AFC_BMCU_STOP` between the docked feed and the finish: the unit forgets what the swap
    fed (`parked_swap_holds` False), so the finish loads nothing and says where the filament
    is, and the advice it gives is what then clears it.
    """

    def stop_the_unit(self, world: World) -> None:
        world.gcode.mux[("AFC_BMCU_STOP", "BMCU_1")](BmcuGcmd(UNIT="BMCU_1"))
        world.run_background()
        assert world.unit.parked_swap_holds(world.new) is False

    def test_the_finish_loads_nothing_and_the_eject_clears_it(
            self, make_world: Callable[..., World]) -> None:
        world = make_world()
        prestaged(world)
        self.stop_the_unit(world)
        world.clear()
        world.cmd("CHANGE_TOOL_PARKED_FINISH", TOOL="5", PURGE_LENGTH="0.0")
        lost = "BMCU_1 no longer holds the record of the parked swap feed of lane5"
        assert (world.status()["result"], world.status()["error"]) == ("failed", lost)
        assert world.trace() == [("gcode", "SELECT_TOOL T=2"),
                                 ("error.handle_lane_failure", "lane5", True),
                                 ("pause",)]
        assert world.afc.error.lane_failures == [(
            "lane5",
            f"parked swap finish failed: {lost}\n"
            "lane5 is not set as loaded in extruder2. Its filament is at the toolhead sensor "
            "of extruder2, where the parked swap fed it, but BMCU_1 no longer holds the record "
            "of that feed, so the tool change cannot take lane5 over and its load stops at the "
            "toolhead sensor. To clear it, eject it with LANE_UNLOAD LANE=lane5 and load its "
            "spool again. Then the tool change for lane5 loads it.",
            True)]
        assert world.extruder.lane_loaded is None
        assert world.new.tool_loaded is False
        # The stock load stops at the sensor, as the text says
        world.clear()
        assert world.stock_tool_load(world.new) == "unit_load_lane failed"
        assert world.wire.sent(MSG_FEED_TO_CONTACT) == []
        # The advice: eject it and load its spool again, then the stock load takes lane5
        world.wire.op_script.append({"state": OP_STATE_DONE, "reason": 1,
                                     "measured_mm": 900.0})
        world.unit.eject_lane(world.new, gcmd=GCMD)  # type: ignore[arg-type]
        world.run_background()
        assert world.wire.head_channel is None
        assert world.channel(1)[0] == ROUTE_EMPTY
        assert world.new.load_state is False
        # The failed finish left AFC in its error state (AFC_error.set_error_state, which the
        # world's error stand-in does not run), not loading: the unit stages again.
        world.afc.current_state = State.ERROR
        # The spool loaded again: PREP stages it at the hub, as at the start of the world
        world.wire.present[1] = 1
        world.new.status = AFCLaneState.LOADED
        world.wire.op_script.append({"state": OP_STATE_DONE, "reason": 1,
                                     "measured_mm": 60.0})
        world.unit.prep_post_load(world.new, gcmd=GCMD)  # type: ignore[arg-type]
        world.run_background()
        assert world.new.load_state is True
        world.clear()
        world.wire.op_script.append({"state": OP_STATE_DONE, "reason": 10,
                                     "measured_mm": 870.0})
        assert world.stock_tool_load(world.new) == "", world.afc.error.lane_failures
        assert world.extruder.lane_loaded == "lane5"
        assert world.wire.sent(MSG_FEED_TO_CONTACT) != []

    def test_a_lane_in_the_gears_is_not_loaded_with_the_channel_stopped(
            self, make_world: Callable[..., World]) -> None:
        world = make_world({"gear_feed_distance": 4.0}, mover=True)
        released(world)
        world.run_background()
        assert world.status()["gear_fed"] == 4.0
        self.stop_the_unit(world)
        world.clear()
        world.cmd("CHANGE_TOOL_PARKED_FINISH", TOOL="5", PURGE_LENGTH="0.0")
        # Before this fix the engaged job loaded tool_stn less the 4 mm here
        assert [event for event in world.trace() if event[0] == "afc.move_e_pos"] == []
        assert world.extruder.lane_loaded is None
        failure = world.afc.error.lane_failures[-1][1]
        assert ("Its filament is at the toolhead sensor of extruder2 and 4mm into its gears"
                in failure)
        assert ("To clear it, retract it out of the gears with the extruder first, then eject "
                "it with LANE_UNLOAD LANE=lane5 and load its spool again. Then the tool change "
                "for lane5 loads it."
                in failure)


class TestIntoTheGears:
    def test_the_docked_feed_ends_in_the_gears_and_the_finish_moves_the_rest(
            self, make_world: Callable[..., World]) -> None:
        world = make_world({"gear_feed_distance": 4.0}, mover=True)
        released(world)
        world.clear()
        world.run_background()
        status = world.status()
        assert (status["phase"], status["gear_fed"]) == ("ready", 4.0), world.logger.messages
        # Nothing of the job touched the toolhead or ran G-code
        background = [event[0] for event in world.events]
        for name in MoverToolhead.FORBIDDEN + ("gcode",):
            assert name not in background
        # The unit took lane5 up from the greenlet, then the gears drew it in four moves
        assert world.wire.sent(MSG_MARK_LOADED) != []
        assert world.channel(1) == (ROUTE_LOADED, MOTION_ON_USE)
        assert stepper_moves(world, world.extruder_stepper) == [1.0, 1.0, 1.0, 1.0]
        record = world.unit._parked_swap_prestaged[1]
        assert (record["lane"], record["engaged"], record["gripped_mm"]) == ("lane5", True, 4.0)
        # Still not loaded in AFC: the load to the nozzle is the pick's
        assert lane_state(world.new) == (AFCLaneState.LOADED, False, True, False, True)
        assert world.extruder.lane_loaded is None
        world.clear()

        world.cmd("CHANGE_TOOL_PARKED_FINISH", TOOL="5", PURGE_LENGTH="0.0")
        assert world.status()["phase"] == "done", world.logger.messages
        # No second take-up, and tool_stn less what the gears already drew
        assert world.trace() == [
            ("gcode", "SELECT_TOOL T=2"),
            ("gcode", "MOVE_TO_DISCARD_FILAMENT_POSITION EXTRUDER=extruder2"),
            ("afc.move_e_pos", 46.0, 25.0, "tool stn", False),
            ("lane.set_tool_loaded", "lane5", True),
            ("afc.do_poop_kick_wipe", "lane5", "extruder2", 0.0),
        ]
        assert lane_state(world.new) == (AFCLaneState.TOOLED, True, True, True, True)
        assert world.extruder.lane_loaded == "lane5"
        assert world.channel(1) == (ROUTE_LOADED, MOTION_ON_USE)
        assert world.afc.error.lane_failures == []


    def test_the_stock_load_of_the_gripped_lane_moves_only_the_rest(
            self, make_world: Callable[..., World]) -> None:
        world = make_world({"gear_feed_distance": 4.0}, mover=True)
        released(world)
        world.run_background()
        world.clear()
        # No finish: the stock T5. The hub reads clear, so AFC's own load reaches the unit.
        assert world.hub.state is False
        assert world.stock_tool_load(world.new) == ""
        assert world.trace() == [
            ("gcode", "SELECT_TOOL T=2"),
            ("afc.move_e_pos", 46.0, 25.0, "tool stn", False),
            ("lane.set_tool_loaded", "lane5", True),
        ]
        assert world.afc.error.lane_failures == []
        assert lane_state(world.new) == (AFCLaneState.TOOLED, True, True, True, True)
        assert world.extruder.lane_loaded == "lane5"
        assert world.unit._parked_swap_prestaged == {}
        assert world.status()["phase"] == "cancelled"

    def test_the_stock_load_of_another_lane_backs_the_gripped_one_out_first(
            self, make_world: Callable[..., World]) -> None:
        world = make_world({"gear_feed_distance": 4.0}, mover=True)
        released(world)
        world.run_background()
        world.clear()
        world.wire.op_script.append({"state": OP_STATE_DONE, "reason": 10,
                                     "measured_mm": 870.0})
        assert world.stock_tool_load(world.third) == ""
        # Out of the gears with the head picked: once the head has been picked the unit
        # cannot know how far the extruder turned, so it reverses its own unload retract
        # (tool_stn_unload 60) plus one short move, more than the 4mm the job fed
        back_out = [event for event in world.trace() if event[0] == "afc.move_e_pos"][0]
        assert back_out == ("afc.move_e_pos", -70.0, 26.0, "BMCU parked swap back out", True)
        assert world.wire.sent(MSG_MARK_UNLOADED) != []
        assert world.afc.error.lane_failures == []
        assert lane_state(world.new) == (AFCLaneState.LOADED, False, True, False, True)
        assert lane_state(world.third) == (AFCLaneState.TOOLED, True, True, True, True)
        assert world.extruder.lane_loaded == "lane6"
        assert world.unit._parked_swap_prestaged == {}


def docked_tip_world(make_world: Callable[..., World], clears: bool = True) -> World:
    """
    `tip_form: docked`, the release and the background job run to their end. The head's
    sensor clears when the docked extruder's `tool_stn_unload` (60mm) takes the filament
    out of the gears, unless `clears` is False (a jam above the gears).

    :param make_world: the fixture
    :param clears: whether the unload clears the head's sensor
    :return World: the world, its records cleared
    """
    world = make_world({"tip_form": "docked"}, mover=True)

    def on_move(distance: float) -> None:
        if (clears
            and distance <= -50.0):
            world.wire.head_channel = None
    world.extruder_stepper.on_move = on_move
    assert world.swap.get_status()["tip_form"] == {"extruder2": "docked"}
    world.cmd("CHANGE_TOOL_PARKED", TOOL="5")
    status = world.status()
    assert (status["phase"], status["tip_form"]) == ("pull_back", "docked"), status
    # Out of the head in AFC's state from the dock on: never a print with it retracted
    assert lane_state(world.old)[:2] == (AFCLaneState.TOOL_UNLOADING, False)
    assert world.extruder.lane_loaded is None
    world.pick_other_head()
    world.clear()
    world.run_background()
    return world


class TestTheTipFormedDocked:
    def test_the_job_forms_the_tip_and_the_finish_loads(
            self, make_world: Callable[..., World]) -> None:
        world = docked_tip_world(make_world)
        assert world.status()["phase"] == "ready", world.status()
        # The tip form's rest, the unload and nothing of the toolhead or G-code
        moves = stepper_moves(world, world.extruder_stepper)
        assert moves[-1] == -60.0
        assert sum(1 for move in moves if move > 0) > 0
        background = [event[0] for event in world.events]
        for name in MoverToolhead.FORBIDDEN + ("gcode",):
            assert name not in background
        assert lane_state(world.old) == (AFCLaneState.NONE, False, True, False, True)
        assert lane_state(world.new) == (AFCLaneState.LOADED, False, True, False, True)
        assert world.hub.state is False
        world.clear()
        world.cmd("CHANGE_TOOL_PARKED_FINISH", TOOL="5", PURGE_LENGTH="0.0")
        assert world.status()["phase"] == "done"
        assert world.extruder.lane_loaded == "lane5"
        assert world.afc.error.lane_failures == []

    def test_a_jam_mid_tip_form_pauses_at_the_finish_and_never_prints_air(
            self, make_world: Callable[..., World]) -> None:
        world = docked_tip_world(make_world, clears=False)
        assert world.status()["phase"] == "failed"
        world.push_status()
        # The unit's virtual hub follows AFC's state once its hold is released
        assert world.hub.state is False
        world.clear()
        world.cmd("CHANGE_TOOL_PARKED_FINISH", TOOL="5", PURGE_LENGTH="0.0")
        assert [failure[0] for failure in world.afc.error.lane_failures] == ["lane4"]
        assert "lane4 is not set as loaded in extruder2" in world.afc.error.lane_failures[0][1]
        assert [event for event in world.trace() if event[0] == "afc.move_e_pos"] == []

    def test_the_same_lane_asked_again_refuses_while_the_sensor_sees_it(
            self, make_world: Callable[..., World]) -> None:
        world = docked_tip_world(make_world, clears=False)
        world.push_status()
        world.clear()
        assert world.stock_tool_load(world.old) == "unit_load_lane failed"
        assert world.afc.error.lane_failures[0][1].startswith(
            "The head sensor of extruder2 detects filament before lane4 loads, and a parked "
            "lane swap that fed a lane to this toolhead may have left it:")
        assert [event for event in world.trace() if event[0] == "afc.move_e_pos"] == []
        assert world.extruder.lane_loaded is None

    def test_the_same_lane_loads_whole_once_the_head_is_cleared(
            self, make_world: Callable[..., World]) -> None:
        world = docked_tip_world(make_world, clears=False)
        world.push_status()
        world.wire.head_channel = None  # pulled clear of the sensor by hand
        world.clear()
        world.wire.op_script.append({"state": OP_STATE_DONE, "reason": 10,
                                     "measured_mm": 870.0})
        assert world.stock_tool_load(world.old) == ""
        assert world.trace() == [
            ("gcode", "SELECT_TOOL T=2"),
            ("wire", "FEED_TO_CONTACT", 0, 1056.0, 82),
            ("wire", "MARK_LOADED", 0),
            ("wire", "SET_MOTION", 0, MOTION_ON_USE),
            ("afc.move_e_pos", 50.0, 25.0, "tool stn", False),
            ("lane.set_tool_loaded", "lane4", True),
        ]
        assert world.extruder.lane_loaded == "lane4"

    def test_another_lane_of_the_head_refuses_while_the_sensor_sees_lane4(
            self, make_world: Callable[..., World]) -> None:
        world = docked_tip_world(make_world, clears=False)
        world.push_status()
        world.clear()
        assert world.stock_tool_load(world.third) == "unit_load_lane failed"
        assert world.afc.error.lane_failures[0][1].startswith(
            "The head sensor of extruder2 detects filament before lane6 loads, and a parked "
            "lane swap that fed a lane to this toolhead may have left it:")
        assert [event for event in world.trace() if event[0] == "afc.move_e_pos"] == []
        assert lane_state(world.old)[:2] == (AFCLaneState.TOOL_UNLOADING, False)

    def test_after_a_restart_the_stock_load_refuses_and_never_prints_air(
            self, make_world: Callable[..., World]) -> None:
        world = docked_tip_world(make_world, clears=False)
        world.restart_unit()
        # PREP did not take lane4 up again: it is not loaded in AFC's saved state
        assert world.channel(0)[1] != MOTION_ON_USE
        world.clear()
        assert world.stock_tool_load(world.old) == "unit_load_lane failed"
        assert [event for event in world.trace() if event[0] == "afc.move_e_pos"] == []
        assert world.extruder.lane_loaded is None


class TestForwardHappyPath:
    def test_release_background_pull_back_then_the_feed_at_the_finish(
            self, make_world: Callable[..., World]) -> None:
        world = make_world({"feed_position": "forward"})
        world.cmd("CHANGE_TOOL_PARKED", TOOL="5")
        assert world.status() == {"phase": "pull_back", "outgoing": "lane4",
                                  "incoming": "lane5", "result": "", "error": "",
                                  "feed_position": "forward", "gear_fed": 0.0,
                                  "tip_form": "attached", "tip_form_time": 0.0}
        assert world.hold() == HELD_BY_LANE4
        world.pick_other_head()
        world.clear()

        # The background job is the pull-back only and ends with the head empty
        world.run_background()
        assert world.status()["phase"] == "ready"
        assert world.trace() == [
            *PULL_TO_MERGER,
            ("wire", "MARK_UNLOADED", 0),
            ("wire", "RUNTIME_SYNC"),
        ]
        assert world.wire.sent(MSG_FEED_TO_CONTACT) == []
        # pulled back and ready to load again: its channel still holds filament
        assert lane_state(world.old) == (AFCLaneState.NONE, False, True, False, True)
        assert lane_state(world.new) == (AFCLaneState.LOADED, False, True, False, True)
        assert world.extruder.lane_loaded is None
        assert world.channel(0) == (ROUTE_EMPTY, MOTION_IDLE)
        assert world.channel(1) == (ROUTE_EMPTY, MOTION_IDLE)
        assert world.wire.head_channel is None
        assert world.unit._parked_swap_prestaged == {}
        assert world.hold() == RELEASED
        assert [event for event in world.events if event[0] in FOREGROUND_ONLY] == []
        world.clear()

        # The finish: pick, straight forward, feed to the gears, the chute, the nozzle
        world.wire.abort_measured_mm = 880.0
        world.cmd("CHANGE_TOOL_PARKED_FINISH", TOOL="5", PURGE_LENGTH="0.0")
        assert world.status() == {"phase": "done", "outgoing": "lane4", "incoming": "lane5",
                                  "result": "ok", "error": "", "feed_position": "forward",
                                  "gear_fed": 0.0,
                                  "tip_form": "attached", "tip_form_time": 0.0}
        assert world.trace() == [
            ("gcode", "SELECT_TOOL T=2"),
            # forward_speed and forward_accel default to the printer's own limits
            ("gcode", "SET_VELOCITY_LIMIT VELOCITY=500 ACCEL=20000"),
            # 150 mm toward the front from Y300; Z still carries the release's z_hop
            ("gcode_move.move", [100.0, 150.0, 5.5, 0.0], 500.0),
            ("gcode", "SET_VELOCITY_LIMIT VELOCITY=300 ACCEL=8000"),
            # The head is picked up: the configured contact threshold, not the parked one
            ("wire", "FEED_TO_CONTACT", 1, 1000.0, 82),
            ("wire", "ABORT_OP"),
            ("wire", "SET_MOTION", 1, MOTION_IDLE),
            ("gcode", "MOVE_TO_DISCARD_FILAMENT_POSITION EXTRUDER=extruder2"),
            ("wire", "MARK_LOADED", 1),
            ("wire", "SET_MOTION", 1, MOTION_ON_USE),
            ("afc.move_e_pos", 50.0, 25.0, "tool stn", False),
            ("lane.set_tool_loaded", "lane5", True),
            ("afc.do_poop_kick_wipe", "lane5", "extruder2", 0.0),
        ]
        assert lane_state(world.new) == (AFCLaneState.TOOLED, True, True, True, True)
        assert world.extruder.lane_loaded == "lane5"
        assert world.channel(1) == (ROUTE_LOADED, MOTION_ON_USE)
        record = world.unit._parked_swap_prestaged[1]
        assert (record["lane"], record["engaged"], record["gripped_mm"]) == ("lane5", True, 0.0)
        assert world.hold() == RELEASED
        assert world.afc_globals() == (State.IDLE, None, False, False, False)
        assert world.afc.current == "lane5"
        assert world.afc.error.lane_failures == []
        world.assert_hands_off()


class TestBackgroundPullBackFailure:
    def test_the_tail_does_not_return(self, make_world: Callable[..., World]) -> None:
        world = make_world()
        released(world)
        world.clear()
        # The pull-back runs to its end and the channel switch then reads empty
        world.wire.pullback = {"polls": 1, "meters": 0.15, "present": 0}
        world.run_background()
        reason = ("pull-back of lane4: filament of lane4 did not return to BMCU channel 1 "
                  "after a 150mm pull-back, check whether it is stuck in the tube or has left "
                  "the BMCU")
        assert world.status() == {"phase": "failed", "outgoing": "lane4", "incoming": "lane5",
                                  "result": "failed", "error": reason,
                                  "feed_position": "docked", "gear_fed": 0.0,
                                  "tip_form": "attached", "tip_form_time": 0.0}
        # The job failed and the print was not paused at that moment
        assert [event for event in world.events if event[0] in FOREGROUND_ONLY] == []
        assert world.afc.error.lane_failures == []
        assert world.afc_globals() == (State.IDLE, None, False, True, False)
        assert world.trace() == [*PULL_TO_MERGER, ("wire", "RUNTIME_SYNC")]
        assert world.wire.runtime_payloads == [sync_with_pull_back(0, MERGER_MM)] * 2 + [
            DEFAULT_SYNC]
        assert world.wire.sent(MSG_MARK_UNLOADED) == []
        assert world.wire.sent(MSG_FEED_TO_CONTACT) == []
        # AFC has lane4 out of the head since the dock, half way: "Tool Unloading"
        assert world.old.status == AFCLaneState.TOOL_UNLOADING
        assert world.old.tool_loaded is False
        assert world.extruder.lane_loaded is None
        assert world.new.status == AFCLaneState.LOADED
        assert world.channel(0) == (ROUTE_LOADED, MOTION_IDLE)
        assert world.channel(1) == (ROUTE_EMPTY, MOTION_IDLE)
        assert world.unit._parked_swap_prestaged == {}
        assert world.hold() == RELEASED
        assert world.unit._parked_swap_tail == {}
        assert world.unit._parked_swap_running == set()
        assert world.unit._parked_swap_aborted == set()
        world.clear()

        # The lane error is raised at the finish, which picks nothing
        world.cmd("CHANGE_TOOL_PARKED_FINISH", TOOL="5", PURGE_LENGTH="0.0")
        assert world.trace() == [("error.handle_lane_failure", "lane4", True), ("pause",)]
        assert len(world.afc.error.lane_failures) == 1
        name, message, pause = world.afc.error.lane_failures[0]
        assert (name, pause) == ("lane4", True)
        assert message == (
            f"parked swap failed in the background: {reason}\nlane4 is not set as loaded in "
            "extruder2: its tip was formed and its filament retracted past the toolhead "
            "sensor, but it was not pulled back to its unit, so it may still be in the tube. "
            "To clear it, eject it with LANE_UNLOAD LANE=lane4, or load it again with its own "
            "tool change, which feeds it from where it is. Then the tool change for lane5 "
            "loads lane5.")
        assert world.afc.afc_stats.unload_errors == [world.afc]
        assert world.afc.afc_stats.load_errors == []
        assert world.old.status == AFCLaneState.ERROR
        assert world.status()["phase"] == "failed"
        assert world.extruder.on_shuttle() is False
        assert world.sent() == []
        world.assert_hands_off()


class TestBackgroundFeedFailure:
    def test_the_feed_runs_out_of_distance(self, make_world: Callable[..., World]) -> None:
        world = make_world()
        released(world)
        world.clear()
        # The feed ends at its distance limit and the head's sensor never triggers
        world.wire.feed_reaches = False
        world.wire.op_script.append({"state": OP_STATE_DONE, "reason": 11,
                                     "measured_mm": 1000.0})
        world.run_background()
        reason = ("feed of lane5: Filament did not reach the toolhead sensor after 1000mm for "
                  "lane5, check the filament path and the hub's afc_bowden_length")
        assert world.status() == {"phase": "failed", "outgoing": "lane4", "incoming": "lane5",
                                  "result": "failed", "error": reason,
                                  "feed_position": "docked", "gear_fed": 0.0,
                                  "tip_form": "attached", "tip_form_time": 0.0}
        assert [event for event in world.events if event[0] in FOREGROUND_ONLY] == []
        assert world.afc.error.lane_failures == []
        assert world.afc_globals() == (State.IDLE, None, False, True, False)
        assert world.trace() == [
            *PULL_TO_MERGER,
            ("wire", "MARK_UNLOADED", 0),
            ("wire", "RUNTIME_SYNC"),
            ("wire", "FEED_TO_CONTACT", 1, 1000.0, 63),
        ]
        # The pull-back's half is done and saved, the feed's half is "Tool Loading"
        # pulled back and ready to load again: its channel still holds filament
        assert lane_state(world.old) == (AFCLaneState.NONE, False, True, False, True)
        assert world.new.status == AFCLaneState.TOOL_LOADING
        assert world.new.tool_loaded is False
        assert world.extruder.lane_loaded is None
        assert world.channel(0) == (ROUTE_EMPTY, MOTION_IDLE)
        assert world.channel(1) == (ROUTE_EMPTY, MOTION_IDLE)
        assert world.wire.running_op is None
        assert world.unit._parked_swap_prestaged == {}
        assert world.hold() == RELEASED
        assert world.unit._parked_swap_running == set()
        world.clear()

        world.cmd("CHANGE_TOOL_PARKED_FINISH", TOOL="5", PURGE_LENGTH="0.0")
        assert world.trace() == [("error.handle_lane_failure", "lane5", True), ("pause",)]
        name, message, pause = world.afc.error.lane_failures[0]
        assert (name, pause) == ("lane5", True)
        assert message.startswith(f"parked swap failed in the background: {reason}\n")
        assert world.afc.afc_stats.load_errors == [world.afc]
        assert world.afc.afc_stats.unload_errors == []
        assert world.new.status == AFCLaneState.ERROR
        assert world.extruder.on_shuttle() is False
        assert world.sent() == []
        world.assert_hands_off()


class TestFallbackToTheStockLoad:
    def test_the_same_lane_continues_from_its_prestage(
            self, make_world: Callable[..., World]) -> None:
        world = make_world()
        prestaged(world)
        # No CHANGE_TOOL_PARKED_FINISH: the stock T5 picks the head and loads lane5
        assert world.stock_tool_load(world.new) == ""
        # The module closed its job at the pick
        assert world.status() == {
            "phase": "cancelled", "outgoing": "lane4", "incoming": "lane5",
            "result": "cancelled", "feed_position": "docked", "gear_fed": 0.0,
            "tip_form": "attached", "tip_form_time": 0.0,
            "error": "extruder2 was picked up without CHANGE_TOOL_PARKED_FINISH"}
        assert world.afc.error.lane_failures == []
        # The unit went on from the prestage: no second feed, then the follower and the
        # move to the nozzle
        assert world.trace() == [
            ("gcode", "SELECT_TOOL T=2"),
            ("wire", "MARK_LOADED", 1),
            ("wire", "SET_MOTION", 1, MOTION_ON_USE),
            ("afc.move_e_pos", 50.0, 25.0, "tool stn", False),
            ("lane.set_tool_loaded", "lane5", True),
        ]
        assert ("info", "BMCU load: lane5 was already fed to the toolhead by a parked lane "
                        "swap, continuing from there") in world.logger.messages
        assert lane_state(world.new) == (AFCLaneState.TOOLED, True, True, True, True)
        assert world.extruder.lane_loaded == "lane5"
        assert world.channel(1) == (ROUTE_LOADED, MOTION_ON_USE)
        assert world.unit._parked_swap_prestaged == {}
        assert world.hold() == RELEASED
        # A finish that arrives late has nothing to do
        world.clear()
        world.cmd("CHANGE_TOOL_PARKED_FINISH", TOOL="5", PURGE_LENGTH="0.0")
        assert world.trace() == []
        assert world.sent() == []
        assert world.status()["phase"] == "cancelled"
        world.assert_hands_off()

    def test_a_pick_while_the_job_runs_waits_for_it_and_loads(
            self, make_world: Callable[..., World]) -> None:
        world = make_world()
        released(world)
        world.clear()
        ran: List[str] = []

        def run_the_job(now: float) -> None:
            # The pick is waiting in the G-code stream: the reactor runs the job.
            world.reactor.on_pause = None
            ran.append(world.status()["phase"])
            world.run_background()
            ran.append(world.status()["phase"])
        world.reactor.on_pause = run_the_job
        # No CHANGE_TOOL_PARKED_FINISH and the job still pulling back: the stock T5
        assert world.stock_tool_load(world.new) == ""
        assert ran == ["pull_back", "ready"]
        status = world.status()
        assert status["phase"] == "cancelled"
        assert status["error"].startswith(
            "extruder2 was picked up without CHANGE_TOOL_PARKED_FINISH, the pick waited ")
        # Nothing paused the print and nothing stopped the unit
        assert world.afc.error.lane_failures == []
        # One abort frame is the job's own, as in a run nobody interrupts
        assert world.sent().count(MSG_ABORT_OP) == 1
        assert MSG_STOP_ALL not in world.sent()
        assert ("info", "BMCU load: lane5 was already fed to the toolhead by a parked lane "
                        "swap, continuing from there") in world.logger.messages
        assert lane_state(world.old) == (AFCLaneState.NONE, False, True, False, True)
        assert lane_state(world.new) == (AFCLaneState.TOOLED, True, True, True, True)
        assert world.extruder.lane_loaded == "lane5"
        assert world.channel(0) == (ROUTE_EMPTY, MOTION_IDLE)
        assert world.channel(1) == (ROUTE_LOADED, MOTION_ON_USE)
        assert world.hold() == RELEASED
        world.assert_hands_off()

    def test_another_lane_of_the_head_clears_the_prestage_first(
            self, make_world: Callable[..., World]) -> None:
        world = make_world()
        prestaged(world)
        # The stock T6: a feed to contact, as the stock load of a U1 head runs it
        world.wire.op_script.append({"state": OP_STATE_DONE, "reason": 10,
                                     "measured_mm": 865.0})
        assert world.stock_tool_load(world.third) == ""
        assert world.status() == {
            "phase": "cancelled", "outgoing": "lane4", "incoming": "lane5",
            "result": "cancelled", "feed_position": "docked", "gear_fed": 0.0,
            "tip_form": "attached", "tip_form_time": 0.0,
            "error": "extruder2 was picked up without CHANGE_TOOL_PARKED_FINISH"}
        assert world.afc.error.lane_failures == []
        assert world.trace() == [
            ("gcode", "SELECT_TOOL T=2"),
            # lane5 is pulled back out of the head's tube first
            ("wire", "RUNTIME_SYNC"),
            ("wire", "SET_MOTION", 1, MOTION_PULL_BACK),
            ("wire", "RUNTIME_SYNC"),
            ("wire", "MARK_UNLOADED", 1),
            # then lane6 loads: staged at the merger, 900 + 100
            ("wire", "FEED_TO_CONTACT", 2, 1056.0, 82),
            ("wire", "MARK_LOADED", 2),
            ("wire", "SET_MOTION", 2, MOTION_ON_USE),
            ("afc.move_e_pos", 50.0, 25.0, "tool stn", False),
            ("lane.set_tool_loaded", "lane6", True),
        ]
        assert world.wire.runtime_payloads == [sync_with_pull_back(1, MERGER_MM), DEFAULT_SYNC]
        assert ("info", "BMCU BMCU_1: pulled back lane5, which a parked swap had fed to the "
                        "toolhead") in world.logger.messages
        assert world.unit._parked_swap_prestaged == {}
        assert world.channel(1) == (ROUTE_EMPTY, MOTION_IDLE)
        assert world.channel(2) == (ROUTE_LOADED, MOTION_ON_USE)
        assert world.new.tool_loaded is False
        assert world.new.status == AFCLaneState.LOADED
        assert lane_state(world.third) == (AFCLaneState.TOOLED, True, True, True, True)
        assert world.extruder.lane_loaded == "lane6"
        assert world.wire.head_channel == 2
        assert world.hold() == RELEASED
        world.assert_hands_off()


class TestStopsDuringThePullBack:
    def test_afc_parked_swap_cancel(self, make_world: Callable[..., World]) -> None:
        world = make_world()
        released(world)
        world.clear()
        world.wire.pullback = None
        answers: List[FakeGcmd] = []
        world.during_pull_back(lambda: answers.append(world.cmd("AFC_PARKED_SWAP_CANCEL")))
        world.run_background()
        assert answers[0].responses == ["Parked swap: stopping the job on extruder2"]
        assert world.status() == {
            "phase": "cancelled", "outgoing": "lane4", "incoming": "lane5",
            "result": "cancelled", "feed_position": "docked", "gear_fed": 0.0,
            "tip_form": "attached", "tip_form_time": 0.0,
            "error": "cancelled by AFC_PARKED_SWAP_CANCEL"}
        # The channel was stopped where it was, its pull-back length put back, the hold
        # given back, and nothing was fed
        assert world.trace() == [
            *PULL_TO_MERGER[:3],
            ("wire", "SET_MOTION", 0, MOTION_IDLE),
            ("wire", "RUNTIME_SYNC"),
            ("wire", "RUNTIME_SYNC"),
        ]
        assert world.wire.runtime_payloads == [sync_with_pull_back(0, MERGER_MM)] * 2 + [DEFAULT_SYNC]
        assert world.channel(0) == (ROUTE_LOADED, MOTION_IDLE)
        assert world.wire.sent(MSG_MARK_UNLOADED) == []
        assert world.wire.sent(MSG_FEED_TO_CONTACT) == []
        assert world.hold() == RELEASED
        assert world.unit._parked_swap_tail == {}
        assert world.unit._parked_swap_running == set()
        assert world.unit._parked_swap_aborted == set()
        assert world.unit._parked_swap_prestaged == {}
        # The lane state it had reached, and no pause
        assert world.old.status == AFCLaneState.TOOL_UNLOADING
        assert world.extruder.lane_loaded is None
        assert world.new.status == AFCLaneState.LOADED
        assert world.afc.error.lane_failures == []
        assert [event for event in world.events if event[0] in FOREGROUND_ONLY] == []
        assert world.afc_globals() == (State.IDLE, None, False, True, False)
        assert ("info", "Parked swap on extruder2 cancelled: cancelled by "
                        "AFC_PARKED_SWAP_CANCEL") in world.logger.messages
        world.assert_hands_off()

    def test_afc_bmcu_stop(self, make_world: Callable[..., World]) -> None:
        world = make_world()
        released(world)
        world.clear()
        world.wire.pullback = None
        answers: List[BmcuGcmd] = []

        def stop() -> None:
            gcmd = BmcuGcmd()
            world.gcode.mux[("AFC_BMCU_STOP", "BMCU_1")](gcmd)
            answers.append(gcmd)
        world.during_pull_back(stop)
        world.run_background()
        assert answers[0].responses == ["BMCU BMCU_1: stopped, errors cleared"]
        assert world.status() == {
            "phase": "failed", "outgoing": "lane4", "incoming": "lane5", "result": "failed",
            "feed_position": "docked", "gear_fed": 0.0,
            "tip_form": "attached", "tip_form_time": 0.0,
            "error": "pull-back of lane4: stopped by AFC_BMCU_STOP"}
        assert world.trace() == [
            *PULL_TO_MERGER[:3],
            ("wire", "STOP_ALL"),
            ("wire", "RESET_ERROR"),
            ("wire", "SET_MOTION", 0, MOTION_IDLE),
            ("wire", "RUNTIME_SYNC"),
            ("wire", "RUNTIME_SYNC"),
        ]
        assert world.wire.runtime_payloads == [sync_with_pull_back(0, MERGER_MM)] * 2 + [DEFAULT_SYNC]
        assert world.channel(0) == (ROUTE_LOADED, MOTION_IDLE)
        assert world.wire.sent(MSG_MARK_UNLOADED) == []
        assert world.wire.sent(MSG_FEED_TO_CONTACT) == []
        assert world.hold() == RELEASED
        assert world.unit._parked_swap_tail == {}
        assert world.unit._parked_swap_running == set()
        assert world.unit._parked_swap_aborted == set()
        assert world.old.status == AFCLaneState.TOOL_UNLOADING
        assert world.extruder.lane_loaded is None
        assert world.afc.error.lane_failures == []
        assert [event for event in world.events if event[0] in FOREGROUND_ONLY] == []
        assert world.afc_globals() == (State.IDLE, None, False, True, False)
        world.assert_hands_off()


def cancelled_in_pull_back(world: World) -> None:
    """
    The release, then `AFC_PARKED_SWAP_CANCEL` while lane4 is being pulled back: its
    filament is left in the tube, short of the head's sensor, and AFC has it out of the
    head. Records are cleared.

    :param world: a fresh world
    """
    released(world)
    world.wire.pullback = None
    world.during_pull_back(lambda: world.cmd("AFC_PARKED_SWAP_CANCEL"))
    world.run_background()
    assert world.status()["phase"] == "cancelled", world.logger.messages
    assert world.wire.head_channel is None
    # The unit's virtual hub follows AFC's state once the hold is released, with no
    # status frame needed
    assert world.hub.state is False
    world.clear()


OCCUPIED_TEXT = (
    "extruder2 is already occupied by lane4 (BMCU channel 1 reads LOADED); unload that route "
    "before loading another lane.\nIts filament may still be in the tube from a parked lane "
    "swap or an unload whose pull-back did not end.\nTo resolve, load lane4 with its own tool "
    "change (it feeds from where it is), or eject it with LANE_UNLOAD LANE=lane4.\nOnce "
    "cleared, click resume to continue printing")


class TestTheStockChangeAfterAStoppedPullBack:
    """The hazard the write at the dock closes: never a print with lane4 retracted."""

    def test_the_same_lane_loads_whole(self, make_world: Callable[..., World]) -> None:
        world = make_world()
        cancelled_in_pull_back(world)
        world.wire.op_script.append({"state": OP_STATE_DONE, "reason": 10,
                                     "measured_mm": 870.0})
        assert world.stock_tool_load(world.old) == ""
        assert world.trace() == [
            ("gcode", "SELECT_TOOL T=2"),
            ("wire", "FEED_TO_CONTACT", 0, 1056.0, 82),
            ("wire", "MARK_LOADED", 0),
            ("wire", "SET_MOTION", 0, MOTION_ON_USE),
            ("afc.move_e_pos", 50.0, 25.0, "tool stn", False),
            ("lane.set_tool_loaded", "lane4", True),
        ]
        assert world.extruder.lane_loaded == "lane4"
        assert world.afc.error.lane_failures == []

    def test_another_lane_stops_at_the_bmcu_and_pauses(
            self, make_world: Callable[..., World]) -> None:
        world = make_world()
        cancelled_in_pull_back(world)
        # lane4's channel still holds the route to the head: lane6 would meet its filament
        # in the shared tube and read that as contact, so nothing is fed
        assert world.channel(0) == (ROUTE_LOADED, MOTION_IDLE)
        world.wire.feed_reaches = False
        world.wire.op_script.append({"state": OP_STATE_DONE, "reason": 10,
                                     "measured_mm": 120.0})
        assert world.stock_tool_load(world.third) == "unit_load_lane failed"
        assert [(name, pause) for name, _, pause in world.afc.error.lane_failures] == [
            ("lane6", True)]
        assert world.afc.error.lane_failures[0][1] == OCCUPIED_TEXT
        assert world.wire.sent(MSG_FEED_TO_CONTACT) == []
        assert [event for event in world.trace() if event[0] == "afc.move_e_pos"] == []
        assert world.extruder.lane_loaded is None

    def test_after_a_restart_the_same_lane_loads_whole(
            self, make_world: Callable[..., World]) -> None:
        world = make_world()
        cancelled_in_pull_back(world)
        world.restart_unit()
        # PREP did not take lane4 up again: it is not loaded in AFC's saved state
        assert world.channel(0)[1] != MOTION_ON_USE
        assert world.extruder.lane_loaded is None
        world.clear()
        world.wire.op_script.append({"state": OP_STATE_DONE, "reason": 10,
                                     "measured_mm": 870.0})
        assert world.stock_tool_load(world.old) == ""
        assert ("lane.set_tool_loaded", "lane4", True) in world.trace()
        assert ("afc.move_e_pos", 50.0, 25.0, "tool stn", False) in world.trace()
        assert world.extruder.lane_loaded == "lane4"


class TestTheNextSwapOfTheHead:
    def test_the_lane_that_was_pulled_back_can_be_swapped_in_again(
            self, make_world: Callable[..., World]) -> None:
        # lane4 -> lane5 parked, then the head's next swap is lane5 -> lane4: the case
        # a head with several lanes exists for.
        world = make_world()
        prestaged(world)
        world.cmd("CHANGE_TOOL_PARKED_FINISH", TOOL="5", PURGE_LENGTH="0.0")
        assert world.status()["phase"] == "done"
        world.clear()
        world.cmd("CHANGE_TOOL_PARKED", TOOL="4")
        assert world.status() == {"phase": "pull_back", "outgoing": "lane5",
                                  "incoming": "lane4", "result": "", "error": "",
                                  "feed_position": "docked", "gear_fed": 0.0,
                                  "tip_form": "attached", "tip_form_time": 0.0}
        world.assert_hands_off()


class TestAStepOfTheReleaseRaises:
    def test_the_units_hold_and_afcs_state_are_given_back(
            self, make_world: Callable[..., World]) -> None:
        # Design 6.1: a failed release step is AFC's lane error and "nothing has been
        # left in the background". A tip forming macro that raises is such a step.
        world = make_world()

        def tip_macro_error(cur_lane: Any, cur_extruder: Any, *, gcmd: Any) -> None:
            raise world.printer.command_error("tip forming macro failed")
        world.afc.do_tool_cut_tip_form = tip_macro_error  # type: ignore[method-assign]
        with contextlib.suppress(world.printer.command_error):
            world.cmd("CHANGE_TOOL_PARKED", TOOL="5")
        assert world.hold() == RELEASED
        assert world.unit._parked_swap_tail == {}
        assert world.status()["phase"] == "failed"
        assert world.afc.in_toolchange is False
        world.assert_hands_off()
