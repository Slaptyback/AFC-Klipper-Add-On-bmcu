# AFCProject Automated Filament Changer Software
#
# Copyright (C) 2024-2026 Armored Turtle
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import math
import traceback

from configparser import Error as config_error

from typing import TYPE_CHECKING, Optional

if TYPE_CHECKING:
    from configfile import ConfigWrapper
    from gcode import GCodeCommand
    from extras.AFC_utils import AFCGcmd
    from extras.AFC_lane import AFCLane, AFCMoveWarning
    from extras.AFC_extruder import AFCExtruder
    from extras.AFC_stepper import AFCExtruderStepper
    from extras.stepper_enable import PrinterStepperEnable

try: from extras.AFC_utils import ERROR_STR
except:
    trace=traceback.format_exc()
    err_str = f"Error when trying to import AFC_utils.ERROR_STR\n{trace}"
    raise config_error(err_str)

try: from extras.AFC_BoxTurtle import afcBoxTurtle
except:
    err_str = ERROR_STR.format(import_lib="AFC_BoxTurtle", trace=traceback.format_exc())
    raise config_error(err_str)

try: from extras.AFC_lane import (SpeedMode, AssistActive, AFCLaneState, MoveDirection,
                                  AFCMoveWarning)
except:
    err_str = ERROR_STR.format(import_lib="AFC_lane", trace=traceback.format_exc())
    raise config_error(err_str)

class AFC_vivid(afcBoxTurtle):
    """
    ViViD style AFC unit implementation.

    This class provides all selector based behavior for ViViD units, including:
    - Loading drive/selector steppers and validating configuration.
    - Selector cam homing and lane selection (`select_lane`).
    - Filament loading, initial calibration, and hub distance updates (`prep_load`).
    - Lane ejection routines (`eject_lane`).
    - Standardized hub movement helpers (`move_to_hub`).
    - Calibration reset workflow (`calibrate_lane`).
    - Registration of the `AFC_SELECT_LANE` Gcode command.

    ViViD units use a rotating cam to select lanes and rely on prep/load sensors
    for homing based filament movement. This class encapsulates all hardware specific
    logic needed to operate those units within the AFC framework.
    """
    VALID_CAM_ANGLES = [30,45,60]
    CALIBRATION_DISTANCE = 5000
    LANE_OVERSHOOT = 200

    # AFC_BMCU's U1 load: its defaults for the coil check and the retry
    U1_COIL_THRESHOLD_HARD = 1500.0
    U1_COIL_THRESHOLD_SOFT = 800.0
    U1_COIL_SETTLE_S = 0.1
    U1_SOFT_MATERIALS = ("TPE", "FLEX")
    U1_CHUTE_MOVE = "MOVE_TO_DISCARD_FILAMENT_POSITION\nM400"
    U1_BITE_MM = 8.0
    U1_BITE_FEED = 180
    U1_CAPTURE_MM = 28.0
    U1_CAPTURE_FEED = 300
    U1_BITE_RETRIES = 2

    # Redeclaring these here so mypy does not complain about these being None since for
    # ViViD, drive stepper and selector stepper are not optional: handle_connect validates
    # both and raises if either is still unset.
    drive_stepper_obj: AFCExtruderStepper
    selector_stepper_obj: AFCExtruderStepper

    def __init__(self, config: ConfigWrapper) -> None:
        """
        Initialize a ViViD style AFC unit.

        :param config: Configuration for this unit, including stepper names,
                       homing parameters, GUI sensor settings, and other AFC
                       specific options.
        """
        super().__init__(config)
        self.type:str               = config.get('type', 'ViViD')
        self.drive_stepper:str      = config.get("drive_stepper")                                                   # Name of AFC_stepper for drive motor
        self.selector_stepper:str   = config.get("selector_stepper")                                                # Name of AFC_stepper for selector motor
        self.current_selected_lane  = None
        self.home_state             = False
        self.enable_sensors_in_gui  = config.getboolean("enable_sensors_in_gui",
                                                        self.afc.enable_sensors_in_gui)    # Set to True to show prep and load sensors switches as filament sensors in mainsail/fluidd gui, overrides value set in AFC.cfg
        self.prep_homed             = False
        self.failed_to_home         = False
        self.selector_homing_speed  = config.getfloat("selector_homing_speed", 150)
        self.selector_homing_accel  = config.getfloat("selector_homing_accel", 150)
        self.max_selector_movement  = config.getfloat("max_selector_movement", 800)
        self._eject_to_calibrate    = True
        self.u1_coil_check          = config.getboolean("u1_coil_check", False)                                     # Set to True to confirm tool loads on a Snapmaker U1 head with its coil, retrying as AFC_BMCU does
        self._coil_baseline: Optional[float] = None

        self._lookup_objects(config)

        self.function.register_mux_command(self.afc.show_macros, 'AFC_UNSELECT_LANE', 'UNIT', self.name,
                                           self.cmd_AFC_UNSELECT_LANE, self.cmd_AFC_UNSELECT_LANE_help,
                                           self.cmd_AFC_UNSELECT_LANE_options )

    def handle_connect(self) -> None:
        """
        Handle the connection event.
        This function is called during the klipper connect phase. It looks up AFC info
        and assigns it to the instance variable `self.AFC`.
        """
        super().handle_connect()
        self.logo = '<span class=success--text>ViViD Ready\n</span>'
        self.logo_error = '<span class=error--text>ViViD Not Ready</span>\n'

    def _move_lane(self, lane: AFCLane, delay: float=1, enable_movement: bool=True,
                   *, gcmd: AFCGcmd) -> bool:
        """
        Method to check and see if filament is loaded into lane. This method tries to move filament
        to load sensor, once successful lane is retracted by hubs `hub_clear_move_dis`. If homing
        is not successful, internal lane states are reset.

        :param lane: Lane to move and check if filament is present
        :param delay: Not used
        :param enable_movement: Not used
        :param gcmd: command context the moves/led macros are run through, if any
        :return: Returns True if homing was successful, False when homing is not successful
        """
        loaded = False
        homed = False
        if lane.prep_state:
            homed, _, _ = self.move_to_load(lane, lane.dist_hub, MoveDirection.POS,
                                            True, SpeedMode.SHORT, gcmd=gcmd)
            if homed:
                loaded = True
                lane.loaded_to_hub = True
                if (not lane.tool_loaded
                    and lane.hub_obj):
                    lane.move_to(lane.hub_obj.hub_clear_move_dis * MoveDirection.NEG,
                                 SpeedMode.SHORT, use_homing=False, gcmd=gcmd)
        # Resetting internal states when prep sensor is not triggered but loaded to hub is still
        # set, or when failed to home to load sensor
        if ((not lane.prep_state
             and lane.loaded_to_hub)
             or not homed):
            self.lane_unloaded(lane, gcmd=gcmd)
            lane.tool_loaded = False
            lane.status = AFCLaneState.NONE
            lane.loaded_to_hub = False
            lane.td1_data = {}
            if not lane.remember_spool:
                lane.afc.spool.clear_values(lane)
        return loaded

    def system_Test(self, cur_lane: AFCLane, delay: float,
                    assignTcmd: bool, enable_movement: bool, gcmd: AFCGcmd) -> bool:
        """
        Runs the standard system test. ViViD units don't support movement
        during the test, so enable_movement is always forced to False.

        :param cur_lane: Lane to run the system test against
        :param delay: Delay amount to wait between forward/backward movements
        :param assignTcmd: When True assigns a tool number to cur_lane
        :param enable_movement: Ignored, ViViD units always run with movement disabled
        :param gcmd: command context the led macros are run through, if any
        :return: True if the system test succeeded
        """
        return super().system_Test( cur_lane, delay, assignTcmd, enable_movement=False, gcmd=gcmd)

    def _get_lane_selector_state(self, lane: AFCLane) -> bool:
        """
        Helper method to return status for lanes selector

        :param lane: ViViD lane to get selector status from.
        :return bool: Returns True if cam is triggering lanes selector.
        """
        state = False
        if hasattr(lane, "fila_selector"):
            fila_selector_status = lane.fila_selector.get_status(0)
            state = fila_selector_status["filament_detected"]
        return state

    def _get_selector_enabled(self) -> bool:
        """
        Helper method to lookup if lanes selector is enabled.

        :return bool: Returns True if lanes selector is enabled.
        """
        stepper_enable: Optional[PrinterStepperEnable] = self.printer.lookup_object("stepper_enable", None)
        enabled = False
        if stepper_enable:
            status = stepper_enable.get_status(0)
            try:
                enabled = status["steppers"][f"AFC_stepper {self.selector_stepper}"]
            except:
                pass
        return enabled

    def select_lane(self, lane: AFCLane, sel_dir: bool=False,
                    disable_selector: bool=False, *, gcmd: AFCGcmd) -> tuple[bool, float|int]:
        """
        Helper method to use homing to rotate cam until lanes selector
        is triggered.

        :param lane: Lane to select for moving filament
        :param sel_dir: When set to True, cam is rotated in the negative direction
                        this is useful when loading filament so the filament properly
                        goes into the PTFE
        :param disable_selector: When True disables selectors motor after selecting a lane
        :param gcmd: command context the homing pause would be run through, if homing fails
        :return tuple: Returns tuple of homed(True/False) and distance moved
        """
        if lane.selector_endstop_name:
            try:
                move_dir = MoveDirection.NEG if sel_dir else MoveDirection.POS
                selector_state = self._get_lane_selector_state(lane)
                selector_enabled= self._get_selector_enabled()

                if (selector_state
                    and selector_enabled):
                    self.logger.debug(f"{lane.name} already selected")
                    return True, 0.0
                else:
                    if (not selector_enabled
                        and selector_state):
                        self.unselect_lane(gcmd=gcmd)

                    self.logger.debug(f"{self.type}: Selecting {lane.name}")
                    homed, distance = self.selector_stepper_obj.do_homing_move(
                        movepos=self.max_selector_movement * move_dir,
                        speed=self.selector_homing_speed,
                        accel=self.selector_homing_accel,
                        endstop_spec=lane.selector_endstop_name,
                        assist_active=False
                    )
                    # Applying selector_cal_dis move if specified in users config
                    self._selector_cal_dis_adjust(lane, gcmd=gcmd)

                    self.logger.debug(
                        f"{self.type}: Homing done, success:{homed}, distance:{distance}")
                    return homed, round(distance, 2)
            finally:
                if disable_selector:
                    self.selector_stepper_obj.do_enable(False)
        # No selector endstop configured for this lane: nothing to home, so
        # there's no distance moved to report.
        return False, 0

    def prep_load(self, lane: AFCLane, gcmd: AFCGcmd) -> None:
        """
        Helper method for initially loading spools when prep sensor is triggered.
        Upon first load, if lanes do not have calibrated_lanes variable set, filament
        will move slowly until load sensor is triggered. This is value is set as
        dist_hub variable and calibration variable is set in config file.

        Lane selector is first rotated in the negative distance until selector is
        triggered, then filament is moved to load sensor via homing routine. Once sensor
        is triggered lane is backed up 10mm so that filament is not triggering load
        sensor anymore since VVD uses all load sensors as a virtual hub, which means if
        one load sensor is triggered then the virtual hub state is triggered.

        After lane is loaded selector will select current lane if a lane is loaded into
        toolhead.

        :param lane: AFCLane object for which to activate and load filament to load sensor
        :param gcmd: command context the moves/led macros are run through, if any
        """
        self.lane_loading(lane, gcmd=gcmd)
        self.select_lane(lane, sel_dir=True, gcmd=gcmd)
        num_tries = 0
        distance: float
        if not lane.calibrated_lane:
            distance = self.CALIBRATION_DISTANCE
            move_speed = SpeedMode.SHORT
        else:
            distance = lane.dist_hub
            move_speed = SpeedMode.LONG
        homed = False
        while (num_tries < 2
               and lane.prep_state
               and not lane.raw_load_state):
            homed, distance, _ = lane.move_to(distance, move_speed, assist_active=AssistActive.NO,
                                              endstop=lane.load_endstop_name, use_homing=True,
                                              gcmd=gcmd)
            num_tries += 1
        if homed:
            lane.loaded_to_hub = True
            if not lane.calibrated_lane:
                lane.calibrated_lane = True
                lane.dist_hub = round(distance, 2) + self.LANE_OVERSHOOT
                self.afc.function.ConfigRewrite(lane.fullname, "dist_hub", lane.dist_hub,
                                                f"{lane.name} calibrated, updating dist_hub")
                self.afc.function.ConfigRewrite(lane.fullname, "calibrated_lane",
                                                lane.calibrated_lane, "")
            # Retract so load sensor is not triggered
            if lane.hub_obj is not None:
                lane.move_to(lane.hub_obj.hub_clear_move_dis * MoveDirection.NEG,
                             SpeedMode.SHORT, use_homing=False, gcmd=gcmd)
            self.lane_loaded(lane, gcmd=gcmd)
        else:
            self.logger.error(f"Failed to move {lane.name} to load sensor.")

        self.selector_stepper_obj.do_enable(False)
        self.drive_stepper_obj.do_enable(False)
        self.afc.function.select_loaded_lane(gcmd=gcmd)

    def prep_post_load(self, lane: AFCLane, gcmd: AFCGcmd) -> None:
        """
        This method does nothing and just returns for ViViD units

        :param lane: Unused
        :param gcmd: Unused, accepted for interface parity
        """
        # Do nothing and return
        return

    def unselect_lane(self, move_distance: float=50, *, gcmd: AFCGcmd) -> None:
        """
        Move the selector by a configurable distance to free filament in a lane, e.g. when
        ejecting filament.

        :param move_distance: Distance in millimeters to move the selector. Defaults to 50 mm.
        :param gcmd: command context the move is run through
        """
        self.selector_stepper_obj.move(move_distance, self.selector_homing_speed,
                                       self.selector_homing_accel, False, gcmd=gcmd)

    def eject_lane(self, lane: AFCLane, gcmd: AFCGcmd) -> None:
        """
        Method to select lane and eject spool, uses homing to move spool to prep sensor. Movement
        will stop once prep sensor is no longer triggered if movement has not already stopped.

        After retract movement is done, selector is rotated to loosen grip on filament so it can
        be easily removed.

        :param lane: Lane to eject spool
        :param gcmd: command context the eject is run through, if any
        """
        self.select_lane(lane, gcmd=gcmd)
        move_dis = lane.dist_hub
        if move_dis > 400:
            hub_clear_move_dis = 0.0
            if lane.hub_obj is not None:
                hub_clear_move_dis = lane.hub_obj.hub_clear_move_dis

            move_dis = (lane.dist_hub - (self.LANE_OVERSHOOT+100) -
                        hub_clear_move_dis - lane.homing_overshoot)
        lane.move_to(move_dis * MoveDirection.NEG, SpeedMode.LONG,
                     endstop=lane.prep_endstop_name,
                     assist_active=AssistActive.NO, use_homing=True, gcmd=gcmd)
        self.unselect_lane(gcmd=gcmd)
        self.selector_stepper_obj.do_enable(False)
        self.drive_stepper_obj.do_enable(False)

    def move_to_hub(self, lane: AFCLane, dist: float,
                    dir: MoveDirection, use_homing: bool=True,
                    speed_mode: SpeedMode=SpeedMode.HUB,
                    assist_active: AssistActive=AssistActive.DYNAMIC, *, gcmd: AFCGcmd
                ) -> tuple[bool, float|int, AFCMoveWarning]:
        """
        Helper method for calling lanes move_to method and passing in lanes load endstop as trigger
        point when homing is enabled.

        :param lane: AFCLane object to move
        :param dist: Distance in mm to move filament
        :param dir: Direction(+/-) to move filament
        :param use_homing: When enabled home_to logic is used, else move_advance logic is used
        :param speed_mode: SpeedMode type to use when moving stepper
        :param assist_active: ViViD does not have spoolers, setting this parameter does nothing.
        :param gcmd: command context the pause is run through, if homing fails

        :return tuple[bool, float|int, AFCMoveWarning]: A tuple containing:

            - Returns True if move was successful
            - Total distance moved
            - AFCMoveWarning.WARN set if movement moved is not within 300mm of total distance,
                  AFCMoveWarning.ERROR when error is detected during homing, AFCMoveWarning.NONE
                  when no error or not full movement detected. When homing is disabled, always returns
                  True, 0, AFCMoveWarning.NONE.
        """
        homed, distance, warn = lane.move_to(dist * dir, speed_mode, assist_active=assist_active,
                                             endstop=lane.load_es, use_homing=use_homing, gcmd=gcmd)
        return homed, distance, warn

    def calibrate_lane(self, cur_lane: AFCLane, tol: float,
                       gcmd: GCodeCommand) -> tuple[bool, str, float]:
        """
        Method to calibrate lane for ViViD units. Since ViViD units are unique, this method ejects
        filament and sets calibration flag to False. Once user reinserts filament lane will be
        automatically calibrated.

        :param cur_lane: Lane object to eject
        :param tol: Unused for this method
        :param gcmd: command context to run the eject through, if any
        :return tuple: Always returns True, lane name, 0
        """
        self.eject_lane(cur_lane, gcmd=gcmd)
        cur_lane.loaded_to_hub = False
        cur_lane.status = AFCLaneState.NONE
        cur_lane.calibrated_lane = False
        cur_lane.unit_obj.lane_unloaded(cur_lane, gcmd=gcmd)
        return True, "calibration_lane", 0.0

    def calibration_lane_message(self) -> str:
        """
        Method for returning calibration message informing user to reinsert filament to calibrate
        lane.

        :return str: Message informing user to reinsert to calibrate lane.
        """
        msg = "\nThe following lanes ({lanes}) were ejected and calibration flag set to false. "
        msg += "Please reinsert filament into ViViD to automatically calibrate distance.\n"
        return msg

    def lane_tool_loaded_gears(self, lane: AFCLane, gcmd: AFCGcmd) -> None:
        """
        Sets the lane's led as the base class does and, when the coil check applies, reads the
        head's coil before the load pushes `tool_stn`, the check's baseline.

        :param lane: Lane loaded to the toolhead gears
        :param gcmd: command context AFC runs scripts and reports errors through
        """
        super().lane_tool_loaded_gears(lane, gcmd=gcmd)
        if self._u1_coil_applies(lane.extruder_obj):
            self._coil_baseline = self._coil_signal(lane.extruder_obj)

    def _u1_coil_applies(self, extruder: AFCExtruder) -> bool:
        """
        Whether a tool load into this extruder runs the coil check: `u1_coil_check` is on and
        the extruder is a Snapmaker U1 head, which AFC marks with `u1_filament_sensor_name`.

        :param extruder: Extruder the lane loads into
        :return bool: True when the coil check applies
        """
        return (self.u1_coil_check
                and extruder.filament_sensor_name is not None)

    def _coil_signal(self, extruder: AFCExtruder) -> Optional[float]:
        """
        The U1 head's inductance coil reading, through the klipper extruder's binding probe.

        :param extruder: The U1 head
        :return Optional[float]: The coil frequency, None when it cannot be read
        """
        probe = getattr(extruder.toolhead_extruder, "binding_probe", None)
        sensor = getattr(probe, "sensor", None)
        if (sensor is None
            or not hasattr(sensor, "get_coil_freq")):
            return None
        try:
            value = float(sensor.get_coil_freq())
        except Exception as e:
            self.logger.debug(f"ViViD {self.name}: U1 coil read failed: {e}")
            return None
        return value if math.isfinite(value) else None

    @staticmethod
    def _coil_text(value: Optional[float]) -> str:
        """
        A coil reading for the check's log line.

        :param value: The reading, None when it could not be read
        :return str: The value to one decimal, or `unavailable`
        """
        return "unavailable" if value is None else f"{value:.1f}"

    def _is_soft(self, material: Optional[str]) -> bool:
        """
        Whether a material is soft, as AFC_BMCU's U1 load treats it (TPU*, TPE, FLEX).

        :param material: The lane's material
        :return bool: True for a soft material
        """
        name = str(material or "").upper()
        return (name.startswith("TPU")
                or name in self.U1_SOFT_MATERIALS)

    def _u1_push_speed(self, lane: AFCLane, extruder: AFCExtruder) -> float:
        """
        AFC_BMCU's speed for the push to the nozzle after the bite and the capture.

        :param lane: Lane being loaded
        :param extruder: Its U1 head
        :return float: The speed in mm/min
        """
        soft = self._is_soft(lane.material)
        nozzle = float(getattr(extruder.toolhead_extruder, "nozzle_diameter", 0.4) or 0.4)
        if nozzle < 0.3:
            return 60.0 if soft else 210.0
        return 200.0 if soft else 360.0

    def _u1_coil_check(self, lane: AFCLane, extruder: AFCExtruder, total: float,
                       attempt: int) -> Optional[str]:
        """
        Judges the coil against the baseline read before the push, as AFC_BMCU's U1 load does:
        two settled reads, the larger delta kept, against the material's threshold.

        :param lane: Lane being loaded
        :param extruder: Its U1 head
        :param total: The head's `tool_stn` in mm
        :param attempt: 1-based attempt number
        :return Optional[str]: Why the check failed, None once confirmed
        """
        soft = self._is_soft(lane.material)
        threshold = (self.U1_COIL_THRESHOLD_SOFT / 3.0 if soft
                     else self.U1_COIL_THRESHOLD_HARD / 3.75)
        threshold = max(100.0, threshold)
        baseline = self._coil_baseline
        delta: Optional[float] = None
        final_end: Optional[float] = None
        reads = 0
        for _ in range(2):
            self.reactor.pause(self.reactor.monotonic() + self.U1_COIL_SETTLE_S)
            final = self._coil_signal(extruder)
            reads += 1
            if reads == 1:
                final_end = final
            if (baseline is not None
                and final is not None):
                read = abs(final - baseline)
                if (delta is None
                    or read > delta):
                    delta = read
                    final_end = final
            if (delta is not None
                and delta >= threshold):
                break
        confirmed = (delta is not None
                     and delta >= threshold)
        self.logger.info(
            f"ViViD {self.name}: {extruder.name} coil check for {lane.name}: "
            f"attempt={attempt}/{self.U1_BITE_RETRIES} total={total:.1f}mm "
            f"material={lane.material or 'UNKNOWN'} soft={1 if soft else 0} "
            f"path_start={self._coil_text(baseline)} final_end={self._coil_text(final_end)} "
            f"path_delta={self._coil_text(delta)} gentle_threshold={threshold:.1f} "
            f"confirmed={1 if confirmed else 0} final_reads={reads}")
        if not confirmed:
            return (f"ViViD {self.name}: filament did not reach the gears of {extruder.name}, "
                    f"no coil response after the {total:.1f}mm push for {lane.name} "
                    f"(delta {self._coil_text(delta)}, needs {threshold:.1f})")
        self.logger.info(f"ViViD {self.name}: {lane.name} reached the nozzle of "
                         f"{extruder.name} (coil delta {delta:.1f})")
        return None

    def _u1_feed_to_sensor(self, lane: AFCLane, extruder: AFCExtruder,
                           *, gcmd: AFCGcmd) -> Optional[str]:
        """
        Feeds the unsynced lane to the toolhead sensor or buffer, as the load's own last step
        to the toolhead does, unless the sensor already reads filament.

        :param lane: Lane being loaded
        :param extruder: Its U1 head
        :param gcmd: command context AFC runs scripts and reports errors through
        :return Optional[str]: Why the feed failed, None with the tip at the sensor
        """
        afc = self.afc
        homing = (afc.homing_enabled
                  and afc.home_to_tool)
        distance = lane.short_move_dis
        attempts = int(afc.tool_homing_distance / lane.short_move_dis)
        if homing:
            distance = (lane.dist_hub if lane.is_direct_dist()
                        else lane.hub_obj.afc_bowden_length)
            attempts = 2
        for _ in range(attempts):
            if lane.get_toolhead_pre_sensor_state():
                return None
            _, _, warn = lane.move_to(distance, SpeedMode.SHORT,
                                      endstop=lane.get_toolhead_endstop(), use_homing=homing,
                                      gcmd=gcmd)
            if warn == AFCMoveWarning.ERROR:
                return (f"ViViD {self.name}: filament did not reach the gears of "
                        f"{extruder.name}, homing error on the retry feed for {lane.name}")
        if lane.get_toolhead_pre_sensor_state():
            return None
        return (f"ViViD {self.name}: filament did not reach the gears of {extruder.name}, "
                f"the retry feed did not reach the toolhead sensor for {lane.name}")

    def _u1_release_buffer(self, lane: AFCLane, extruder: AFCExtruder,
                           *, gcmd: AFCGcmd) -> Optional[str]:
        """
        The load's ram check after a retry's push: unsync, retract the lane off the advance
        switch, sync. Only on a head that loads against the buffer.

        :param lane: Lane being loaded
        :param extruder: Its U1 head
        :param gcmd: command context AFC runs scripts and reports errors through
        :return Optional[str]: Why the buffer did not release, None once it has
        """
        if extruder.tool_start != "buffer":
            return None
        lane.unsync_to_extruder(gcmd=gcmd)
        checks = 0
        while lane.get_toolhead_pre_sensor_state():
            lane.move_advanced(lane.short_move_dis * -1, SpeedMode.SHORT, gcmd=gcmd)
            checks += 1
            self.reactor.pause(self.reactor.monotonic() + 0.1)
            if checks > self.afc.tool_max_load_checks:
                return (f"ViViD {self.name}: buffer did not release after "
                        f"{self.afc.tool_max_load_checks} short moves for {lane.name}")
        lane.sync_to_extruder(gcmd=gcmd)
        return None

    def _u1_retry_push(self, lane: AFCLane, extruder: AFCExtruder, total: float,
                       remaining: float, *, gcmd: AFCGcmd) -> Optional[str]:
        """
        One retry, as AFC_BMCU's U1 load: the extruder takes back the last push, the tip is
        fed back to the sensor if it reads clear, then a fresh baseline and the bite, capture
        and push to the nozzle. The lane is synced for the extruder moves, the ViViD's own
        drive follows them. The buffer is released as the load's ram check does.

        :param lane: Lane being loaded
        :param extruder: Its U1 head
        :param total: The head's `tool_stn` in mm
        :param remaining: Mm of `tool_stn` left after the bite and the capture
        :param gcmd: command context AFC runs scripts and reports errors through
        :return Optional[str]: Why the retry could not run, None once the push is done
        """
        afc = self.afc
        afc.move_e_pos(-total, self.U1_BITE_FEED / 60.0, "ViViD undo push", wait_tool=True)
        lane.unsync_to_extruder(gcmd=gcmd)
        failure = self._u1_feed_to_sensor(lane, extruder, gcmd=gcmd)
        if failure is not None:
            return failure
        lane.sync_to_extruder(gcmd=gcmd)
        lane.activate_toolhead_extruder()
        self._coil_baseline = self._coil_signal(extruder)
        afc.move_e_pos(self.U1_BITE_MM, self.U1_BITE_FEED / 60.0, "ViViD bite", wait_tool=True)
        afc.move_e_pos(self.U1_CAPTURE_MM, self.U1_CAPTURE_FEED / 60.0, "ViViD capture",
                       wait_tool=True)
        afc.move_e_pos(remaining, self._u1_push_speed(lane, extruder) / 60.0, "ViViD to nozzle",
                       wait_tool=True)
        return self._u1_release_buffer(lane, extruder, gcmd=gcmd)

    def _u1_confirm_load(self, lane: AFCLane, extruder: AFCExtruder,
                         *, gcmd: AFCGcmd) -> Optional[str]:
        """
        The coil check on the load just done and, when it fails, AFC_BMCU's retries. The head
        moves to the purge chute once, before the first retry. A confirmed coil is never
        retried.

        :param lane: Lane being loaded
        :param extruder: Its U1 head
        :param gcmd: command context AFC runs scripts and reports errors through
        :return Optional[str]: Why the load failed, None once confirmed
        """
        total = float(extruder.tool_stn or 0)
        remaining = total - self.U1_BITE_MM - self.U1_CAPTURE_MM
        name = lane.name
        failure = self._u1_coil_check(lane, extruder, total, 1)
        if failure is None:
            return None
        if remaining <= 0:
            return (f"{failure}. {extruder.name} tool_stn {total:.1f}mm leaves no push to the "
                    f"nozzle after the {self.U1_BITE_MM:.1f}mm bite and the "
                    f"{self.U1_CAPTURE_MM:.1f}mm capture, so it cannot be retried")
        self.gcode.run_script_from_command(self.U1_CHUTE_MOVE)
        for attempt in range(2, self.U1_BITE_RETRIES + 1):
            self.logger.raw(f"{failure}: retrying {name}, attempt {attempt} of "
                            f"{self.U1_BITE_RETRIES}")
            retry_failure = self._u1_retry_push(lane, extruder, total, remaining, gcmd=gcmd)
            if retry_failure is not None:
                return retry_failure
            failure = self._u1_coil_check(lane, extruder, total, attempt)
            if failure is None:
                return None
        return (f"{failure}, attempt {self.U1_BITE_RETRIES} of {self.U1_BITE_RETRIES}. "
                f"Load {name} again to run the push and the coil check again, or "
                f"SET_LANE_LOADED LANE={name} if it is loaded.")

    def unit_confirm_tool_load(self, lane: AFCLane, extruder: AFCExtruder,
                               *, gcmd: AFCGcmd) -> bool:
        """
        Called by the load after its own steps, before the lane is reported loaded. When the
        coil check applies the load passes it or, after the retries, fails as a lane failure.

        :param lane: Lane being loaded
        :param extruder: Extruder the lane loaded into
        :param gcmd: command context AFC runs scripts and reports errors through
        :return bool: True when the load stands, False after reporting a lane failure
        """
        if not self._u1_coil_applies(extruder):
            return True
        self.afc.toolhead.wait_moves()
        failure = self._u1_confirm_load(lane, extruder, gcmd=gcmd)
        if failure is None:
            return True
        lane.unsync_to_extruder(gcmd=gcmd)
        self.afc.error.handle_lane_failure(lane, failure, pause=self.afc.function.in_print(),
                                           gcmd=gcmd)
        return False

def load_config_prefix(config: ConfigWrapper) -> AFC_vivid:
    """
    Klipper config entry point for the AFC_vivid module. Uses a config
    prefix since each ViViD unit gets its own named `[AFC_vivid <name>]`
    config section.

    :param config: Klipper config wrapper for the AFC_vivid section
    :return type: AFC_vivid instance to register with the printer
    """
    return AFC_vivid(config)