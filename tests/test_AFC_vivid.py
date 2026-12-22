"""
Unit tests for extras/AFC_vivid.py

Covers:
  - AFC_vivid: class constants
  - _get_lane_selector_state: returns correct bool from fila_selector
  - _get_selector_enabled: returns stepper enabled status
  - calibration_lane_message: returns informative string
  - cmd_AFC_SELECT_LANE: dispatches to select_lane or gcmd.error
  - unit_confirm_tool_load and its helpers: the U1 coil check and retry
"""

from __future__ import annotations

import configparser
from unittest.mock import MagicMock, call, patch, PropertyMock
import pytest

from extras.AFC_vivid import AFC_vivid
from extras.AFC_BoxTurtle import afcBoxTurtle
from extras.AFC_lane import AFCLane, AFCMoveWarning, SpeedMode
from tests.test_AFC import _make_afc
from tests.test_AFC_lane import _make_afc_lane

# The command context the tests pass where the unit only hands it on
GCMD = MagicMock(name="gcmd")


# ── Helpers ───────────────────────────────────────────────────────────────────

def _make_vivid_config(name="ViViD_1", values=None, drive_stepper="drive",
                       selector_stepper="selector", add_stepper_sections=True):
    """Build the MockConfig/MockPrinter/MockAFC trio needed to construct an
    AFC_vivid via its real __init__ (chained through afcBoxTurtle.__init__
    and afcUnit.__init__), without constructing it -- lets a test drive
    AFC_vivid(config) itself.

    Registers [AFC_stepper <drive_stepper>]/[AFC_stepper <selector_stepper>]
    config sections and matching MagicMock stepper objects in the printer's
    object cache so afcUnit._lookup_objects resolves drive_stepper_obj/
    selector_stepper_obj successfully.
    """
    from tests.conftest import MockAFC, MockConfig, MockPrinter

    afc = MockAFC()
    printer = MockPrinter(afc=afc)

    all_values = {
        "drive_stepper": drive_stepper,
        "selector_stepper": selector_stepper,
    }
    if values:
        all_values.update(values)

    config = MockConfig(name=f"AFC_vivid {name}", printer=printer, values=all_values)

    if add_stepper_sections:
        config.fileconfig.add_section(f"AFC_stepper {drive_stepper}")
        config.fileconfig.add_section(f"AFC_stepper {selector_stepper}")
        printer._objects[f"AFC_stepper {drive_stepper}"] = MagicMock()
        printer._objects[f"AFC_stepper {selector_stepper}"] = MagicMock()

    return config, printer, afc


def _make_vivid(name="ViViD_1", values=None, **kwargs):
    """Build an AFC_vivid instance via its real __init__ (chained through
    afcBoxTurtle.__init__ and afcUnit.__init__)."""
    config, printer, afc = _make_vivid_config(name=name, values=values, **kwargs)
    return AFC_vivid(config)


def _make_lane(name="lane1", has_selector=True):
    lane = MagicMock()
    lane.name = name
    lane.selector_endstop = "selector_pin" if has_selector else None
    lane.selector_endstop_name = "lane1_selector"
    lane.load_endstop_name = "lane1_load"
    lane.prep_endstop_name = "lane1_prep"
    lane.dist_hub = 200
    lane.calibrated_lane = True
    if has_selector:
        lane.fila_selector = MagicMock()
        lane.fila_selector.get_status.return_value = {"filament_detected": False}
    else:
        del lane.fila_selector  # make attribute not exist
    return lane


def _make_real_spool():
    """Build a real AFCSpool via its actual __init__, for tests that need
    clear_values() to run for real rather than as a mocked call."""
    from extras.AFC_spool import AFCSpool
    from tests.conftest import MockAFC, MockConfig, MockPrinter

    config = MockConfig(printer=MockPrinter())
    spool = AFCSpool(config)
    spool.afc = MockAFC()
    return spool


# ── Class constants ───────────────────────────────────────────────────────────

class TestVivdConstants:
    def test_valid_cam_angles(self):
        assert AFC_vivid.VALID_CAM_ANGLES == [30, 45, 60]

    def test_calibration_distance(self):
        assert AFC_vivid.CALIBRATION_DISTANCE == 5000

    def test_lane_overshoot(self):
        assert AFC_vivid.LANE_OVERSHOOT == 200

    def test_is_subclass_of_box_turtle(self):
        assert issubclass(AFC_vivid, afcBoxTurtle)


# ── __init__ ──────────────────────────────────────────────────────────────────

class TestVividInit:
    """Covers AFC_vivid's own __init__ logic: reading its config variables
    and registering AFC_UNSELECT_LANE. afcUnit/afcBoxTurtle's own __init__
    bodies are pre-existing behavior out of scope here."""

    def test_defaults_when_not_set_in_config(self):
        unit = _make_vivid()
        assert unit.type == "ViViD"
        assert unit.current_selected_lane is None
        assert unit.home_state is False
        assert unit.prep_homed is False
        assert unit.failed_to_home is False
        assert unit.selector_homing_speed == 150
        assert unit.selector_homing_accel == 150
        assert unit.max_selector_movement == 800
        assert unit._eject_to_calibrate is True

    def test_reads_overridden_values_from_config(self):
        unit = _make_vivid(
            drive_stepper="drive_a",
            selector_stepper="selector_b",
            values={
                "type": "CustomViViD",
                "selector_homing_speed": 200.0,
                "selector_homing_accel": 175.0,
                "max_selector_movement": 900.0,
                "enable_sensors_in_gui": True,
            },
        )
        assert unit.type == "CustomViViD"
        assert unit.drive_stepper == "drive_a"
        assert unit.selector_stepper == "selector_b"
        assert unit.selector_homing_speed == 200.0
        assert unit.selector_homing_accel == 175.0
        assert unit.max_selector_movement == 900.0
        assert unit.enable_sensors_in_gui is True

    def test_enable_sensors_in_gui_falls_back_to_afc_value(self):
        """When not set in this unit's own config, enable_sensors_in_gui
        falls back to afc.enable_sensors_in_gui rather than a fixed
        default."""
        config, printer, afc = _make_vivid_config()
        afc.enable_sensors_in_gui = True
        unit = AFC_vivid(config)
        assert unit.enable_sensors_in_gui is True

    def test_registers_afc_unselect_lane_mux_command(self):
        config, printer, afc = _make_vivid_config()
        afc.function.register_mux_command = MagicMock()
        unit = AFC_vivid(config)
        afc.function.register_mux_command.assert_called_once_with(
            afc.show_macros, 'AFC_UNSELECT_LANE', 'UNIT', unit.name,
            unit.cmd_AFC_UNSELECT_LANE, unit.cmd_AFC_UNSELECT_LANE_help,
            unit.cmd_AFC_UNSELECT_LANE_options,
        )


# ── module import guards ────────────────────────────────────────────────────

class TestModuleImportGuards:
    """Covers the module-level try/except import guards at the top of
    AFC_vivid.py, each of which raises a config_error built from a
    formatted message when the corresponding import fails."""

    def _reload_with_failing_import(self, monkeypatch, blocked_module):
        """Loads a throwaway copy of AFC_vivid.py under a separate module
        name with one import made to fail, without mutating the real
        extras.AFC_vivid module object shared by the rest of the suite."""
        import builtins
        import importlib.util
        import sys as _sys

        real_import = builtins.__import__

        def fake_import(name, *args, **kwargs):
            if name == blocked_module:
                raise ImportError(f"blocked {blocked_module} for test")
            return real_import(name, *args, **kwargs)

        monkeypatch.setattr(builtins, "__import__", fake_import)

        spec = importlib.util.spec_from_file_location(
            "extras.AFC_vivid_import_guard_test", "extras/AFC_vivid.py")
        module = importlib.util.module_from_spec(spec)
        _sys.modules["extras.AFC_vivid_import_guard_test"] = module
        try:
            spec.loader.exec_module(module)
        finally:
            del _sys.modules["extras.AFC_vivid_import_guard_test"]

    def test_error_str_import_failure_raises_config_error(self, monkeypatch):
        with pytest.raises(configparser.Error, match="ERROR_STR"):
            self._reload_with_failing_import(monkeypatch, "extras.AFC_utils")

    def test_box_turtle_import_failure_raises_config_error(self, monkeypatch):
        with pytest.raises(configparser.Error, match="AFC_BoxTurtle"):
            self._reload_with_failing_import(monkeypatch, "extras.AFC_BoxTurtle")

    def test_afc_lane_import_failure_raises_config_error(self, monkeypatch):
        with pytest.raises(configparser.Error, match="AFC_lane"):
            self._reload_with_failing_import(monkeypatch, "extras.AFC_lane")


# ── load_config_prefix ───────────────────────────────────────────────────────

class TestLoadConfigPrefix:
    def test_returns_afc_vivid_instance(self):
        from extras.AFC_vivid import load_config_prefix
        config, printer, afc = _make_vivid_config()
        result = load_config_prefix(config)
        assert isinstance(result, AFC_vivid)


# ── _move_lane ──────────────────────────────────────────────────
class Test_MoveLane:
    def test_returns_prep_true_filament_loaded(self):
        unit = _make_vivid()
        lane = _make_lane(has_selector=True)
        lane.prep_state = True
        lane.spool_id = 10
        lane.remember_spool = True
        lane.tool_loaded = False
        lane.move_to.return_value = (True, 100.0, False)
        result = unit._move_lane(lane, 1, True, gcmd=MagicMock())
        assert result is True
        assert lane.spool_id == 10
    
    def test_homed_but_already_tool_loaded_skips_hub_retract(self):
        """When homing succeeds but the lane is already tool_loaded, the
        clearance retract off the hub must not run."""
        unit = _make_vivid()
        lane = _make_lane(has_selector=True)
        lane.prep_state = True
        lane.tool_loaded = True
        lane.move_to.return_value = (True, 100.0, False)
        unit._move_lane(lane, 1, True, gcmd=MagicMock())
        lane.move_to.assert_called_once()  # only the load-sensor move, no retract

    def test_homed_but_no_hub_obj_skips_hub_retract(self):
        """When homing succeeds and tool_loaded is False (so the hub retract
        would otherwise run), a None hub_obj must still skip it rather than
        raising -- independent coverage of the `and lane.hub_obj` operand,
        separate from the tool_loaded operand covered above."""
        unit = _make_vivid()
        lane = _make_lane(has_selector=True)
        lane.prep_state = True
        lane.tool_loaded = False
        lane.hub_obj = None
        lane.move_to.return_value = (True, 100.0, False)
        unit._move_lane(lane, 1, True, gcmd=MagicMock())
        lane.move_to.assert_called_once()  # only the load-sensor move, no retract

    def test_returns_prep_true_filament_not_loaded(self):
        unit = _make_vivid()
        lane = _make_lane(has_selector=True)
        lane.prep_state = True
        lane.loaded_to_hub = True
        lane.spool_id = 10
        lane.remember_spool = True
        lane.tool_loaded = False
        lane.move_to.return_value = (False, 100.0, False)
        result = unit._move_lane(lane, 1, True, gcmd=MagicMock())
        assert result is False
        assert lane.tool_loaded is False
        assert lane.loaded_to_hub is False
        assert lane.spool_id == 10
    
    def test_returns_prep_false_filament_not_loaded(self):
        unit = _make_vivid()
        lane = _make_lane(has_selector=True)
        lane.afc.spool = _make_real_spool()
        lane.prep_state = False
        lane.loaded_to_hub = True
        lane.spool_id = 10
        lane.remember_spool = True
        lane.tool_loaded = False
        lane.move_to.return_value = (False, 100.0, False)
        result = unit._move_lane(lane, 1, True, gcmd=MagicMock())
        assert result is False
        assert lane.tool_loaded is False
        assert lane.loaded_to_hub is False
        assert lane.spool_id == 10
    
    def test_returns_prep_false_filament_not_loaded_not_remember_spool(self):
        unit = _make_vivid()
        lane = _make_lane(has_selector=True)
        lane.afc.spool = _make_real_spool()
        lane.prep_state = False
        lane.loaded_to_hub = True
        lane.spool_id = 10
        lane.remember_spool = False
        lane.tool_loaded = False
        lane.move_to.return_value = (False, 100.0, False)
        result = unit._move_lane(lane, 1, True, gcmd=MagicMock())
        assert result is False
        assert lane.tool_loaded is False
        assert lane.loaded_to_hub is False
        assert lane.spool_id is None

# ── _get_lane_selector_state ──────────────────────────────────────────────────

class TestGetLaneSelectorState:
    def test_returns_filament_detected_when_selector_present(self):
        unit = _make_vivid()
        lane = _make_lane(has_selector=True)
        lane.fila_selector.get_status.return_value = {"filament_detected": True}
        result = unit._get_lane_selector_state(lane)
        assert result is True

    def test_returns_false_when_selector_not_detected(self):
        unit = _make_vivid()
        lane = _make_lane(has_selector=True)
        lane.fila_selector.get_status.return_value = {"filament_detected": False}
        result = unit._get_lane_selector_state(lane)
        assert result is False

    def test_returns_false_when_no_selector_attribute(self):
        unit = _make_vivid()
        lane = MagicMock(spec=[])  # No attributes
        result = unit._get_lane_selector_state(lane)
        assert result is False


# ── _get_selector_enabled ─────────────────────────────────────────────────────

class TestGetSelectorEnabled:
    def test_returns_true_when_stepper_enabled(self):
        unit = _make_vivid()
        stepper_enable = MagicMock()
        stepper_enable.get_status.return_value = {
            "steppers": {f"AFC_stepper {unit.selector_stepper}": True}
        }
        unit.printer._objects["stepper_enable"] = stepper_enable
        result = unit._get_selector_enabled()
        assert result is True

    def test_returns_false_when_stepper_not_found(self):
        unit = _make_vivid()
        # No stepper_enable in printer objects → returns False
        unit.printer._objects = {}
        result = unit._get_selector_enabled()
        assert result is False


# ── calibration_lane_message ──────────────────────────────────────────────────

class TestCalibrationLaneMessage:
    def test_returns_non_empty_string(self):
        unit = _make_vivid()
        msg = unit.calibration_lane_message()
        assert isinstance(msg, str)
        assert len(msg) > 0

    def test_message_mentions_reinsert(self):
        unit = _make_vivid()
        msg = unit.calibration_lane_message()
        assert "reinsert" in msg.lower() or "insert" in msg.lower()

    def test_message_mentions_vivid(self):
        unit = _make_vivid()
        msg = unit.calibration_lane_message()
        assert "vivid" in msg.lower() or "ViViD" in msg


# ── cmd_AFC_SELECT_LANE ────────────────────────────────────────────────────────

class TestCmdAfcSelectLane:
    def test_calls_select_lane_when_lane_found(self):
        unit = _make_vivid()
        lane = _make_lane("lane1")
        unit.afc.lanes = {"lane1": lane}
        unit.select_lane = MagicMock(return_value=(True, 15.0))
        from tests.conftest import MockGCodeCommand
        gcmd = MockGCodeCommand(params={"LANE": "lane1"})
        unit.cmd_AFC_SELECT_LANE(gcmd)
        unit.select_lane.assert_called_once_with(lane, gcmd=gcmd)

    def test_logs_success_when_homed(self):
        unit = _make_vivid()
        lane = _make_lane("lane1")
        unit.afc.lanes = {"lane1": lane}
        unit.select_lane = MagicMock(return_value=(True, 15.0))
        from tests.conftest import MockGCodeCommand
        gcmd = MockGCodeCommand(params={"LANE": "lane1"})
        unit.cmd_AFC_SELECT_LANE(gcmd)
        info_msgs = [m for lvl, m in unit.logger.messages if lvl == "info"]
        assert any("lane1" in m for m in info_msgs)

    def test_logs_error_when_homing_fails(self):
        unit = _make_vivid()
        lane = _make_lane("lane1")
        unit.afc.lanes = {"lane1": lane}
        unit.select_lane = MagicMock(return_value=(False, 0))
        from tests.conftest import MockGCodeCommand
        gcmd = MockGCodeCommand(params={"LANE": "lane1"})
        unit.cmd_AFC_SELECT_LANE(gcmd)
        error_msgs = [m for lvl, m in unit.logger.messages if lvl == "error"]
        assert any("lane1" in m for m in error_msgs)

    def test_calls_gcmd_error_when_lane_not_found(self):
        unit = _make_vivid()
        unit.afc.lanes = {}
        from tests.conftest import MockGCodeCommand
        gcmd = MockGCodeCommand(params={"LANE": "missing_lane"})
        unit.cmd_AFC_SELECT_LANE(gcmd)
        gcmd.error.assert_called()


# ── handle_connect ────────────────────────────────────────────────────────────

class TestVividHandleConnect:
    def test_handle_connect_sets_logo(self):
        unit = _make_vivid()
        unit.set_logo_color = MagicMock()
        unit.handle_connect()
        assert "ViViD Ready" in unit.logo

    def test_handle_connect_sets_logo_error(self):
        unit = _make_vivid()
        unit.set_logo_color = MagicMock()
        unit.handle_connect()
        assert "ViViD Not Ready" in unit.logo_error

    def test_handle_connect_registers_unit_in_afc(self):
        unit = _make_vivid(name="vivid_1")
        unit.set_logo_color = MagicMock()
        unit.handle_connect()
        assert unit.afc.units.get("vivid_1") is unit


# ── system_Test ───────────────────────────────────────────────────────────────

class TestVividSystemTest:
    def test_system_test_calls_super_with_movement_disabled(self):
        unit = _make_vivid()
        lane = MagicMock()
        with MagicMock() as super_mock:
            from extras.AFC_BoxTurtle import afcBoxTurtle
            with MagicMock() as patch_target:
                from unittest.mock import patch
                with patch.object(afcBoxTurtle, 'system_Test', return_value="ok") as mock_st:
                    gcmd = MagicMock()
                    result = unit.system_Test(lane, 0.5, True, True, gcmd=gcmd)
                    mock_st.assert_called_once_with(lane, 0.5, True, enable_movement=False,
                                                    gcmd=gcmd)


# ── prep_post_load ────────────────────────────────────────────────────────────

class TestPrepPostLoad:
    def test_returns_none(self):
        unit = _make_vivid()
        lane = MagicMock()
        gcmd = MagicMock()
        result = unit.prep_post_load(lane, gcmd=gcmd)
        assert result is None


# ── unselect_lane ─────────────────────────────────────────────────────────────

class TestUnselectLane:
    def test_calls_selector_stepper_move(self):
        unit = _make_vivid()
        gcmd = MagicMock()
        unit.unselect_lane(gcmd=gcmd)
        unit.selector_stepper_obj.move.assert_called_once_with(50, 150, 150, False, gcmd=gcmd)


# ── move_to_hub ───────────────────────────────────────────────────────────────

class TestMoveToHub:
    def test_delegates_to_lane_move_to(self):
        from extras.AFC_lane import SpeedMode, MoveDirection, AssistActive, AFCMoveWarning
        unit = _make_vivid()
        lane = MagicMock()
        lane.move_to.return_value = (True, 100.0, AFCMoveWarning.NONE)
        lane.load_es = "load_endstop"
        result = unit.move_to_hub(lane, 100.0, MoveDirection.POS, gcmd=MagicMock())
        lane.move_to.assert_called_once()
        assert result == (True, 100.0, AFCMoveWarning.NONE)

    def test_returns_homed_distance_warn_tuple(self):
        from extras.AFC_lane import SpeedMode, MoveDirection, AFCMoveWarning
        unit = _make_vivid()
        lane = MagicMock()
        lane.move_to.return_value = (False, 50.0, AFCMoveWarning.WARN)
        lane.load_es = "load_endstop"
        homed, dist, warn = unit.move_to_hub(lane, 50.0, MoveDirection.NEG, gcmd=MagicMock())
        assert homed is False
        assert warn is AFCMoveWarning.WARN


# ── select_lane ───────────────────────────────────────────────────────────────

class TestSelectLane:
    def test_returns_false_and_zero_when_no_selector_endstop(self):
        """Matches the declared tuple[bool, float|int] return type instead of
        falling off the end and implicitly returning None."""
        unit = _make_vivid()
        lane = _make_lane("lane1", has_selector=False)
        lane.selector_endstop_name = None
        result = unit.select_lane(lane, gcmd=MagicMock())
        assert result == (False, 0)

    def test_returns_true_and_zero_when_already_selected_and_enabled(self):
        unit = _make_vivid()
        lane = _make_lane("lane1", has_selector=True)
        lane.fila_selector.get_status.return_value = {"filament_detected": True}
        # stepper enabled
        stepper_enable = MagicMock()
        stepper_enable.get_status.return_value = {
            "steppers": {f"AFC_stepper {unit.selector_stepper}": True}
        }
        unit.printer._objects["stepper_enable"] = stepper_enable
        result = unit.select_lane(lane, gcmd=MagicMock())
        assert result == (True, 0.0)

    def test_calls_homing_when_not_selected(self):
        unit = _make_vivid()
        unit._selector_cal_dis_adjust = MagicMock()
        lane = _make_lane("lane1", has_selector=True)
        lane.fila_selector.get_status.return_value = {"filament_detected": False}
        unit.printer._objects = {}  # no stepper_enable → enabled=False
        unit.selector_stepper_obj.do_homing_move.return_value = (True, 15.0)
        homed, dist = unit.select_lane(lane, gcmd=MagicMock())
        assert homed is True
        assert dist == 15.0
        unit.selector_stepper_obj.do_homing_move.assert_called_once()

    def test_calls_selector_cal_dis_adjust_after_homing(self):
        unit = _make_vivid()
        unit._selector_cal_dis_adjust = MagicMock()
        lane = _make_lane("lane1", has_selector=True)
        lane.fila_selector.get_status.return_value = {"filament_detected": False}
        unit.printer._objects = {}
        unit.selector_stepper_obj.do_homing_move.return_value = (True, 15.0)
        gcmd = MagicMock()
        unit.select_lane(lane, gcmd=gcmd)
        unit._selector_cal_dis_adjust.assert_called_once_with(lane, gcmd=gcmd)

    def test_calls_unselect_lane_when_disabled_but_selector_triggered(self):
        """When stepper not enabled but selector triggered, unselect_lane is called first."""
        unit = _make_vivid()
        unit._selector_cal_dis_adjust = MagicMock()
        lane = _make_lane("lane1", has_selector=True)
        lane.fila_selector.get_status.return_value = {"filament_detected": True}
        # stepper disabled (no stepper_enable object)
        unit.printer._objects = {}
        unit.unselect_lane = MagicMock()
        unit.selector_stepper_obj.do_homing_move.return_value = (True, 10.0)
        unit.select_lane(lane, gcmd=MagicMock())
        unit.unselect_lane.assert_called_once()

    def test_sel_dir_false_homes_in_positive_direction(self):
        """sel_dir defaults to False, which must home using MoveDirection.POS."""
        from extras.AFC_lane import MoveDirection
        unit = _make_vivid()
        unit._selector_cal_dis_adjust = MagicMock()
        lane = _make_lane("lane1", has_selector=True)
        lane.fila_selector.get_status.return_value = {"filament_detected": False}
        unit.printer._objects = {}
        unit.selector_stepper_obj.do_homing_move.return_value = (True, 15.0)
        unit.select_lane(lane, sel_dir=False, gcmd=MagicMock())
        movepos = unit.selector_stepper_obj.do_homing_move.call_args.kwargs["movepos"]
        assert movepos == unit.max_selector_movement * MoveDirection.POS

    def test_sel_dir_true_homes_in_negative_direction(self):
        """sel_dir=True (set during a lane load) must home using MoveDirection.NEG."""
        from extras.AFC_lane import MoveDirection
        unit = _make_vivid()
        unit._selector_cal_dis_adjust = MagicMock()
        lane = _make_lane("lane1", has_selector=True)
        lane.fila_selector.get_status.return_value = {"filament_detected": False}
        unit.printer._objects = {}
        unit.selector_stepper_obj.do_homing_move.return_value = (True, 15.0)
        unit.select_lane(lane, sel_dir=True, gcmd=MagicMock())
        movepos = unit.selector_stepper_obj.do_homing_move.call_args.kwargs["movepos"]
        assert movepos == unit.max_selector_movement * MoveDirection.NEG

    def test_disable_selector_true_disables_motor_after_homing(self):
        """disable_selector=True disables the selector stepper after a successful select."""
        unit = _make_vivid()
        unit._selector_cal_dis_adjust = MagicMock()
        lane = _make_lane("lane1", has_selector=True)
        lane.fila_selector.get_status.return_value = {"filament_detected": False}
        unit.printer._objects = {}
        unit.selector_stepper_obj.do_homing_move.return_value = (True, 15.0)
        unit.select_lane(lane, disable_selector=True, gcmd=MagicMock())
        unit.selector_stepper_obj.do_enable.assert_called_once_with(False)

    def test_disable_selector_false_leaves_motor_enabled(self):
        """disable_selector defaults to False: do_enable must not be called."""
        unit = _make_vivid()
        unit._selector_cal_dis_adjust = MagicMock()
        lane = _make_lane("lane1", has_selector=True)
        lane.fila_selector.get_status.return_value = {"filament_detected": False}
        unit.printer._objects = {}
        unit.selector_stepper_obj.do_homing_move.return_value = (True, 15.0)
        unit.select_lane(lane, disable_selector=False, gcmd=MagicMock())
        unit.selector_stepper_obj.do_enable.assert_not_called()

    def test_disable_selector_true_disables_motor_even_when_already_selected(self):
        """The disable_selector finally block covers the early 'already selected'
        return path too, not just the homing path."""
        unit = _make_vivid()
        lane = _make_lane("lane1", has_selector=True)
        lane.fila_selector.get_status.return_value = {"filament_detected": True}
        stepper_enable = MagicMock()
        stepper_enable.get_status.return_value = {
            "steppers": {f"AFC_stepper {unit.selector_stepper}": True}
        }
        unit.printer._objects["stepper_enable"] = stepper_enable
        unit.select_lane(lane, disable_selector=True, gcmd=MagicMock())
        unit.selector_stepper_obj.do_enable.assert_called_once_with(False)

    def test_disable_selector_true_has_no_effect_without_selector_endstop(self):
        """When the lane has no selector endstop, the homing/disable branch is
        never entered at all, regardless of disable_selector."""
        unit = _make_vivid()
        lane = _make_lane("lane1", has_selector=False)
        lane.selector_endstop_name = None
        result = unit.select_lane(lane, disable_selector=True, gcmd=MagicMock())
        assert result == (False, 0)
        unit.selector_stepper_obj.do_enable.assert_not_called()


# ── calibrate_lane ────────────────────────────────────────────────────────────

class TestCalibrateLane:
    def test_returns_correct_tuple(self):
        from extras.AFC_lane import AFCLaneState
        unit = _make_vivid()
        lane = MagicMock()
        unit.eject_lane = MagicMock()
        result = unit.calibrate_lane(lane, 0, MagicMock())
        assert result == (True, "calibration_lane", 0)

    def test_sets_loaded_to_hub_false(self):
        unit = _make_vivid()
        lane = MagicMock()
        unit.eject_lane = MagicMock()
        unit.calibrate_lane(lane, 0, MagicMock())
        assert lane.loaded_to_hub is False

    def test_sets_calibrated_lane_false(self):
        unit = _make_vivid()
        lane = MagicMock()
        unit.eject_lane = MagicMock()
        unit.calibrate_lane(lane, 0, MagicMock())
        assert lane.calibrated_lane is False

    def test_calls_eject_lane(self):
        unit = _make_vivid()
        lane = MagicMock()
        gcmd = MagicMock()
        unit.eject_lane = MagicMock()
        unit.calibrate_lane(lane, 5.0, gcmd)
        unit.eject_lane.assert_called_once_with(lane, gcmd=gcmd)

    def test_calls_lane_unloaded(self):
        unit = _make_vivid()
        lane = MagicMock()
        unit.eject_lane = MagicMock()
        gcmd = MagicMock()
        unit.calibrate_lane(lane, 0, gcmd)
        lane.unit_obj.lane_unloaded.assert_called_once_with(lane, gcmd=gcmd)


# ── _get_selector_enabled except branch ───────────────────────────────────────

class TestGetSelectorEnabledExceptBranch:
    def test_returns_false_when_stepper_key_missing_from_steppers(self):
        """Covers the except branch when the specific stepper key is absent."""
        unit = _make_vivid()
        stepper_enable = MagicMock()
        stepper_enable.get_status.return_value = {"steppers": {}}  # key not present
        unit.printer._objects["stepper_enable"] = stepper_enable
        result = unit._get_selector_enabled()
        assert result is False


# ── prep_load ─────────────────────────────────────────────────────────────────

class TestPrepLoad:
    def test_calibrated_lane_sets_loaded_to_hub(self):
        unit = _make_vivid()
        lane = _make_afc_lane()
        lane.calibrated_lane = True
        lane.dist_hub = 200.0
        lane.move_to = MagicMock(return_value = (True, 200.0, False))
        lane.prep_state = True
        lane.loaded_to_hub = False
        lane.hub_obj = MagicMock()
        gcmd = MagicMock()
        unit.lane_loading = MagicMock()
        unit.select_lane = MagicMock()
        unit.lane_loaded = MagicMock()
        with patch.object(type(lane), "raw_load_state", new_callable=PropertyMock) as mock_prop:
            mock_prop.side_effect = [False, True]
            unit.prep_load(lane, gcmd=gcmd)

        assert lane.loaded_to_hub is True
        unit.lane_loading.assert_called_once_with(lane, gcmd=gcmd)
        unit.select_lane.assert_called_once_with(lane, sel_dir=True, gcmd=gcmd)
        unit.lane_loaded.assert_called_once_with(lane, gcmd=gcmd)

    def test_disables_steppers_and_selects_loaded_lane(self):
        unit = _make_vivid()
        lane = MagicMock()
        lane.calibrated_lane = True
        lane.dist_hub = 200.0
        lane.move_to.return_value = (True, 200.0, False)
        gcmd = MagicMock()
        unit.lane_loading = MagicMock()
        unit.select_lane = MagicMock()
        unit.lane_loaded = MagicMock()

        unit.prep_load(lane, gcmd=gcmd)

        unit.selector_stepper_obj.do_enable.assert_called_with(False)
        unit.drive_stepper_obj.do_enable.assert_called_with(False)
        unit.afc.function.select_loaded_lane.assert_called_once()

    def test_uncalibrated_lane_updates_dist_hub_and_config(self):
        unit = _make_vivid()
        lane = _make_afc_lane()
        lane.calibrated_lane = False
        lane.prep_state = True
        lane.hub_obj = MagicMock()
        lane.move_to = MagicMock(return_value = (True, 300.0, False))
        gcmd = MagicMock()
        unit.lane_loading = MagicMock()
        unit.select_lane = MagicMock()
        unit.lane_loaded = MagicMock()
        with patch.object(type(lane), "raw_load_state", new_callable=PropertyMock) as mock_prop:
            mock_prop.side_effect = [False, True]

            unit.prep_load(lane, gcmd=gcmd)

        assert lane.calibrated_lane is True
        assert lane.dist_hub == round(300.0, 2) + AFC_vivid.LANE_OVERSHOOT
        unit.afc.function.ConfigRewrite.assert_called()
    
    def test_uncalibrated_lane_updates_dist_hub_and_config_two_tries(self):
        unit = _make_vivid()
        lane = _make_afc_lane()
        lane.calibrated_lane = False
        lane.prep_state = True
        lane.hub_obj = MagicMock()
        lane.move_to = MagicMock(return_value = (True, 300.0, False))
        gcmd = MagicMock()
        unit.lane_loading = MagicMock()
        unit.select_lane = MagicMock()
        unit.lane_loaded = MagicMock()
        with patch.object(type(lane), "raw_load_state", new_callable=PropertyMock) as mock_prop:
            mock_prop.side_effect = [False, False, True]

            unit.prep_load(lane, gcmd=gcmd)

        assert lane.calibrated_lane is True
        assert lane.dist_hub == round(300.0, 2) + AFC_vivid.LANE_OVERSHOOT
        unit.afc.function.ConfigRewrite.assert_called()
    
    def test_uncalibrated_lane_updates_dist_hub_and_config_failed(self):
        unit = _make_vivid()
        lane = _make_afc_lane()
        lane.calibrated_lane = False
        lane.prep_state = True
        lane.move_to = MagicMock(return_value = (False, 300.0, False))
        lane.dist_hub = 0.0
        gcmd = MagicMock()
        unit.lane_loading = MagicMock()
        unit.select_lane = MagicMock()
        unit.lane_loaded = MagicMock()
        with patch.object(type(lane), "raw_load_state", new_callable=PropertyMock) as mock_prop:
            mock_prop.side_effect = [False, False, False]

            unit.prep_load(lane, gcmd=gcmd)

        assert lane.calibrated_lane is False
        assert lane.dist_hub == 0.0
        unit.afc.function.ConfigRewrite.assert_not_called()
        # Failure should be reported/logged
        error_msgs = [m for lvl, m in unit.logger.messages if lvl == "error"]
        assert error_msgs
    
    def test_uncalibrated_lane_updates_dist_hub_no_prep(self):
        unit = _make_vivid()
        lane = MagicMock()
        lane.calibrated_lane = False
        lane.prep_state = False
        lane.move_to.return_value = (True, 300.0, False)
        gcmd = MagicMock()
        unit.lane_loading = MagicMock()
        unit.select_lane = MagicMock()
        unit.lane_loaded = MagicMock()
        lane.raw_load_state = PropertyMock(side_effect=[False])

        unit.prep_load(lane, gcmd=gcmd)

        assert lane.calibrated_lane is False

    def test_homed_with_no_hub_obj_skips_retract_move(self):
        """When lane.hub_obj is None, the retract-past-load-sensor move must
        be skipped rather than raising, but lane_loaded still runs."""
        unit = _make_vivid()
        lane = _make_afc_lane()
        lane.calibrated_lane = True
        lane.dist_hub = 200.0
        lane.hub_obj = None
        move_to_mock = MagicMock(return_value=(True, 200.0, False))
        lane.move_to = move_to_mock
        lane.prep_state = True
        lane.loaded_to_hub = False
        gcmd = MagicMock()
        unit.lane_loading = MagicMock()
        unit.select_lane = MagicMock()
        unit.lane_loaded = MagicMock()
        with patch.object(type(lane), "raw_load_state", new_callable=PropertyMock) as mock_prop:
            mock_prop.side_effect = [False, True]
            unit.prep_load(lane, gcmd=gcmd)

        # Only the one move_to call from the homing loop, no extra retract call
        assert move_to_mock.call_count == 1
        unit.lane_loaded.assert_called_once_with(lane, gcmd=gcmd)

    def test_not_homed_skips_lane_loaded(self):
        unit = _make_vivid()
        lane = MagicMock()
        lane.calibrated_lane = True
        lane.dist_hub = 200.0
        lane.move_to.return_value = (False, 0.0, False)
        gcmd = MagicMock()
        unit.lane_loading = MagicMock()
        unit.select_lane = MagicMock()
        unit.lane_loaded = MagicMock()

        unit.prep_load(lane, gcmd=gcmd)

        unit.lane_loaded.assert_not_called()
        # Steppers are disabled regardless of homing result
        unit.selector_stepper_obj.do_enable.assert_called_with(False)


# ── eject_lane ────────────────────────────────────────────────────────────────

class TestEjectLane:
    def test_calls_select_and_unselect(self):
        unit = _make_vivid()
        lane = MagicMock()
        lane.dist_hub = 200.0
        unit.select_lane = MagicMock()
        unit.unselect_lane = MagicMock()
        gcmd = MagicMock()

        unit.eject_lane(lane, gcmd=gcmd)

        unit.select_lane.assert_called_once_with(lane, gcmd=gcmd)
        unit.unselect_lane.assert_called_once()

    def test_disables_steppers(self):
        unit = _make_vivid()
        lane = MagicMock()
        lane.dist_hub = 200.0
        unit.select_lane = MagicMock()
        unit.unselect_lane = MagicMock()
        gcmd = MagicMock()

        unit.eject_lane(lane, gcmd=gcmd)

        unit.selector_stepper_obj.do_enable.assert_called_with(False)
        unit.drive_stepper_obj.do_enable.assert_called_with(False)

    def test_adjusts_distance_when_dist_hub_over_400(self):
        from extras.AFC_lane import MoveDirection
        unit = _make_vivid()
        lane = MagicMock()
        lane.hub_obj = MagicMock()
        lane.hub_obj.hub_clear_move_dis = 65
        lane.dist_hub = 600.0  # > 400 → should subtract LANE_OVERSHOOT+100
        unit.select_lane = MagicMock()
        unit.unselect_lane = MagicMock()
        gcmd = MagicMock()

        unit.eject_lane(lane, gcmd=gcmd)

        expected_dist = (600.0 - (AFC_vivid.LANE_OVERSHOOT + 100) - \
                         lane.hub_obj.hub_clear_move_dis - lane.homing_overshoot) * MoveDirection.NEG
        call_args = lane.move_to.call_args[0]
        assert call_args[0] == expected_dist

    def test_does_not_adjust_distance_when_dist_hub_at_or_below_400(self):
        from extras.AFC_lane import MoveDirection
        unit = _make_vivid()
        lane = MagicMock()
        lane.dist_hub = 300.0  # <= 400 → full dist used
        unit.select_lane = MagicMock()
        unit.unselect_lane = MagicMock()
        gcmd = MagicMock()

        unit.eject_lane(lane, gcmd=gcmd)

        expected_dist = 300.0 * MoveDirection.NEG
        call_args = lane.move_to.call_args[0]
        assert call_args[0] == expected_dist

    def test_treats_hub_clear_move_dis_as_zero_when_no_hub_obj(self):
        """The hub_clear_move_dis ternary takes its False branch (0) when
        lane.hub_obj is None, rather than raising on hub_obj.hub_clear_move_dis."""
        from extras.AFC_lane import MoveDirection
        unit = _make_vivid()
        lane = MagicMock()
        lane.hub_obj = None
        lane.dist_hub = 600.0  # > 400 → should subtract LANE_OVERSHOOT+100 only
        unit.select_lane = MagicMock()
        unit.unselect_lane = MagicMock()
        gcmd = MagicMock()

        unit.eject_lane(lane, gcmd=gcmd)

        expected_dist = (600.0 - (AFC_vivid.LANE_OVERSHOOT + 100) - \
                         lane.homing_overshoot) * MoveDirection.NEG
        call_args = lane.move_to.call_args[0]
        assert call_args[0] == expected_dist


# ── U1 coil check ─────────────────────────────────────────────────────────────

BASE_LOG = ("ViViD ViViD_1: e3 coil check for lane4: attempt={attempt}/2 total=50.0mm "
            "material={material} soft={soft} path_start={start} final_end={end} "
            "path_delta={delta} gentle_threshold={threshold} confirmed={confirmed} "
            "final_reads={reads}")
NO_COIL = ("ViViD ViViD_1: filament did not reach the gears of e3, no coil response after "
           "the 50.0mm push for lane4 (delta {delta}, needs {threshold})")


def _coil_extruder(reads=None, tool_start="buffer", sensor_name="e3_filament", tool_stn=50):
    extruder = MagicMock()
    extruder.name = "e3"
    extruder.tool_start = tool_start
    extruder.tool_stn = tool_stn
    extruder.filament_sensor_name = sensor_name
    extruder.toolhead_extruder.nozzle_diameter = 0.4
    extruder.toolhead_extruder.binding_probe.sensor.get_coil_freq.side_effect = reads or []
    return extruder


def _coil_lane(extruder, material="PLA", states=None):
    lane = MagicMock()
    lane.name = "lane4"
    lane.material = material
    lane.extruder_obj = extruder
    lane.short_move_dis = 10
    lane.dist_hub = 310.0
    lane.hub_obj.afc_bowden_length = 1461.85
    lane.is_direct_dist.return_value = False
    lane.get_toolhead_endstop.return_value = "buffer_endstop"
    lane.move_to.return_value = (True, 40.0, AFCMoveWarning.NONE)
    lane.get_toolhead_pre_sensor_state.side_effect = states if states is not None else []
    return lane


def _coil_unit(enabled=True):
    unit = _make_vivid(values={"u1_coil_check": enabled})
    unit.afc.toolhead = MagicMock()
    unit.afc.move_e_pos = MagicMock()
    unit.afc.homing_enabled = True
    unit.afc.home_to_tool = True
    unit.afc.tool_homing_distance = 200
    unit.afc.tool_max_load_checks = 4
    unit.afc.function.in_print.return_value = True
    unit.gcode = MagicMock()
    return unit


class TestU1CoilCheckInit:
    def test_defaults_off(self):
        unit = _make_vivid()
        assert unit.u1_coil_check is False
        assert unit._coil_baseline is None

    def test_reads_option(self):
        assert _make_vivid(values={"u1_coil_check": True}).u1_coil_check is True


class TestLaneToolLoadedGears:
    def test_reads_baseline_when_check_applies(self):
        unit = _coil_unit()
        extruder = _coil_extruder([1234.5])
        lane = _coil_lane(extruder)
        with patch.object(afcBoxTurtle, "lane_tool_loaded_gears") as base:
            unit.lane_tool_loaded_gears(lane, gcmd=GCMD)
        base.assert_called_once_with(lane, gcmd=GCMD)
        assert unit._coil_baseline == 1234.5

    def test_leaves_baseline_when_check_off(self):
        unit = _coil_unit(enabled=False)
        extruder = _coil_extruder([1234.5])
        lane = _coil_lane(extruder)
        with patch.object(afcBoxTurtle, "lane_tool_loaded_gears") as base:
            unit.lane_tool_loaded_gears(lane, gcmd=GCMD)
        base.assert_called_once_with(lane, gcmd=GCMD)
        assert unit._coil_baseline is None
        extruder.toolhead_extruder.binding_probe.sensor.get_coil_freq.assert_not_called()


class TestU1CoilApplies:
    def test_option_on_and_u1_head(self):
        assert _coil_unit()._u1_coil_applies(_coil_extruder()) is True

    def test_option_off_on_u1_head(self):
        assert _coil_unit(enabled=False)._u1_coil_applies(_coil_extruder()) is False

    def test_option_on_other_head(self):
        assert _coil_unit()._u1_coil_applies(_coil_extruder(sensor_name=None)) is False


class TestCoilSignal:
    def test_returns_reading(self):
        assert _coil_unit()._coil_signal(_coil_extruder(["1500.5"])) == 1500.5

    def test_none_without_probe(self):
        extruder = _coil_extruder()
        extruder.toolhead_extruder.binding_probe = None
        assert _coil_unit()._coil_signal(extruder) is None

    def test_none_when_sensor_has_no_coil_read(self):
        extruder = _coil_extruder()
        extruder.toolhead_extruder.binding_probe.sensor = MagicMock(spec=[])
        assert _coil_unit()._coil_signal(extruder) is None

    def test_none_and_debug_log_when_read_raises(self):
        unit = _coil_unit()
        extruder = _coil_extruder([OSError("mcu gone")])
        assert unit._coil_signal(extruder) is None
        assert unit.logger.messages == [
            ("debug", "ViViD ViViD_1: U1 coil read failed: mcu gone")]

    def test_none_when_not_finite(self):
        assert _coil_unit()._coil_signal(_coil_extruder([float("nan")])) is None


class TestCoilText:
    def test_value(self):
        assert AFC_vivid._coil_text(12.34) == "12.3"

    def test_none(self):
        assert AFC_vivid._coil_text(None) == "unavailable"


class TestIsSoft:
    @pytest.mark.parametrize("material,expected", [
        ("TPU-95A", True), ("tpu", True), ("TPE", True), ("flex", True),
        ("PLA", False), ("", False), (None, False)])
    def test_material(self, material, expected):
        assert _coil_unit()._is_soft(material) is expected


class TestU1PushSpeed:
    @pytest.mark.parametrize("nozzle,material,expected", [
        (0.2, "TPU", 60.0), (0.2, "PLA", 210.0), (0.4, "TPU", 200.0), (0.4, "PLA", 360.0),
        (None, "PLA", 360.0)])
    def test_speed(self, nozzle, material, expected):
        extruder = _coil_extruder()
        extruder.toolhead_extruder.nozzle_diameter = nozzle
        lane = _coil_lane(extruder, material=material)
        assert _coil_unit()._u1_push_speed(lane, extruder) == expected


class TestU1CoilCheck:
    def _check(self, reads, baseline=1000.0, material="PLA"):
        unit = _coil_unit()
        unit._coil_baseline = baseline
        extruder = _coil_extruder(reads)
        lane = _coil_lane(extruder, material=material)
        return unit, unit._u1_coil_check(lane, extruder, 50.0, 1)

    def test_confirmed_on_first_read_stops_reading(self):
        unit, failure = self._check([1400.0])
        assert failure is None
        assert unit.logger.messages == [
            ("info", BASE_LOG.format(attempt=1, material="PLA", soft=0, start="1000.0",
                                     end="1400.0", delta="400.0", threshold="400.0",
                                     confirmed=1, reads=1)),
            ("info", "ViViD ViViD_1: lane4 reached the nozzle of e3 (coil delta 400.0)")]

    def test_below_threshold_reads_twice_and_keeps_larger_delta(self):
        unit, failure = self._check([1399.0, 1100.0])
        assert failure == NO_COIL.format(delta="399.0", threshold="400.0")
        assert unit.logger.messages == [
            ("info", BASE_LOG.format(attempt=1, material="PLA", soft=0, start="1000.0",
                                     end="1399.0", delta="399.0", threshold="400.0",
                                     confirmed=0, reads=2))]

    def test_second_read_can_confirm(self):
        unit, failure = self._check([1100.0, 600.0])
        assert failure is None
        assert unit.logger.messages[0] == (
            "info", BASE_LOG.format(attempt=1, material="PLA", soft=0, start="1000.0",
                                    end="600.0", delta="400.0", threshold="400.0",
                                    confirmed=1, reads=2))

    def test_soft_material_uses_soft_threshold(self):
        unit, failure = self._check([1266.7], material="TPU")
        assert failure is None
        assert unit.logger.messages[0] == (
            "info", BASE_LOG.format(attempt=1, material="TPU", soft=1, start="1000.0",
                                    end="1266.7", delta="266.7", threshold="266.7",
                                    confirmed=1, reads=1))

    def test_no_baseline_cannot_confirm(self):
        unit, failure = self._check([1400.0, 1500.0], baseline=None)
        assert failure == NO_COIL.format(delta="unavailable", threshold="400.0")
        assert unit.logger.messages == [
            ("info", BASE_LOG.format(attempt=1, material="PLA", soft=0, start="unavailable",
                                     end="1400.0", delta="unavailable", threshold="400.0",
                                     confirmed=0, reads=2))]

    def test_unreadable_final_cannot_confirm(self):
        unit, failure = self._check([OSError("a"), OSError("b")])
        assert failure == NO_COIL.format(delta="unavailable", threshold="400.0")
        assert unit.logger.messages[-1] == (
            "info", BASE_LOG.format(attempt=1, material="PLA", soft=0, start="1000.0",
                                    end="unavailable", delta="unavailable", threshold="400.0",
                                    confirmed=0, reads=2))

    def test_unknown_material_logged(self):
        unit, failure = self._check([1400.0], material=None)
        assert failure is None
        assert "material=UNKNOWN soft=0" in unit.logger.messages[0][1]


class TestU1FeedToSensor:
    FAIL_FEED = ("ViViD ViViD_1: filament did not reach the gears of e3, the retry feed did "
                 "not reach the toolhead sensor for lane4")

    def test_already_at_sensor_does_not_move(self):
        unit = _coil_unit()
        extruder = _coil_extruder()
        lane = _coil_lane(extruder, states=[True])
        assert unit._u1_feed_to_sensor(lane, extruder, gcmd=GCMD) is None
        lane.move_to.assert_not_called()

    def test_homes_the_bowden_when_homing(self):
        unit = _coil_unit()
        extruder = _coil_extruder()
        lane = _coil_lane(extruder, states=[False, True])
        assert unit._u1_feed_to_sensor(lane, extruder, gcmd=GCMD) is None
        lane.move_to.assert_called_once_with(1461.85, SpeedMode.SHORT,
                                             endstop="buffer_endstop", use_homing=True,
                                             gcmd=GCMD)

    def test_homes_dist_hub_on_direct_dist(self):
        unit = _coil_unit()
        extruder = _coil_extruder()
        lane = _coil_lane(extruder, states=[False, True])
        lane.is_direct_dist.return_value = True
        assert unit._u1_feed_to_sensor(lane, extruder, gcmd=GCMD) is None
        lane.move_to.assert_called_once_with(310.0, SpeedMode.SHORT,
                                             endstop="buffer_endstop", use_homing=True,
                                             gcmd=GCMD)

    @pytest.mark.parametrize("enabled,home_to_tool", [(False, True), (True, False)])
    def test_short_moves_without_homing(self, enabled, home_to_tool):
        unit = _coil_unit()
        unit.afc.homing_enabled = enabled
        unit.afc.home_to_tool = home_to_tool
        unit.afc.tool_homing_distance = 20
        extruder = _coil_extruder()
        lane = _coil_lane(extruder, states=[False, False, True])
        assert unit._u1_feed_to_sensor(lane, extruder, gcmd=GCMD) is None
        assert lane.move_to.call_count == 2
        lane.move_to.assert_called_with(10, SpeedMode.SHORT,
                                        endstop="buffer_endstop", use_homing=False,
                                        gcmd=GCMD)

    def test_reports_homing_error(self):
        unit = _coil_unit()
        extruder = _coil_extruder()
        lane = _coil_lane(extruder, states=[False])
        lane.move_to.return_value = (False, 0.0, AFCMoveWarning.ERROR)
        assert unit._u1_feed_to_sensor(lane, extruder, gcmd=GCMD) == (
            "ViViD ViViD_1: filament did not reach the gears of e3, homing error on the "
            "retry feed for lane4")

    def test_reports_never_reached(self):
        unit = _coil_unit()
        extruder = _coil_extruder()
        lane = _coil_lane(extruder, states=[False, False, False])
        assert unit._u1_feed_to_sensor(lane, extruder, gcmd=GCMD) == self.FAIL_FEED
        assert lane.move_to.call_count == 2


class TestU1ReleaseBuffer:
    def test_skipped_on_a_real_toolhead_sensor(self):
        unit = _coil_unit()
        extruder = _coil_extruder(tool_start="e3_pin")
        lane = _coil_lane(extruder, states=[True])
        assert unit._u1_release_buffer(lane, extruder, gcmd=GCMD) is None
        lane.unsync_to_extruder.assert_not_called()
        lane.move_advanced.assert_not_called()

    def test_already_clear_resyncs(self):
        unit = _coil_unit()
        extruder = _coil_extruder()
        lane = _coil_lane(extruder, states=[False])
        assert unit._u1_release_buffer(lane, extruder, gcmd=GCMD) is None
        lane.unsync_to_extruder.assert_called_once_with(gcmd=GCMD)
        lane.move_advanced.assert_not_called()
        lane.sync_to_extruder.assert_called_once_with(gcmd=GCMD)

    def test_retracts_until_released(self):
        unit = _coil_unit()
        extruder = _coil_extruder()
        lane = _coil_lane(extruder, states=[True, True, False])
        assert unit._u1_release_buffer(lane, extruder, gcmd=GCMD) is None
        assert lane.move_advanced.call_args_list == [call(-10, SpeedMode.SHORT, gcmd=GCMD)] * 2
        lane.sync_to_extruder.assert_called_once_with(gcmd=GCMD)

    def test_fails_past_the_max_checks(self):
        unit = _coil_unit()
        extruder = _coil_extruder()
        lane = _coil_lane(extruder, states=[True] * 5)
        assert unit._u1_release_buffer(lane, extruder, gcmd=GCMD) == (
            "ViViD ViViD_1: buffer did not release after 4 short moves for lane4")
        assert lane.move_advanced.call_count == 5
        lane.sync_to_extruder.assert_not_called()


class TestU1RetryPush:
    def test_undoes_feeds_and_pushes_in_order(self):
        unit = _coil_unit()
        unit._coil_baseline = 1.0
        extruder = _coil_extruder([2000.0])
        lane = _coil_lane(extruder, states=[True, False])
        order = MagicMock()
        order.attach_mock(unit.afc.move_e_pos, "move")
        order.attach_mock(lane.unsync_to_extruder, "unsync")
        order.attach_mock(lane.sync_to_extruder, "sync")
        order.attach_mock(lane.activate_toolhead_extruder, "activate")

        assert unit._u1_retry_push(lane, extruder, 50.0, 14.0, gcmd=GCMD) is None

        assert order.mock_calls == [
            call.move(-50.0, 3.0, "ViViD undo push", wait_tool=True),
            call.unsync(gcmd=GCMD),
            call.sync(gcmd=GCMD),
            call.activate(),
            call.move(8.0, 3.0, "ViViD bite", wait_tool=True),
            call.move(28.0, 5.0, "ViViD capture", wait_tool=True),
            call.move(14.0, 6.0, "ViViD to nozzle", wait_tool=True),
            call.unsync(gcmd=GCMD),
            call.sync(gcmd=GCMD),
        ]
        assert unit._coil_baseline == 2000.0

    def test_feed_failure_stops_before_the_push(self):
        unit = _coil_unit()
        unit._coil_baseline = 1.0
        extruder = _coil_extruder([2000.0])
        lane = _coil_lane(extruder, states=[False])
        lane.move_to.return_value = (False, 0.0, AFCMoveWarning.ERROR)
        failure = unit._u1_retry_push(lane, extruder, 50.0, 14.0, gcmd=GCMD)
        assert failure is not None and "homing error" in failure
        unit.afc.move_e_pos.assert_called_once_with(-50.0, 3.0, "ViViD undo push", wait_tool=True)
        lane.sync_to_extruder.assert_not_called()
        assert unit._coil_baseline == 1.0


class TestU1ConfirmLoad:
    RETRY_LOG = "{}: retrying lane4, attempt 2 of 2".format(
        NO_COIL.format(delta="100.0", threshold="400.0"))

    def test_first_attempt_confirmed_does_not_retry(self):
        unit = _coil_unit()
        unit._coil_baseline = 1000.0
        extruder = _coil_extruder([1500.0])
        lane = _coil_lane(extruder)
        assert unit._u1_confirm_load(lane, extruder, gcmd=GCMD) is None
        unit.gcode.run_script_from_command.assert_not_called()
        unit.afc.move_e_pos.assert_not_called()

    def test_retry_confirmed(self):
        unit = _coil_unit()
        unit._coil_baseline = 1000.0
        # first check 2 reads, baseline of the retry, its first read
        extruder = _coil_extruder([1100.0, 1100.0, 1000.0, 1500.0])
        lane = _coil_lane(extruder, states=[True, False])
        assert unit._u1_confirm_load(lane, extruder, gcmd=GCMD) is None
        unit.gcode.run_script_from_command.assert_called_once_with(
            "MOVE_TO_DISCARD_FILAMENT_POSITION\nM400")
        assert unit.logger.messages == [
            ("info", BASE_LOG.format(attempt=1, material="PLA", soft=0, start="1000.0",
                                     end="1100.0", delta="100.0", threshold="400.0",
                                     confirmed=0, reads=2)),
            ("raw", self.RETRY_LOG),
            ("info", BASE_LOG.format(attempt=2, material="PLA", soft=0, start="1000.0",
                                     end="1500.0", delta="500.0", threshold="400.0",
                                     confirmed=1, reads=1)),
            ("info", "ViViD ViViD_1: lane4 reached the nozzle of e3 (coil delta 500.0)"),
        ]

    def test_attempts_run_out(self):
        unit = _coil_unit()
        unit._coil_baseline = 1000.0
        extruder = _coil_extruder([1100.0, 1100.0, 1000.0, 1100.0, 1100.0])
        lane = _coil_lane(extruder, states=[True, False])
        assert unit._u1_confirm_load(lane, extruder, gcmd=GCMD) == (
            NO_COIL.format(delta="100.0", threshold="400.0")
            + ", attempt 2 of 2. Load lane4 again to run the push and the coil check again, "
            "or SET_LANE_LOADED LANE=lane4 if it is loaded.")

    def test_retry_that_cannot_run_returns_its_failure(self):
        unit = _coil_unit()
        unit._coil_baseline = 1000.0
        extruder = _coil_extruder([1100.0, 1100.0])
        lane = _coil_lane(extruder, states=[False])
        lane.move_to.return_value = (False, 0.0, AFCMoveWarning.ERROR)
        assert unit._u1_confirm_load(lane, extruder, gcmd=GCMD) == (
            "ViViD ViViD_1: filament did not reach the gears of e3, homing error on the "
            "retry feed for lane4")

    def test_tool_stn_too_short_to_retry(self):
        unit = _coil_unit()
        unit._coil_baseline = 1000.0
        extruder = _coil_extruder([1100.0, 1100.0], tool_stn=36)
        lane = _coil_lane(extruder)
        failure = unit._u1_confirm_load(lane, extruder, gcmd=GCMD)
        assert failure == (
            "ViViD ViViD_1: filament did not reach the gears of e3, no coil response after "
            "the 36.0mm push for lane4 (delta 100.0, needs 400.0). e3 tool_stn 36.0mm leaves "
            "no push to the nozzle after the 8.0mm bite and the 28.0mm capture, so it cannot "
            "be retried")
        unit.gcode.run_script_from_command.assert_not_called()

    def test_unset_tool_stn_counts_as_zero(self):
        unit = _coil_unit()
        unit._coil_baseline = 1000.0
        extruder = _coil_extruder([1100.0, 1100.0], tool_stn=None)
        lane = _coil_lane(extruder)
        failure = unit._u1_confirm_load(lane, extruder, gcmd=GCMD)
        assert failure.endswith("e3 tool_stn 0.0mm leaves no push to the nozzle after the "
                                "8.0mm bite and the 28.0mm capture, so it cannot be retried")


class TestUnitConfirmToolLoad:
    def test_off_passes_without_touching_anything(self):
        unit = _coil_unit(enabled=False)
        extruder = _coil_extruder()
        lane = _coil_lane(extruder)
        assert unit.unit_confirm_tool_load(lane, extruder, gcmd=GCMD) is True
        unit.afc.toolhead.wait_moves.assert_not_called()
        unit.afc.error.handle_lane_failure.assert_not_called()

    def test_confirmed_waits_for_the_queued_push(self):
        unit = _coil_unit()
        unit._coil_baseline = 1000.0
        extruder = _coil_extruder([1500.0])
        lane = _coil_lane(extruder)
        assert unit.unit_confirm_tool_load(lane, extruder, gcmd=GCMD) is True
        unit.afc.toolhead.wait_moves.assert_called_once_with()
        unit.afc.error.handle_lane_failure.assert_not_called()
        lane.unsync_to_extruder.assert_not_called()

    @pytest.mark.parametrize("in_print", [True, False])
    def test_failure_unsyncs_and_reports(self, in_print):
        unit = _coil_unit()
        unit.afc.function.in_print.return_value = in_print
        extruder = _coil_extruder()
        lane = _coil_lane(extruder)
        unit._u1_confirm_load = MagicMock(return_value="no coil")
        assert unit.unit_confirm_tool_load(lane, extruder, gcmd=GCMD) is False
        lane.unsync_to_extruder.assert_called_once_with(gcmd=GCMD)
        unit.afc.error.handle_lane_failure.assert_called_once_with(lane, "no coil",
                                                                   pause=in_print, gcmd=GCMD)


class TestLoadSequenceCoilHook:
    """The hook in `load_sequence`, on the ram path after the load's own steps."""

    def _make(self):
        afc = _make_afc()
        afc._check_extruder_temp = MagicMock(return_value=False)
        afc.save_vars = MagicMock()
        afc.homing_enabled = True
        afc.gcode_move = MagicMock()
        afc.gcode_move.last_position = [0.0, 0.0, 0.0, 0.0]
        lane = _make_afc_lane()
        lane.custom_load_cmd = None
        lane.hub_obj = None
        lane.loaded_to_hub = False
        lane.is_direct_hub = MagicMock(return_value=True)
        lane.get_toolhead_pre_sensor_state = MagicMock(return_value=True)
        lane.sync_to_extruder = MagicMock()
        lane.set_tool_loaded = MagicMock()
        lane.enable_buffer = MagicMock()
        hub = MagicMock()
        extruder = MagicMock()
        extruder.tool_end = False
        return afc, lane, hub, extruder

    def _unit(self, lane, hook=None):
        spec = ["load_then_home", "lane_tool_loaded_gears", "lane_tool_loaded"]
        if hook is not None:
            spec.append("unit_confirm_tool_load")
        lane.unit_obj = MagicMock(spec=spec)
        lane.unit_obj.load_then_home.return_value = (None, None, AFCMoveWarning.NONE)
        if hook is not None:
            lane.unit_obj.unit_confirm_tool_load.return_value = hook

    def test_hook_false_stops_before_the_lane_is_reported_loaded(self):
        afc, lane, hub, extruder = self._make()
        self._unit(lane, hook=False)
        assert afc.load_sequence(lane, hub, extruder, gcmd=GCMD) is False
        lane.unit_obj.unit_confirm_tool_load.assert_called_once_with(lane, extruder, gcmd=GCMD)
        lane.set_tool_loaded.assert_not_called()

    def test_hook_true_reports_loaded(self):
        afc, lane, hub, extruder = self._make()
        self._unit(lane, hook=True)
        assert afc.load_sequence(lane, hub, extruder, gcmd=GCMD) is True
        lane.unit_obj.unit_confirm_tool_load.assert_called_once_with(lane, extruder, gcmd=GCMD)
        lane.set_tool_loaded.assert_called_once_with(normal_toolchange=True, gcmd=GCMD)

    def test_unit_without_hook_reports_loaded(self):
        afc, lane, hub, extruder = self._make()
        self._unit(lane)
        assert afc.load_sequence(lane, hub, extruder, gcmd=GCMD) is True
        lane.set_tool_loaded.assert_called_once_with(normal_toolchange=True, gcmd=GCMD)

    def test_load_to_gears_skips_the_hook(self):
        afc, lane, hub, extruder = self._make()
        self._unit(lane, hook=False)
        assert afc.load_sequence(lane, hub, extruder, load_to_gears=True, gcmd=GCMD) is True
        lane.unit_obj.unit_confirm_tool_load.assert_not_called()
