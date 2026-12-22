"""
Unit tests for extras/AFC_prep.py

Covers:
  - afcPrep attribute initialization
  - _rename: delegates to gcode.register_command
  - _rename_macros: only renames once, respects dis_unload_macro flag
  - PREP: error when unit file missing or malformed JSON
  - _td1_prep: logic branches for TD-1 presence
"""

from __future__ import annotations

import json
import os
import tempfile
from unittest.mock import ANY, MagicMock, patch, call
import pytest

from extras.AFC_prep import afcPrep

# The command context the tests pass where the code only hands it on
GCMD = MagicMock(name="gcmd")


# ── Helpers ───────────────────────────────────────────────────────────────────

def _make_prep(values=None):
    """Build an afcPrep instance bypassing __init__."""
    prep = afcPrep.__new__(afcPrep)

    from tests.conftest import MockAFC, MockPrinter, MockLogger

    afc = MockAFC()
    printer = MockPrinter(afc=afc)

    prep.printer = printer
    prep.afc = afc
    prep.logger = afc.logger
    prep.delay = 0.1
    prep.enable = False
    prep.dis_unload_macro = False
    prep.get_td1_data = False
    prep.rename_occurred = False
    prep.assignTcmd = True

    if values:
        for k, v in values.items():
            setattr(prep, k, v)

    return prep


# ── Initialization defaults ───────────────────────────────────────────────────

class TestPrepInit:
    def test_rename_occurred_initially_false(self):
        p = _make_prep()
        assert p.rename_occurred is False

    def test_assign_tcmd_initially_true(self):
        p = _make_prep()
        assert p.assignTcmd is True

    def test_delay_default(self):
        p = _make_prep()
        assert p.delay == 0.1

# ── _rename_macros ────────────────────────────────────────────────────────────

class TestRenameMacros:
    def _setup_error_obj(self, prep):
        prep.afc.error.BASE_RESUME_NAME = "RESUME"
        prep.afc.error.AFC_RENAME_RESUME_NAME = "_AFC_RENAMED_RESUME_"
        prep.afc.error.cmd_AFC_RESUME = MagicMock()
        prep.afc.error.cmd_AFC_RESUME_help = "help"
        prep.afc.error.BASE_PAUSE_NAME = "PAUSE"
        prep.afc.error.AFC_RENAME_PAUSE_NAME = "_AFC_RENAMED_PAUSE_"
        prep.afc.error.cmd_AFC_PAUSE = MagicMock()

    def test_rename_macros_only_runs_once(self):
        """Second call to _rename_macros should be a no-op (rename_occurred guard)."""
        prep = _make_prep({"dis_unload_macro": True})  # skip UNLOAD_FILAMENT rename
        self._setup_error_obj(prep)
        prep.afc.function._rename = MagicMock()
        prep._rename_macros()
        count_after_first = prep.afc.function._rename.call_count
        prep._rename_macros()  # Second call should be a no-op
        assert prep.afc.function._rename.call_count == count_after_first  # no additional calls

    def test_rename_occurred_set_after_first_call(self):
        prep = _make_prep({"dis_unload_macro": True})
        self._setup_error_obj(prep)
        prep.afc.function._rename = MagicMock()
        prep._rename_macros()
        assert prep.rename_occurred is True

    def test_unload_filament_renamed_by_default(self):
        prep = _make_prep()
        self._setup_error_obj(prep)
        prep.afc.BASE_UNLOAD_FILAMENT = "UNLOAD_FILAMENT"
        prep.afc.RENAMED_UNLOAD_FILAMENT = "_AFC_RENAMED_UNLOAD_FILAMENT_"
        prep.afc.cmd_TOOL_UNLOAD = MagicMock()
        prep.afc.cmd_TOOL_UNLOAD_help = "help"
        prep.afc.function._rename = MagicMock()
        prep._rename_macros()
        # Expect 3 renames: RESUME, PAUSE, UNLOAD_FILAMENT
        assert prep.afc.function._rename.call_count == 3

    def test_unload_filament_not_renamed_when_disabled(self):
        prep = _make_prep({"dis_unload_macro": True})
        self._setup_error_obj(prep)
        prep.afc.BASE_UNLOAD_FILAMENT = "UNLOAD_FILAMENT"
        prep.afc.function._rename = MagicMock()
        prep._rename_macros()
        # Expect only 2 renames: RESUME + PAUSE
        assert prep.afc.function._rename.call_count == 2
    
    def test_rename_occurred(self):
        prep = _make_prep({"rename_occurred": True})
        self._setup_error_obj(prep)
        prep.afc.function._rename = MagicMock()
        prep._rename_macros()
        # Expect only 2 renames: RESUME + PAUSE
        assert prep.afc.function._rename.call_count == 0


# ── _td1_prep ─────────────────────────────────────────────────────────────────

class TestTd1Prep:
    def test_no_td1_skips_data_capture(self):
        prep = _make_prep()
        prep.afc.td1_present = False
        prep.afc.function.get_current_lane_obj.return_value = None
        # Should not raise or try to iterate lanes
        prep._td1_prep(overrall_status=True, gcmd=MagicMock())

    def test_td1_present_no_current_lane_no_error_captures_data(self):
        prep = _make_prep({"get_td1_data": True})
        prep.afc.td1_present = True
        prep.afc.function.get_current_lane_obj.return_value = None
        prep.afc.function.check_for_td1_error.return_value = (False, None)
        lane = MagicMock()
        lane.load_state = True
        lane.prep_state = True
        lane.get_td1_data.return_value = (True, "data")
        prep.afc.lanes = {"lane1": lane}
        prep._td1_prep(overrall_status=True, gcmd=MagicMock())
        lane.get_td1_data.assert_called()

    def test_td1_present_with_current_lane_skips_capture(self):
        prep = _make_prep({"get_td1_data": True})
        prep.afc.td1_present = True
        cur_lane = MagicMock()
        cur_lane.unit_obj = MagicMock()
        prep.afc.function.get_current_lane_obj.return_value = cur_lane
        prep.afc.function.check_for_td1_error.return_value = (False, None)
        lane = MagicMock()
        lane.get_td1_data = MagicMock()
        prep.afc.lanes = {"lane1": lane}
        prep._td1_prep(overrall_status=True, gcmd=MagicMock())
        lane.get_td1_data.assert_not_called()

    def test_overall_status_false_skips_capture(self):
        prep = _make_prep({"get_td1_data": True})
        prep.afc.td1_present = True
        prep.afc.function.get_current_lane_obj.return_value = None
        prep.afc.function.check_for_td1_error.return_value = (False, None)
        lane = MagicMock()
        lane.get_td1_data = MagicMock()
        prep.afc.lanes = {"lane1": lane}
        prep._td1_prep(overrall_status=False, gcmd=MagicMock())
        lane.get_td1_data.assert_not_called()


class TestPrepRestoreFilamentInfo:
    def _run_prep(self, lane_vars, spoolman=None, tmp_path=None, current_lane_obj=None,
                  filament_id="", snapmaker_printer=False):
        from tests.conftest import MockConfig, MockPrinter, MockAFC

        afc = MockAFC()
        printer = MockPrinter(afc=afc)
        printer.state_message = "Printer is ready"
        prep = afcPrep(MockConfig(name="AFC_prep", printer=printer))
        prep.handle_connect = MagicMock()
        prep.afc = afc
        prep.logger = afc.logger
        prep._rename_macros = MagicMock()
        prep._td1_prep = MagicMock()
        prep._wait_for_spool_data = MagicMock()

        (tmp_path / "vars.unit").write_text(json.dumps({"unit1": {"lane1": lane_vars}}))
        afc.VarFile = str(tmp_path / "vars")
        afc.spoolman = spoolman
        afc.tools = {}
        afc.buffers = {}
        afc.snapmaker_printer = snapmaker_printer
        afc.current = "lane1"
        afc.bypass = MagicMock()
        afc.bypass.name = "bypass"
        afc.bypass.filament_present = False
        for attr in ("handle_moonraker_connect", "print_version", "save_vars",
                     "get_bypass_state", "spool"):
            setattr(afc, attr, MagicMock())
        afc.verify_macro_positions = MagicMock(return_value="")

        lane_stub = MagicMock()
        lane_stub.multi_hubs_found = False

        class _Lanes(dict):
            def append(self, name):
                self[name] = lane_stub

        unit = MagicMock()
        unit.lanes = _Lanes()
        unit.full_name = ["unit1"]
        unit.system_Test.return_value = True
        # Fixed rather than left as a bare MagicMock, so the "Prepping lanes" and logo
        # log messages are deterministic and assertable by tests that check the exact
        # message list.
        unit.type = "Box_Turtle"
        unit.logo = "<logo>"
        lane = MagicMock()
        lane.name = "lane1"
        lane.unit = "unit1"
        lane.spool_id = None
        lane.spool_vendor = ""
        lane.filament_name = ""
        lane.filament_id = filament_id
        lane.runout_lane = None
        lane.map = None
        lane.unit_obj = unit
        afc.units = {"unit1": unit}
        afc.lanes = {"lane1": lane}
        afc.function.get_current_lane_obj.return_value = (
            lane if current_lane_obj is True else current_lane_obj)

        gcmd = MagicMock()
        afc._test_gcmd = gcmd
        prep.PREP(gcmd)
        return lane, afc

    def test_restores_vendor_and_name_without_spoolman(self, tmp_path):
        lane, _ = self._run_prep({"spool_vendor": "Polymaker",
                               "filament_name": "PolyTerra PLA"}, tmp_path=tmp_path)
        assert lane.spool_vendor == "Polymaker"
        assert lane.filament_name == "PolyTerra PLA"

    def test_restores_multi_color_without_spoolman(self, tmp_path):
        lane, _ = self._run_prep({"color": "#FFD700",
                                  "multi_color_hexes": ["FFD700", "C0C0C0"],
                                  "color_mode": "coaxial"}, tmp_path=tmp_path)
        assert lane.color == "#FFD700"
        assert lane.multi_color == ["FFD700", "C0C0C0"]
        assert lane.color_mode == "coaxial"

    def test_null_multi_color_values_restore_as_empty(self, tmp_path):
        lane, _ = self._run_prep({"color": "#FFD700",
                                  "multi_color_hexes": None,
                                  "color_mode": None}, tmp_path=tmp_path)
        assert lane.multi_color == []
        assert lane.color_mode == ""

    def test_missing_keys_leave_vendor_and_name_unchanged(self, tmp_path):
        lane, _ = self._run_prep({"material": "PLA"}, tmp_path=tmp_path)
        assert lane.spool_vendor == ""
        assert lane.filament_name == ""

    def test_vendor_key_alone_does_not_set_name(self, tmp_path):
        lane, _ = self._run_prep({"spool_vendor": "Elegoo"}, tmp_path=tmp_path)
        assert lane.spool_vendor == "Elegoo"
        assert lane.filament_name == ""

    def test_name_key_alone_does_not_set_vendor(self, tmp_path):
        lane, _ = self._run_prep({"filament_name": "PLA"}, tmp_path=tmp_path)
        assert lane.spool_vendor == ""
        assert lane.filament_name == "PLA"

    def test_spoolman_with_spool_id_restores_saved_values_then_asks_spoolman(self, tmp_path):
        # a lookup that fails (moonraker not connected to Spoolman yet) must not leave the
        # lane without its filament data
        lane, afc = self._run_prep({"spool_id": 5, "spool_vendor": "Saved",
                                    "filament_name": "Saved name", "material": "PLA",
                                    "color": "#3584E4", "weight": "53.7"},
                                   spoolman=MagicMock(), tmp_path=tmp_path)
        afc.spool.set_spoolID.assert_called_once()
        args, kwargs = afc.spool.set_spoolID.call_args
        assert args == (lane, 5)
        assert kwargs["save_vars"] is False
        assert callable(kwargs["on_done"])
        assert kwargs["gcmd"] is afc._test_gcmd
        assert (lane.spool_vendor, lane.filament_name) == ("Saved", "Saved name")
        assert (lane.material, lane.color, lane.weight) == ("PLA", "#3584E4", 53.7)

    def test_restores_the_spool_measures(self, tmp_path):
        lane, _ = self._run_prep({"density": 1.24, "diameter": 1.75, "empty_spool_weight": 190,
                                  "bed_temp": 60.0, "extruder_temp": 215.5, "weight": 800.0},
                                 tmp_path=tmp_path)
        assert (lane.filament_density, lane.filament_diameter, lane.empty_spool_weight) == (
            1.24, 1.75, 190)
        # floats are kept as they were saved
        assert (lane.bed_temp, lane.extruder_temp, lane.weight) == (60.0, 215.5, 800.0)

    def test_saved_numbers_are_cleaned_up(self, tmp_path):
        lane, _ = self._run_prep({"bed_temp": "", "extruder_temp": "210", "weight": "abc"},
                                 tmp_path=tmp_path)
        # empty is none, a numeric string its number, anything else 0
        assert lane.bed_temp is None
        assert lane.extruder_temp == 210.0
        assert lane.weight == 0

    def test_a_saved_none_marker_or_zero_is_cleaned_up(self, tmp_path):
        lane, _ = self._run_prep({"bed_temp": "NONE", "extruder_temp": 0, "weight": 0.0},
                                 tmp_path=tmp_path)
        assert lane.bed_temp is None
        assert lane.extruder_temp == 0
        assert lane.weight == 0.0

    def test_spoolman_without_spool_id_restores_saved_values(self, tmp_path):
        lane, afc = self._run_prep({"spool_vendor": "Elegoo", "filament_name": "PLA"},
                                   spoolman=MagicMock(), tmp_path=tmp_path)
        afc.spool.set_spoolID.assert_not_called()
        assert lane.spool_vendor == "Elegoo"
        assert lane.filament_name == "PLA"

    def test_restores_filament_id_without_spoolman(self, tmp_path):
        lane, _ = self._run_prep({"filament_id": "OFDSrzZ8"}, tmp_path=tmp_path)
        assert lane.filament_id == "OFDSrzZ8"

    def test_restores_filament_id_with_a_spoolman_spool(self, tmp_path):
        """A saved filament_id is kept, since a Spoolman filament may carry none."""
        lane, afc = self._run_prep({"spool_id": 5, "filament_id": "OFDSrzZ8"},
                                   spoolman=MagicMock(), tmp_path=tmp_path)
        afc.spool.set_spoolID.assert_called_once_with(lane, 5, save_vars=False, on_done=ANY,
                                                      gcmd=afc._test_gcmd)
        assert lane.filament_id == "OFDSrzZ8"

    def test_missing_key_leaves_filament_id_unchanged(self, tmp_path):
        lane, _ = self._run_prep({"filament_name": "PLA"}, tmp_path=tmp_path,
                                 filament_id="OFDSrzZ8")
        assert lane.filament_id == "OFDSrzZ8"


class TestPrepWaitForSpoolman:
    @staticmethod
    def _prep(spoolman, moonraker):
        from tests.conftest import MockConfig, MockAFC, MockPrinter
        afc = MockAFC()
        prep = afcPrep(MockConfig(name="AFC_prep", printer=MockPrinter(afc=afc)))
        prep.afc = afc
        afc.spoolman = spoolman
        afc.moonraker = moonraker
        return prep, afc

    def test_waits_for_moonrakers_spoolman_connection(self):
        moonraker = MagicMock()
        prep, afc = self._prep("http://spoolman:7912", moonraker)
        moonraker.wait_for_spoolman.return_value = True
        assert prep._wait_for_spoolman() is True
        moonraker.wait_for_spoolman.assert_called_once_with(toolhead=afc.toolhead, timeout=60)

    def test_a_spoolman_that_was_not_reached_is_reported_as_not_ready(self):
        moonraker = MagicMock()
        moonraker.wait_for_spoolman.return_value = False
        prep, _afc = self._prep("http://spoolman:7912", moonraker)
        assert prep._wait_for_spoolman() is False

    def test_the_wait_follows_the_spoolman_wait_option(self):
        from tests.conftest import MockConfig, MockAFC, MockPrinter
        afc = MockAFC()
        prep = afcPrep(MockConfig(name="AFC_prep", printer=MockPrinter(afc=afc),
                                  values={"spoolman_wait": 120}))
        prep.afc = afc
        afc.spoolman = "http://spoolman:7912"
        afc.moonraker = MagicMock()
        assert prep.spoolman_wait == 120
        prep._wait_for_spoolman()
        afc.moonraker.wait_for_spoolman.assert_called_once_with(toolhead=afc.toolhead,
                                                                timeout=120)

    def test_the_wait_defaults_to_sixty_seconds(self):
        prep, _afc = self._prep(None, None)
        assert prep.spoolman_wait == 60

    def test_nothing_is_waited_for_without_spoolman(self):
        moonraker = MagicMock()
        prep, _afc = self._prep(None, moonraker)
        assert prep._wait_for_spoolman() is True
        moonraker.wait_for_spoolman.assert_not_called()

    def test_nothing_is_waited_for_without_moonraker(self):
        prep, _afc = self._prep("http://spoolman:7912", None)
        assert prep._wait_for_spoolman() is True

    def test_prep_waits_after_connecting_to_moonraker_and_before_the_lookups(self, tmp_path):
        order = []
        runner = TestPrepRestoreFilamentInfo()
        original = afcPrep._wait_for_spoolman

        def waits(self):
            order.append(("wait", self.afc.handle_moonraker_connect.call_count,
                          self.afc.spool.set_spoolID.call_count))
            return True
        afcPrep._wait_for_spoolman = waits
        try:
            _lane, afc = runner._run_prep({"spool_id": 5}, spoolman=MagicMock(),
                                          tmp_path=tmp_path)
        finally:
            afcPrep._wait_for_spoolman = original
        assert order == [("wait", 1, 0)]
        afc.spool.set_spoolID.assert_called_once()

    def test_prep_looks_no_spool_up_when_spoolman_was_not_reached(self, tmp_path):
        runner = TestPrepRestoreFilamentInfo()
        original = afcPrep._wait_for_spoolman
        afcPrep._wait_for_spoolman = lambda self: False
        try:
            lane, afc = runner._run_prep({"spool_id": 5, "material": "PETG"},
                                         spoolman=MagicMock(), tmp_path=tmp_path)
        finally:
            afcPrep._wait_for_spoolman = original
        afc.spool.set_spoolID.assert_not_called()
        # the lane keeps what was saved
        assert lane.material == "PETG"


def _make_prep_for_wait():
    from tests.conftest import MockConfig, MockAFC, MockLogger, MockPrinter
    afc = MockAFC()
    prep = afcPrep(MockConfig(name="AFC_prep", printer=MockPrinter(afc=afc)))
    prep.afc = afc
    prep.logger = MockLogger()
    pauses = []

    def _pause(until):
        pauses.append(until)
        afc.reactor._monotonic = until

    afc.reactor.pause = _pause
    return prep, afc, pauses


class TestPrepWaitForSpoolData:
    def test_nothing_pending_returns_without_pausing(self):
        prep, afc, pauses = _make_prep_for_wait()
        pending = []
        prep._wait_for_spool_data(pending)
        assert pauses == []
        assert afc.reactor.monotonic() == 100.0
        assert prep.logger.messages == []

    def test_waits_until_the_lookups_are_applied(self):
        prep, afc, pauses = _make_prep_for_wait()
        pending = ["lane1", "lane2"]

        def _pause(until):
            pauses.append(until)
            afc.reactor._monotonic = until
            pending.pop(0)

        afc.reactor.pause = _pause
        prep._wait_for_spool_data(pending)
        assert pending == []
        assert len(pauses) == 2
        assert prep.logger.messages == []

    def test_gives_up_after_the_wait_and_logs_the_lanes(self):
        prep, afc, pauses = _make_prep_for_wait()
        pending = ["lane1", "lane3"]
        prep._wait_for_spool_data(pending)
        assert pending == ["lane1", "lane3"]
        assert afc.reactor.monotonic() >= 100.0 + 30.0
        assert pauses[-2] < 130.0
        assert prep.logger.messages == [
            ("info", "Spoolman data for lane1, lane3 not applied after 30s, continuing PREP")]

    def test_wait_limit_is_thirty_seconds(self):
        assert afcPrep.SPOOL_DATA_WAIT == 30.0


class TestPrepWaitsForSpoolDataBeforeUnits:
    """PREP: the Spoolman lookups are applied before any unit's system_Test moves it."""

    def _run_prep(self, tmp_path, spoolman, spool_id, set_spool_side_effect=None):
        from tests.conftest import MockConfig, MockPrinter, MockAFC

        afc = MockAFC()
        printer = MockPrinter(afc=afc)
        printer.state_message = "Printer is ready"
        prep = afcPrep(MockConfig(name="AFC_prep", printer=printer))
        prep.afc = afc
        prep.logger = afc.logger
        prep._rename_macros = MagicMock()
        prep._td1_prep = MagicMock()
        order = []
        seen = {}

        def _wait(pending):
            order.append("wait")
            seen["pending"] = list(pending)
            seen["list"] = pending

        prep._wait_for_spool_data = MagicMock(side_effect=_wait)

        lane_vars = {"spool_id": spool_id} if spool_id is not None else {}
        (tmp_path / "vars.unit").write_text(json.dumps({"unit1": {"lane1": lane_vars}}))
        afc.VarFile = str(tmp_path / "vars")
        afc.spoolman = spoolman
        afc.tools = {}
        afc.buffers = {}
        afc.snapmaker_printer = False
        afc.current = "lane1"
        afc.bypass = MagicMock()
        afc.bypass.filament_present = False
        for attr in ("handle_moonraker_connect", "print_version", "save_vars",
                     "get_bypass_state", "spool"):
            setattr(afc, attr, MagicMock())
        afc.verify_macro_positions = MagicMock(return_value="")
        afc.function.get_current_lane_obj.return_value = None
        if set_spool_side_effect is not None:
            afc.spool.set_spoolID.side_effect = set_spool_side_effect

        lane = MagicMock()
        lane.name = "lane1"
        lane.unit = "unit1"
        lane.spool_id = None
        lane.runout_lane = None
        lane.map = None
        lane.multi_hubs_found = False

        class _Lanes(dict):
            def append(self, name):
                self[name] = lane

        unit = MagicMock()
        unit.lanes = _Lanes()
        unit.full_name = ["unit1"]

        def _system_test(*args, **kwargs):
            order.append("system_Test")
            return True

        unit.system_Test.side_effect = _system_test
        lane.unit_obj = unit
        afc.units = {"unit1": unit}
        afc.lanes = {"lane1": lane}

        prep.PREP(MagicMock())
        return afc, order, seen

    def test_lookup_pending_waits_before_the_units_move(self, tmp_path):
        afc, order, seen = self._run_prep(tmp_path, MagicMock(), 5)
        assert seen["pending"] == ["lane1"]
        assert order == ["wait", "system_Test"]

    def test_on_done_removes_the_lane_from_the_wait(self, tmp_path):
        def _apply_now(cur_lane, spool_id, save_vars, on_done, gcmd):
            on_done()

        afc, order, seen = self._run_prep(tmp_path, MagicMock(), 5, _apply_now)
        assert seen["pending"] == []
        assert order == ["wait", "system_Test"]

    def test_on_done_after_prep_started_waiting_empties_the_same_list(self, tmp_path):
        afc, order, seen = self._run_prep(tmp_path, MagicMock(), 5)
        on_done = afc.spool.set_spoolID.call_args.kwargs["on_done"]
        on_done()
        assert seen["list"] == []

    def test_without_spoolman_nothing_is_waited_for(self, tmp_path):
        afc, order, seen = self._run_prep(tmp_path, None, 5)
        afc.spool.set_spoolID.assert_not_called()
        assert seen["pending"] == []
        assert order == ["wait", "system_Test"]

    def test_without_spool_id_nothing_is_waited_for(self, tmp_path):
        afc, order, seen = self._run_prep(tmp_path, MagicMock(), None)
        afc.spool.set_spoolID.assert_not_called()
        assert seen["pending"] == []


class TestPrepSelectCurrentLane(TestPrepRestoreFilamentInfo):
    """Regression test for GH #778: PREP's select_lane call must not pass
    sel_dir (formerly sel_prep) as True -- that flag means "selection is
    happening as part of loading a lane", which is not what PREP is doing."""

    def test_select_lane_called_with_no_direction_flag(self, tmp_path):
        lane, afc = self._run_prep({}, tmp_path=tmp_path, current_lane_obj=True)

        lane.unit_obj.select_lane.assert_called_once_with(lane, gcmd=afc._test_gcmd)

    def test_select_lane_not_called_when_no_current_lane(self, tmp_path):
        lane, _ = self._run_prep({}, tmp_path=tmp_path, current_lane_obj=None)

        lane.unit_obj.select_lane.assert_not_called()


class TestPrepRegistersTcmds:
    """PREP registers every mapped T(n), whatever a lane's check returned."""

    def _run_prep(self, tmp_path, check_ok=True, assign_tcmd=True, lane_map=None,
                  snapmaker=True):
        from tests.conftest import MockConfig, MockPrinter, MockAFC

        afc = MockAFC()
        printer = MockPrinter(afc=afc)
        printer.state_message = "Printer is ready"
        prep = afcPrep(MockConfig(name="AFC_prep", printer=printer))
        prep.afc = afc
        prep.logger = afc.logger
        prep._rename_macros = MagicMock()
        prep._td1_prep = MagicMock()
        prep._wait_for_spool_data = MagicMock()
        prep.assignTcmd = assign_tcmd
        order = []

        (tmp_path / "vars.unit").write_text(json.dumps({"unit1": {"lane1": {}}}))
        afc.VarFile = str(tmp_path / "vars")
        afc.spoolman = None
        afc.tools = {}
        afc.buffers = {}
        afc.current = "lane1"
        afc.bypass = MagicMock()
        afc.bypass.filament_present = False
        for attr in ("handle_moonraker_connect", "print_version", "save_vars",
                     "get_bypass_state", "spool"):
            setattr(afc, attr, MagicMock())
        afc.verify_macro_positions = MagicMock(return_value="")
        afc.function.get_current_lane_obj.return_value = None
        afc.function.TcmdAssign.side_effect = lambda lane: order.append("assign")
        afc.spool.snapmaker_sync_cb.side_effect = lambda: order.append("sync")
        afc.snapmaker_printer = snapmaker

        lane = MagicMock()
        lane.name = "lane1"
        lane.unit = "unit1"
        lane.spool_id = None
        lane.runout_lane = None
        lane.map = lane_map
        lane.prep_failed = None
        lane.multi_hubs_found = False

        class _Lanes(dict):
            def append(self, name):
                self[name] = lane

        unit = MagicMock()
        unit.lanes = _Lanes()
        unit.full_name = ["unit1"]

        def _system_test(*args, **kwargs):
            order.append("system_Test")
            return check_ok

        unit.system_Test.side_effect = _system_test
        lane.unit_obj = unit
        afc.units = {"unit1": unit}
        afc.lanes = {"lane1": lane}

        prep.PREP(MagicMock())
        return afc, lane, order

    def test_a_lane_that_failed_its_check_still_gets_its_commands(self, tmp_path):
        afc, lane, order = self._run_prep(tmp_path, check_ok=False, lane_map=["T2", "T9"])
        afc.function.TcmdAssign.assert_called_once_with(lane)
        assert lane.prep_failed is True
        assert order == ["system_Test", "assign", "sync"]

    def test_a_lane_that_passed_is_not_marked_failed(self, tmp_path):
        afc, lane, order = self._run_prep(tmp_path, check_ok=True, lane_map=["T2"])
        assert lane.prep_failed is False

    def test_first_prep_assigns_a_lane_without_a_map(self, tmp_path):
        afc, lane, order = self._run_prep(tmp_path, assign_tcmd=True, lane_map=[])
        afc.function.TcmdAssign.assert_called_once_with(lane)

    def test_a_later_prep_registers_a_mapped_lane_again(self, tmp_path):
        afc, lane, order = self._run_prep(tmp_path, assign_tcmd=False, lane_map=["T2"])
        afc.function.TcmdAssign.assert_called_once_with(lane)

    def test_a_later_prep_leaves_a_lane_without_a_map_alone(self, tmp_path):
        afc, lane, order = self._run_prep(tmp_path, assign_tcmd=False, lane_map=[])
        afc.function.TcmdAssign.assert_not_called()

    def test_the_slots_are_written_after_every_prep_on_a_snapmaker(self, tmp_path):
        afc, lane, order = self._run_prep(tmp_path, assign_tcmd=False, lane_map=[])
        afc.spool.snapmaker_sync_cb.assert_called_once_with()
        assert order == ["system_Test", "sync"]

    def test_the_slots_are_not_written_on_another_printer(self, tmp_path):
        afc, lane, order = self._run_prep(tmp_path, assign_tcmd=False, lane_map=[],
                                          snapmaker=False)
        afc.spool.snapmaker_sync_cb.assert_not_called()
        assert order == ["system_Test"]


class TestPrepSyncsExtruderMapTable:
    """GH #824: PREP must push AFC's mapping into snapmaker's print_task_config
    so the live extruder_map_table doesn't drift from AFC's own mapping."""

    def _run_prep(self, *args, **kwargs):
        return TestPrepRestoreFilamentInfo()._run_prep(*args, **kwargs)

    def test_syncs_when_snapmaker_printer(self, tmp_path):
        _, afc = self._run_prep({}, tmp_path=tmp_path, snapmaker_printer=True)
        afc.spool.snapmaker_sync_cb.assert_called_once()
        assert afc.logger.messages == [
            ("info", "Snapmaker Printer Detected"),
            ("info", "Box_Turtle unit1 Prepping lanes"),
            ("raw", "<logo>"),
            ("info", "Filament loaded in bypass, toolchanges deactivated"),
        ]

    def test_does_not_sync_when_not_snapmaker_printer(self, tmp_path):
        _, afc = self._run_prep({}, tmp_path=tmp_path, snapmaker_printer=False)
        afc.spool.snapmaker_sync_cb.assert_not_called()
        assert afc.logger.messages == [
            ("info", "Box_Turtle unit1 Prepping lanes"),
            ("raw", "<logo>"),
            ("info", "Filament loaded in bypass, toolchanges deactivated"),
        ]
