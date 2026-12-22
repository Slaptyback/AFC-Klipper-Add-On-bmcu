"""
The parked swap's purge macro, rendered the way Klipper renders a macro.

The U1 template's ``SNAPMAKER_PURGE`` (``templates/u1_macros/Snapmaker_macros.cfg``) reads its
length as ``params['purge_length']``. Klipper upper-cases every parameter name (u1-klipper
``GCodeDispatch._get_extended_params``), so that read never finds the length and the macro purges
its default 60 mm. The module's template carries ``AFC_PARKED_SWAP_PURGE``, the same macro with
the length read as AFC's own ``AFC_POOP`` reads it (``params.PURGE_LENGTH``,
``config/macros/Poop.cfg``). These tests render both from the files as they are, with Klipper's
own parsing of the config and of the command line.
"""

from __future__ import annotations

import configparser
import re
from pathlib import Path
from typing import Any, Dict, List, Optional

import jinja2
import pytest

ROOT = Path(__file__).resolve().parents[1]
U1_MACROS = ROOT / "templates" / "u1_macros" / "Snapmaker_macros.cfg"
MODULE_TEMPLATE = ROOT / "templates" / "AFC_Parked_Swap_U1.cfg"
U1_PURGE = "SNAPMAKER_PURGE"
MODULE_PURGE = "AFC_PARKED_SWAP_PURGE"

# Klipper's extended command pattern (u1-klipper `GCodeDispatch.extended_r`)
EXTENDED_R = re.compile(
    r'^\s*(?:N[0-9]+\s*)?'
    r'(?P<cmd>[a-zA-Z_][a-zA-Z0-9_]+)(?:\s+|$)'
    r'(?P<args>[^#*;]*?)'
    r'\s*(?:[#*;].*)?$')


def _read_config(path: Path) -> configparser.RawConfigParser:
    """
    Read a config file as Klipper does: everything from ``#`` on is dropped from each line, then
    a ``RawConfigParser`` with Klipper's arguments (u1-klipper `PrinterConfig._parse_config` and
    `PrinterConfig._build_config_wrapper`).

    :param path: the config file
    :return configparser.RawConfigParser: the parsed file
    """
    lines = []
    for line in path.read_text().split("\n"):
        pos = line.find("#")
        if pos >= 0:
            line = line[:pos]
        lines.append(line)
    fileconfig = configparser.RawConfigParser(strict=False, inline_comment_prefixes=(";", "#"))
    fileconfig.read_string("\n".join(lines))
    return fileconfig


def _macro(path: Path, name: str) -> str:
    """
    The ``gcode`` option of ``[gcode_macro <name>]`` in a config file.

    :param path: the config file
    :param name: the macro's name
    :return str: the macro's script
    """
    return _read_config(path).get(f"gcode_macro {name}", "gcode")


def _params(commandline: str) -> Dict[str, str]:
    """
    A command line's parameters as Klipper gives them to a macro: names upper-cased
    (u1-klipper `GCodeDispatch._get_extended_params`). Plain spaces only; no quoted value is
    used here.

    :param commandline: the command as AFC sends it
    :return dict: the parameters
    """
    match = EXTENDED_R.match(commandline)
    assert match is not None
    pairs = [arg.split("=", 1) for arg in match.group("args").split()]
    return {key.upper(): value for key, value in pairs}


def _render(script: str, commandline: str) -> List[str]:
    """
    Render a macro script for a command line with Klipper's environment (u1-klipper
    `PrinterGCodeMacro.__init__`, `GCodeMacro.cmd`).

    :param script: the macro's script
    :param commandline: the command that calls it
    :return list: the rendered lines, stripped, without the empty ones
    """
    env = jinja2.Environment("{%", "%}", "{", "}")
    printer: Dict[str, Any] = {
        "toolhead": {"extruder": "extruder2"},
        "extruder2": {"printing_e_pos": 0.0},
        "configfile": {"settings": {"extruder2": {"max_extrude_only_distance": 200.0}}}}
    context = {"printer": printer, "params": _params(commandline),
               "rawparams": commandline.split(" ", 1)[1] if " " in commandline else ""}
    text = str(env.from_string(script).render(context))
    return [line.strip() for line in text.split("\n") if line.strip()]


def _extrusion(lines: List[str]) -> str:
    """
    The one extrusion line of a rendered purge.

    :param lines: the rendered lines
    :return str: the ``G1 E`` line
    """
    found = [line for line in lines if line.startswith("G1 E")]
    assert len(found) == 1
    return found[0]


def _afc_call(macro: str, purge_length: float) -> str:
    """
    The command line AFC's ``do_poop_kick_wipe`` sends with a length
    (``"{} PURGE_LENGTH={} EXTRUDER={}"``), which the module's port sends with its own command.

    :param macro: the purge macro
    :param purge_length: the length
    :return str: the command line
    """
    return f"{macro} PURGE_LENGTH={purge_length} EXTRUDER=extruder2"


class TestTheU1PurgeHonoursTheLength:
    """The U1 template's purge, as it is: the length in blobs of at most 80 mm."""

    @pytest.mark.parametrize("length, moves", [
        (0.0, []),
        (12.3, ["G1 E12.3 F360"]),
        (150.0, ["G1 E75.0 F360", "G1 E75.0 F360"]),
    ])
    def test_it_purges_the_length_it_is_given(self, length: float, moves: List[str]) -> None:
        lines = _render(_macro(U1_MACROS, U1_PURGE), _afc_call(U1_PURGE, length))
        assert [line for line in lines if line.endswith("F360")] == moves


class TestTheModulePurgeHonoursTheLength:
    """``AFC_PARKED_SWAP_PURGE`` in the module's template."""

    @pytest.mark.parametrize("length, line", [
        (12.3, "G1 E12.3 F360"),
        (35.5, "G1 E35.5 F360"),
        (0.0, "G1 E0.0 F360"),
        (150.0, "G1 E150.0 F360"),
    ])
    def test_it_purges_the_length_it_is_given(self, length: float, line: str) -> None:
        lines = _render(_macro(MODULE_TEMPLATE, MODULE_PURGE), _afc_call(MODULE_PURGE, length))
        assert _extrusion(lines) == line

    def test_with_no_length_it_purges_the_u1_default(self) -> None:
        commandline = f"{MODULE_PURGE} EXTRUDER=extruder2"
        lines = _render(_macro(MODULE_TEMPLATE, MODULE_PURGE), commandline)
        assert _extrusion(lines) == "G1 E60.0 F360"

    @pytest.mark.parametrize("extra, line", [
        ("", "G1 E60.0 F360"), ("SOFT=1", "G1 E60.0 F200"), ("SPEED=500", "G1 E60.0 F500"),
        ("SOFT=1 SPEED=240", "G1 E60.0 F240"),
    ])
    def test_it_purges_in_one_move_at_the_speed_asked_for(self, extra: str, line: str) -> None:
        tail = f" EXTRUDER=extruder2 {extra}".rstrip()
        lines = _render(_macro(MODULE_TEMPLATE, MODULE_PURGE), f"{MODULE_PURGE}{tail}")
        assert _extrusion(lines) == line

    def test_the_example_section_names_it(self) -> None:
        fileconfig = _read_config(MODULE_TEMPLATE)
        assert fileconfig.get("AFC_parked_swap", "purge_cmd").strip() == MODULE_PURGE


# The unload macro: upstream AFC's sequence, at AFC's temperature
U1_UNLOAD = "SNAPMAKER_MOVE_THEN_UNLOAD"


def _render_unload(params: Optional[Dict[str, str]] = None) -> List[str]:
    """
    Render the U1 unload macro.

    :param params: the macro's parameters, none by default
    :return list: the rendered lines, stripped, without the empty ones and the comments
    """
    env = jinja2.Environment("{%", "%}", "{", "}")
    text = str(env.from_string(_macro(U1_MACROS, U1_UNLOAD)).render(
        {"printer": {}, "params": params or {}, "rawparams": ""}))
    lines = [line.strip() for line in text.split("\n")]
    return [line for line in lines if line and not line.startswith("#")]


class TestSnapmakerMoveThenUnload:
    def test_forms_the_tip_once_with_upstreams_sequence(self) -> None:
        assert _render_unload() == [
            "MOVE_TO_DISCARD_FILAMENT_POSITION", "M83", "G1 E15 F400", "G1 E3 F1500",
            "G1 E5 F600", "G1 E-27 F2700", "G1 E-5.5 F40", "G4 P3500", "G1 E-37.5 F1500",
            "M400", "M106 S255", "G4 P1000", "INNER_CUTOFF_BASE_DISCARD",
            "INNER_ROUGHLY_CLEAN_NOZZLE_BASE_DISCARD ACTION=2",
            "INNER_DISCARD_FILAMENT_BASE_DISCARD", "M107"]

    @pytest.mark.parametrize("value", ["1", "2"])
    def test_pull_out_set_keeps_the_pull_out_of_the_gears(self, value: str) -> None:
        assert "G1 E-37.5 F1500" in _render_unload({"PULL_OUT": value})

    def test_pull_out_0_leaves_the_filament_in_the_gears(self) -> None:
        assert _render_unload({"PULL_OUT": "0"}) == [
            "MOVE_TO_DISCARD_FILAMENT_POSITION", "M83", "G1 E15 F400", "G1 E3 F1500",
            "G1 E5 F600", "G1 E-27 F2700", "G1 E-5.5 F40", "G4 P3500", "M400", "M106 S255",
            "G4 P1000", "INNER_CUTOFF_BASE_DISCARD",
            "INNER_ROUGHLY_CLEAN_NOZZLE_BASE_DISCARD ACTION=2",
            "INNER_DISCARD_FILAMENT_BASE_DISCARD", "M107"]

    def test_sets_no_temperature_of_its_own(self) -> None:
        lines = _render_unload()
        assert [line for line in lines if line.startswith(("M104", "M109"))] == []
