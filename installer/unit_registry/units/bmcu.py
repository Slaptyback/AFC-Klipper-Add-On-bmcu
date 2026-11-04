# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
"""BMCU: a BMCU running the BMCU-Klipper firmware, driven over its own serial port."""
from __future__ import annotations

from typing import List

from installer.config_editor.edits import replace_text
from installer.platform_core.console import Console, Prompter
from installer.platform_core.context import Context
from installer.platform_core.fsops import safe_copy
from installer.unit_registry.base import BufferTarget, UnitType
from installer.unit_registry.options import NameOption, UnitOption
from installer.unit_registry.selection import UnitSelection


class Bmcu(UnitType):
    """
    BMCU is not an MCU: no board/motor type, no pins or steppers file.

    The BMCU-Klipper firmware moves the filament and follows the extruder with its own
    pressure buffer, so loads always use a toolhead sensor (ramming is not a strategy for
    it) and no mechanical buffer is needed by default.
    """

    display_name = "BMCU"
    key = "BMCU"
    additional_name_prefix = "BMCU"
    additional_buffer_supported = True
    additional_buffer_default = "None"
    ramming_supported = False
    force_additional_buffer_default = True

    def copy_files(
        self, ctx: Context, console: Console, prompter: Prompter, sel: UnitSelection
    ) -> None:
        """
        Copy the hardware file and the fixed-name unit file.

        :param ctx: installer context
        :param console: where messages go
        :param prompter: used when a destination file already exists
        :param sel: the user's unit choices
        """
        templates = ctx.afc_path / "templates"
        cfg = ctx.afc_config_dir
        safe_copy(ctx, console, prompter, templates / "AFC_Hardware-AFC.cfg",
                  cfg / "AFC_Hardware.cfg")
        safe_copy(ctx, console, prompter, templates / "AFC_BMCU_1.cfg", cfg / "AFC_BMCU_1.cfg")

    def install_additional(
        self, ctx: Context, console: Console, prompter: Prompter, sel: UnitSelection
    ) -> None:
        """
        Copy the unit file under its new name and rename the default unit name inside it.

        :param ctx: installer context
        :param console: where messages go
        :param prompter: used when a destination file already exists
        :param sel: the user's unit choices
        """
        name = sel.unit_name
        unit_file = ctx.afc_config_dir / f"AFC_{name}.cfg"
        template = ctx.afc_path / "templates" / "AFC_BMCU_1.cfg"
        safe_copy(ctx, console, prompter, template, unit_file)
        replace_text(unit_file, "BMCU_1", name)

    def buffer_target(self, ctx: Context, sel: UnitSelection) -> BufferTarget:
        """
        The fixed first unit, or the named additional unit.

        :param ctx: installer context
        :param sel: the user's unit choices
        :return BufferTarget: where the buffer goes
        """
        name = sel.unit_name if sel.is_additional_unit else "BMCU_1"
        return BufferTarget(name, "AFC_BMCU", ctx.afc_config_dir / f"AFC_{name}.cfg", name)

    def message(self, ctx: Context, sel: UnitSelection) -> str:
        """
        Point the user at the serial port, the firmware and the buffer calibration.

        :param ctx: installer context
        :param sel: the user's unit choices
        :return str: the message
        """
        return (
            f"\n- Set serial_port in the {ctx.afc_config_dir}/AFC_BMCU_1.cfg file to the "
            "BMCU's /dev/serial/by-id/ path.\n\n"
            "- The BMCU must run the BMCU-Klipper firmware (1.0.2 or 1.0.4), and its own "
            "[bmcu] Klipper module must not be loaded alongside AFC.\n\n"
            "- After the first boot run AFC_BMCU_CALIBRATE_BUFFER UNIT=BMCU_1 once, then "
            "CALIBRATE_AFC BOWDEN=<lane> with a spool inserted.\n  "
        )

    def additional_options(self) -> List[UnitOption]:
        """
        The name option of the additional-unit screen.

        :return List[UnitOption]: the options
        """
        return [NameOption("BMCU Name", additional_prompt=True)]

    def on_select(self, sel: UnitSelection) -> None:
        """
        BMCU always uses a toolhead sensor and needs no mechanical buffer by default.

        :param sel: the user's unit choices, updated in place
        """
        sel.toolhead_sensor = "Sensor"
        sel.buffer_type = "None"
