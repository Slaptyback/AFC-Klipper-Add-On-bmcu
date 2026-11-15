# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# The BMCU wire protocol implemented here (COBS framing, CRC32, message ids and payload
# layouts) follows the BMCU-Klipper project by jarczakpawel, licensed under the GNU
# General Public License v3.0 or later. https://github.com/jarczakpawel/BMCU-Klipper
# Full license text available at: https://www.gnu.org/licenses/gpl-3.0.html

"""AFC unit driver for a BMCU running the BMCU-Klipper firmware."""

from __future__ import annotations

import binascii
import contextlib
import json
import math
import os
import queue
import struct
import threading
import traceback
from configparser import Error as error
from typing import Any, Callable, Dict, Iterator, List, Optional, Tuple, TYPE_CHECKING

if TYPE_CHECKING:
    from configfile import ConfigWrapper
    from gcode import GCodeCommand, GCodeDispatch
    from reactor import SelectReactor as Reactor
    from extras.AFC_extruder import AFCExtruder
    from extras.AFC_lane import AFCLane

try: from extras.AFC_utils import ERROR_STR
except:
    error_str = f"Error when trying to import AFC_utils.ERROR_STR\n{traceback.format_exc()}"
    raise error(error_str)

try: from extras.AFC_lane import AFCLaneState
except:
    error_str = ERROR_STR.format(import_lib="AFC_lane", trace=traceback.format_exc())
    raise error(error_str)

try: from extras.AFC_unit import afcUnit
except:
    error_str = ERROR_STR.format(import_lib="AFC_unit", trace=traceback.format_exc())
    raise error(error_str)

# BMCU-Klipper protocol v1
PROTO_VERSION = 1
CHANNELS = 4
DEFAULT_BAUD = 115200
# Firmware releases this driver was written against: BMCU-Klipper package v1.0.9 ships
# firmware 1.0.2, v1.1.1 ships 1.0.4. Both speak protocol 1 with the same payloads.
SUPPORTED_FIRMWARE: Tuple[Tuple[int, int, int], ...] = ((1, 0, 2), (1, 0, 4))
REQUEST_TIMEOUT = 2.0
HELLO_TIMEOUT = 3.0
RUNTIME_SYNC_TIMEOUT = 15.0
# The firmware takes the host offline after 15 s without a valid frame, so ping well
# inside that and treat the same silence from the unit as a dead link.
HEARTBEAT_INTERVAL = 5.0
LINK_SILENCE_LIMIT = 15.0
RECONNECT_BACKOFF_MIN = 5.0
RECONNECT_BACKOFF_MAX = 30.0
RECONNECT_BACKOFF_FACTOR = 1.5
# Largest reply is the snapshot (status + four calibrations, 184 B) plus header and CRC.
MAX_FRAME = 320
# Poll period while a feed runs and the toolhead sensor is watched.
FEED_POLL_S = 0.1
# How often a running operation is asked for its result while waiting on it.
OP_QUERY_S = 1.0
# The unload's pull-back must see the buffer away from its stops before it starts.
UNLOAD_BUFFER_READY_S = 4.0
# Parked lane swap, BMCU-Klipper's values: the contact threshold range of a feed into a
# parked head (prestage_buffer_limit_pct), the search that finishes a partial prestage
# (final_search_mm and its floor), the poll and status query periods of the docked
# pull-back (_u1_background_poll_interval), and the margin of the background time budget.
PARKED_CONTACT_PCT = 63
PARKED_CONTACT_MIN_PCT = 55
PRESTAGE_FINAL_SEARCH_MM = 250.0
PRESTAGE_REMAINING_MIN_MM = 50.0
PARKED_PULL_BACK_POLL_S = 0.5
PARKED_STATUS_QUERY_S = 1.0
PARKED_SWAP_MARGIN_S = 10.0
PARKED_SWAP_STOP_WAIT_S = 10.0
# The unit's own file of unstaged lanes, beside AFC's variables file. A save asked for
# before AFC's prep is done is tried again every second, for ten minutes at most.
UNSTAGED_FILE_SUFFIX = ".bmcu"
UNSTAGED_SAVE_RETRY_S = 1.0
UNSTAGED_SAVE_RETRIES = 600
# One file for every BMCU unit: a unit reads, changes and replaces it under this lock.
_UNSTAGED_FILE_LOCK = threading.Lock()

MSG_HELLO = 0x01
MSG_PING = 0x02
MSG_GET_STATUS = 0x03
MSG_GET_CAPS = 0x04
MSG_GET_CALIBRATION = 0x05
MSG_GET_OP_RESULT = 0x06
MSG_GET_SNAPSHOT = 0x07
MSG_SESSION_CONFIRM = 0x08
MSG_SET_MOTION = 0x10
MSG_ABORT_OP = 0x16
MSG_FEED_TO_CONTACT = 0x18
MSG_FEED_DISTANCE = 0x19
MSG_MARK_UNLOADED = 0x1A
MSG_MARK_LOADED = 0x1B
MSG_CAL_AUTO_START = 0x1C
MSG_SET_SLOT_INFO = 0x20
MSG_CHANNEL_RETRACT = 0x23
MSG_RUNTIME_SYNC = 0x34
MSG_STOP_ALL = 0x50
MSG_RESET_ERROR = 0x51

MSG_HELLO_ACK = 0x81
MSG_PONG = 0x82
MSG_STATUS = 0x90
MSG_CAPS = 0x91
MSG_SLOT_INFO = 0x92
MSG_CONFIG_VAL = 0x93
MSG_CALIBRATION = 0x94
MSG_OP_RESULT = 0x95
MSG_NVM_DATA = 0x96
MSG_SNAPSHOT = 0x97
MSG_STATE_CHANGED = 0xA0
MSG_MOTION_DONE = 0xA1
MSG_JAM = 0xA2
MSG_ERROR = 0xA4
MSG_ACK = 0xB0

MOTION_IDLE = 0
MOTION_SEND_OUT = 1
MOTION_BEFORE_ON_USE = 2
MOTION_ON_USE = 3
MOTION_BEFORE_PULL_BACK = 4
MOTION_PULL_BACK = 5
MOTION_STOP_ON_USE = 6
MOTION_NAMES = {
    MOTION_IDLE: "idle", MOTION_SEND_OUT: "send_out", MOTION_BEFORE_ON_USE: "before_on_use",
    MOTION_ON_USE: "on_use", MOTION_BEFORE_PULL_BACK: "before_pull_back",
    MOTION_PULL_BACK: "pull_back", MOTION_STOP_ON_USE: "stop_on_use",
}

ROUTE_EMPTY = 0
ROUTE_LOADED = 1
ROUTE_UNCERTAIN = 2
ROUTE_NAMES = {ROUTE_EMPTY: "EMPTY", ROUTE_LOADED: "LOADED", ROUTE_UNCERTAIN: "UNCERTAIN"}

OP_ENCODER_TEST = 1
OP_CHANNEL_AUTOLOAD = 2
OP_FEED_TO_CONTACT = 3
OP_FEED_DISTANCE = 4
OP_BUFFER_CALIBRATION = 5
OP_CHANNEL_RETRACT = 6
OP_TYPES = (0, OP_ENCODER_TEST, OP_CHANNEL_AUTOLOAD, OP_FEED_TO_CONTACT, OP_FEED_DISTANCE,
            OP_BUFFER_CALIBRATION, OP_CHANNEL_RETRACT)
OP_STATE_IDLE = 0
OP_STATE_RUNNING = 1
OP_STATE_DONE = 2
OP_STATE_FAILED = 3
OP_STATE_ABORTED = 4
OP_STATES = (OP_STATE_IDLE, OP_STATE_RUNNING, OP_STATE_DONE, OP_STATE_FAILED, OP_STATE_ABORTED)
OP_REASON = {
    0: "none", 1: "target", 2: "timeout", 3: "no_filament", 4: "encoder_io",
    5: "buffer_limit", 6: "aborted", 7: "busy", 8: "not_calibrated", 9: "motion_stopped",
    10: "contact", 11: "distance_limit", 12: "calibration_range", 13: "nvm_write",
    14: "sensor",
}

_HEADER = struct.Struct("<BBHII")
_STATUS = struct.Struct("<B4B4B4B4BB4BBBH4f4f4hIII4B6B")
_HELLO_ACK = struct.Struct("<12sBBBBIIBB")
_CALIBRATION = struct.Struct("<BBBbfffff")
_OP_RESULT = struct.Struct("<IBBBBffI")
_SLOT = struct.Struct("<BBBBBHH20s8s")
_ACK = struct.Struct("<IBH")
_ERROR = struct.Struct("<BHI")
_FEED = struct.Struct("<BfBI")
_RUNTIME_SYNC = struct.Struct("<14f3B4B")


class BMCUError(Exception):
    """A BMCU link or command failure."""


class BMCUStoppedError(BMCUError):
    """Raised when a wait ended because its caller asked it to stop."""


class BMCUTimeoutError(BMCUError):
    """The BMCU did not answer in time."""


def crc32(data: bytes) -> int:
    """
    CRC32 as the BMCU firmware computes it over header and payload.

    :param data: bytes to checksum
    :return int: unsigned 32-bit CRC
    """
    return binascii.crc32(data) & 0xffffffff


def cobs_encode(data: bytes) -> bytes:
    """
    Consistent Overhead Byte Stuffing, so a frame holds no zero bytes.

    :param data: raw frame bytes
    :return bytes: the stuffed frame without its zero delimiters
    """
    out = bytearray([0])
    code_index = 0
    code = 1
    for value in bytearray(data):
        if value == 0:
            out[code_index] = code
            code_index = len(out)
            out.append(0)
            code = 1
        else:
            out.append(value)
            code += 1
            if code == 0xff:
                out[code_index] = code
                code_index = len(out)
                out.append(0)
                code = 1
    out[code_index] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    """
    Undo cobs_encode.

    :param data: a stuffed frame without its zero delimiters
    :return bytes: the raw frame bytes
    :raises ValueError: on a zero byte inside the frame or a truncated block
    """
    src = bytearray(data)
    out = bytearray()
    index = 0
    while index < len(src):
        code = src[index]
        if code == 0:
            error_str = "zero byte in COBS frame"
            raise ValueError(error_str)
        index += 1
        end = index + code - 1
        if end > len(src):
            error_str = "truncated COBS frame"
            raise ValueError(error_str)
        out.extend(src[index:end])
        index = end
        if (code != 0xff
            and index < len(src)):
            out.append(0)
    return bytes(out)


def encode_packet(msg_type: int, seq: int, cmd_id: int, payload: bytes = b"") -> bytes:
    """
    Build one wire frame: zero, COBS(header + payload + CRC32), zero.

    :param msg_type: message id
    :param seq: strictly increasing sequence number
    :param cmd_id: command id echoed by the reply
    :param payload: message payload
    :return bytes: the frame ready to write to the serial port
    """
    header = _HEADER.pack(PROTO_VERSION, msg_type, len(payload), seq, cmd_id)
    body = header + payload
    return b"\x00" + cobs_encode(body + struct.pack("<I", crc32(body))) + b"\x00"


def decode_packet(decoded: bytes) -> Tuple[int, int, int, bytes]:
    """
    Check and split a COBS-decoded frame.

    :param decoded: header + payload + CRC32
    :return tuple: (msg_type, seq, cmd_id, payload)
    :raises ValueError: on a short frame, bad CRC, foreign protocol version or length
    """
    if len(decoded) < _HEADER.size + 4:
        error_str = "short packet"
        raise ValueError(error_str)
    body = decoded[:-4]
    stored_crc: int = struct.unpack_from("<I", decoded, len(decoded) - 4)[0]
    if crc32(body) != stored_crc:
        error_str = "CRC mismatch"
        raise ValueError(error_str)
    version, msg_type, length, seq, cmd_id = _HEADER.unpack_from(body)
    if version != PROTO_VERSION:
        error_str = f"unsupported protocol version {version}"
        raise ValueError(error_str)
    payload = body[_HEADER.size:]
    if len(payload) != length:
        error_str = "payload length mismatch"
        raise ValueError(error_str)
    return int(msg_type), int(seq), int(cmd_id), bytes(payload)


class StreamDecoder:
    """Splits a serial byte stream on zero delimiters and decodes each frame."""

    def __init__(self, max_frame: int = MAX_FRAME) -> None:
        """
        Start with an empty buffer.

        :param max_frame: bytes after which a frame without a delimiter is dropped
        """
        self._buffer = bytearray()
        self._discarding = False
        self.max_frame = max_frame
        self.errors = 0

    def feed(self, data: bytes) -> List[Tuple[int, int, int, bytes]]:
        """
        Consume bytes and return every complete, valid packet in them.

        :param data: bytes read from the serial port
        :return list: decode_packet tuples, oldest first
        """
        packets: List[Tuple[int, int, int, bytes]] = []
        for value in bytearray(data):
            if value == 0:
                if self._discarding:
                    self._discarding = False
                    self._buffer[:] = b""
                    continue
                if self._buffer:
                    frame = bytes(self._buffer)
                    self._buffer[:] = b""
                    try:
                        packets.append(decode_packet(cobs_decode(frame)))
                    except (ValueError, struct.error):
                        self.errors += 1
                continue
            if self._discarding:
                continue
            if len(self._buffer) >= self.max_frame:
                self._buffer[:] = b""
                self._discarding = True
                self.errors += 1
                continue
            self._buffer.append(value)
        return packets


def parse_hello(payload: bytes) -> Dict[str, Any]:
    """
    Decode a HELLO_ACK.

    :param payload: HELLO_ACK payload
    :return dict: uid, firmware, firmware_tuple, protocol, capabilities, session_id,
        channels, load_pressure_pct
    :raises ValueError: on a wrong length, blank UID or zero session id
    """
    if len(payload) != _HELLO_ACK.size:
        error_str = "invalid hello length"
        raise ValueError(error_str)
    (uid, major, minor, patch, proto, caps, session, channels,
     load_pressure_pct) = _HELLO_ACK.unpack_from(payload)
    if uid in (b"\x00" * 12, b"\xff" * 12):
        error_str = "invalid hardware UID"
        raise ValueError(error_str)
    if session == 0:
        error_str = "invalid zero session id"
        raise ValueError(error_str)
    return {
        "uid": uid.hex().upper(), "firmware": f"{major}.{minor}.{patch}",
        "firmware_tuple": (int(major), int(minor), int(patch)), "protocol": int(proto),
        "capabilities": int(caps), "session_id": int(session), "channels": int(channels),
        "load_pressure_pct": int(load_pressure_pct),
    }


def parse_status(payload: bytes) -> Dict[str, Any]:
    """
    Decode a STATUS frame.

    :param payload: STATUS payload
    :return dict: per-channel lists (route_state, motion, present, buffer_pct, meters,
        buffer_raw, motor_pwm), the masks and flags, session and event counters and the
        active operation fields
    :raises ValueError: on a wrong length or an out-of-range field
    """
    if len(payload) != _STATUS.size:
        error_str = f"invalid status payload length {len(payload)}"
        raise ValueError(error_str)
    v = _STATUS.unpack(payload)
    now_channel = int(v[0])
    route_state = [int(x) for x in v[1:5]]
    motion = [int(x) for x in v[5:9]]
    present = [int(x) for x in v[9:13]]
    buffer_pct = [int(x) for x in v[13:17]]
    cal_valid_mask = int(v[17])
    capture_mask = [int(x) for x in v[18:22]]
    encoder_mask, connected_mask, error_flags = int(v[22]), int(v[23]), int(v[24])
    meters = [float(x) for x in v[25:29]]
    buffer_raw = [float(x) for x in v[29:33]]
    pwm = [int(x) for x in v[33:37]]
    session_id, event_counter, active_op_id = int(v[37]), int(v[38]), int(v[39])
    op_type, op_channel, op_state, op_reason = (int(x) for x in v[40:44])
    auto = [int(x) for x in v[44:50]]
    if any(value not in ROUTE_NAMES for value in route_state):
        error_str = "status contains an invalid route state"
        raise ValueError(error_str)
    if any(value not in MOTION_NAMES for value in motion):
        error_str = "status contains an invalid motion state"
        raise ValueError(error_str)
    if any(value not in (0, 1) for value in present):
        error_str = "status contains an invalid filament-present flag"
        raise ValueError(error_str)
    if any(value > 100 for value in buffer_pct):
        error_str = "status contains an invalid buffer percentage"
        raise ValueError(error_str)
    if (op_type not in OP_TYPES
        or op_state not in OP_STATES):
        error_str = "status contains an invalid operation field"
        raise ValueError(error_str)
    return {
        "now_channel": now_channel, "route_state": route_state, "motion": motion,
        "present": present, "buffer_pct": buffer_pct, "calibration_valid_mask": cal_valid_mask,
        "calibration_capture_mask": capture_mask, "encoder_io_mask": encoder_mask,
        "connected_mask": connected_mask, "error_flags": error_flags, "meters": meters,
        "buffer_raw": buffer_raw, "motor_pwm": pwm, "session_id": session_id,
        "event_counter": event_counter, "active_op_id": active_op_id,
        "active_op_type": op_type, "active_op_channel": op_channel,
        "active_op_state": op_state, "active_op_reason": OP_REASON.get(op_reason, str(op_reason)),
        "auto_calibration": {
            "stage": auto[0], "progress": auto[1], "selected_mask": auto[2],
            "done_mask": auto[3], "state": auto[4],
            "reason": OP_REASON.get(auto[5], str(auto[5])),
        },
    }


def parse_calibration(payload: bytes) -> Dict[str, Any]:
    """
    Decode one channel's buffer CALIBRATION record.

    :param payload: CALIBRATION payload
    :return dict: channel, capture_mask, valid, polarity, current_raw, offset, minimum,
        neutral, maximum
    :raises ValueError: on a wrong length or channel
    """
    if len(payload) != _CALIBRATION.size:
        error_str = "invalid calibration length"
        raise ValueError(error_str)
    (ch, mask, valid, polarity, current, offset, minimum, neutral,
     maximum) = _CALIBRATION.unpack_from(payload)
    if ch >= CHANNELS:
        error_str = "invalid calibration channel"
        raise ValueError(error_str)
    return {
        "channel": int(ch), "capture_mask": int(mask), "valid": bool(valid),
        "polarity": int(polarity), "current_raw": float(current), "offset": float(offset),
        "minimum": float(minimum), "neutral": float(neutral), "maximum": float(maximum),
    }


def parse_snapshot(payload: bytes) -> Dict[str, Any]:
    """
    Decode a SNAPSHOT: a STATUS followed by the four CALIBRATION records.

    :param payload: SNAPSHOT payload
    :return dict: status (parse_status) and calibration (list of parse_calibration)
    :raises ValueError: on a wrong length or calibration order
    """
    expected = _STATUS.size + CHANNELS * _CALIBRATION.size
    if len(payload) != expected:
        error_str = f"invalid snapshot payload length {len(payload)}"
        raise ValueError(error_str)
    status = parse_status(payload[:_STATUS.size])
    calibrations = []
    offset = _STATUS.size
    for channel in range(CHANNELS):
        calibration = parse_calibration(payload[offset:offset + _CALIBRATION.size])
        if calibration["channel"] != channel:
            error_str = "snapshot calibration channel order mismatch"
            raise ValueError(error_str)
        calibrations.append(calibration)
        offset += _CALIBRATION.size
    return {"status": status, "calibration": calibrations}


def parse_op_result(payload: bytes) -> Dict[str, Any]:
    """
    Decode an OP_RESULT.

    :param payload: OP_RESULT payload
    :return dict: op_id, type, channel, state, reason_code, reason, target_mm,
        measured_mm, duration_ms and ok (state is DONE)
    :raises ValueError: on a wrong length or field
    """
    if len(payload) != _OP_RESULT.size:
        error_str = "invalid operation result length"
        raise ValueError(error_str)
    (op_id, op_type, ch, state, reason, target_mm, measured_mm,
     duration_ms) = _OP_RESULT.unpack_from(payload)
    if (op_type not in OP_TYPES
        or state not in OP_STATES):
        error_str = "invalid operation result field"
        raise ValueError(error_str)
    return {
        "op_id": int(op_id), "type": int(op_type), "channel": int(ch), "state": int(state),
        "reason_code": int(reason), "reason": OP_REASON.get(reason, str(reason)),
        "target_mm": float(target_mm), "measured_mm": float(measured_mm),
        "duration_ms": int(duration_ms), "ok": state == OP_STATE_DONE,
    }


def parse_slot(payload: bytes) -> Dict[str, Any]:
    """
    Decode a SLOT_INFO record.

    :param payload: SLOT_INFO payload
    :return dict: channel, color (RRGGBB), temperature_min, temperature_max, name, material
    :raises ValueError: on a wrong length or channel
    """
    if len(payload) != _SLOT.size:
        error_str = "invalid slot length"
        raise ValueError(error_str)
    ch, r, g, b, _alpha, tmin, tmax, name, material = _SLOT.unpack_from(payload)
    if ch >= CHANNELS:
        error_str = "invalid slot channel"
        raise ValueError(error_str)
    return {
        "channel": int(ch), "color": f"{r:02X}{g:02X}{b:02X}", "temperature_min": int(tmin),
        "temperature_max": int(tmax),
        "name": name.split(b"\0", 1)[0].decode("utf-8", "replace"),
        "material": material.split(b"\0", 1)[0].decode("ascii", "replace"),
    }


def parse_ack(payload: bytes) -> Tuple[int, bool, int]:
    """
    Decode an ACK.

    :param payload: ACK payload
    :return tuple: (echoed cmd_id, ok, error code)
    :raises ValueError: on a wrong length
    """
    if len(payload) != _ACK.size:
        error_str = "invalid ACK length"
        raise ValueError(error_str)
    echo, ok, err = _ACK.unpack_from(payload)
    return int(echo), bool(ok), int(err)


def parse_error(payload: bytes) -> Tuple[int, int, int]:
    """
    Decode an ERROR.

    :param payload: ERROR payload
    :return tuple: (channel, error code, details)
    :raises ValueError: on a wrong length
    """
    if len(payload) != _ERROR.size:
        error_str = "invalid ERROR length"
        raise ValueError(error_str)
    channel, code, details = _ERROR.unpack_from(payload)
    return int(channel), int(code), int(details)


def parse_rgb(color: str) -> Tuple[int, int, int]:
    """
    Turn an RRGGBB string (with or without a leading #) into an RGB tuple.

    :param color: six hex digits
    :return tuple: (red, green, blue), each 0..255
    :raises ValueError: when the text is not six hex digits
    """
    text = color.strip().lstrip("#")
    if (len(text) != 6
        or any(ch not in "0123456789abcdefABCDEF" for ch in text)):
        error_str = f"color must be RRGGBB, got {color!r}"
        raise ValueError(error_str)
    return int(text[0:2], 16), int(text[2:4], 16), int(text[4:6], 16)


def pack_feed(channel: int, millimeters: float, contact_pct: int, timeout_ms: int) -> bytes:
    """
    Payload of FEED_TO_CONTACT and FEED_DISTANCE, range checked as the firmware does.

    :param channel: 0-based channel
    :param millimeters: feed limit, 5..5000 mm
    :param contact_pct: buffer percentage that counts as contact, 55..98
    :param timeout_ms: operation timeout, 250..300000 ms
    :return bytes: the 10-byte payload
    :raises ValueError: on an out-of-range value
    """
    if not 0 <= channel < CHANNELS:
        error_str = f"channel must be within 0..{CHANNELS - 1}"
        raise ValueError(error_str)
    if not 5.0 <= millimeters <= 5000.0:
        error_str = "feed distance must be within 5..5000 mm"
        raise ValueError(error_str)
    if not 55 <= contact_pct <= 98:
        error_str = "contact percentage must be within 55..98"
        raise ValueError(error_str)
    if not 250 <= timeout_ms <= 300000:
        error_str = "operation timeout must be within 250..300000 ms"
        raise ValueError(error_str)
    return _FEED.pack(channel, millimeters, contact_pct, timeout_ms)


def pack_slot(channel: int, color: str, name: str, tmin: int, tmax: int, material: str) -> bytes:
    """
    Payload of SET_SLOT_INFO: the colour and labels the BMCU shows for a channel.

    :param channel: 0-based channel
    :param color: RRGGBB
    :param name: shown name, cut to 20 UTF-8 bytes
    :param tmin: minimum material temperature, 0..65535
    :param tmax: maximum material temperature, tmin..65535
    :param material: material code, cut to 8 ASCII characters
    :return bytes: the 37-byte payload
    :raises ValueError: on an out-of-range value or a bad colour
    """
    if not 0 <= channel < CHANNELS:
        error_str = f"channel must be within 0..{CHANNELS - 1}"
        raise ValueError(error_str)
    if (not 0 <= tmin <= 65535
        or not tmin <= tmax <= 65535):
        error_str = "slot temperatures must be within 0..65535 with minimum <= maximum"
        raise ValueError(error_str)
    r, g, b = parse_rgb(color)
    name_bytes = bytearray()
    for character in name:
        item = character.encode("utf-8")
        if len(name_bytes) + len(item) > 20:
            break
        name_bytes.extend(item)
    material_bytes = material.encode("ascii", "replace")[:8]
    return _SLOT.pack(channel, r, g, b, 0xff, tmin, tmax, bytes(name_bytes).ljust(20, b"\0"),
                      material_bytes.ljust(8, b"\0"))


def pack_runtime_sync(load_pressure_pct: int, load_speed: float, pull_speed: float,
                      pull_speed_end: float, jam_timeout_ms: float,
                      before_pullback_target_pct: int, retract_mm: List[float],
                      autoload_mm: List[float], rgb: Tuple[int, int, int]) -> bytes:
    """
    Payload of RUNTIME_SYNC: the motion settings the BMCU runs with while this host is
    connected. The firmware only follows host motion commands after a valid sync. The
    policy bytes are fixed to host control (standalone off), so the BMCU never loads or
    unloads on its own while AFC drives it.

    :param load_pressure_pct: buffer pressure held while feeding, 75..95
    :param load_speed: feed speed in mm/s, 10..120
    :param pull_speed: pull-back speed in mm/s, 10..120
    :param pull_speed_end: pull-back speed near its end in mm/s, 4..40
    :param jam_timeout_ms: time without movement that counts as a jam, 1000..120000
    :param before_pullback_target_pct: buffer target of the gentle pre-unload retract, 20..60
    :param retract_mm: pull-back length per channel, four values of 10..2000
    :param autoload_mm: autoload length per channel, four values of 10..1000
    :param rgb: colour of the BMCU's system LED
    :return bytes: the 63-byte payload
    :raises ValueError: on an out-of-range value
    """
    if not 75 <= load_pressure_pct <= 95:
        error_str = "load_pressure_pct must be within 75..95"
        raise ValueError(error_str)
    if (not 10.0 <= load_speed <= 120.0
        or not 10.0 <= pull_speed <= 120.0):
        error_str = "load_speed and pull_speed must be within 10..120 mm/s"
        raise ValueError(error_str)
    if not 4.0 <= pull_speed_end <= 40.0:
        error_str = "pull_speed_end must be within 4..40 mm/s"
        raise ValueError(error_str)
    if not 1000.0 <= jam_timeout_ms <= 120000.0:
        error_str = "jam_timeout must be within 1..120 s"
        raise ValueError(error_str)
    if not 20 <= before_pullback_target_pct <= 60:
        error_str = "before_pullback_target_pct must be within 20..60"
        raise ValueError(error_str)
    if (len(retract_mm) != CHANNELS
        or any(not 10.0 <= value <= 2000.0 for value in retract_mm)):
        error_str = "four pull-back lengths of 10..2000 mm are required"
        raise ValueError(error_str)
    if (len(autoload_mm) != CHANNELS
        or any(not 10.0 <= value <= 1000.0 for value in autoload_mm)):
        error_str = "four autoload lengths of 10..1000 mm are required"
        raise ValueError(error_str)
    values = [float(load_pressure_pct), float(load_speed), float(pull_speed),
              float(pull_speed_end), float(jam_timeout_ms), float(before_pullback_target_pct)]
    values += [value / 1000.0 for value in retract_mm]
    values += [value / 1000.0 for value in autoload_mm]
    standalone = 0
    autonomous_assist = 0
    autonomous_unload = 0
    policy_version = 1
    return _RUNTIME_SYNC.pack(*values, rgb[0], rgb[1], rgb[2], standalone, autonomous_assist,
                              autonomous_unload, policy_version)


# Serial link
class _PendingRequest:
    """A sent command waiting for its reply, woken through a reactor completion."""

    def __init__(self, cmd_id: int, expected: Tuple[int, ...], completion: Any) -> None:
        """
        Remember what reply types finish this request.

        :param cmd_id: the command id the reply echoes
        :param expected: reply message ids that complete the request
        :param completion: reactor completion the waiter sleeps on
        """
        self.cmd_id = cmd_id
        self.expected = expected
        self.completion = completion
        self.result: Optional[Tuple[str, Any]] = None

    def complete(self, value: Any) -> None:
        """
        Finish the request with a reply value.

        :param value: decoded reply
        """
        if self.result is None:
            self.result = ("ok", value)
            self.completion.complete(True)

    def fail(self, message: str) -> None:
        """
        Finish the request with an error.

        :param message: why it failed
        """
        if self.result is None:
            self.result = ("error", message)
            self.completion.complete(True)


class BMCUConnection:
    """
    Serial link to one BMCU on Klipper's reactor.

    Opens the port non-blocking, reads through reactor.register_fd, and matches replies to
    requests by the command id the firmware echoes. Keeps the firmware's host session alive
    with a PING heartbeat and reconnects with backoff when the link drops.
    """

    def __init__(self, reactor: Reactor, serial_port: str, logger: Any,
                 baud_rate: int = DEFAULT_BAUD, name: str = "BMCU",
                 firmware_check: bool = True) -> None:
        """
        Prepare the link state. Nothing is opened until connect().

        :param reactor: Klipper reactor for fd registration, timers and completions
        :param serial_port: path of the BMCU's serial device
        :param logger: AFC logger
        :param baud_rate: serial baud rate
        :param name: unit name for log lines
        :param firmware_check: refuse firmware versions this driver was not written for
        """
        self._reactor = reactor
        self._serial_port = serial_port
        self._logger = logger
        self._baud_rate = baud_rate
        self._name = name
        self._firmware_check = firmware_check

        self._serial: Optional[Any] = None
        self._fd_handle: Any = None
        self._decoder = StreamDecoder()
        self._port_open = False
        self._ready = False
        self._seq = 0
        self._cmd_id = 1
        self._last_rx_seq: Optional[int] = None
        self._last_rx_time = 0.0
        self._session_id = 0
        self._pending: Dict[int, _PendingRequest] = {}

        self._heartbeat_timer: Any = None
        self._reconnect_timer: Any = None
        self._reconnect_backoff = RECONNECT_BACKOFF_MIN
        self.reconnect_enabled = True

        # Set by the unit before connect(); sent on every handshake.
        self.runtime_payload: Optional[bytes] = None
        self.hello: Dict[str, Any] = {}
        self.status: Dict[str, Any] = {}
        # Counts every status the unit sends, so a wait can tell a fresh frame from the
        # cached one (BMCU-Klipper's status_revision).
        self.status_revision = 0
        self.calibration: List[Dict[str, Any]] = []
        self.last_op: Optional[Dict[str, Any]] = None

        self.status_callback: Optional[Callable[[Dict[str, Any]], None]] = None
        self.reconnect_callback: Optional[Callable[[], None]] = None
        self.disconnect_callback: Optional[Callable[[], None]] = None

    @property
    def connected(self) -> bool:
        """
        Whether the handshake finished and commands may be sent.

        :return bool: True once HELLO, SESSION_CONFIRM, RUNTIME_SYNC and the snapshot are done
        """
        return self._ready

    @property
    def port_open(self) -> bool:
        """
        Whether the serial port is open (the handshake may still be running).

        :return bool: True while the port is open
        """
        return self._port_open

    def _next_cmd_id(self) -> int:
        """
        The next command id; never 0, which the firmware uses for unsolicited frames.

        :return int: command id
        """
        value = self._cmd_id
        self._cmd_id = (self._cmd_id + 1) & 0xffffffff
        if self._cmd_id == 0:
            self._cmd_id = 1
        return value

    def _next_seq(self) -> int:
        """
        The next sequence number. The firmware drops frames that do not increase it.

        :return int: sequence number
        """
        value = self._seq
        self._seq = (self._seq + 1) & 0xffffffff
        return value

    def _accept_rx_seq(self, seq: int) -> bool:
        """
        Drop a frame whose sequence number did not move forward (a replay or a reorder).

        :param seq: sequence number of the received frame
        :return bool: True when the frame is new
        """
        if self._last_rx_seq is None:
            self._last_rx_seq = seq
            return True
        delta = (seq - self._last_rx_seq) & 0xffffffff
        if (delta == 0
            or delta >= 0x80000000):
            return False
        self._last_rx_seq = seq
        return True

    def connect(self) -> None:
        """
        Open the port and run the handshake: HELLO, SESSION_CONFIRM, RUNTIME_SYNC and the
        first snapshot. Leaves the port closed again when any step fails.

        :raises BMCUError: when pyserial is missing, the port cannot be opened, the
            firmware is unsupported or the handshake fails
        """
        if self._ready:
            return
        if self.runtime_payload is None:
            error_str = f"BMCU {self._name}: runtime settings were not set before connect"
            raise BMCUError(error_str)
        try:
            import serial as pyserial
        except ImportError:
            error_str = "pyserial not installed. Install with: pip install pyserial"
            raise BMCUError(error_str)

        try:
            self._serial = pyserial.Serial(port=self._serial_port, baudrate=self._baud_rate,
                                           timeout=0, write_timeout=0.5, exclusive=True)
            self._serial.reset_input_buffer()
            self._serial.reset_output_buffer()
        except Exception as e:
            self._serial = None
            error_str = f"Failed to open BMCU serial port {self._serial_port}: {e}"
            raise BMCUError(error_str)

        self._decoder = StreamDecoder()
        self._last_rx_seq = None
        self._session_id = 0
        self._fd_handle = self._reactor.register_fd(self._serial.fileno(), self._handle_read)
        self._port_open = True
        self._last_rx_time = self._reactor.monotonic()
        try:
            self._handshake()
        except Exception:
            self.disconnect()
            raise
        self._ready = True
        self._reconnect_backoff = RECONNECT_BACKOFF_MIN
        self._start_heartbeat()
        self._logger.info(f"BMCU {self._name}: connected on {self._serial_port}, firmware "
                          f"{self.hello.get('firmware')}, session {self._session_id}")

    def _handshake(self) -> None:
        """
        HELLO, then confirm the session the unit hands out, push the runtime settings
        (which also enables host motion on the firmware) and take the first snapshot.

        :raises BMCUError: on a refused step, a timeout or unsupported firmware
        """
        nonce: int = struct.unpack("<I", os.urandom(4))[0]
        hello = self.request(MSG_HELLO, struct.pack("<I", nonce), (MSG_HELLO_ACK,),
                             HELLO_TIMEOUT)
        self._check_firmware(hello)
        self.hello = hello
        self._session_id = int(hello["session_id"])
        self.request(MSG_SESSION_CONFIRM, struct.pack("<I", self._session_id))
        assert self.runtime_payload is not None
        self.request(MSG_RUNTIME_SYNC, self.runtime_payload, (MSG_ACK,), RUNTIME_SYNC_TIMEOUT)
        snapshot = self.request(MSG_GET_SNAPSHOT, b"", (MSG_SNAPSHOT,), HELLO_TIMEOUT)
        self.status = snapshot["status"]
        self.calibration = snapshot["calibration"]

    def _check_firmware(self, hello: Dict[str, Any]) -> None:
        """
        Refuse a unit this driver cannot drive.

        :param hello: parse_hello result
        :raises BMCUError: on a foreign protocol, channel count or (when checking) firmware
        """
        if hello["protocol"] != PROTO_VERSION:
            error_str = (f"BMCU {self._name}: protocol {hello['protocol']} is not supported, "
                         f"this driver speaks protocol {PROTO_VERSION}")
            raise BMCUError(error_str)
        if hello["channels"] != CHANNELS:
            error_str = (f"BMCU {self._name}: {hello['channels']} channels reported, "
                         f"{CHANNELS} expected")
            raise BMCUError(error_str)
        if hello["firmware_tuple"] in SUPPORTED_FIRMWARE:
            return
        supported = ", ".join(".".join(str(x) for x in fw) for fw in SUPPORTED_FIRMWARE)
        if self._firmware_check:
            error_str = (f"BMCU {self._name}: firmware {hello['firmware']} has not been tested "
                         f"with this driver (tested: {supported}). Flash a tested BMCU-Klipper "
                         "firmware, or set firmware_check: False to try it anyway.")
            raise BMCUError(error_str)
        self._logger.warning(f"BMCU {self._name}: firmware {hello['firmware']} has not been "
                             f"tested with this driver (tested: {supported}), continuing "
                             "because firmware_check is off")

    def disconnect(self) -> None:
        """
        Close the port, fail every waiting request and stop the heartbeat.
        """
        was_ready = self._ready
        self._ready = False
        self._port_open = False
        self._stop_heartbeat()
        if self._fd_handle is not None:
            with contextlib.suppress(Exception):
                self._reactor.unregister_fd(self._fd_handle)
            self._fd_handle = None
        if self._serial is not None:
            with contextlib.suppress(Exception):
                self._serial.close()
            self._serial = None
        for pending in list(self._pending.values()):
            pending.fail(f"BMCU {self._name}: link closed")
        self._pending.clear()
        if was_ready:
            self._logger.info(f"BMCU {self._name}: disconnected")
            if self.disconnect_callback is not None:
                try:
                    self.disconnect_callback()
                except Exception as e:
                    self._logger.warning(f"BMCU {self._name}: disconnect callback failed: {e}")

    def _link_lost(self, reason: str) -> None:
        """
        Drop the link after a read, write or protocol failure and arrange a reconnect.

        :param reason: what went wrong, for the log
        """
        self._logger.warning(f"BMCU {self._name}: {reason}, reconnecting")
        self.disconnect()
        self.schedule_reconnect()

    def schedule_reconnect(self) -> None:
        """
        Try connect() again after the current backoff, growing it on each failure.
        """
        if not self.reconnect_enabled:
            return
        delay = self._reconnect_backoff
        self._reconnect_backoff = min(self._reconnect_backoff * RECONNECT_BACKOFF_FACTOR,
                                      RECONNECT_BACKOFF_MAX)
        if self._reconnect_timer is not None:
            with contextlib.suppress(Exception):
                self._reactor.unregister_timer(self._reconnect_timer)
        self._logger.info(f"BMCU {self._name}: reconnect in {delay:.0f}s")
        self._reconnect_timer = self._reactor.register_timer(self._reconnect_tick,
                                                             self._reactor.monotonic() + delay)

    def _reconnect_tick(self, eventtime: float) -> float:
        """
        Reactor timer: one reconnect attempt.

        :param eventtime: reactor event time
        :return float: reactor.NEVER once connected or disabled, else the next attempt
        """
        if (not self.reconnect_enabled
            or self._ready):
            return float(self._reactor.NEVER)
        try:
            self.connect()
        except Exception as e:
            self._logger.warning(f"BMCU {self._name}: reconnect failed: {e}")
            delay = self._reconnect_backoff
            self._reconnect_backoff = min(self._reconnect_backoff * RECONNECT_BACKOFF_FACTOR,
                                          RECONNECT_BACKOFF_MAX)
            return eventtime + delay
        if self.reconnect_callback is not None:
            try:
                self.reconnect_callback()
            except Exception as e:
                self._logger.warning(f"BMCU {self._name}: reconnect callback failed: {e}")
        return float(self._reactor.NEVER)

    def _start_heartbeat(self) -> None:
        """
        Start the PING timer.
        """
        if self._heartbeat_timer is not None:
            return
        self._heartbeat_timer = self._reactor.register_timer(
            self._heartbeat_tick, self._reactor.monotonic() + HEARTBEAT_INTERVAL)

    def _stop_heartbeat(self) -> None:
        """
        Stop the PING timer.
        """
        if self._heartbeat_timer is not None:
            with contextlib.suppress(Exception):
                self._reactor.unregister_timer(self._heartbeat_timer)
            self._heartbeat_timer = None

    def _heartbeat_tick(self, eventtime: float) -> float:
        """
        Reactor timer: drop a silent link, otherwise PING so the firmware keeps the host.

        :param eventtime: reactor event time
        :return float: reactor.NEVER when the link is down, else the next tick
        """
        if not self._ready:
            return float(self._reactor.NEVER)
        silence = eventtime - self._last_rx_time
        if silence > LINK_SILENCE_LIMIT:
            self._link_lost(f"no data for {silence:.0f}s")
            return float(self._reactor.NEVER)
        try:
            self.send(MSG_PING)
        except BMCUError:
            return float(self._reactor.NEVER)
        return eventtime + HEARTBEAT_INTERVAL

    def send(self, msg_type: int, payload: bytes = b"", cmd_id: Optional[int] = None) -> int:
        """
        Write one frame without waiting for a reply.

        :param msg_type: message id
        :param payload: message payload
        :param cmd_id: command id, allocated when None
        :return int: the command id used
        :raises BMCUError: when the port is closed or the write fails (the link is then
            dropped and a reconnect scheduled)
        """
        if (not self._port_open
            or self._serial is None):
            error_str = f"BMCU {self._name} not connected"
            raise BMCUError(error_str)
        if cmd_id is None:
            cmd_id = self._next_cmd_id()
        frame = encode_packet(msg_type, self._next_seq(), cmd_id, payload)
        try:
            self._serial.write(frame)
            self._serial.flush()
        except Exception as e:
            self._link_lost(f"write failed: {e}")
            error_str = f"BMCU {self._name}: write failed: {e}"
            raise BMCUError(error_str)
        return cmd_id

    def request(self, msg_type: int, payload: bytes = b"",
                expected: Tuple[int, ...] = (MSG_ACK,),
                timeout: float = REQUEST_TIMEOUT) -> Any:
        """
        Send a command and wait for its reply, letting the reactor run meanwhile.

        :param msg_type: message id
        :param payload: message payload
        :param expected: reply message ids that answer this command
        :param timeout: seconds to wait
        :return Any: the decoded reply (a dict for ACK, STATUS, SNAPSHOT, OP_RESULT, HELLO_ACK,
            SLOT_INFO and CALIBRATION, raw bytes otherwise)
        :raises BMCUTimeoutError: when nothing answers in time
        :raises BMCUError: when the firmware refuses the command or the link drops
        """
        if not self._port_open:
            error_str = f"BMCU {self._name} not connected"
            raise BMCUError(error_str)
        cmd_id = self._next_cmd_id()
        pending = _PendingRequest(cmd_id, expected, self._reactor.completion())
        self._pending[cmd_id] = pending
        try:
            self.send(msg_type, payload, cmd_id)
            pending.completion.wait(self._reactor.monotonic() + timeout)
        finally:
            self._pending.pop(cmd_id, None)
        if pending.result is None:
            error_str = (f"BMCU {self._name}: no reply to command 0x{msg_type:02X} "
                         f"(id {cmd_id}) within {timeout:.1f}s")
            raise BMCUTimeoutError(error_str)
        kind, value = pending.result
        if kind == "error":
            raise BMCUError(value)
        return value

    def _handle_read(self, eventtime: float) -> None:
        """
        Reactor fd callback: read what arrived and handle every complete frame.

        :param eventtime: reactor event time
        """
        if self._serial is None:
            return
        try:
            data = self._serial.read(4096)
        except Exception as e:
            self._link_lost(f"read error: {e}")
            return
        if not data:
            return
        self._last_rx_time = eventtime
        for msg_type, seq, cmd_id, payload in self._decoder.feed(data):
            try:
                self._handle_packet(msg_type, seq, cmd_id, payload)
            except Exception as e:
                self._logger.warning(f"BMCU {self._name}: rejected packet 0x{msg_type:02X}: {e}")

    def _complete(self, cmd_id: int, msg_type: int, value: Any) -> None:
        """
        Hand a reply to the request waiting for it, if that request expects this type.

        :param cmd_id: echoed command id
        :param msg_type: reply message id
        :param value: decoded reply
        """
        pending = self._pending.get(cmd_id)
        if (pending is not None
            and msg_type in pending.expected):
            pending.complete(value)

    def _handle_packet(self, msg_type: int, seq: int, cmd_id: int, payload: bytes) -> None:
        """
        Decode one frame, update the cached state and finish the request it answers.

        :param msg_type: message id
        :param seq: sequence number
        :param cmd_id: echoed command id (0 for frames the unit sends on its own)
        :param payload: message payload
        :raises ValueError: on a malformed payload
        """
        if msg_type == MSG_HELLO_ACK:
            hello = parse_hello(payload)
            self._last_rx_seq = seq
            self._complete(cmd_id, msg_type, hello)
            return
        if not self._accept_rx_seq(seq):
            return
        if msg_type == MSG_ACK:
            echo, ok, err = parse_ack(payload)
            if echo != cmd_id:
                error_str = "ACK command id mismatch"
                raise ValueError(error_str)
            pending = self._pending.get(cmd_id)
            if pending is None:
                return
            if ok:
                pending.complete({"ok": True, "error": err})
            else:
                pending.fail(f"BMCU {self._name}: command rejected, error {err}")
        elif msg_type == MSG_ERROR:
            channel, code, details = parse_error(payload)
            pending = self._pending.get(cmd_id)
            message = f"BMCU {self._name}: error {code} on channel {channel} (details {details})"
            if pending is not None:
                pending.fail(message)
            else:
                self._logger.debug(message)
        elif msg_type == MSG_STATUS:
            status = parse_status(payload)
            if (self._session_id
                and status["session_id"] != self._session_id):
                self._link_lost("session changed without a new HELLO")
                return
            self.status = status
            self.status_revision += 1
            self._complete(cmd_id, msg_type, status)
            self._notify_status(status)
        elif msg_type == MSG_SNAPSHOT:
            snapshot = parse_snapshot(payload)
            self.status = snapshot["status"]
            self.status_revision += 1
            self.calibration = snapshot["calibration"]
            self._complete(cmd_id, msg_type, snapshot)
        elif msg_type == MSG_OP_RESULT:
            result = parse_op_result(payload)
            self.last_op = result
            self._complete(cmd_id, msg_type, result)
        elif msg_type == MSG_CALIBRATION:
            calibration = parse_calibration(payload)
            if len(self.calibration) == CHANNELS:
                self.calibration[calibration["channel"]] = calibration
            self._complete(cmd_id, msg_type, calibration)
        elif msg_type == MSG_SLOT_INFO:
            self._complete(cmd_id, msg_type, parse_slot(payload))
        elif msg_type in (MSG_PONG, MSG_CAPS, MSG_CONFIG_VAL, MSG_NVM_DATA):
            self._complete(cmd_id, msg_type, payload)
        elif msg_type == MSG_JAM:
            self._logger.warning(f"BMCU {self._name}: jam reported ({payload.hex()})")
        elif msg_type in (MSG_STATE_CHANGED, MSG_MOTION_DONE):
            self._logger.debug(f"BMCU {self._name}: event 0x{msg_type:02X} {payload.hex()}")
        else:
            self._logger.debug(f"BMCU {self._name}: unknown message 0x{msg_type:02X}")

    def _notify_status(self, status: Dict[str, Any]) -> None:
        """
        Run the status callback, never letting its failure break the read path.

        :param status: parse_status result
        """
        if self.status_callback is None:
            return
        try:
            self.status_callback(status)
        except Exception as e:
            # Never silent: a runout's TOOL_UNLOAD chain runs under this.
            self._logger.error(f"BMCU {self._name}: status callback error: {e}\n"
                               f"{traceback.format_exc()}")

    # Cached status helpers
    def channel_present(self, channel: int) -> bool:
        """
        Whether filament sits in a channel (inserted and at its switch), per the last status.

        :param channel: 0-based channel
        :return bool: True when present
        """
        present = self.status.get("present")
        return bool(present[channel]) if present else False

    def channel_route(self, channel: int) -> int:
        """
        The firmware's route state for a channel, per the last status.

        :param channel: 0-based channel
        :return int: ROUTE_EMPTY, ROUTE_LOADED or ROUTE_UNCERTAIN (EMPTY without a status)
        """
        route = self.status.get("route_state")
        return int(route[channel]) if route else ROUTE_EMPTY

    def channel_motion(self, channel: int) -> int:
        """
        The motion a channel is running, per the last status.

        :param channel: 0-based channel
        :return int: a MOTION_* value (MOTION_IDLE without a status)
        """
        motion = self.status.get("motion")
        return int(motion[channel]) if motion else MOTION_IDLE

    def channel_buffer_pct(self, channel: int) -> int:
        """
        A channel's buffer position, per the last status.

        :param channel: 0-based channel
        :return int: 0..100 (0 without a status)
        """
        buffer_pct = self.status.get("buffer_pct")
        return int(buffer_pct[channel]) if buffer_pct else 0

    def channel_meters(self, channel: int) -> float:
        """
        A channel's encoder odometer, per the last status.

        :param channel: 0-based channel
        :return float: metres (0.0 without a status)
        """
        meters = self.status.get("meters")
        return float(meters[channel]) if meters else 0.0

    def channel_calibrated(self, channel: int) -> bool:
        """
        Whether a channel's buffer sensor is calibrated, per the last status.

        :param channel: 0-based channel
        :return bool: True when the firmware marks it valid
        """
        mask = int(self.status.get("calibration_valid_mask", 0))
        return bool(mask & (1 << channel))

    # Commands
    def refresh(self) -> Dict[str, Any]:
        """
        Ask for a fresh STATUS.

        :return dict: parse_status result
        """
        result: Dict[str, Any] = self.request(MSG_GET_STATUS, b"", (MSG_STATUS,), 1.0)
        return result

    def set_motion(self, channel: int, motion: int) -> None:
        """
        Put a channel into a motion mode.

        :param channel: 0-based channel
        :param motion: a MOTION_* value
        """
        self.request(MSG_SET_MOTION, bytes([channel, motion]), (MSG_ACK,), 1.0)

    def mark_loaded(self, channel: int) -> None:
        """
        Tell the firmware the channel's filament is loaded through to the toolhead. This
        also stops the channel's motion.

        :param channel: 0-based channel
        """
        self.request(MSG_MARK_LOADED, bytes([channel]), (MSG_ACK,), 1.0)

    def mark_unloaded(self, channel: int) -> None:
        """
        Tell the firmware the channel's filament is back in the unit. This also stops the
        channel's motion.

        :param channel: 0-based channel
        """
        self.request(MSG_MARK_UNLOADED, bytes([channel]), (MSG_ACK,), 1.0)

    def stop_all(self) -> None:
        """
        Stop every channel and operation.
        """
        self.request(MSG_STOP_ALL, b"", (MSG_ACK,), 1.0)

    def reset_error(self) -> None:
        """
        Clear the firmware's latched errors.
        """
        self.request(MSG_RESET_ERROR, b"", (MSG_ACK,), 1.0)

    def abort_operation(self) -> None:
        """
        Abort the running operation (feed, retract or calibration).
        """
        self.request(MSG_ABORT_OP, b"", (MSG_ACK,), 1.0)

    def query_operation(self, op_id: int, timeout: float = 1.0) -> Dict[str, Any]:
        """
        Ask for an operation's result record.

        :param op_id: the operation (command) id
        :param timeout: seconds to wait
        :return dict: parse_op_result result
        """
        result: Dict[str, Any] = self.request(MSG_GET_OP_RESULT, struct.pack("<I", op_id),
                                              (MSG_OP_RESULT,), timeout)
        return result

    def runtime_sync(self, payload: Optional[bytes] = None) -> None:
        """
        Push motion settings to the firmware.

        :param payload: pack_runtime_sync result, the stored one when None
        """
        if payload is None:
            payload = self.runtime_payload
        if payload is None:
            error_str = f"BMCU {self._name}: runtime settings were not set"
            raise BMCUError(error_str)
        self.request(MSG_RUNTIME_SYNC, payload, (MSG_ACK,), RUNTIME_SYNC_TIMEOUT)

    def start_operation(self, msg_type: int, payload: bytes, label: str) -> int:
        """
        Start a firmware operation and return its id once the unit accepted it. The
        operation id is the command id; an OP_RESULT that arrives at once (a refused start)
        also completes the wait and is kept in last_op.

        :param msg_type: FEED_TO_CONTACT, FEED_DISTANCE, CHANNEL_RETRACT or CAL_AUTO_START
        :param payload: message payload
        :param label: operation name for the timeout error
        :return int: operation id
        :raises BMCUError: when the start is refused or not acknowledged
        """
        if not self._port_open:
            error_str = f"BMCU {self._name} not connected"
            raise BMCUError(error_str)
        op_id = self._next_cmd_id()
        pending = _PendingRequest(op_id, (MSG_ACK, MSG_OP_RESULT), self._reactor.completion())
        self._pending[op_id] = pending
        try:
            self.send(msg_type, payload, op_id)
            pending.completion.wait(self._reactor.monotonic() + REQUEST_TIMEOUT)
        finally:
            self._pending.pop(op_id, None)
        if pending.result is None:
            error_str = f"BMCU {self._name}: {label} start was not acknowledged"
            raise BMCUTimeoutError(error_str)
        kind, value = pending.result
        if kind == "error":
            raise BMCUError(value)
        return op_id

    def start_feed(self, msg_type: int, channel: int, millimeters: float, contact_pct: int,
                   timeout_ms: int) -> int:
        """
        Start a feed. FEED_TO_CONTACT ends when the buffer reaches contact_pct (DONE,
        contact) or the distance runs out (FAILED, distance_limit); FEED_DISTANCE ends at
        the distance (DONE, target) or when the buffer hits contact_pct first (FAILED,
        buffer_limit).

        :param msg_type: MSG_FEED_TO_CONTACT or MSG_FEED_DISTANCE
        :param channel: 0-based channel
        :param millimeters: distance limit, 5..5000
        :param contact_pct: buffer percentage that counts as contact, 55..98
        :param timeout_ms: firmware-side timeout, 250..300000
        :return int: operation id
        """
        label = "feed to contact" if msg_type == MSG_FEED_TO_CONTACT else "feed distance"
        return self.start_operation(msg_type, pack_feed(channel, millimeters, contact_pct,
                                                        timeout_ms), label)

    def start_channel_retract(self, channel: int) -> int:
        """
        Start the firmware's eject: pull the filament back until the channel's switch
        releases. Only runs on an EMPTY route with filament present and the channel idle.

        :param channel: 0-based channel
        :return int: operation id
        """
        return self.start_operation(MSG_CHANNEL_RETRACT, bytes([channel]), "channel retract")

    def start_auto_calibration(self, mask: int) -> int:
        """
        Start the buffer sensor calibration for the channels in mask.

        :param mask: channel bit mask, 1..15
        :return int: operation id
        """
        if not 1 <= mask <= 0x0f:
            error_str = "calibration channel mask must be within 1..15"
            raise ValueError(error_str)
        return self.start_operation(MSG_CAL_AUTO_START, bytes([mask]), "buffer calibration")

    def set_slot(self, channel: int, color: str, name: str, tmin: int, tmax: int,
                 material: str) -> Dict[str, Any]:
        """
        Set the colour and labels the BMCU shows for a channel.

        :param channel: 0-based channel
        :param color: RRGGBB
        :param name: shown name
        :param tmin: minimum material temperature
        :param tmax: maximum material temperature
        :param material: material code
        :return dict: the SLOT_INFO the unit stored
        """
        payload = pack_slot(channel, color, name, tmin, tmax, material)
        result: Dict[str, Any] = self.request(MSG_SET_SLOT_INFO, payload, (MSG_SLOT_INFO,),
                                              RUNTIME_SYNC_TIMEOUT)
        return result

    def wait_for_op(self, op_id: int, timeout: float,
                    interrupt: Optional[Callable[[], bool]] = None,
                    poll: float = FEED_POLL_S) -> Dict[str, Any]:
        """
        Wait for an operation's result, asking for it once a second. When interrupt()
        turns True the operation is aborted once and the wait continues for the result the
        abort produces.

        :param op_id: operation id from start_operation
        :param timeout: seconds to wait for the result
        :param interrupt: polled each round; True aborts the operation
        :param poll: seconds between rounds
        :return dict: parse_op_result result plus "interrupted" (bool)
        :raises BMCUTimeoutError: when no result arrives in time
        :raises BMCUError: when the link drops meanwhile
        """
        reactor = self._reactor
        deadline = reactor.monotonic() + timeout
        next_query = reactor.monotonic() + OP_QUERY_S
        interrupted = False
        while True:
            if not self._port_open:
                error_str = f"BMCU {self._name}: link dropped while waiting for an operation"
                raise BMCUError(error_str)
            result = self.last_op
            if (result is not None
                and result.get("op_id") == op_id):
                finished = dict(result)
                finished["interrupted"] = interrupted
                return finished
            if (not interrupted
                and interrupt is not None
                and interrupt()):
                interrupted = True
                try:
                    self.abort_operation()
                except BMCUError as e:
                    self._logger.debug(f"BMCU {self._name}: abort failed: {e}")
            now = reactor.monotonic()
            if now >= deadline:
                error_str = f"BMCU {self._name}: operation {op_id} did not finish in {timeout:.0f}s"
                raise BMCUTimeoutError(error_str)
            if now >= next_query:
                try:
                    queried = self.query_operation(op_id, 0.75)
                    if queried.get("op_id") == op_id:
                        finished = dict(queried)
                        finished["interrupted"] = interrupted
                        return finished
                except BMCUError:
                    pass
                next_query = reactor.monotonic() + OP_QUERY_S
            reactor.pause(min(deadline, reactor.monotonic() + poll))

    def stop_channel(self, channel: int) -> None:
        """
        Stop whatever a channel is doing: abort a running operation on it, set it idle and
        confirm the firmware reports it idle.

        :param channel: 0-based channel
        :raises BMCUError: when the channel does not come to rest
        """
        status = self.refresh()
        if (status["active_op_state"] == OP_STATE_RUNNING
            and status["active_op_channel"] == channel):
            self.abort_operation()
            self.refresh()
        self.set_motion(channel, MOTION_IDLE)
        status = self.refresh()
        if status["motion"][channel] != MOTION_IDLE:
            error_str = f"BMCU {self._name}: channel {channel + 1} did not stop"
            raise BMCUError(error_str)


# Unit
def _bmcu_logo(name: str) -> str:
    """
    Prep console banner: a box with four spool bays and the R/E/A/D/Y letters.

    :param name: unit name shown under the box
    :return str: HTML-tagged multi-line logo string
    """
    rows = [
        "+-----------------+",
        "|      B M C U    |",
        "+---+---+---+---+-+",
        "| O | O | O | O | |",
        "+---+---+---+---+-+",
    ]
    body = "\n".join(f"{letter}  {row}" for letter, row in zip("READY", rows))
    return f"<span class=success--text>{body}</span>\n   {name}\n"


def _bmcu_logo_error(name: str) -> str:
    """
    Error variant of the prep console banner.

    :param name: unit name shown under the box
    :return str: HTML-tagged multi-line error logo string
    """
    rows = [
        "+-----------------+",
        "|      B M C U    |",
        "+-----------------+",
        "|     X ERROR     |",
        "+-----------------+",
    ]
    body = "\n".join(f"{letter}  {row}" for letter, row in zip("ERROR", rows))
    return f"<span class=error--text>{body}</span>\n   {name}\n"


class afcBMCU(afcUnit):
    """
    Four-lane BMCU driven over its own serial link.

    The BMCU moves the filament itself, so its lanes are plain [AFC_lane] sections with no
    steppers (stepperless_drive). Loads feed until the toolhead sensor triggers or the
    filament meets resistance, unloads hand the filament back to the BMCU's pull-back, and
    while a lane is in the toolhead the BMCU follows the extruder with its pressure buffer.
    The hub is virtual: the BMCU has no hub switch.
    """

    _CONNECT_MAX_RETRIES = 3
    _CONNECT_RETRY_DELAYS = (5.0, 10.0, 20.0)
    _CONNECT_WATCH_INTERVAL = 30.0
    _PREP_CONNECT_WAIT = 45.0

    def __init__(self, config: ConfigWrapper) -> None:
        """
        Configure the BMCU unit and register its gcode commands.

        :param config: Klipper ConfigWrapper for this unit section. Reads the serial port,
            the BMCU motion settings pushed with RUNTIME_SYNC, the feed and unload limits
            and the hub staging option, then registers the AFC_BMCU_* commands.
        """
        super().__init__(config)
        self.type = config.get("type", "BMCU")
        self.stepperless_drive: bool = True

        self.serial_port: str = config.get("serial_port")
        self.baud_rate = config.getint("baud_rate", DEFAULT_BAUD)
        # Firmware versions outside SUPPORTED_FIRMWARE are refused unless this is off.
        self.firmware_check = config.getboolean("firmware_check", True)

        # Motion settings the BMCU runs with (BMCU-Klipper's defaults). Pushed to the
        # firmware on every connect; the ranges are the firmware's.
        self.load_speed = config.getfloat("load_speed", 80.0, minval=10.0, maxval=120.0)
        self.pull_speed = config.getfloat("pull_speed", 80.0, minval=10.0, maxval=120.0)
        self.pull_speed_end = config.getfloat("pull_speed_end", 12.0, minval=4.0, maxval=40.0)
        self.load_pressure_pct = config.getint("load_pressure_pct", 82, minval=75, maxval=95)
        self.jam_timeout = config.getfloat("jam_timeout", 20.0, minval=1.0, maxval=120.0)
        self.before_pullback_target_pct = config.getint("before_pullback_target_pct", 40,
                                                        minval=20, maxval=60)
        # Pull-back length for a lane whose hub gives no afc_unload_bowden_length, and the
        # length the BMCU keeps between unloads.
        self.unload_retract = config.getfloat("unload_retract", 200.0, minval=10.0,
                                              maxval=2000.0)
        self.autoload_length = config.getfloat("autoload_length", 120.0, minval=10.0,
                                               maxval=1000.0)
        self.system_led_color = config.get("system_led_color", "FFFFFF")
        try:
            self._system_led_rgb = parse_rgb(self.system_led_color)
        except ValueError as e:
            error_str = f"[{config.get_name()}] system_led_color: {e}"
            raise error(error_str)

        # Feeding: a load stops when the buffer reaches load_contact_pct (filament meets
        # resistance) or the toolhead sensor triggers, whichever comes first.
        self.load_contact_pct = config.getint("load_contact_pct", 82, minval=55, maxval=98)
        self.feed_timeout = config.getfloat("feed_timeout", 100.0, minval=1.0, maxval=300.0)
        # Extra distance a load may feed past the configured lengths before it is called
        # a failure to reach the toolhead.
        self.bowden_overshoot = config.getfloat("bowden_overshoot", 100.0, minval=0.0)
        self.unload_timeout = config.getfloat("unload_timeout", 60.0, minval=1.0)
        self._unit_load_to_hub = config.getboolean("load_to_hub", None)

        self._conn: Optional[BMCUConnection] = None
        self._slot_map: Dict[str, int] = {}
        self._slot_warned: set[str] = set()
        self._operation_active = False
        self._operation_holds = 0
        # Parked lane swap: channels holding the status sync, channels whose pull-back was
        # prepared (value: filament seen at the channel switch then), channels told to stop
        # and channels a parked swap method is running on.
        self._parked_swap_held: set[int] = set()
        self._parked_swap_tail: Dict[int, bool] = {}
        # The pull-back length each prepared channel was given, kept in every RUNTIME_SYNC
        # this unit sends until the swap ends.
        self._parked_swap_lengths: Dict[int, float] = {}
        self._parked_swap_aborted: set[int] = set()
        # What told a channel's parked swap method to stop, when it was not the swap itself.
        self._parked_swap_stop_cause: Dict[int, str] = {}
        self._parked_swap_running: set[int] = set()
        # Channels whose lane parked_swap_feed left waiting at a head: the lane, its
        # extruder, whether the head's sensor saw it, mm fed, the buffer reading, whether
        # parked_swap_engage has set the BMCU following it and mm drawn into the gears.
        self._parked_swap_prestaged: Dict[int, Dict[str, Any]] = {}
        # Lanes that read ready to load (loaded_to_hub) with the tip not at the hub but
        # further back: at the channel switch, or where an unload's pull-back left it.
        self._unstaged: set[str] = set()
        # The unstaged lanes are kept in a file of the unit's own so they survive a
        # restart: whether it was read, what it holds for this unit, the retries left for
        # a save that waits for AFC's prep, and the writer thread with its queue.
        self._unstaged_read = False
        self._unstaged_saved: List[str] = []
        self._unstaged_queued: List[str] = []
        self._unstaged_retries = 0
        self._unstaged_queue: queue.Queue[Any] = queue.Queue()
        self._unstaged_sentinel = object()
        self._unstaged_thread: Optional[threading.Thread] = None
        self._prev_states_stale = False
        self._prev_present: Dict[str, bool] = {}
        self._first_connect_pending = False
        self.logo = _bmcu_logo(self.name)
        self.logo_error = _bmcu_logo_error(self.name)

        self.gcode: GCodeDispatch = self.printer.lookup_object("gcode")
        self.printer.register_event_handler("klippy:disconnect", self._handle_klippy_disconnect)
        self.gcode.register_mux_command("AFC_BMCU_STATUS", "UNIT", self.name,
                                        self.cmd_AFC_BMCU_STATUS,
                                        desc=self.cmd_AFC_BMCU_STATUS_help)
        self.gcode.register_mux_command("AFC_BMCU_CALIBRATE_BUFFER", "UNIT", self.name,
                                        self.cmd_AFC_BMCU_CALIBRATE_BUFFER,
                                        desc=self.cmd_AFC_BMCU_CALIBRATE_BUFFER_help)
        self.gcode.register_mux_command("AFC_BMCU_STOP", "UNIT", self.name,
                                        self.cmd_AFC_BMCU_STOP, desc=self.cmd_AFC_BMCU_STOP_help)

    # Connection lifecycle
    def handle_connect(self) -> None:
        """
        Map lanes to channels and seed each lane's virtual-hub load state.

        BMCU lanes have no load pin, so _load_state would default True. Start it False so
        the virtual hub reads clear until a load drives it.
        """
        super().handle_connect()
        self._slot_map = self._build_slot_map()
        for lane in self.lanes.values():
            lane._load_state = False

    def handle_ready(self) -> None:
        """
        `klippy:ready`: sort the lanes, seed the virtual hub, then defer the serial connect
        onto a reactor callback so it runs once the reactor is fully up.
        """
        super().handle_ready()
        for lane in self.lanes.values():
            self._set_hub_state(lane)
        self._first_connect_pending = True
        self.afc.reactor.register_callback(self._deferred_connect)

    def _handle_klippy_disconnect(self) -> None:
        """
        Release the serial port on teardown so a restart can open it again, and end the
        writer thread of the unstaged lanes file.
        """
        conn = self._conn
        if conn is not None:
            conn.reconnect_enabled = False
            with contextlib.suppress(Exception):
                conn.disconnect()
        self._conn = None
        self._join_unstaged_thread()

    def _runtime_payload(self, retract_override: Optional[Tuple[int, float]] = None) -> bytes:
        """
        The RUNTIME_SYNC payload for this unit's settings. A channel a parked swap prepared
        keeps the pull-back length it was given: RUNTIME_SYNC sets every channel's length at
        once and the BMCU takes it at any time (bmcu_protocol.cpp:1520-1560), and it reads a
        channel's length until its pull-back starts (Motion_control.cpp:2785-2791, 2813), so
        a move or unload on another channel would otherwise change it.

        :param retract_override: (channel, mm) to use for one channel's pull-back length
            instead of unload_retract
        :return bytes: pack_runtime_sync result
        """
        retract = [self.unload_retract] * CHANNELS
        for held_channel, held_mm in self._parked_swap_lengths.items():
            retract[held_channel] = held_mm
        if retract_override is not None:
            channel, millimeters = retract_override
            retract[channel] = millimeters
        return pack_runtime_sync(self.load_pressure_pct, self.load_speed, self.pull_speed,
                                 self.pull_speed_end, self.jam_timeout * 1000.0,
                                 self.before_pullback_target_pct, retract,
                                 [self.autoload_length] * CHANNELS, self._system_led_rgb)

    def _make_connection(self) -> BMCUConnection:
        """
        Create the serial link with this unit's runtime settings attached.

        :return BMCUConnection: the new, not yet opened link
        """
        conn = BMCUConnection(self.afc.reactor, self.serial_port, self.logger, self.baud_rate,
                              self.name, self.firmware_check)
        conn.runtime_payload = self._runtime_payload()
        return conn

    def _deferred_connect(self, eventtime: float) -> None:
        """
        Connect after the reactor is running, retrying a few times for a slow USB
        enumeration, then keep looking for a unit that is still missing.

        :param eventtime: reactor event time (unused)
        """
        last_err: Optional[Exception] = None
        for attempt in range(self._CONNECT_MAX_RETRIES):
            try:
                self._conn = self._make_connection()
                try:
                    self._conn.connect()
                finally:
                    self._first_connect_pending = False
                if attempt > 0:
                    self.logger.info(f"BMCU {self.name}: connected on attempt {attempt + 1}")
                break
            except Exception as e:
                last_err = e
                self._conn = None
                if attempt < self._CONNECT_MAX_RETRIES - 1:
                    delay = self._CONNECT_RETRY_DELAYS[attempt]
                    self.logger.info(f"BMCU {self.name}: serial port not available, retrying "
                                     f"in {delay:.0f}s (attempt {attempt + 1}/"
                                     f"{self._CONNECT_MAX_RETRIES})")
                    self.afc.reactor.pause(self.afc.reactor.monotonic() + delay)
        else:
            self.logger.error(f"BMCU {self.name}: failed to connect at {self.serial_port} "
                              f"after {self._CONNECT_MAX_RETRIES} attempts: {last_err}")
            self.logger.info(f"BMCU {self.name}: will keep looking for it every "
                             f"{self._CONNECT_WATCH_INTERVAL:.0f}s")
            waketime = self.afc.reactor.monotonic() + self._CONNECT_WATCH_INTERVAL
            self.afc.reactor.register_callback(self._watch_for_unit, waketime)
            return
        self._finish_connect()

    def _watch_for_unit(self, eventtime: float) -> None:
        """
        Try one connect to a unit that was missing at startup, and look again later while
        it stays missing.

        :param eventtime: reactor event time (unused)
        """
        if (self._conn is not None
            and self._conn.connected):
            return
        try:
            self._conn = self._make_connection()
            self._conn.connect()
        except Exception as e:
            self._conn = None
            self.logger.debug(f"BMCU {self.name}: still not found: {e}")
            waketime = self.afc.reactor.monotonic() + self._CONNECT_WATCH_INTERVAL
            self.afc.reactor.register_callback(self._watch_for_unit, waketime)
            return
        self.logger.info(f"BMCU {self.name}: found it, connecting late")
        self._finish_connect()

    def _finish_connect(self) -> None:
        """
        Set the unit up once its link is connected: take the lane states from the snapshot,
        hook the status stream and the reconnect, and send the lanes' colours to the BMCU.
        """
        conn = self._conn
        if conn is None:
            return
        self._prev_states_stale = True
        self._sync_channel_states(conn.status)
        conn.status_callback = self._on_status
        conn.reconnect_callback = self._on_reconnect
        self.afc.reactor.register_callback(self._push_all_slots)

    def _on_reconnect(self) -> None:
        """
        The BMCU reset its session (the handshake ran again), so re-baseline the lane
        states before the next status frame can look like an insert or a removal.
        """
        self.logger.info(f"BMCU {self.name}: reconnected")
        self._prev_states_stale = True
        self.afc.reactor.register_callback(self._push_all_slots)

    def _wait_first_connect(self) -> None:
        """
        Let the first connect attempt after ready finish before PREP reads the unit, so a
        slow port does not make every lane read BMCU NOT CONNECTED.
        """
        reactor = self.afc.reactor
        deadline = reactor.monotonic() + self._PREP_CONNECT_WAIT
        said = False
        while (self._first_connect_pending
               and reactor.monotonic() < deadline):
            if not said:
                said = True
                self.logger.debug(f"BMCU {self.name}: PREP waiting for the serial connect")
            reactor.pause(reactor.monotonic() + 0.1)

    def _connected(self) -> Optional[BMCUConnection]:
        """
        The link when it is up.

        :return Optional[BMCUConnection]: the connection, or None while disconnected
        """
        conn = self._conn
        if (conn is not None
            and conn.connected):
            return conn
        return None

    # Lane and channel bookkeeping
    def _build_slot_map(self) -> Dict[str, int]:
        """
        Map each lane name to its 0-based channel from the 1-based config index, so an
        out-of-range or duplicate index is a clear config error instead of two lanes
        driving one channel.

        :return dict: lane name -> 0-based channel
        :raises error: on an out-of-range or duplicate lane index
        """
        slot_map: Dict[str, int] = {}
        owner: Dict[int, str] = {}
        for lane_name, lane in self.lanes.items():
            idx = lane.index
            if not (1 <= idx <= CHANNELS):
                error_str = (f"BMCU {self.name}: lane '{lane_name}' has index {idx}, outside "
                             f"this unit's channels 1..{CHANNELS}, fix the lane's unit: value.")
                raise error(error_str)
            channel = idx - 1
            if channel in owner:
                error_str = (f"BMCU {self.name}: lanes '{owner[channel]}' and '{lane_name}' both "
                             f"map to channel {idx}, each lane needs a unique index.")
                raise error(error_str)
            owner[channel] = lane_name
            slot_map[lane_name] = channel
        return slot_map

    def _channel(self, lane: AFCLane) -> int:
        """
        A lane's 0-based channel. An unknown lane falls back to channel 0 with a warning
        once; a correctly configured unit never hits this.

        :param lane: the lane
        :return int: the channel
        """
        channel = self._slot_map.get(lane.name)
        if channel is None:
            if lane.name not in self._slot_warned:
                self._slot_warned.add(lane.name)
                self.logger.warning(f"BMCU {self.name}: lane {lane.name!r} is not in this unit's "
                                    f"channel map {sorted(self._slot_map)}, defaulting to "
                                    "channel 1; check the unit/lane configuration")
            return 0
        return channel

    def _is_virtual_hub(self, lane: AFCLane) -> bool:
        """
        Whether the lane's hub is a virtual (pinless) hub.

        :param lane: the lane
        :return bool: True when the lane has a hub that reports is_virtual_pin()
        """
        hub = lane.hub_obj
        return (hub is not None
                and hasattr(hub, "is_virtual_pin")
                and bool(hub.is_virtual_pin()))

    def _set_hub_state(self, lane: AFCLane, state: Optional[bool] = None) -> None:
        """
        Drive the virtual hub's live signal: occupied only while the lane is loaded through
        to the toolhead. A real hub switch keeps its own pin callback.

        :param lane: the lane
        :param state: the signal to set; None takes it from the lane's tool_loaded
        """
        if self._is_virtual_hub(lane):
            lane._load_state = lane.tool_loaded if state is None else state

    def _set_ready(self, lane: AFCLane, staged: bool) -> None:
        """
        Mark a lane whose channel holds filament ready to load. On a virtual hub the lane's
        load_state is its loaded_to_hub (AFC_lane.py, load_state), so a lane that is to be
        loaded again must keep it set, as AFC's own unload leaves it (AFC.py:2478) and as
        the ACE unit does after its unwind (AFC_ACE.py:2431-2432).

        :param lane: the lane
        :param staged: True when the tip is at the hub, False when it is further back
        """
        lane.loaded_to_hub = True
        if staged:
            self._unstaged.discard(lane.name)
        else:
            self._unstaged.add(lane.name)
        self._save_unstaged()

    def _set_not_ready(self, lane: AFCLane) -> None:
        """
        Mark a lane whose channel no longer holds usable filament not ready to load.

        :param lane: the lane
        """
        lane.loaded_to_hub = False
        self._unstaged.discard(lane.name)
        self._parked_swap_prestaged.pop(self._slot_map.get(lane.name, -1), None)
        self._save_unstaged()

    def _is_staged(self, lane: AFCLane) -> bool:
        """
        Whether the lane's tip is at the hub, so a feed to the toolhead needs no dist_hub.

        :param lane: the lane
        :return bool: True for a ready lane that is not known to sit further back
        """
        return (bool(lane.loaded_to_hub)
                and lane.name not in self._unstaged)

    # The unstaged lanes file
    def _unstaged_file(self) -> Optional[str]:
        """
        Path of the unit's own file beside AFC's variables file.

        :return Optional[str]: the path, None when AFC has no variables file
        """
        var_file = getattr(self.afc, "VarFile", None)
        if not var_file:
            return None
        return f"{var_file}{UNSTAGED_FILE_SUFFIX}"

    def _read_unstaged(self) -> None:
        """
        Read this unit's unstaged lanes from the file, once. Called from the first
        system_Test: PREP restores every lane's saved state before it tests any lane, so
        loaded_to_hub is the restored value here. A name is kept only for a lane of this
        unit that is still ready. A missing file is normal; one that cannot be read or is
        not in the expected shape is reported once and read as empty.
        """
        if self._unstaged_read:
            return
        self._unstaged_read = True
        path = self._unstaged_file()
        if (path is None
            or not os.path.exists(path)):
            return
        try:
            with open(path, "r") as f:
                data = json.load(f)
            names = data.get(self.name, [])
            if not all(isinstance(name, str) for name in names):
                error_str = "a lane name is not text"
                raise ValueError(error_str)
        except (OSError, ValueError, AttributeError, TypeError) as e:
            self.logger.warning(f"BMCU {self.name}: could not read {path}, taking every lane "
                                f"as staged at the hub: {e}")
            return
        self._unstaged_saved = sorted(names)
        self._unstaged_queued = self._unstaged_saved
        for name in names:
            lane = self.lanes.get(name)
            if (lane is not None
                and lane.loaded_to_hub):
                self._unstaged.add(name)
        self._save_unstaged()

    def _save_unstaged(self) -> None:
        """
        Queue the unstaged lanes for the file when they differ from what was last queued
        for it. As
        AFC.save_vars (AFC.py:1320) nothing is written before AFC's prep is done, so a
        start-up cannot replace the file before it was read; the save is tried again later.
        """
        names = sorted(self._unstaged)
        path = self._unstaged_file()
        if (names == self._unstaged_queued
            or path is None):
            return
        if not getattr(self.afc, "prep_done", False):
            if self._unstaged_retries == 0:
                self._unstaged_retries = UNSTAGED_SAVE_RETRIES
                reactor = self.afc.reactor
                reactor.register_callback(self._save_unstaged_retry,
                                          reactor.monotonic() + UNSTAGED_SAVE_RETRY_S)
            return
        self._unstaged_queued = names
        if self._unstaged_thread is None:
            # A queue and a writer thread, as AFC keeps for its own variables file
            # (AFC.py:175-179), so a slow disk does not block the reactor.
            self._unstaged_thread = threading.Thread(target=self._unstaged_worker, daemon=True,
                                                     name=f"afc_bmcu_{self.name}")
            self._unstaged_thread.start()
        self._unstaged_queue.put_nowait((path, names))

    def _save_unstaged_retry(self, eventtime: float) -> None:
        """
        Reactor callback: save the unstaged lanes once AFC's prep is done, else look again
        while retries are left.

        :param eventtime: reactor event time (unused)
        """
        self._unstaged_retries -= 1
        if getattr(self.afc, "prep_done", False):
            self._unstaged_retries = 0
            self._save_unstaged()
            return
        if self._unstaged_retries > 0:
            reactor = self.afc.reactor
            reactor.register_callback(self._save_unstaged_retry,
                                      reactor.monotonic() + UNSTAGED_SAVE_RETRY_S)

    def _unstaged_worker(self) -> None:
        """
        Writer thread loop: write the queued lists in order until the sentinel arrives
        (AFC.py:1362-1379, _var_write_worker).
        """
        while True:
            item = self._unstaged_queue.get()
            if item is self._unstaged_sentinel:
                return
            path, names = item
            self._write_unstaged(path, names)

    def _write_unstaged(self, path: str, names: List[str]) -> None:
        """
        Write this unit's unstaged lanes into the file, keeping the other units' entries.
        Runs on the writer thread. The file is written to a temporary one first and then
        replaced, so it is never left half written (AFC.py:1381-1404,
        _write_vars_snapshot).

        :param path: the file
        :param names: sorted lane names
        """
        try:
            with _UNSTAGED_FILE_LOCK:
                data: Dict[str, Any] = {}
                if os.path.exists(path):
                    with contextlib.suppress(OSError, ValueError):
                        with open(path, "r") as f:
                            existing = json.load(f)
                        if isinstance(existing, dict):
                            data = existing
                data[self.name] = names
                temp_path = f"{path}.tmp"
                with open(temp_path, "w") as f:
                    f.write(json.dumps(data, indent=4))
                    f.flush()
                    os.fsync(f.fileno())
                os.replace(temp_path, path)
        except Exception as e:
            err = f"Error:{e}\n{traceback.format_exc()}"
            # Back onto the reactor thread before logging, as AFC does (AFC.py:1400-1404).
            self.afc.reactor.register_async_callback(
                lambda et, err=err, names=names: self._unstaged_write_failed(err, names))
            return
        self.afc.reactor.register_async_callback(
            lambda et, names=names: self._unstaged_written(names))

    def _unstaged_written(self, names: List[str]) -> None:
        """
        On the reactor thread: the file now holds these names.

        :param names: the names written
        """
        self._unstaged_saved = names

    def _unstaged_write_failed(self, err: str, names: List[str]) -> None:
        """
        On the reactor thread: a write failed. It is logged, and the file is taken to hold
        what it held before, so the next save writes again. Nothing retries on a timer, as
        for AFC's own variables file, which its next save_vars rewrites (AFC.py:1397-1416).

        :param err: formatted error and traceback
        :param names: the names that were not written
        """
        self._log_unstaged_error(err)
        if self._unstaged_queued == names:
            self._unstaged_queued = self._unstaged_saved

    def _log_unstaged_error(self, err: str) -> None:
        """
        Log a failed write of the unstaged lanes file, on the reactor thread.

        :param err: formatted error and traceback
        """
        self.logger.error(f"BMCU {self.name}: could not save the unstaged lanes: {err}")

    def _join_unstaged_thread(self) -> None:
        """
        End the writer thread after it has written what is queued, as AFC.join_threads
        does on klippy:disconnect (AFC.py:1351-1358).
        """
        thread = self._unstaged_thread
        if thread is None:
            return
        self._unstaged_queue.put_nowait(self._unstaged_sentinel)
        thread.join()
        self._unstaged_thread = None

    @contextlib.contextmanager
    def _operation(self) -> Iterator[None]:
        """
        Pause the status-driven lane sync while this unit moves filament, then force a
        re-baseline so the moves are not read as inserts or removals.
        """
        self._hold_status_sync()
        try:
            yield
        finally:
            self._release_status_sync()

    def _hold_status_sync(self) -> None:
        """
        Take one hold on the status-driven lane sync. Holds are counted, so a foreground
        operation that ends while a parked swap still holds the sync does not release it.
        """
        self._operation_holds += 1
        self._operation_active = True

    def _release_status_sync(self) -> None:
        """
        Give one hold back. The sync resumes with the last hold, and the next status frame
        only re-baselines.
        """
        self._operation_holds = max(self._operation_holds - 1, 0)
        if self._operation_holds == 0:
            self._operation_active = False
        self._prev_states_stale = True

    def _on_status(self, status: Dict[str, Any]) -> None:
        """
        Status stream callback: keep the lanes in step with the hardware when idle.

        :param status: parse_status result
        """
        if self._operation_active:
            return
        self._sync_channel_states(status)

    def _sync_channel_states(self, status: Dict[str, Any]) -> None:
        """
        Read each lane's filament-present flag from a status frame. A change since the
        previous frame is an insert or a removal and goes through the lane's load/runout
        handler, except right after an operation or a connect, when the previous frame is
        stale and the new one only re-baselines.

        :param status: parse_status result
        """
        present = status.get("present")
        if not present:
            return
        resync = self._prev_states_stale
        self._prev_states_stale = False
        for lane in self.lanes.values():
            channel = self._channel(lane)
            is_present = bool(present[channel])
            self._set_hub_state(lane)
            lane.prep_state = is_present
            prev = self._prev_present.get(lane.name)
            if (not resync
                and prev is not None
                and prev != is_present):
                self._dispatch_load_runout(lane, self.afc.reactor.monotonic(), is_present)
            self._prev_present[lane.name] = is_present

    def _dispatch_load_runout(self, lane: AFCLane, eventtime: float, load_state: bool) -> None:
        """
        Run a lane's load/runout handler with its failures made visible.

        This runs inside the serial read path, which would otherwise swallow an exception
        into a log line. Catching it here logs it to AFC and raises an AFC error so a
        failed unload is visible and recoverable.

        :param lane: lane whose filament-present flag changed
        :param eventtime: reactor event time of the change
        :param load_state: True when filament is now present
        """
        kind = "load" if load_state else "runout"
        try:
            lane.handle_load_runout(eventtime, load_state)
        except Exception as e:
            self.logger.error(f"{lane.name}: {kind} handling failed: {e}",
                              traceback=traceback.format_exc())
            try:
                self.afc.error.AFC_error(f"Lane {lane.name} {kind} handling failed: {e}\n"
                                         "Filament may still be loaded in the toolhead, check "
                                         "the toolhead before resuming.",
                                         pause=self.afc.function.in_print())
            except Exception:
                self.logger.debug("Unable to raise AFC error for the failed runout handler",
                                  traceback=traceback.format_exc())

    def _push_all_slots(self, eventtime: float) -> None:
        """
        Reactor callback: send every lane's colour and material to the BMCU's LEDs.

        :param eventtime: reactor event time (unused)
        """
        for lane in self.lanes.values():
            self._push_slot(lane)

    def _push_slot(self, lane: AFCLane) -> None:
        """
        Show a lane's colour and material on its BMCU channel. Never fatal.

        :param lane: the lane
        """
        conn = self._connected()
        if (conn is None
            or self._operation_active):
            return
        color = lane.color or "FFFFFF"
        material = lane.material or ""
        try:
            conn.set_slot(self._channel(lane), color, lane.name, 0, 0, material)
        except (BMCUError, ValueError) as e:
            self.logger.debug(f"BMCU {self.name}: slot info for {lane.name} not set: {e}")

    def _log_delta(self, msg: str) -> None:
        """
        Call AFC's delta-time logger defensively: it raises when used before a toolchange
        started its clock, and a timing-log failure must never break a move.

        :param msg: message to log
        """
        dt = getattr(self.afc, "afcDeltaTime", None)
        if dt is None:
            return
        try:
            if dt.start_time is None:
                dt.set_start_time()
            dt.log_with_time(msg)
        except Exception:
            pass

    def lane_tool_loaded(self, lane: AFCLane) -> None:
        """
        Lane LED hook for a lane loaded in its head: also bring the virtual hub's signal in
        line with it. AFC calls this as it marks a lane loaded (set_tool_loaded,
        AFC_lane.py:1720-1729), so a lane a parked swap engaged with its head docked reads
        occupied from the moment its load completes, also when the finish does not engage
        it again.

        :param lane: the lane
        """
        super().lane_tool_loaded(lane)
        self._set_hub_state(lane)

    def lane_loaded(self, lane: AFCLane, force: bool = False) -> None:
        """
        Lane LED hook: also show the lane's colour on the BMCU, off the caller's path.

        :param lane: the lane
        :param force: forwarded to the base hook
        """
        super().lane_loaded(lane, force)
        self.afc.reactor.register_callback(lambda et, ln=lane: self._push_slot(ln))

    # Unit interface
    def prep_load(self, lane: AFCLane) -> None:
        """
        No-op: the BMCU stages filament in prep_post_load, with a feed, not during prep_load.

        :param lane: lane being prepped (unused)
        """
        pass

    def prep_post_load(self, lane: AFCLane) -> None:
        """
        Stage a lane's filament at the hub when load_to_hub is set: feed dist_hub. The hub
        is virtual, so reaching it is not confirmed by a switch; a feed that meets
        resistance earlier is treated as staged and logged.

        :param lane: lane to stage
        """
        if self._unit_load_to_hub is not None:
            load_to_hub = self._unit_load_to_hub
        else:
            load_to_hub = lane.load_to_hub
        if (not load_to_hub
            or lane.loaded_to_hub
            or not lane.prep_state):
            # Filament in the channel is ready to load from where it is, staged or not.
            if (lane.prep_state
                and not lane.loaded_to_hub):
                self._set_ready(lane, False)
            return
        conn = self._connected()
        if conn is None:
            return
        channel = self._channel(lane)
        with self._operation():
            try:
                result = self._feed_distance(conn, channel, lane.dist_hub)
            except (BMCUError, ValueError) as e:
                self.logger.error(f"BMCU {self.name}: staging {lane.name} at the hub failed: {e}")
                return
        if result["ok"]:
            self.logger.info(f"BMCU {self.name}: {lane.name} staged at hub "
                             f"(dist_hub={lane.dist_hub:.0f}mm)")
        elif result["reason"] == "buffer_limit":
            self.logger.info(f"BMCU {self.name}: {lane.name} met resistance after "
                             f"{result['measured_mm']:.0f}mm of {lane.dist_hub:.0f}mm, treating "
                             "it as staged at the hub")
        else:
            self.logger.error(f"BMCU {self.name}: staging {lane.name} at the hub stopped: "
                              f"{result['reason']} after {result['measured_mm']:.0f}mm")
            return
        self._set_ready(lane, True)
        self._set_hub_state(lane)
        self.afc.save_vars()

    def _feed_distance(self, conn: BMCUConnection, channel: int, millimeters: float,
                       interrupt: Optional[Callable[[], bool]] = None) -> Dict[str, Any]:
        """
        Feed a set distance and wait for the result.

        :param conn: the link
        :param channel: 0-based channel
        :param millimeters: distance (clamped to the firmware's 5..5000)
        :param interrupt: see BMCUConnection.wait_for_op
        :return dict: the operation result
        """
        distance = min(max(millimeters, 5.0), 5000.0)
        op_id = conn.start_feed(MSG_FEED_DISTANCE, channel, distance, self.load_contact_pct,
                                int(self.feed_timeout * 1000.0))
        return conn.wait_for_op(op_id, self.feed_timeout + 5.0, interrupt)

    def _feed_to_contact(self, conn: BMCUConnection, channel: int, millimeters: float,
                         interrupt: Optional[Callable[[], bool]] = None) -> Dict[str, Any]:
        """
        Feed until the filament meets resistance, the distance runs out or interrupt()
        fires, and wait for the result.

        :param conn: the link
        :param channel: 0-based channel
        :param millimeters: distance limit (clamped to the firmware's 5..5000)
        :param interrupt: see BMCUConnection.wait_for_op
        :return dict: the operation result
        """
        distance = min(max(millimeters, 5.0), 5000.0)
        op_id = conn.start_feed(MSG_FEED_TO_CONTACT, channel, distance, self.load_contact_pct,
                                int(self.feed_timeout * 1000.0))
        return conn.wait_for_op(op_id, self.feed_timeout + 5.0, interrupt)

    def _pull_back(self, conn: BMCUConnection, channel: int, timeout: float,
                   interrupt: Optional[Callable[[], bool]] = None,
                   allow_transient_buffer_extremes: bool = False) -> Dict[str, Any]:
        """
        Run the firmware's pull-back on a channel and wait until the channel is idle again,
        as BMCU-Klipper's _wait_pullback_safe does. The status is refreshed once after the
        command so the cached frame from before it is never read as the end. A buffer
        pinned at either stop (2 % or less, 98 % or more) across three fresh status frames
        spanning 0.4 s is a jam: the channel is stopped and a BMCUError raised.

        :param conn: the link
        :param channel: 0-based channel
        :param timeout: seconds to wait for the channel to come to rest
        :param interrupt: polled each round; True stops the channel and ends the wait
        :param allow_transient_buffer_extremes: no jam test on the buffer's stops, a 0.5 s
            round and a status query every second, as BMCU-Klipper pulls back from a U1
            head whose extruder does not hold the filament (manager.py:13244-13248,
            8523, 8554-8557)
        :return dict: buffer_pct at the end and encoder_mm pulled
        :raises BMCUStoppedError: when interrupt() turned True
        :raises BMCUError: on a jam, a timeout or a dropped link
        """
        reactor = self.afc.reactor
        start_m = conn.channel_meters(channel)
        conn.set_motion(channel, MOTION_PULL_BACK)
        deadline = reactor.monotonic() + timeout
        conn.refresh()
        next_poll = 0.0
        extreme_since: Optional[float] = None
        extreme_samples = 0
        last_revision = conn.status_revision
        poll_s = FEED_POLL_S
        query_s = 0.15
        if allow_transient_buffer_extremes:
            poll_s = PARKED_PULL_BACK_POLL_S
            query_s = PARKED_STATUS_QUERY_S
        while True:
            # The cancel check of BMCU-Klipper's _wait_pullback_safe (manager.py:8486-8499).
            if (interrupt is not None
                and interrupt()):
                with contextlib.suppress(BMCUError):
                    conn.stop_channel(channel)
                error_str = f"BMCU {self.name}: pull-back stopped"
                raise BMCUStoppedError(error_str)
            if not conn.connected:
                error_str = f"BMCU {self.name}: link dropped during the pull-back"
                raise BMCUError(error_str)
            motion = conn.channel_motion(channel)
            buffer_pct = conn.channel_buffer_pct(channel)
            encoder_mm = abs(conn.channel_meters(channel) - start_m) * 1000.0
            now = reactor.monotonic()
            if motion == MOTION_IDLE:
                return {"buffer_pct": buffer_pct, "encoder_mm": encoder_mm}
            if (not allow_transient_buffer_extremes
                and conn.status_revision != last_revision):
                last_revision = conn.status_revision
                if (buffer_pct <= 2
                    or buffer_pct >= 98):
                    if extreme_samples == 0:
                        extreme_since = now
                    extreme_samples += 1
                    if (extreme_samples >= 3
                        and extreme_since is not None
                        and now - extreme_since >= 0.4):
                        with contextlib.suppress(BMCUError):
                            conn.stop_channel(channel)
                        error_str = (f"BMCU {self.name}: pull-back jammed, buffer stayed at "
                                     f"{buffer_pct}% across {extreme_samples} status frames "
                                     "(motors stopped)")
                        raise BMCUError(error_str)
                else:
                    extreme_since = None
                    extreme_samples = 0
            if now >= deadline:
                with contextlib.suppress(BMCUError):
                    conn.stop_channel(channel)
                error_str = f"BMCU {self.name}: pull-back did not finish in {timeout:.0f}s"
                raise BMCUError(error_str)
            if now >= next_poll:
                with contextlib.suppress(BMCUError):
                    conn.send(MSG_GET_STATUS)
                next_poll = now + query_s
            reactor.pause(min(deadline, now + poll_s))

    def _wait_unload_buffer_ready(self, conn: BMCUConnection, channel: int,
                                  interrupt: Optional[Callable[[], bool]] = None) -> int:
        """
        Wait for the buffer to sit away from its stops (5..95 %) so the pull-back starts
        from a safe position, as BMCU-Klipper's _wait_unload_buffer_ready does.

        :param conn: the link
        :param channel: 0-based channel
        :param interrupt: polled each round; True stops the channel and ends the wait
        :return int: the buffer percentage seen
        :raises BMCUStoppedError: when interrupt() turned True
        :raises BMCUError: when it stays at a stop for UNLOAD_BUFFER_READY_S, or the link drops
        """
        reactor = self.afc.reactor
        deadline = reactor.monotonic() + UNLOAD_BUFFER_READY_S
        next_poll = 0.0
        while True:
            # The cancel check of BMCU-Klipper's _wait_unload_buffer_ready
            # (manager.py:8426-8439).
            if (interrupt is not None
                and interrupt()):
                with contextlib.suppress(BMCUError):
                    conn.stop_channel(channel)
                error_str = f"BMCU {self.name}: wait for the buffer stopped"
                raise BMCUStoppedError(error_str)
            if not conn.connected:
                error_str = f"BMCU {self.name}: link dropped before the pull-back"
                raise BMCUError(error_str)
            buffer_pct = conn.channel_buffer_pct(channel)
            if 5 < buffer_pct < 95:
                return buffer_pct
            now = reactor.monotonic()
            if now >= deadline:
                error_str = (f"BMCU {self.name}: buffer stayed at {buffer_pct}% before the "
                             "pull-back")
                raise BMCUError(error_str)
            if now >= next_poll:
                with contextlib.suppress(BMCUError):
                    conn.send(MSG_GET_STATUS)
                next_poll = now + 0.15
            reactor.pause(min(deadline, now + FEED_POLL_S))

    def _retract_distance(self, conn: BMCUConnection, channel: int, millimeters: float) -> None:
        """
        Pull a channel back a set distance by running the pull-back with a temporary
        length, then restore the configured length.

        :param conn: the link
        :param channel: 0-based channel
        :param millimeters: distance (clamped to the firmware's 10..2000)
        """
        distance = min(max(millimeters, 10.0), 2000.0)
        conn.runtime_sync(self._runtime_payload((channel, distance)))
        try:
            self._pull_back(conn, channel, self.unload_timeout)
        finally:
            with contextlib.suppress(BMCUError):
                conn.runtime_sync()

    def eject_lane(self, lane: AFCLane) -> None:
        """
        Pull a lane's filament back into the BMCU until its channel switch releases, so the
        spool can be taken out. Refused while the lane is in the toolhead. A parked swap
        method running on the lane's channel is stopped first, or the eject refused
        (_parked_swap_yield).

        :param lane: lane to eject
        """
        conn = self._connected()
        if conn is None:
            self.logger.error(f"BMCU {self.name}: not connected, cannot eject {lane.name}")
            return
        channel = self._channel(lane)
        if lane.tool_loaded:
            self.logger.error(f"BMCU {self.name}: {lane.name} is loaded in the toolhead, run "
                              "TOOL_UNLOAD first")
            return
        if not self._parked_swap_yield(channel, f"ejecting {lane.name}"):
            return
        with self._operation():
            try:
                if conn.channel_route(channel) != ROUTE_EMPTY:
                    conn.mark_unloaded(channel)
                if not conn.channel_present(channel):
                    self.logger.info(f"BMCU {self.name}: no filament in channel {channel + 1} "
                                     f"to eject for {lane.name}")
                else:
                    op_id = conn.start_channel_retract(channel)
                    result = conn.wait_for_op(op_id, self.unload_timeout)
                    if not result["ok"]:
                        self.logger.error(f"BMCU {self.name}: eject of {lane.name} stopped: "
                                          f"{result['reason']} after "
                                          f"{result['measured_mm']:.0f}mm")
            except BMCUError as e:
                self.logger.error(f"BMCU {self.name}: eject failed for {lane.name}: {e}")
        self._set_not_ready(lane)
        self._set_hub_state(lane)

    def lane_move(self, cur_lane: AFCLane, distance: float, speed_mode: Any) -> None:
        """
        Move a lane's filament with the BMCU instead of a stepper. A parked swap method
        running on the lane's channel is stopped first, or the move refused
        (_parked_swap_yield); a lane a parked swap left waiting at its head
        (_parked_swap_waiting) is not moved.

        :param cur_lane: the lane
        :param distance: signed distance in mm; positive feeds, negative pulls back
        :param speed_mode: AFC speed mode (unused; the BMCU runs its own speeds)
        """
        conn = self._connected()
        if conn is None:
            self.logger.error(f"BMCU {self.name}: not connected for lane_move")
            return
        channel = self._channel(cur_lane)
        if not self._parked_swap_yield(channel, f"moving {cur_lane.name}"):
            return
        if self._parked_swap_waiting(cur_lane):
            # It would move the filament the finish and the lane's own load then trust.
            self.logger.error(f"BMCU {self.name}: moving {cur_lane.name} refused. "
                              f"{self._parked_swap_prestaged_text(cur_lane)}")
            return
        with self._operation():
            try:
                if distance > 0:
                    result = self._feed_distance(conn, channel, distance)
                    if not result["ok"]:
                        self.logger.warning(f"BMCU {self.name}: {cur_lane.name} move stopped: "
                                            f"{result['reason']} after "
                                            f"{result['measured_mm']:.0f}mm")
                elif distance < 0:
                    self._retract_distance(conn, channel, abs(distance))
            except (BMCUError, ValueError) as e:
                self.logger.error(f"BMCU {self.name}: lane_move failed for {cur_lane.name}: {e}")

    def check_runout(self, cur_lane: AFCLane) -> bool:
        """
        The BMCU's channel switch reports a runout while printing.

        :param cur_lane: the lane (unused beyond context)
        :return bool: True when AFC reports a print in progress
        """
        try:
            return bool(self.afc.function.is_printing())
        except Exception:
            return False

    def on_filament_insert(self, lane: AFCLane) -> None:
        """
        Filament arrived at a channel: stage it at the hub when configured, then the base
        insert event.

        :param lane: the lane
        """
        try:
            self.prep_post_load(lane)
        except Exception as e:
            self.logger.error(f"BMCU {self.name}: prep_post_load error for {lane.name}: {e}")
        super().on_filament_insert(lane)

    def on_filament_remove(self, lane: AFCLane) -> None:
        """
        Filament left a channel: it is no longer at the hub.

        :param lane: the lane
        """
        self._set_not_ready(lane)
        self._set_hub_state(lane)

    def system_Test(self, cur_lane: AFCLane, delay: float, assignTcmd: bool,
                    enable_movement: bool) -> bool:
        """
        PREP for one lane: read the channel from the BMCU instead of switches, set the
        lane's prep/loaded/tooled state and LEDs, and report.

        :param cur_lane: lane being prepped
        :param delay: unused (kept for interface compatibility)
        :param assignTcmd: when True, assign the lane's tool (Tn) command
        :param enable_movement: unused (kept for interface compatibility)
        :return bool: True when the lane passed the prep checks
        """
        msg = ""
        succeeded = True
        self._read_unstaged()
        cur_lane.unsync_to_extruder(False)
        self._wait_first_connect()
        conn = self._connected()
        if conn is not None:
            channel = self._channel(cur_lane)
            try:
                conn.refresh()
            except BMCUError as e:
                self.logger.debug(f"BMCU {self.name}: status refresh failed during PREP: {e}")
            present = conn.channel_present(channel)
            cur_lane.prep_state = present
            if not present:
                self._set_not_ready(cur_lane)
                self._set_hub_state(cur_lane)
            elif not cur_lane.loaded_to_hub:
                # Filament in the channel is ready to load from where it is.
                self._set_ready(cur_lane, False)
            if not conn.channel_calibrated(channel):
                msg += ("<span class=warning--text>BUFFER NOT CALIBRATED, run "
                        f"AFC_BMCU_CALIBRATE_BUFFER UNIT={self.name} LANE={cur_lane.name}"
                        "</span> ")
        else:
            msg = "<span class=error--text>BMCU NOT CONNECTED</span>"
            succeeded = False

        if conn is not None:
            if not cur_lane.prep_state:
                if not cur_lane.raw_load_state:
                    self.lane_not_ready(cur_lane)
                    msg += "<span class=success--text>EMPTY READY FOR SPOOL</span>"
                else:
                    self.lane_fault(cur_lane)
                    msg += "<span class=error--text>CHECK FILAMENT Prep: False - Load: True</span>"
                    succeeded = False
            else:
                self.lane_loaded(cur_lane)
                msg += "<span class=success--text>LOCKED</span>"
                # The channel switch is the BMCU's load indicator, so LOADED is not gated on
                # raw_load_state (the virtual hub signal).
                cur_lane.status = AFCLaneState.LOADED
                msg += "<span class=success--text> AND LOADED</span>"
                self.lane_illuminate_spool(cur_lane)

                if (cur_lane.tool_loaded
                    and cur_lane.extruder_obj.lane_loaded == cur_lane.name):
                    self._set_ready(cur_lane, True)
                    self._set_hub_state(cur_lane)
                    cur_lane.sync_to_extruder()
                    msg += cur_lane.extruder_obj.prep_on_shuttle_check(cur_lane)
                    if self.afc.current == cur_lane.name:
                        self.afc.spool.set_active_spool(cur_lane.spool_id)
                        self.lane_tool_loaded(cur_lane)
                        cur_lane.status = AFCLaneState.TOOLED
                        self.printer.send_event("afc:tool_loaded", cur_lane)
                    else:
                        self.lane_tool_loaded_idle(cur_lane)
                    cur_lane.enable_buffer()
                    # The BMCU must follow the extruder again for a lane found in the tool.
                    try:
                        conn.set_motion(self._channel(cur_lane), MOTION_ON_USE)
                    except BMCUError as e:
                        self.logger.warning(f"BMCU {self.name}: could not resume following for "
                                            f"{cur_lane.name}: {e}")

        if assignTcmd:
            self.afc.function.TcmdAssign(cur_lane)
        cur_lane.send_lane_data()
        cur_lane.do_enable(False)
        self.logger.info(f"{cur_lane.name} tool cmd: {cur_lane.map_to_string():3} {msg}")
        cur_lane.set_afc_prep_done()
        return succeeded

    # Toolhead load and unload
    def unit_load_lane(self, cur_lane: AFCLane, cur_extruder: AFCExtruder) -> bool:
        """
        Full toolhead load for a BMCU lane (AFC.load_sequence's unit_load_lane hook). Feeds
        with the BMCU until the toolhead sensor triggers, sets the BMCU to follow the
        extruder, advances tool_stn to the nozzle and finalizes the lane state.

        :param cur_lane: lane to load
        :param cur_extruder: extruder the lane loads into
        :return bool: True on a verified load, False on failure
        """
        self._parked_swap_wait_ended(self._channel(cur_lane),
                                     f"the stock load of {cur_lane.name}")
        with self._operation():
            if not self._load_inner(cur_lane, cur_extruder):
                return False
        cur_lane.status = AFCLaneState.TOOL_LOADED
        self.afc.save_vars()
        return True

    def _has_toolhead_sensor(self, cur_lane: AFCLane) -> bool:
        """
        Whether the lane's extruder has a toolhead sensor (a pin or a buffer) to home on.

        :param cur_lane: the lane
        :return bool: False for pin_tool_start None or virtual
        """
        tool_start = cur_lane.extruder_obj.tool_start
        return (tool_start is not None
                and tool_start != "virtual")

    def _load_inner(self, cur_lane: AFCLane, cur_extruder: AFCExtruder) -> bool:
        """
        Load transport: BMCU feed to the toolhead sensor (or to contact without one), then
        follower on and tool_stn into the nozzle.

        :param cur_lane: lane to load
        :param cur_extruder: extruder the lane loads into
        :return bool: True once the filament is in the toolhead; False on any failure
            (reported through handle_lane_failure)
        """
        afc = self.afc
        conn = self._connected()
        if conn is None:
            afc.error.handle_lane_failure(cur_lane, f"BMCU not connected ({self.serial_port})",
                                          pause=afc.function.in_print())
            return False
        channel = self._channel(cur_lane)
        if not conn.channel_calibrated(channel):
            afc.error.handle_lane_failure(
                cur_lane, f"BMCU channel {channel + 1} buffer is not calibrated, run "
                f"AFC_BMCU_CALIBRATE_BUFFER UNIT={self.name} LANE={cur_lane.name} first",
                pause=afc.function.in_print())
            return False
        if not conn.channel_present(channel):
            afc.error.handle_lane_failure(cur_lane, f"no filament in BMCU channel {channel + 1}",
                                          pause=afc.function.in_print())
            return False
        # A head a parked lane swap fed and did not finish: another lane's feed is pulled
        # back first, this lane's own is the start of this load.
        if not self._parked_swap_clear_others(conn, cur_lane, cur_extruder, channel):
            return False
        record = self._parked_swap_prestaged.pop(channel, None)
        if record is not None:
            if self._parked_swap_at_head(cur_lane, cur_extruder, record):
                return self._load_follow(conn, cur_lane, cur_extruder, channel, record)
            if record["engaged"]:
                # The rest is fed as any load: the channel is taken back from the follower.
                with contextlib.suppress(BMCUError):
                    conn.mark_unloaded(channel)
        has_sensor = self._has_toolhead_sensor(cur_lane)
        # This refusal reads any sensor the head has, a U1 head's own included, so a lane
        # another load or a forgotten parked swap left at the head is never fed against.
        if (cur_extruder.has_toolhead_sensor
            and cur_lane.get_toolhead_pre_sensor_state()):
            message = (f"Toolhead sensor detects filament before the BMCU feed for "
                       f"{cur_lane.name}.\nFilament may be stuck from a previous load, clear "
                       "the toolhead before loading.\nTo resolve, manually retract filament "
                       f"from the toolhead or, if it is {cur_lane.name}'s, eject it with "
                       f"LANE_UNLOAD LANE={cur_lane.name}.\nA parked lane swap that fed a lane "
                       "to this toolhead before a restart also leaves this: pull that lane back "
                       "by hand or with LANE_MOVE LANE=<lane> DISTANCE=-<mm>, after retracting "
                       "the extruder if the swap had drawn the lane into its gears.")
            if afc.function.in_print():
                message += "\nOnce cleared, click resume to continue printing"
            afc.error.handle_lane_failure(cur_lane, message, pause=afc.function.in_print())
            return False
        if not self._require_exclusive_route(conn, cur_lane, cur_extruder, channel):
            return False

        hub = cur_lane.hub_obj
        bowden = float(getattr(hub, "afc_bowden_length", 0.0)) if hub is not None else 0.0
        budget = bowden if self._is_staged(cur_lane) else bowden + cur_lane.dist_hub
        budget += self.bowden_overshoot
        buffer_obj = cur_lane.buffer_obj
        if (buffer_obj is not None
            and hasattr(buffer_obj, "enable_advance_latch")):
            buffer_obj.enable_advance_latch()

        interrupt: Optional[Callable[[], bool]] = None
        if has_sensor:
            interrupt = cur_lane.get_toolhead_pre_sensor_state
        try:
            result = self._feed_to_contact(conn, channel, budget, interrupt)
        except (BMCUError, ValueError) as e:
            afc.error.handle_lane_failure(cur_lane, f"BMCU feed failed for {cur_lane.name}: {e}",
                                          pause=afc.function.in_print())
            return False

        fed = result["measured_mm"]
        if has_sensor:
            reached = bool(cur_lane.get_toolhead_pre_sensor_state())
            if not reached:
                if result["reason"] == "contact":
                    message = (f"BMCU feed for {cur_lane.name} met resistance after {fed:.0f}mm "
                               "before reaching the toolhead sensor, check the filament path "
                               "between the BMCU and the toolhead")
                elif result["reason"] == "distance_limit":
                    message = (f"Filament did not reach the toolhead sensor after {fed:.0f}mm "
                               f"for {cur_lane.name}, check the filament path and the hub's "
                               "afc_bowden_length")
                else:
                    message = (f"BMCU feed for {cur_lane.name} stopped: {result['reason']} "
                               f"after {fed:.0f}mm")
                afc.error.handle_lane_failure(cur_lane, message, pause=afc.function.in_print())
                return False
        elif not result["ok"]:
            message = (f"BMCU feed for {cur_lane.name} stopped: {result['reason']} after "
                       f"{fed:.0f}mm without meeting the extruder")
            afc.error.handle_lane_failure(cur_lane, message, pause=afc.function.in_print())
            return False
        self._log_delta(f"BMCU load: fed {fed:.0f}mm to the toolhead")
        return self._load_follow(conn, cur_lane, cur_extruder, channel)

    def _load_follow(self, conn: BMCUConnection, cur_lane: AFCLane, cur_extruder: AFCExtruder,
                     channel: int, prestage: Optional[Dict[str, Any]] = None) -> bool:
        """
        The end of a load, with the filament at the toolhead: mark the channel loaded, set
        the BMCU following the extruder and advance tool_stn into the nozzle. A lane a
        parked swap engaged and drew into the gears is not engaged a second time while the
        BMCU still follows it, and advances tool_stn less what the gears already took.

        :param conn: the link
        :param cur_lane: lane being loaded
        :param cur_extruder: extruder the lane loads into
        :param channel: the lane's channel
        :param prestage: the lane's parked swap prestage record, None for a plain load
        :return bool: True once the filament is in the toolhead; False on failure (reported
            through handle_lane_failure)
        """
        afc = self.afc
        self._set_ready(cur_lane, True)
        gripped = 0.0
        following = False
        if prestage is not None:
            gripped = prestage["gripped_mm"]
            following = self._parked_swap_still_followed(conn, channel, prestage)
        if not following:
            try:
                conn.mark_loaded(channel)
                conn.set_motion(channel, MOTION_ON_USE)
            except BMCUError as e:
                afc.error.handle_lane_failure(cur_lane, f"BMCU could not start following the "
                                              f"extruder for {cur_lane.name}: {e}",
                                              pause=afc.function.in_print())
                return False

        tool_stn = max((cur_extruder.tool_stn or 0) - gripped, 0)
        if gripped > 0:
            self.logger.info(f"BMCU load: {cur_lane.name} is already {gripped:.0f}mm into the "
                             "gears from a parked lane swap, advancing that much less")
        if tool_stn > 0:
            self.logger.info(f"BMCU load: advancing tool_stn {tool_stn:.0f}mm to nozzle for "
                             f"{cur_lane.name}")
            cur_lane.activate_toolhead_extruder()
            afc.move_e_pos(tool_stn, cur_extruder.tool_load_speed, "tool stn")
            self._log_delta("BMCU load: tool_stn to nozzle")
        self._set_hub_state(cur_lane, True)
        self._log_delta("BMCU load transport complete")
        return True

    def _require_exclusive_route(self, conn: BMCUConnection, cur_lane: AFCLane,
                                 cur_extruder: AFCExtruder, channel: int) -> bool:
        """
        Refuse a load while another channel's route to the same head reads LOADED, as
        BMCU-Klipper's _require_exclusive_endpoint_route does with
        _loaded_devices_for_endpoint (manager.py:7563-7572, 7601-7611): the lanes of this
        unit that feed the same extruder, the channel being loaded left out, ROUTE_LOADED
        only, read from the last status. Their filament may still fill the shared tube, and
        a feed meeting it would read as contact. Nothing is sent to the BMCU.

        :param conn: the link
        :param cur_lane: lane about to load
        :param cur_extruder: extruder it loads into
        :param channel: its channel
        :return bool: True when no other route to the head reads LOADED; False on a refusal
            (reported through handle_lane_failure)
        """
        occupied: List[Tuple[AFCLane, int]] = []
        for other in self.lanes.values():
            other_channel = self._slot_map.get(other.name)
            if (other_channel is None
                or other_channel == channel
                or other.extruder_obj is not cur_extruder):
                continue
            if conn.channel_route(other_channel) == ROUTE_LOADED:
                occupied.append((other, other_channel))
        if not occupied:
            return True
        afc = self.afc
        summary = ", ".join(f"{other.name} (BMCU channel {other_channel + 1} reads LOADED)"
                            for other, other_channel in occupied)
        message = (f"{cur_extruder.name} is already occupied by {summary}; unload that route "
                   f"before loading another lane.\nIts filament may still be in the tube from "
                   "a parked lane swap or an unload whose pull-back did not end.")
        for other, _other_channel in occupied:
            message += (f"\nTo resolve, load {other.name} with its own tool change (it feeds "
                        f"from where it is), or eject it with LANE_UNLOAD LANE={other.name}.")
        if afc.function.in_print():
            message += "\nOnce cleared, click resume to continue printing"
        afc.error.handle_lane_failure(cur_lane, message, pause=afc.function.in_print())
        return False

    def unit_unload_lane(self, cur_lane: AFCLane, cur_extruder: AFCExtruder) -> bool:
        """
        Full toolhead unload for a BMCU lane (AFC.unload_sequence's unit_unload_lane hook).
        Runs the shared toolhead phase (quick pull, buffer, sync, cut or tip form) with the
        BMCU already easing its buffer, retracts the filament out of the extruder, checks the
        toolhead sensor reads clear, hands the rest to the BMCU's pull-back, then finalizes
        the lane state.

        :param cur_lane: lane to unload
        :param cur_extruder: extruder the lane is synced to on entry
        :return bool: True on success, False on failure
        """
        afc = self.afc
        self._parked_swap_wait_ended(self._channel(cur_lane),
                                     f"the stock unload of {cur_lane.name}")
        cur_lane.status = AFCLaneState.TOOL_UNLOADING
        with self._operation():
            afc.move_e_pos(-2, cur_extruder.tool_unload_speed, "Quick Pull", wait_tool=False)
            cur_lane.disable_buffer()
            cur_lane.sync_to_extruder()
            cur_lane.select_lane()
            if not self._unload_inner(cur_lane, cur_extruder):
                return False
        if afc.post_unload_macro is not None:
            self.gcode.run_script_from_command(afc.post_unload_macro)
        cur_lane.set_tool_unloaded(normal_toolchange=True)
        cur_lane.status = AFCLaneState.NONE
        afc.save_vars()
        return True

    def _unload_length(self, cur_lane: AFCLane) -> float:
        """
        How far the BMCU pulls back on an unload: the hub's afc_unload_bowden_length (falling
        back to afc_bowden_length), which leaves the tip behind the hub so another lane can
        pass. A lane without a hub uses unload_retract. The firmware stops sooner when the
        filament clears the channel switch, and caps one pull-back at 2000 mm.

        :param cur_lane: the lane being unloaded
        :return float: the pull-back length in mm, 10..2000
        """
        hub = cur_lane.hub_obj
        length = self.unload_retract
        if hub is not None:
            length = float(getattr(hub, "afc_unload_bowden_length",
                                   getattr(hub, "afc_bowden_length", self.unload_retract)))
        if length > 2000.0:
            self.logger.warning(f"BMCU {self.name}: unload length {length:.0f}mm for "
                                f"{cur_lane.name} is longer than the BMCU's 2000mm pull-back, "
                                "pulling back 2000mm")
            return 2000.0
        return max(length, 10.0)

    def _unload_inner(self, cur_lane: AFCLane, cur_extruder: AFCExtruder) -> bool:
        """
        Unload transport, from the tip form to the filament pulled back behind the hub. The
        pull-back length is set on the BMCU for this unload only (BMCU-Klipper's temporary
        retract override) and restored afterwards.

        :param cur_lane: lane to unload
        :param cur_extruder: extruder the lane is synced to
        :return bool: True once the filament is back behind the hub; False on failure
            (reported through handle_lane_failure)
        """
        afc = self.afc
        conn = self._connected()
        if conn is None:
            afc.error.handle_lane_failure(cur_lane, f"BMCU not connected ({self.serial_port})",
                                          pause=afc.function.in_print())
            return False
        channel = self._channel(cur_lane)
        # An unload ends whatever a parked swap had left of this lane at the head.
        self._parked_swap_prestaged.pop(channel, None)
        tail_present = conn.channel_present(channel)
        if not tail_present:
            self.logger.warning(f"BMCU {self.name}: channel {channel + 1} reports no filament at "
                                f"its switch, the tail of {cur_lane.name} has passed the BMCU "
                                "(runout). The pull-back cannot be verified; check the "
                                "filament path by hand afterwards.")
        retract_mm = self._unload_length(cur_lane)
        try:
            return self._unload_steps(conn, cur_lane, cur_extruder, channel, tail_present,
                                      retract_mm)
        finally:
            with contextlib.suppress(BMCUError):
                conn.runtime_sync()

    def _unload_steps(self, conn: BMCUConnection, cur_lane: AFCLane, cur_extruder: AFCExtruder,
                      channel: int, tail_present: bool, retract_mm: float) -> bool:
        """
        The unload's moves, in BMCU-Klipper's order: pull-back length, gentle pre-unload
        retract while the tip is formed, extruder retract, toolhead sensor check, buffer
        check, pull-back, then the filament checked back at the channel switch.

        :param conn: the link
        :param cur_lane: lane to unload
        :param cur_extruder: extruder the lane is synced to
        :param channel: the lane's channel
        :param tail_present: whether the channel switch saw filament when the unload began
        :param retract_mm: pull-back length
        :return bool: True on success; False on failure (reported through handle_lane_failure)
        """
        afc = self.afc
        try:
            conn.runtime_sync(self._runtime_payload((channel, retract_mm)))
            # Ease the buffer toward its pre-unload target while the tip is formed, so the
            # extruder's retract is not fighting the follower.
            conn.set_motion(channel, MOTION_BEFORE_PULL_BACK)
        except BMCUError as e:
            afc.error.handle_lane_failure(cur_lane, f"BMCU could not prepare the unload for "
                                          f"{cur_lane.name}: {e}", pause=afc.function.in_print())
            return False
        afc.reactor.pause(afc.reactor.monotonic() + 0.2)
        afc.do_tool_cut_tip_form(cur_lane, cur_extruder)

        cur_lane.unsync_to_extruder()
        if cur_extruder.tool_stn_unload > 0:
            self._log_delta("BMCU unload: retracting tool_stn_unload")
            afc.move_e_pos(cur_extruder.tool_stn_unload * -1, cur_extruder.tool_unload_speed,
                           "BMCU STN unload", wait_tool=True)
            afc.function.log_toolhead_pos("BMCU STN unload after ")

        if not self._clear_toolhead_sensor(cur_lane, cur_extruder):
            return False

        try:
            self._wait_unload_buffer_ready(conn, channel)
            pulled = self._pull_back(conn, channel, self.unload_timeout)
        except BMCUError as e:
            afc.error.handle_lane_failure(cur_lane, f"BMCU pull-back failed for "
                                          f"{cur_lane.name}: {e}", pause=afc.function.in_print())
            return False
        self._log_delta(f"BMCU unload: pulled back {pulled['encoder_mm']:.0f}mm")

        try:
            conn.refresh()
        except BMCUError as e:
            self.logger.debug(f"BMCU {self.name}: status refresh after the pull-back failed: {e}")
        if (tail_present
            and not conn.channel_present(channel)):
            afc.error.handle_lane_failure(
                cur_lane, f"filament of {cur_lane.name} did not return to BMCU channel "
                f"{channel + 1} after a {pulled['encoder_mm']:.0f}mm pull-back, check whether "
                "it is stuck in the tube or has left the BMCU", pause=afc.function.in_print())
            return False
        try:
            conn.mark_unloaded(channel)
        except BMCUError as e:
            self.logger.warning(f"BMCU {self.name}: could not mark channel {channel + 1} "
                                f"unloaded: {e}")

        # The tip is back behind the hub and the lane can be loaded again.
        self._set_ready(cur_lane, False)
        self._set_hub_state(cur_lane, False)
        self.lane_tool_unloaded(cur_lane)
        return True

    def _clear_toolhead_sensor(self, cur_lane: AFCLane, cur_extruder: AFCExtruder) -> bool:
        """
        After the extruder's retract the toolhead sensor must read clear; filament still
        detected there is a failed unload. A few extra short retracts are tried first.

        :param cur_lane: lane being unloaded
        :param cur_extruder: its extruder
        :return bool: True when the sensor reads clear or there is no sensor
        """
        if not self._has_toolhead_sensor(cur_lane):
            return True
        tries = 0
        attempts = cur_lane.tool_max_unload_attempts or 0
        while cur_lane.get_toolhead_pre_sensor_state():
            if tries >= attempts:
                afc = self.afc
                message = (f"filament of {cur_lane.name} is still detected at the toolhead sensor "
                           f"after retracting tool_stn_unload ({cur_extruder.tool_stn_unload:.0f}"
                           f"mm) and {tries} extra moves, the unload failed. Check the "
                           "toolhead for a jam before resuming.")
                afc.error.handle_lane_failure(cur_lane, message, pause=afc.function.in_print())
                return False
            tries += 1
            self.logger.info(f"BMCU unload: toolhead sensor still triggered for {cur_lane.name}, "
                             f"extra retract {tries}/{attempts}")
            self.afc.move_e_pos(cur_lane.short_move_dis * -1, cur_extruder.tool_unload_speed,
                                "BMCU STN unload retry", wait_tool=True)
        return True

    # Parked lane swap: the unit methods AFC_parked_swap looks up by name. They run with
    # the lane's head docked and another head printing, so they report with (ok, reason)
    # and never pause the print, run gcode, move the toolhead or write AFC's lane state.
    def _parked_swap_hold(self, channel: int) -> None:
        """
        Hold the status-driven lane sync for a parked swap on a channel. Asking again for a
        channel that already holds it changes nothing.

        :param channel: 0-based channel
        """
        if channel not in self._parked_swap_held:
            self._parked_swap_held.add(channel)
            self._hold_status_sync()

    def _parked_swap_release(self, channel: int) -> None:
        """
        Give back a channel's parked swap hold, if it has one.

        :param channel: 0-based channel
        """
        if channel in self._parked_swap_held:
            self._parked_swap_held.discard(channel)
            self._release_status_sync()

    def _parked_swap_wait_ended(self, channel: int, cause: str) -> bool:
        """
        Before a stock load or unload or a hand move of the channel: a parked swap method
        still running on the channel is told to stop and waited for, so its stop and its
        restore of the pull-back length cannot land inside the other operation. The wait
        is bounded like BMCU-Klipper's channel stop (manager.py:8997-8998, 10 s).

        :param channel: 0-based channel
        :param cause: what stops it, for the method's stop reason
        :return bool: True when nothing runs on the channel any more; False when the method
            did not end in time
        """
        if channel not in self._parked_swap_running:
            return True
        self._parked_swap_aborted.add(channel)
        self._parked_swap_stop_cause[channel] = cause
        reactor = self.afc.reactor
        deadline = reactor.monotonic() + PARKED_SWAP_STOP_WAIT_S
        while channel in self._parked_swap_running:
            if reactor.monotonic() >= deadline:
                self.logger.error(f"BMCU {self.name}: the parked swap on channel {channel + 1} "
                                  f"did not stop in {PARKED_SWAP_STOP_WAIT_S:.0f}s")
                return False
            reactor.pause(reactor.monotonic() + FEED_POLL_S)
        return True

    def _parked_swap_yield(self, channel: int, action: str) -> bool:
        """
        Before a move of a channel through lane_move or eject_lane (LANE_MOVE, LANE_UNLOAD,
        and the parked swap's own release moves): a parked swap method running on it is
        stopped and waited for, as the stock load and unload do (unit_load_lane,
        unit_unload_lane). A channel the swap only holds, with none of its methods running,
        is not refused here: the release's own buffer retract on a ramming head comes
        through lane_move then, and its pull-back length is kept by _runtime_payload. Hand
        commands in that window are refused by the parked swap module for the whole job.

        :param channel: 0-based channel
        :param action: what the move does, for the log
        :return bool: True when the move may run; False when it is refused (logged)
        """
        if channel not in self._parked_swap_running:
            return True
        self.logger.info(f"BMCU {self.name}: {action} stops the parked swap running on "
                         f"channel {channel + 1} and waits for it to end")
        if self._parked_swap_wait_ended(channel, action):
            return True
        self.logger.error(f"BMCU {self.name}: {action} refused, the parked swap on channel "
                          f"{channel + 1} did not end")
        return False

    def _parked_swap_cleanup(self, conn: Optional[BMCUConnection], channel: int) -> None:
        """
        Undo what the pull-back's preparation left: restore the configured pull-back length
        when it was changed (as _unload_inner does), release the channel's hold, and set the
        lane's virtual hub signal from AFC's state again, as each status frame does
        (_sync_channel_states). The frames that came during the hold were skipped, and the
        BMCU sends the next one only on a change or every 30 s at rest
        (bmcu_protocol.cpp:1766-1803), so AFC's own load would read a stale signal until
        then.

        :param conn: the link, None when it is down
        :param channel: 0-based channel
        """
        prepared = channel in self._parked_swap_tail
        self._parked_swap_tail.pop(channel, None)
        self._parked_swap_lengths.pop(channel, None)
        # Also with the link down: the connection sends this payload when it reconnects.
        if self._conn is not None:
            self._conn.runtime_payload = self._runtime_payload()
        if (prepared
            and conn is not None):
            with contextlib.suppress(BMCUError):
                conn.runtime_sync()
        self._parked_swap_release(channel)
        for lane in self.lanes.values():
            if self._slot_map.get(lane.name) == channel:
                self._set_hub_state(lane)

    def _parked_swap_stop_channel(self, conn: BMCUConnection, channel: int) -> None:
        """
        Stop one channel after a parked swap failure, and every channel when that one does
        not come to rest, as BMCU-Klipper's _stop_channel_motion does (manager.py:8990-9042).
        The print is never paused here.

        :param conn: the link
        :param channel: 0-based channel
        """
        try:
            conn.stop_channel(channel)
        except BMCUError as e:
            self.logger.error(f"BMCU {self.name}: could not stop channel {channel + 1} ({e}), "
                              "stopping every channel")
            with contextlib.suppress(BMCUError):
                conn.stop_all()

    def _parked_swap_stop_check(self, channel: int,
                                should_stop: Callable[[], bool]) -> Callable[[], bool]:
        """
        The stop test a parked swap method polls: the caller's own, or a stop this unit was
        told about (parked_swap_abort, AFC_BMCU_STOP) while the method waited.

        :param channel: 0-based channel
        :param should_stop: the caller's stop test
        :return Callable: the combined test
        """
        def stop() -> bool:
            """
            :return bool: True when the unit or the caller asked for a stop
            """
            if channel in self._parked_swap_aborted:
                return True
            return bool(should_stop())
        return stop

    def _parked_swap_stopped(self, conn: BMCUConnection, channel: int) -> Tuple[bool, str]:
        """
        End a parked swap method that was asked to stop: the channel is stopped first.

        :param conn: the link
        :param channel: 0-based channel
        :return tuple: (False, the stop reason)
        """
        self._parked_swap_stop_channel(conn, channel)
        return False, self._parked_swap_stop_reason(channel)

    def _parked_swap_stop_reason(self, channel: int) -> str:
        """
        The reason a stopped parked swap method returns: "stopped", naming what stopped it
        when that was not the swap's own stop test (a hand move, a stock load or unload,
        AFC_BMCU_STOP).

        :param channel: 0-based channel
        :return str: the reason
        """
        cause = self._parked_swap_stop_cause.get(channel)
        if cause:
            return f"stopped by {cause}"
        return "stopped"

    def _parked_swap_clear_stop(self, channel: int) -> None:
        """
        Forget that a channel's parked swap method was told to stop, and why.

        :param channel: 0-based channel
        """
        self._parked_swap_aborted.discard(channel)
        self._parked_swap_stop_cause.pop(channel, None)

    def _parked_swap_prepare(self, conn: BMCUConnection, cur_lane: AFCLane, channel: int,
                             pause: bool = True) -> Tuple[bool, str]:
        """
        Put a channel in its state before the tip is formed: the sync held, the pull-back
        length of this unload set on the BMCU, the buffer easing toward its pre-unload
        target, and 0.2 s for that to start.

        :param conn: the link
        :param cur_lane: lane about to be unloaded
        :param channel: the lane's channel
        :param pause: wait the 0.2 s here; False when the caller's first move starts no
            earlier than that anyway
        :return tuple: (True, "") or (False, reason)
        """
        self._parked_swap_hold(channel)
        # From _unload_inner (the tail check and the length) and _unload_steps (the
        # temporary length, BEFORE_PULL_BACK and the 0.2 s), which follow BMCU-Klipper's
        # _start_delegated_u1_pullback_locked (manager.py:12966-12976).
        tail_present = conn.channel_present(channel)
        if not tail_present:
            self.logger.warning(f"BMCU {self.name}: channel {channel + 1} reports no filament at "
                                f"its switch, the tail of {cur_lane.name} has passed the BMCU "
                                "(runout). The pull-back cannot be verified; check the "
                                "filament path by hand afterwards.")
        retract_mm = self._unload_length(cur_lane)
        self._parked_swap_tail[channel] = tail_present
        self._parked_swap_lengths[channel] = retract_mm
        # Every later restore (runtime_sync() with no payload) keeps this length too.
        conn.runtime_payload = self._runtime_payload()
        try:
            conn.runtime_sync(self._runtime_payload((channel, retract_mm)))
            conn.set_motion(channel, MOTION_BEFORE_PULL_BACK)
        except BMCUError as e:
            return False, f"BMCU could not prepare the unload for {cur_lane.name}: {e}"
        if pause:
            reactor = self.afc.reactor
            reactor.pause(reactor.monotonic() + 0.2)
        return True, ""

    def parked_swap_pre_tip(self, cur_lane: AFCLane,
                            cur_extruder: AFCExtruder) -> Tuple[bool, str]:
        """
        Parked swap, foreground, before the tip is formed: set the pull-back length for this
        unload, start easing the buffer (BEFORE_PULL_BACK) and hold the status-driven lane
        sync. The hold lasts until parked_swap_pull_back ends or parked_swap_abort runs.

        :param cur_lane: lane about to be unloaded
        :param cur_extruder: extruder the lane is loaded in
        :return tuple: (True, "") or (False, reason)
        """
        return self._parked_swap_pre_tip_steps(cur_lane, True)

    def parked_swap_pre_tip_docked(self, cur_lane: AFCLane,
                                   cur_extruder: AFCExtruder) -> Tuple[bool, str]:
        """
        Parked swap, foreground, before a tip formed on the docked head: as
        parked_swap_pre_tip without its 0.2 s pause, since the module's first move (the
        retract riding on the move to the dock) starts no earlier than the toolhead's lead
        after it. The module then forms the tip and retracts tool_stn_unload on the docked
        head while the channel is in BEFORE_PULL_BACK, as the foreground tip and retract of
        _unload_steps run: the firmware follows the buffer and counts what it retracted
        toward the pull-back length (Motion_control.cpp:2803-2821, 2771-2795), so
        parked_swap_pull_back starts from it as from a foreground tip.

        :param cur_lane: lane about to be unloaded
        :param cur_extruder: extruder the lane is loaded in
        :return tuple: (True, "") or (False, reason)
        """
        return self._parked_swap_pre_tip_steps(cur_lane, False)

    def _parked_swap_pre_tip_steps(self, cur_lane: AFCLane, pause: bool) -> Tuple[bool, str]:
        """
        The pre-tip of both parked_swap_pre_tip methods, undone again when it fails.

        :param cur_lane: lane about to be unloaded
        :param pause: wait the 0.2 s for the buffer to start easing
        :return tuple: (True, "") or (False, reason)
        """
        conn = self._connected()
        if conn is None:
            return False, f"BMCU not connected ({self.serial_port})"
        channel = self._channel(cur_lane)
        self._parked_swap_clear_stop(channel)
        # An unload ends whatever a parked swap had left of this lane at the head.
        self._parked_swap_prestaged.pop(channel, None)
        ok, reason = self._parked_swap_prepare(conn, cur_lane, channel, pause)
        if not ok:
            self._parked_swap_cleanup(conn, channel)
        return ok, reason

    def parked_swap_pull_back(self, cur_lane: AFCLane, cur_extruder: AFCExtruder,
                              should_stop: Callable[[], bool]) -> Tuple[bool, str]:
        """
        Parked swap, background: pull a lane back to its park point with its head docked.
        The tip is formed and the filament is out of the gears when this starts. The
        pull-back length is restored and the sync hold released on every way out.

        :param cur_lane: lane to pull back
        :param cur_extruder: extruder the lane was loaded in
        :param should_stop: polled between steps and inside the waits; True stops the channel
        :return tuple: (True, "") or (False, reason); the reason is "stopped" after a stop
        """
        channel = self._channel(cur_lane)
        conn = self._connected()
        if conn is None:
            self._parked_swap_clear_stop(channel)
            self._parked_swap_cleanup(None, channel)
            return False, f"BMCU not connected ({self.serial_port})"
        self._parked_swap_hold(channel)
        self._parked_swap_running.add(channel)
        stop = self._parked_swap_stop_check(channel, should_stop)
        try:
            return self._parked_swap_pull_back_steps(conn, cur_lane, cur_extruder, channel,
                                                     stop)
        finally:
            self._parked_swap_running.discard(channel)
            self._parked_swap_clear_stop(channel)
            self._parked_swap_cleanup(conn, channel)

    def _parked_swap_pull_back_steps(self, conn: BMCUConnection, cur_lane: AFCLane,
                                     cur_extruder: AFCExtruder, channel: int,
                                     stop: Callable[[], bool]) -> Tuple[bool, str]:
        """
        The docked pull-back's steps: _unload_steps from its buffer check on, in the order
        of BMCU-Klipper's background worker.

        :param conn: the link
        :param cur_lane: lane to pull back
        :param cur_extruder: extruder the lane was loaded in
        :param channel: the lane's channel
        :param stop: the combined stop test
        :return tuple: (True, "") or (False, reason)
        """
        name = cur_lane.name
        # Cancel before start (manager.py:12932-12933).
        if stop():
            return self._parked_swap_stopped(conn, channel)
        if channel not in self._parked_swap_tail:
            # parked_swap_pre_tip did not run: prepare here, as the reference does when
            # before_pullback_started is not set (manager.py:12966-12982).
            ok, reason = self._parked_swap_prepare(conn, cur_lane, channel)
            if not ok:
                self._parked_swap_stop_channel(conn, channel)
                return False, reason
            if stop():
                return self._parked_swap_stopped(conn, channel)
        tail_present = self._parked_swap_tail.get(channel, True)
        # _unload_steps' buffer check and pull-back (AFC_BMCU.py, _unload_steps), with the
        # refresh and the cancel checks of manager.py:12983-13003 and the U1 pull-back
        # wait of manager.py:13240-13248.
        try:
            conn.refresh()
            self._wait_unload_buffer_ready(conn, channel, stop)
            if stop():
                return self._parked_swap_stopped(conn, channel)
            pulled = self._pull_back(conn, channel, self.unload_timeout, stop, True)
        except BMCUStoppedError:
            return False, self._parked_swap_stop_reason(channel)
        except BMCUError as e:
            self._parked_swap_stop_channel(conn, channel)
            return False, f"BMCU pull-back failed for {name}: {e}"
        # Cancel before commit (manager.py:13258-13264).
        if stop():
            return self._parked_swap_stopped(conn, channel)
        try:
            conn.refresh()
            # _unload_steps: the filament must be back at the channel switch.
            if (tail_present
                and not conn.channel_present(channel)):
                return False, (f"filament of {name} did not return to BMCU channel "
                               f"{channel + 1} after a {pulled['encoder_mm']:.0f}mm pull-back, "
                               "check whether it is stuck in the tube or has left the BMCU")
            # The head's sensor must read clear after the pull-back, as BMCU-Klipper's
            # reconcile_entry_sensor_empty_after_pullback requires (manager.py:13304-13328,
            # endpoints.py:2089-2122).
            if (cur_extruder.has_toolhead_sensor
                and cur_lane.get_toolhead_pre_sensor_state()):
                return False, (f"filament of {name} is still detected at the toolhead sensor "
                               f"after a {pulled['encoder_mm']:.0f}mm pull-back")
            # Cancel before the EMPTY commit, then the commit and its check
            # (manager.py:13334-13346, 10342-10347).
            if stop():
                return self._parked_swap_stopped(conn, channel)
            conn.mark_unloaded(channel)
            conn.refresh()
        except BMCUError as e:
            self._parked_swap_stop_channel(conn, channel)
            return False, f"BMCU could not confirm the pull-back of {name}: {e}"
        if conn.channel_route(channel) != ROUTE_EMPTY:
            return False, (f"BMCU did not mark channel {channel + 1} empty after the pull-back "
                           f"of {name}")
        self._set_ready(cur_lane, False)
        self._set_hub_state(cur_lane, False)
        self.logger.info(f"BMCU parked swap: pulled {name} back {pulled['encoder_mm']:.0f}mm")
        return True, ""

    def parked_swap_feed(self, cur_lane: AFCLane, cur_extruder: AFCExtruder,
                         should_stop: Callable[[], bool]) -> Tuple[bool, str]:
        """
        Parked swap: feed a lane to its head's sensor with the BMCU alone, the head docked
        (background) or in front of its dock (foreground). The head's extruder is not
        turned. The channel is left as BMCU-Klipper leaves a prestaged one: route EMPTY,
        motor idle, the filament waiting at the head, and the prestage remembered for
        parked_swap_engage. The sync hold is released on every way out.

        :param cur_lane: lane to feed
        :param cur_extruder: extruder the lane feeds
        :param should_stop: polled between steps and inside the feed; True stops the channel
        :return tuple: (True, "") or (False, reason); the reason is "stopped" after a stop
        """
        conn = self._connected()
        if conn is None:
            return False, f"BMCU not connected ({self.serial_port})"
        channel = self._channel(cur_lane)
        self._parked_swap_hold(channel)
        self._parked_swap_running.add(channel)
        stop = self._parked_swap_stop_check(channel, should_stop)
        try:
            return self._parked_swap_feed_steps(conn, cur_lane, cur_extruder, channel, stop)
        finally:
            self._parked_swap_running.discard(channel)
            self._parked_swap_clear_stop(channel)
            self._parked_swap_release(channel)

    def _parked_swap_budget(self, cur_lane: AFCLane) -> float:
        """
        The longest a feed to the head may run, as _load_inner works it out.

        :param cur_lane: lane to feed
        :return float: mm
        """
        hub = cur_lane.hub_obj
        bowden = float(getattr(hub, "afc_bowden_length", 0.0)) if hub is not None else 0.0
        budget = bowden if self._is_staged(cur_lane) else bowden + cur_lane.dist_hub
        return budget + self.bowden_overshoot

    def _parked_swap_feed_op(self, conn: BMCUConnection, channel: int, millimeters: float,
                             contact_pct: int, interrupt: Callable[[], bool]) -> Dict[str, Any]:
        """
        _feed_to_contact with the contact threshold given by the caller.

        :param conn: the link
        :param channel: 0-based channel
        :param millimeters: distance limit (clamped to the firmware's 5..5000)
        :param contact_pct: buffer percentage that ends the feed
        :param interrupt: see BMCUConnection.wait_for_op
        :return dict: the operation result
        """
        distance = min(max(millimeters, 5.0), 5000.0)
        op_id = conn.start_feed(MSG_FEED_TO_CONTACT, channel, distance, contact_pct,
                                int(self.feed_timeout * 1000.0))
        return conn.wait_for_op(op_id, self.feed_timeout + 5.0, interrupt)

    def _parked_swap_feed_steps(self, conn: BMCUConnection, cur_lane: AFCLane,
                                cur_extruder: AFCExtruder, channel: int,
                                stop: Callable[[], bool]) -> Tuple[bool, str]:
        """
        The docked feed's steps: _load_inner up to the end of its feed, ended as
        BMCU-Klipper's _prestage_u1_to_entry_locked ends a prestage.

        :param conn: the link
        :param cur_lane: lane to feed
        :param cur_extruder: extruder the lane feeds
        :param channel: the lane's channel
        :param stop: the combined stop test
        :return tuple: (True, "") or (False, reason)
        """
        name = cur_lane.name
        # Cancel before motion (manager.py:9947-9948).
        if stop():
            return self._parked_swap_stopped(conn, channel)
        # _load_inner's checks before the feed.
        if not conn.channel_calibrated(channel):
            return False, (f"BMCU channel {channel + 1} buffer is not calibrated, run "
                           f"AFC_BMCU_CALIBRATE_BUFFER UNIT={self.name} LANE={name} first")
        if not conn.channel_present(channel):
            return False, f"no filament in BMCU channel {channel + 1}"
        # The route must be EMPTY before a background feed (manager.py:9960-9963).
        if conn.channel_route(channel) != ROUTE_EMPTY:
            return False, f"BMCU channel {channel + 1} is not empty before the feed of {name}"
        has_sensor = bool(cur_extruder.has_toolhead_sensor)
        if (has_sensor
            and cur_lane.get_toolhead_pre_sensor_state()):
            return False, f"Toolhead sensor detects filament before the BMCU feed for {name}"

        # _load_inner's distance budget and buffer latch.
        budget = self._parked_swap_budget(cur_lane)
        buffer_obj = cur_lane.buffer_obj
        if (buffer_obj is not None
            and hasattr(buffer_obj, "enable_advance_latch")):
            buffer_obj.enable_advance_latch()
        # A parked head with a sensor is fed with a gentler contact threshold
        # (manager.py:10015-10021).
        parked = False
        contact_pct = self.load_contact_pct
        if (has_sensor
            and not cur_extruder.on_shuttle()):
            parked = True
            contact_pct = max(PARKED_CONTACT_MIN_PCT, min(contact_pct, PARKED_CONTACT_PCT))

        stop_seen: List[bool] = []

        def interrupt() -> bool:
            """
            :return bool: True to end the feed: a stop, or the head's sensor triggered
            """
            if stop():
                stop_seen.append(True)
                return True
            if has_sensor:
                return bool(cur_lane.get_toolhead_pre_sensor_state())
            return False
        try:
            result = self._parked_swap_feed_op(conn, channel, budget, contact_pct, interrupt)
        except (BMCUError, ValueError) as e:
            self._parked_swap_stop_channel(conn, channel)
            return False, f"BMCU feed failed for {name}: {e}"
        # Cancel before commit (manager.py:10062-10073).
        if (stop_seen
            or stop()):
            return self._parked_swap_stopped(conn, channel)

        fed = result["measured_mm"]
        # The firmware ends a feed whose channel ran empty with no_filament; the reference
        # leaves the runout to that result.
        if result["reason"] == "no_filament":
            return False, self._parked_swap_runout(cur_lane, channel, fed)
        at_entry = True
        if has_sensor:
            at_entry = bool(cur_lane.get_toolhead_pre_sensor_state())
            # Contact at the gentle threshold before the sensor is a partial prestage the
            # pick completes (manager.py:8367-8372, 10094-10105); anything else fails as in
            # _load_inner.
            partial = (parked
                       and result["ok"]
                       and result["reason"] == "contact")
            if (not at_entry
                and not partial):
                if result["reason"] == "contact":
                    return False, (f"BMCU feed for {name} met resistance after {fed:.0f}mm "
                                   "before reaching the toolhead sensor, check the filament "
                                   "path between the BMCU and the toolhead")
                if result["reason"] == "distance_limit":
                    return False, (f"Filament did not reach the toolhead sensor after "
                                   f"{fed:.0f}mm for {name}, check the filament path and the "
                                   "hub's afc_bowden_length")
                return False, f"BMCU feed for {name} stopped: {result['reason']} after {fed:.0f}mm"
        elif not result["ok"]:
            return False, (f"BMCU feed for {name} stopped: {result['reason']} after {fed:.0f}mm "
                           "without meeting the extruder")

        # The prestaged channel rests idle (manager.py:8379-8380).
        try:
            conn.set_motion(channel, MOTION_IDLE)
            status = conn.refresh()
        except BMCUError as e:
            self._parked_swap_stop_channel(conn, channel)
            return False, f"BMCU could not rest channel {channel + 1} after the feed of {name}: {e}"
        if not status["present"][channel]:
            return False, self._parked_swap_runout(cur_lane, channel, fed)
        if not at_entry:
            reason = self._parked_swap_partial_refusal(status, channel, fed, budget)
            if reason:
                self._parked_swap_stop_channel(conn, channel)
                return False, (f"BMCU feed for {name} met resistance after {fed:.0f}mm and "
                               f"cannot be left for the pick: {reason}")
        # The prestage record (manager.py:10116-10132). The route stays EMPTY.
        self._set_ready(cur_lane, True)
        self._parked_swap_prestaged[channel] = {
            "lane": name, "extruder": cur_extruder.name, "at_entry": at_entry,
            "distance_mm": max(0.0, fed), "buffer_pct": conn.channel_buffer_pct(channel),
            "engaged": False, "gripped_mm": 0.0}
        if at_entry:
            self.logger.info(f"BMCU parked swap: fed {name} {fed:.0f}mm to the toolhead")
        else:
            # manager.py:10142-10148
            self.logger.info(f"BMCU parked swap: {name} met resistance after {fed:.0f}mm at "
                             f"{conn.channel_buffer_pct(channel)}% buffer, the pick finishes "
                             "the feed to the toolhead sensor")
        return True, ""

    def _parked_swap_runout(self, cur_lane: AFCLane, channel: int, fed: float) -> str:
        """
        The failure text of a feed whose channel ran out of filament.

        :param cur_lane: lane being fed
        :param channel: the lane's channel
        :param fed: mm the feed measured
        :return str: the reason
        """
        return (f"runout: BMCU channel {channel + 1} ran out of filament after {fed:.0f}mm "
                f"while feeding {cur_lane.name}")

    def _parked_swap_partial_refusal(self, status: Dict[str, Any], channel: int, fed: float,
                                     budget: float) -> str:
        """
        Whether a feed that met resistance before the head's sensor may be left as a
        partial prestage: BMCU-Klipper's boundary checks (manager.py:8381-8401,
        10100-10105).

        :param status: the status read after the channel was set idle
        :param channel: 0-based channel
        :param fed: mm the feed measured
        :param budget: the feed's distance limit
        :return str: why it may not, empty when it may
        """
        bit = 1 << channel
        present = bool(status["present"][channel])
        connected = bool(status["connected_mask"] & bit)
        encoder_ok = bool(status["encoder_io_mask"] & bit)
        motion = status["motion"][channel]
        route = status["route_state"][channel]
        buffer_pct = status["buffer_pct"][channel]
        if (present
            and connected
            and encoder_ok
            and motion == MOTION_IDLE
            and route in (ROUTE_EMPTY, ROUTE_UNCERTAIN)
            and 2 < buffer_pct < 100
            and math.isfinite(fed)
            and 0.0 <= fed <= budget + 5.0):
            return ""
        return (f"present={int(present)} connected={int(connected)} encoder={int(encoder_ok)} "
                f"motion={motion} buffer={buffer_pct} route={route} fed={fed:.0f}mm")

    def parked_swap_engage(self, cur_lane: AFCLane,
                           cur_extruder: AFCExtruder) -> Tuple[bool, str]:
        """
        Parked swap: finish a partial prestage to the head's sensor, then mark the channel
        loaded and set the BMCU following the extruder. Called at the finish, after the head
        is picked and before the lane is synced and tool_stn is moved, or earlier from the
        background job so the head's gears can draw the filament in. It runs no gcode,
        touches no toolhead, no LED and none of AFC's single-operation state. A second call
        for a lane already engaged does nothing. Refused for a lane that parked_swap_feed
        did not prestage. The prestage record is kept, marked engaged, until the lane is
        loaded by a stock load, unloaded or removed. A failed engage keeps it too, not
        engaged: nothing moved the filament back, so a stock load continues from it or
        pulls it back.

        :param cur_lane: the prestaged lane
        :param cur_extruder: extruder the lane feeds
        :return tuple: (True, "") or (False, reason)
        """
        channel = self._channel(cur_lane)
        record = self._parked_swap_prestaged.get(channel)
        if record is None:
            return False, f"{cur_lane.name} was not fed to the toolhead by a parked swap"
        if record["engaged"]:
            # Engaged once already, by the background job: at the finish only the hub's
            # signal can still change.
            self._parked_swap_hub_after_engage(cur_lane, cur_extruder)
            return True, ""
        conn = self._connected()
        if conn is None:
            return False, f"BMCU not connected ({self.serial_port})"
        self._parked_swap_hold(channel)
        self._parked_swap_running.add(channel)
        ok = False
        try:
            ok, reason = self._parked_swap_engage_steps(conn, cur_lane, cur_extruder, channel,
                                                        record)
            return ok, reason
        finally:
            # A failed engage moved nothing back: the filament may still be at the head, so
            # the record stays, not engaged, for the stock load to continue from or clear.
            record["engaged"] = ok
            self._parked_swap_running.discard(channel)
            self._parked_swap_clear_stop(channel)
            self._parked_swap_release(channel)

    def parked_swap_gripped(self, cur_lane: AFCLane, cur_extruder: AFCExtruder,
                            fed_mm: float) -> None:
        """
        Parked swap: the head's extruder has drawn an engaged, prestaged lane into its gears.
        The length is kept on the lane's prestage record, so a stock load of the lane moves
        that much less and a stock load of another lane backs it out first. The lane is
        still not loaded.

        :param cur_lane: the engaged lane
        :param cur_extruder: extruder whose gears hold it
        :param fed_mm: mm the extruder turned, also when the move was cut short
        """
        record = self._parked_swap_prestaged.get(self._channel(cur_lane))
        if (record is None
            or not record["engaged"]):
            self.logger.warning(f"BMCU {self.name}: {cur_lane.name} is not engaged by a parked "
                                f"swap, {fed_mm:.0f}mm into the gears of {cur_extruder.name} "
                                "is not recorded")
            return
        record["gripped_mm"] = max(0.0, fed_mm)

    def _parked_swap_engage_steps(self, conn: BMCUConnection, cur_lane: AFCLane,
                                  cur_extruder: AFCExtruder, channel: int,
                                  record: Dict[str, Any]) -> Tuple[bool, str]:
        """
        The engage's steps, from BMCU-Klipper's load of a prestaged channel on a selected
        head (manager.py:12181-12360) and _load_inner's follower hand-over.

        :param conn: the link
        :param cur_lane: the prestaged lane
        :param cur_extruder: extruder the lane feeds
        :param channel: the lane's channel
        :param record: the prestage record parked_swap_feed left
        :return tuple: (True, "") or (False, reason)
        """
        name = cur_lane.name
        # The sensor read at the pick decides whether the prestage is at the head
        # (manager.py:12184-12189).
        has_sensor = bool(cur_extruder.has_toolhead_sensor)
        at_entry = bool(record["at_entry"])
        if has_sensor:
            at_entry = bool(cur_lane.get_toolhead_pre_sensor_state())
        if not at_entry:
            reason = self._parked_swap_finish_partial(conn, cur_lane, channel, record)
            if reason:
                return False, reason
        # _load_inner's follower hand-over (AFC_BMCU.py, _load_inner; the reference ends
        # its load with ON_USE and the LOADED route, manager.py:12692-12697).
        try:
            conn.mark_loaded(channel)
            conn.set_motion(channel, MOTION_ON_USE)
        except BMCUError as e:
            self._parked_swap_stop_channel(conn, channel)
            return False, f"BMCU could not start following the extruder for {name}: {e}"
        self._set_ready(cur_lane, True)
        self._parked_swap_hub_after_engage(cur_lane, cur_extruder)
        self.logger.info(f"BMCU parked swap: {name} engaged, the BMCU follows the extruder")
        return True, ""

    def _parked_swap_hub_after_engage(self, cur_lane: AFCLane, cur_extruder: AFCExtruder) -> None:
        """
        The virtual hub's signal after an engage. It follows the lane being loaded in a
        head, not the engage: with the head picked up (the finish) the lane is being
        loaded, as _load_follow sets it; with the head docked (the background job) AFC
        still has the head empty, so the signal keeps what a prestaged lane reads
        (tool_loaded, False). A raised signal there would make AFC's own load refuse every
        lane of the hub (AFC.py:1764-1770, AFC_hub.py:159-167). The head is told picked by
        on_shuttle(), as the docked feed and the prestage clear tell it.

        :param cur_lane: the engaged lane
        :param cur_extruder: extruder it feeds
        """
        if cur_extruder.on_shuttle():
            self._set_hub_state(cur_lane, True)
        else:
            self._set_hub_state(cur_lane)

    def _parked_swap_finish_partial(self, conn: BMCUConnection, cur_lane: AFCLane, channel: int,
                                    record: Dict[str, Any]) -> str:
        """
        Finish a partial prestage with the head picked: the channel idle, then a feed over
        the remaining distance to the head's sensor (manager.py:12201-12214, 12277-12360).

        :param conn: the link
        :param cur_lane: the prestaged lane
        :param channel: the lane's channel
        :param record: the prestage record
        :return str: why it failed, empty when the filament is at the head's sensor
        """
        name = cur_lane.name
        # No caller's stop test in the foreground: only a stop this unit was told about.
        stop = self._parked_swap_stop_check(channel, bool)
        # manager.py:12202-12214
        max_route = self._parked_swap_budget(cur_lane)
        remaining = max(PRESTAGE_REMAINING_MIN_MM, max_route - record["distance_mm"])
        maximum_mm = min(max_route, max(PRESTAGE_FINAL_SEARCH_MM, remaining))
        self.logger.info(f"BMCU parked swap: continuing the partial feed of {name}, already "
                         f"{record['distance_mm']:.0f}mm, searching {maximum_mm:.0f}mm more")
        stop_seen: List[bool] = []

        def interrupt() -> bool:
            """
            :return bool: True to end the feed: a stop, or the head's sensor triggered
            """
            if stop():
                stop_seen.append(True)
                return True
            return bool(cur_lane.get_toolhead_pre_sensor_state())
        try:
            # manager.py:12279-12285
            conn.set_motion(channel, MOTION_IDLE)
            conn.refresh()
            if conn.channel_motion(channel) != MOTION_IDLE:
                return f"BMCU channel {channel + 1} is not idle before finishing the feed of {name}"
            result = self._parked_swap_feed_op(conn, channel, maximum_mm, self.load_contact_pct,
                                               interrupt)
        except (BMCUError, ValueError) as e:
            self._parked_swap_stop_channel(conn, channel)
            return f"BMCU feed failed for {name}: {e}"
        if stop_seen:
            self._parked_swap_stop_channel(conn, channel)
            return self._parked_swap_stop_reason(channel)
        if result["reason"] == "no_filament":
            return self._parked_swap_runout(cur_lane, channel, result["measured_mm"])
        # manager.py:12349-12360
        if not cur_lane.get_toolhead_pre_sensor_state():
            self._parked_swap_stop_channel(conn, channel)
            return (f"BMCU feed for {name} stopped: {result['reason']} after "
                    f"{result['measured_mm']:.0f}mm more without reaching the toolhead sensor")
        return ""

    def parked_swap_holds(self, cur_lane: AFCLane) -> bool:
        """
        Whether this unit still holds a parked swap record for the lane (its prestage, and
        its grip if any), so that a stock load of the lane would continue from it. Read
        only: nothing is sent and nothing changes.

        The record is written at the end of a good parked_swap_feed and is gone, so this
        reads False, after:

        - AFC_BMCU_STOP, which forgets every record (cmd_AFC_BMCU_STOP), unless the link was
          down and the command did nothing;
        - a Klipper restart: the records are not saved;
        - a stock load of the lane (_load_inner takes the record);
        - a stock unload of the lane (_unload_inner) or a new parked swap release of it
          (_parked_swap_pre_tip_steps);
        - the lane's filament removed, its eject, or no filament in its channel at PREP
          (_set_not_ready);
        - a stock load of another lane of that head that pulled it back
          (_parked_swap_clear_prestage).

        parked_swap_abort and a failed parked_swap_engage keep the record: the filament may
        still be at the head.

        :param cur_lane: the lane
        :return bool: True while the record stands
        """
        channel = self._slot_map.get(cur_lane.name)
        if channel is None:
            return False
        record = self._parked_swap_prestaged.get(channel)
        return (record is not None
                and record["lane"] == cur_lane.name)

    def parked_swap_clear_advice(self, cur_lane: AFCLane) -> str:
        """
        How to clear a lane a parked swap left part way, for the module's failure text
        ("To clear it, <advice>."). On a BMCU the eject marks the channel empty; AFC_RESET
        is not offered for a lane whose virtual hub reads clear and refuses it
        (AFC_functions.py:2496, 2567-2570), and LANE_MOVE leaves the route LOADED. The
        lane's own tool change is offered too only when _load_inner would not stop at its
        toolhead sensor test: when this unit still holds the lane's prestage (it continues
        from it), or when the head's sensor does not see filament.

        :param cur_lane: the lane left part way
        :return str: the advice, starting in lower case and without a final period
        """
        eject = f"eject it with LANE_UNLOAD LANE={cur_lane.name}"
        if (not self.parked_swap_holds(cur_lane)
            and cur_lane.extruder_obj.has_toolhead_sensor
            and cur_lane.get_toolhead_pre_sensor_state()):
            # The eject pulls the filament out of the channel's switch (eject_lane), so the
            # lane is ready again only once its spool is loaded again.
            return f"{eject} and load its spool again"
        return (f"{eject}, or load it again with its own tool change, which feeds it from where "
                "it is")

    def parked_swap_time_budget(self) -> float:
        """
        The longest this unit's docked pull-back and feed can take while still healthy,
        for the caller's own time budget. Built as BMCU-Klipper's
        _u1_background_wait_timeout is (manager.py:9897-9915): the buffer wait, the
        pull-back's and the feed's own timeouts, and a margin for the commands around them.

        :return float: seconds
        """
        return (UNLOAD_BUFFER_READY_S + self.unload_timeout + self.feed_timeout + 5.0
                + PARKED_SWAP_MARGIN_S)

    def parked_swap_abort(self, cur_lane: AFCLane) -> None:
        """
        Parked swap: stop this lane's channel and undo what parked_swap_pre_tip left (the
        temporary pull-back length, the sync hold). A method still running on the lane is
        only told to stop and undoes its own work as it ends. Safe at any time, twice and
        with the link down. A lane this unit holds nothing for is left as
        it is, so a lane that is loaded and followed keeps its follower.

        A completed prestage is kept, filament and record: the channel idle with its route
        EMPTY, the filament in the tube up to the head, so a stock load of that lane can
        continue from it and a stock load of another lane can pull it back. Only a method
        still running on the lane is only told to stop. A lane already engaged is left as it
        is too: the channel LOADED and following, the filament as far into the gears as the
        record says, AFC still showing the head empty. The same two stock loads cope with
        that: the lane's own continues without a second engage and moves tool_stn less the
        gripped length, another lane's backs it out of the gears first.

        :param cur_lane: the lane
        """
        channel = self._channel(cur_lane)
        if channel in self._parked_swap_running:
            # The method waiting on this channel ends itself with "stopped": its own way
            # out stops the channel, restores the length and gives the hold back, once. A
            # prestage it was finishing stays: the filament may be at the head.
            self._parked_swap_aborted.add(channel)
            return
        self._parked_swap_clear_stop(channel)
        if (channel not in self._parked_swap_held
            and channel not in self._parked_swap_tail):
            return
        conn = self._connected()
        if conn is not None:
            self._parked_swap_stop_channel(conn, channel)
        self._parked_swap_cleanup(conn, channel)

    # Stock loads on a head a parked swap prestaged
    def _parked_swap_clear_prestage(self, conn: BMCUConnection, channel: int) -> str:
        """
        Pull a prestaged lane back out of the head's tube so another lane can load, as
        BMCU-Klipper's _clear_prestage_locked does (manager.py:13534-13552): pull back,
        the head's sensor must read clear, mark the channel unloaded, the route must read
        EMPTY. The pull-back runs over the lane's unload length.

        :param conn: the link
        :param channel: the prestaged channel
        :return str: why it failed, empty when the prestage is cleared and forgotten
        """
        record = self._parked_swap_prestaged[channel]
        lane = self.lanes.get(record["lane"])
        if lane is None:
            del self._parked_swap_prestaged[channel]
            return f"lane {record['lane']} is no longer on unit {self.name}"
        extruder = lane.extruder_obj
        gripped = record["gripped_mm"]
        back_out = self._parked_swap_back_out_mm(lane, record)
        if (back_out > 0
            and not extruder.on_shuttle()):
            if gripped > 0:
                return (f"it is {gripped:.0f}mm into the gears of {extruder.name} and that head "
                        "is not picked up")
            return (f"the BMCU took it up at {extruder.name}, so it may be in the gears, and "
                    "that head is not picked up")
        try:
            conn.runtime_sync(self._runtime_payload((channel, self._unload_length(lane))))
            try:
                if back_out > 0:
                    self._parked_swap_back_out(conn, lane, channel, record, back_out)
                self._pull_back(conn, channel, self.unload_timeout, None, True)
            finally:
                with contextlib.suppress(BMCUError):
                    conn.runtime_sync()
            if (lane.extruder_obj.has_toolhead_sensor
                and lane.get_toolhead_pre_sensor_state()):
                return "the toolhead sensor still detects filament after the pull-back"
            conn.mark_unloaded(channel)
            conn.refresh()
        except BMCUError as e:
            self._parked_swap_stop_channel(conn, channel)
            return str(e)
        if conn.channel_route(channel) != ROUTE_EMPTY:
            return f"BMCU did not mark channel {channel + 1} empty"
        del self._parked_swap_prestaged[channel]
        self._set_ready(lane, False)
        self._set_hub_state(lane, False)
        self.logger.info(f"BMCU {self.name}: pulled back {lane.name}, which a parked swap had "
                         "fed to the toolhead")
        return ""

    def _parked_swap_back_out_mm(self, lane: AFCLane, record: Dict[str, Any]) -> float:
        """
        How far a prestaged lane must be backed out of the gears before it is pulled back.
        Nothing for a lane the BMCU never took up. A lane it took up (engaged) may have been
        turned by the head's extruder since, by the stage 3 grip (gripped_mm) and, once the
        head was picked, by AFC up to the nozzle: the finish's tool_stn move, as
        load_sequence's (AFC.py:1999-2001). The unit cannot tell a pick for the load in
        progress from an earlier one, so an engaged lane is backed out by the longer of the
        gripped length and the unit's own unload retract from the nozzle (tool_stn_unload,
        _unload_steps), plus one short_move_dis, the step _clear_toolhead_sensor adds when an
        unload has not left the gears. Past the gears the extruder turns free, as at the end
        of any unload's retract.

        :param lane: the prestaged lane
        :param record: its prestage record
        :return float: mm to reverse the extruder, 0 for none
        """
        gripped = float(record["gripped_mm"])
        if (not record["engaged"]
            and gripped <= 0):
            return 0.0
        unload = float(lane.extruder_obj.tool_stn_unload)
        return max(gripped, unload) + float(lane.short_move_dis)

    def _parked_swap_back_out(self, conn: BMCUConnection, lane: AFCLane, channel: int,
                              record: Dict[str, Any], distance: float) -> None:
        """
        Back a lane a parked swap left at the head out of the gears, in the foreground with
        the head picked up: the steps the unit's own unload uses to leave the gears
        (_unload_steps: the buffer eased with BEFORE_PULL_BACK, 0.2 s, the extruder
        retract, the buffer check).

        :param conn: the link
        :param lane: the lane
        :param channel: its channel
        :param record: its prestage record
        :param distance: mm to reverse, from _parked_swap_back_out_mm
        :raises BMCUError: when the BMCU refuses or its buffer does not come off its stops
        """
        afc = self.afc
        extruder = lane.extruder_obj
        conn.set_motion(channel, MOTION_BEFORE_PULL_BACK)
        afc.reactor.pause(afc.reactor.monotonic() + 0.2)
        self.logger.info(f"BMCU {self.name}: backing {lane.name} {distance:.0f}mm out of the "
                         f"gears of {extruder.name}, where a parked swap had left it")
        lane.activate_toolhead_extruder()
        afc.move_e_pos(distance * -1, extruder.tool_unload_speed, "BMCU parked swap back out",
                       wait_tool=True)
        record["gripped_mm"] = 0.0
        self._wait_unload_buffer_ready(conn, channel)

    def _parked_swap_still_followed(self, conn: BMCUConnection, channel: int,
                                    record: Dict[str, Any]) -> bool:
        """
        Whether a lane parked_swap_engage engaged is still marked loaded and followed, so a
        load need not engage it again. A stop or a reconnect in between ends that.

        :param conn: the link
        :param channel: the lane's channel
        :param record: its prestage record
        :return bool: True when the channel reads LOADED and ON_USE in a fresh status
        """
        if not record["engaged"]:
            return False
        try:
            conn.refresh()
        except BMCUError:
            return False
        return (conn.channel_route(channel) == ROUTE_LOADED
                and conn.channel_motion(channel) == MOTION_ON_USE)

    def _parked_swap_clear_others(self, conn: BMCUConnection, cur_lane: AFCLane,
                                  cur_extruder: AFCExtruder, channel: int) -> bool:
        """
        Before a stock load: clear every prestage another lane of this unit holds at the
        same head. A prestage that cannot be cleared fails the load.

        :param conn: the link
        :param cur_lane: lane about to load
        :param cur_extruder: extruder it loads into
        :param channel: its channel
        :return bool: True when the head is free of other prestages; False on failure
            (reported through handle_lane_failure)
        """
        for other, record in list(self._parked_swap_prestaged.items()):
            if (other == channel
                or record["extruder"] != cur_extruder.name):
                continue
            reason = self._parked_swap_clear_prestage(conn, other)
            if reason:
                afc = self.afc
                message = (f"{record['lane']} was fed to the toolhead of {cur_extruder.name} by "
                           f"a parked lane swap and could not be pulled back before loading "
                           f"{cur_lane.name}: {reason}.\nTo resolve, pull {record['lane']} back "
                           f"by hand or with LANE_MOVE LANE={record['lane']} DISTANCE=-<mm>, "
                           "after retracting the extruder if the lane is in its gears, then "
                           f"run AFC_BMCU_STOP UNIT={self.name} to forget the parked swap's "
                           "feed.")
                afc.error.handle_lane_failure(cur_lane, message, pause=afc.function.in_print())
                return False
        return True

    def _parked_swap_at_head(self, cur_lane: AFCLane, cur_extruder: AFCExtruder,
                             record: Dict[str, Any]) -> bool:
        """
        A stock load of a lane this unit prestaged: whether its filament is at the head, so
        the load can skip its feed. The head's sensor decides, and without one the record,
        where filament drawn into the gears counts as at the head. A lane the record has in
        the gears whose sensor reads clear has been taken out since: it is fed as any load.

        :param cur_lane: lane about to load
        :param cur_extruder: extruder it loads into
        :param record: the lane's prestage record
        :return bool: True when the prestaged filament is at the head
        """
        gripped = record["gripped_mm"]
        if cur_extruder.has_toolhead_sensor:
            at_head = bool(cur_lane.get_toolhead_pre_sensor_state())
            if (gripped > 0
                and not at_head):
                self.logger.info(f"BMCU load: a parked lane swap drew {cur_lane.name} "
                                 f"{gripped:.0f}mm into the gears, but the toolhead sensor reads "
                                 "clear, so it was taken out since: feeding it as any load")
                return False
        else:
            at_head = (bool(record["at_entry"])
                       or gripped > 0)
        if at_head:
            self.logger.info(f"BMCU load: {cur_lane.name} was already fed to the toolhead by a "
                             "parked lane swap, continuing from there")
        else:
            self.logger.info(f"BMCU load: {cur_lane.name} was fed part of the way by a parked "
                             "lane swap, feeding the rest")
        return at_head

    # Calibration
    def _parked_swap_calibration_refusal(self, lanes: List[AFCLane]) -> str:
        """
        Why a calibration must not run on these lanes' channels: a lane a parked swap left
        waiting at its head (_parked_swap_waiting). Both calibrations move the channel's
        filament (the buffer calibration on every channel of its mask, the bowden one feeds
        and pulls back), and the finish or the lane's own load would then trust a prestage
        that is no longer where the record has it. The BMCU does not refuse it, since the
        waiting channel is idle with its route EMPTY; it does refuse the buffer calibration
        of an engaged one, whose route reads LOADED (bmcu_protocol.cpp:1333-1341).

        :param lanes: the lanes the calibration would move
        :return str: the refusal, empty when no lane is waiting
        """
        held = [lane for lane in lanes if self._parked_swap_waiting(lane)]
        if not held:
            return ""
        texts = [self._parked_swap_prestaged_text(lane) for lane in held]
        return f"BMCU {self.name}: calibration refused. " + " ".join(texts)

    def _parked_swap_waiting(self, lane: AFCLane) -> bool:
        """
        Whether a parked swap left the lane prestaged and waiting at its head: its record
        stands (parked_swap_holds), the BMCU has not taken it up yet (not engaged) and AFC
        does not have it loaded. An engaged lane is the finish's or a stock load's to move
        (the finish's buffer check on a ramming head moves it through lane_move), and a
        loaded one is any loaded lane. A gripped lane is always engaged
        (parked_swap_gripped), so a waiting one is never in the gears.

        :param lane: the lane
        :return bool: True while it waits
        """
        if not self.parked_swap_holds(lane):
            return False
        record = self._parked_swap_prestaged[self._slot_map[lane.name]]
        return (not record["engaged"]
                and not lane.tool_loaded)

    def _parked_swap_prestaged_text(self, lane: AFCLane) -> str:
        """
        What to do with a lane a parked swap left waiting at its head before a command may
        move it: finish the swap, or the advice of parked_swap_clear_advice.

        :param lane: a lane _parked_swap_waiting is True for
        :return str: the text, sentences with their final periods
        """
        return (f"{lane.name} is prestaged and waiting at its head for a parked swap. Finish "
                "it with CHANGE_TOOL_PARKED_FINISH first, or "
                f"{self.parked_swap_clear_advice(lane)}.")

    def calibration_lane_message(self) -> str:
        """
        What UNIT_LANE_CALIBRATION does on a BMCU.

        :return str: the message
        """
        return ("BMCU lanes have no hub switch to measure dist_hub against, so lane calibration "
                "runs the BMCU's buffer sensor calibration for the selected lanes instead. "
                "Set dist_hub by hand to the BMCU-to-hub tube length.")

    def calibrate_lane(self, cur_lane: AFCLane, tol: float) -> Tuple[bool, str, float]:
        """
        Run the BMCU's buffer sensor calibration for a lane's channel. Refused while a
        parked swap's prestage of the lane stands (_parked_swap_calibration_refusal).

        :param cur_lane: lane to calibrate
        :param tol: tolerance (unused)
        :return tuple: (success, message, 0)
        """
        conn = self._connected()
        if conn is None:
            return False, "BMCU not connected", 0
        refusal = self._parked_swap_calibration_refusal([cur_lane])
        if refusal:
            return False, refusal, 0
        channel = self._channel(cur_lane)
        with self._operation():
            try:
                op_id = conn.start_auto_calibration(1 << channel)
                result = conn.wait_for_op(op_id, 120.0)
            except BMCUError as e:
                return False, f"BMCU buffer calibration failed for {cur_lane.name}: {e}", 0
        if not result["ok"]:
            return (False, f"BMCU buffer calibration for {cur_lane.name} stopped: "
                    f"{result['reason']}", 0)
        with contextlib.suppress(BMCUError):
            conn.refresh()
        return True, f"BMCU buffer calibrated for {cur_lane.name} (channel {channel + 1})", 0

    def calibrate_bowden(self, cur_lane: AFCLane, dis: float,
                         tol: float) -> Tuple[bool, str, float]:
        """
        Measure afc_bowden_length (hub to toolhead sensor) by feeding until the toolhead
        sensor triggers, then pull the filament back and save the length to the config.
        Refused while a parked swap's prestage of the lane stands
        (_parked_swap_calibration_refusal).

        :param cur_lane: lane to calibrate
        :param dis: step size (unused; the BMCU feeds in one move)
        :param tol: tolerance (unused)
        :return tuple: (success, message, measured_distance)
        """
        conn = self._connected()
        if conn is None:
            return False, "BMCU not connected", 0
        refusal = self._parked_swap_calibration_refusal([cur_lane])
        if refusal:
            return False, refusal, 0
        cur_hub = cur_lane.hub_obj
        if cur_hub is None:
            return False, "Lane has no hub configured", 0
        if not self._has_toolhead_sensor(cur_lane):
            return False, "Bowden calibration needs a toolhead sensor (pin_tool_start)", 0
        channel = self._channel(cur_lane)
        with self._operation():
            return self._calibrate_bowden_inner(conn, cur_lane, cur_hub, channel)

    def _calibrate_bowden_inner(self, conn: BMCUConnection, cur_lane: AFCLane, cur_hub: Any,
                                channel: int) -> Tuple[bool, str, float]:
        """
        calibrate_bowden's body.

        :param conn: the link
        :param cur_lane: lane to calibrate
        :param cur_hub: hub the measured length is saved to
        :param channel: the lane's channel
        :return tuple: (success, message, measured_distance)
        """
        cur_lane.extruder_obj.clear_stale_sensor_state(cur_lane)
        if cur_lane.get_toolhead_pre_sensor_state():
            return False, "Toolhead sensor already triggered, unload first", 0
        if not conn.channel_present(channel):
            return False, f"No filament in BMCU channel {channel + 1}", 0
        old_bowden = getattr(cur_hub, "afc_bowden_length", 0)
        max_distance = 5000.0
        self.logger.raw(f"Calibrating afc_bowden_length for {cur_lane.name} (up to "
                        f"{max_distance:.0f}mm)")
        try:
            result = self._feed_to_contact(conn, channel, max_distance,
                                           cur_lane.get_toolhead_pre_sensor_state)
        except (BMCUError, ValueError) as e:
            return False, f"BMCU feed failed: {e}", 0
        measured = float(result["measured_mm"])
        triggered = bool(cur_lane.get_toolhead_pre_sensor_state())

        retract = measured + 5.0
        self.logger.info(f"BMCU calibrate: pulling back {retract:.0f}mm")
        try:
            self._retract_distance(conn, channel, retract)
        except BMCUError as e:
            self.logger.error(f"BMCU calibrate: pull-back failed: {e}")
        cur_lane.extruder_obj.clear_stale_sensor_state(cur_lane)
        self.afc.reactor.pause(self.afc.reactor.monotonic() + 2.0)

        if not triggered:
            return (False, f"Toolhead sensor did not trigger after {measured:.0f}mm "
                    f"({result['reason']}). Check filament path and sensor wiring.", measured)

        # The feed started at the channel switch, dist_hub short of the hub, unless the lane
        # was staged at the hub.
        distance = measured
        if (not self._is_staged(cur_lane)
            and cur_lane.dist_hub > 0):
            self.logger.info(f"BMCU calibrate: filament started in the BMCU, taking dist_hub="
                             f"{cur_lane.dist_hub:.0f}mm off the measured {measured:.1f}mm")
            distance = max(measured - cur_lane.dist_hub, 0.0)
        self._set_ready(cur_lane, False)
        self._set_hub_state(cur_lane)
        bowden_dist = round(distance, 2)
        unload_distance = bowden_dist + 100
        cal_msg = f"\n afc_bowden_length: New: {bowden_dist} Old: {old_bowden}"
        cur_hub.afc_bowden_length = bowden_dist
        cur_hub.afc_unload_bowden_length = unload_distance
        self.afc.function.ConfigRewrite(cur_hub.fullname, "afc_bowden_length", bowden_dist,
                                        cal_msg)
        self.afc.function.ConfigRewrite(cur_hub.fullname, "afc_unload_bowden_length",
                                        unload_distance,
                                        f"\n afc_unload_bowden_length: {unload_distance}")
        return (True, f"afc_bowden_length calibration: {bowden_dist}mm (was {old_bowden}mm)",
                bowden_dist)

    # Status
    def get_status(self, eventtime: Optional[float] = None) -> Dict[str, Any]:
        """
        Extend the base unit status with the BMCU's live state for Moonraker clients.

        Adds bmcu_connected, bmcu_firmware, bmcu_uid, bmcu_session, bmcu_error_flags and
        bmcu_channels: per channel the lane, present flag, route, motion, buffer_pct and
        calibrated flag.

        :param eventtime: reactor event time (unused; Klipper status interface)
        :return dict: the status dict
        """
        response: Dict[str, Any] = super().get_status(eventtime)
        lanes_by_channel = {channel: name for name, channel in self._slot_map.items()}
        conn = self._conn
        channels = []
        if conn is None:
            response.update({"bmcu_connected": False, "bmcu_firmware": "", "bmcu_uid": "",
                             "bmcu_session": 0, "bmcu_error_flags": 0})
            for channel in range(CHANNELS):
                channels.append({"index": channel, "lane": lanes_by_channel.get(channel),
                                 "present": False, "route": "EMPTY", "motion": "idle",
                                 "buffer_pct": 0, "calibrated": False})
        else:
            response.update({"bmcu_connected": conn.connected,
                             "bmcu_firmware": conn.hello.get("firmware", ""),
                             "bmcu_uid": conn.hello.get("uid", ""),
                             "bmcu_session": conn.status.get("session_id", 0),
                             "bmcu_error_flags": conn.status.get("error_flags", 0)})
            for channel in range(CHANNELS):
                channels.append({"index": channel, "lane": lanes_by_channel.get(channel),
                                 "present": conn.channel_present(channel),
                                 "route": ROUTE_NAMES.get(conn.channel_route(channel), "EMPTY"),
                                 "motion": MOTION_NAMES.get(conn.channel_motion(channel), "idle"),
                                 "buffer_pct": conn.channel_buffer_pct(channel),
                                 "calibrated": conn.channel_calibrated(channel)})
        response["bmcu_channels"] = channels
        return response

    # Gcode commands
    cmd_AFC_BMCU_STATUS_help = "Show the BMCU's link state and each channel's live status"
    def cmd_AFC_BMCU_STATUS(self, gcmd: GCodeCommand) -> None:
        """
        Query and display the BMCU's status: firmware and session, then per channel the
        lane, filament present, route, motion and buffer position.

        Usage
        -----
        `AFC_BMCU_STATUS UNIT=<unit>`

        Example
        -----
        ```
        AFC_BMCU_STATUS UNIT=BMCU_1
        ```
        """
        conn = self._connected()
        if conn is None:
            gcmd.respond_info(f"BMCU {self.name} not connected ({self.serial_port})")
            return
        try:
            conn.refresh()
        except BMCUError as e:
            gcmd.respond_info(f"BMCU {self.name}: status refresh failed: {e}")
            return
        lanes_by_channel = {channel: name for name, channel in self._slot_map.items()}
        lines = [f"BMCU {self.name}: firmware {conn.hello.get('firmware')}, session "
                 f"{conn.status.get('session_id')}, error flags "
                 f"0x{int(conn.status.get('error_flags', 0)):04X}"]
        for channel in range(CHANNELS):
            lane = lanes_by_channel.get(channel, "-")
            lines.append(f"Channel {channel + 1} ({lane}): present={conn.channel_present(channel)}"
                         f" route={ROUTE_NAMES.get(conn.channel_route(channel))}"
                         f" motion={MOTION_NAMES.get(conn.channel_motion(channel))}"
                         f" buffer={conn.channel_buffer_pct(channel)}%"
                         f" calibrated={conn.channel_calibrated(channel)}")
        gcmd.respond_info("\n".join(lines))

    cmd_AFC_BMCU_CALIBRATE_BUFFER_help = "Run the BMCU's buffer sensor calibration"
    def cmd_AFC_BMCU_CALIBRATE_BUFFER(self, gcmd: GCodeCommand) -> None:
        """
        Run the BMCU's buffer sensor calibration for one lane's channel, or for every
        channel when no lane is given. The BMCU moves the filament itself; keep the lanes
        out of the toolhead.

        Usage
        -----
        `AFC_BMCU_CALIBRATE_BUFFER UNIT=<unit> [LANE=<lane>]`

        Example
        -----
        ```
        AFC_BMCU_CALIBRATE_BUFFER UNIT=BMCU_1 LANE=lane1
        ```
        """
        conn = self._connected()
        if conn is None:
            gcmd.respond_info(f"BMCU {self.name} not connected")
            return
        lane_name = gcmd.get("LANE", None)
        if lane_name is not None:
            lane = self.lanes.get(lane_name)
            if lane is None:
                gcmd.respond_info(f"Lane {lane_name} is not on unit {self.name}")
                return
            ok, message, _ = self.calibrate_lane(lane, 0.0)
            gcmd.respond_info(message)
            return
        mask = 0
        for lane in self.lanes.values():
            mask |= 1 << self._channel(lane)
        if mask == 0:
            gcmd.respond_info(f"No lanes on unit {self.name}")
            return
        refusal = self._parked_swap_calibration_refusal(list(self.lanes.values()))
        if refusal:
            gcmd.respond_info(refusal)
            return
        with self._operation():
            try:
                op_id = conn.start_auto_calibration(mask)
                result = conn.wait_for_op(op_id, 300.0)
            except BMCUError as e:
                gcmd.respond_info(f"BMCU buffer calibration failed: {e}")
                return
        if result["ok"]:
            gcmd.respond_info(f"BMCU buffer calibrated for channels 0x{mask:X}")
        else:
            gcmd.respond_info(f"BMCU buffer calibration stopped: {result['reason']}")

    cmd_AFC_BMCU_STOP_help = "Stop every BMCU channel and clear its errors"
    def cmd_AFC_BMCU_STOP(self, gcmd: GCodeCommand) -> None:
        """
        Stop all motion and operations on the BMCU, then clear its latched errors.

        Usage
        -----
        `AFC_BMCU_STOP UNIT=<unit> [RESET=<0|1>]`

        Example
        -----
        ```
        AFC_BMCU_STOP UNIT=BMCU_1
        ```
        """
        conn = self._connected()
        if conn is None:
            gcmd.respond_info(f"BMCU {self.name} not connected")
            return
        reset = gcmd.get_int("RESET", 1)
        # A parked swap waiting on one of these channels must not read the stop as its end,
        # and what a parked swap fed to a head is no longer vouched for.
        self._parked_swap_aborted.update(self._parked_swap_held)
        for channel in self._parked_swap_held:
            self._parked_swap_stop_cause[channel] = "AFC_BMCU_STOP"
        self._parked_swap_prestaged.clear()
        try:
            conn.stop_all()
            if reset:
                conn.reset_error()
        except BMCUError as e:
            gcmd.respond_info(f"BMCU {self.name}: stop failed: {e}")
            return
        gcmd.respond_info(f"BMCU {self.name}: stopped" + (", errors cleared" if reset else ""))


def load_config_prefix(config: ConfigWrapper) -> afcBMCU:
    """
    Klipper entry point: construct the BMCU unit from a config section.

    :param config: ConfigWrapper for the `[AFC_BMCU ...]` section
    :return afcBMCU: the configured unit
    """
    return afcBMCU(config)
