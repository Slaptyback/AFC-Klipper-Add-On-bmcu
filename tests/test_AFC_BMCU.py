"""
Unit tests for extras/AFC_BMCU.py

Covers the BMCU-Klipper protocol codec (COBS, CRC, packet framing, the payload parsers
and packers), the BMCUConnection serial link (handshake, request matching, heartbeat,
reconnect, operations) and the afcBMCU unit (connect lifecycle, lane sync, load,
unload, eject, calibration, status and gcode commands).

The BMCU firmware is the scripted BmcuWire stand-in from tests/bmcu_helpers.py, not
hardware: these tests prove the driver speaks the protocol as the BMCU-Klipper sources
define it, not that a physical unit behaves that way.
"""

from __future__ import annotations

import configparser
import importlib.util
import json
import os
import re
import struct
import sys
from typing import Any, Dict, List

import pytest

import extras.AFC_BMCU as bmcu_module
from extras.AFC_BMCU import (
    MOTION_BEFORE_PULL_BACK, MOTION_IDLE, MOTION_ON_USE, MOTION_PULL_BACK, MSG_ACK,
    MSG_CAL_AUTO_START, MSG_CHANNEL_RETRACT, MSG_FEED_DISTANCE, MSG_FEED_TO_CONTACT,
    MSG_GET_OP_RESULT, MSG_GET_SNAPSHOT, MSG_GET_STATUS, MSG_HELLO, MSG_MARK_LOADED,
    MSG_MARK_UNLOADED, MSG_PING, MSG_RESET_ERROR, MSG_RUNTIME_SYNC, MSG_SESSION_CONFIRM,
    MSG_SET_MOTION, MSG_SET_SLOT_INFO, MSG_STATUS, MSG_STOP_ALL, OP_FEED_DISTANCE,
    OP_FEED_TO_CONTACT, OP_STATE_ABORTED, OP_STATE_DONE, OP_STATE_FAILED, ROUTE_EMPTY,
    ROUTE_LOADED, ROUTE_UNCERTAIN, BMCUConnection, BMCUError, BMCUStoppedError,
    BMCUTimeoutError, StreamDecoder,
    afcBMCU, cobs_decode, cobs_encode, crc32, decode_packet, encode_packet, load_config_prefix,
    pack_feed, pack_runtime_sync, pack_slot, parse_ack, parse_calibration, parse_error,
    parse_hello, parse_op_result, parse_rgb, parse_slot, parse_snapshot, parse_status,
)
from extras.AFC_hub import afc_hub
from extras.AFC_lane import AFCLane, AFCLaneState
from tests.bmcu_helpers import (
    SESSION, UID, BmcuWire, FakeBuffer, FakeExtruder, FakeGcmd, FakeLane, FakeSerialModule,
    Recorder, StopScript, ack_payload, calibration_payload, connection_of,
    default_runtime_payload, error_payload, hello_payload, install_serial, make_connection,
    make_unit, op_result_payload, push_status, snapshot_payload, status_payload, stop_at,
)


# Module import guards

def _exec_afc_bmcu_with_blocked_dependency(blocked_module_name: str) -> None:
    """
    Execute a throw-away copy of extras/AFC_BMCU.py with one dependency forced to fail
    import, restoring the exact module object afterwards so other tests keep their
    references.

    :param blocked_module_name: module made to raise ImportError
    """
    fresh_name = "extras.AFC_BMCU_import_guard_probe"
    original = sys.modules.get(blocked_module_name)
    sys.modules[blocked_module_name] = None  # type: ignore[assignment]
    try:
        spec = importlib.util.spec_from_file_location(fresh_name, bmcu_module.__file__)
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
            _exec_afc_bmcu_with_blocked_dependency("extras.AFC_utils")
        assert str(exc_info.value).startswith("Error when trying to import AFC_utils.ERROR_STR")

    def test_afc_lane_import_failure_raises_configparser_error(self) -> None:
        with pytest.raises(configparser.Error) as exc_info:
            _exec_afc_bmcu_with_blocked_dependency("extras.AFC_lane")
        assert str(exc_info.value).startswith(
            "Error trying to import AFC_lane, please rerun install-afc.sh")

    def test_afc_unit_import_failure_raises_configparser_error(self) -> None:
        with pytest.raises(configparser.Error) as exc_info:
            _exec_afc_bmcu_with_blocked_dependency("extras.AFC_unit")
        assert str(exc_info.value).startswith(
            "Error trying to import AFC_unit, please rerun install-afc.sh")

    def test_unblocked_copy_loads(self) -> None:
        # The probe itself works: with an unrelated module blocked the copy loads cleanly.
        _exec_afc_bmcu_with_blocked_dependency("extras.AFC_bmcu_no_such_module")


# Codec

class TestCrc32:
    def test_matches_the_standard_crc32(self) -> None:
        # The CRC-32 check value of the ASCII string "123456789".
        assert crc32(b"123456789") == 0xCBF43926

    def test_is_unsigned(self) -> None:
        assert crc32(b"\xff" * 8) >= 0


class TestCobsEncode:
    def test_empty_input(self) -> None:
        assert cobs_encode(b"") == b"\x01"

    def test_zero_bytes_are_replaced_by_block_lengths(self) -> None:
        assert cobs_encode(b"\x11\x00\x22") == b"\x02\x11\x02\x22"

    def test_leading_zero(self) -> None:
        assert cobs_encode(b"\x00") == b"\x01\x01"

    def test_a_254_byte_run_starts_a_new_block(self) -> None:
        data = bytes(range(1, 255))
        encoded = cobs_encode(data)
        assert encoded == b"\xff" + data + b"\x01"
        assert 0 not in encoded

    def test_round_trip_with_zeros_and_long_runs(self) -> None:
        data = b"\x00" + bytes(range(1, 256)) * 2 + b"\x00\x00"
        assert cobs_decode(cobs_encode(data)) == data


class TestCobsDecode:
    def test_simple_block(self) -> None:
        assert cobs_decode(b"\x02\x11\x02\x22") == b"\x11\x00\x22"

    def test_a_full_block_adds_no_zero(self) -> None:
        data = bytes(range(1, 255))
        assert cobs_decode(b"\xff" + data) == data

    def test_zero_inside_frame_raises(self) -> None:
        with pytest.raises(ValueError, match="^zero byte in COBS frame$"):
            cobs_decode(b"\x02\x11\x00")

    def test_truncated_block_raises(self) -> None:
        with pytest.raises(ValueError, match="^truncated COBS frame$"):
            cobs_decode(b"\x05\x11")


class TestEncodePacket:
    def test_layout(self) -> None:
        data = encode_packet(MSG_PING, 7, 9, b"ab")
        assert data[0] == 0 and data[-1] == 0
        body = cobs_decode(data[1:-1])
        header = struct.pack("<BBHII", 1, MSG_PING, 2, 7, 9) + b"ab"
        assert body == header + struct.pack("<I", crc32(header))

    def test_default_payload_is_empty(self) -> None:
        body = cobs_decode(encode_packet(MSG_PING, 0, 1)[1:-1])
        assert struct.unpack_from("<BBHII", body) == (1, MSG_PING, 0, 0, 1)


class TestDecodePacket:
    def _body(self, version: int = 1, length: int = 2, payload: bytes = b"ab") -> bytes:
        header = struct.pack("<BBHII", version, MSG_PONG_ID, length, 5, 6) + payload
        return header + struct.pack("<I", crc32(header))

    def test_valid(self) -> None:
        assert decode_packet(self._body()) == (MSG_PONG_ID, 5, 6, b"ab")

    def test_short_packet(self) -> None:
        with pytest.raises(ValueError, match="^short packet$"):
            decode_packet(b"\x01" * 15)

    def test_crc_mismatch(self) -> None:
        body = bytearray(self._body())
        body[-1] ^= 0xFF
        with pytest.raises(ValueError, match="^CRC mismatch$"):
            decode_packet(bytes(body))

    def test_foreign_version(self) -> None:
        with pytest.raises(ValueError, match="^unsupported protocol version 2$"):
            decode_packet(self._body(version=2))

    def test_length_mismatch(self) -> None:
        with pytest.raises(ValueError, match="^payload length mismatch$"):
            decode_packet(self._body(length=3))


MSG_PONG_ID = bmcu_module.MSG_PONG


class TestStreamDecoderFeed:
    def test_splits_frames_and_skips_empty_ones(self) -> None:
        decoder = StreamDecoder()
        data = encode_packet(MSG_PING, 1, 2, b"x") + b"\x00" + encode_packet(MSG_PING, 2, 3)
        assert decoder.feed(data) == [(MSG_PING, 1, 2, b"x"), (MSG_PING, 2, 3, b"")]
        assert decoder.errors == 0

    def test_frame_split_across_reads(self) -> None:
        decoder = StreamDecoder()
        data = encode_packet(MSG_PING, 1, 2, b"xy")
        assert decoder.feed(data[:5]) == []
        assert decoder.feed(data[5:]) == [(MSG_PING, 1, 2, b"xy")]

    def test_corrupt_frame_counts_an_error_and_continues(self) -> None:
        decoder = StreamDecoder()
        good = encode_packet(MSG_PING, 1, 2)
        assert decoder.feed(b"\x00\x03\x01\x00" + good) == [(MSG_PING, 1, 2, b"")]
        assert decoder.errors == 1

    def test_bad_cobs_counts_an_error(self) -> None:
        decoder = StreamDecoder()
        assert decoder.feed(b"\x05\x01\x00") == []
        assert decoder.errors == 1

    def test_oversize_frame_is_discarded_up_to_the_next_delimiter(self) -> None:
        # A valid empty-payload frame is 21 bytes stuffed, so 30 keeps it and drops 40.
        decoder = StreamDecoder(max_frame=30)
        good = encode_packet(MSG_PING, 1, 2)
        packets = decoder.feed(b"\x01" * 40 + b"\x00" + good)
        assert packets == [(MSG_PING, 1, 2, b"")]
        assert decoder.errors == 1


class TestParseHello:
    def test_valid(self) -> None:
        hello = parse_hello(hello_payload(firmware=(1, 0, 2), caps=5, load_pressure_pct=90))
        assert hello == {
            "uid": UID.hex().upper(), "firmware": "1.0.2", "firmware_tuple": (1, 0, 2),
            "protocol": 1, "capabilities": 5, "session_id": SESSION, "channels": 4,
            "load_pressure_pct": 90,
        }

    def test_bad_length(self) -> None:
        with pytest.raises(ValueError, match="^invalid hello length$"):
            parse_hello(b"\x00" * 3)

    @pytest.mark.parametrize("uid", [b"\x00" * 12, b"\xff" * 12])
    def test_blank_uid(self, uid: bytes) -> None:
        with pytest.raises(ValueError, match="^invalid hardware UID$"):
            parse_hello(hello_payload(uid=uid))

    def test_zero_session(self) -> None:
        with pytest.raises(ValueError, match="^invalid zero session id$"):
            parse_hello(hello_payload(session=0))


class TestParseStatus:
    def test_valid(self) -> None:
        payload = status_payload(
            now_channel=1, route=[1, 0, 2, 0], motion=[3, 0, 0, 5], present=[1, 1, 0, 0],
            buffer_pct=[55, 50, 0, 100], cal_mask=0x0B, capture_mask=[1, 2, 3, 4],
            encoder_mask=0x0F, connected_mask=0x07, error_flags=0x10,
            meters=[1.5, 0.0, 0.0, 2.0], buffer_raw=[0.1, 0.2, 0.3, 0.4], pwm=[-5, 0, 0, 9],
            session=SESSION, event_counter=42, op_id=17, op_type=3, op_channel=1,
            op_state=1, op_reason=10, auto=[1, 2, 3, 4, 5, 99])
        status = parse_status(payload)
        assert status["now_channel"] == 1
        assert status["route_state"] == [1, 0, 2, 0]
        assert status["motion"] == [3, 0, 0, 5]
        assert status["present"] == [1, 1, 0, 0]
        assert status["buffer_pct"] == [55, 50, 0, 100]
        assert status["calibration_valid_mask"] == 0x0B
        assert status["calibration_capture_mask"] == [1, 2, 3, 4]
        assert status["encoder_io_mask"] == 0x0F
        assert status["connected_mask"] == 0x07
        assert status["error_flags"] == 0x10
        assert status["meters"] == [1.5, 0.0, 0.0, 2.0]
        assert status["buffer_raw"] == pytest.approx([0.1, 0.2, 0.3, 0.4])
        assert status["motor_pwm"] == [-5, 0, 0, 9]
        assert (status["session_id"], status["event_counter"], status["active_op_id"]) == (
            SESSION, 42, 17)
        assert (status["active_op_type"], status["active_op_channel"],
                status["active_op_state"], status["active_op_reason"]) == (3, 1, 1, "contact")
        assert status["auto_calibration"] == {
            "stage": 1, "progress": 2, "selected_mask": 3, "done_mask": 4, "state": 5,
            "reason": "99"}

    def test_unknown_op_reason_is_its_number(self) -> None:
        assert parse_status(status_payload(op_reason=77))["active_op_reason"] == "77"

    def test_bad_length(self) -> None:
        with pytest.raises(ValueError, match="^invalid status payload length 3$"):
            parse_status(b"abc")

    def test_bad_route(self) -> None:
        with pytest.raises(ValueError, match="^status contains an invalid route state$"):
            parse_status(status_payload(route=[3, 0, 0, 0]))

    def test_bad_motion(self) -> None:
        with pytest.raises(ValueError, match="^status contains an invalid motion state$"):
            parse_status(status_payload(motion=[7, 0, 0, 0]))

    def test_bad_present_flag(self) -> None:
        with pytest.raises(ValueError,
                           match="^status contains an invalid filament-present flag$"):
            parse_status(status_payload(present=[2, 0, 0, 0]))

    def test_bad_buffer_pct(self) -> None:
        with pytest.raises(ValueError, match="^status contains an invalid buffer percentage$"):
            parse_status(status_payload(buffer_pct=[101, 0, 0, 0]))

    def test_bad_op_type(self) -> None:
        with pytest.raises(ValueError, match="^status contains an invalid operation field$"):
            parse_status(status_payload(op_type=9))

    def test_bad_op_state(self) -> None:
        with pytest.raises(ValueError, match="^status contains an invalid operation field$"):
            parse_status(status_payload(op_state=9))


class TestParseCalibration:
    def test_valid(self) -> None:
        assert parse_calibration(calibration_payload(2, valid=False, mask=3, polarity=-1)) == {
            "channel": 2, "capture_mask": 3, "valid": False, "polarity": -1,
            "current_raw": 0.5, "offset": 0.0, "minimum": pytest.approx(0.1),
            "neutral": 0.5, "maximum": pytest.approx(0.9)}

    def test_bad_length(self) -> None:
        with pytest.raises(ValueError, match="^invalid calibration length$"):
            parse_calibration(b"\x00")

    def test_bad_channel(self) -> None:
        with pytest.raises(ValueError, match="^invalid calibration channel$"):
            parse_calibration(calibration_payload(4))


class TestParseSnapshot:
    def test_valid(self) -> None:
        snapshot = parse_snapshot(snapshot_payload(valid=(True, False, True, False)))
        assert snapshot["status"]["session_id"] == SESSION
        assert [c["valid"] for c in snapshot["calibration"]] == [True, False, True, False]
        assert [c["channel"] for c in snapshot["calibration"]] == [0, 1, 2, 3]

    def test_bad_length(self) -> None:
        with pytest.raises(ValueError, match="^invalid snapshot payload length 88$"):
            parse_snapshot(status_payload())

    def test_channel_order(self) -> None:
        with pytest.raises(ValueError,
                           match="^snapshot calibration channel order mismatch$"):
            parse_snapshot(snapshot_payload(channels=[0, 2, 1, 3]))


class TestParseOpResult:
    def test_done(self) -> None:
        result = parse_op_result(op_result_payload(5, OP_FEED_DISTANCE, 1, OP_STATE_DONE, 1,
                                                   100.0, 99.5, 1234))
        assert result == {"op_id": 5, "type": OP_FEED_DISTANCE, "channel": 1,
                          "state": OP_STATE_DONE, "reason_code": 1, "reason": "target",
                          "target_mm": 100.0, "measured_mm": 99.5, "duration_ms": 1234,
                          "ok": True}

    def test_failed_is_not_ok_and_unknown_reason_is_its_number(self) -> None:
        result = parse_op_result(op_result_payload(5, state=OP_STATE_FAILED, reason=55))
        assert (result["ok"], result["reason"]) == (False, "55")

    def test_bad_length(self) -> None:
        with pytest.raises(ValueError, match="^invalid operation result length$"):
            parse_op_result(b"")

    def test_bad_type(self) -> None:
        with pytest.raises(ValueError, match="^invalid operation result field$"):
            parse_op_result(op_result_payload(5, op_type=9))

    def test_bad_state(self) -> None:
        with pytest.raises(ValueError, match="^invalid operation result field$"):
            parse_op_result(op_result_payload(5, state=9))


class TestParseSlot:
    def test_round_trip(self) -> None:
        payload = pack_slot(2, "#0a0B0c", "lane3", 190, 230, "PETG")
        assert parse_slot(payload) == {"channel": 2, "color": "0A0B0C", "temperature_min": 190,
                                       "temperature_max": 230, "name": "lane3",
                                       "material": "PETG"}

    def test_bad_length(self) -> None:
        with pytest.raises(ValueError, match="^invalid slot length$"):
            parse_slot(b"\x00")

    def test_bad_channel(self) -> None:
        payload = bytearray(pack_slot(0, "FFFFFF", "a", 0, 0, ""))
        payload[0] = 4
        with pytest.raises(ValueError, match="^invalid slot channel$"):
            parse_slot(bytes(payload))


class TestParseAck:
    def test_valid(self) -> None:
        assert parse_ack(ack_payload(9, False, 35)) == (9, False, 35)

    def test_bad_length(self) -> None:
        with pytest.raises(ValueError, match="^invalid ACK length$"):
            parse_ack(b"\x00")


class TestParseError:
    def test_valid(self) -> None:
        assert parse_error(error_payload(2, 96, 7)) == (2, 96, 7)

    def test_bad_length(self) -> None:
        with pytest.raises(ValueError, match="^invalid ERROR length$"):
            parse_error(b"\x00")


class TestParseRgb:
    def test_with_and_without_hash(self) -> None:
        assert parse_rgb("#FF8000") == (255, 128, 0)
        assert parse_rgb(" 00ff10 ") == (0, 255, 16)

    def test_wrong_length(self) -> None:
        with pytest.raises(ValueError, match="^color must be RRGGBB, got 'FFF'$"):
            parse_rgb("FFF")

    def test_not_hex(self) -> None:
        with pytest.raises(ValueError, match="^color must be RRGGBB, got 'GGGGGG'$"):
            parse_rgb("GGGGGG")


class TestPackFeed:
    def test_layout(self) -> None:
        assert pack_feed(3, 120.5, 82, 1000) == struct.pack("<BfBI", 3, 120.5, 82, 1000)

    @pytest.mark.parametrize("channel", [-1, 4])
    def test_channel_range(self, channel: int) -> None:
        with pytest.raises(ValueError, match=r"^channel must be within 0\.\.3$"):
            pack_feed(channel, 100.0, 82, 1000)

    @pytest.mark.parametrize("mm", [4.9, 5000.1])
    def test_distance_range(self, mm: float) -> None:
        with pytest.raises(ValueError, match=r"^feed distance must be within 5\.\.5000 mm$"):
            pack_feed(0, mm, 82, 1000)

    @pytest.mark.parametrize("pct", [54, 99])
    def test_contact_range(self, pct: int) -> None:
        with pytest.raises(ValueError, match=r"^contact percentage must be within 55\.\.98$"):
            pack_feed(0, 100.0, pct, 1000)

    @pytest.mark.parametrize("timeout", [249, 300001])
    def test_timeout_range(self, timeout: int) -> None:
        with pytest.raises(ValueError,
                           match=r"^operation timeout must be within 250\.\.300000 ms$"):
            pack_feed(0, 100.0, 82, timeout)

    def test_bounds_are_inclusive(self) -> None:
        assert len(pack_feed(0, 5.0, 55, 250)) == 10
        assert len(pack_feed(3, 5000.0, 98, 300000)) == 10


class TestPackSlot:
    def test_name_is_cut_on_a_utf8_boundary_and_material_to_eight(self) -> None:
        payload = pack_slot(0, "FFFFFF", "é" * 11, 0, 0, "PLA-CF-HIGH")
        fields = struct.unpack("<BBBBBHH20s8s", payload)
        assert fields[7] == ("é" * 10).encode("utf-8")
        assert fields[8] == b"PLA-CF-H"
        assert fields[4] == 0xff

    @pytest.mark.parametrize("channel", [-1, 4])
    def test_channel_range(self, channel: int) -> None:
        with pytest.raises(ValueError, match=r"^channel must be within 0\.\.3$"):
            pack_slot(channel, "FFFFFF", "", 0, 0, "")

    @pytest.mark.parametrize("tmin, tmax", [(-1, 0), (65536, 65536), (200, 190), (0, 65536)])
    def test_temperature_range(self, tmin: int, tmax: int) -> None:
        with pytest.raises(ValueError, match="^slot temperatures must be within"):
            pack_slot(0, "FFFFFF", "", tmin, tmax, "")

    def test_bad_color(self) -> None:
        with pytest.raises(ValueError, match="^color must be RRGGBB"):
            pack_slot(0, "red", "", 0, 0, "")


class TestPackRuntimeSync:
    def _args(self, **overrides: Any) -> Dict[str, Any]:
        args: Dict[str, Any] = dict(load_pressure_pct=82, load_speed=80.0, pull_speed=80.0,
                                    pull_speed_end=12.0, jam_timeout_ms=20000.0,
                                    before_pullback_target_pct=40, retract_mm=[200.0] * 4,
                                    autoload_mm=[120.0] * 4, rgb=(1, 2, 3))
        args.update(overrides)
        return args

    def test_layout(self) -> None:
        payload = pack_runtime_sync(**self._args(retract_mm=[100.0, 200.0, 300.0, 400.0]))
        values = struct.unpack("<14f3B4B", payload)
        assert len(payload) == 63
        assert values[:6] == (82.0, 80.0, 80.0, 12.0, 20000.0, 40.0)
        assert values[6:10] == pytest.approx((0.1, 0.2, 0.3, 0.4))
        assert values[10:14] == pytest.approx((0.12,) * 4)
        # rgb, then standalone, autonomous assist, autonomous unload off, policy version 1
        assert values[14:] == (1, 2, 3, 0, 0, 0, 1)

    @pytest.mark.parametrize("pct", [74, 96])
    def test_load_pressure_range(self, pct: int) -> None:
        with pytest.raises(ValueError, match=r"^load_pressure_pct must be within 75\.\.95$"):
            pack_runtime_sync(**self._args(load_pressure_pct=pct))

    @pytest.mark.parametrize("field, value", [("load_speed", 9.0), ("load_speed", 121.0),
                                              ("pull_speed", 9.0), ("pull_speed", 121.0)])
    def test_speed_range(self, field: str, value: float) -> None:
        with pytest.raises(ValueError, match="^load_speed and pull_speed must be within"):
            pack_runtime_sync(**self._args(**{field: value}))

    @pytest.mark.parametrize("value", [3.9, 40.1])
    def test_pull_speed_end_range(self, value: float) -> None:
        with pytest.raises(ValueError, match=r"^pull_speed_end must be within 4\.\.40 mm/s$"):
            pack_runtime_sync(**self._args(pull_speed_end=value))

    @pytest.mark.parametrize("value", [999.0, 120001.0])
    def test_jam_timeout_range(self, value: float) -> None:
        with pytest.raises(ValueError, match=r"^jam_timeout must be within 1\.\.120 s$"):
            pack_runtime_sync(**self._args(jam_timeout_ms=value))

    @pytest.mark.parametrize("value", [19, 61])
    def test_before_pullback_range(self, value: int) -> None:
        with pytest.raises(ValueError,
                           match=r"^before_pullback_target_pct must be within 20\.\.60$"):
            pack_runtime_sync(**self._args(before_pullback_target_pct=value))

    @pytest.mark.parametrize("retract", [[200.0] * 3, [9.0, 200.0, 200.0, 200.0],
                                         [2001.0] * 4])
    def test_retract_lengths(self, retract: List[float]) -> None:
        with pytest.raises(ValueError, match="^four pull-back lengths of 10..2000 mm"):
            pack_runtime_sync(**self._args(retract_mm=retract))

    @pytest.mark.parametrize("autoload", [[120.0] * 5, [9.0] * 4, [1001.0] * 4])
    def test_autoload_lengths(self, autoload: List[float]) -> None:
        with pytest.raises(ValueError, match="^four autoload lengths of 10..1000 mm"):
            pack_runtime_sync(**self._args(autoload_mm=autoload))


# Serial link

def _inject(conn: BMCUConnection, module: FakeSerialModule, msg_type: int, cmd_id: int,
            payload: bytes = b"") -> None:
    """
    Make the fake firmware send one frame with its next sequence number and deliver it.

    :param conn: the connection (unused, names the receiver)
    :param module: the fake serial module
    :param msg_type: message id
    :param cmd_id: command id in the header
    :param payload: payload
    """
    module.port.unsolicited.append(module.wire._frame(msg_type, cmd_id, payload))
    module.port.wire  # the port exists
    callback = conn._reactor.fd_callbacks[module.port.fileno()]  # type: ignore[attr-defined]
    callback(conn._reactor.monotonic())  # type: ignore[attr-defined]


class _StuckMotionWire(BmcuWire):
    """A firmware model whose channels ignore SET_MOTION (they never come to rest)."""

    def reply(self, msg_type: int, seq: int, cmd_id: int, payload: bytes) -> List[bytes]:
        """
        :return list: the normal answer, except SET_MOTION is acknowledged and ignored
        """
        if msg_type == MSG_SET_MOTION:
            self.received.append((msg_type, seq, cmd_id, payload))
            return [self._frame(MSG_ACK, cmd_id, ack_payload(cmd_id))]
        return super().reply(msg_type, seq, cmd_id, payload)


class TestPendingRequestComplete:
    def test_complete_keeps_the_first_result(self) -> None:
        completion = Recorder()
        completion.complete = Recorder()  # type: ignore[attr-defined]
        pending = bmcu_module._PendingRequest(3, (MSG_ACK,), completion)
        pending.complete("first")
        pending.complete("second")
        pending.fail("late")
        assert pending.result == ("ok", "first")
        assert completion.complete.calls == [((True,), {})]  # type: ignore[attr-defined]


class TestPendingRequestFail:
    def test_fail_keeps_the_error(self) -> None:
        completion = Recorder()
        completion.complete = Recorder()  # type: ignore[attr-defined]
        pending = bmcu_module._PendingRequest(3, (MSG_ACK,), completion)
        pending.fail("boom")
        pending.complete("ignored")
        assert (pending.cmd_id, pending.expected, pending.result) == (3, (MSG_ACK,),
                                                                     ("error", "boom"))


class TestBMCUConnectionInit:
    def test_defaults(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, _module = make_connection(monkeypatch, connect=False,
                                                           runtime_payload=None)
        assert (conn.connected, conn.port_open) == (False, False)
        assert conn.runtime_payload is None
        assert (conn.hello, conn.status, conn.calibration, conn.last_op) == ({}, {}, [], None)
        assert conn.reconnect_enabled is True
        assert (conn.status_callback, conn.reconnect_callback,
                conn.disconnect_callback) == (None, None, None)


class TestBMCUConnectionNextCmdId:
    def test_counts_up_and_skips_zero_on_wrap(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch, connect=False)
        assert [conn._next_cmd_id(), conn._next_cmd_id()] == [1, 2]
        conn._cmd_id = 0xffffffff
        assert conn._next_cmd_id() == 0xffffffff
        assert conn._next_cmd_id() == 1


class TestBMCUConnectionNextSeq:
    def test_counts_up_and_wraps(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch, connect=False)
        assert [conn._next_seq(), conn._next_seq()] == [0, 1]
        conn._seq = 0xffffffff
        assert [conn._next_seq(), conn._next_seq()] == [0xffffffff, 0]


class TestBMCUConnectionAcceptRxSeq:
    def test_first_frame_is_accepted(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch, connect=False)
        assert conn._accept_rx_seq(10) is True
        assert conn._last_rx_seq == 10

    def test_forward_is_accepted_repeat_and_backward_dropped(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch, connect=False)
        conn._last_rx_seq = 10
        assert conn._accept_rx_seq(10) is False
        assert conn._accept_rx_seq(9) is False
        assert conn._last_rx_seq == 10
        assert conn._accept_rx_seq(11) is True
        assert conn._last_rx_seq == 11

    def test_forward_across_the_wrap(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch, connect=False)
        conn._last_rx_seq = 0xffffffff
        assert conn._accept_rx_seq(0) is True


class TestBMCUConnectionConnect:
    def test_handshake_order_and_payloads(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, logger, module = make_connection(monkeypatch, connect=False,
                                                        port="/dev/ttyACM3")
        conn.connect()
        received = module.wire.received
        assert [item[0] for item in received] == [MSG_HELLO, MSG_SESSION_CONFIRM,
                                                  MSG_RUNTIME_SYNC, MSG_GET_SNAPSHOT]
        assert [item[1] for item in received] == [0, 1, 2, 3]
        assert [item[2] for item in received] == [1, 2, 3, 4]
        assert len(received[0][3]) == 4
        assert received[1][3] == struct.pack("<I", SESSION)
        assert received[2][3] == default_runtime_payload()
        assert module.port.kwargs == {"port": "/dev/ttyACM3", "baudrate": 115200,
                                      "timeout": 0, "write_timeout": 0.5, "exclusive": True}
        assert module.port.resets == 2
        assert (conn.connected, conn.port_open) == (True, True)
        assert conn.hello["firmware"] == "1.0.4"
        assert conn.status["session_id"] == SESSION
        assert len(conn.calibration) == 4
        assert len(reactor.timers) == 1
        assert reactor.timers[0][1] == reactor.monotonic() + bmcu_module.HEARTBEAT_INTERVAL
        assert logger.messages == [
            ("info", f"BMCU BMCU_1: connected on /dev/ttyACM3, firmware 1.0.4, session "
                     f"{SESSION}")]

    def test_already_connected_is_a_no_op(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, logger, module = make_connection(monkeypatch)
        module.wire.received.clear()
        conn.connect()
        assert module.wire.received == []
        assert len(module.ports) == 1
        assert logger.messages == []

    def test_missing_runtime_payload(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch, connect=False,
                                                          runtime_payload=None)
        with pytest.raises(BMCUError,
                           match="^BMCU BMCU_1: runtime settings were not set before connect$"):
            conn.connect()
        assert module.ports == []

    def test_missing_pyserial(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch, connect=False)
        monkeypatch.setitem(sys.modules, "serial", None)
        with pytest.raises(BMCUError,
                           match="^pyserial not installed. Install with: pip install pyserial$"):
            conn.connect()

    def test_port_open_failure(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, *_ = make_connection(monkeypatch, connect=False,
                                            open_error=OSError("busy"))
        with pytest.raises(BMCUError,
                           match="^Failed to open BMCU serial port /dev/ttyACM0: busy$"):
            conn.connect()
        assert conn.port_open is False
        assert conn._serial is None
        assert reactor.fd_callbacks == {}

    def test_handshake_failure_closes_the_port(self, monkeypatch: pytest.MonkeyPatch) -> None:
        wire = BmcuWire()
        wire.silent = [MSG_HELLO]
        conn, reactor, logger, module = make_connection(monkeypatch, wire=wire, connect=False)
        with pytest.raises(BMCUTimeoutError,
                           match=r"^BMCU BMCU_1: no reply to command 0x01 \(id 1\) within 3\.0s$"):
            conn.connect()
        assert (conn.connected, conn.port_open) == (False, False)
        assert module.port.closed is True
        assert reactor.unregistered_fds == [{"fd": 7}]
        assert reactor.timers == []
        # disconnect() only logs a link that had finished its handshake.
        assert logger.messages == []

    def test_reconnect_after_a_drop_restarts_the_session_state(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch)
        conn._reconnect_backoff = 30.0
        conn.disconnect()
        conn.connect()
        assert conn.connected is True
        assert conn._reconnect_backoff == bmcu_module.RECONNECT_BACKOFF_MIN


class TestBMCUConnectionHandshake:
    def test_refused_session_confirm(self, monkeypatch: pytest.MonkeyPatch) -> None:
        wire = BmcuWire()
        wire.refuse = {MSG_SESSION_CONFIRM: 96}
        conn, *_ = make_connection(monkeypatch, wire=wire, connect=False)
        with pytest.raises(BMCUError, match="^BMCU BMCU_1: command rejected, error 96$"):
            conn.connect()
        assert [item[0] for item in wire.received] == [MSG_HELLO, MSG_SESSION_CONFIRM]

    def test_refused_runtime_sync(self, monkeypatch: pytest.MonkeyPatch) -> None:
        wire = BmcuWire()
        wire.refuse = {MSG_RUNTIME_SYNC: 35}
        conn, *_ = make_connection(monkeypatch, wire=wire, connect=False)
        with pytest.raises(BMCUError, match="^BMCU BMCU_1: command rejected, error 35$"):
            conn.connect()
        assert conn.status == {}


class TestBMCUConnectionCheckFirmware:
    def _hello(self, **overrides: Any) -> Dict[str, Any]:
        return parse_hello(hello_payload(**overrides))

    def test_supported_firmware_passes_quietly(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, logger, _module = make_connection(monkeypatch, connect=False)
        conn._check_firmware(self._hello(firmware=(1, 0, 2)))
        conn._check_firmware(self._hello(firmware=(1, 0, 4)))
        assert logger.messages == []

    def test_foreign_protocol(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch, connect=False, firmware_check=False)
        with pytest.raises(BMCUError, match="^BMCU BMCU_1: protocol 2 is not supported, "
                                            "this driver speaks protocol 1$"):
            conn._check_firmware(self._hello(proto=2))

    def test_wrong_channel_count(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch, connect=False, firmware_check=False)
        with pytest.raises(BMCUError,
                           match="^BMCU BMCU_1: 8 channels reported, 4 expected$"):
            conn._check_firmware(self._hello(channels=8))

    def test_untested_firmware_is_refused(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch, connect=False)
        with pytest.raises(BMCUError) as exc_info:
            conn._check_firmware(self._hello(firmware=(1, 0, 9)))
        assert str(exc_info.value) == (
            "BMCU BMCU_1: firmware 1.0.9 has not been tested with this driver (tested: "
            "1.0.2, 1.0.4). Flash a tested BMCU-Klipper firmware, or set firmware_check: "
            "False to try it anyway.")

    def test_untested_firmware_warns_when_the_check_is_off(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        wire = BmcuWire(firmware=(1, 1, 0))
        conn, _reactor, logger, _module = make_connection(monkeypatch, wire=wire,
                                                          connect=False, firmware_check=False)
        conn.connect()
        assert conn.connected is True
        assert logger.messages == [
            ("warning", "BMCU BMCU_1: firmware 1.1.0 has not been tested with this driver "
                        "(tested: 1.0.2, 1.0.4), continuing because firmware_check is off"),
            ("info", f"BMCU BMCU_1: connected on /dev/ttyACM0, firmware 1.1.0, session "
                     f"{SESSION}")]


class TestBMCUConnectionDisconnect:
    def test_closes_fails_pendings_and_notifies(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, logger, module = make_connection(monkeypatch)
        notified = Recorder()
        conn.disconnect_callback = notified
        completion = reactor.completion()
        pending = bmcu_module._PendingRequest(99, (MSG_ACK,), completion)
        conn._pending[99] = pending
        conn.disconnect()
        assert (conn.connected, conn.port_open) == (False, False)
        assert module.port.closed is True
        assert reactor.timers == []
        assert reactor.unregistered_fds == [{"fd": 7}]
        assert pending.result == ("error", "BMCU BMCU_1: link closed")
        assert conn._pending == {}
        assert notified.call_count == 1
        assert logger.messages == [("info", "BMCU BMCU_1: disconnected")]

    def test_never_connected_is_silent(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, logger, _module = make_connection(monkeypatch, connect=False)
        notified = Recorder()
        conn.disconnect_callback = notified
        conn.disconnect()
        assert notified.called is False
        assert logger.messages == []

    def test_no_callback(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, logger, _module = make_connection(monkeypatch)
        conn.disconnect()
        assert logger.messages == [("info", "BMCU BMCU_1: disconnected")]

    def test_callback_failure_is_logged(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, logger, _module = make_connection(monkeypatch)
        conn.disconnect_callback = Recorder(raises=RuntimeError("cb"))
        conn.disconnect()
        assert logger.messages == [("info", "BMCU BMCU_1: disconnected"),
                                   ("warning", "BMCU BMCU_1: disconnect callback failed: cb")]

    def test_close_and_unregister_errors_are_ignored(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, _logger, module = make_connection(monkeypatch)
        reactor.unregister_fd = Recorder(raises=RuntimeError("fd"))  # type: ignore[assignment]
        module.port.close = Recorder(raises=OSError("close"))  # type: ignore[assignment]
        reactor.unregister_timer = Recorder(raises=RuntimeError("t"))  # type: ignore[assignment]
        conn.disconnect()
        assert (conn._serial, conn._fd_handle, conn._heartbeat_timer) == (None, None, None)


class TestBMCUConnectionLinkLost:
    def test_disconnects_and_schedules_a_reconnect(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, logger, _module = make_connection(monkeypatch)
        conn._link_lost("cable out")
        assert conn.connected is False
        assert len(reactor.timers) == 1
        assert reactor.timers[0][1] == reactor.monotonic() + 5.0
        assert logger.messages == [("warning", "BMCU BMCU_1: cable out, reconnecting"),
                                   ("info", "BMCU BMCU_1: disconnected"),
                                   ("info", "BMCU BMCU_1: reconnect in 5s")]


class TestBMCUConnectionScheduleReconnect:
    def test_backoff_grows_and_caps(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, logger, _module = make_connection(monkeypatch, connect=False)
        for _ in range(7):
            conn.schedule_reconnect()
        delays = [msg for _level, msg in logger.messages]
        assert delays == ["BMCU BMCU_1: reconnect in 5s", "BMCU BMCU_1: reconnect in 8s",
                          "BMCU BMCU_1: reconnect in 11s", "BMCU BMCU_1: reconnect in 17s",
                          "BMCU BMCU_1: reconnect in 25s", "BMCU BMCU_1: reconnect in 30s",
                          "BMCU BMCU_1: reconnect in 30s"]
        # Each new schedule replaces the previous timer.
        assert len(reactor.timers) == 1
        assert len(reactor.unregistered_timers) == 6

    def test_disabled_does_nothing(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, logger, _module = make_connection(monkeypatch, connect=False)
        conn.reconnect_enabled = False
        conn.schedule_reconnect()
        assert (reactor.timers, logger.messages) == ([], [])

    def test_old_timer_unregister_error_is_ignored(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, _logger, _module = make_connection(monkeypatch, connect=False)
        conn._reconnect_timer = "stale"
        reactor.unregister_timer = Recorder(raises=RuntimeError("x"))  # type: ignore[assignment]
        conn.schedule_reconnect()
        assert conn._reconnect_timer is not None
        assert conn._reconnect_timer != "stale"


class TestBMCUConnectionReconnectTick:
    def test_success_runs_the_callback(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, logger, _module = make_connection(monkeypatch, connect=False)
        conn.reconnect_callback = Recorder()
        assert conn._reconnect_tick(reactor.monotonic()) == reactor.NEVER
        assert conn.connected is True
        assert conn.reconnect_callback.call_count == 1  # type: ignore[union-attr]

    def test_success_without_callback(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, _logger, _module = make_connection(monkeypatch, connect=False)
        assert conn._reconnect_tick(reactor.monotonic()) == reactor.NEVER
        assert conn.connected is True

    def test_callback_failure_is_logged(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, logger, _module = make_connection(monkeypatch, connect=False)
        conn.reconnect_callback = Recorder(raises=RuntimeError("cb"))
        assert conn._reconnect_tick(reactor.monotonic()) == reactor.NEVER
        assert logger.messages[-1] == ("warning", "BMCU BMCU_1: reconnect callback failed: cb")

    def test_failure_retries_after_a_growing_delay(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, logger, _module = make_connection(monkeypatch, connect=False,
                                                         open_error=OSError("gone"))
        first = conn._reconnect_tick(100.0)
        second = conn._reconnect_tick(200.0)
        assert (first, second) == (105.0, 207.5)
        assert logger.messages == [
            ("warning", "BMCU BMCU_1: reconnect failed: Failed to open BMCU serial port "
                        "/dev/ttyACM0: gone")] * 2

    def test_disabled_or_already_connected_stops(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, _logger, module = make_connection(monkeypatch)
        assert conn._reconnect_tick(1.0) == reactor.NEVER
        conn.disconnect()
        conn.reconnect_enabled = False
        assert conn._reconnect_tick(1.0) == reactor.NEVER
        assert len(module.ports) == 1


class TestBMCUConnectionStartHeartbeat:
    def test_only_one_timer(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, *_ = make_connection(monkeypatch)
        conn._start_heartbeat()
        assert len(reactor.timers) == 1


class TestBMCUConnectionStopHeartbeat:
    def test_without_a_timer(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, *_ = make_connection(monkeypatch, connect=False)
        conn._stop_heartbeat()
        assert reactor.unregistered_timers == []


class TestBMCUConnectionHeartbeatTick:
    def test_pings_and_reschedules(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, _logger, module = make_connection(monkeypatch)
        module.wire.received.clear()
        assert conn._heartbeat_tick(reactor.monotonic() + 1.0) == reactor.monotonic() + 6.0
        assert [item[0] for item in module.wire.received] == [MSG_PING]

    def test_not_ready_stops(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, *_ = make_connection(monkeypatch, connect=False)
        assert conn._heartbeat_tick(1.0) == reactor.NEVER

    def test_silence_drops_the_link(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, logger, _module = make_connection(monkeypatch)
        now = conn._last_rx_time + 15.5
        assert conn._heartbeat_tick(now) == reactor.NEVER
        assert conn.connected is False
        assert logger.messages[0] == ("warning", "BMCU BMCU_1: no data for 16s, reconnecting")

    def test_silence_at_the_limit_still_pings(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, *_ = make_connection(monkeypatch)
        now = conn._last_rx_time + 15.0
        assert conn._heartbeat_tick(now) == now + 5.0

    def test_failed_ping_stops(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, _logger, module = make_connection(monkeypatch)
        module.port.write_error = OSError("eio")
        assert conn._heartbeat_tick(conn._last_rx_time) == reactor.NEVER
        assert conn.connected is False


class TestBMCUConnectionSend:
    def test_writes_one_frame_and_returns_the_cmd_id(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        module.port.written.clear()
        flushes = module.port.flushes
        assert conn.send(MSG_PING, b"hi") == 5
        assert conn.send(MSG_PING, cmd_id=42) == 42
        assert module.port.written == [encode_packet(MSG_PING, 4, 5, b"hi"),
                                       encode_packet(MSG_PING, 5, 42)]
        assert module.port.flushes == flushes + 2

    def test_not_connected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch, connect=False)
        with pytest.raises(BMCUError, match="^BMCU BMCU_1 not connected$"):
            conn.send(MSG_PING)

    def test_write_failure_drops_the_link(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, logger, module = make_connection(monkeypatch)
        module.port.write_error = OSError("eio")
        with pytest.raises(BMCUError, match="^BMCU BMCU_1: write failed: eio$"):
            conn.send(MSG_PING)
        assert conn.connected is False
        assert logger.messages == [("warning", "BMCU BMCU_1: write failed: eio, reconnecting"),
                                   ("info", "BMCU BMCU_1: disconnected"),
                                   ("info", "BMCU BMCU_1: reconnect in 5s")]


class TestBMCUConnectionRequest:
    def test_returns_the_ack(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch)
        assert conn.request(MSG_STOP_ALL) == {"ok": True, "error": 0}
        assert conn._pending == {}

    def test_not_connected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch, connect=False)
        with pytest.raises(BMCUError, match="^BMCU BMCU_1 not connected$"):
            conn.request(MSG_STOP_ALL)

    def test_timeout(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        module.wire.silent = [MSG_STOP_ALL]
        with pytest.raises(BMCUTimeoutError,
                           match=r"^BMCU BMCU_1: no reply to command 0x50 \(id 5\) within 0\.5s$"):
            conn.request(MSG_STOP_ALL, timeout=0.5)
        assert conn._pending == {}

    def test_refused(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        module.wire.refuse = {MSG_STOP_ALL: 7}
        with pytest.raises(BMCUError, match="^BMCU BMCU_1: command rejected, error 7$"):
            conn.request(MSG_STOP_ALL)

    def test_error_reply(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        module.wire.raise_error = {MSG_STOP_ALL: 100}
        with pytest.raises(BMCUError,
                           match=r"^BMCU BMCU_1: error 100 on channel 0 \(details 0\)$"):
            conn.request(MSG_STOP_ALL)

    def test_a_reply_of_another_type_does_not_complete(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch)
        # GET_STATUS answers with STATUS, so a request expecting only ACK times out.
        with pytest.raises(BMCUTimeoutError):
            conn.request(MSG_GET_STATUS, b"", (MSG_ACK,), 0.2)


class TestBMCUConnectionHandleRead:
    def test_no_port(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, logger, _module = make_connection(monkeypatch, connect=False)
        conn._handle_read(1.0)
        assert logger.messages == []

    def test_empty_read_keeps_the_silence_clock(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch)
        before = conn._last_rx_time
        conn._handle_read(before + 50.0)
        assert conn._last_rx_time == before

    def test_data_moves_the_silence_clock(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        module.port.inbox.extend(module.wire.status())
        conn._handle_read(321.0)
        assert conn._last_rx_time == 321.0

    def test_read_error_drops_the_link(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, logger, module = make_connection(monkeypatch)
        module.port.read_error = OSError("eio")
        conn._handle_read(1.0)
        assert conn.connected is False
        assert logger.messages[0] == ("warning", "BMCU BMCU_1: read error: eio, reconnecting")

    def test_bad_packet_is_logged_and_the_next_still_handled(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, logger, module = make_connection(monkeypatch)
        module.port.inbox.extend(module.wire._frame(MSG_STATUS, 0, b"short"))
        module.port.inbox.extend(module.wire._frame(MSG_STATUS, 0,
                                                    status_payload(event_counter=9)))
        conn._handle_read(1.0)
        assert conn.status["event_counter"] == 9
        assert logger.messages == [("warning", "BMCU BMCU_1: rejected packet 0x90: invalid "
                                               "status payload length 5")]


class TestBMCUConnectionComplete:
    def test_only_an_expected_type_completes(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, *_ = make_connection(monkeypatch)
        pending = bmcu_module._PendingRequest(9, (MSG_STATUS,), reactor.completion())
        conn._pending[9] = pending
        conn._complete(9, MSG_ACK, "ack")
        assert pending.result is None
        conn._complete(8, MSG_STATUS, "other id")
        assert pending.result is None
        conn._complete(9, MSG_STATUS, "status")
        assert pending.result == ("ok", "status")


class TestBMCUConnectionHandlePacket:
    def test_hello_ack_resets_the_rx_sequence(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, *_ = make_connection(monkeypatch)
        pending = bmcu_module._PendingRequest(50, (bmcu_module.MSG_HELLO_ACK,),
                                              reactor.completion())
        conn._pending[50] = pending
        conn._handle_packet(bmcu_module.MSG_HELLO_ACK, 3, 50, hello_payload())
        assert conn._last_rx_seq == 3
        assert pending.result is not None and pending.result[1]["session_id"] == SESSION

    def test_replayed_frame_is_dropped(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch)
        last = conn._last_rx_seq
        assert last is not None
        conn._handle_packet(MSG_STATUS, last, 0, status_payload(event_counter=77))
        assert conn.status["event_counter"] != 77

    def test_ack_with_a_wrong_echo_is_rejected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, logger, module = make_connection(monkeypatch)
        _inject(conn, module, MSG_ACK, 5, ack_payload(6))
        assert logger.messages == [("warning", "BMCU BMCU_1: rejected packet 0xB0: ACK "
                                               "command id mismatch")]

    def test_ack_without_a_waiter_is_ignored(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, logger, module = make_connection(monkeypatch)
        _inject(conn, module, MSG_ACK, 5, ack_payload(5))
        assert logger.messages == []

    def test_error_without_a_waiter_is_debug(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, logger, module = make_connection(monkeypatch)
        _inject(conn, module, bmcu_module.MSG_ERROR, 0, error_payload(2, 35, 9))
        assert logger.messages == [("debug", "BMCU BMCU_1: error 35 on channel 2 (details 9)")]

    def test_status_updates_the_cache_and_notifies(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        seen = Recorder()
        conn.status_callback = seen
        _inject(conn, module, MSG_STATUS, 0, status_payload(event_counter=5))
        assert conn.status["event_counter"] == 5
        assert seen.last_args[0]["event_counter"] == 5

    def test_status_of_another_session_drops_the_link(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, logger, module = make_connection(monkeypatch)
        seen = Recorder()
        conn.status_callback = seen
        _inject(conn, module, MSG_STATUS, 0, status_payload(session=SESSION + 1))
        assert conn.connected is False
        assert seen.called is False
        assert logger.messages[0] == ("warning", "BMCU BMCU_1: session changed without a "
                                                 "new HELLO, reconnecting")

    def test_status_before_a_session_is_accepted(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch)
        conn._session_id = 0
        conn._handle_packet(MSG_STATUS, 10_000, 0, status_payload(session=55))
        assert conn.status["session_id"] == 55

    def test_snapshot(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        _inject(conn, module, bmcu_module.MSG_SNAPSHOT, 0,
                snapshot_payload(status_payload(event_counter=12), (False,) * 4))
        assert conn.status["event_counter"] == 12
        assert [c["valid"] for c in conn.calibration] == [False] * 4

    def test_op_result_is_kept(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        _inject(conn, module, bmcu_module.MSG_OP_RESULT, 33, op_result_payload(33))
        assert conn.last_op is not None and conn.last_op["op_id"] == 33

    def test_calibration_replaces_one_channel(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        _inject(conn, module, bmcu_module.MSG_CALIBRATION, 0, calibration_payload(1, False))
        assert [c["valid"] for c in conn.calibration] == [True, False, True, True]

    def test_calibration_without_a_snapshot_is_not_stored(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch)
        conn.calibration = []
        conn._handle_packet(bmcu_module.MSG_CALIBRATION, 10_000, 0, calibration_payload(1))
        assert conn.calibration == []

    def test_slot_info_and_raw_replies_complete(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, _logger, module = make_connection(monkeypatch)
        slot = bmcu_module._PendingRequest(60, (bmcu_module.MSG_SLOT_INFO,), reactor.completion())
        pong = bmcu_module._PendingRequest(61, (bmcu_module.MSG_PONG,), reactor.completion())
        conn._pending.update({60: slot, 61: pong})
        _inject(conn, module, bmcu_module.MSG_SLOT_INFO, 60, pack_slot(0, "010203", "x", 0, 0, ""))
        _inject(conn, module, bmcu_module.MSG_PONG, 61, b"echo")
        assert slot.result is not None and slot.result[1]["color"] == "010203"
        assert pong.result == ("ok", b"echo")

    def test_jam_is_a_warning(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, logger, module = make_connection(monkeypatch)
        _inject(conn, module, bmcu_module.MSG_JAM, 0, b"\x01\x02")
        assert logger.messages == [("warning", "BMCU BMCU_1: jam reported (0102)")]

    def test_events_are_debug(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, logger, module = make_connection(monkeypatch)
        _inject(conn, module, bmcu_module.MSG_STATE_CHANGED, 0, b"\x0a")
        _inject(conn, module, bmcu_module.MSG_MOTION_DONE, 0, b"")
        assert logger.messages == [("debug", "BMCU BMCU_1: event 0xA0 0a"),
                                   ("debug", "BMCU BMCU_1: event 0xA1 ")]

    def test_unknown_message_is_debug(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, logger, module = make_connection(monkeypatch)
        _inject(conn, module, 0x7E, 0, b"")
        assert logger.messages == [("debug", "BMCU BMCU_1: unknown message 0x7E")]


class TestBMCUConnectionNotifyStatus:
    def test_no_callback(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, logger, _module = make_connection(monkeypatch)
        conn._notify_status({})
        assert logger.messages == []

    def test_callback_failure_is_an_error_with_its_traceback(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, logger, _module = make_connection(monkeypatch)
        conn.status_callback = Recorder(raises=RuntimeError("lane broke"))
        conn._notify_status({})
        assert len(logger.messages) == 1
        level, message = logger.messages[0]
        assert level == "error"
        assert message.startswith("BMCU BMCU_1: status callback error: lane broke\nTraceback")


class TestBMCUConnectionConnected:
    def test_follows_the_handshake(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch, connect=False)
        assert conn.connected is False
        conn.connect()
        assert conn.connected is True
        conn.disconnect()
        assert conn.connected is False


class TestBMCUConnectionPortOpen:
    def test_open_during_the_handshake_only_ready_after(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch, connect=False)
        seen: List[Any] = []
        real = module.wire.reply

        def reply(msg_type: int, seq: int, cmd_id: int, payload: bytes) -> List[bytes]:
            seen.append((conn.port_open, conn.connected))
            return real(msg_type, seq, cmd_id, payload)
        module.wire.reply = reply  # type: ignore[method-assign]
        conn.connect()
        assert seen[0] == (True, False)
        assert (conn.port_open, conn.connected) == (True, True)


def _status_conn(monkeypatch: pytest.MonkeyPatch) -> BMCUConnection:
    """A connected link whose cache holds channel 3 in distinct, non-default states."""
    conn, *_ = make_connection(monkeypatch)
    conn.status = parse_status(status_payload(
        route=[0, 0, ROUTE_UNCERTAIN, 0], motion=[0, 0, MOTION_ON_USE, 0],
        present=[0, 0, 1, 0], buffer_pct=[0, 0, 61, 0], meters=[0.0, 0.0, 2.5, 0.0],
        cal_mask=0b0100))
    return conn


class TestBMCUConnectionChannelPresent:
    def test_from_the_status(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn = _status_conn(monkeypatch)
        assert (conn.channel_present(2), conn.channel_present(1)) == (True, False)

    def test_without_a_status(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch, connect=False)
        assert conn.channel_present(2) is False


class TestBMCUConnectionChannelRoute:
    def test_from_the_status(self, monkeypatch: pytest.MonkeyPatch) -> None:
        assert _status_conn(monkeypatch).channel_route(2) == ROUTE_UNCERTAIN

    def test_without_a_status(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch, connect=False)
        assert conn.channel_route(2) == ROUTE_EMPTY


class TestBMCUConnectionChannelMotion:
    def test_from_the_status(self, monkeypatch: pytest.MonkeyPatch) -> None:
        assert _status_conn(monkeypatch).channel_motion(2) == MOTION_ON_USE

    def test_without_a_status(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch, connect=False)
        assert conn.channel_motion(2) == MOTION_IDLE


class TestBMCUConnectionChannelBufferPct:
    def test_from_the_status(self, monkeypatch: pytest.MonkeyPatch) -> None:
        assert _status_conn(monkeypatch).channel_buffer_pct(2) == 61

    def test_without_a_status(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch, connect=False)
        assert conn.channel_buffer_pct(2) == 0


class TestBMCUConnectionChannelMeters:
    def test_from_the_status(self, monkeypatch: pytest.MonkeyPatch) -> None:
        assert _status_conn(monkeypatch).channel_meters(2) == 2.5

    def test_without_a_status(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch, connect=False)
        assert conn.channel_meters(2) == 0.0


class TestBMCUConnectionChannelCalibrated:
    def test_from_the_mask(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn = _status_conn(monkeypatch)
        assert (conn.channel_calibrated(2), conn.channel_calibrated(1)) == (True, False)

    def test_without_a_status(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch, connect=False)
        assert conn.channel_calibrated(0) is False


def _sent_after(module: FakeSerialModule, action: Any) -> List[Any]:
    """
    :return list: (msg_type, payload) of every frame the action sent
    """
    module.wire.received.clear()
    action()
    return [(item[0], item[3]) for item in module.wire.received]


class TestBMCUConnectionRefresh:
    def test_returns_a_fresh_status(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        module.wire.buffer_pct[1] = 77
        revision = conn.status_revision
        assert _sent_after(module, conn.refresh) == [(MSG_GET_STATUS, b"")]
        assert conn.status["buffer_pct"][1] == 77
        assert conn.status_revision == revision + 1


class TestBMCUConnectionSetMotion:
    def test_payload(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        assert _sent_after(module, lambda: conn.set_motion(2, MOTION_ON_USE)) == [
            (MSG_SET_MOTION, bytes([2, MOTION_ON_USE]))]
        assert module.wire.motion[2] == MOTION_ON_USE


class TestBMCUConnectionMarkLoaded:
    def test_payload(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        assert _sent_after(module, lambda: conn.mark_loaded(1)) == [(MSG_MARK_LOADED, b"\x01")]
        assert module.wire.route[1] == ROUTE_LOADED


class TestBMCUConnectionMarkUnloaded:
    def test_payload(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        module.wire.route[3] = ROUTE_LOADED
        assert _sent_after(module, lambda: conn.mark_unloaded(3)) == [
            (MSG_MARK_UNLOADED, b"\x03")]
        assert module.wire.route[3] == ROUTE_EMPTY


class TestBMCUConnectionStopAll:
    def test_payload(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        module.wire.motion = [MOTION_ON_USE] * 4
        assert _sent_after(module, conn.stop_all) == [(MSG_STOP_ALL, b"")]
        assert module.wire.motion == [MOTION_IDLE] * 4


class TestBMCUConnectionResetError:
    def test_payload(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        assert _sent_after(module, conn.reset_error) == [(MSG_RESET_ERROR, b"")]


class TestBMCUConnectionAbortOperation:
    def test_payload(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        assert _sent_after(module, conn.abort_operation) == [(bmcu_module.MSG_ABORT_OP, b"")]


class TestBMCUConnectionQueryOperation:
    def test_returns_the_record(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        module.wire.finished_ops[77] = op_result_payload(77, measured_mm=12.0)
        sent = _sent_after(module, lambda: conn.query_operation(77))
        assert sent == [(MSG_GET_OP_RESULT, struct.pack("<I", 77))]
        assert conn.last_op is not None and conn.last_op["measured_mm"] == 12.0

    def test_unknown_operation_times_out(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch)
        with pytest.raises(BMCUTimeoutError):
            conn.query_operation(55, 0.2)


class TestBMCUConnectionRuntimeSync:
    def test_stored_payload(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        assert _sent_after(module, conn.runtime_sync) == [
            (MSG_RUNTIME_SYNC, default_runtime_payload())]

    def test_given_payload(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        assert _sent_after(module, lambda: conn.runtime_sync(b"\x01" * 63)) == [
            (MSG_RUNTIME_SYNC, b"\x01" * 63)]
        assert conn.runtime_payload == default_runtime_payload()

    def test_without_settings(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        conn.runtime_payload = None
        module.wire.received.clear()
        with pytest.raises(BMCUError, match="^BMCU BMCU_1: runtime settings were not set$"):
            conn.runtime_sync()
        assert module.wire.received == []


class TestBMCUConnectionSetSlot:
    def test_returns_what_the_unit_stored(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        result = conn.set_slot(1, "00FF00", "lane2", 190, 220, "PLA")
        assert module.wire.slots == [pack_slot(1, "00FF00", "lane2", 190, 220, "PLA")]
        assert (result["channel"], result["color"], result["material"]) == (1, "00FF00", "PLA")

    def test_bad_color_sends_nothing(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        with pytest.raises(ValueError):
            conn.set_slot(1, "nope", "lane2", 0, 0, "")
        assert module.wire.slots == []


class TestBMCUConnectionStartFeed:
    @pytest.mark.parametrize("msg_type, op_type", [(MSG_FEED_DISTANCE, OP_FEED_DISTANCE),
                                                   (MSG_FEED_TO_CONTACT, OP_FEED_TO_CONTACT)])
    def test_starts_the_feed(self, monkeypatch: pytest.MonkeyPatch, msg_type: int,
                             op_type: int) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        op_id = conn.start_feed(msg_type, 1, 60.0, 82, 5000)
        assert module.wire.sent(msg_type) == [(msg_type, 4, op_id, pack_feed(1, 60.0, 82, 5000))]
        assert module.wire.running_op is not None
        assert module.wire.running_op["op_type"] == op_type

    @pytest.mark.parametrize("msg_type, label", [(MSG_FEED_DISTANCE, "feed distance"),
                                                 (MSG_FEED_TO_CONTACT, "feed to contact")])
    def test_names_the_feed_when_unacknowledged(self, monkeypatch: pytest.MonkeyPatch,
                                                msg_type: int, label: str) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        module.wire.silent = [msg_type]
        with pytest.raises(BMCUTimeoutError,
                           match=f"^BMCU BMCU_1: {label} start was not acknowledged$"):
            conn.start_feed(msg_type, 0, 60.0, 82, 5000)

    def test_out_of_range_sends_nothing(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        module.wire.received.clear()
        with pytest.raises(ValueError):
            conn.start_feed(MSG_FEED_DISTANCE, 0, 2.0, 82, 5000)
        assert module.wire.received == []


class TestBMCUConnectionStartChannelRetract:
    def test_starts_the_retract(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        op_id = conn.start_channel_retract(3)
        assert module.wire.sent(MSG_CHANNEL_RETRACT) == [(MSG_CHANNEL_RETRACT, 4, op_id, b"\x03")]

    def test_unacknowledged(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        module.wire.silent = [MSG_CHANNEL_RETRACT]
        with pytest.raises(BMCUTimeoutError,
                           match="^BMCU BMCU_1: channel retract start was not acknowledged$"):
            conn.start_channel_retract(0)


class TestBMCUConnectionStartAutoCalibration:
    @pytest.mark.parametrize("mask", [1, 15])
    def test_starts_the_calibration(self, monkeypatch: pytest.MonkeyPatch, mask: int) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        conn.start_auto_calibration(mask)
        assert module.wire.sent(MSG_CAL_AUTO_START)[0][3] == bytes([mask])

    @pytest.mark.parametrize("mask", [0, 16])
    def test_mask_range(self, monkeypatch: pytest.MonkeyPatch, mask: int) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        module.wire.received.clear()
        with pytest.raises(ValueError, match=r"^calibration channel mask must be within 1\.\.15$"):
            conn.start_auto_calibration(mask)
        assert module.wire.received == []

    def test_unacknowledged(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        module.wire.silent = [MSG_CAL_AUTO_START]
        with pytest.raises(BMCUTimeoutError,
                           match="^BMCU BMCU_1: buffer calibration start was not acknowledged$"):
            conn.start_auto_calibration(1)


class TestBMCUConnectionStartOperation:
    def test_returns_the_op_id_once_acknowledged(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        op_id = conn.start_operation(MSG_CHANNEL_RETRACT, b"\x02", "x")
        assert op_id == 5
        assert module.wire.sent(MSG_CHANNEL_RETRACT) == [(MSG_CHANNEL_RETRACT, 4, 5, b"\x02")]
        assert conn._pending == {}

    def test_an_immediate_result_is_kept(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        module.wire.op_script = [{"state": OP_STATE_FAILED, "reason": 7}]
        op_id = conn.start_operation(MSG_CHANNEL_RETRACT, b"\x02", "x")
        assert conn.last_op is not None
        assert (conn.last_op["op_id"], conn.last_op["reason"]) == (op_id, "busy")

    def test_not_connected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, *_ = make_connection(monkeypatch, connect=False)
        with pytest.raises(BMCUError, match="^BMCU BMCU_1 not connected$"):
            conn.start_operation(MSG_CHANNEL_RETRACT, b"\x00", "x")

    def test_not_acknowledged_names_the_label(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        module.wire.silent = [MSG_CHANNEL_RETRACT]
        with pytest.raises(BMCUTimeoutError,
                           match="^BMCU BMCU_1: my move start was not acknowledged$"):
            conn.start_operation(MSG_CHANNEL_RETRACT, b"\x00", "my move")
        assert conn._pending == {}

    def test_refused(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        module.wire.refuse = {MSG_FEED_DISTANCE: 7}
        with pytest.raises(BMCUError, match="^BMCU BMCU_1: command rejected, error 7$"):
            conn.start_operation(MSG_FEED_DISTANCE, pack_feed(0, 60.0, 82, 5000), "x")


class TestBMCUConnectionWaitForOp:
    def test_result_already_in(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        module.wire.op_script = [{"state": OP_STATE_DONE, "reason": 1, "measured_mm": 60.0}]
        op_id = conn.start_feed(MSG_FEED_DISTANCE, 0, 60.0, 82, 5000)
        result = conn.wait_for_op(op_id, 5.0)
        assert (result["op_id"], result["ok"], result["reason"], result["measured_mm"],
                result["interrupted"]) == (op_id, True, "target", 60.0, False)

    def test_result_arrives_while_waiting(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, _logger, module = make_connection(monkeypatch)
        op_id = conn.start_feed(MSG_FEED_DISTANCE, 0, 60.0, 82, 5000)
        pauses: List[float] = []

        def on_pause(now: float) -> None:
            pauses.append(now)
            if len(pauses) == 3:
                module.port.unsolicited.append(module.wire.finish_op(OP_STATE_DONE, 1, 60.0))
        reactor.on_pause = on_pause
        result = conn.wait_for_op(op_id, 5.0)
        assert (result["ok"], result["interrupted"]) == (True, False)
        assert len(pauses) >= 3

    def test_result_found_by_querying(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, _logger, module = make_connection(monkeypatch)
        op_id = conn.start_feed(MSG_FEED_DISTANCE, 0, 60.0, 82, 5000)
        # The firmware finished the operation but its OP_RESULT frame was lost.
        module.wire.finished_ops[op_id] = op_result_payload(op_id, OP_FEED_DISTANCE,
                                                            measured_mm=59.0)
        conn.last_op = None
        sent_before = len(module.wire.sent(MSG_GET_OP_RESULT))
        result = conn.wait_for_op(op_id, 5.0)
        assert (result["measured_mm"], result["interrupted"]) == (59.0, False)
        assert len(module.wire.sent(MSG_GET_OP_RESULT)) == sent_before + 1

    def test_query_without_an_answer_keeps_waiting_until_the_timeout(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, _logger, module = make_connection(monkeypatch)
        op_id = conn.start_feed(MSG_FEED_DISTANCE, 0, 60.0, 82, 5000)
        start = reactor.monotonic()
        with pytest.raises(BMCUTimeoutError,
                           match=f"^BMCU BMCU_1: operation {op_id} did not finish in 3s$"):
            conn.wait_for_op(op_id, 3.0)
        assert reactor.monotonic() >= start + 3.0
        assert len(module.wire.sent(MSG_GET_OP_RESULT)) >= 2

    def test_a_query_answering_another_op_is_ignored(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, _logger, module = make_connection(monkeypatch)
        op_id = conn.start_feed(MSG_FEED_DISTANCE, 0, 60.0, 82, 5000)
        # A firmware answering GET_OP_RESULT with an older operation's record.
        module.wire.finished_ops[op_id] = op_result_payload(op_id - 1)
        with pytest.raises(BMCUTimeoutError):
            conn.wait_for_op(op_id, 1.5)

    def test_interrupt_aborts_once(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        op_id = conn.start_feed(MSG_FEED_TO_CONTACT, 0, 900.0, 82, 100000)
        readings = [False, False, True, True, True]
        result = conn.wait_for_op(op_id, 5.0, interrupt=lambda: readings.pop(0))
        assert (result["state"], result["reason"], result["interrupted"]) == (
            OP_STATE_ABORTED, "aborted", True)
        assert len(module.wire.sent(bmcu_module.MSG_ABORT_OP)) == 1
        assert readings == [True, True]

    def test_failed_abort_is_debug_and_the_wait_continues(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, logger, module = make_connection(monkeypatch)
        op_id = conn.start_feed(MSG_FEED_TO_CONTACT, 0, 900.0, 82, 100000)
        module.wire.refuse = {bmcu_module.MSG_ABORT_OP: 7}
        reactor.on_pause = lambda now: (
            module.port.unsolicited.append(module.wire.finish_op(OP_STATE_DONE, 10, 400.0))
            if module.wire.running_op is not None else None)
        result = conn.wait_for_op(op_id, 5.0, interrupt=lambda: True)
        assert (result["reason"], result["interrupted"]) == ("contact", True)
        assert logger.messages == [("debug", "BMCU BMCU_1: abort failed: BMCU BMCU_1: "
                                             "command rejected, error 7")]

    def test_link_drop_while_waiting(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, reactor, _logger, module = make_connection(monkeypatch)
        op_id = conn.start_feed(MSG_FEED_DISTANCE, 0, 60.0, 82, 5000)
        reactor.on_pause = lambda now: conn.disconnect()
        with pytest.raises(BMCUError, match="^BMCU BMCU_1: link dropped while waiting for an "
                                            "operation$"):
            conn.wait_for_op(op_id, 5.0)


class TestBMCUConnectionStopChannel:
    def test_idle_channel(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        module.wire.motion[1] = MOTION_ON_USE
        module.wire.received.clear()
        conn.stop_channel(1)
        assert [item[0] for item in module.wire.received] == [MSG_GET_STATUS, MSG_SET_MOTION,
                                                              MSG_GET_STATUS]
        assert module.wire.motion[1] == MOTION_IDLE

    def test_aborts_an_operation_on_that_channel(self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        conn.start_feed(MSG_FEED_DISTANCE, 2, 60.0, 82, 5000)
        module.wire.received.clear()
        conn.stop_channel(2)
        assert [item[0] for item in module.wire.received] == [
            MSG_GET_STATUS, bmcu_module.MSG_ABORT_OP, MSG_GET_STATUS, MSG_SET_MOTION,
            MSG_GET_STATUS]

    def test_leaves_an_operation_on_another_channel(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        conn, _reactor, _logger, module = make_connection(monkeypatch)
        conn.start_feed(MSG_FEED_DISTANCE, 0, 60.0, 82, 5000)
        module.wire.received.clear()
        conn.stop_channel(2)
        assert bmcu_module.MSG_ABORT_OP not in [item[0] for item in module.wire.received]
        assert module.wire.running_op is not None

    def test_channel_that_does_not_stop(self, monkeypatch: pytest.MonkeyPatch) -> None:
        wire = _StuckMotionWire()
        conn, *_ = make_connection(monkeypatch, wire=wire)
        # Set after connect: HELLO stops every channel, as the firmware does.
        wire.motion[3] = MOTION_ON_USE
        with pytest.raises(BMCUError, match="^BMCU BMCU_1: channel 4 did not stop$"):
            conn.stop_channel(3)


# Unit: banners and setup

class TestBmcuLogo:
    def test_ready_banner(self) -> None:
        logo = bmcu_module._bmcu_logo("BMCU_1")
        assert logo.startswith("<span class=success--text>R  +")
        assert logo.endswith("</span>\n   BMCU_1\n")
        assert [line[0] for line in logo.split("</span>")[0].splitlines()[:1]] == ["<"]
        body = logo.split(">", 1)[1].split("</span>")[0].splitlines()
        assert [line[0] for line in body] == list("READY")
        assert body[3].count("O") == 4


class TestBmcuLogoError:
    def test_error_banner(self) -> None:
        logo = bmcu_module._bmcu_logo_error("BMCU_2")
        assert logo.startswith("<span class=error--text>E  +")
        assert logo.endswith("</span>\n   BMCU_2\n")
        body = logo.split(">", 1)[1].split("</span>")[0].splitlines()
        assert [line[0] for line in body] == list("ERROR")
        assert "X ERROR" in body[3]


class TestAfcBMCUInit:
    def test_defaults(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False, connect_handler=False)
        unit = rig.unit
        assert (unit.type, unit.name, unit.stepperless_drive) == ("BMCU", "BMCU_1", True)
        assert (unit.serial_port, unit.baud_rate, unit.firmware_check) == (
            "/dev/ttyACM0", 115200, True)
        assert (unit.load_speed, unit.pull_speed, unit.pull_speed_end) == (80.0, 80.0, 12.0)
        assert (unit.load_pressure_pct, unit.jam_timeout,
                unit.before_pullback_target_pct) == (82, 20.0, 40)
        assert (unit.unload_retract, unit.autoload_length) == (200.0, 120.0)
        assert (unit.system_led_color, unit._system_led_rgb) == ("FFFFFF", (255, 255, 255))
        assert (unit.load_contact_pct, unit.feed_timeout, unit.bowden_overshoot,
                unit.unload_timeout, unit._unit_load_to_hub) == (82, 100.0, 100.0, 60.0, None)
        assert (unit._conn, unit._slot_map, unit._operation_active,
                unit._prev_states_stale, unit._first_connect_pending) == (
            None, {}, False, False, False)
        assert unit.logo == bmcu_module._bmcu_logo("BMCU_1")
        assert unit.logo_error == bmcu_module._bmcu_logo_error("BMCU_1")

    def test_parked_swap_state_starts_empty(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False, connect_handler=False)
        unit = rig.unit
        assert (unit._operation_holds, unit._parked_swap_held, unit._parked_swap_tail,
                unit._parked_swap_aborted, unit._parked_swap_running,
                unit._parked_swap_prestaged) == (0, set(), {}, set(), set(), {})
        assert unit._unstaged_queued == []
        assert (unit._unstaged, unit._unstaged_read, unit._unstaged_saved,
                unit._unstaged_retries, unit._unstaged_thread,
                unit._unstaged_queue.qsize()) == (set(), False, [], 0, None, 0)

    def test_registers_the_commands_and_the_disconnect_handler(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False, connect_handler=False)
        unit = rig.unit
        registered = rig.printer._gcode.register_mux_command
        assert [call[0][:3] for call in registered.calls] == [  # type: ignore[attr-defined]
            ("AFC_BMCU_STATUS", "UNIT", "BMCU_1"),
            ("AFC_BMCU_CALIBRATE_BUFFER", "UNIT", "BMCU_1"),
            ("AFC_BMCU_STOP", "UNIT", "BMCU_1")]
        assert [call[1]["desc"] for call in registered.calls] == [  # type: ignore[attr-defined]
            unit.cmd_AFC_BMCU_STATUS_help, unit.cmd_AFC_BMCU_CALIBRATE_BUFFER_help,
            unit.cmd_AFC_BMCU_STOP_help]
        assert rig.printer._event_handlers["klippy:disconnect"] == [
            unit._handle_klippy_disconnect]

    def test_configured_values(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False, connect_handler=False, values={
            "baud_rate": 230400, "firmware_check": False, "load_speed": 60.0,
            "pull_speed": 50.0, "pull_speed_end": 8.0, "load_pressure_pct": 90,
            "jam_timeout": 30.0, "before_pullback_target_pct": 30, "unload_retract": 120.0,
            "autoload_length": 90.0, "system_led_color": "#102030",
            "load_contact_pct": 70, "feed_timeout": 50.0, "bowden_overshoot": 20.0,
            "unload_timeout": 45.0, "load_to_hub": True})
        unit = rig.unit
        assert (unit.baud_rate, unit.firmware_check, unit.load_speed, unit.pull_speed,
                unit.pull_speed_end, unit.load_pressure_pct, unit.jam_timeout,
                unit.before_pullback_target_pct, unit.unload_retract,
                unit.autoload_length) == (230400, False, 60.0, 50.0, 8.0, 90, 30.0, 30, 120.0,
                                          90.0)
        assert unit._system_led_rgb == (16, 32, 48)
        assert (unit.load_contact_pct, unit.feed_timeout, unit.bowden_overshoot,
                unit.unload_timeout, unit._unit_load_to_hub) == (70, 50.0, 20.0, 45.0, True)

    def test_bad_led_color_is_a_config_error(self, monkeypatch: pytest.MonkeyPatch) -> None:
        with pytest.raises(configparser.Error,
                           match=r"^\[AFC_BMCU BMCU_1\] system_led_color: color must be "
                                 "RRGGBB, got 'blue'$"):
            make_unit(monkeypatch, connected=False, connect_handler=False,
                      values={"system_led_color": "blue"})

    def test_serial_port_is_required(self, monkeypatch: pytest.MonkeyPatch) -> None:
        from tests.conftest import MockAFC, MockConfig, MockPrinter
        printer = MockPrinter(afc=MockAFC())
        config = MockConfig(name="AFC_BMCU BMCU_1", printer=printer, values={})
        with pytest.raises(configparser.Error, match="serial_port"):
            afcBMCU(config)


class TestLoadConfigPrefix:
    def test_builds_the_unit(self) -> None:
        from tests.conftest import MockAFC, MockConfig, MockPrinter
        printer = MockPrinter(afc=MockAFC())
        config = MockConfig(name="AFC_BMCU Left", printer=printer,
                            values={"serial_port": "/dev/ttyACM1"})
        unit = load_config_prefix(config)
        assert isinstance(unit, afcBMCU)
        assert (unit.name, unit.serial_port) == ("Left", "/dev/ttyACM1")


class TestAfcBMCUHandleConnect:
    def test_maps_lanes_and_clears_the_load_state(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False, connect_handler=False,
                        lanes=(("left", 2), ("right", 4)))
        for lane in rig.lanes:
            lane._load_state = True
        rig.unit.handle_connect()
        assert rig.unit._slot_map == {"left": 1, "right": 3}
        assert [lane._load_state for lane in rig.lanes] == [False, False]
        assert rig.afc.units["BMCU_1"] is rig.unit
        assert rig.unit.hub_obj is rig.hub
        assert rig.unit.extruder_obj is rig.extruder


class TestAfcBMCUHandleReady:
    def test_seeds_the_hub_and_queues_the_connect(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.lane("lane2").tool_loaded = True
        rig.unit.handle_ready()
        assert [lane._load_state for lane in rig.lanes] == [False, True, False, False]
        assert rig.unit._first_connect_pending is True
        assert rig.reactor.callbacks == [(rig.unit._deferred_connect, None)]


class TestAfcBMCUHandleKlippyDisconnect:
    def test_closes_the_link_for_good(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        conn = connection_of(rig)
        rig.unit._handle_klippy_disconnect()
        assert rig.unit._conn is None
        assert conn.reconnect_enabled is False
        assert rig.module.port.closed is True  # type: ignore[union-attr]

    def test_without_a_link(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._handle_klippy_disconnect()
        assert rig.unit._conn is None

    def test_a_failing_disconnect_is_ignored(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        connection_of(rig).disconnect = Recorder(raises=OSError("x"))  # type: ignore
        rig.unit._handle_klippy_disconnect()
        assert rig.unit._conn is None


class TestAfcBMCURuntimePayload:
    def test_defaults(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        assert rig.unit._runtime_payload() == default_runtime_payload()

    def test_one_channel_override(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False, values={"unload_retract": 150.0})
        values = struct.unpack("<14f3B4B", rig.unit._runtime_payload((2, 35.0)))
        assert values[6:10] == pytest.approx((0.15, 0.15, 0.035, 0.15))

    def test_a_prepared_channel_keeps_its_length(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False, values={"unload_retract": 150.0})
        rig.unit._parked_swap_lengths[0] = 1000.0
        values = struct.unpack("<14f3B4B", rig.unit._runtime_payload())
        assert values[6:10] == pytest.approx((1.0, 0.15, 0.15, 0.15))
        values = struct.unpack("<14f3B4B", rig.unit._runtime_payload((2, 35.0)))
        assert values[6:10] == pytest.approx((1.0, 0.15, 0.035, 0.15))
        # an override of the prepared channel itself wins
        values = struct.unpack("<14f3B4B", rig.unit._runtime_payload((0, 35.0)))
        assert values[6:10] == pytest.approx((0.035, 0.15, 0.15, 0.15))


class TestAfcBMCUMakeConnection:
    def test_link_carries_the_unit_settings(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False,
                        values={"baud_rate": 57600, "firmware_check": False})
        conn = rig.unit._make_connection()
        assert (conn._serial_port, conn._baud_rate, conn._name, conn._firmware_check) == (
            "/dev/ttyACM0", 57600, "BMCU_1", False)
        assert conn.runtime_payload == rig.unit._runtime_payload()
        assert conn.connected is False


class TestAfcBMCUDeferredConnect:
    def test_first_attempt(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        install_serial(monkeypatch, FakeSerialModule())
        rig.unit._first_connect_pending = True
        rig.unit._deferred_connect(0.0)
        assert connection_of(rig).connected is True
        assert rig.unit._first_connect_pending is False
        assert rig.logger.messages == [
            ("info", f"BMCU BMCU_1: connected on /dev/ttyACM0, firmware 1.0.4, session "
                     f"{SESSION}")]
        assert rig.reactor.callbacks == [(rig.unit._push_all_slots, None)]

    def test_retries_then_connects(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        module = FakeSerialModule(open_error=OSError("no such device"))
        install_serial(monkeypatch, module)
        start = rig.reactor.monotonic()

        def on_pause(now: float) -> None:
            module.open_error = None
        rig.reactor.on_pause = on_pause
        rig.unit._deferred_connect(0.0)
        assert connection_of(rig).connected is True
        assert rig.reactor.pauses[0] == start + 5.0
        assert rig.logger.messages == [
            ("info", "BMCU BMCU_1: serial port not available, retrying in 5s (attempt 1/3)"),
            ("info", f"BMCU BMCU_1: connected on /dev/ttyACM0, firmware 1.0.4, session "
                     f"{SESSION}"),
            ("info", "BMCU BMCU_1: connected on attempt 2")]

    def test_gives_up_and_keeps_watching(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        install_serial(monkeypatch, FakeSerialModule(open_error=OSError("gone")))
        rig.unit._first_connect_pending = True
        rig.unit._deferred_connect(0.0)
        assert rig.unit._conn is None
        assert rig.unit._first_connect_pending is False
        assert rig.logger.messages == [
            ("info", "BMCU BMCU_1: serial port not available, retrying in 5s (attempt 1/3)"),
            ("info", "BMCU BMCU_1: serial port not available, retrying in 10s (attempt 2/3)"),
            ("error", "BMCU BMCU_1: failed to connect at /dev/ttyACM0 after 3 attempts: "
                      "Failed to open BMCU serial port /dev/ttyACM0: gone"),
            ("info", "BMCU BMCU_1: will keep looking for it every 30s")]
        assert rig.reactor.callbacks == [(rig.unit._watch_for_unit,
                                          rig.reactor.monotonic() + 30.0)]


class TestAfcBMCUWatchForUnit:
    def test_already_connected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        conn = rig.unit._conn
        rig.unit._watch_for_unit(0.0)
        assert rig.unit._conn is conn
        assert rig.reactor.callbacks == []

    def test_still_missing_looks_again(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        install_serial(monkeypatch, FakeSerialModule(open_error=OSError("gone")))
        rig.unit._watch_for_unit(0.0)
        assert rig.unit._conn is None
        assert rig.logger.messages == [
            ("debug", "BMCU BMCU_1: still not found: Failed to open BMCU serial port "
                      "/dev/ttyACM0: gone")]
        assert rig.reactor.callbacks == [(rig.unit._watch_for_unit,
                                          rig.reactor.monotonic() + 30.0)]

    def test_found_late(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        install_serial(monkeypatch, FakeSerialModule())
        rig.unit._watch_for_unit(0.0)
        assert connection_of(rig).connected is True
        assert rig.logger.messages[-1] == ("info", "BMCU BMCU_1: found it, connecting late")
        assert rig.reactor.callbacks == [(rig.unit._push_all_slots, None)]

    def test_a_dropped_link_is_replaced(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        old = connection_of(rig)
        old.disconnect()
        rig.unit._watch_for_unit(0.0)
        assert rig.unit._conn is not old
        assert connection_of(rig).connected is True


class TestAfcBMCUFinishConnect:
    def test_without_a_link(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._finish_connect()
        assert rig.reactor.callbacks == []

    def test_wires_the_callbacks_and_baselines_the_lanes(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        conn = connection_of(rig)
        conn.status_callback = None
        conn.reconnect_callback = None
        rig.unit._prev_present.clear()
        rig.unit._finish_connect()
        assert conn.status_callback == rig.unit._on_status
        assert conn.reconnect_callback == rig.unit._on_reconnect
        assert [lane.prep_state for lane in rig.lanes] == [True, True, False, False]
        assert rig.unit._prev_present == {"lane1": True, "lane2": True, "lane3": False,
                                          "lane4": False}
        # A connect only baselines: no lane saw an insert.
        assert [lane.handle_load_runout.called for lane in rig.lanes] == [False] * 4
        assert rig.reactor.callbacks == [(rig.unit._push_all_slots, None)]


class TestAfcBMCUOnReconnect:
    def test_rebaselines_and_repushes_the_slots(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit._on_reconnect()
        assert rig.unit._prev_states_stale is True
        assert rig.logger.messages == [("info", "BMCU BMCU_1: reconnected")]
        assert rig.reactor.callbacks == [(rig.unit._push_all_slots, None)]


class TestAfcBMCUWaitFirstConnect:
    def test_not_pending(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit._wait_first_connect()
        assert (rig.reactor.pauses, rig.logger.messages) == ([], [])

    def test_waits_until_the_connect_finishes(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._first_connect_pending = True
        count: List[float] = []

        def on_pause(now: float) -> None:
            count.append(now)
            if len(count) == 3:
                rig.unit._first_connect_pending = False
        rig.reactor.on_pause = on_pause
        rig.unit._wait_first_connect()
        assert len(rig.reactor.pauses) == 3
        assert rig.logger.messages == [("debug", "BMCU BMCU_1: PREP waiting for the serial "
                                                 "connect")]

    def test_gives_up_at_the_deadline(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._first_connect_pending = True
        start = rig.reactor.monotonic()
        rig.unit._wait_first_connect()
        assert rig.reactor.monotonic() >= start + afcBMCU._PREP_CONNECT_WAIT
        assert rig.unit._first_connect_pending is True
        assert len(rig.logger.messages) == 1


class TestAfcBMCUConnected:
    def test_states(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        conn = connection_of(rig)
        assert rig.unit._connected() is conn
        conn.disconnect()
        assert rig.unit._connected() is None
        rig.unit._conn = None
        assert rig.unit._connected() is None


# Unit: channel bookkeeping

class TestAfcBMCUBuildSlotMap:
    def test_maps_indexes_to_channels(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False, lanes=(("a", 4), ("b", 1)))
        assert rig.unit._build_slot_map() == {"a": 3, "b": 0}

    @pytest.mark.parametrize("index", [0, 5])
    def test_out_of_range_index(self, monkeypatch: pytest.MonkeyPatch, index: int) -> None:
        rig = make_unit(monkeypatch, connected=False, connect_handler=False,
                        lanes=(("a", index),))
        with pytest.raises(configparser.Error) as exc_info:
            rig.unit._build_slot_map()
        assert str(exc_info.value) == (
            f"BMCU BMCU_1: lane 'a' has index {index}, outside this unit's channels 1..4, "
            "fix the lane's unit: value.")

    def test_duplicate_index(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False, connect_handler=False,
                        lanes=(("a", 2), ("b", 2)))
        with pytest.raises(configparser.Error) as exc_info:
            rig.unit._build_slot_map()
        assert str(exc_info.value) == ("BMCU BMCU_1: lanes 'a' and 'b' both map to channel 2, "
                                       "each lane needs a unique index.")


class TestAfcBMCUChannel:
    def test_known_lane(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        assert rig.unit._channel(rig.lane("lane3")) == 2
        assert rig.logger.messages == []

    def test_unknown_lane_warns_once(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False, lanes=(("lane1", 1),))
        stray = FakeLane("stray", 3)
        assert rig.unit._channel(stray) == 0
        assert rig.unit._channel(stray) == 0
        assert rig.logger.messages == [
            ("warning", "BMCU BMCU_1: lane 'stray' is not in this unit's channel map "
                        "['lane1'], defaulting to channel 1; check the unit/lane "
                        "configuration")]


class TestAfcBMCUIsVirtualHub:
    def test_virtual(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        assert rig.unit._is_virtual_hub(rig.lane("lane1")) is True

    def test_real_switch(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False, hub_virtual=False)
        assert rig.unit._is_virtual_hub(rig.lane("lane1")) is False

    def test_hub_without_the_method(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False, hub_virtual=None)
        assert rig.unit._is_virtual_hub(rig.lane("lane1")) is False

    def test_no_hub(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = rig.lane("lane1")
        lane.hub_obj = None
        assert rig.unit._is_virtual_hub(lane) is False


class TestAfcBMCUSetHubState:
    def test_virtual_hub_follows_the_tool(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = rig.lane("lane1")
        lane.tool_loaded = True
        rig.unit._set_hub_state(lane)
        assert lane._load_state is True
        lane.tool_loaded = False
        rig.unit._set_hub_state(lane)
        assert lane._load_state is False

    def test_real_hub_is_left_alone(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False, hub_virtual=False)
        lane = rig.lane("lane1")
        lane.tool_loaded = True
        rig.unit._set_hub_state(lane)
        assert lane._load_state is False

    def test_explicit_state_wins_over_the_tool_flag(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = rig.lane("lane1")
        rig.unit._set_hub_state(lane, True)
        assert lane._load_state is True
        lane.tool_loaded = True
        rig.unit._set_hub_state(lane, False)
        assert lane._load_state is False


class TestAfcBMCUSetReady:
    def test_unstaged(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = rig.lane("lane2")
        rig.unit._set_ready(lane, False)
        assert (lane.loaded_to_hub, rig.unit._unstaged) == (True, {"lane2"})

    def test_staged(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = rig.lane("lane2")
        rig.unit._unstaged = {"lane1", "lane2"}
        rig.unit._set_ready(lane, True)
        assert (lane.loaded_to_hub, rig.unit._unstaged) == (True, {"lane1"})


class TestAfcBMCUSetNotReady:
    def test_clears_both(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = rig.lane("lane2")
        rig.unit._set_ready(lane, False)
        rig.unit._set_not_ready(lane)
        assert (lane.loaded_to_hub, rig.unit._unstaged) == (False, set())


class TestAfcBMCUIsStaged:
    def test_each_state(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = rig.lane("lane2")
        assert rig.unit._is_staged(lane) is False
        lane.loaded_to_hub = True
        assert rig.unit._is_staged(lane) is True
        rig.unit._unstaged.add("lane2")
        assert rig.unit._is_staged(lane) is False
        lane.loaded_to_hub = False
        assert rig.unit._is_staged(lane) is False


class TestAfcBMCULaneReadyToLoad:
    """
    The lane must read ready to load whenever its channel holds filament. On a virtual hub
    the real AFCLane.load_state, which TOOL_LOAD tests before it loads, is loaded_to_hub;
    these tests read it through the real property.
    """

    def _ready(self, lane: FakeLane) -> bool:
        getter: Any = AFCLane.load_state.fget
        result: bool = getter(lane)
        return result

    def test_after_an_insert_without_staging(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.prep_state = True
        assert self._ready(lane) is False
        rig.unit.prep_post_load(lane)
        assert self._ready(lane) is True
        assert rig.unit._unstaged == {"lane1"}

    def test_after_a_stock_unload(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        assert rig.unit.unit_unload_lane(lane, rig.extruder) is True
        assert self._ready(lane) is True
        # and the next load feeds the whole route again, not the staged length
        lane.tool_loaded = False
        rig.wire.received.clear()
        _arm_load(rig, lane)
        assert rig.unit.unit_load_lane(lane, rig.extruder) is True
        assert rig.wire.sent(MSG_FEED_TO_CONTACT)[0][3] == pack_feed(0, 1060.0, 82, 100000)
        assert rig.unit._unstaged == set()

    def test_after_a_parked_pull_back(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        assert rig.unit.parked_swap_pull_back(lane, rig.extruder, StopScript()) == (True, "")
        assert self._ready(lane) is True

    def test_at_prep_with_filament_in_the_channel(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        rig.unit.system_Test(lane, 0.0, False, False)
        assert self._ready(lane) is True
        assert rig.unit._unstaged == {"lane1"}

    def test_at_prep_a_lane_saved_as_staged_stays_staged(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.loaded_to_hub = True
        rig.unit.system_Test(lane, 0.0, False, False)
        assert (self._ready(lane), rig.unit._unstaged) == (True, set())

    def test_not_ready_without_filament(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane3")
        lane.loaded_to_hub = True
        rig.unit._unstaged.add("lane3")
        rig.unit.system_Test(lane, 0.0, False, False)
        assert (self._ready(lane), rig.unit._unstaged) == (False, set())

    def test_not_ready_after_removal_or_eject(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        rig.unit._set_ready(lane, False)
        rig.unit.on_filament_remove(lane)
        assert (self._ready(lane), rig.unit._unstaged) == (False, set())
        rig.unit._set_ready(lane, False)
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 1}]
        rig.unit.eject_lane(lane)
        assert (self._ready(lane), rig.unit._unstaged) == (False, set())

    def test_a_lane_without_filament_is_not_made_ready_by_prep_post_load(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.prep_state = False
        rig.unit.prep_post_load(lane)
        assert self._ready(lane) is False

    def test_a_staged_lane_is_left_staged_by_prep_post_load(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.prep_state = True
        lane.loaded_to_hub = True
        rig.unit.prep_post_load(lane)
        assert (self._ready(lane), rig.unit._unstaged) == (True, set())

    def test_staging_marks_the_lane_staged(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.prep_state = True
        lane.load_to_hub = True
        rig.unit._unstaged.add("lane1")
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 1, "measured_mm": 60.0}]
        rig.unit.prep_post_load(lane)
        assert (self._ready(lane), rig.unit._unstaged) == (True, set())

    def test_calibration_takes_dist_hub_off_for_an_unstaged_ready_lane(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        rig.unit._set_ready(lane, False)
        lane.sensor_readings = [False, True, True]
        rig.wire.abort_measured_mm = 1012.0
        result = rig.unit._calibrate_bowden_inner(connection_of(rig), lane, rig.hub, 0)
        assert result[2] == 952.0
        assert self._ready(lane) is True


# Unit: the unstaged lanes file

def _filed(monkeypatch: pytest.MonkeyPatch, tmp_path: Any, prep_done: bool = True,
           name: str = "BMCU_1", **kwargs: Any) -> Any:
    """A unit whose AFC variables file is in tmp_path, with AFC's prep done or not."""
    rig = make_unit(monkeypatch, **kwargs)
    rig.afc.VarFile = str(tmp_path / "AFC.var")
    rig.afc.prep_done = prep_done
    rig.unit.name = name
    return rig


def _file_of(tmp_path: Any) -> Any:
    """
    :return Path: the unstaged lanes file beside the variables file
    """
    return tmp_path / "AFC.var.bmcu"


def _written(rig: Any, tmp_path: Any) -> Any:
    """Let the writer thread finish, then read the file back (None when there is none)."""
    rig.unit._join_unstaged_thread()
    path = _file_of(tmp_path)
    if not path.exists():
        return None
    return json.loads(path.read_text())


class TestAfcBMCUUnstagedFile:
    def test_beside_the_variables_file(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.afc.VarFile = "/somewhere/AFC.var"
        assert rig.unit._unstaged_file() == "/somewhere/AFC.var.bmcu"

    @pytest.mark.parametrize("var_file", ["", None])
    def test_no_variables_file(self, monkeypatch: pytest.MonkeyPatch, var_file: Any) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.afc.VarFile = var_file
        assert rig.unit._unstaged_file() is None

    def test_an_afc_without_the_setting(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        del rig.afc.VarFile
        assert rig.unit._unstaged_file() is None


class TestAfcBMCUReadUnstaged:
    def test_round_trip_through_a_real_file(self, monkeypatch: pytest.MonkeyPatch,
                                            tmp_path: Any) -> None:
        first = _filed(monkeypatch, tmp_path, connected=False)
        first.unit._set_ready(first.lane("lane3"), False)
        first.unit._set_ready(first.lane("lane1"), False)
        assert _written(first, tmp_path) == {"BMCU_1": ["lane1", "lane3"]}
        # A restart: a new unit, its lanes' saved loaded_to_hub restored by PREP.
        second = _filed(monkeypatch, tmp_path, prep_done=False, connected=False)
        second.lane("lane1").loaded_to_hub = True
        second.lane("lane3").loaded_to_hub = True
        second.unit._read_unstaged()
        assert second.unit._unstaged == {"lane1", "lane3"}
        assert second.unit._unstaged_saved == ["lane1", "lane3"]
        assert second.unit._unstaged_queued == ["lane1", "lane3"]
        assert (second.unit._is_staged(second.lane("lane1")), second.reactor.callbacks,
                second.logger.messages) == (False, [], [])

    def test_missing_file_is_normal(self, monkeypatch: pytest.MonkeyPatch,
                                    tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path, connected=False)
        rig.unit._read_unstaged()
        assert (rig.unit._unstaged, rig.unit._unstaged_read, rig.logger.messages) == (
            set(), True, [])
        assert _written(rig, tmp_path) is None

    def test_no_variables_file(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.afc.VarFile = None
        rig.unit._read_unstaged()
        assert (rig.unit._unstaged, rig.unit._unstaged_read, rig.logger.messages) == (
            set(), True, [])

    def test_read_only_once(self, monkeypatch: pytest.MonkeyPatch, tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path, connected=False)
        rig.lane("lane1").loaded_to_hub = True
        rig.unit._read_unstaged()
        _file_of(tmp_path).write_text(json.dumps({"BMCU_1": ["lane1"]}))
        rig.unit._read_unstaged()
        assert rig.unit._unstaged == set()

    @pytest.mark.parametrize("content, problem", [
        ("{not json", "Expecting property name enclosed in double quotes: line 1 column 2 "
                      "(char 1)"),
        ('["lane1"]', "'list' object has no attribute 'get'"),
        ('{"BMCU_1": [1]}', "a lane name is not text"),
        ('{"BMCU_1": 5}', "'int' object is not iterable"),
    ])
    def test_malformed_file(self, monkeypatch: pytest.MonkeyPatch, tmp_path: Any, content: str,
                            problem: str) -> None:
        rig = _filed(monkeypatch, tmp_path, connected=False)
        rig.lane("lane1").loaded_to_hub = True
        _file_of(tmp_path).write_text(content)
        rig.unit._read_unstaged()
        assert rig.unit._unstaged == set()
        assert rig.logger.messages == [
            ("warning", f"BMCU BMCU_1: could not read {_file_of(tmp_path)}, taking every lane "
                        f"as staged at the hub: {problem}")]

    def test_unreadable_file(self, monkeypatch: pytest.MonkeyPatch, tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path, connected=False)
        _file_of(tmp_path).mkdir()
        rig.unit._read_unstaged()
        assert rig.unit._unstaged == set()
        assert [level for level, _text in rig.logger.messages] == ["warning"]
        assert rig.logger.messages[0][1].startswith(
            f"BMCU BMCU_1: could not read {_file_of(tmp_path)}, taking every lane as staged "
            "at the hub: ")

    def test_a_stale_name_and_a_lane_no_longer_ready_are_dropped(
            self, monkeypatch: pytest.MonkeyPatch, tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path, connected=False)
        rig.lane("lane1").loaded_to_hub = True
        _file_of(tmp_path).write_text(json.dumps({"BMCU_1": ["lane9", "lane2", "lane1"]}))
        rig.unit._read_unstaged()
        # lane9 is not a lane of this unit, lane2 is not ready any more
        assert rig.unit._unstaged == {"lane1"}
        assert rig.logger.messages == []
        # and the file is brought up to date
        assert _written(rig, tmp_path) == {"BMCU_1": ["lane1"]}

    def test_another_units_entry_is_not_this_units(self, monkeypatch: pytest.MonkeyPatch,
                                                   tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path, connected=False)
        rig.lane("lane1").loaded_to_hub = True
        _file_of(tmp_path).write_text(json.dumps({"BMCU_2": ["lane1"]}))
        rig.unit._read_unstaged()
        assert (rig.unit._unstaged, rig.unit._unstaged_saved) == (set(), [])

    def test_prep_reads_it_before_it_tests_the_first_lane(
            self, monkeypatch: pytest.MonkeyPatch, tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path, prep_done=False)
        for name in ("lane1", "lane2"):
            rig.lane(name).loaded_to_hub = True
        _file_of(tmp_path).write_text(json.dumps({"BMCU_1": ["lane2"]}))
        rig.unit.system_Test(rig.lane("lane1"), 0.0, False, False)
        assert rig.unit._unstaged == {"lane2"}
        assert (rig.unit._is_staged(rig.lane("lane1")),
                rig.unit._is_staged(rig.lane("lane2"))) == (True, False)


class TestAfcBMCUSaveUnstaged:
    def test_a_change_is_written(self, monkeypatch: pytest.MonkeyPatch, tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path, connected=False)
        rig.unit._set_ready(rig.lane("lane2"), False)
        assert (rig.unit._unstaged_queued, rig.unit._unstaged_saved) == (["lane2"], [])
        assert _written(rig, tmp_path) == {"BMCU_1": ["lane2"]}
        # the writer reports back on the reactor
        assert rig.reactor.run_callbacks() == 1
        assert rig.unit._unstaged_saved == ["lane2"]
        rig.unit._set_not_ready(rig.lane("lane2"))
        assert _written(rig, tmp_path) == {"BMCU_1": []}

    def test_a_failed_write_is_written_again_at_the_next_save(
            self, monkeypatch: pytest.MonkeyPatch, tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path / "missing", connected=False)
        rig.unit._set_ready(rig.lane("lane2"), False)
        rig.unit._join_unstaged_thread()
        assert rig.reactor.run_callbacks() == 1
        assert (rig.unit._unstaged_queued, rig.unit._unstaged_saved) == ([], [])
        assert [level for level, _text in rig.logger.messages] == ["error"]
        # the folder appears, the set has not changed: the same names are written now
        (tmp_path / "missing").mkdir()
        rig.unit._set_ready(rig.lane("lane2"), False)
        assert _written(rig, tmp_path / "missing") == {"BMCU_1": ["lane2"]}

    def test_nothing_is_written_when_nothing_changed(self, monkeypatch: pytest.MonkeyPatch,
                                                     tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path, connected=False)
        rig.unit._set_ready(rig.lane("lane2"), True)
        rig.unit._set_not_ready(rig.lane("lane3"))
        assert (rig.unit._unstaged_thread, rig.unit._unstaged_queue.qsize()) == (None, 0)
        rig.unit._set_ready(rig.lane("lane2"), False)
        assert _written(rig, tmp_path) == {"BMCU_1": ["lane2"]}
        _file_of(tmp_path).unlink()
        rig.unit._set_ready(rig.lane("lane2"), False)
        assert _written(rig, tmp_path) is None

    def test_no_variables_file_writes_nothing(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.afc.VarFile = None
        rig.afc.prep_done = True
        rig.unit._set_ready(rig.lane("lane2"), False)
        assert (rig.unit._unstaged, rig.unit._unstaged_saved, rig.unit._unstaged_thread) == (
            {"lane2"}, [], None)

    def test_nothing_is_written_before_prep_is_done(self, monkeypatch: pytest.MonkeyPatch,
                                                    tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path, prep_done=False, connected=False)
        _file_of(tmp_path).write_text(json.dumps({"BMCU_1": ["lane4"]}))
        start = rig.reactor.monotonic()
        rig.unit._set_ready(rig.lane("lane2"), False)
        rig.unit._set_ready(rig.lane("lane3"), False)
        assert (rig.unit._unstaged_thread, rig.unit._unstaged_saved) == (None, [])
        assert json.loads(_file_of(tmp_path).read_text()) == {"BMCU_1": ["lane4"]}
        # one retry is waiting, however many changes there were
        assert rig.reactor.callbacks == [(rig.unit._save_unstaged_retry, start + 1.0)]
        assert rig.unit._unstaged_retries == 600

    def test_an_afc_without_a_prep_flag_is_not_done(self, monkeypatch: pytest.MonkeyPatch,
                                                    tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path, connected=False)
        del rig.afc.prep_done
        rig.unit._set_ready(rig.lane("lane2"), False)
        assert rig.unit._unstaged_thread is None
        assert len(rig.reactor.callbacks) == 1

    def test_one_thread_serves_every_write(self, monkeypatch: pytest.MonkeyPatch,
                                           tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path, connected=False)
        rig.unit._set_ready(rig.lane("lane2"), False)
        thread = rig.unit._unstaged_thread
        rig.unit._set_ready(rig.lane("lane1"), False)
        assert rig.unit._unstaged_thread is thread
        assert (thread.daemon, thread.name) == (True, "afc_bmcu_BMCU_1")
        assert _written(rig, tmp_path) == {"BMCU_1": ["lane1", "lane2"]}

    def test_two_units_share_the_file(self, monkeypatch: pytest.MonkeyPatch,
                                      tmp_path: Any) -> None:
        one = _filed(monkeypatch, tmp_path, connected=False)
        two = _filed(monkeypatch, tmp_path, name="BMCU_2", connected=False)
        one.unit._set_ready(one.lane("lane1"), False)
        _written(one, tmp_path)
        two.unit._set_ready(two.lane("lane4"), False)
        assert _written(two, tmp_path) == {"BMCU_1": ["lane1"], "BMCU_2": ["lane4"]}
        one.unit._set_not_ready(one.lane("lane1"))
        assert _written(one, tmp_path) == {"BMCU_1": [], "BMCU_2": ["lane4"]}


class TestAfcBMCUSaveUnstagedRetry:
    def test_saves_once_prep_is_done(self, monkeypatch: pytest.MonkeyPatch,
                                     tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path, prep_done=False, connected=False)
        rig.unit._set_ready(rig.lane("lane2"), False)
        rig.reactor.callbacks.clear()
        rig.afc.prep_done = True
        rig.unit._save_unstaged_retry(0.0)
        assert (rig.unit._unstaged_retries, rig.reactor.callbacks) == (0, [])
        assert _written(rig, tmp_path) == {"BMCU_1": ["lane2"]}

    def test_looks_again_while_prep_is_not_done(self, monkeypatch: pytest.MonkeyPatch,
                                                tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path, prep_done=False, connected=False)
        rig.unit._set_ready(rig.lane("lane2"), False)
        rig.reactor.callbacks.clear()
        start = rig.reactor.monotonic()
        rig.unit._save_unstaged_retry(0.0)
        assert rig.unit._unstaged_retries == 599
        assert rig.reactor.callbacks == [(rig.unit._save_unstaged_retry, start + 1.0)]
        assert _written(rig, tmp_path) is None

    def test_gives_up_after_the_last_retry(self, monkeypatch: pytest.MonkeyPatch,
                                           tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path, prep_done=False, connected=False)
        rig.unit._set_ready(rig.lane("lane2"), False)
        rig.reactor.callbacks.clear()
        rig.unit._unstaged_retries = 1
        rig.unit._save_unstaged_retry(0.0)
        assert (rig.unit._unstaged_retries, rig.reactor.callbacks) == (0, [])
        # a later change starts the retries again
        rig.unit._set_ready(rig.lane("lane3"), False)
        assert (rig.unit._unstaged_retries, len(rig.reactor.callbacks)) == (600, 1)


class TestAfcBMCUUnstagedWorker:
    def test_writes_in_order_until_the_sentinel(self, monkeypatch: pytest.MonkeyPatch,
                                                tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path, connected=False)
        path = str(_file_of(tmp_path))
        written: List[Any] = []
        rig.unit._write_unstaged = lambda *args: written.append(args)  # type: ignore[method-assign]
        rig.unit._unstaged_queue.put_nowait((path, ["lane1"]))
        rig.unit._unstaged_queue.put_nowait((path, ["lane1", "lane2"]))
        rig.unit._unstaged_queue.put_nowait(rig.unit._unstaged_sentinel)
        rig.unit._unstaged_queue.put_nowait((path, ["never"]))
        rig.unit._unstaged_worker()
        assert written == [(path, ["lane1"]), (path, ["lane1", "lane2"])]
        assert rig.unit._unstaged_queue.qsize() == 1


class TestAfcBMCUWriteUnstaged:
    def test_writes_json_through_a_temporary_file(self, monkeypatch: pytest.MonkeyPatch,
                                                  tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path, connected=False)
        replaced: List[Any] = []
        real_replace = os.replace

        def replace(source: str, target: str) -> None:
            replaced.append((source, target))
            real_replace(source, target)
        monkeypatch.setattr(bmcu_module.os, "replace", replace)
        path = str(_file_of(tmp_path))
        rig.unit._write_unstaged(path, ["lane1", "lane3"])
        assert replaced == [(f"{path}.tmp", path)]
        assert _file_of(tmp_path).read_text() == json.dumps({"BMCU_1": ["lane1", "lane3"]},
                                                            indent=4)
        assert sorted(item.name for item in tmp_path.iterdir()) == ["AFC.var.bmcu"]

    def test_other_units_entries_are_kept(self, monkeypatch: pytest.MonkeyPatch,
                                          tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path, connected=False)
        _file_of(tmp_path).write_text(json.dumps({"BMCU_2": ["lane7"], "BMCU_1": ["old"]}))
        rig.unit._write_unstaged(str(_file_of(tmp_path)), ["lane1"])
        assert json.loads(_file_of(tmp_path).read_text()) == {"BMCU_2": ["lane7"],
                                                              "BMCU_1": ["lane1"]}

    @pytest.mark.parametrize("content", ["{not json", '["lane1"]'])
    def test_a_file_that_cannot_be_used_is_replaced(self, monkeypatch: pytest.MonkeyPatch,
                                                    tmp_path: Any, content: str) -> None:
        rig = _filed(monkeypatch, tmp_path, connected=False)
        _file_of(tmp_path).write_text(content)
        rig.unit._write_unstaged(str(_file_of(tmp_path)), ["lane1"])
        assert json.loads(_file_of(tmp_path).read_text()) == {"BMCU_1": ["lane1"]}
        assert rig.reactor.run_callbacks() == 1
        assert (rig.unit._unstaged_saved, rig.logger.messages) == (["lane1"], [])

    def test_a_failed_write_is_logged_on_the_reactor(self, monkeypatch: pytest.MonkeyPatch,
                                                     tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path, connected=False)
        rig.unit._write_unstaged(str(tmp_path / "no_such_folder" / "AFC.var.bmcu"), ["lane1"])
        assert rig.logger.messages == []
        assert rig.reactor.run_callbacks() == 1
        assert [level for level, _text in rig.logger.messages] == ["error"]
        text = rig.logger.messages[0][1]
        assert text.startswith("BMCU BMCU_1: could not save the unstaged lanes: Error:[Errno 2] "
                               "No such file or directory: ")
        assert "Traceback (most recent call last)" in text


class TestAfcBMCUUnstagedWritten:
    def test_records_what_the_file_holds(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._unstaged_written(["lane1", "lane4"])
        assert rig.unit._unstaged_saved == ["lane1", "lane4"]


class TestAfcBMCUUnstagedWriteFailed:
    def test_the_failed_names_are_queued_again_next_time(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._unstaged_saved = ["lane1"]
        rig.unit._unstaged_queued = ["lane1", "lane2"]
        rig.unit._unstaged_write_failed("Error:disk full", ["lane1", "lane2"])
        assert (rig.unit._unstaged_queued, rig.unit._unstaged_saved) == (["lane1"], ["lane1"])
        assert rig.logger.messages == [("error", "BMCU BMCU_1: could not save the unstaged "
                                                 "lanes: Error:disk full")]

    def test_a_newer_queued_list_is_kept(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._unstaged_queued = ["lane3"]
        rig.unit._unstaged_write_failed("Error:disk full", ["lane1", "lane2"])
        assert rig.unit._unstaged_queued == ["lane3"]


class TestAfcBMCULogUnstagedError:
    def test_logs_the_error(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._log_unstaged_error("Error:disk full")
        assert rig.logger.messages == [("error", "BMCU BMCU_1: could not save the unstaged "
                                                 "lanes: Error:disk full")]


class TestAfcBMCUJoinUnstagedThread:
    def test_no_thread_does_nothing(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._join_unstaged_thread()
        assert (rig.unit._unstaged_thread, rig.unit._unstaged_queue.qsize()) == (None, 0)

    def test_the_thread_is_joined_on_disconnect(self, monkeypatch: pytest.MonkeyPatch,
                                                tmp_path: Any) -> None:
        rig = _filed(monkeypatch, tmp_path)
        rig.unit._set_ready(rig.lane("lane2"), False)
        thread = rig.unit._unstaged_thread
        assert thread is not None
        rig.unit._handle_klippy_disconnect()
        assert (thread.is_alive(), rig.unit._unstaged_thread) == (False, None)
        # what was queued was written before the thread ended
        assert json.loads(_file_of(tmp_path).read_text()) == {"BMCU_1": ["lane2"]}
        # and a later change starts a new one
        rig.unit._set_ready(rig.lane("lane1"), False)
        assert rig.unit._unstaged_thread is not thread
        assert _written(rig, tmp_path) == {"BMCU_1": ["lane1", "lane2"]}


class TestAfcBMCUOperation:
    def test_flags_and_rebaselines(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        with rig.unit._operation():
            assert rig.unit._operation_active is True
        assert (rig.unit._operation_active, rig.unit._prev_states_stale) == (False, True)

    def test_clears_the_flag_on_an_error(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        with pytest.raises(RuntimeError):
            with rig.unit._operation():
                raise RuntimeError("x")
        assert (rig.unit._operation_active, rig.unit._prev_states_stale) == (False, True)


class TestAfcBMCUHoldStatusSync:
    def test_counts_the_holds(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._hold_status_sync()
        assert (rig.unit._operation_active, rig.unit._operation_holds) == (True, 1)
        rig.unit._hold_status_sync()
        assert (rig.unit._operation_active, rig.unit._operation_holds) == (True, 2)
        assert rig.unit._prev_states_stale is False


class TestAfcBMCUReleaseStatusSync:
    def test_the_last_hold_resumes_the_sync(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._hold_status_sync()
        rig.unit._hold_status_sync()
        rig.unit._release_status_sync()
        assert (rig.unit._operation_active, rig.unit._operation_holds,
                rig.unit._prev_states_stale) == (True, 1, True)
        rig.unit._release_status_sync()
        assert (rig.unit._operation_active, rig.unit._operation_holds) == (False, 0)

    def test_a_release_without_a_hold_stays_at_zero(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._release_status_sync()
        assert (rig.unit._operation_active, rig.unit._operation_holds,
                rig.unit._prev_states_stale) == (False, 0, True)
        rig.unit._hold_status_sync()
        assert (rig.unit._operation_active, rig.unit._operation_holds) == (True, 1)

    def test_an_operation_inside_another_hold_keeps_the_sync_held(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._hold_status_sync()
        with rig.unit._operation():
            assert rig.unit._operation_holds == 2
        assert (rig.unit._operation_active, rig.unit._operation_holds) == (True, 1)


class TestAfcBMCUOnStatus:
    def test_syncs_when_idle(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.present = [0, 1, 0, 0]
        push_status(rig)
        assert rig.lane("lane1").prep_state is False
        assert rig.lane("lane1").handle_load_runout.last_args[1:] == (False,)

    def test_skipped_during_an_operation(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit._operation_active = True
        rig.wire.present = [0, 1, 0, 0]
        push_status(rig)
        assert rig.lane("lane1").prep_state is True
        assert rig.lane("lane1").handle_load_runout.called is False


class TestAfcBMCUSyncChannelStates:
    def _status(self, present: List[int]) -> Dict[str, Any]:
        return parse_status(status_payload(present=present))

    def test_insert_and_removal_reach_the_lane(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit._sync_channel_states(self._status([0, 1, 1, 0]))
        assert [lane.prep_state for lane in rig.lanes] == [False, True, True, False]
        assert [lane.handle_load_runout.last_args[1] if lane.handle_load_runout.called
                else None for lane in rig.lanes] == [False, None, True, None]
        assert rig.lane("lane1").handle_load_runout.last_args[0] == rig.reactor.monotonic()

    def test_stale_baseline_dispatches_nothing(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit._prev_states_stale = True
        rig.unit._sync_channel_states(self._status([0, 0, 1, 1]))
        assert rig.unit._prev_states_stale is False
        assert [lane.handle_load_runout.called for lane in rig.lanes] == [False] * 4
        assert rig.unit._prev_present == {"lane1": False, "lane2": False, "lane3": True,
                                          "lane4": True}

    def test_first_sight_of_a_lane_dispatches_nothing(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit._prev_present.clear()
        rig.unit._sync_channel_states(self._status([0, 0, 1, 1]))
        assert [lane.handle_load_runout.called for lane in rig.lanes] == [False] * 4

    def test_status_without_channels_is_ignored(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit._prev_states_stale = True
        rig.unit._sync_channel_states({})
        assert rig.unit._prev_states_stale is True

    def test_virtual_hub_tracks_the_tool(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.lane("lane2").tool_loaded = True
        rig.unit._sync_channel_states(self._status([1, 1, 0, 0]))
        assert [lane._load_state for lane in rig.lanes] == [False, True, False, False]


class TestAfcBMCUDispatchLoadRunout:
    def test_runs_the_lane_handler(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        rig.unit._dispatch_load_runout(lane, 5.0, True)
        assert lane.handle_load_runout.calls == [((5.0, True), {})]
        assert rig.logger.messages == []

    @pytest.mark.parametrize("load_state, kind", [(True, "load"), (False, "runout")])
    def test_failure_is_logged_and_raised_as_an_afc_error(
            self, monkeypatch: pytest.MonkeyPatch, load_state: bool, kind: str) -> None:
        rig = make_unit(monkeypatch)
        rig.afc.function.in_print.return_value = True
        lane = rig.lane("lane1")
        lane.handle_load_runout = Recorder(raises=RuntimeError("unload failed"))
        rig.unit._dispatch_load_runout(lane, 5.0, load_state)
        assert rig.logger.messages == [("error", f"lane1: {kind} handling failed: unload "
                                                 "failed")]
        rig.afc.error.AFC_error.assert_called_once_with(
            f"Lane lane1 {kind} handling failed: unload failed\nFilament may still be loaded "
            "in the toolhead, check the toolhead before resuming.", pause=True)

    def test_a_failing_afc_error_is_debug(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.handle_load_runout = Recorder(raises=RuntimeError("x"))
        rig.afc.error.AFC_error.side_effect = RuntimeError("y")
        rig.unit._dispatch_load_runout(lane, 5.0, False)
        assert rig.logger.messages == [
            ("error", "lane1: runout handling failed: x"),
            ("debug", "Unable to raise AFC error for the failed runout handler")]


class TestAfcBMCUPushAllSlots:
    def test_every_lane(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit._push_all_slots(0.0)
        assert rig.wire.slots == [pack_slot(ch, "FF0000", f"lane{ch + 1}", 0, 0, "PLA")
                                  for ch in range(4)]


class TestAfcBMCUPushSlot:
    def test_defaults_for_a_blank_lane(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane2")
        lane.color = ""
        lane.material = ""
        rig.unit._push_slot(lane)
        assert rig.wire.slots == [pack_slot(1, "FFFFFF", "lane2", 0, 0, "")]

    def test_skipped_when_disconnected_or_busy(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit._operation_active = True
        rig.unit._push_slot(rig.lane("lane1"))
        rig.unit._operation_active = False
        connection_of(rig).disconnect()
        rig.unit._push_slot(rig.lane("lane1"))
        assert rig.wire.slots == []

    def test_bad_color_is_debug(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.color = "#FFF"
        rig.unit._push_slot(lane)
        assert rig.wire.slots == []
        assert rig.logger.messages == [("debug", "BMCU BMCU_1: slot info for lane1 not set: "
                                                 "color must be RRGGBB, got '#FFF'")]

    def test_refused_is_debug(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.refuse = {MSG_SET_SLOT_INFO: 7}
        rig.unit._push_slot(rig.lane("lane1"))
        assert rig.logger.messages == [("debug", "BMCU BMCU_1: slot info for lane1 not set: "
                                                 "BMCU BMCU_1: command rejected, error 7")]


class _DeltaTime:
    """afc.afcDeltaTime stand-in."""

    def __init__(self, start_time: Any = None, raises: bool = False) -> None:
        self.start_time = start_time
        self.raises = raises
        self.messages: List[str] = []
        self.started = 0

    def set_start_time(self) -> None:
        self.started += 1
        self.start_time = 1.0

    def log_with_time(self, msg: str) -> None:
        if self.raises:
            raise RuntimeError("clock")
        self.messages.append(msg)


class TestAfcBMCULogDelta:
    def test_no_clock(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._log_delta("x")
        assert rig.logger.messages == []

    def test_starts_the_clock_when_needed(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        clock = _DeltaTime()
        rig.afc.afcDeltaTime = clock  # type: ignore[attr-defined]
        rig.unit._log_delta("one")
        rig.unit._log_delta("two")
        assert (clock.started, clock.messages) == (1, ["one", "two"])

    def test_failure_is_swallowed(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        clock = _DeltaTime(start_time=1.0, raises=True)
        rig.afc.afcDeltaTime = clock  # type: ignore[attr-defined]
        rig.unit._log_delta("x")
        assert clock.messages == []


class TestAfcBMCULaneToolLoaded:
    def test_sets_the_led_and_the_hub_signal_from_the_load(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = rig.lane("lane2")
        # as set_tool_loaded calls it: tool_loaded first, then the hook
        lane.tool_loaded = True
        rig.unit.lane_tool_loaded(lane)
        assert (lane.current_led_state, lane._load_state) == ("tool_loaded", True)
        assert afc_hub.state.fget(rig.hub) is True

    def test_an_led_already_set_still_sets_the_signal(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = rig.lane("lane2")
        lane.current_led_state = "tool_loaded"
        lane.tool_loaded = True
        rig.unit.lane_tool_loaded(lane)
        assert lane._load_state is True


class TestAfcBMCULaneLoaded:
    def test_sets_the_led_and_queues_the_slot_push(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane3")
        rig.unit.lane_loaded(lane)
        assert lane.current_led_state == "loaded"
        assert len(rig.reactor.callbacks) == 1
        rig.reactor.run_callbacks()
        assert rig.wire.slots == [pack_slot(2, "FF0000", "lane3", 0, 0, "PLA")]


# Unit: staging, eject, moves

class TestAfcBMCUPrepLoad:
    def test_is_a_no_op(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit.prep_load(rig.lane("lane1"))
        assert rig.wire.received == []


class TestAfcBMCUPrepPostLoad:
    def _staging(self, monkeypatch: pytest.MonkeyPatch, **values: Any) -> Any:
        rig = make_unit(monkeypatch, values=values)
        lane = rig.lane("lane1")
        lane.prep_state = True
        return rig, lane

    def test_lane_setting_off_skips(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig, lane = self._staging(monkeypatch)
        rig.unit.prep_post_load(lane)
        assert rig.wire.received == []

    def test_lane_setting_on_stages(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig, lane = self._staging(monkeypatch)
        lane.load_to_hub = True
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 1, "measured_mm": 60.0}]
        rig.unit.prep_post_load(lane)
        assert rig.wire.sent(MSG_FEED_DISTANCE)[0][3] == pack_feed(0, 60.0, 82, 100000)
        assert lane.loaded_to_hub is True
        assert rig.logger.messages == [("info", "BMCU BMCU_1: lane1 staged at hub "
                                                "(dist_hub=60mm)")]
        rig.afc.save_vars.assert_called_once_with()
        assert rig.unit._operation_active is False

    def test_unit_setting_overrides_the_lane(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig, lane = self._staging(monkeypatch, load_to_hub=False)
        lane.load_to_hub = True
        rig.unit.prep_post_load(lane)
        assert rig.wire.received == []

    def test_unit_setting_on(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig, lane = self._staging(monkeypatch, load_to_hub=True)
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 1, "measured_mm": 60.0}]
        rig.unit.prep_post_load(lane)
        assert lane.loaded_to_hub is True

    def test_already_staged_or_empty_skips(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig, lane = self._staging(monkeypatch, load_to_hub=True)
        lane.loaded_to_hub = True
        rig.unit.prep_post_load(lane)
        lane.loaded_to_hub = False
        lane.prep_state = False
        rig.unit.prep_post_load(lane)
        assert rig.wire.received == []

    def test_disconnected_skips(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig, lane = self._staging(monkeypatch, load_to_hub=True)
        connection_of(rig).disconnect()
        rig.logger.messages.clear()
        rig.unit.prep_post_load(lane)
        assert (lane.loaded_to_hub, rig.logger.messages) == (False, [])

    def test_resistance_counts_as_staged(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig, lane = self._staging(monkeypatch, load_to_hub=True)
        rig.wire.op_script = [{"state": OP_STATE_FAILED, "reason": 5, "measured_mm": 41.0}]
        rig.unit.prep_post_load(lane)
        assert lane.loaded_to_hub is True
        assert rig.logger.messages == [("info", "BMCU BMCU_1: lane1 met resistance after 41mm "
                                                "of 60mm, treating it as staged at the hub")]

    def test_other_failure_is_an_error(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig, lane = self._staging(monkeypatch, load_to_hub=True)
        rig.wire.op_script = [{"state": OP_STATE_FAILED, "reason": 3, "measured_mm": 2.0}]
        rig.unit.prep_post_load(lane)
        assert lane.loaded_to_hub is False
        assert rig.logger.messages == [("error", "BMCU BMCU_1: staging lane1 at the hub "
                                                 "stopped: no_filament after 2mm")]
        rig.afc.save_vars.assert_not_called()

    def test_refused_feed_is_an_error(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig, lane = self._staging(monkeypatch, load_to_hub=True)
        rig.wire.refuse = {MSG_FEED_DISTANCE: 7}
        rig.unit.prep_post_load(lane)
        assert lane.loaded_to_hub is False
        assert rig.logger.messages == [("error", "BMCU BMCU_1: staging lane1 at the hub failed: "
                                                 "BMCU BMCU_1: command rejected, error 7")]


class TestAfcBMCUFeedDistance:
    @pytest.mark.parametrize("asked, sent", [(2.0, 5.0), (60.0, 60.0), (9000.0, 5000.0)])
    def test_clamps_to_the_firmware_range(self, monkeypatch: pytest.MonkeyPatch, asked: float,
                                          sent: float) -> None:
        rig = make_unit(monkeypatch, values={"feed_timeout": 30.0, "load_contact_pct": 70})
        rig.wire.op_script = [{}]
        rig.unit._feed_distance(connection_of(rig), 2, asked)
        assert rig.wire.sent(MSG_FEED_DISTANCE)[0][3] == pack_feed(2, sent, 70, 30000)


class TestAfcBMCUFeedToContact:
    @pytest.mark.parametrize("asked, sent", [(1.0, 5.0), (950.0, 950.0), (6000.0, 5000.0)])
    def test_clamps_and_passes_the_interrupt(self, monkeypatch: pytest.MonkeyPatch,
                                             asked: float, sent: float) -> None:
        rig = make_unit(monkeypatch)
        readings = [True]
        result = rig.unit._feed_to_contact(connection_of(rig), 1, asked,
                                           lambda: readings.pop(0) if readings else True)
        assert rig.wire.sent(MSG_FEED_TO_CONTACT)[0][3] == pack_feed(1, sent, 82, 100000)
        assert result["interrupted"] is True


class TestAfcBMCUEjectLane:
    def test_retracts_until_the_switch_releases(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane2")
        lane.loaded_to_hub = True
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 1, "measured_mm": 80.0}]
        rig.unit.eject_lane(lane)
        assert [item[0] for item in rig.wire.received] == [MSG_CHANNEL_RETRACT]
        assert rig.wire.received[0][3] == b"\x01"
        assert (lane.loaded_to_hub, lane._load_state) == (False, False)
        assert rig.logger.messages == []
        assert rig.unit._operation_active is False

    def test_stale_loaded_route_is_cleared_first(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.route[1] = ROUTE_UNCERTAIN
        connection_of(rig).refresh()
        rig.wire.received.clear()
        rig.wire.op_script = [{}]
        rig.unit.eject_lane(rig.lane("lane2"))
        assert [item[0] for item in rig.wire.received] == [MSG_MARK_UNLOADED,
                                                           MSG_CHANNEL_RETRACT]

    def test_nothing_to_eject(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit.eject_lane(rig.lane("lane3"))
        assert rig.wire.received == []
        assert rig.logger.messages == [("info", "BMCU BMCU_1: no filament in channel 3 to "
                                                "eject for lane3")]

    def test_stopped_retract_is_an_error(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.op_script = [{"state": OP_STATE_FAILED, "reason": 2, "measured_mm": 300.0}]
        rig.unit.eject_lane(rig.lane("lane1"))
        assert rig.logger.messages == [("error", "BMCU BMCU_1: eject of lane1 stopped: timeout "
                                                 "after 300mm")]

    def test_refused_retract_is_an_error(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.refuse = {MSG_CHANNEL_RETRACT: 7}
        lane = rig.lane("lane1")
        lane.loaded_to_hub = True
        rig.unit.eject_lane(lane)
        assert lane.loaded_to_hub is False
        assert rig.logger.messages == [("error", "BMCU BMCU_1: eject failed for lane1: BMCU "
                                                 "BMCU_1: command rejected, error 7")]

    def test_refused_in_the_toolhead(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.tool_loaded = True
        lane.loaded_to_hub = True
        rig.unit.eject_lane(lane)
        assert rig.wire.received == []
        assert lane.loaded_to_hub is True
        assert rig.logger.messages == [("error", "BMCU BMCU_1: lane1 is loaded in the toolhead, "
                                                 "run TOOL_UNLOAD first")]

    def test_disconnected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = rig.lane("lane1")
        lane.loaded_to_hub = True
        rig.unit.eject_lane(lane)
        assert lane.loaded_to_hub is True
        assert rig.logger.messages == [("error", "BMCU BMCU_1: not connected, cannot eject "
                                                 "lane1")]


class TestAfcBMCULaneMove:
    def test_forward_feeds(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 1, "measured_mm": 30.0}]
        rig.unit.lane_move(rig.lane("lane2"), 30.0, None)
        assert rig.wire.sent(MSG_FEED_DISTANCE)[0][3] == pack_feed(1, 30.0, 82, 100000)
        assert rig.logger.messages == []

    def test_forward_stopped_is_a_warning(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.op_script = [{"state": OP_STATE_FAILED, "reason": 5, "measured_mm": 12.0}]
        rig.unit.lane_move(rig.lane("lane2"), 30.0, None)
        assert rig.logger.messages == [("warning", "BMCU BMCU_1: lane2 move stopped: "
                                                   "buffer_limit after 12mm")]

    def test_backward_pulls_back_with_a_temporary_length(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit.lane_move(rig.lane("lane2"), -40.0, None)
        types = [item[0] for item in rig.wire.received]
        assert types[:3] == [MSG_RUNTIME_SYNC, MSG_SET_MOTION, MSG_GET_STATUS]
        assert types[-1] == MSG_RUNTIME_SYNC
        assert rig.wire.runtime_payloads == [rig.unit._runtime_payload((1, 40.0)),
                                             rig.unit._runtime_payload()]
        assert rig.wire.received[1][3] == bytes([1, MOTION_PULL_BACK])

    def test_zero_does_nothing(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit.lane_move(rig.lane("lane2"), 0.0, None)
        assert rig.wire.received == []

    def test_failure_is_an_error(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.refuse = {MSG_FEED_DISTANCE: 7}
        rig.unit.lane_move(rig.lane("lane2"), 30.0, None)
        assert rig.logger.messages == [("error", "BMCU BMCU_1: lane_move failed for lane2: "
                                                 "BMCU BMCU_1: command rejected, error 7")]

    def test_disconnected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit.lane_move(rig.lane("lane2"), 30.0, None)
        assert rig.logger.messages == [("error", "BMCU BMCU_1: not connected for lane_move")]


class TestAfcBMCUCheckRunout:
    @pytest.mark.parametrize("printing", [True, False])
    def test_follows_printing(self, monkeypatch: pytest.MonkeyPatch, printing: bool) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.afc.function.is_printing.return_value = printing
        assert rig.unit.check_runout(rig.lane("lane1")) is printing

    def test_failure_is_no_runout(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.afc.function.is_printing.side_effect = RuntimeError("x")
        assert rig.unit.check_runout(rig.lane("lane1")) is False


class TestAfcBMCUOnFilamentInsert:
    def test_stages_then_sends_the_insert_event(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, values={"load_to_hub": True})
        lane = rig.lane("lane1")
        lane.prep_state = True
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 1, "measured_mm": 60.0}]
        rig.unit.on_filament_insert(lane)
        assert lane.loaded_to_hub is True
        assert rig.events == [("afc:lane_inserted", (lane,))]

    def test_a_staging_crash_still_sends_the_event(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        monkeypatch.setattr(rig.unit, "prep_post_load", Recorder(raises=RuntimeError("boom")))
        rig.unit.on_filament_insert(lane)
        assert rig.logger.messages == [("error", "BMCU BMCU_1: prep_post_load error for lane1: "
                                                 "boom")]
        assert rig.events == [("afc:lane_inserted", (lane,))]


class TestAfcBMCUOnFilamentRemove:
    def test_clears_the_hub_flag(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = rig.lane("lane1")
        lane.loaded_to_hub = True
        lane._load_state = True
        rig.unit.on_filament_remove(lane)
        assert (lane.loaded_to_hub, lane._load_state) == (False, False)


# Unit: pull-back

class TestAfcBMCUPullBack:
    def test_ends_when_the_channel_is_idle(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.pullback = {"polls": 4, "meters": 0.12, "present": None}
        result = rig.unit._pull_back(connection_of(rig), 1, 10.0)
        assert result == {"buffer_pct": 50, "encoder_mm": pytest.approx(120.0)}
        types = [item[0] for item in rig.wire.received]
        assert types[:2] == [MSG_SET_MOTION, MSG_GET_STATUS]
        assert rig.wire.received[0][3] == bytes([1, MOTION_PULL_BACK])
        assert types.count(MSG_GET_STATUS) == 4

    def test_the_cached_idle_status_is_not_read_as_the_end(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.pullback = {"polls": 3, "meters": 0.05, "present": None}
        # Before the command the cache says idle; the wait must still poll until the end.
        assert connection_of(rig).channel_motion(0) == MOTION_IDLE
        rig.unit._pull_back(connection_of(rig), 0, 10.0)
        assert [item[0] for item in rig.wire.received].count(MSG_GET_STATUS) == 3

    def test_a_pinned_buffer_is_a_jam(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.pullback = None
        rig.wire.pullback_buffer = [99] * 40
        with pytest.raises(BMCUError, match=r"^BMCU BMCU_1: pull-back jammed, buffer stayed at "
                                            r"99% across \d+ status frames \(motors stopped\)$"):
            rig.unit._pull_back(connection_of(rig), 0, 10.0)
        assert rig.wire.motion[0] == MOTION_IDLE

    def test_an_empty_buffer_is_a_jam_too(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.pullback = None
        rig.wire.pullback_buffer = [2] * 40
        with pytest.raises(BMCUError, match="buffer stayed at 2% across"):
            rig.unit._pull_back(connection_of(rig), 0, 10.0)

    def test_buffer_inside_the_stops_is_not_a_jam(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.pullback = {"polls": 12, "meters": 0.1, "present": None}
        rig.wire.pullback_buffer = [3, 97] * 6
        result = rig.unit._pull_back(connection_of(rig), 0, 10.0)
        assert result["encoder_mm"] == pytest.approx(100.0)

    def test_a_short_spike_resets_the_count(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.pullback = {"polls": 12, "meters": 0.1, "present": None}
        rig.wire.pullback_buffer = [99, 99, 50] * 4
        result = rig.unit._pull_back(connection_of(rig), 0, 10.0)
        assert result["buffer_pct"] == 50

    def test_timeout_stops_the_channel(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.pullback = None
        start = rig.reactor.monotonic()
        with pytest.raises(BMCUError, match="^BMCU BMCU_1: pull-back did not finish in 2s$"):
            rig.unit._pull_back(connection_of(rig), 0, 2.0)
        assert rig.reactor.monotonic() >= start + 2.0
        assert rig.wire.motion[0] == MOTION_IDLE

    def test_link_drop(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.pullback = None
        conn = connection_of(rig)
        rig.reactor.on_pause = lambda now: conn.disconnect()
        with pytest.raises(BMCUError, match="^BMCU BMCU_1: link dropped during the pull-back$"):
            rig.unit._pull_back(conn, 0, 10.0)

    def test_refused_command(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.refuse = {MSG_SET_MOTION: 7}
        with pytest.raises(BMCUError, match="^BMCU BMCU_1: command rejected, error 7$"):
            rig.unit._pull_back(connection_of(rig), 0, 10.0)

    def test_transient_extremes_allowed_is_slower_and_has_no_jam_test(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.pullback = {"polls": 4, "meters": 0.12, "present": None}
        rig.wire.pullback_buffer = [99] * 4
        start = rig.reactor.monotonic()
        result = rig.unit._pull_back(connection_of(rig), 1, 10.0, None, True)
        assert result == {"buffer_pct": 99, "encoder_mm": pytest.approx(120.0)}
        # one status at the start, then one a second: the fourth is asked for at 2 s and
        # read a half-second round later
        assert rig.reactor.monotonic() == pytest.approx(start + 2.5)
        assert rig.reactor.pauses[-5:] == [pytest.approx(start + 0.5 * n) for n in range(1, 6)]
        assert [item[0] for item in rig.wire.received].count(MSG_GET_STATUS) == 4

    def test_transient_extremes_allowed_still_times_out(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.pullback = None
        rig.wire.pullback_buffer = [2] * 40
        with pytest.raises(BMCUError, match="^BMCU BMCU_1: pull-back did not finish in 3s$"):
            rig.unit._pull_back(connection_of(rig), 0, 3.0, None, True)
        assert rig.wire.motion[0] == MOTION_IDLE

    def test_an_interrupt_stops_the_channel(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.pullback = None
        interrupt = stop_at(3)
        start = rig.reactor.monotonic()
        with pytest.raises(BMCUStoppedError, match="^BMCU BMCU_1: pull-back stopped$"):
            rig.unit._pull_back(connection_of(rig), 2, 10.0, interrupt)
        assert interrupt.calls == 3
        assert rig.reactor.monotonic() == pytest.approx(start + 0.2)
        assert rig.wire.motion[2] == MOTION_IDLE
        assert issubclass(BMCUStoppedError, BMCUError)

    def test_an_interrupt_that_stays_false_changes_nothing(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.pullback = {"polls": 4, "meters": 0.12, "present": None}
        interrupt = StopScript()
        result = rig.unit._pull_back(connection_of(rig), 1, 10.0, interrupt)
        assert result == {"buffer_pct": 50, "encoder_mm": pytest.approx(120.0)}
        assert interrupt.calls > 1
        assert [item[3] for item in rig.wire.sent(MSG_SET_MOTION)] == [
            bytes([1, MOTION_PULL_BACK])]

    def test_an_interrupt_with_a_failed_stop_still_ends(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        wire = _StuckMotionWire()
        rig = make_unit(monkeypatch, wire=wire)
        with pytest.raises(BMCUStoppedError):
            rig.unit._pull_back(connection_of(rig), 0, 10.0, stop_at(1))


class TestAfcBMCUWaitUnloadBufferReady:
    @pytest.mark.parametrize("pct", [6, 50, 94])
    def test_ready_inside_the_stops(self, monkeypatch: pytest.MonkeyPatch, pct: int) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.buffer_pct[0] = pct
        connection_of(rig).refresh()
        rig.wire.received.clear()
        assert rig.unit._wait_unload_buffer_ready(connection_of(rig), 0) == pct
        assert rig.wire.received == []

    @pytest.mark.parametrize("pct", [5, 95])
    def test_at_a_stop_it_waits_then_fails(self, monkeypatch: pytest.MonkeyPatch,
                                           pct: int) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.buffer_pct[0] = pct
        connection_of(rig).refresh()
        start = rig.reactor.monotonic()
        with pytest.raises(BMCUError, match=f"^BMCU BMCU_1: buffer stayed at {pct}% before the "
                                            "pull-back$"):
            rig.unit._wait_unload_buffer_ready(connection_of(rig), 0)
        assert rig.reactor.monotonic() >= start + 4.0
        assert rig.wire.sent(MSG_GET_STATUS)

    def test_becomes_ready_while_waiting(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.buffer_pct[2] = 99
        connection_of(rig).refresh()
        rig.reactor.on_pause = lambda now: rig.wire.buffer_pct.__setitem__(2, 60)
        assert rig.unit._wait_unload_buffer_ready(connection_of(rig), 2) == 60

    def test_link_drop(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        conn = connection_of(rig)
        conn.disconnect()
        with pytest.raises(BMCUError, match="^BMCU BMCU_1: link dropped before the pull-back$"):
            rig.unit._wait_unload_buffer_ready(conn, 0)

    def test_an_interrupt_stops_the_channel(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.buffer_pct[1] = 99
        rig.wire.motion[1] = MOTION_BEFORE_PULL_BACK
        connection_of(rig).refresh()
        interrupt = stop_at(2)
        start = rig.reactor.monotonic()
        with pytest.raises(BMCUStoppedError, match="^BMCU BMCU_1: wait for the buffer "
                                                   "stopped$"):
            rig.unit._wait_unload_buffer_ready(connection_of(rig), 1, interrupt)
        assert interrupt.calls == 2
        assert rig.reactor.monotonic() == pytest.approx(start + 0.1)
        assert rig.wire.motion[1] == MOTION_IDLE

    def test_an_interrupt_that_stays_false_changes_nothing(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        interrupt = StopScript()
        assert rig.unit._wait_unload_buffer_ready(connection_of(rig), 0, interrupt) == 50
        assert interrupt.calls == 1
        assert rig.wire.received == []

    def test_an_interrupt_with_a_failed_stop_still_ends(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        wire = _StuckMotionWire()
        rig = make_unit(monkeypatch, wire=wire)
        wire.motion[0] = MOTION_BEFORE_PULL_BACK
        with pytest.raises(BMCUStoppedError):
            rig.unit._wait_unload_buffer_ready(connection_of(rig), 0, stop_at(1))
        assert wire.motion[0] == MOTION_BEFORE_PULL_BACK


class TestAfcBMCURetractDistance:
    @pytest.mark.parametrize("asked, used", [(3.0, 10.0), (75.0, 75.0), (2500.0, 2000.0)])
    def test_temporary_length_then_restore(self, monkeypatch: pytest.MonkeyPatch, asked: float,
                                           used: float) -> None:
        rig = make_unit(monkeypatch)
        rig.unit._retract_distance(connection_of(rig), 3, asked)
        expected = list(default_runtime_payload_for(used, 3))
        assert rig.wire.runtime_payloads == [expected[0], default_runtime_payload()]

    def test_restores_after_a_failed_pull_back(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.refuse = {MSG_SET_MOTION: 7}
        with pytest.raises(BMCUError):
            rig.unit._retract_distance(connection_of(rig), 0, 50.0)
        assert rig.wire.runtime_payloads[-1] == default_runtime_payload()

    def test_a_failed_restore_is_ignored(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        conn = connection_of(rig)
        calls: List[Any] = []
        real = conn.runtime_sync

        def runtime_sync(payload: Any = None) -> None:
            calls.append(payload)
            if payload is None:
                raise BMCUError("restore refused")
            real(payload)
        conn.runtime_sync = runtime_sync  # type: ignore[method-assign]
        rig.unit._retract_distance(conn, 0, 50.0)
        assert calls == [rig.unit._runtime_payload((0, 50.0)), None]


def default_runtime_payload_for(retract_mm: float, channel: int) -> List[bytes]:
    """
    :param retract_mm: one channel's pull-back length
    :param channel: that channel
    :return list: the RUNTIME_SYNC payload with BMCU-Klipper's defaults and that override
    """
    retract = [200.0] * 4
    retract[channel] = retract_mm
    return [pack_runtime_sync(82, 80.0, 80.0, 12.0, 20000.0, 40, retract, [120.0] * 4,
                              (255, 255, 255))]


# Unit: PREP

def _prep_line(msg: str, lane: str = "lane1", tcmd: str = "T0") -> Any:
    """
    :return tuple: the info line system_Test logs, built by hand
    """
    return ("info", f"{lane} tool cmd: {tcmd.ljust(3)} {msg}")


LOCKED = "<span class=success--text>LOCKED</span><span class=success--text> AND LOADED</span>"


class TestAfcBMCUSystemTest:
    def test_not_connected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = rig.lane("lane1")
        assert rig.unit.system_Test(lane, 0.0, True, False) is False
        assert rig.logger.messages == [
            _prep_line("<span class=error--text>BMCU NOT CONNECTED</span>")]
        assert lane.unsync_to_extruder.calls == [((False,), {})]
        rig.afc.function.TcmdAssign.assert_called_once_with(lane)
        assert (lane.send_lane_data.call_count, lane.do_enable.calls,
                lane.set_afc_prep_done.call_count) == (1, [((False,), {})], 1)
        assert lane.status is None

    def test_present_lane_is_locked_and_loaded(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        assert rig.unit.system_Test(lane, 0.0, False, False) is True
        assert (lane.prep_state, lane.status, lane.current_led_state) == (
            True, AFCLaneState.LOADED, "loaded")
        assert rig.logger.messages == [_prep_line(LOCKED)]
        rig.afc.function.TcmdAssign.assert_not_called()
        assert lane.sync_to_extruder.called is False
        assert rig.wire.sent(MSG_SET_MOTION) == []

    def test_uncalibrated_buffer_is_flagged(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.cal_mask = 0b1101
        assert rig.unit.system_Test(rig.lane("lane2"), 0.0, False, False) is True
        assert rig.logger.messages == [_prep_line(
            "<span class=warning--text>BUFFER NOT CALIBRATED, run AFC_BMCU_CALIBRATE_BUFFER "
            "UNIT=BMCU_1 LANE=lane2</span> " + LOCKED, lane="lane2")]

    def test_empty_lane_is_ready_for_a_spool(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane3")
        lane.loaded_to_hub = True
        assert rig.unit.system_Test(lane, 0.0, False, False) is True
        assert (lane.prep_state, lane.loaded_to_hub, lane.current_led_state) == (
            False, False, "not_ready")
        assert lane.status is None
        assert rig.logger.messages == [_prep_line(
            "<span class=success--text>EMPTY READY FOR SPOOL</span>", lane="lane3")]

    def test_empty_channel_with_the_hub_occupied_is_a_fault(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane3")
        lane.tool_loaded = True
        assert rig.unit.system_Test(lane, 0.0, False, False) is False
        assert lane.current_led_state == "fault"
        assert rig.logger.messages == [_prep_line(
            "<span class=error--text>CHECK FILAMENT Prep: False - Load: True</span>",
            lane="lane3")]

    def test_active_tool_is_restored(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane2")
        lane.tool_loaded = True
        rig.extruder.lane_loaded = "lane2"
        rig.afc.current = "lane2"
        assert rig.unit.system_Test(lane, 0.0, False, False) is True
        assert (lane.status, lane.loaded_to_hub, lane._load_state, lane.current_led_state) == (
            AFCLaneState.TOOLED, True, True, "tool_loaded")
        assert lane.sync_to_extruder.call_count == 1
        assert lane.enable_buffer.call_count == 1
        assert rig.extruder.prep_on_shuttle_check.calls == [((lane,), {})]
        rig.afc.spool.set_active_spool.assert_called_once_with(7)
        assert rig.events == [("afc:tool_loaded", (lane,))]
        assert rig.wire.sent(MSG_SET_MOTION)[0][3] == bytes([1, MOTION_ON_USE])
        assert rig.logger.messages == [_prep_line(LOCKED, lane="lane2")]

    def test_parked_tool_is_idle(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane2")
        lane.tool_loaded = True
        rig.extruder.lane_loaded = "lane2"
        rig.afc.current = "lane1"
        assert rig.unit.system_Test(lane, 0.0, False, False) is True
        assert (lane.status, lane.current_led_state) == (AFCLaneState.LOADED,
                                                         "tool_loaded_idle")
        assert rig.events == []
        rig.afc.spool.set_active_spool.assert_not_called()
        assert rig.wire.sent(MSG_SET_MOTION)[0][3] == bytes([1, MOTION_ON_USE])

    def test_tool_flag_without_the_extruder_naming_the_lane(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane2")
        lane.tool_loaded = True
        rig.extruder.lane_loaded = "lane1"
        rig.unit.system_Test(lane, 0.0, False, False)
        assert lane.sync_to_extruder.called is False
        assert (lane.loaded_to_hub, rig.unit._unstaged) == (True, {"lane2"})
        assert rig.wire.sent(MSG_SET_MOTION) == []

    def test_extruder_naming_the_lane_without_the_tool_flag(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane2")
        rig.extruder.lane_loaded = "lane2"
        rig.unit.system_Test(lane, 0.0, False, False)
        assert lane.sync_to_extruder.called is False
        assert rig.wire.sent(MSG_SET_MOTION) == []

    def test_follower_that_cannot_restart_is_a_warning(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane2")
        lane.tool_loaded = True
        rig.extruder.lane_loaded = "lane2"
        rig.wire.refuse = {MSG_SET_MOTION: 7}
        assert rig.unit.system_Test(lane, 0.0, False, False) is True
        assert rig.logger.messages == [
            ("warning", "BMCU BMCU_1: could not resume following for lane2: BMCU BMCU_1: "
                        "command rejected, error 7"),
            _prep_line(LOCKED, lane="lane2")]

    def test_failed_refresh_uses_the_cached_status(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.silent = [MSG_GET_STATUS]
        assert rig.unit.system_Test(rig.lane("lane1"), 0.0, False, False) is True
        assert rig.logger.messages == [
            ("debug", "BMCU BMCU_1: status refresh failed during PREP: BMCU BMCU_1: no reply "
                      "to command 0x03 (id 5) within 1.0s"),
            _prep_line(LOCKED)]


# Unit: load

class TestAfcBMCUHasToolheadSensor:
    @pytest.mark.parametrize("tool_start, expected", [("PB1", True), ("buffer", True),
                                                      (None, False), ("virtual", False)])
    def test_kinds(self, monkeypatch: pytest.MonkeyPatch, tool_start: Any,
                   expected: bool) -> None:
        rig = make_unit(monkeypatch, connected=False, tool_start=tool_start)
        assert rig.unit._has_toolhead_sensor(rig.lane("lane1")) is expected


def _arm_load(rig: Any, lane: FakeLane) -> None:
    """Toolhead sensor clear before the feed, triggered once the feed has run a little."""
    lane.sensor_readings = [False, False, True, True]


class TestAfcBMCULoadInner:
    def test_feeds_to_the_sensor_then_follows(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        _arm_load(rig, lane)
        assert rig.unit._load_inner(lane, rig.extruder) is True
        types = [item[0] for item in rig.wire.received]
        assert types == [MSG_FEED_TO_CONTACT, bmcu_module.MSG_ABORT_OP, MSG_MARK_LOADED,
                         MSG_SET_MOTION]
        # dist_hub 60 + afc_bowden_length 900 + bowden_overshoot 100
        assert rig.wire.received[0][3] == pack_feed(0, 1060.0, 82, 100000)
        assert rig.wire.received[3][3] == bytes([0, MOTION_ON_USE])
        assert (lane.loaded_to_hub, lane._load_state) == (True, True)
        assert lane.activate_toolhead_extruder.call_count == 1
        assert rig.afc.move_e_pos.calls == [((72.0, 25.0, "tool stn"), {})]
        assert rig.logger.messages == [("info", "BMCU load: advancing tool_stn 72mm to nozzle "
                                                "for lane1")]
        assert rig.errors() == []

    def test_staged_lane_feeds_the_bowden_only(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.loaded_to_hub = True
        _arm_load(rig, lane)
        rig.unit._load_inner(lane, rig.extruder)
        assert rig.wire.received[0][3] == pack_feed(0, 1000.0, 82, 100000)

    def test_lane_without_a_hub(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.hub_obj = None
        _arm_load(rig, lane)
        assert rig.unit._load_inner(lane, rig.extruder) is True
        assert rig.wire.received[0][3] == pack_feed(0, 160.0, 82, 100000)

    def test_buffer_latch_is_armed(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.buffer_obj = FakeBuffer()
        _arm_load(rig, lane)
        rig.unit._load_inner(lane, rig.extruder)
        assert lane.buffer_obj.enable_advance_latch.call_count == 1

    def test_buffer_without_a_latch(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.buffer_obj = object()  # type: ignore[assignment]
        _arm_load(rig, lane)
        assert rig.unit._load_inner(lane, rig.extruder) is True

    def test_no_tool_stn_skips_the_nozzle_move(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        rig.extruder.tool_stn = 0.0
        _arm_load(rig, lane)
        assert rig.unit._load_inner(lane, rig.extruder) is True
        assert (rig.afc.move_e_pos.calls, rig.logger.messages) == ([], [])
        assert lane.activate_toolhead_extruder.called is False

    @pytest.mark.parametrize("tool_start", [None, "virtual"])
    def test_without_a_sensor_contact_is_the_extruder(
            self, monkeypatch: pytest.MonkeyPatch, tool_start: Any) -> None:
        rig = make_unit(monkeypatch, tool_start=tool_start)
        lane = rig.lane("lane1")
        lane.sensor = True  # never read without a sensor
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 10, "measured_mm": 1010.0}]
        assert rig.unit._load_inner(lane, rig.extruder) is True
        assert lane.loaded_to_hub is True
        assert bmcu_module.MSG_ABORT_OP not in [item[0] for item in rig.wire.received]

    def test_without_a_sensor_a_failed_feed_fails(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, tool_start=None)
        lane = rig.lane("lane1")
        rig.wire.op_script = [{"state": OP_STATE_FAILED, "reason": 11, "measured_mm": 1060.0}]
        assert rig.unit._load_inner(lane, rig.extruder) is False
        assert rig.errors() == ["BMCU feed for lane1 stopped: distance_limit after 1060mm "
                                "without meeting the extruder"]
        assert lane.loaded_to_hub is False

    @pytest.mark.parametrize("reason_code, message", [
        (10, "BMCU feed for lane1 met resistance after 420mm before reaching the toolhead "
             "sensor, check the filament path between the BMCU and the toolhead"),
        (11, "Filament did not reach the toolhead sensor after 420mm for lane1, check the "
             "filament path and the hub's afc_bowden_length"),
        (2, "BMCU feed for lane1 stopped: timeout after 420mm"),
    ])
    def test_sensor_never_triggers(self, monkeypatch: pytest.MonkeyPatch, reason_code: int,
                                   message: str) -> None:
        rig = make_unit(monkeypatch)
        rig.afc.function.in_print.return_value = True
        lane = rig.lane("lane1")
        rig.wire.op_script = [{"state": OP_STATE_DONE if reason_code == 10 else OP_STATE_FAILED,
                               "reason": reason_code, "measured_mm": 420.0}]
        assert rig.unit._load_inner(lane, rig.extruder) is False
        assert rig.errors() == [message]
        rig.afc.error.handle_lane_failure.assert_called_once_with(lane, message, pause=True)
        assert rig.wire.sent(MSG_MARK_LOADED) == []

    def test_not_connected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        assert rig.unit._load_inner(rig.lane("lane1"), rig.extruder) is False
        assert rig.errors() == ["BMCU not connected (/dev/ttyACM0)"]

    def test_uncalibrated_channel(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.cal_mask = 0b1110
        connection_of(rig).refresh()
        rig.wire.received.clear()
        assert rig.unit._load_inner(rig.lane("lane1"), rig.extruder) is False
        assert rig.errors() == ["BMCU channel 1 buffer is not calibrated, run "
                                "AFC_BMCU_CALIBRATE_BUFFER UNIT=BMCU_1 LANE=lane1 first"]
        assert rig.wire.received == []

    def test_empty_channel(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        assert rig.unit._load_inner(rig.lane("lane3"), rig.extruder) is False
        assert rig.errors() == ["no filament in BMCU channel 3"]

    @pytest.mark.parametrize("in_print, tail", [
        (False, ""), (True, "\nOnce cleared, click resume to continue printing")])
    def test_filament_already_at_the_sensor(self, monkeypatch: pytest.MonkeyPatch,
                                            in_print: bool, tail: str) -> None:
        rig = make_unit(monkeypatch)
        rig.afc.function.in_print.return_value = in_print
        lane = rig.lane("lane1")
        lane.sensor = True
        assert rig.unit._load_inner(lane, rig.extruder) is False
        message = ("Toolhead sensor detects filament before the BMCU feed for lane1.\n"
                   "Filament may be stuck from a previous load, clear the toolhead before "
                   "loading.\nTo resolve, manually retract filament from the toolhead or, if it "
                   "is lane1's, eject it with LANE_UNLOAD LANE=lane1.\nA parked lane swap that "
                   "fed a lane to this toolhead "
                   "before a restart also leaves this: pull that lane back by hand or with "
                   "LANE_MOVE LANE=<lane> DISTANCE=-<mm>, after retracting the extruder if the "
                   "swap had drawn the lane into its gears." + tail)
        rig.afc.error.handle_lane_failure.assert_called_once_with(lane, message,
                                                                 pause=in_print)
        assert rig.wire.received == []

    def test_refused_feed(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.refuse = {MSG_FEED_TO_CONTACT: 7}
        assert rig.unit._load_inner(rig.lane("lane1"), rig.extruder) is False
        assert rig.errors() == ["BMCU feed failed for lane1: BMCU BMCU_1: command rejected, "
                                "error 7"]

    def test_follower_refused(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        _arm_load(rig, lane)
        rig.wire.refuse = {MSG_MARK_LOADED: 7}
        assert rig.unit._load_inner(lane, rig.extruder) is False
        assert rig.errors() == ["BMCU could not start following the extruder for lane1: BMCU "
                                "BMCU_1: command rejected, error 7"]
        assert rig.afc.move_e_pos.calls == []

    # After a parked lane swap left a lane waiting at the head

    def _prestage(self, rig: Any, name: str, at_entry: bool = True) -> FakeLane:
        lane = rig.lane(name)
        lane.loaded_to_hub = True
        lane.sensor = at_entry
        rig.unit._parked_swap_prestaged[rig.unit._channel(lane)] = {
            "lane": name, "extruder": rig.extruder.name, "at_entry": at_entry,
            "distance_mm": 955.0, "buffer_pct": 50, "engaged": False, "gripped_mm": 0.0}
        return lane

    def test_the_same_lane_continues_from_its_prestage(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = self._prestage(rig, "lane2")
        assert rig.unit._load_inner(lane, rig.extruder) is True
        assert [item[0] for item in rig.wire.received] == [MSG_MARK_LOADED, MSG_SET_MOTION]
        assert rig.wire.received[1][3] == bytes([1, MOTION_ON_USE])
        assert rig.afc.move_e_pos.calls == [((72.0, 25.0, "tool stn"), {})]
        assert (lane.loaded_to_hub, lane._load_state) == (True, True)
        assert rig.unit._parked_swap_prestaged == {}
        assert rig.logger.messages == [
            ("info", "BMCU load: lane2 was already fed to the toolhead by a parked lane swap, "
                     "continuing from there"),
            ("info", "BMCU load: advancing tool_stn 72mm to nozzle for lane2")]
        assert rig.errors() == []

    def test_a_u1_head_without_pin_tool_start_continues_too(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, tool_start=None)
        rig.extruder.fila_tool_start = object()
        lane = self._prestage(rig, "lane2")
        assert rig.unit._load_inner(lane, rig.extruder) is True
        assert rig.wire.sent(MSG_FEED_TO_CONTACT) == []

    def test_a_partial_prestage_of_the_same_lane_is_fed_the_rest(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = self._prestage(rig, "lane2", at_entry=False)
        lane.sensor_readings = [False, False, False, True, True]
        assert rig.unit._load_inner(lane, rig.extruder) is True
        assert [item[0] for item in rig.wire.received] == [
            MSG_FEED_TO_CONTACT, bmcu_module.MSG_ABORT_OP, MSG_MARK_LOADED, MSG_SET_MOTION]
        assert rig.unit._parked_swap_prestaged == {}
        assert rig.logger.messages[0] == (
            "info", "BMCU load: lane2 was fed part of the way by a parked lane swap, feeding "
                    "the rest")

    def test_another_lanes_prestage_is_pulled_back_first(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        other = self._prestage(rig, "lane2")
        other.sensor_readings = [False]
        lane = rig.lane("lane1")
        _arm_load(rig, lane)
        assert rig.unit._load_inner(lane, rig.extruder) is True
        types = [item[0] for item in rig.wire.received]
        assert types.index(MSG_MARK_UNLOADED) < types.index(MSG_FEED_TO_CONTACT)
        assert rig.wire.sent(MSG_MARK_UNLOADED)[0][3] == bytes([1])
        assert rig.wire.sent(MSG_FEED_TO_CONTACT)[0][3][0] == 0
        assert rig.unit._parked_swap_prestaged == {}
        assert (other.loaded_to_hub, lane.loaded_to_hub, rig.unit._unstaged) == (
            True, True, {"lane2"})
        assert rig.errors() == []

    def test_another_lanes_prestage_that_cannot_be_cleared_fails_the_load(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        self._prestage(rig, "lane2")
        lane = rig.lane("lane1")
        assert rig.unit._load_inner(lane, rig.extruder) is False
        assert rig.errors() == [
            "lane2 was fed to the toolhead of extruder by a parked lane swap and could not be "
            "pulled back before loading lane1: the toolhead sensor still detects filament "
            "after the pull-back.\nTo resolve, pull lane2 back by hand or with LANE_MOVE "
            "LANE=lane2 DISTANCE=-<mm>, after retracting the extruder if the lane is in its "
            "gears, then run AFC_BMCU_STOP UNIT=BMCU_1 to forget the parked swap's feed."]
        assert rig.wire.sent(MSG_FEED_TO_CONTACT) == []
        assert lane.loaded_to_hub is False


    def _gripped(self, rig: Any, name: str, gripped_mm: float) -> FakeLane:
        """A lane a parked swap fed, engaged and drew into the gears, as the wire sees it."""
        lane = self._prestage(rig, name)
        channel = rig.unit._channel(lane)
        record = rig.unit._parked_swap_prestaged[channel]
        record["engaged"] = True
        record["gripped_mm"] = gripped_mm
        rig.wire.route[channel] = ROUTE_LOADED
        rig.wire.motion[channel] = MOTION_ON_USE
        return lane

    def test_the_same_gripped_lane_is_not_engaged_again_and_moves_less(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = self._gripped(rig, "lane2", 20.0)
        assert rig.unit._load_inner(lane, rig.extruder) is True
        # one status read, no feed, no MARK_LOADED, no SET_MOTION
        assert [item[0] for item in rig.wire.received] == [MSG_GET_STATUS]
        # tool_stn 72 less the 20 the gears already took
        assert rig.afc.move_e_pos.calls == [((52.0, 25.0, "tool stn"), {})]
        assert rig.unit._parked_swap_prestaged == {}
        assert rig.logger.messages == [
            ("info", "BMCU load: lane2 was already fed to the toolhead by a parked lane swap, "
                     "continuing from there"),
            ("info", "BMCU load: lane2 is already 20mm into the gears from a parked lane "
                     "swap, advancing that much less"),
            ("info", "BMCU load: advancing tool_stn 52mm to nozzle for lane2")]
        assert rig.errors() == []

    def test_a_gripped_lane_pulled_out_by_hand_is_fed_as_any_load(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = self._gripped(rig, "lane2", 20.0)
        lane.sensor = False
        lane.sensor_readings = [False, False, False, True, True]
        assert rig.unit._load_inner(lane, rig.extruder) is True
        assert [item[0] for item in rig.wire.received] == [
            MSG_MARK_UNLOADED, MSG_FEED_TO_CONTACT, bmcu_module.MSG_ABORT_OP, MSG_MARK_LOADED,
            MSG_SET_MOTION]
        # the full tool_stn, nothing taken off for a grip that is not there
        assert rig.afc.move_e_pos.calls == [((72.0, 25.0, "tool stn"), {})]

    def test_an_engaged_lane_that_left_the_head_is_fed_again_from_idle(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = self._gripped(rig, "lane2", 0.0)
        lane.sensor = False
        lane.sensor_readings = [False, False, False, True, True]
        assert rig.unit._load_inner(lane, rig.extruder) is True
        assert [item[0] for item in rig.wire.received] == [
            MSG_MARK_UNLOADED, MSG_FEED_TO_CONTACT, bmcu_module.MSG_ABORT_OP, MSG_MARK_LOADED,
            MSG_SET_MOTION]

    def test_a_refused_take_back_does_not_stop_the_feed(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = self._gripped(rig, "lane2", 0.0)
        lane.sensor = False
        lane.sensor_readings = [False, False, False, True, True]
        rig.wire.refuse = {MSG_MARK_UNLOADED: 7}
        assert rig.unit._load_inner(lane, rig.extruder) is True
        assert rig.wire.sent(MSG_FEED_TO_CONTACT) != []

    def test_another_lane_backs_the_gripped_lane_out_first(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.extruder.picked = True
        other = self._gripped(rig, "lane2", 20.0)
        other.sensor_readings = [False]
        lane = rig.lane("lane1")
        _arm_load(rig, lane)
        assert rig.unit._load_inner(lane, rig.extruder) is True
        # the extruder reversed tool_stn_unload 100 + short_move_dis 10 before anything else
        assert rig.afc.move_e_pos.calls == [
            ((-110.0, 25.0, "BMCU parked swap back out"), {"wait_tool": True}),
            ((72.0, 25.0, "tool stn"), {})]
        types = [item[0] for item in rig.wire.received]
        assert types.index(MSG_MARK_UNLOADED) < types.index(MSG_FEED_TO_CONTACT)
        assert rig.unit._parked_swap_prestaged == {}
        assert rig.errors() == []

    def test_a_gripped_lane_on_a_head_that_is_not_picked_up_fails_the_load(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        self._gripped(rig, "lane2", 20.0)
        lane = rig.lane("lane1")
        assert rig.unit._load_inner(lane, rig.extruder) is False
        assert rig.errors() == [
            "lane2 was fed to the toolhead of extruder by a parked lane swap and could not be "
            "pulled back before loading lane1: it is 20mm into the gears of extruder and that "
            "head is not picked up.\nTo resolve, pull lane2 back by hand or with LANE_MOVE "
            "LANE=lane2 DISTANCE=-<mm>, after retracting the extruder if the lane is in its "
            "gears, then run AFC_BMCU_STOP UNIT=BMCU_1 to forget the parked swap's feed."]
        assert rig.afc.move_e_pos.calls == []
        assert rig.wire.received == []
        assert rig.unit._parked_swap_prestaged[1]["gripped_mm"] == 20.0

    def test_a_u1_head_sensor_that_sees_filament_refuses_the_feed(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, tool_start=None)
        rig.extruder.fila_tool_start = object()
        lane = rig.lane("lane1")
        lane.sensor = True
        assert rig.unit._load_inner(lane, rig.extruder) is False
        assert rig.errors()[0].startswith(
            "Toolhead sensor detects filament before the BMCU feed for lane1.")
        assert "A parked lane swap that fed a lane to this toolhead" in rig.errors()[0]
        assert rig.wire.received == []

    def test_a_clear_u1_head_sensor_leaves_the_stock_feed_sensorless(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, tool_start=None)
        rig.extruder.fila_tool_start = object()
        lane = rig.lane("lane1")
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 10, "measured_mm": 1010.0}]
        assert rig.unit._load_inner(lane, rig.extruder) is True
        # contact is the arrival, the feed was not ended by the sensor
        assert bmcu_module.MSG_ABORT_OP not in [item[0] for item in rig.wire.received]
        assert rig.errors() == []


class TestAfcBMCURequireExclusiveRoute:
    def _occupy(self, rig: Any, channel: int, route: int = ROUTE_LOADED) -> None:
        rig.wire.route[channel] = route
        connection_of(rig).refresh()
        rig.wire.received.clear()

    def _run(self, rig: Any, name: str = "lane2") -> bool:
        lane = rig.lane(name)
        result: bool = rig.unit._require_exclusive_route(connection_of(rig), lane, rig.extruder,
                                                         rig.unit._channel(lane))
        return result

    def test_no_other_route_loaded(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        assert self._run(rig) is True
        assert (rig.wire.received, rig.errors()) == ([], [])

    def test_its_own_route_loaded_is_not_a_conflict(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        self._occupy(rig, 1)
        assert self._run(rig) is True

    def test_an_uncertain_route_is_not_counted(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        self._occupy(rig, 0, ROUTE_UNCERTAIN)
        assert self._run(rig) is True

    def test_a_route_to_another_head_is_not_counted(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.lane("lane1").extruder_obj = FakeExtruder(name="extruder3")
        self._occupy(rig, 0)
        assert self._run(rig) is True

    def test_a_lane_outside_the_channel_map_is_not_counted(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, lanes=(("lane2", 2),))
        stray = FakeLane("lane9", 9, rig.extruder, rig.hub)
        rig.unit.lanes["lane9"] = stray  # type: ignore[assignment]
        self._occupy(rig, 0)
        assert self._run(rig) is True

    @pytest.mark.parametrize("in_print, tail", [
        (False, ""), (True, "\nOnce cleared, click resume to continue printing")])
    def test_another_route_to_the_head_loaded_is_refused(
            self, monkeypatch: pytest.MonkeyPatch, in_print: bool, tail: str) -> None:
        rig = make_unit(monkeypatch)
        rig.afc.function.in_print.return_value = in_print
        self._occupy(rig, 0)
        assert self._run(rig) is False
        message = ("extruder is already occupied by lane1 (BMCU channel 1 reads LOADED); "
                   "unload that route before loading another lane.\nIts filament may still be "
                   "in the tube from a parked lane swap or an unload whose pull-back did not "
                   "end.\nTo resolve, load lane1 with its own tool change (it feeds from where "
                   "it is), or eject it with LANE_UNLOAD LANE=lane1." + tail)
        rig.afc.error.handle_lane_failure.assert_called_once_with(rig.lane("lane2"), message,
                                                                 pause=in_print)
        assert rig.wire.received == []

    def test_every_occupying_route_is_named(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.route[0] = ROUTE_LOADED
        self._occupy(rig, 3)
        assert self._run(rig) is False
        assert rig.errors() == [
            "extruder is already occupied by lane1 (BMCU channel 1 reads LOADED), lane4 (BMCU "
            "channel 4 reads LOADED); unload that route before loading another lane.\nIts "
            "filament may still be in the tube from a parked lane swap or an unload whose "
            "pull-back did not end.\nTo resolve, load lane1 with its own tool change (it "
            "feeds from where it is), or eject it with LANE_UNLOAD LANE=lane1.\nTo resolve, "
            "load lane4 with its own tool change (it feeds from where it is), or eject it with "
            "LANE_UNLOAD LANE=lane4."]

    def test_an_eject_of_the_occupying_lane_clears_it(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        self._occupy(rig, 0)
        # LANE_UNLOAD reaches eject_lane for a lane not in the toolhead (AFC.py:1514-1527)
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 1}]
        rig.unit.eject_lane(rig.lane("lane1"))
        assert rig.wire.route[0] == ROUTE_EMPTY
        # the BMCU sends its status on a route change (bmcu_protocol.cpp:1784-1796)
        push_status(rig)
        assert self._run(rig) is True

    def test_a_stock_load_refuses_before_it_feeds(self, monkeypatch: pytest.MonkeyPatch) -> None:
        # The owner's head: no pin_tool_start, its own U1 sensor, reading clear
        rig = make_unit(monkeypatch, tool_start=None)
        rig.extruder.fila_tool_start = object()
        self._occupy(rig, 0)
        lane = rig.lane("lane2")
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 10, "measured_mm": 120.0}]
        assert rig.unit.unit_load_lane(lane, rig.extruder) is False
        assert rig.errors()[0].startswith("extruder is already occupied by lane1 (BMCU "
                                          "channel 1 reads LOADED)")
        assert (rig.wire.received, rig.afc.move_e_pos.calls) == ([], [])
        assert lane.status is None

    def test_filament_at_the_sensor_is_reported_first(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        self._occupy(rig, 0)
        lane = rig.lane("lane2")
        lane.sensor = True
        assert rig.unit._load_inner(lane, rig.extruder) is False
        assert len(rig.errors()) == 1
        assert rig.errors()[0].startswith("Toolhead sensor detects filament before the BMCU "
                                          "feed for lane2.")


class TestAfcBMCULoadFollow:
    def test_follows_and_advances(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane3")
        assert rig.unit._load_follow(connection_of(rig), lane, rig.extruder, 2) is True
        assert [item[0] for item in rig.wire.received] == [MSG_MARK_LOADED, MSG_SET_MOTION]
        assert rig.wire.received[1][3] == bytes([2, MOTION_ON_USE])
        assert (rig.wire.route[2], lane.loaded_to_hub, lane._load_state) == (
            ROUTE_LOADED, True, True)
        assert lane.activate_toolhead_extruder.call_count == 1
        assert rig.afc.move_e_pos.calls == [((72.0, 25.0, "tool stn"), {})]
        assert rig.logger.messages == [("info", "BMCU load: advancing tool_stn 72mm to nozzle "
                                                "for lane3")]

    @pytest.mark.parametrize("tool_stn", [0.0, None])
    def test_no_tool_stn_skips_the_nozzle_move(self, monkeypatch: pytest.MonkeyPatch,
                                               tool_stn: Any) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        rig.extruder.tool_stn = tool_stn
        assert rig.unit._load_follow(connection_of(rig), lane, rig.extruder, 0) is True
        assert (rig.afc.move_e_pos.calls, rig.logger.messages) == ([], [])
        assert lane._load_state is True

    def _record(self, engaged: bool, gripped_mm: float) -> Dict[str, Any]:
        return {"lane": "lane1", "extruder": "extruder", "at_entry": True, "distance_mm": 955.0,
                "buffer_pct": 50, "engaged": engaged, "gripped_mm": gripped_mm}

    def test_a_prestage_that_was_not_engaged_is_engaged_here(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        assert rig.unit._load_follow(connection_of(rig), lane, rig.extruder, 0,
                                     self._record(False, 0.0)) is True
        assert [item[0] for item in rig.wire.received] == [MSG_MARK_LOADED, MSG_SET_MOTION]
        assert rig.afc.move_e_pos.calls == [((72.0, 25.0, "tool stn"), {})]
        assert rig.logger.messages == [("info", "BMCU load: advancing tool_stn 72mm to nozzle "
                                                "for lane1")]

    def test_an_engaged_lane_the_bmcu_stopped_following_is_engaged_again(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        rig.wire.route[0] = ROUTE_LOADED
        assert rig.unit._load_follow(connection_of(rig), lane, rig.extruder, 0,
                                     self._record(True, 30.0)) is True
        assert [item[0] for item in rig.wire.received] == [MSG_GET_STATUS, MSG_MARK_LOADED,
                                                           MSG_SET_MOTION]
        assert rig.afc.move_e_pos.calls == [((42.0, 25.0, "tool stn"), {})]

    def test_more_gripped_than_tool_stn_moves_nothing(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        rig.wire.route[0] = ROUTE_LOADED
        rig.wire.motion[0] = MOTION_ON_USE
        assert rig.unit._load_follow(connection_of(rig), lane, rig.extruder, 0,
                                     self._record(True, 80.0)) is True
        assert rig.afc.move_e_pos.calls == []
        assert rig.logger.messages == [
            ("info", "BMCU load: lane1 is already 80mm into the gears from a parked lane "
                     "swap, advancing that much less")]
        assert lane._load_state is True

    def test_follower_refused(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.afc.function.in_print.return_value = True
        lane = rig.lane("lane1")
        rig.wire.refuse = {MSG_SET_MOTION: 7}
        assert rig.unit._load_follow(connection_of(rig), lane, rig.extruder, 0) is False
        message = ("BMCU could not start following the extruder for lane1: BMCU BMCU_1: "
                   "command rejected, error 7")
        rig.afc.error.handle_lane_failure.assert_called_once_with(lane, message, pause=True)
        assert rig.afc.move_e_pos.calls == []
        assert (lane.loaded_to_hub, lane._load_state) == (True, False)


class TestAfcBMCUUnitLoadLane:
    def test_success_finalizes_the_lane(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        _arm_load(rig, lane)
        assert rig.unit.unit_load_lane(lane, rig.extruder) is True
        assert lane.status == AFCLaneState.TOOL_LOADED
        rig.afc.save_vars.assert_called_once_with()
        assert (rig.unit._operation_active, rig.unit._prev_states_stale) == (False, True)

    def test_failure_leaves_the_lane(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = rig.lane("lane1")
        lane.status = AFCLaneState.LOADED
        assert rig.unit.unit_load_lane(lane, rig.extruder) is False
        assert lane.status == AFCLaneState.LOADED
        rig.afc.save_vars.assert_not_called()
        assert rig.unit._operation_active is False


# Unit: unload

def _loaded_lane(rig: Any, name: str = "lane1") -> FakeLane:
    """A lane in the toolhead with the BMCU following it."""
    lane = rig.lane(name)
    lane.tool_loaded = True
    lane.loaded_to_hub = True
    lane._load_state = True
    rig.extruder.lane_loaded = name
    return lane


class TestAfcBMCUUnloadLength:
    def test_hub_unload_length(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.hub.afc_unload_bowden_length = 1234.0
        assert rig.unit._unload_length(rig.lane("lane1")) == 1234.0
        assert rig.logger.messages == []

    def test_hub_without_an_unload_length_uses_the_bowden(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = rig.lane("lane1")

        class _BowdenOnlyHub:
            afc_bowden_length = 850.0
        lane.hub_obj = _BowdenOnlyHub()  # type: ignore[assignment]
        assert rig.unit._unload_length(lane) == 850.0

    def test_hub_without_lengths_uses_unload_retract(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False, values={"unload_retract": 140.0})
        lane = rig.lane("lane1")
        lane.hub_obj = object()  # type: ignore[assignment]
        assert rig.unit._unload_length(lane) == 140.0

    def test_no_hub_uses_unload_retract(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False, values={"unload_retract": 140.0})
        lane = rig.lane("lane1")
        lane.hub_obj = None
        assert rig.unit._unload_length(lane) == 140.0

    def test_longer_than_the_firmware_allows(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.hub.afc_unload_bowden_length = 2400.0
        assert rig.unit._unload_length(rig.lane("lane1")) == 2000.0
        assert rig.logger.messages == [
            ("warning", "BMCU BMCU_1: unload length 2400mm for lane1 is longer than the "
                        "BMCU's 2000mm pull-back, pulling back 2000mm")]

    def test_exactly_the_firmware_limit(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.hub.afc_unload_bowden_length = 2000.0
        assert rig.unit._unload_length(rig.lane("lane1")) == 2000.0
        assert rig.logger.messages == []

    def test_shorter_than_the_firmware_minimum(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.hub.afc_unload_bowden_length = 4.0
        assert rig.unit._unload_length(rig.lane("lane1")) == 10.0


class TestAfcBMCUUnloadInner:
    def test_not_connected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = _loaded_lane(rig)
        assert rig.unit._unload_inner(lane, rig.extruder) is False
        assert rig.errors() == ["BMCU not connected (/dev/ttyACM0)"]
        assert rig.afc.do_tool_cut_tip_form.calls == []  # type: ignore[attr-defined]

    def test_restores_the_pull_back_length_after_success(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        assert rig.unit._unload_inner(lane, rig.extruder) is True
        assert rig.wire.runtime_payloads == [rig.unit._runtime_payload((0, 1000.0)),
                                             default_runtime_payload()]

    def test_restores_the_pull_back_length_after_failure(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        rig.wire.pullback = {"polls": 1, "meters": 0.3, "present": 0}
        assert rig.unit._unload_inner(lane, rig.extruder) is False
        assert rig.wire.runtime_payloads[-1] == default_runtime_payload()

    def test_a_failed_restore_is_ignored(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        conn = connection_of(rig)
        real = conn.runtime_sync

        def runtime_sync(payload: Any = None) -> None:
            if payload is None:
                raise BMCUError("restore refused")
            real(payload)
        conn.runtime_sync = runtime_sync  # type: ignore[method-assign]
        assert rig.unit._unload_inner(lane, rig.extruder) is True

    def test_runout_tail_skips_the_return_check(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig, "lane3")
        assert rig.unit._unload_inner(lane, rig.extruder) is True
        assert rig.logger.messages == [
            ("warning", "BMCU BMCU_1: channel 3 reports no filament at its switch, the tail "
                        "of lane3 has passed the BMCU (runout). The pull-back cannot be "
                        "verified; check the filament path by hand afterwards.")]
        assert rig.errors() == []


class TestAfcBMCUUnloadSteps:
    def _run(self, rig: Any, lane: FakeLane, tail_present: bool = True,
             retract_mm: float = 1000.0) -> bool:
        return rig.unit._unload_steps(connection_of(rig), lane, rig.extruder,
                                      rig.unit._channel(lane), tail_present, retract_mm)

    def test_full_unload(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig, "lane2")
        assert self._run(rig, lane) is True
        assert [item[0] for item in rig.wire.received] == [
            MSG_RUNTIME_SYNC, MSG_SET_MOTION, MSG_SET_MOTION, MSG_GET_STATUS, MSG_GET_STATUS,
            MSG_MARK_UNLOADED]
        assert rig.wire.runtime_payloads == [rig.unit._runtime_payload((1, 1000.0))]
        motions = [item[3] for item in rig.wire.sent(MSG_SET_MOTION)]
        assert motions == [bytes([1, MOTION_BEFORE_PULL_BACK]), bytes([1, MOTION_PULL_BACK])]
        assert rig.wire.route[1] == ROUTE_EMPTY
        assert rig.afc.do_tool_cut_tip_form.calls == [  # type: ignore[attr-defined]
            ((lane, rig.extruder), {})]
        assert rig.afc.move_e_pos.calls == [((-100.0, 25.0, "BMCU STN unload"),
                                             {"wait_tool": True})]
        rig.afc.function.log_toolhead_pos.assert_called_once_with("BMCU STN unload after ")
        assert lane.unsync_to_extruder.call_count == 1
        assert (lane.loaded_to_hub, lane._load_state, lane.current_led_state) == (
            True, False, "tool_unloaded")
        assert rig.logger.messages == []
        assert rig.errors() == []

    def test_no_tool_stn_unload_skips_the_extruder_retract(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        rig.extruder.tool_stn_unload = 0.0
        assert self._run(rig, lane) is True
        assert rig.afc.move_e_pos.calls == []
        rig.afc.function.log_toolhead_pos.assert_not_called()

    def test_prepare_refused(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        rig.wire.refuse = {MSG_RUNTIME_SYNC: 35}
        assert self._run(rig, lane) is False
        assert rig.errors() == ["BMCU could not prepare the unload for lane1: BMCU BMCU_1: "
                                "command rejected, error 35"]
        assert rig.afc.do_tool_cut_tip_form.calls == []  # type: ignore[attr-defined]

    def test_filament_stuck_at_the_sensor_fails(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        lane.sensor = True
        assert self._run(rig, lane) is False
        assert rig.wire.sent(MSG_MARK_UNLOADED) == []
        assert [item[3] for item in rig.wire.sent(MSG_SET_MOTION)] == [
            bytes([0, MOTION_BEFORE_PULL_BACK])]
        assert lane.loaded_to_hub is True

    def test_buffer_never_ready(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        rig.wire.buffer_pct[0] = 99
        connection_of(rig).refresh()
        assert self._run(rig, lane) is False
        assert rig.errors() == ["BMCU pull-back failed for lane1: BMCU BMCU_1: buffer stayed "
                                "at 99% before the pull-back"]

    def test_filament_that_does_not_come_back(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.afc.function.in_print.return_value = True
        lane = _loaded_lane(rig)
        rig.wire.pullback = {"polls": 1, "meters": 0.3, "present": 0}
        assert self._run(rig, lane) is False
        message = ("filament of lane1 did not return to BMCU channel 1 after a 300mm pull-back, "
                   "check whether it is stuck in the tube or has left the BMCU")
        rig.afc.error.handle_lane_failure.assert_called_once_with(lane, message, pause=True)
        assert rig.wire.sent(MSG_MARK_UNLOADED) == []

    def test_runout_tail_is_not_checked(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        rig.wire.pullback = {"polls": 1, "meters": 0.3, "present": 0}
        assert self._run(rig, lane, tail_present=False) is True
        assert rig.errors() == []

    def test_failed_final_refresh_uses_the_cache(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        conn = connection_of(rig)
        real = conn.refresh
        calls: List[int] = []

        def refresh() -> Dict[str, Any]:
            calls.append(1)
            if len(calls) == 2:
                raise BMCUTimeoutError("no status")
            return real()
        conn.refresh = refresh  # type: ignore[method-assign]
        assert self._run(rig, lane) is True
        assert rig.logger.messages == [("debug", "BMCU BMCU_1: status refresh after the "
                                                 "pull-back failed: no status")]

    def test_mark_unloaded_refused_is_a_warning(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        rig.wire.refuse = {MSG_MARK_UNLOADED: 7}
        assert self._run(rig, lane) is True
        assert rig.logger.messages == [("warning", "BMCU BMCU_1: could not mark channel 1 "
                                                   "unloaded: BMCU BMCU_1: command rejected, "
                                                   "error 7")]
        assert lane.loaded_to_hub is True


class TestAfcBMCUUnitUnloadLane:
    def test_success_finalizes_the_lane(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        assert rig.unit.unit_unload_lane(lane, rig.extruder) is True
        assert rig.afc.move_e_pos.calls[0] == ((-2, 25.0, "Quick Pull"), {"wait_tool": False})
        assert (lane.disable_buffer.call_count, lane.sync_to_extruder.call_count,
                lane.select_lane.call_count) == (1, 1, 1)
        assert lane.set_tool_unloaded.calls == [((), {"normal_toolchange": True})]
        assert lane.status == AFCLaneState.NONE
        rig.afc.save_vars.assert_called_once_with()
        rig.printer._gcode.run_script_from_command.assert_not_called()
        assert (rig.unit._operation_active, rig.unit._prev_states_stale) == (False, True)

    def test_runs_the_post_unload_macro(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.afc.post_unload_macro = "MY_POST_UNLOAD"
        lane = _loaded_lane(rig)
        assert rig.unit.unit_unload_lane(lane, rig.extruder) is True
        rig.printer._gcode.run_script_from_command.assert_called_once_with("MY_POST_UNLOAD")

    def test_failure_keeps_the_unloading_status(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = _loaded_lane(rig)
        assert rig.unit.unit_unload_lane(lane, rig.extruder) is False
        assert lane.status == AFCLaneState.TOOL_UNLOADING
        assert lane.set_tool_unloaded.called is False
        rig.afc.save_vars.assert_not_called()
        assert rig.unit._operation_active is False


class TestAfcBMCUClearToolheadSensor:
    def test_clear_at_once(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        assert rig.unit._clear_toolhead_sensor(lane, rig.extruder) is True
        assert (rig.afc.move_e_pos.calls, rig.logger.messages) == ([], [])

    def test_clears_after_extra_retracts(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.sensor_readings = [True, True, False]
        assert rig.unit._clear_toolhead_sensor(lane, rig.extruder) is True
        assert rig.afc.move_e_pos.calls == [((-10.0, 25.0, "BMCU STN unload retry"),
                                             {"wait_tool": True})] * 2
        assert rig.logger.messages == [
            ("info", "BMCU unload: toolhead sensor still triggered for lane1, extra retract 1/2"),
            ("info", "BMCU unload: toolhead sensor still triggered for lane1, extra retract 2/2")]

    def test_still_detected_is_a_failed_unload(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.sensor = True
        assert rig.unit._clear_toolhead_sensor(lane, rig.extruder) is False
        assert len(rig.afc.move_e_pos.calls) == 2
        assert rig.errors() == ["filament of lane1 is still detected at the toolhead sensor "
                                "after retracting tool_stn_unload (100mm) and 2 extra moves, "
                                "the unload failed. Check the toolhead for a jam before "
                                "resuming."]

    def test_no_extra_attempts_configured(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.tool_max_unload_attempts = None  # type: ignore[assignment]
        lane.sensor = True
        assert rig.unit._clear_toolhead_sensor(lane, rig.extruder) is False
        assert rig.afc.move_e_pos.calls == []
        assert "and 0 extra moves" in rig.errors()[0]

    def test_no_sensor_never_reads_it(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, tool_start=None)
        lane = rig.lane("lane1")
        lane.sensor = True
        assert rig.unit._clear_toolhead_sensor(lane, rig.extruder) is True
        assert rig.errors() == []


# Unit: parked lane swap

IDLE_STOP = [MSG_GET_STATUS, MSG_SET_MOTION, MSG_GET_STATUS]


def _types(rig: Any) -> List[int]:
    """
    :return list: the message ids the unit sent, in order
    """
    return [item[0] for item in rig.wire.received]


def _motions(rig: Any) -> List[bytes]:
    """
    :return list: the SET_MOTION payloads the unit sent, in order
    """
    return [item[3] for item in rig.wire.sent(MSG_SET_MOTION)]


def _hold_state(rig: Any) -> Any:
    """
    :return tuple: the sync flag, its hold count and the parked swap's channel sets
    """
    unit = rig.unit
    return (unit._operation_active, unit._operation_holds, set(unit._parked_swap_held),
            dict(unit._parked_swap_tail), set(unit._parked_swap_running),
            set(unit._parked_swap_aborted))


RELEASED = (False, 0, set(), {}, set(), set())


def _pre_tipped(rig: Any, name: str = "lane1") -> FakeLane:
    """A lane in the toolhead whose parked_swap_pre_tip has run, with the records cleared."""
    lane = _loaded_lane(rig, name)
    channel = rig.unit._channel(lane)
    rig.wire.route[channel] = ROUTE_LOADED
    rig.wire.motion[channel] = MOTION_ON_USE
    connection_of(rig).refresh()
    assert rig.unit.parked_swap_pre_tip(lane, rig.extruder) == (True, "")
    rig.wire.received.clear()
    rig.wire.runtime_payloads.clear()
    rig.logger.messages.clear()
    rig.unit._prev_states_stale = False
    return lane


class _NoCommitWire(BmcuWire):
    """A firmware model that acknowledges MARK_UNLOADED without changing the route."""

    def reply(self, msg_type: int, seq: int, cmd_id: int, payload: bytes) -> List[bytes]:
        """
        :return list: the normal answer, except MARK_UNLOADED is acknowledged and ignored
        """
        if msg_type == MSG_MARK_UNLOADED:
            self.received.append((msg_type, seq, cmd_id, payload))
            return [self._frame(MSG_ACK, cmd_id, ack_payload(cmd_id))]
        return super().reply(msg_type, seq, cmd_id, payload)


class TestAfcBMCUParkedSwapHold:
    def test_takes_one_hold_per_channel(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._parked_swap_hold(2)
        assert (rig.unit._operation_active, rig.unit._operation_holds,
                rig.unit._parked_swap_held) == (True, 1, {2})
        rig.unit._parked_swap_hold(2)
        assert (rig.unit._operation_holds, rig.unit._parked_swap_held) == (1, {2})
        rig.unit._parked_swap_hold(0)
        assert (rig.unit._operation_holds, rig.unit._parked_swap_held) == (2, {0, 2})


class TestAfcBMCUParkedSwapRelease:
    def test_gives_the_hold_back_once(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._parked_swap_hold(1)
        rig.unit._parked_swap_release(1)
        assert (rig.unit._operation_active, rig.unit._operation_holds,
                rig.unit._parked_swap_held, rig.unit._prev_states_stale) == (
            False, 0, set(), True)

    def test_a_channel_without_a_hold_releases_nothing(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._parked_swap_hold(1)
        rig.unit._parked_swap_release(3)
        assert (rig.unit._operation_active, rig.unit._operation_holds,
                rig.unit._parked_swap_held, rig.unit._prev_states_stale) == (
            True, 1, {1}, False)


class TestAfcBMCUParkedSwapWaitEnded:
    def test_nothing_running_returns_at_once(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        assert rig.unit._parked_swap_wait_ended(0, "moving lane1") is True
        assert (rig.reactor.pauses, rig.unit._parked_swap_aborted,
                rig.unit._parked_swap_stop_cause) == ([], set(), {})

    def test_tells_the_method_to_stop_and_waits_for_it(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._parked_swap_running.add(2)
        seen: List[Any] = []

        def method_ends(now: float) -> None:
            seen.append(set(rig.unit._parked_swap_aborted))
            if len(seen) == 3:
                rig.unit._parked_swap_running.discard(2)
        rig.reactor.on_pause = method_ends
        start = rig.reactor.monotonic()
        assert rig.unit._parked_swap_wait_ended(2, "moving lane3") is True
        assert rig.unit._parked_swap_stop_cause == {2: "moving lane3"}
        assert seen == [{2}] * 3
        assert rig.reactor.monotonic() == pytest.approx(start + 0.3)
        assert rig.logger.messages == []

    def test_a_method_that_never_ends_is_reported(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._parked_swap_running.add(2)
        start = rig.reactor.monotonic()
        assert rig.unit._parked_swap_wait_ended(2, "moving lane3") is False
        assert rig.reactor.monotonic() >= start + 10.0
        assert rig.logger.messages == [("error", "BMCU BMCU_1: the parked swap on channel 3 "
                                                 "did not stop in 10s")]

    @pytest.mark.parametrize("stock", ["unit_load_lane", "unit_unload_lane"])
    def test_a_stock_operation_waits_for_the_method_first(
            self, monkeypatch: pytest.MonkeyPatch, stock: str) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig) if stock == "unit_unload_lane" else rig.lane("lane1")
        if stock == "unit_load_lane":
            _arm_load(rig, lane)
        rig.unit._parked_swap_running.add(0)
        order: List[str] = []

        def method_ends(now: float) -> None:
            rig.reactor.on_pause = None
            order.append(f"method ended, {len(rig.wire.received)} frames, status "
                         f"{lane.status}")
            rig.unit._parked_swap_running.discard(0)
        rig.reactor.on_pause = method_ends
        assert getattr(rig.unit, stock)(lane, rig.extruder) is True
        # The stock operation had sent nothing and written nothing when the method ended.
        assert order == ["method ended, 0 frames, status None"]
        assert rig.wire.received != []


class TestAfcBMCUParkedSwapCleanupLinkDown:
    def test_a_reconnect_sends_the_configured_length(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        assert rig.unit.parked_swap_pre_tip_docked(lane, rig.extruder) == (True, "")
        conn = connection_of(rig)
        assert conn.runtime_payload == rig.unit._runtime_payload()
        assert conn.runtime_payload != default_runtime_payload()
        conn.disconnect()
        rig.unit._parked_swap_cleanup(None, 0)
        assert (rig.unit._parked_swap_lengths, conn.runtime_payload) == (
            {}, default_runtime_payload())
        rig.wire.runtime_payloads.clear()
        conn.connect()
        assert rig.wire.runtime_payloads == [default_runtime_payload()]

    def test_without_a_connection_at_all(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._parked_swap_lengths[0] = 1000.0
        rig.unit._parked_swap_hold(0)
        rig.unit._parked_swap_cleanup(None, 0)
        assert (rig.unit._parked_swap_lengths, rig.unit._operation_active) == ({}, False)


class TestAfcBMCUParkedSwapCleanupHubSignal:
    """_parked_swap_cleanup sets the lane's virtual hub signal from AFC's state again."""

    @pytest.mark.parametrize("tool_loaded", [False, True])
    def test_follows_afcs_state(self, monkeypatch: pytest.MonkeyPatch,
                                tool_loaded: bool) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig, "lane2")
        lane._load_state = not tool_loaded
        lane.tool_loaded = tool_loaded
        other = rig.lane("lane1")
        other._load_state = True
        rig.unit._parked_swap_cleanup(connection_of(rig), 1)
        assert lane._load_state is tool_loaded
        # only the channel's own lane
        assert other._load_state is True

    def test_a_channel_without_a_lane(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, lanes=(("lane1", 1),))
        lane = rig.lane("lane1")
        lane._load_state = True
        rig.unit._parked_swap_hold(3)
        rig.unit._parked_swap_cleanup(connection_of(rig), 3)
        assert (lane._load_state, rig.unit._operation_active) == (True, False)

    def test_a_cancelled_pull_back_leaves_afcs_hub_test_passing(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig, "lane1")
        # the release wrote the lane out of the head while the sync was held
        lane.tool_loaded = False
        assert lane._load_state is True
        rig.wire.pullback = None
        stop = stop_at(4)
        assert rig.unit.parked_swap_pull_back(lane, rig.extruder, stop) == (False, "stopped")
        assert afc_hub.state.fget(rig.hub) is False
        assert _afc_would_load(rig, lane) is True


def _ends_after(rig: Any, channel: int, pauses: int) -> List[int]:
    """
    Let a parked swap method on channel run for that many reactor pauses, then end it.

    :return list: the number of frames sent at each pause, for the order of events
    """
    rig.unit._parked_swap_running.add(channel)
    frames: List[int] = []

    def tick(now: float) -> None:
        frames.append(len(rig.wire.received))
        if len(frames) == pauses:
            rig.reactor.on_pause = None
            rig.unit._parked_swap_running.discard(channel)
    rig.reactor.on_pause = tick
    return frames


class TestAfcBMCUParkedSwapStopReason:
    def test_plain_when_the_swap_stopped_itself(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        assert rig.unit._parked_swap_stop_reason(0) == "stopped"

    def test_names_what_stopped_it(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._parked_swap_stop_cause[0] = "moving lane1"
        assert rig.unit._parked_swap_stop_reason(0) == "stopped by moving lane1"
        assert rig.unit._parked_swap_stop_reason(1) == "stopped"


class TestAfcBMCUParkedSwapClearStop:
    def test_forgets_the_flag_and_the_cause(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._parked_swap_aborted.update({0, 1})
        rig.unit._parked_swap_stop_cause.update({0: "moving lane1", 1: "AFC_BMCU_STOP"})
        rig.unit._parked_swap_clear_stop(0)
        rig.unit._parked_swap_clear_stop(2)
        assert (rig.unit._parked_swap_aborted, rig.unit._parked_swap_stop_cause) == (
            {1}, {1: "AFC_BMCU_STOP"})


class TestAfcBMCUParkedSwapStoppedByAHandMove:
    """A swap method stopped from outside names what stopped it in its reason."""

    def test_a_pull_back_stopped_by_a_hand_move(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        rig.wire.pullback = None

        def hand_move_during_the_pull_back(now: float) -> None:
            rig.reactor.on_pause = None
            rig.unit.lane_move(rig.lane("lane1"), 30.0, None)
        # the hand move comes in during the swap's own wait
        rig.reactor.on_pause = hand_move_during_the_pull_back
        ended: List[Any] = []
        real = rig.unit._parked_swap_wait_ended

        def wait(channel: int, cause: str) -> bool:
            # stand-in for the reactor running the swap's greenlet to its end
            rig.unit._parked_swap_aborted.add(channel)
            rig.unit._parked_swap_stop_cause[channel] = cause
            ended.append(cause)
            return True
        rig.unit._parked_swap_wait_ended = wait  # type: ignore[method-assign]
        assert rig.unit.parked_swap_pull_back(lane, rig.extruder, StopScript()) == (
            False, "stopped by moving lane1")
        rig.unit._parked_swap_wait_ended = real  # type: ignore[method-assign]
        assert ended == ["moving lane1"]
        assert rig.unit._parked_swap_stop_cause == {}

    @pytest.mark.parametrize("stock, cause", [
        ("unit_load_lane", "the stock load of lane1"),
        ("unit_unload_lane", "the stock unload of lane1")])
    def test_a_feed_stopped_by_a_stock_operation(self, monkeypatch: pytest.MonkeyPatch,
                                                 stock: str, cause: str) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        rig.unit._parked_swap_running.add(0)
        seen: List[str] = []

        def method_ends(now: float) -> None:
            rig.reactor.on_pause = None
            seen.append(rig.unit._parked_swap_stop_reason(0))
            rig.unit._parked_swap_running.discard(0)
        rig.reactor.on_pause = method_ends
        if stock == "unit_load_lane":
            _arm_load(rig, lane)
        else:
            _loaded_lane(rig)
        getattr(rig.unit, stock)(lane, rig.extruder)
        assert seen == [f"stopped by {cause}"]

    def test_a_partial_prestage_finish_stopped_from_outside(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, at_entry=False)

        def stop_once(now: float) -> None:
            rig.reactor.on_pause = None
            rig.unit._parked_swap_aborted.add(1)
            rig.unit._parked_swap_stop_cause[1] = "AFC_BMCU_STOP"
        rig.reactor.on_pause = stop_once
        assert rig.unit.parked_swap_engage(lane, rig.extruder) == (
            False, "stopped by AFC_BMCU_STOP")


class TestAfcBMCUParkedSwapYield:
    def test_nothing_on_the_channel(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._parked_swap_held.add(1)
        assert rig.unit._parked_swap_yield(0, "moving lane1") is True
        assert (rig.logger.messages, rig.reactor.pauses) == ([], [])

    def test_a_running_method_is_stopped_and_waited_for(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        _ends_after(rig, 0, 2)
        assert rig.unit._parked_swap_yield(0, "moving lane1") is True
        assert rig.unit._parked_swap_aborted == {0}
        assert rig.logger.messages == [
            ("info", "BMCU BMCU_1: moving lane1 stops the parked swap running on channel 1 "
                     "and waits for it to end")]

    def test_a_method_that_does_not_end_refuses(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit._parked_swap_running.add(0)
        assert rig.unit._parked_swap_yield(0, "moving lane1") is False
        assert rig.logger.messages == [
            ("info", "BMCU BMCU_1: moving lane1 stops the parked swap running on channel 1 "
                     "and waits for it to end"),
            ("error", "BMCU BMCU_1: the parked swap on channel 1 did not stop in 10s"),
            ("error", "BMCU BMCU_1: moving lane1 refused, the parked swap on channel 1 did "
                      "not end")]

    @pytest.mark.parametrize("held, tail", [(True, False), (False, True), (True, True)])
    def test_a_channel_held_without_a_method_running_passes(
            self, monkeypatch: pytest.MonkeyPatch, held: bool, tail: bool) -> None:
        # the release's own buffer retract on a ramming head comes through here
        rig = make_unit(monkeypatch, connected=False)
        if held:
            rig.unit._parked_swap_held.add(0)
        if tail:
            rig.unit._parked_swap_tail[0] = True
        assert rig.unit._parked_swap_yield(0, "moving lane1") is True
        assert (rig.reactor.pauses, rig.logger.messages) == ([], [])


class TestAfcBMCUHandCommandsDuringAParkedSwap:
    """LANE_MOVE (lane_move) and LANE_UNLOAD (eject_lane) on a channel a swap works on."""

    def test_a_move_waits_for_the_running_method_then_runs(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        frames = _ends_after(rig, 0, 2)
        rig.unit.lane_move(rig.lane("lane1"), -40.0, None)
        # nothing was sent while the method ran, and it was told what stopped it
        assert frames == [0, 0]
        assert rig.unit._parked_swap_stop_cause == {0: "moving lane1"}
        assert rig.wire.runtime_payloads == [rig.unit._runtime_payload((0, 40.0)),
                                             default_runtime_payload()]
        assert rig.logger.messages == [
            ("info", "BMCU BMCU_1: moving lane1 stops the parked swap running on channel 1 "
                     "and waits for it to end")]

    def test_the_releases_own_buffer_retract_runs_and_keeps_the_swaps_length(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        # a ramming head: the attached release retracts the outgoing lane to the buffer's
        # trailing switch through lane_move while the channel is held, no method running
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        assert rig.unit.parked_swap_pre_tip(lane, rig.extruder) == (True, "")
        rig.wire.received.clear()
        rig.wire.runtime_payloads.clear()
        rig.unit.lane_move(lane, -10.0, None)
        held = [1000.0, 200.0, 200.0, 200.0]
        assert rig.wire.runtime_payloads == [
            rig.unit._runtime_payload((0, 10.0)),
            pack_runtime_sync(82, 80.0, 80.0, 12.0, 20000.0, 40, held, [120.0] * 4,
                              (255, 255, 255))]
        assert _motions(rig) == [bytes([0, MOTION_PULL_BACK])]
        assert rig.unit._parked_swap_lengths == {0: 1000.0}
        assert rig.logger.messages == []

    def test_a_move_of_a_waiting_prestage_is_refused(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        rig.unit.lane_move(lane, -40.0, None)
        assert rig.wire.received == []
        assert rig.logger.messages == [
            ("error", "BMCU BMCU_1: moving lane2 refused. " + LANE2_TEXT)]
        assert rig.unit.parked_swap_holds(lane) is True

    def test_the_finishs_buffer_check_on_a_ramming_head_moves_the_lane(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        # tool_start buffer: after the engage the finish retracts short_move_dis steps
        # through AFC's lane move until the buffer compresses
        rig = make_unit(monkeypatch, tool_start="buffer")
        lane = _prestage(rig, "lane2")
        assert rig.unit.parked_swap_engage(lane, rig.extruder) == (True, "")
        rig.wire.received.clear()
        rig.wire.runtime_payloads.clear()
        rig.logger.messages.clear()
        rig.unit.lane_move(lane, -lane.short_move_dis, None)
        assert rig.wire.runtime_payloads == [rig.unit._runtime_payload((1, 10.0)),
                                             default_runtime_payload()]
        assert _motions(rig) == [bytes([1, MOTION_PULL_BACK])]
        assert rig.logger.messages == []

    def test_a_hand_move_after_a_good_finish_runs(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        assert rig.unit.parked_swap_engage(lane, rig.extruder) == (True, "")
        # the finish marked it loaded; the record stands until the lane is unloaded
        lane.tool_loaded = True
        rig.wire.received.clear()
        rig.logger.messages.clear()
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 1, "measured_mm": 30.0}]
        rig.unit.lane_move(lane, 30.0, None)
        assert rig.wire.sent(MSG_FEED_DISTANCE) != []
        assert rig.logger.messages == []

    def test_an_eject_over_a_stuck_method_is_refused(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit._parked_swap_running.add(1)
        lane = rig.lane("lane2")
        lane.loaded_to_hub = True
        rig.unit.eject_lane(lane)
        assert rig.wire.received == []
        assert lane.loaded_to_hub is True
        assert rig.logger.messages[-1] == (
            "error", "BMCU BMCU_1: ejecting lane2 refused, the parked swap on channel 2 did "
                     "not end")

    def test_a_move_over_a_stuck_method_is_refused(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit._parked_swap_running.add(0)
        rig.unit.lane_move(rig.lane("lane1"), 30.0, None)
        assert rig.wire.received == []
        assert [level for level, _text in rig.logger.messages] == ["info", "error", "error"]
        assert rig.logger.messages[-1] == (
            "error", "BMCU BMCU_1: moving lane1 refused, the parked swap on channel 1 did not "
                     "end")

    def test_an_eject_waits_for_the_running_method_then_runs(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        frames = _ends_after(rig, 1, 2)
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 1}]
        rig.unit.eject_lane(rig.lane("lane2"))
        assert frames == [0, 0]
        assert rig.wire.sent(MSG_CHANNEL_RETRACT) != []
        assert rig.logger.messages == [
            ("info", "BMCU BMCU_1: ejecting lane2 stops the parked swap running on channel 2 "
                     "and waits for it to end")]

    def test_an_eject_of_a_held_channel_is_left_to_the_module(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        # the parked swap module refuses LANE_UNLOAD for the whole job; the unit lets it by
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        assert rig.unit.parked_swap_pre_tip_docked(lane, rig.extruder) == (True, "")
        lane.tool_loaded = False
        rig.wire.received.clear()
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 1}]
        rig.unit.eject_lane(lane)
        assert rig.wire.sent(MSG_CHANNEL_RETRACT) != []
        assert rig.logger.messages == []

    def test_a_move_of_another_channel_keeps_the_swaps_length(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        assert rig.unit.parked_swap_pre_tip_docked(lane, rig.extruder) == (True, "")
        rig.wire.runtime_payloads.clear()
        rig.unit.lane_move(rig.lane("lane2"), -40.0, None)
        held = [1000.0, 200.0, 200.0, 200.0]
        moving = [1000.0, 40.0, 200.0, 200.0]
        assert rig.wire.runtime_payloads == [
            pack_runtime_sync(82, 80.0, 80.0, 12.0, 20000.0, 40, moving, [120.0] * 4,
                              (255, 255, 255)),
            pack_runtime_sync(82, 80.0, 80.0, 12.0, 20000.0, 40, held, [120.0] * 4,
                              (255, 255, 255))]
        assert rig.logger.messages == []
        # and the swap's own clean-up puts every channel back to the configured length
        rig.wire.runtime_payloads.clear()
        rig.unit.parked_swap_abort(lane)
        assert rig.wire.runtime_payloads == [default_runtime_payload()]
        assert (rig.unit._parked_swap_lengths,
                connection_of(rig).runtime_payload) == ({}, default_runtime_payload())

    def test_a_stock_unload_of_another_channel_keeps_the_swaps_length(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        assert rig.unit.parked_swap_pre_tip_docked(lane, rig.extruder) == (True, "")
        other = _loaded_lane(rig, "lane2")
        rig.wire.runtime_payloads.clear()
        assert rig.unit._unload_inner(other, rig.extruder) is True
        held = [1000.0, 200.0, 200.0, 200.0]
        both = [1000.0, 1000.0, 200.0, 200.0]
        assert rig.wire.runtime_payloads == [
            pack_runtime_sync(82, 80.0, 80.0, 12.0, 20000.0, 40, both, [120.0] * 4,
                              (255, 255, 255)),
            pack_runtime_sync(82, 80.0, 80.0, 12.0, 20000.0, 40, held, [120.0] * 4,
                              (255, 255, 255))]


class TestAfcBMCUParkedSwapCleanup:
    def test_restores_the_length_and_releases(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        _pre_tipped(rig)
        rig.unit._parked_swap_cleanup(connection_of(rig), 0)
        assert rig.wire.runtime_payloads == [default_runtime_payload()]
        assert _hold_state(rig) == RELEASED

    def test_an_unprepared_channel_sends_nothing(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit._parked_swap_hold(0)
        rig.unit._parked_swap_cleanup(connection_of(rig), 0)
        assert rig.wire.received == []
        assert _hold_state(rig) == RELEASED

    def test_link_down_still_releases(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        _pre_tipped(rig)
        rig.unit._parked_swap_cleanup(None, 0)
        assert rig.wire.received == []
        assert _hold_state(rig) == RELEASED

    def test_a_failed_restore_is_ignored(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        _pre_tipped(rig)
        rig.wire.refuse = {MSG_RUNTIME_SYNC: 35}
        rig.unit._parked_swap_cleanup(connection_of(rig), 0)
        assert _types(rig) == [MSG_RUNTIME_SYNC]
        assert _hold_state(rig) == RELEASED


class TestAfcBMCUParkedSwapStopChannel:
    def test_stops_the_channel(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.motion[1] = MOTION_PULL_BACK
        rig.unit._parked_swap_stop_channel(connection_of(rig), 1)
        assert _types(rig) == IDLE_STOP
        assert rig.wire.motion[1] == MOTION_IDLE
        assert rig.logger.messages == []

    def test_a_channel_that_does_not_stop_stops_them_all(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        wire = _StuckMotionWire()
        rig = make_unit(monkeypatch, wire=wire)
        wire.motion = [MOTION_ON_USE, MOTION_PULL_BACK, MOTION_IDLE, MOTION_IDLE]
        rig.unit._parked_swap_stop_channel(connection_of(rig), 1)
        assert _types(rig) == IDLE_STOP + [MSG_STOP_ALL]
        assert wire.motion == [MOTION_IDLE] * 4
        assert rig.logger.messages == [
            ("error", "BMCU BMCU_1: could not stop channel 2 (BMCU BMCU_1: channel 2 did not "
                      "stop), stopping every channel")]

    def test_a_failed_stop_all_is_ignored(self, monkeypatch: pytest.MonkeyPatch) -> None:
        wire = _StuckMotionWire()
        rig = make_unit(monkeypatch, wire=wire)
        wire.motion[1] = MOTION_PULL_BACK
        wire.refuse = {MSG_STOP_ALL: 7}
        rig.unit._parked_swap_stop_channel(connection_of(rig), 1)
        assert _types(rig)[-1] == MSG_STOP_ALL
        assert wire.motion[1] == MOTION_PULL_BACK
        assert rig.logger.messages == [
            ("error", "BMCU BMCU_1: could not stop channel 2 (BMCU BMCU_1: channel 2 did not "
                      "stop), stopping every channel")]


class TestAfcBMCUParkedSwapStopCheck:
    def test_follows_the_callers_test(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        should_stop = StopScript(False, True)
        stop = rig.unit._parked_swap_stop_check(1, should_stop)
        assert [stop(), stop(), stop()] == [False, True, False]
        assert should_stop.calls == 3

    def test_a_truthy_answer_is_a_bool(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        truthy: Any = lambda: "yes"
        stop = rig.unit._parked_swap_stop_check(1, truthy)
        assert stop() is True

    def test_an_aborted_channel_stops_without_asking(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        should_stop = StopScript()
        stop = rig.unit._parked_swap_stop_check(1, should_stop)
        rig.unit._parked_swap_aborted.add(1)
        assert (stop(), should_stop.calls) == (True, 0)

    def test_another_channels_abort_does_not_stop_it(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        stop = rig.unit._parked_swap_stop_check(1, StopScript())
        rig.unit._parked_swap_aborted.add(2)
        assert stop() is False


class TestAfcBMCUParkedSwapStopped:
    def test_stops_the_channel_and_reports_stopped(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.motion[3] = MOTION_PULL_BACK
        assert rig.unit._parked_swap_stopped(connection_of(rig), 3) == (False, "stopped")
        assert _types(rig) == IDLE_STOP
        assert rig.wire.motion[3] == MOTION_IDLE


class TestAfcBMCUParkedSwapPrepare:
    def test_sets_the_length_eases_the_buffer_and_holds(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig, "lane2")
        start = rig.reactor.monotonic()
        assert rig.unit._parked_swap_prepare(connection_of(rig), lane, 1) == (True, "")
        assert _types(rig) == [MSG_RUNTIME_SYNC, MSG_SET_MOTION]
        # FakeHub: afc_unload_bowden_length is its 900 mm bowden plus 100
        assert rig.wire.runtime_payloads == default_runtime_payload_for(1000.0, 1)
        assert _motions(rig) == [bytes([1, MOTION_BEFORE_PULL_BACK])]
        assert rig.reactor.pauses == [pytest.approx(start + 0.2)]
        assert _hold_state(rig) == (True, 1, {1}, {1: True}, set(), set())
        assert rig.logger.messages == []

    def test_without_the_pause(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig, "lane2")
        assert rig.unit._parked_swap_prepare(connection_of(rig), lane, 1, False) == (True, "")
        assert _types(rig) == [MSG_RUNTIME_SYNC, MSG_SET_MOTION]
        assert _motions(rig) == [bytes([1, MOTION_BEFORE_PULL_BACK])]
        assert rig.reactor.pauses == []
        assert _hold_state(rig) == (True, 1, {1}, {1: True}, set(), set())

    def test_a_runout_tail_is_remembered_and_warned_about(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig, "lane3")
        assert rig.unit._parked_swap_prepare(connection_of(rig), lane, 2) == (True, "")
        assert rig.unit._parked_swap_tail == {2: False}
        assert rig.logger.messages == [
            ("warning", "BMCU BMCU_1: channel 3 reports no filament at its switch, the tail "
                        "of lane3 has passed the BMCU (runout). The pull-back cannot be "
                        "verified; check the filament path by hand afterwards.")]

    @pytest.mark.parametrize("refused, sent", [
        (MSG_RUNTIME_SYNC, [MSG_RUNTIME_SYNC]),
        (MSG_SET_MOTION, [MSG_RUNTIME_SYNC, MSG_SET_MOTION])])
    def test_refused(self, monkeypatch: pytest.MonkeyPatch, refused: int,
                     sent: List[int]) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        rig.wire.refuse = {refused: 35}
        assert rig.unit._parked_swap_prepare(connection_of(rig), lane, 0) == (
            False, "BMCU could not prepare the unload for lane1: BMCU BMCU_1: command "
                   "rejected, error 35")
        assert _types(rig) == sent
        assert rig.reactor.pauses == []
        # The caller cleans up: the hold and the record are still there for it.
        assert _hold_state(rig) == (True, 1, {0}, {0: True}, set(), set())


class TestAfcBMCUParkedSwapPreTip:
    def test_prepares_and_keeps_the_hold(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        rig.unit._parked_swap_aborted.add(0)
        assert rig.unit.parked_swap_pre_tip(lane, rig.extruder) == (True, "")
        assert _types(rig) == [MSG_RUNTIME_SYNC, MSG_SET_MOTION]
        assert _motions(rig) == [bytes([0, MOTION_BEFORE_PULL_BACK])]
        assert _hold_state(rig) == (True, 1, {0}, {0: True}, set(), set())
        # The foreground's work stays the foreground's.
        assert rig.afc.do_tool_cut_tip_form.calls == []  # type: ignore[attr-defined]
        assert rig.afc.move_e_pos.calls == []
        assert (lane.status, lane.unsync_to_extruder.called) == (None, False)
        assert rig.errors() == []

    def test_status_frames_are_not_synced_while_held(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        rig.unit.parked_swap_pre_tip(lane, rig.extruder)
        rig.wire.present = [0, 1, 0, 0]
        push_status(rig)
        assert lane.handle_load_runout.called is False

    def test_not_connected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = _loaded_lane(rig)
        assert rig.unit.parked_swap_pre_tip(lane, rig.extruder) == (
            False, "BMCU not connected (/dev/ttyACM0)")
        assert _hold_state(rig) == RELEASED
        assert rig.errors() == []

    def test_a_refused_preparation_is_undone(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        rig.wire.refuse = {MSG_SET_MOTION: 7}
        assert rig.unit.parked_swap_pre_tip(lane, rig.extruder) == (
            False, "BMCU could not prepare the unload for lane1: BMCU BMCU_1: command "
                   "rejected, error 7")
        assert rig.wire.runtime_payloads == [rig.unit._runtime_payload((0, 1000.0)),
                                             default_runtime_payload()]
        assert _hold_state(rig) == RELEASED
        assert rig.unit._prev_states_stale is True
        assert rig.errors() == []


class TestAfcBMCUParkedSwapPreTipDocked:
    def test_prepares_without_the_pause_and_keeps_the_hold(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        rig.unit._parked_swap_aborted.add(0)
        rig.unit._parked_swap_prestaged[0] = {"lane": "lane1"}
        assert rig.unit.parked_swap_pre_tip_docked(lane, rig.extruder) == (True, "")
        assert _types(rig) == [MSG_RUNTIME_SYNC, MSG_SET_MOTION]
        assert rig.wire.runtime_payloads == default_runtime_payload_for(1000.0, 0)
        assert _motions(rig) == [bytes([0, MOTION_BEFORE_PULL_BACK])]
        assert rig.reactor.pauses == []
        assert _hold_state(rig) == (True, 1, {0}, {0: True}, set(), set())
        assert rig.unit._parked_swap_prestaged == {}
        assert rig.afc.do_tool_cut_tip_form.calls == []  # type: ignore[attr-defined]
        assert rig.afc.move_e_pos.calls == []
        assert rig.errors() == []

    def test_not_connected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = _loaded_lane(rig)
        assert rig.unit.parked_swap_pre_tip_docked(lane, rig.extruder) == (
            False, "BMCU not connected (/dev/ttyACM0)")
        assert _hold_state(rig) == RELEASED

    def test_a_refused_preparation_is_undone(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        rig.wire.refuse = {MSG_SET_MOTION: 7}
        assert rig.unit.parked_swap_pre_tip_docked(lane, rig.extruder) == (
            False, "BMCU could not prepare the unload for lane1: BMCU BMCU_1: command "
                   "rejected, error 7")
        assert rig.wire.runtime_payloads == [rig.unit._runtime_payload((0, 1000.0)),
                                             default_runtime_payload()]
        assert (_hold_state(rig), rig.reactor.pauses) == (RELEASED, [])


class TestAfcBMCUParkedSwapPreTipSteps:
    @pytest.mark.parametrize("pause, pauses", [(True, 1), (False, 0)])
    def test_the_pause_is_the_callers(self, monkeypatch: pytest.MonkeyPatch, pause: bool,
                                      pauses: int) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        assert rig.unit._parked_swap_pre_tip_steps(lane, pause) == (True, "")
        assert len(rig.reactor.pauses) == pauses
        assert rig.unit._parked_swap_tail == {0: True}


class TestAfcBMCUDockedTipForm:
    """
    The module forms the tip and retracts tool_stn_unload on the docked head while the
    channel is in BEFORE_PULL_BACK. The firmware follows the buffer and moves the channel
    back; these tests change the fake firmware's channel as that would and check that the
    host reads it right.
    """

    def _docked_retract(self, rig: Any, lane: FakeLane, retracted_m: float) -> None:
        """pre_tip_docked, then the channel following a retract of retracted_m metres."""
        assert rig.unit.parked_swap_pre_tip_docked(lane, rig.extruder) == (True, "")
        channel = rig.unit._channel(lane)
        rig.wire.meters[channel] -= retracted_m
        rig.wire.buffer_pct[channel] = 40
        # The firmware's own status frames meanwhile: the sync is held.
        push_status(rig)
        push_status(rig)
        rig.wire.received.clear()
        rig.wire.runtime_payloads.clear()
        rig.logger.messages.clear()

    def test_status_frames_during_the_tip_form_are_not_read_as_a_change(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        rig.wire.present = [0, 1, 0, 0]
        self._docked_retract(rig, lane, 0.075)
        # held: not dispatched, and prep_state keeps what it read before the hold
        assert lane.handle_load_runout.called is False
        assert (lane.prep_state, rig.unit._operation_active) == (True, True)

    def test_the_pull_back_starts_from_the_docked_retract(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        self._docked_retract(rig, lane, 0.075)
        rig.wire.pullback = {"polls": 2, "meters": 0.9, "present": None}
        assert rig.unit.parked_swap_pull_back(lane, rig.extruder, StopScript()) == (True, "")
        # The same temporary length is used, set once at the pre-tip and restored at the end.
        assert rig.wire.runtime_payloads == [default_runtime_payload()]
        # The pull-back goes straight from BEFORE_PULL_BACK to PULL_BACK, as in _unload_steps.
        assert _motions(rig) == [bytes([0, MOTION_PULL_BACK])]
        # Its own count starts after a fresh status, so the docked retract is not in it.
        assert rig.logger.messages == [("info", "BMCU parked swap: pulled lane1 back 900mm")]
        assert (rig.wire.route[0], _hold_state(rig)) == (ROUTE_EMPTY, RELEASED)

    def test_a_buffer_the_retract_left_on_a_stop_is_waited_for(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        self._docked_retract(rig, lane, 0.075)
        rig.wire.buffer_pct[0] = 97
        connection_of(rig).refresh()
        rig.reactor.on_pause = lambda now: rig.wire.buffer_pct.__setitem__(0, 40)
        assert rig.unit.parked_swap_pull_back(lane, rig.extruder, StopScript()) == (True, "")


class TestAfcBMCUStockUnloadAfterADockedTipForm:
    """
    A job that failed during the docked tip form: the module's abort stopped the channel,
    AFC still has the lane loaded and Tool Unloading, the filament is part way out. A stock
    unload of the lane, with the head picked, runs from there.
    """

    def _failed_mid_tip(self, rig: Any) -> FakeLane:
        lane = _loaded_lane(rig)
        rig.wire.route[0] = ROUTE_LOADED
        assert rig.unit.parked_swap_pre_tip_docked(lane, rig.extruder) == (True, "")
        rig.wire.meters[0] -= 0.04
        rig.unit.parked_swap_abort(lane)
        lane.status = AFCLaneState.TOOL_UNLOADING
        rig.wire.received.clear()
        rig.wire.runtime_payloads.clear()
        rig.logger.messages.clear()
        rig.extruder.picked = True
        return lane

    def test_the_abort_leaves_the_channel_idle_and_loaded(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        self._failed_mid_tip(rig)
        assert (rig.wire.route[0], rig.wire.motion[0]) == (ROUTE_LOADED, MOTION_IDLE)
        assert (_hold_state(rig), rig.unit._parked_swap_prestaged) == (RELEASED, {})

    def test_the_stock_unload_runs_from_there(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = self._failed_mid_tip(rig)
        assert rig.unit.unit_unload_lane(lane, rig.extruder) is True
        assert [item[0] for item in rig.wire.received][:2] == [MSG_RUNTIME_SYNC,
                                                               MSG_SET_MOTION]
        assert _motions(rig) == [bytes([0, MOTION_BEFORE_PULL_BACK]),
                                 bytes([0, MOTION_PULL_BACK])]
        # AFC's own tip form and retract again: the extruder no longer holds what has left
        # its gears, so the moves past that turn it free
        assert rig.afc.do_tool_cut_tip_form.calls == [  # type: ignore[attr-defined]
            ((lane, rig.extruder), {})]
        assert rig.afc.move_e_pos.calls[1] == ((-100.0, 25.0, "BMCU STN unload"),
                                               {"wait_tool": True})
        assert rig.wire.route[0] == ROUTE_EMPTY
        assert lane.set_tool_unloaded.calls == [((), {"normal_toolchange": True})]
        assert (lane.status, lane.loaded_to_hub, rig.unit._unstaged) == (
            AFCLaneState.NONE, True, {"lane1"})
        assert rig.errors() == []

    def test_filament_that_left_the_gears_short_of_the_sensor_fails_the_unload(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = self._failed_mid_tip(rig)
        lane.sensor = True
        assert rig.unit.unit_unload_lane(lane, rig.extruder) is False
        assert rig.errors() == [
            "filament of lane1 is still detected at the toolhead sensor after retracting "
            "tool_stn_unload (100mm) and 2 extra moves, the unload failed. Check the toolhead "
            "for a jam before resuming."]
        assert (lane.status, rig.wire.route[0]) == (AFCLaneState.TOOL_UNLOADING, ROUTE_LOADED)
        assert rig.wire.sent(MSG_MARK_UNLOADED) == []
        assert rig.wire.runtime_payloads[-1] == default_runtime_payload()

    def test_after_a_restart(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        self._failed_mid_tip(rig)
        # No memory: a new unit on the same firmware state, AFC's lane restored loaded.
        again = make_unit(monkeypatch, wire=rig.wire)
        assert (again.wire.route[0], again.wire.motion[0]) == (ROUTE_LOADED, MOTION_IDLE)
        lane = _loaded_lane(again)
        assert again.unit.unit_unload_lane(lane, again.extruder) is True
        assert again.wire.route[0] == ROUTE_EMPTY
        assert again.errors() == []

    def test_after_a_restart_and_prep_the_bmcu_follows_it_again_first(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        self._failed_mid_tip(rig)
        again = make_unit(monkeypatch, wire=rig.wire)
        lane = _loaded_lane(again)
        # PREP takes a lane AFC has in the tool as loaded and sets the BMCU following it
        again.unit.system_Test(lane, 0.0, False, False)
        assert again.wire.motion[0] == MOTION_ON_USE
        again.wire.received.clear()
        assert again.unit.unit_unload_lane(lane, again.extruder) is True
        assert [item[3] for item in again.wire.sent(MSG_SET_MOTION)] == [
            bytes([0, MOTION_BEFORE_PULL_BACK]), bytes([0, MOTION_PULL_BACK])]
        assert again.wire.route[0] == ROUTE_EMPTY


class TestAfcBMCUParkedSwapPullBack:
    def test_pulls_back_and_releases(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig, "lane2")
        stop = StopScript()
        seen: List[Any] = []
        rig.reactor.on_pause = lambda now: seen.append(_hold_state(rig))
        rig.wire.pullback = {"polls": 3, "meters": 0.95, "present": None}
        assert rig.unit.parked_swap_pull_back(lane, rig.extruder, stop) == (True, "")
        # Held, prepared and running in every round of the pull-back's wait.
        assert len(seen) == 3
        assert seen == [(True, 1, {1}, {1: True}, {1}, set())] * 3
        assert _types(rig) == [MSG_GET_STATUS, MSG_SET_MOTION, MSG_GET_STATUS, MSG_GET_STATUS,
                               MSG_GET_STATUS, MSG_GET_STATUS, MSG_MARK_UNLOADED,
                               MSG_GET_STATUS, MSG_RUNTIME_SYNC]
        assert _motions(rig) == [bytes([1, MOTION_PULL_BACK])]
        assert rig.wire.runtime_payloads == [default_runtime_payload()]
        assert (rig.wire.route[1], rig.wire.motion[1]) == (ROUTE_EMPTY, MOTION_IDLE)
        # The hub signal follows AFC's state, which in this test still has the lane loaded.
        assert (lane.loaded_to_hub, lane._load_state, rig.unit._unstaged) == (
            True, True, {"lane2"})
        assert _hold_state(rig) == RELEASED
        assert rig.unit._prev_states_stale is True
        assert rig.logger.messages == [("info", "BMCU parked swap: pulled lane2 back 950mm")]
        # AFC's lane state and the toolhead are the job's, not the unit's.
        assert (lane.status, lane.tool_loaded, lane.current_led_state) == (None, True, "")
        assert lane.set_tool_unloaded.called is False
        assert rig.extruder.lane_loaded == "lane2"
        assert rig.afc.move_e_pos.calls == []
        assert rig.afc.do_tool_cut_tip_form.calls == []  # type: ignore[attr-defined]
        rig.afc.save_vars.assert_not_called()
        rig.printer._gcode.run_script_from_command.assert_not_called()
        assert rig.errors() == []

    def test_not_connected_releases_what_pre_tip_held(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        rig.unit._parked_swap_aborted.add(0)
        connection_of(rig).disconnect()
        stop = StopScript()
        assert rig.unit.parked_swap_pull_back(lane, rig.extruder, stop) == (
            False, "BMCU not connected (/dev/ttyACM0)")
        assert (stop.calls, rig.wire.received) == (0, [])
        assert _hold_state(rig) == RELEASED
        assert lane.loaded_to_hub is True

    def test_a_failure_restores_and_releases(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        rig.wire.pullback = {"polls": 1, "meters": 0.3, "present": 0}
        ok, reason = rig.unit.parked_swap_pull_back(lane, rig.extruder, StopScript())
        assert (ok, reason[:44]) == (False, "filament of lane1 did not return to BMCU cha")
        assert rig.wire.runtime_payloads == [default_runtime_payload()]
        assert _hold_state(rig) == RELEASED
        assert rig.errors() == []

    def test_an_abort_while_it_waits_ends_it_stopped(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        rig.wire.pullback = None
        stop = StopScript()

        def abort_once(now: float) -> None:
            rig.reactor.on_pause = None
            rig.unit.parked_swap_abort(lane)
        rig.reactor.on_pause = abort_once
        assert rig.unit.parked_swap_pull_back(lane, rig.extruder, stop) == (False, "stopped")
        assert rig.wire.motion[0] == MOTION_IDLE
        assert rig.wire.sent(MSG_MARK_UNLOADED) == []
        assert rig.wire.runtime_payloads == [default_runtime_payload()]
        assert _hold_state(rig) == RELEASED

    def test_a_foreground_operation_on_another_channel_does_not_release_the_hold(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        rig.wire.pullback = {"polls": 3, "meters": 0.95, "present": None}
        seen: List[Any] = []

        def foreground(now: float) -> None:
            with rig.unit._operation():
                seen.append(rig.unit._operation_holds)
            seen.append((rig.unit._operation_active, rig.unit._operation_holds))
        rig.reactor.on_pause = foreground
        assert rig.unit.parked_swap_pull_back(lane, rig.extruder, StopScript()) == (True, "")
        assert seen == [2, (True, 1)] * 3
        assert _hold_state(rig) == RELEASED


class TestAfcBMCUParkedSwapPullBackSteps:
    def _run(self, rig: Any, lane: FakeLane, stop: Any = None) -> Any:
        stop = stop if stop is not None else StopScript()
        return rig.unit._parked_swap_pull_back_steps(connection_of(rig), lane, rig.extruder,
                                                     rig.unit._channel(lane), stop)

    def test_full_pull_back(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        stop = StopScript()
        assert self._run(rig, lane, stop) == (True, "")
        assert _types(rig) == [MSG_GET_STATUS, MSG_SET_MOTION, MSG_GET_STATUS, MSG_GET_STATUS,
                               MSG_MARK_UNLOADED, MSG_GET_STATUS]
        assert _motions(rig) == [bytes([0, MOTION_PULL_BACK])]
        assert rig.wire.route[0] == ROUTE_EMPTY
        assert (lane.loaded_to_hub, lane._load_state, rig.unit._unstaged) == (
            True, False, {"lane1"})
        # before the start, in the buffer wait, before the pull-back, in it, twice after
        assert stop.calls == 6
        assert rig.logger.messages == [("info", "BMCU parked swap: pulled lane1 back 150mm")]

    @pytest.mark.parametrize("call, motions, statuses", [
        (1, [MOTION_IDLE], 2), (2, [MOTION_IDLE], 3), (3, [MOTION_IDLE], 3),
        (4, [MOTION_PULL_BACK, MOTION_IDLE], 4), (5, [MOTION_PULL_BACK, MOTION_IDLE], 4),
        (6, [MOTION_PULL_BACK, MOTION_IDLE], 5)])
    def test_stop_at_each_check(self, monkeypatch: pytest.MonkeyPatch, call: int,
                                motions: List[int], statuses: int) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        stop = stop_at(call)
        assert self._run(rig, lane, stop) == (False, "stopped")
        assert stop.calls == call
        assert _motions(rig) == [bytes([0, motion]) for motion in motions]
        assert _types(rig).count(MSG_GET_STATUS) == statuses
        assert rig.wire.motion[0] == MOTION_IDLE
        assert rig.wire.sent(MSG_MARK_UNLOADED) == []
        assert rig.wire.route[0] == ROUTE_LOADED
        assert (lane.loaded_to_hub, lane._load_state) == (True, True)
        assert rig.logger.messages == []

    def test_stop_inside_a_long_pull_back(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        rig.wire.pullback = None
        stop = stop_at(9)
        start = rig.reactor.monotonic()
        assert self._run(rig, lane, stop) == (False, "stopped")
        # five half-second rounds of the docked pull-back's wait ran before the stop
        assert rig.reactor.monotonic() == pytest.approx(start + 2.5)
        assert _motions(rig) == [bytes([0, MOTION_PULL_BACK]), bytes([0, MOTION_IDLE])]
        assert rig.wire.motion[0] == MOTION_IDLE

    def test_stop_inside_the_buffer_wait(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        rig.wire.buffer_pct[0] = 99
        stop = stop_at(5)
        start = rig.reactor.monotonic()
        assert self._run(rig, lane, stop) == (False, "stopped")
        assert rig.reactor.monotonic() == pytest.approx(start + 0.3)
        assert _motions(rig) == [bytes([0, MOTION_IDLE])]

    def test_without_pre_tip_it_prepares_first(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        stop = StopScript()
        assert self._run(rig, lane, stop) == (True, "")
        assert _types(rig)[:3] == [MSG_RUNTIME_SYNC, MSG_SET_MOTION, MSG_GET_STATUS]
        assert rig.wire.runtime_payloads == default_runtime_payload_for(1000.0, 0)
        assert _motions(rig) == [bytes([0, MOTION_BEFORE_PULL_BACK]),
                                 bytes([0, MOTION_PULL_BACK])]
        assert stop.calls == 7
        assert rig.unit._parked_swap_held == {0}

    def test_stop_after_its_own_preparation(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        stop = stop_at(2)
        assert self._run(rig, lane, stop) == (False, "stopped")
        assert stop.calls == 2
        assert _motions(rig) == [bytes([0, MOTION_BEFORE_PULL_BACK]), bytes([0, MOTION_IDLE])]

    def test_its_own_preparation_refused(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        rig.wire.motion[0] = MOTION_ON_USE
        rig.wire.refuse = {MSG_RUNTIME_SYNC: 35}
        assert self._run(rig, lane) == (
            False, "BMCU could not prepare the unload for lane1: BMCU BMCU_1: command "
                   "rejected, error 35")
        assert _types(rig) == [MSG_RUNTIME_SYNC] + IDLE_STOP
        assert rig.wire.motion[0] == MOTION_IDLE

    def test_first_refresh_fails(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        connection_of(rig).refresh = Recorder(  # type: ignore[method-assign]
            raises=BMCUTimeoutError("no status"))
        assert self._run(rig, lane) == (False, "BMCU pull-back failed for lane1: no status")
        # The channel's own stop needs a status too, so every channel is stopped.
        assert _types(rig) == [MSG_STOP_ALL]
        assert rig.logger.messages == [
            ("error", "BMCU BMCU_1: could not stop channel 1 (no status), stopping every "
                      "channel")]

    def test_buffer_never_ready(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        rig.wire.buffer_pct[0] = 99
        assert self._run(rig, lane) == (
            False, "BMCU pull-back failed for lane1: BMCU BMCU_1: buffer stayed at 99% "
                   "before the pull-back")
        assert _motions(rig) == [bytes([0, MOTION_IDLE])]
        assert rig.wire.motion[0] == MOTION_IDLE

    def test_a_pinned_buffer_is_not_a_jam_when_docked(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        rig.wire.pullback = {"polls": 6, "meters": 0.95, "present": None}
        rig.wire.pullback_buffer = [50] + [99] * 5
        assert self._run(rig, lane) == (True, "")
        assert rig.logger.messages == [("info", "BMCU parked swap: pulled lane1 back 950mm")]

    def test_timeout(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, values={"unload_timeout": 2.0})
        lane = _pre_tipped(rig)
        rig.wire.pullback = None
        assert self._run(rig, lane) == (
            False, "BMCU pull-back failed for lane1: BMCU BMCU_1: pull-back did not finish "
                   "in 2s")
        assert rig.wire.motion[0] == MOTION_IDLE

    def test_link_drop(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        rig.wire.pullback = None
        conn = connection_of(rig)
        rig.reactor.on_pause = lambda now: conn.disconnect()
        assert self._run(rig, lane) == (
            False, "BMCU pull-back failed for lane1: BMCU BMCU_1: link dropped during the "
                   "pull-back")
        # The first line is the test's own disconnect.
        assert rig.logger.messages == [
            ("info", "BMCU BMCU_1: disconnected"),
            ("error", "BMCU BMCU_1: could not stop channel 1 (BMCU BMCU_1 not connected), "
                      "stopping every channel")]
        assert lane.loaded_to_hub is True

    def test_filament_that_does_not_come_back(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        rig.wire.pullback = {"polls": 1, "meters": 0.3, "present": 0}
        assert self._run(rig, lane) == (
            False, "filament of lane1 did not return to BMCU channel 1 after a 300mm "
                   "pull-back, check whether it is stuck in the tube or has left the BMCU")
        assert rig.wire.sent(MSG_MARK_UNLOADED) == []
        assert lane.loaded_to_hub is True

    def test_runout_tail_is_not_checked(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig, "lane3")
        assert rig.unit._parked_swap_tail == {2: False}
        assert self._run(rig, lane) == (True, "")
        assert rig.wire.present[2] == 0

    def test_filament_still_at_the_head_sensor(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        lane.sensor = True
        assert self._run(rig, lane) == (
            False, "filament of lane1 is still detected at the toolhead sensor after a 150mm "
                   "pull-back")
        assert rig.wire.sent(MSG_MARK_UNLOADED) == []
        assert lane.loaded_to_hub is True

    def test_a_head_without_a_sensor_is_not_asked(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, tool_start=None)
        lane = _pre_tipped(rig)
        lane.sensor = True
        assert self._run(rig, lane) == (True, "")

    def test_second_refresh_fails(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        conn = connection_of(rig)
        real = conn.refresh
        calls: List[int] = []

        def refresh() -> Dict[str, Any]:
            calls.append(1)
            if len(calls) == 3:
                raise BMCUTimeoutError("no status")
            return real()
        conn.refresh = refresh  # type: ignore[method-assign]
        assert self._run(rig, lane) == (
            False, "BMCU could not confirm the pull-back of lane1: no status")
        assert rig.wire.sent(MSG_MARK_UNLOADED) == []
        assert lane.loaded_to_hub is True

    def test_mark_unloaded_refused(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        rig.wire.refuse = {MSG_MARK_UNLOADED: 7}
        assert self._run(rig, lane) == (
            False, "BMCU could not confirm the pull-back of lane1: BMCU BMCU_1: command "
                   "rejected, error 7")
        assert (lane.loaded_to_hub, lane._load_state) == (True, True)
        assert rig.logger.messages == []

    def test_route_not_empty_after_the_commit(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, wire=_NoCommitWire())
        lane = _pre_tipped(rig)
        assert self._run(rig, lane) == (
            False, "BMCU did not mark channel 1 empty after the pull-back of lane1")
        assert rig.wire.sent(MSG_MARK_UNLOADED) != []
        assert (lane.loaded_to_hub, lane._load_state) == (True, True)
        assert rig.logger.messages == []


def _hang_then_finish(rig: Any, state: int, reason: int, measured_mm: float) -> None:
    """Let the next feed run one wait round, then finish it with the given result."""
    def finish(now: float) -> None:
        if rig.wire.running_op is not None:
            rig.reactor.on_pause = None
            rig.module.port.unsolicited.append(rig.wire.finish_op(state, reason, measured_mm))
            rig.reactor.idle()
    rig.reactor.on_pause = finish


def _prestage(rig: Any, name: str = "lane2", at_entry: bool = True,
              distance_mm: float = 955.0) -> FakeLane:
    """A lane a parked swap fed to the head: the unit's record of it, as parked_swap_feed
    leaves it, with the lane's sensor reading to match."""
    lane = rig.lane(name)
    lane.loaded_to_hub = True
    lane.sensor = at_entry
    rig.unit._parked_swap_prestaged[rig.unit._channel(lane)] = {
        "lane": name, "extruder": rig.extruder.name, "at_entry": at_entry,
        "distance_mm": distance_mm, "buffer_pct": 50, "engaged": False, "gripped_mm": 0.0}
    return lane


class TestAfcBMCUParkedSwapFeed:
    def test_feeds_and_releases(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane2")
        _arm_load(rig, lane)
        seen: List[Any] = []
        rig.wire.on_op_start = lambda op: seen.append(_hold_state(rig))
        rig.unit._parked_swap_aborted.add(1)
        assert rig.unit.parked_swap_feed(lane, rig.extruder, StopScript()) == (False, "stopped")
        assert seen == []
        assert _hold_state(rig) == RELEASED
        rig.wire.received.clear()
        lane.sensor_readings = [False, False, True, True]
        assert rig.unit.parked_swap_feed(lane, rig.extruder, StopScript()) == (True, "")
        assert seen == [(True, 1, {1}, {}, {1}, set())]
        assert _hold_state(rig) == RELEASED
        assert rig.unit._prev_states_stale is True
        assert rig.wire.runtime_payloads == []
        assert list(rig.unit._parked_swap_prestaged) == [1]
        assert rig.errors() == []

    def test_not_connected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        stop = StopScript()
        assert rig.unit.parked_swap_feed(rig.lane("lane1"), rig.extruder, stop) == (
            False, "BMCU not connected (/dev/ttyACM0)")
        assert stop.calls == 0
        assert _hold_state(rig) == RELEASED
        assert rig.errors() == []

    def test_a_failure_releases(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        assert rig.unit.parked_swap_feed(rig.lane("lane3"), rig.extruder, StopScript()) == (
            False, "no filament in BMCU channel 3")
        assert _hold_state(rig) == RELEASED
        assert rig.unit._prev_states_stale is True
        assert rig.unit._parked_swap_prestaged == {}
        assert rig.errors() == []

    def test_an_abort_while_it_feeds_ends_it_stopped(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")

        def abort_once(now: float) -> None:
            rig.reactor.on_pause = None
            rig.unit.parked_swap_abort(lane)
        rig.reactor.on_pause = abort_once
        assert rig.unit.parked_swap_feed(lane, rig.extruder, StopScript()) == (False, "stopped")
        assert rig.wire.running_op is None
        assert rig.unit._parked_swap_prestaged == {}
        assert rig.wire.runtime_payloads == []
        assert _hold_state(rig) == RELEASED


class TestAfcBMCUParkedSwapBudget:
    def test_hub_and_lane_lengths_plus_the_overshoot(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        # dist_hub 60 + afc_bowden_length 900 + bowden_overshoot 100
        assert rig.unit._parked_swap_budget(rig.lane("lane1")) == 1060.0

    def test_staged_lane_has_the_bowden_only(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = rig.lane("lane1")
        lane.loaded_to_hub = True
        assert rig.unit._parked_swap_budget(lane) == 1000.0

    def test_lane_without_a_hub(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = rig.lane("lane1")
        lane.hub_obj = None
        assert rig.unit._parked_swap_budget(lane) == 160.0


class TestAfcBMCUParkedSwapFeedOp:
    @pytest.mark.parametrize("asked, used", [(2.0, 5.0), (700.0, 700.0), (9000.0, 5000.0)])
    def test_feeds_to_the_given_threshold(self, monkeypatch: pytest.MonkeyPatch, asked: float,
                                          used: float) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 10, "measured_mm": 12.0}]
        interrupt = StopScript()
        result = rig.unit._parked_swap_feed_op(connection_of(rig), 2, asked, 61, interrupt)
        assert (result["ok"], result["reason"], result["measured_mm"]) == (True, "contact", 12.0)
        assert rig.wire.received[0][0] == MSG_FEED_TO_CONTACT
        assert rig.wire.received[0][3] == pack_feed(2, used, 61, 100000)

    def test_the_interrupt_aborts_it(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        result = rig.unit._parked_swap_feed_op(connection_of(rig), 0, 100.0, 82, stop_at(2))
        assert (result["interrupted"], result["reason"]) == (True, "aborted")


class TestAfcBMCUParkedSwapFeedSteps:
    def _run(self, rig: Any, lane: FakeLane, stop: Any = None) -> Any:
        stop = stop if stop is not None else StopScript()
        return rig.unit._parked_swap_feed_steps(connection_of(rig), lane, rig.extruder,
                                                rig.unit._channel(lane), stop)

    def test_feeds_a_docked_head_gently_and_leaves_it_prestaged(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane2")
        _arm_load(rig, lane)
        rig.wire.abort_measured_mm = 955.0
        stop = StopScript()
        assert self._run(rig, lane, stop) == (True, "")
        assert _types(rig) == [MSG_FEED_TO_CONTACT, bmcu_module.MSG_ABORT_OP, MSG_SET_MOTION,
                               MSG_GET_STATUS]
        # dist_hub 60 + afc_bowden_length 900 + bowden_overshoot 100, at the parked 63 %
        assert rig.wire.received[0][3] == pack_feed(1, 1060.0, 63, 100000)
        assert _motions(rig) == [bytes([1, MOTION_IDLE])]
        assert (rig.wire.route[1], rig.wire.motion[1]) == (ROUTE_EMPTY, MOTION_IDLE)
        assert rig.wire.sent(MSG_MARK_LOADED) == []
        assert (lane.loaded_to_hub, lane._load_state) == (True, False)
        assert rig.unit._parked_swap_prestaged == {1: {
            "lane": "lane2", "extruder": "extruder", "at_entry": True, "distance_mm": 955.0,
            "buffer_pct": 50, "engaged": False, "gripped_mm": 0.0}}
        # before the feed, two rounds of the feed's wait, after the feed
        assert stop.calls == 4
        assert rig.logger.messages == [("info", "BMCU parked swap: fed lane2 955mm to the "
                                                "toolhead")]
        # No tool_stn move, no toolhead, no AFC lane state.
        assert rig.afc.move_e_pos.calls == []
        assert lane.activate_toolhead_extruder.called is False
        assert (lane.status, lane.tool_loaded) == (None, False)
        rig.afc.save_vars.assert_not_called()
        assert rig.errors() == []

    def test_a_low_configured_threshold_is_raised_to_the_parked_minimum(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit.load_contact_pct = 50
        lane = rig.lane("lane1")
        _arm_load(rig, lane)
        assert self._run(rig, lane) == (True, "")
        assert rig.wire.received[0][3] == pack_feed(0, 1060.0, 55, 100000)

    def test_a_picked_head_is_fed_at_the_configured_threshold(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.extruder.picked = True
        lane = rig.lane("lane1")
        _arm_load(rig, lane)
        assert self._run(rig, lane) == (True, "")
        assert rig.wire.received[0][3] == pack_feed(0, 1060.0, 82, 100000)
        assert rig.unit._parked_swap_prestaged[0]["at_entry"] is True

    def test_a_u1_head_sensor_counts_as_a_sensor(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, tool_start=None)
        rig.extruder.fila_tool_start = object()
        lane = rig.lane("lane1")
        _arm_load(rig, lane)
        assert self._run(rig, lane) == (True, "")
        assert _types(rig)[:2] == [MSG_FEED_TO_CONTACT, bmcu_module.MSG_ABORT_OP]
        assert rig.wire.received[0][3] == pack_feed(0, 1060.0, 63, 100000)

    def test_buffer_latch_is_armed(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.buffer_obj = FakeBuffer()
        _arm_load(rig, lane)
        assert self._run(rig, lane) == (True, "")
        assert lane.buffer_obj.enable_advance_latch.call_count == 1

    def test_buffer_without_a_latch(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.buffer_obj = object()  # type: ignore[assignment]
        _arm_load(rig, lane)
        assert self._run(rig, lane) == (True, "")

    @pytest.mark.parametrize("call, sent", [
        (1, IDLE_STOP),
        (2, [MSG_FEED_TO_CONTACT, bmcu_module.MSG_ABORT_OP] + IDLE_STOP)])
    def test_stop_before_and_inside_the_feed(self, monkeypatch: pytest.MonkeyPatch, call: int,
                                             sent: List[int]) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        stop = stop_at(call)
        assert self._run(rig, lane, stop) == (False, "stopped")
        assert stop.calls == call
        assert _types(rig) == sent
        assert rig.wire.running_op is None
        assert (rig.wire.route[0], rig.wire.motion[0]) == (ROUTE_EMPTY, MOTION_IDLE)
        assert (lane.loaded_to_hub, rig.unit._parked_swap_prestaged) == (False, {})
        assert rig.logger.messages == []

    def test_a_stop_seen_inside_the_feed_holds_after_it(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.sensor_readings = [False, True]
        # True once, inside the feed's wait; the test would answer False again afterwards.
        stop = StopScript(False, True)
        assert self._run(rig, lane, stop) == (False, "stopped")
        assert stop.calls == 2
        assert (lane.loaded_to_hub, rig.unit._parked_swap_prestaged) == (False, {})

    def test_stop_after_the_feed(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, tool_start=None)
        lane = rig.lane("lane1")
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 10, "measured_mm": 1010.0}]
        stop = stop_at(2)
        assert self._run(rig, lane, stop) == (False, "stopped")
        assert stop.calls == 2
        assert _types(rig) == [MSG_FEED_TO_CONTACT] + IDLE_STOP
        assert (lane.loaded_to_hub, rig.unit._parked_swap_prestaged) == (False, {})

    @pytest.mark.parametrize("tool_start", [None, "virtual"])
    def test_without_a_sensor_contact_is_the_extruder(
            self, monkeypatch: pytest.MonkeyPatch, tool_start: Any) -> None:
        rig = make_unit(monkeypatch, tool_start=tool_start)
        lane = rig.lane("lane1")
        lane.sensor = True  # never read without a sensor
        _hang_then_finish(rig, OP_STATE_DONE, 10, 1010.0)
        stop = StopScript()
        assert self._run(rig, lane, stop) == (True, "")
        assert _types(rig) == [MSG_FEED_TO_CONTACT, MSG_SET_MOTION, MSG_GET_STATUS]
        # No sensor: no parked threshold either.
        assert rig.wire.received[0][3] == pack_feed(0, 1060.0, 82, 100000)
        assert stop.calls == 3
        assert rig.unit._parked_swap_prestaged[0]["at_entry"] is True
        assert rig.logger.messages == [("info", "BMCU parked swap: fed lane1 1010mm to the "
                                                "toolhead")]

    def test_without_a_sensor_a_failed_feed_fails(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, tool_start=None)
        lane = rig.lane("lane1")
        rig.wire.op_script = [{"state": OP_STATE_FAILED, "reason": 11, "measured_mm": 1060.0}]
        assert self._run(rig, lane) == (
            False, "BMCU feed for lane1 stopped: distance_limit after 1060mm without meeting "
                   "the extruder")
        assert (lane.loaded_to_hub, rig.unit._parked_swap_prestaged) == (False, {})

    def test_contact_before_the_sensor_on_a_docked_head_is_a_partial_prestage(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        rig.wire.buffer_pct[0] = 61
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 10, "measured_mm": 420.0}]
        assert self._run(rig, lane) == (True, "")
        assert _types(rig) == [MSG_FEED_TO_CONTACT, MSG_SET_MOTION, MSG_GET_STATUS]
        assert rig.unit._parked_swap_prestaged == {0: {
            "lane": "lane1", "extruder": "extruder", "at_entry": False, "distance_mm": 420.0,
            "buffer_pct": 61, "engaged": False, "gripped_mm": 0.0}}
        assert lane.loaded_to_hub is True
        assert rig.logger.messages == [
            ("info", "BMCU parked swap: lane1 met resistance after 420mm at 61% buffer, the "
                     "pick finishes the feed to the toolhead sensor")]

    def test_a_partial_prestage_that_is_not_at_rest_fails(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        rig.wire.buffer_pct[0] = 100
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 10, "measured_mm": 420.0}]
        assert self._run(rig, lane) == (
            False, "BMCU feed for lane1 met resistance after 420mm and cannot be left for the "
                   "pick: present=1 connected=1 encoder=1 motion=0 buffer=100 route=0 "
                   "fed=420mm")
        assert _types(rig) == [MSG_FEED_TO_CONTACT, MSG_SET_MOTION, MSG_GET_STATUS] + IDLE_STOP
        assert (lane.loaded_to_hub, rig.unit._parked_swap_prestaged) == (False, {})

    @pytest.mark.parametrize("picked, state, reason_code, message", [
        (True, OP_STATE_DONE, 10,
         "BMCU feed for lane1 met resistance after 420mm before reaching the toolhead "
         "sensor, check the filament path between the BMCU and the toolhead"),
        (False, OP_STATE_FAILED, 10,
         "BMCU feed for lane1 met resistance after 420mm before reaching the toolhead "
         "sensor, check the filament path between the BMCU and the toolhead"),
        (False, OP_STATE_FAILED, 11,
         "Filament did not reach the toolhead sensor after 420mm for lane1, check the "
         "filament path and the hub's afc_bowden_length"),
        (False, OP_STATE_DONE, 1, "BMCU feed for lane1 stopped: target after 420mm"),
        (False, OP_STATE_FAILED, 2, "BMCU feed for lane1 stopped: timeout after 420mm"),
    ])
    def test_sensor_never_triggers(self, monkeypatch: pytest.MonkeyPatch, picked: bool,
                                   state: int, reason_code: int, message: str) -> None:
        rig = make_unit(monkeypatch)
        rig.afc.function.in_print.return_value = True
        rig.extruder.picked = picked
        lane = rig.lane("lane1")
        rig.wire.op_script = [{"state": state, "reason": reason_code, "measured_mm": 420.0}]
        assert self._run(rig, lane) == (False, message)
        assert _types(rig) == [MSG_FEED_TO_CONTACT]
        assert (lane.loaded_to_hub, rig.unit._parked_swap_prestaged) == (False, {})
        assert rig.errors() == []

    def test_the_firmware_reports_the_channel_ran_empty(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        rig.wire.op_script = [{"state": OP_STATE_FAILED, "reason": 3, "measured_mm": 300.0}]
        assert self._run(rig, lane) == (
            False, "runout: BMCU channel 1 ran out of filament after 300mm while feeding lane1")
        assert (lane.loaded_to_hub, rig.unit._parked_swap_prestaged) == (False, {})

    def test_the_channel_is_empty_once_the_feed_has_reached_the_head(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        _arm_load(rig, lane)
        rig.wire.abort_measured_mm = 955.0
        rig.wire.on_op_start = lambda op: rig.wire.present.__setitem__(0, 0)
        assert self._run(rig, lane) == (
            False, "runout: BMCU channel 1 ran out of filament after 955mm while feeding lane1")
        assert (lane.loaded_to_hub, rig.unit._parked_swap_prestaged) == (False, {})

    def test_uncalibrated_channel(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.cal_mask = 0b1110
        connection_of(rig).refresh()
        rig.wire.received.clear()
        assert self._run(rig, rig.lane("lane1")) == (
            False, "BMCU channel 1 buffer is not calibrated, run AFC_BMCU_CALIBRATE_BUFFER "
                   "UNIT=BMCU_1 LANE=lane1 first")
        assert rig.wire.received == []

    def test_empty_channel(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        assert self._run(rig, rig.lane("lane3")) == (False, "no filament in BMCU channel 3")
        assert rig.wire.received == []

    @pytest.mark.parametrize("route", [ROUTE_LOADED, ROUTE_UNCERTAIN])
    def test_route_not_empty(self, monkeypatch: pytest.MonkeyPatch, route: int) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.route[1] = route
        connection_of(rig).refresh()
        rig.wire.received.clear()
        assert self._run(rig, rig.lane("lane2")) == (
            False, "BMCU channel 2 is not empty before the feed of lane2")
        assert rig.wire.received == []

    def test_filament_already_at_the_sensor(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.sensor = True
        assert self._run(rig, lane) == (
            False, "Toolhead sensor detects filament before the BMCU feed for lane1")
        assert rig.wire.received == []

    def test_refused_feed(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.refuse = {MSG_FEED_TO_CONTACT: 7}
        assert self._run(rig, rig.lane("lane1")) == (
            False, "BMCU feed failed for lane1: BMCU BMCU_1: command rejected, error 7")
        assert _types(rig) == [MSG_FEED_TO_CONTACT] + IDLE_STOP

    def test_a_bad_feed_value(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        bad_feed: Any = Recorder(raises=ValueError("bad"))
        rig.unit._parked_swap_feed_op = bad_feed  # type: ignore[method-assign]
        assert self._run(rig, rig.lane("lane1")) == (False, "BMCU feed failed for lane1: bad")
        assert _types(rig) == IDLE_STOP

    def test_the_channel_cannot_be_rested(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, tool_start=None)
        lane = rig.lane("lane1")
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 10, "measured_mm": 1010.0}]
        rig.wire.refuse = {MSG_SET_MOTION: 7}
        assert self._run(rig, lane) == (
            False, "BMCU could not rest channel 1 after the feed of lane1: BMCU BMCU_1: "
                   "command rejected, error 7")
        assert (lane.loaded_to_hub, rig.unit._parked_swap_prestaged) == (False, {})
        assert rig.logger.messages == [
            ("error", "BMCU BMCU_1: could not stop channel 1 (BMCU BMCU_1: command rejected, "
                      "error 7), stopping every channel")]


class TestAfcBMCUParkedSwapRunout:
    def test_text(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        assert rig.unit._parked_swap_runout(rig.lane("lane2"), 1, 412.4) == (
            "runout: BMCU channel 2 ran out of filament after 412mm while feeding lane2")


class TestAfcBMCUParkedSwapPartialRefusal:
    def _status(self, **changes: Any) -> Dict[str, Any]:
        fields: Dict[str, Any] = {"present": [1, 1, 1, 1], "buffer_pct": [60] * 4}
        fields.update(changes)
        return parse_status(status_payload(**fields))

    def test_a_channel_at_rest_may_be_left(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        assert rig.unit._parked_swap_partial_refusal(self._status(), 2, 420.0, 1060.0) == ""

    def test_an_uncertain_route_may_be_left(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        status = self._status(route=[0, 0, ROUTE_UNCERTAIN, 0])
        assert rig.unit._parked_swap_partial_refusal(status, 2, 420.0, 1060.0) == ""

    @pytest.mark.parametrize("changes, fed, text", [
        ({"present": [1, 1, 0, 1]}, 420.0,
         "present=0 connected=1 encoder=1 motion=0 buffer=60 route=0 fed=420mm"),
        ({"connected_mask": 0b1011}, 420.0,
         "present=1 connected=0 encoder=1 motion=0 buffer=60 route=0 fed=420mm"),
        ({"encoder_mask": 0b1011}, 420.0,
         "present=1 connected=1 encoder=0 motion=0 buffer=60 route=0 fed=420mm"),
        ({"motion": [0, 0, MOTION_ON_USE, 0]}, 420.0,
         "present=1 connected=1 encoder=1 motion=3 buffer=60 route=0 fed=420mm"),
        ({"route": [0, 0, ROUTE_LOADED, 0]}, 420.0,
         "present=1 connected=1 encoder=1 motion=0 buffer=60 route=1 fed=420mm"),
        ({"buffer_pct": [60, 60, 2, 60]}, 420.0,
         "present=1 connected=1 encoder=1 motion=0 buffer=2 route=0 fed=420mm"),
        ({"buffer_pct": [60, 60, 100, 60]}, 420.0,
         "present=1 connected=1 encoder=1 motion=0 buffer=100 route=0 fed=420mm"),
        ({}, float("inf"),
         "present=1 connected=1 encoder=1 motion=0 buffer=60 route=0 fed=infmm"),
        ({}, -1.0,
         "present=1 connected=1 encoder=1 motion=0 buffer=60 route=0 fed=-1mm"),
        ({}, 1066.0,
         "present=1 connected=1 encoder=1 motion=0 buffer=60 route=0 fed=1066mm"),
    ])
    def test_each_boundary(self, monkeypatch: pytest.MonkeyPatch, changes: Dict[str, Any],
                           fed: float, text: str) -> None:
        rig = make_unit(monkeypatch, connected=False)
        assert rig.unit._parked_swap_partial_refusal(self._status(**changes), 2, fed,
                                                     1060.0) == text

    def test_the_limits_themselves_pass(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        status = self._status(buffer_pct=[60, 60, 3, 60])
        assert rig.unit._parked_swap_partial_refusal(status, 2, 1065.0, 1060.0) == ""
        status = self._status(buffer_pct=[60, 60, 99, 60])
        assert rig.unit._parked_swap_partial_refusal(status, 2, 0.0, 1060.0) == ""


class TestAfcBMCUParkedSwapEngage:
    def test_engages_a_prestaged_lane_and_keeps_its_record(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig)
        rig.unit._parked_swap_aborted.add(1)
        assert rig.unit.parked_swap_engage(lane, rig.extruder) == (True, "")
        assert (rig.wire.route[1], rig.wire.motion[1]) == (ROUTE_LOADED, MOTION_ON_USE)
        record = rig.unit._parked_swap_prestaged[1]
        assert (record["engaged"], record["gripped_mm"]) == (True, 0.0)
        assert _hold_state(rig) == RELEASED
        assert rig.unit._prev_states_stale is True
        # Safe from the job's greenlet: no gcode, no toolhead, no LED hook, no AFC state.
        rig.printer._gcode.run_script_from_command.assert_not_called()
        assert rig.afc.move_e_pos.calls == []
        assert lane.activate_toolhead_extruder.called is False
        assert (lane.current_led_state, lane.status, lane.tool_loaded) == ("", None, False)
        rig.afc.save_vars.assert_not_called()
        assert rig.errors() == []

    def test_a_second_call_does_nothing(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig)
        assert rig.unit.parked_swap_engage(lane, rig.extruder) == (True, "")
        rig.wire.received.clear()
        rig.logger.messages.clear()
        rig.unit._prev_states_stale = False
        assert rig.unit.parked_swap_engage(lane, rig.extruder) == (True, "")
        assert (rig.wire.received, rig.logger.messages, rig.unit._prev_states_stale) == (
            [], [], False)
        assert rig.unit._parked_swap_prestaged[1]["engaged"] is True

    def test_a_second_call_with_the_head_picked_raises_the_hub_signal(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig)
        assert rig.unit.parked_swap_engage(lane, rig.extruder) == (True, "")
        assert lane._load_state is False
        rig.wire.received.clear()
        rig.extruder.picked = True
        assert rig.unit.parked_swap_engage(lane, rig.extruder) == (True, "")
        assert (lane._load_state, rig.wire.received) == (True, [])

    def test_a_lane_that_was_not_prestaged_is_refused(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        _prestage(rig, "lane2")
        assert rig.unit.parked_swap_engage(rig.lane("lane1"), rig.extruder) == (
            False, "lane1 was not fed to the toolhead by a parked swap")
        assert rig.wire.received == []
        assert list(rig.unit._parked_swap_prestaged) == [1]
        assert rig.unit._prev_states_stale is False

    def test_not_connected_keeps_the_prestage(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig)
        connection_of(rig).disconnect()
        assert rig.unit.parked_swap_engage(lane, rig.extruder) == (
            False, "BMCU not connected (/dev/ttyACM0)")
        assert rig.unit._parked_swap_prestaged[1]["engaged"] is False
        assert _hold_state(rig) == RELEASED

    def test_a_failure_keeps_the_prestage_not_engaged_and_releases(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig)
        rig.wire.refuse = {MSG_MARK_LOADED: 7}
        ok, _reason = rig.unit.parked_swap_engage(lane, rig.extruder)
        assert ok is False
        assert rig.unit._parked_swap_prestaged[1]["engaged"] is False
        assert _hold_state(rig) == RELEASED
        assert rig.errors() == []

    def test_after_a_failed_engage_the_stock_load_continues_from_the_prestage(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig)
        rig.wire.refuse = {MSG_MARK_LOADED: 7}
        assert rig.unit.parked_swap_engage(lane, rig.extruder)[0] is False
        rig.wire.refuse = {}
        rig.wire.received.clear()
        rig.logger.messages.clear()
        # the filament is still at the sensor: no refusal, no second feed
        assert rig.unit._load_inner(lane, rig.extruder) is True
        assert _types(rig) == [MSG_MARK_LOADED, MSG_SET_MOTION]
        assert rig.errors() == []
        assert rig.unit._parked_swap_prestaged == {}

    def test_an_abort_while_it_finishes_a_partial_prestage(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, at_entry=False)

        def abort_once(now: float) -> None:
            if rig.wire.running_op is not None:
                rig.reactor.on_pause = None
                rig.unit.parked_swap_abort(lane)
        rig.reactor.on_pause = abort_once
        assert rig.unit.parked_swap_engage(lane, rig.extruder) == (False, "stopped")
        # the filament may be anywhere up to the head: the record stays, not engaged
        assert rig.unit._parked_swap_prestaged[1]["engaged"] is False
        assert _hold_state(rig) == RELEASED


class TestAfcBMCUParkedSwapGripped:
    def test_records_the_length_on_an_engaged_lane(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig)
        assert rig.unit.parked_swap_engage(lane, rig.extruder) == (True, "")
        rig.wire.received.clear()
        rig.logger.messages.clear()
        rig.unit.parked_swap_gripped(lane, rig.extruder, 18.5)
        assert rig.unit._parked_swap_prestaged[1]["gripped_mm"] == 18.5
        # Still not loaded, and nothing sent.
        assert (lane.tool_loaded, rig.extruder.lane_loaded, rig.wire.received,
                rig.logger.messages) == (False, None, [], [])

    def test_a_move_cut_short_at_once_and_a_negative_length(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig)
        rig.unit._parked_swap_prestaged[1]["engaged"] = True
        rig.unit.parked_swap_gripped(lane, rig.extruder, 0.0)
        assert rig.unit._parked_swap_prestaged[1]["gripped_mm"] == 0.0
        rig.unit.parked_swap_gripped(lane, rig.extruder, -3.0)
        assert rig.unit._parked_swap_prestaged[1]["gripped_mm"] == 0.0

    def test_a_lane_that_is_not_engaged_is_not_recorded(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig)
        rig.unit.parked_swap_gripped(lane, rig.extruder, 18.0)
        assert rig.unit._parked_swap_prestaged[1]["gripped_mm"] == 0.0
        assert rig.logger.messages == [
            ("warning", "BMCU BMCU_1: lane2 is not engaged by a parked swap, 18mm into the "
                        "gears of extruder is not recorded")]

    def test_a_lane_without_a_prestage_is_not_recorded(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit.parked_swap_gripped(rig.lane("lane1"), rig.extruder, 18.0)
        assert rig.unit._parked_swap_prestaged == {}
        assert rig.logger.messages == [
            ("warning", "BMCU BMCU_1: lane1 is not engaged by a parked swap, 18mm into the "
                        "gears of extruder is not recorded")]


class TestAfcBMCUParkedSwapEngageSteps:
    def _run(self, rig: Any, lane: FakeLane) -> Any:
        channel = rig.unit._channel(lane)
        record = rig.unit._parked_swap_prestaged[channel]
        return rig.unit._parked_swap_engage_steps(connection_of(rig), lane, rig.extruder,
                                                  channel, record)

    def test_marks_loaded_and_follows(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig)
        lane.loaded_to_hub = False
        assert self._run(rig, lane) == (True, "")
        assert _types(rig) == [MSG_MARK_LOADED, MSG_SET_MOTION]
        assert _motions(rig) == [bytes([1, MOTION_ON_USE])]
        assert (rig.wire.route[1], rig.wire.motion[1]) == (ROUTE_LOADED, MOTION_ON_USE)
        # docked: the hub keeps the prestaged lane's reading
        assert (lane.loaded_to_hub, lane._load_state) == (True, False)
        assert rig.logger.messages == [("info", "BMCU parked swap: lane2 engaged, the BMCU "
                                                "follows the extruder")]
        # tool_stn and AFC's lane state are the module's.
        assert rig.afc.move_e_pos.calls == []
        assert (lane.status, lane.tool_loaded) == (None, False)
        rig.afc.save_vars.assert_not_called()
        assert rig.errors() == []

    def test_a_prestage_no_longer_at_the_sensor_is_fed_again(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, at_entry=True)
        lane.sensor_readings = [False, False, True, True]
        assert self._run(rig, lane) == (True, "")
        assert _types(rig) == [MSG_SET_MOTION, MSG_GET_STATUS, MSG_FEED_TO_CONTACT,
                               bmcu_module.MSG_ABORT_OP, MSG_MARK_LOADED, MSG_SET_MOTION]

    def test_a_partial_prestage_that_cannot_be_finished_fails(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, at_entry=False, distance_mm=420.0)
        rig.wire.op_script = [{"state": OP_STATE_FAILED, "reason": 11, "measured_mm": 640.0}]
        assert self._run(rig, lane) == (
            False, "BMCU feed for lane2 stopped: distance_limit after 640mm more without "
                   "reaching the toolhead sensor")
        assert rig.wire.sent(MSG_MARK_LOADED) == []
        assert lane._load_state is False

    def test_without_a_sensor_the_record_decides(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, tool_start=None)
        lane = _prestage(rig, at_entry=True)
        lane.sensor = False  # never read without a sensor
        assert self._run(rig, lane) == (True, "")
        assert _types(rig) == [MSG_MARK_LOADED, MSG_SET_MOTION]

    @pytest.mark.parametrize("refused, sent", [
        (MSG_MARK_LOADED, [MSG_MARK_LOADED] + IDLE_STOP),
        (MSG_SET_MOTION, [MSG_MARK_LOADED, MSG_SET_MOTION, MSG_GET_STATUS, MSG_SET_MOTION,
                          MSG_STOP_ALL])])
    def test_follower_refused(self, monkeypatch: pytest.MonkeyPatch, refused: int,
                              sent: List[int]) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig)
        lane.loaded_to_hub = False
        rig.wire.refuse = {refused: 7}
        assert self._run(rig, lane) == (
            False, "BMCU could not start following the extruder for lane2: BMCU BMCU_1: "
                   "command rejected, error 7")
        assert _types(rig) == sent
        assert (lane.loaded_to_hub, lane._load_state) == (False, False)


class TestAfcBMCUParkedSwapHubAfterEngage:
    def test_a_picked_head_raises_the_signal(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.extruder.picked = True
        lane = rig.lane("lane2")
        rig.unit._parked_swap_hub_after_engage(lane, rig.extruder)
        assert (lane._load_state, lane.tool_loaded) == (True, False)
        assert afc_hub.state.fget(rig.hub) is True

    def test_a_docked_head_keeps_the_prestaged_reading(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = rig.lane("lane2")
        lane._load_state = True
        rig.unit._parked_swap_hub_after_engage(lane, rig.extruder)
        assert lane._load_state is False
        assert afc_hub.state.fget(rig.hub) is False

    def test_a_real_hub_switch_is_left_to_its_pin(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False, hub_virtual=False)
        rig.extruder.picked = True
        lane = rig.lane("lane2")
        rig.unit._parked_swap_hub_after_engage(lane, rig.extruder)
        assert lane._load_state is False


class TestAfcBMCUParkedSwapFinishPartial:
    def _run(self, rig: Any, lane: FakeLane) -> str:
        channel = rig.unit._channel(lane)
        record = rig.unit._parked_swap_prestaged[channel]
        result: str = rig.unit._parked_swap_finish_partial(connection_of(rig), lane, channel,
                                                           record)
        return result

    def test_feeds_the_rest_to_the_sensor(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, at_entry=False, distance_mm=420.0)
        lane.sensor_readings = [False, True, True]
        rig.wire.motion[1] = MOTION_ON_USE
        assert self._run(rig, lane) == ""
        assert _types(rig) == [MSG_SET_MOTION, MSG_GET_STATUS, MSG_FEED_TO_CONTACT,
                               bmcu_module.MSG_ABORT_OP]
        assert _motions(rig) == [bytes([1, MOTION_IDLE])]
        # staged lane: 900 bowden + 100 overshoot = 1000 route, 420 already fed, so 580
        # remain; at the configured 82 %, not the parked threshold
        assert rig.wire.received[2][3] == pack_feed(1, 580.0, 82, 100000)
        assert rig.logger.messages == [
            ("info", "BMCU parked swap: continuing the partial feed of lane2, already 420mm, "
                     "searching 580mm more")]

    @pytest.mark.parametrize("already, search", [(900.0, 250.0), (990.0, 250.0), (0.0, 1000.0)])
    def test_search_length(self, monkeypatch: pytest.MonkeyPatch, already: float,
                           search: float) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, at_entry=False, distance_mm=already)
        lane.sensor_readings = [False, True, True]
        assert self._run(rig, lane) == ""
        assert rig.wire.received[2][3] == pack_feed(1, search, 82, 100000)

    def test_a_short_route_caps_the_search(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.hub.afc_bowden_length = 80.0
        lane = _prestage(rig, at_entry=False, distance_mm=170.0)
        lane.sensor_readings = [False, True, True]
        assert self._run(rig, lane) == ""
        # 80 + 100 overshoot = 180 route; 10 remain, floored at 50, searched 250, capped 180
        assert rig.wire.received[2][3] == pack_feed(1, 180.0, 82, 100000)

    def test_channel_that_does_not_come_to_rest(self, monkeypatch: pytest.MonkeyPatch) -> None:
        wire = _StuckMotionWire()
        rig = make_unit(monkeypatch, wire=wire)
        lane = _prestage(rig, at_entry=False)
        wire.motion[1] = MOTION_ON_USE
        assert self._run(rig, lane) == (
            "BMCU channel 2 is not idle before finishing the feed of lane2")
        assert rig.wire.sent(MSG_FEED_TO_CONTACT) == []

    def test_refused_feed(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, at_entry=False)
        rig.wire.refuse = {MSG_FEED_TO_CONTACT: 7}
        assert self._run(rig, lane) == (
            "BMCU feed failed for lane2: BMCU BMCU_1: command rejected, error 7")
        assert _types(rig)[-3:] == IDLE_STOP

    def test_a_bad_feed_value(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, at_entry=False)
        bad_feed: Any = Recorder(raises=ValueError("bad"))
        rig.unit._parked_swap_feed_op = bad_feed  # type: ignore[method-assign]
        assert self._run(rig, lane) == "BMCU feed failed for lane2: bad"

    def test_a_stop_from_the_unit_ends_it_stopped(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, at_entry=False)

        def stop_once(now: float) -> None:
            rig.reactor.on_pause = None
            rig.unit._parked_swap_aborted.add(1)
        rig.reactor.on_pause = stop_once
        assert self._run(rig, lane) == "stopped"
        assert rig.wire.running_op is None
        assert _types(rig)[-3:] == IDLE_STOP

    def test_the_channel_ran_empty(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, at_entry=False)
        rig.wire.op_script = [{"state": OP_STATE_FAILED, "reason": 3, "measured_mm": 12.0}]
        assert self._run(rig, lane) == (
            "runout: BMCU channel 2 ran out of filament after 12mm while feeding lane2")

    def test_sensor_never_triggers(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, at_entry=False)
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 10, "measured_mm": 33.0}]
        assert self._run(rig, lane) == (
            "BMCU feed for lane2 stopped: contact after 33mm more without reaching the "
            "toolhead sensor")
        assert _types(rig)[-3:] == IDLE_STOP


class TestAfcBMCUParkedSwapHolds:
    def _check(self, rig: Any, lane: FakeLane) -> bool:
        """Ask, and prove the asking sent nothing and changed nothing."""
        before = (dict(rig.unit._parked_swap_prestaged), len(rig.wire.received),
                  list(rig.logger.messages))
        result: bool = rig.unit.parked_swap_holds(lane)
        assert (dict(rig.unit._parked_swap_prestaged), len(rig.wire.received),
                list(rig.logger.messages)) == before
        return result

    def test_true_after_a_parked_swap_feed(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane2")
        _arm_load(rig, lane)
        assert rig.unit.parked_swap_feed(lane, rig.extruder, StopScript()) == (True, "")
        assert self._check(rig, lane) is True
        assert self._check(rig, rig.lane("lane1")) is False

    def test_true_after_an_engage_and_a_grip(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        assert rig.unit.parked_swap_engage(lane, rig.extruder) == (True, "")
        rig.unit.parked_swap_gripped(lane, rig.extruder, 20.0)
        assert self._check(rig, lane) is True

    def test_true_after_an_abort_and_after_a_failed_engage(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        rig.unit.parked_swap_abort(lane)
        assert self._check(rig, lane) is True
        rig.wire.refuse = {MSG_MARK_LOADED: 7}
        assert rig.unit.parked_swap_engage(lane, rig.extruder)[0] is False
        assert self._check(rig, lane) is True

    def test_false_with_no_record(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        assert self._check(rig, rig.lane("lane2")) is False

    def test_false_for_a_lane_outside_the_channel_map(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        _prestage(rig, "lane2")
        assert self._check(rig, FakeLane("lane9", 9)) is False

    def test_false_when_the_channel_holds_another_lanes_record(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        _prestage(rig, "lane2")
        rig.unit._parked_swap_prestaged[1]["lane"] = "lane9"
        assert self._check(rig, rig.lane("lane2")) is False

    def test_false_after_afc_bmcu_stop(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        rig.unit.cmd_AFC_BMCU_STOP(FakeGcmd())
        assert self._check(rig, lane) is False

    def test_true_after_afc_bmcu_stop_with_the_link_down(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        connection_of(rig).disconnect()
        gcmd = FakeGcmd()
        rig.unit.cmd_AFC_BMCU_STOP(gcmd)
        assert gcmd.responses == ["BMCU BMCU_1 not connected"]
        assert self._check(rig, lane) is True

    def test_false_after_a_restart(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        _prestage(rig, "lane2")
        again = make_unit(monkeypatch, wire=rig.wire)
        assert self._check(again, again.lane("lane2")) is False

    def test_false_after_a_stock_load_of_the_lane(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        assert rig.unit._load_inner(lane, rig.extruder) is True
        assert self._check(rig, lane) is False

    def test_false_after_a_stock_unload_of_the_lane(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        lane.sensor = False
        assert rig.unit._unload_inner(lane, rig.extruder) is True
        assert self._check(rig, lane) is False

    def test_false_after_a_new_release_of_the_lane(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        assert rig.unit.parked_swap_pre_tip(lane, rig.extruder) == (True, "")
        assert self._check(rig, lane) is False

    def test_false_after_the_filament_is_removed(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        rig.unit.on_filament_remove(lane)
        assert self._check(rig, lane) is False

    def test_false_after_an_eject(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 1}]
        rig.unit.eject_lane(lane)
        assert self._check(rig, lane) is False

    def test_false_after_prep_finds_the_channel_empty(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane3")
        assert rig.wire.present[2] == 0
        rig.unit.system_Test(lane, 0.0, False, False)
        assert self._check(rig, lane) is False

    def test_false_after_another_lanes_load_pulled_it_back(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        lane.sensor = False
        assert rig.unit._parked_swap_clear_prestage(connection_of(rig), 1) == ""
        assert self._check(rig, lane) is False


class TestAfcBMCUParkedSwapClearAdvice:
    BOTH = ("eject it with LANE_UNLOAD LANE=lane3, or load it again with its own tool change, "
            "which feeds it from where it is")
    EJECT = "eject it with LANE_UNLOAD LANE=lane3 and load its spool again"

    def test_both_when_the_sensor_reads_clear(self, monkeypatch: pytest.MonkeyPatch) -> None:
        # an outgoing lane whose pull-back did not end: its own load feeds it on
        rig = make_unit(monkeypatch, connected=False)
        rig.lane("lane3").sensor = False
        assert rig.unit.parked_swap_clear_advice(rig.lane("lane3")) == self.BOTH
        assert (rig.logger.messages, rig.reactor.callbacks) == ([], [])

    def test_only_the_eject_when_the_sensor_sees_filament(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        # after AFC_BMCU_STOP forgot a prestage: _load_inner would stop at its sensor test
        rig = make_unit(monkeypatch, connected=False)
        lane = rig.lane("lane3")
        lane.sensor = True
        assert rig.unit.parked_swap_clear_advice(lane) == self.EJECT

    def test_both_while_the_unit_holds_the_prestage(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = _prestage(rig, "lane3")
        assert lane.sensor is True
        assert rig.unit.parked_swap_clear_advice(lane) == self.BOTH

    @pytest.mark.parametrize("tool_start", [None, "virtual"])
    def test_both_on_a_head_without_a_sensor(self, monkeypatch: pytest.MonkeyPatch,
                                             tool_start: Any) -> None:
        rig = make_unit(monkeypatch, connected=False, tool_start=tool_start)
        lane = rig.lane("lane3")
        lane.sensor = True  # never read without a sensor
        assert rig.unit.parked_swap_clear_advice(lane) == self.BOTH

    def test_a_u1_head_sensor_counts(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False, tool_start=None)
        rig.extruder.fila_tool_start = object()
        lane = rig.lane("lane3")
        lane.sensor = True
        assert rig.unit.parked_swap_clear_advice(lane) == self.EJECT

    def test_matches_what_the_stock_load_does(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.present[2] = 1
        connection_of(rig).refresh()
        lane = rig.lane("lane3")
        lane.sensor = True
        assert rig.unit.parked_swap_clear_advice(lane) == self.EJECT
        assert rig.unit._load_inner(lane, rig.extruder) is False
        assert rig.errors()[0].startswith("Toolhead sensor detects filament before the BMCU "
                                          "feed for lane3.")


class TestAfcBMCUParkedSwapTimeBudget:
    def test_defaults(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        # 4 s buffer wait + 60 s pull-back + 100 s feed + its 5 s + 10 s margin
        assert rig.unit.parked_swap_time_budget() == 179.0

    def test_follows_the_configured_timeouts(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False,
                        values={"unload_timeout": 90.0, "feed_timeout": 30.0})
        assert rig.unit.parked_swap_time_budget() == 4.0 + 90.0 + 30.0 + 5.0 + 10.0


class TestAfcBMCUParkedSwapAbort:
    def test_idle_lane_is_left_alone(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _loaded_lane(rig)
        rig.wire.motion[0] = MOTION_ON_USE
        rig.unit._parked_swap_aborted.add(0)
        rig.unit.parked_swap_abort(lane)
        assert rig.wire.received == []
        assert rig.wire.motion[0] == MOTION_ON_USE
        assert _hold_state(rig) == RELEASED
        assert rig.unit._prev_states_stale is False

    def test_a_completed_prestage_is_kept(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        record = dict(rig.unit._parked_swap_prestaged[1])
        rig.unit.parked_swap_abort(lane)
        assert rig.unit._parked_swap_prestaged == {1: record}
        assert rig.wire.received == []
        assert lane.loaded_to_hub is True
        # The stock load of that lane still continues from it.
        assert rig.unit._load_inner(lane, rig.extruder) is True
        assert rig.wire.sent(MSG_FEED_TO_CONTACT) == []
        assert rig.unit._parked_swap_prestaged == {}

    def test_a_running_method_keeps_its_prestage(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        _prestage(rig, "lane1")
        rig.unit._parked_swap_hold(1)
        rig.unit._parked_swap_running.add(1)
        rig.unit.parked_swap_abort(lane)
        assert sorted(rig.unit._parked_swap_prestaged) == [0, 1]
        assert rig.unit._parked_swap_aborted == {1}

    def test_an_engaged_and_gripped_lane_is_left_followed_with_its_record(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        assert rig.unit.parked_swap_engage(lane, rig.extruder) == (True, "")
        rig.unit.parked_swap_gripped(lane, rig.extruder, 20.0)
        rig.wire.received.clear()
        rig.unit.parked_swap_abort(lane)
        assert rig.wire.received == []
        assert (rig.wire.route[1], rig.wire.motion[1]) == (ROUTE_LOADED, MOTION_ON_USE)
        record = rig.unit._parked_swap_prestaged[1]
        assert (record["engaged"], record["gripped_mm"]) == (True, 20.0)
        # The stock load of that lane copes: no second engage, tool_stn less the 20.
        assert rig.unit._load_inner(lane, rig.extruder) is True
        assert _types(rig) == [MSG_GET_STATUS]
        assert rig.afc.move_e_pos.calls == [((52.0, 25.0, "tool stn"), {})]

    def test_undoes_pre_tip(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig, "lane2")
        assert rig.wire.motion[1] == MOTION_BEFORE_PULL_BACK
        rig.unit.parked_swap_abort(lane)
        assert _types(rig) == IDLE_STOP + [MSG_RUNTIME_SYNC]
        assert rig.wire.motion[1] == MOTION_IDLE
        assert rig.wire.runtime_payloads == [default_runtime_payload()]
        assert _hold_state(rig) == RELEASED
        assert rig.unit._prev_states_stale is True
        assert rig.errors() == []

    def test_twice(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        rig.unit.parked_swap_abort(lane)
        rig.wire.received.clear()
        rig.unit.parked_swap_abort(lane)
        assert rig.wire.received == []
        assert _hold_state(rig) == RELEASED

    def test_link_down(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        connection_of(rig).disconnect()
        rig.unit.parked_swap_abort(lane)
        assert rig.wire.received == []
        assert _hold_state(rig) == RELEASED

    def test_never_connected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.unit.parked_swap_abort(rig.lane("lane1"))
        assert _hold_state(rig) == RELEASED

    def test_a_hold_alone_is_undone(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit._parked_swap_hold(0)
        rig.unit.parked_swap_abort(rig.lane("lane1"))
        assert _types(rig) == IDLE_STOP
        assert _hold_state(rig) == RELEASED

    def test_a_preparation_alone_is_undone(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        rig.unit._parked_swap_release(0)
        rig.unit.parked_swap_abort(lane)
        assert _types(rig) == IDLE_STOP + [MSG_RUNTIME_SYNC]
        assert _hold_state(rig) == RELEASED

    def test_a_running_method_is_only_told_to_stop(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        rig.unit._parked_swap_running.add(0)
        rig.unit.parked_swap_abort(lane)
        # Nothing sent, nothing released: the method does that itself as it ends.
        assert rig.wire.received == []
        assert _hold_state(rig) == (True, 1, {0}, {0: True}, {0}, {0})

    def test_abort_mid_wait_then_a_foreground_operation_before_the_method_wakes(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        rig.wire.pullback = None
        seen: List[Any] = []

        def abort_then_foreground(now: float) -> None:
            rig.reactor.on_pause = None
            before = len(rig.wire.received)
            rig.unit.parked_swap_abort(lane)
            seen.append(("after abort", rig.wire.received[before:], rig.unit._operation_holds))
            with rig.unit._operation():
                seen.append(("in foreground", rig.unit._operation_holds))
            seen.append(("after foreground", rig.unit._operation_active,
                         list(rig.wire.runtime_payloads)))
        rig.reactor.on_pause = abort_then_foreground
        assert rig.unit.parked_swap_pull_back(lane, rig.extruder, StopScript()) == (
            False, "stopped")
        # Up to the method's own wake-up the abort sent nothing and the hold stayed, also
        # through a foreground operation that began and ended meanwhile.
        assert seen == [("after abort", [], 1), ("in foreground", 2),
                        ("after foreground", True, [])]
        # Then the method stopped the channel and restored the length, once each.
        sent = _types(rig)
        assert sent[-4:] == IDLE_STOP + [MSG_RUNTIME_SYNC]
        assert _motions(rig) == [bytes([0, MOTION_PULL_BACK]), bytes([0, MOTION_IDLE])]
        assert rig.wire.runtime_payloads == [default_runtime_payload()]
        assert _hold_state(rig) == RELEASED

    def test_a_stale_stop_flag_is_cleared(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _pre_tipped(rig)
        rig.unit._parked_swap_aborted.add(0)
        rig.unit.parked_swap_abort(lane)
        assert _hold_state(rig) == RELEASED

    def test_a_channel_that_does_not_stop(self, monkeypatch: pytest.MonkeyPatch) -> None:
        wire = _StuckMotionWire()
        rig = make_unit(monkeypatch, wire=wire)
        lane = _loaded_lane(rig)
        rig.unit._parked_swap_hold(0)
        wire.motion[0] = MOTION_PULL_BACK
        rig.unit.parked_swap_abort(lane)
        assert wire.motion[0] == MOTION_IDLE
        assert rig.logger.messages == [
            ("error", "BMCU BMCU_1: could not stop channel 1 (BMCU BMCU_1: channel 1 did not "
                      "stop), stopping every channel")]
        assert _hold_state(rig) == RELEASED


# Unit: stock loads on a head a parked swap prestaged

class TestAfcBMCUParkedSwapClearPrestage:
    def test_pulls_the_prestaged_lane_back_and_forgets_it(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        lane.sensor_readings = [False]
        lane._load_state = True
        rig.wire.pullback_buffer = [99] * 3
        rig.wire.pullback = {"polls": 3, "meters": 0.9, "present": None}
        assert rig.unit._parked_swap_clear_prestage(connection_of(rig), 1) == ""
        assert _types(rig) == [MSG_RUNTIME_SYNC, MSG_SET_MOTION, MSG_GET_STATUS, MSG_GET_STATUS,
                               MSG_GET_STATUS, MSG_RUNTIME_SYNC, MSG_MARK_UNLOADED,
                               MSG_GET_STATUS]
        # over the lane's unload length, not the BMCU's standing 200 mm
        assert rig.wire.runtime_payloads == [rig.unit._runtime_payload((1, 1000.0)),
                                             default_runtime_payload()]
        assert _motions(rig) == [bytes([1, MOTION_PULL_BACK])]
        assert rig.unit._parked_swap_prestaged == {}
        assert (lane.loaded_to_hub, lane._load_state, rig.unit._unstaged) == (
            True, False, {"lane2"})
        assert rig.logger.messages == [("info", "BMCU BMCU_1: pulled back lane2, which a parked "
                                                "swap had fed to the toolhead")]

    def test_a_gripped_lane_is_backed_out_of_the_gears_first(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.extruder.picked = True
        lane = _prestage(rig, "lane2")
        lane.sensor_readings = [False]
        record = rig.unit._parked_swap_prestaged[1]
        record["engaged"] = True
        record["gripped_mm"] = 20.0
        rig.wire.route[1] = ROUTE_LOADED
        rig.wire.motion[1] = MOTION_ON_USE
        assert rig.unit._parked_swap_clear_prestage(connection_of(rig), 1) == ""
        assert _motions(rig) == [bytes([1, MOTION_BEFORE_PULL_BACK]),
                                 bytes([1, MOTION_PULL_BACK])]
        assert rig.afc.move_e_pos.calls == [
            ((-110.0, 25.0, "BMCU parked swap back out"), {"wait_tool": True})]
        assert (rig.wire.route[1], rig.unit._parked_swap_prestaged) == (ROUTE_EMPTY, {})
        assert rig.wire.runtime_payloads == [rig.unit._runtime_payload((1, 1000.0)),
                                             default_runtime_payload()]

    def test_a_lane_engaged_at_the_finish_is_backed_out_too(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        # engaged with the head picked, the finish's own E moves may have taken it in
        rig = make_unit(monkeypatch)
        rig.extruder.picked = True
        lane = _prestage(rig, "lane2")
        assert rig.unit.parked_swap_engage(lane, rig.extruder) == (True, "")
        assert rig.unit._parked_swap_prestaged[1]["gripped_mm"] == 0.0
        rig.afc.move_e_pos.calls.clear()
        lane.sensor = False
        assert rig.unit._parked_swap_clear_prestage(connection_of(rig), 1) == ""
        assert rig.afc.move_e_pos.calls == [
            ((-110.0, 25.0, "BMCU parked swap back out"), {"wait_tool": True})]
        assert _motions(rig)[-2:] == [bytes([1, MOTION_BEFORE_PULL_BACK]),
                                      bytes([1, MOTION_PULL_BACK])]

    def test_an_engaged_lane_needs_the_head_picked_up(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        _prestage(rig, "lane2")
        rig.unit._parked_swap_prestaged[1]["engaged"] = True
        assert rig.unit._parked_swap_clear_prestage(connection_of(rig), 1) == (
            "the BMCU took it up at extruder, so it may be in the gears, and that head is not "
            "picked up")
        assert (rig.wire.received, rig.afc.move_e_pos.calls) == ([], [])

    def test_a_gripped_lane_needs_the_head_picked_up(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        _prestage(rig, "lane2")
        rig.unit._parked_swap_prestaged[1]["gripped_mm"] = 20.0
        assert rig.unit._parked_swap_clear_prestage(connection_of(rig), 1) == (
            "it is 20mm into the gears of extruder and that head is not picked up")
        assert (rig.wire.received, rig.afc.move_e_pos.calls) == ([], [])
        assert list(rig.unit._parked_swap_prestaged) == [1]

    def test_a_docked_head_is_fine_for_a_lane_that_is_not_gripped(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        lane.sensor = False
        assert rig.unit._parked_swap_clear_prestage(connection_of(rig), 1) == ""
        assert rig.afc.move_e_pos.calls == []

    def test_a_failed_back_out_restores_the_length_and_stops(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.extruder.picked = True
        _prestage(rig, "lane2")
        rig.unit._parked_swap_prestaged[1]["gripped_mm"] = 20.0
        rig.wire.buffer_pct[1] = 99
        connection_of(rig).refresh()
        rig.wire.received.clear()
        assert rig.unit._parked_swap_clear_prestage(connection_of(rig), 1) == (
            "BMCU BMCU_1: buffer stayed at 99% before the pull-back")
        assert rig.wire.runtime_payloads[-1] == default_runtime_payload()
        assert rig.wire.motion[1] == MOTION_IDLE
        assert bytes([1, MOTION_PULL_BACK]) not in _motions(rig)

    def test_a_lane_that_left_the_unit(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        _prestage(rig, "lane2")
        del rig.unit.lanes["lane2"]
        assert rig.unit._parked_swap_clear_prestage(connection_of(rig), 1) == (
            "lane lane2 is no longer on unit BMCU_1")
        assert (rig.wire.received, rig.unit._parked_swap_prestaged) == ([], {})

    def test_sensor_still_sees_filament(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        assert rig.unit._parked_swap_clear_prestage(connection_of(rig), 1) == (
            "the toolhead sensor still detects filament after the pull-back")
        assert rig.wire.sent(MSG_MARK_UNLOADED) == []
        assert list(rig.unit._parked_swap_prestaged) == [1]
        assert lane.loaded_to_hub is True

    def test_a_head_without_a_sensor_is_not_asked(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, tool_start=None)
        _prestage(rig, "lane2")
        assert rig.unit._parked_swap_clear_prestage(connection_of(rig), 1) == ""

    def test_failed_pull_back_restores_the_length_and_stops(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, values={"unload_timeout": 2.0})
        _prestage(rig, "lane2")
        rig.wire.pullback = None
        assert rig.unit._parked_swap_clear_prestage(connection_of(rig), 1) == (
            "BMCU BMCU_1: pull-back did not finish in 2s")
        assert rig.wire.runtime_payloads[-1] == default_runtime_payload()
        assert rig.wire.motion[1] == MOTION_IDLE
        assert list(rig.unit._parked_swap_prestaged) == [1]

    def test_a_failed_restore_is_ignored(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        lane.sensor = False
        conn = connection_of(rig)
        real = conn.runtime_sync

        def runtime_sync(payload: Any = None) -> None:
            if payload is None:
                raise BMCUError("restore refused")
            real(payload)
        conn.runtime_sync = runtime_sync  # type: ignore[method-assign]
        assert rig.unit._parked_swap_clear_prestage(conn, 1) == ""

    def test_route_not_empty_after_the_commit(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, wire=_NoCommitWire())
        lane = _prestage(rig, "lane2")
        lane.sensor = False
        rig.wire.route[1] = ROUTE_UNCERTAIN
        assert rig.unit._parked_swap_clear_prestage(connection_of(rig), 1) == (
            "BMCU did not mark channel 2 empty")
        assert list(rig.unit._parked_swap_prestaged) == [1]


class TestAfcBMCUParkedSwapBackOut:
    def test_eases_the_buffer_then_reverses_the_extruder(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        record = rig.unit._parked_swap_prestaged[1]
        record["gripped_mm"] = 22.0
        start = rig.reactor.monotonic()
        rig.unit._parked_swap_back_out(connection_of(rig), lane, 1, record, 32.0)
        assert _types(rig) == [MSG_SET_MOTION]
        assert _motions(rig) == [bytes([1, MOTION_BEFORE_PULL_BACK])]
        assert rig.reactor.pauses == [pytest.approx(start + 0.2)]
        assert lane.activate_toolhead_extruder.call_count == 1
        # the given distance, at the extruder's unload speed
        assert rig.afc.move_e_pos.calls == [
            ((-32.0, 25.0, "BMCU parked swap back out"), {"wait_tool": True})]
        assert record["gripped_mm"] == 0.0
        assert rig.logger.messages == [
            ("info", "BMCU BMCU_1: backing lane2 32mm out of the gears of extruder, where a "
                     "parked swap had left it")]

    def test_a_refused_buffer_mode_moves_nothing(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        record = rig.unit._parked_swap_prestaged[1]
        record["gripped_mm"] = 22.0
        rig.wire.refuse = {MSG_SET_MOTION: 7}
        with pytest.raises(BMCUError, match="command rejected, error 7"):
            rig.unit._parked_swap_back_out(connection_of(rig), lane, 1, record, 32.0)
        assert (rig.afc.move_e_pos.calls, record["gripped_mm"]) == ([], 22.0)

    def test_a_buffer_left_on_its_stop_is_a_failure(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = _prestage(rig, "lane2")
        record = rig.unit._parked_swap_prestaged[1]
        record["gripped_mm"] = 22.0
        rig.wire.buffer_pct[1] = 99
        connection_of(rig).refresh()
        with pytest.raises(BMCUError, match="buffer stayed at 99% before the pull-back"):
            rig.unit._parked_swap_back_out(connection_of(rig), lane, 1, record, 32.0)


class TestAfcBMCUParkedSwapBackOutMm:
    def _record(self, engaged: bool, gripped_mm: float) -> Dict[str, Any]:
        return {"lane": "lane2", "extruder": "extruder", "at_entry": True, "distance_mm": 955.0,
                "buffer_pct": 50, "engaged": engaged, "gripped_mm": gripped_mm}

    @pytest.mark.parametrize("engaged, gripped, unload, expected", [
        (False, 0.0, 100.0, 0.0),
        # engaged: the longer of the grip and tool_stn_unload, plus short_move_dis 10
        (True, 0.0, 100.0, 110.0),
        (True, 20.0, 100.0, 110.0),
        (True, 120.0, 100.0, 130.0),
        (True, 0.0, 0.0, 10.0),
        # a grip recorded without the engage flag is still in the gears
        (False, 20.0, 0.0, 30.0),
    ])
    def test_each_state(self, monkeypatch: pytest.MonkeyPatch, engaged: bool, gripped: float,
                        unload: float, expected: float) -> None:
        rig = make_unit(monkeypatch, connected=False)
        rig.extruder.tool_stn_unload = unload
        lane = rig.lane("lane2")
        assert rig.unit._parked_swap_back_out_mm(lane, self._record(engaged, gripped)) == (
            expected)


class TestAfcBMCUParkedSwapStillFollowed:
    def _record(self, engaged: bool) -> Dict[str, Any]:
        return {"lane": "lane2", "extruder": "extruder", "at_entry": True, "distance_mm": 955.0,
                "buffer_pct": 50, "engaged": engaged, "gripped_mm": 0.0}

    @pytest.mark.parametrize("engaged, route, motion, sent, expected", [
        (True, ROUTE_LOADED, MOTION_ON_USE, [MSG_GET_STATUS], True),
        (True, ROUTE_EMPTY, MOTION_ON_USE, [MSG_GET_STATUS], False),
        (True, ROUTE_LOADED, MOTION_IDLE, [MSG_GET_STATUS], False),
        (False, ROUTE_LOADED, MOTION_ON_USE, [], False),
    ])
    def test_each_state(self, monkeypatch: pytest.MonkeyPatch, engaged: bool, route: int,
                        motion: int, sent: List[int], expected: bool) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.route[1] = route
        rig.wire.motion[1] = motion
        assert rig.unit._parked_swap_still_followed(connection_of(rig), 1,
                                                    self._record(engaged)) is expected
        assert _types(rig) == sent

    def test_a_failed_status_read_is_not_followed(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.route[1] = ROUTE_LOADED
        rig.wire.motion[1] = MOTION_ON_USE
        connection_of(rig).refresh()
        connection_of(rig).refresh = Recorder(  # type: ignore[method-assign]
            raises=BMCUTimeoutError("no status"))
        assert rig.unit._parked_swap_still_followed(connection_of(rig), 1,
                                                    self._record(True)) is False


class TestAfcBMCUParkedSwapClearOthers:
    def _run(self, rig: Any, name: str = "lane1") -> bool:
        lane = rig.lane(name)
        result: bool = rig.unit._parked_swap_clear_others(connection_of(rig), lane, rig.extruder,
                                                         rig.unit._channel(lane))
        return result

    def test_nothing_prestaged(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        assert self._run(rig) is True
        assert rig.wire.received == []

    def test_its_own_prestage_is_kept(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        _prestage(rig, "lane1")
        assert self._run(rig) is True
        assert (rig.wire.received, list(rig.unit._parked_swap_prestaged)) == ([], [0])

    def test_a_prestage_at_another_head_is_kept(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        _prestage(rig, "lane2")
        rig.unit._parked_swap_prestaged[1]["extruder"] = "extruder9"
        assert self._run(rig) is True
        assert (rig.wire.received, list(rig.unit._parked_swap_prestaged)) == ([], [1])

    def test_another_lanes_prestage_at_this_head_is_pulled_back(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        other = _prestage(rig, "lane2")
        other.sensor_readings = [False]
        assert self._run(rig) is True
        assert rig.unit._parked_swap_prestaged == {}
        assert rig.wire.sent(MSG_MARK_UNLOADED)[0][3] == bytes([1])
        assert rig.errors() == []

    @pytest.mark.parametrize("in_print", [False, True])
    def test_a_prestage_that_cannot_be_cleared_fails_the_load(
            self, monkeypatch: pytest.MonkeyPatch, in_print: bool) -> None:
        rig = make_unit(monkeypatch)
        rig.afc.function.in_print.return_value = in_print
        _prestage(rig, "lane2")
        assert self._run(rig) is False
        message = ("lane2 was fed to the toolhead of extruder by a parked lane swap and could "
                   "not be pulled back before loading lane1: the toolhead sensor still detects "
                   "filament after the pull-back.\nTo resolve, pull lane2 back by hand or with "
                   "LANE_MOVE LANE=lane2 DISTANCE=-<mm>, after retracting the extruder if the "
                   "lane is in its gears, then run AFC_BMCU_STOP UNIT=BMCU_1 to forget the "
                   "parked swap's feed.")
        rig.afc.error.handle_lane_failure.assert_called_once_with(rig.lane("lane1"), message,
                                                                 pause=in_print)
        assert list(rig.unit._parked_swap_prestaged) == [1]


class TestAfcBMCUParkedSwapRecordEnds:
    """A prestage record, kept after an engage, ends when its lane is unloaded or removed."""

    def _engaged(self, rig: Any) -> FakeLane:
        lane = _prestage(rig, "lane1")
        rig.unit._parked_swap_prestaged[0]["engaged"] = True
        rig.unit._parked_swap_prestaged[0]["gripped_mm"] = 20.0
        _prestage(rig, "lane2")
        return lane

    def test_at_a_stock_unload(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = self._engaged(rig)
        _loaded_lane(rig)
        lane.sensor = False
        assert rig.unit._unload_inner(lane, rig.extruder) is True
        assert list(rig.unit._parked_swap_prestaged) == [1]

    def test_at_a_parked_swap_release(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = self._engaged(rig)
        assert rig.unit.parked_swap_pre_tip(lane, rig.extruder) == (True, "")
        assert list(rig.unit._parked_swap_prestaged) == [1]

    def test_at_removal(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = self._engaged(rig)
        rig.unit.on_filament_remove(lane)
        assert list(rig.unit._parked_swap_prestaged) == [1]

    def test_a_lane_outside_the_channel_map_ends_nothing(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        self._engaged(rig)
        rig.unit._set_not_ready(FakeLane("lane9", 9))
        assert list(rig.unit._parked_swap_prestaged) == [0, 1]
        assert rig.logger.messages == []


def _afc_would_load(rig: Any, lane: FakeLane) -> bool:
    """
    TOOL_LOAD's test before it loads a lane (AFC.py:1764): the lane ready and its hub clear,
    read through the real AFCLane.load_state and AFC_hub.state.

    :return bool: whether AFC's own load would go on to the unit
    """
    load_state: Any = AFCLane.load_state.fget
    hub_state: Any = afc_hub.state.fget
    return (bool(load_state(lane))
            and (not hub_state(lane.hub_obj)
                 or lane.is_direct_hub()))


class TestAfcBMCUParkedSwapStockLoadAfterAnEngage:
    """
    A lane the background job engaged and drew into the gears, its head docked, is not
    loaded: AFC's own load must still reach the unit for that lane and for the others.
    """

    def _gripped_by_the_job(self, rig: Any) -> FakeLane:
        # lane1 has filament in its channel and reads ready, as PREP leaves it
        rig.unit._set_ready(rig.lane("lane1"), False)
        lane = _prestage(rig, "lane2")
        assert rig.unit.parked_swap_engage(lane, rig.extruder) == (True, "")
        rig.unit.parked_swap_gripped(lane, rig.extruder, 20.0)
        return lane

    def test_the_hub_stays_clear_after_the_jobs_engage(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = self._gripped_by_the_job(rig)
        assert afc_hub.state.fget(rig.hub) is False
        assert (_afc_would_load(rig, lane), _afc_would_load(rig, rig.lane("lane1"))) == (
            True, True)

    def test_the_same_lane_loads_from_there(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = self._gripped_by_the_job(rig)
        rig.extruder.picked = True
        assert _afc_would_load(rig, lane) is True
        assert rig.unit.unit_load_lane(lane, rig.extruder) is True
        assert rig.afc.move_e_pos.calls == [((52.0, 25.0, "tool stn"), {})]
        assert lane._load_state is True

    def test_another_lane_loads_after_backing_it_out(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        gripped = self._gripped_by_the_job(rig)
        gripped.sensor_readings = [False]
        rig.extruder.picked = True
        lane = rig.lane("lane1")
        _arm_load(rig, lane)
        assert _afc_would_load(rig, lane) is True
        assert rig.unit.unit_load_lane(lane, rig.extruder) is True
        assert rig.afc.move_e_pos.calls[0] == ((-110.0, 25.0, "BMCU parked swap back out"),
                                               {"wait_tool": True})
        assert (gripped._load_state, lane._load_state) == (False, True)

    def test_after_an_abort(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = self._gripped_by_the_job(rig)
        rig.unit.parked_swap_abort(lane)
        assert (_afc_would_load(rig, lane), _afc_would_load(rig, rig.lane("lane1"))) == (
            True, True)

    def test_after_afc_bmcu_stop(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = self._gripped_by_the_job(rig)
        rig.unit.cmd_AFC_BMCU_STOP(FakeGcmd())
        assert rig.unit._parked_swap_prestaged == {}
        assert (_afc_would_load(rig, lane), _afc_would_load(rig, rig.lane("lane1"))) == (
            True, True)

    def test_after_a_status_frame(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = self._gripped_by_the_job(rig)
        push_status(rig)
        assert afc_hub.state.fget(rig.hub) is False

    def test_after_a_restart(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        self._gripped_by_the_job(rig)
        # A new unit on the same firmware state, its lanes restored ready and not loaded.
        wire = rig.wire
        again = make_unit(monkeypatch, wire=wire)
        lane = again.lane("lane2")
        lane.loaded_to_hub = True
        assert wire.route[1] == ROUTE_LOADED
        assert afc_hub.state.fget(again.hub) is False
        assert _afc_would_load(again, lane) is True

    def test_once_the_finish_loads_it_the_hub_reads_occupied(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = self._gripped_by_the_job(rig)
        rig.extruder.picked = True
        # the finish skips a second engage and marks the lane loaded (set_tool_loaded)
        lane.tool_loaded = True
        rig.unit.lane_tool_loaded(lane)
        assert afc_hub.state.fget(rig.hub) is True
        assert _afc_would_load(rig, rig.lane("lane1")) is False


class TestAfcBMCUParkedSwapAtHead:
    def _run(self, rig: Any, lane: FakeLane) -> bool:
        record = rig.unit._parked_swap_prestaged[rig.unit._channel(lane)]
        result: bool = rig.unit._parked_swap_at_head(lane, rig.extruder, record)
        return result

    def test_at_the_head(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = _prestage(rig, "lane2")
        assert self._run(rig, lane) is True
        assert rig.logger.messages == [
            ("info", "BMCU load: lane2 was already fed to the toolhead by a parked lane swap, "
                     "continuing from there")]

    def test_the_sensor_overrules_the_record(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = _prestage(rig, "lane2", at_entry=True)
        lane.sensor = False
        assert self._run(rig, lane) is False
        assert rig.logger.messages == [
            ("info", "BMCU load: lane2 was fed part of the way by a parked lane swap, feeding "
                     "the rest")]

    def test_a_partial_prestage_that_has_reached_the_sensor(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = _prestage(rig, "lane2", at_entry=False)
        lane.sensor = True
        assert self._run(rig, lane) is True

    @pytest.mark.parametrize("at_entry", [True, False])
    def test_without_a_sensor_the_record_decides(self, monkeypatch: pytest.MonkeyPatch,
                                                 at_entry: bool) -> None:
        rig = make_unit(monkeypatch, connected=False, tool_start=None)
        lane = _prestage(rig, "lane2", at_entry=at_entry)
        lane.sensor = not at_entry  # never read without a sensor
        assert self._run(rig, lane) is at_entry

    def test_a_gripped_lane_whose_sensor_reads_clear_was_taken_out(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = _prestage(rig, "lane2", at_entry=True)
        rig.unit._parked_swap_prestaged[1]["gripped_mm"] = 15.0
        lane.sensor = False
        assert self._run(rig, lane) is False
        assert rig.logger.messages == [
            ("info", "BMCU load: a parked lane swap drew lane2 15mm into the gears, but the "
                     "toolhead sensor reads clear, so it was taken out since: feeding it as "
                     "any load")]

    def test_a_gripped_lane_whose_sensor_reads_filament_is_at_the_head(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = _prestage(rig, "lane2", at_entry=False)
        rig.unit._parked_swap_prestaged[1]["gripped_mm"] = 15.0
        lane.sensor = True
        assert self._run(rig, lane) is True

    def test_without_a_sensor_a_grip_counts_as_at_the_head(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False, tool_start=None)
        lane = _prestage(rig, "lane2", at_entry=False)
        rig.unit._parked_swap_prestaged[1]["gripped_mm"] = 15.0
        assert self._run(rig, lane) is True


# Unit: calibration

LANE2_TEXT = ("lane2 is prestaged and waiting at its head for a parked swap. Finish it with "
              "CHANGE_TOOL_PARKED_FINISH first, or eject it with LANE_UNLOAD LANE=lane2, or "
              "load it again with its own tool change, which feeds it from where it is.")
LANE2_PRESTAGED = "BMCU BMCU_1: calibration refused. " + LANE2_TEXT


class TestAfcBMCUParkedSwapPrestagedText:
    def test_the_advice(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = _prestage(rig, "lane2")
        assert rig.unit._parked_swap_prestaged_text(lane) == LANE2_TEXT


class TestAfcBMCUParkedSwapWaiting:
    def test_a_fed_lane_not_taken_up_waits(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = _prestage(rig, "lane2")
        assert rig.unit._parked_swap_waiting(lane) is True

    def test_no_record(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        assert rig.unit._parked_swap_waiting(rig.lane("lane2")) is False

    def test_an_engaged_lane_does_not_wait(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = _prestage(rig, "lane2")
        rig.unit._parked_swap_prestaged[1]["engaged"] = True
        assert rig.unit._parked_swap_waiting(lane) is False

    def test_a_loaded_lane_does_not_wait(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        lane = _prestage(rig, "lane2")
        lane.tool_loaded = True
        assert rig.unit._parked_swap_waiting(lane) is False


class TestAfcBMCUParkedSwapCalibrationRefusal:
    def test_no_prestage(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        _prestage(rig, "lane2")
        assert rig.unit._parked_swap_calibration_refusal([rig.lane("lane1")]) == ""
        assert rig.unit._parked_swap_calibration_refusal([]) == ""

    def test_names_the_prestaged_lane(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        _prestage(rig, "lane2")
        assert rig.unit._parked_swap_calibration_refusal(
            [rig.lane("lane1"), rig.lane("lane2")]) == LANE2_PRESTAGED
        assert rig.logger.messages == []

    def test_names_every_prestaged_lane(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        _prestage(rig, "lane2")
        _prestage(rig, "lane4")
        assert rig.unit._parked_swap_calibration_refusal(rig.lanes) == (
            LANE2_PRESTAGED + " lane4 is prestaged and waiting at its head for a parked swap. "
            "Finish it with CHANGE_TOOL_PARKED_FINISH first, or eject it with LANE_UNLOAD "
            "LANE=lane4, or load it again with its own tool change, which feeds it from where "
            "it is.")

    def test_an_engaged_or_loaded_lane_is_not_named(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        _prestage(rig, "lane2")
        rig.unit._parked_swap_prestaged[1]["engaged"] = True
        loaded = _prestage(rig, "lane4")
        loaded.tool_loaded = True
        assert rig.unit._parked_swap_calibration_refusal(rig.lanes) == ""


class TestAfcBMCUCalibrationLaneMessage:
    def test_text(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        assert rig.unit.calibration_lane_message() == (
            "BMCU lanes have no hub switch to measure dist_hub against, so lane calibration "
            "runs the BMCU's buffer sensor calibration for the selected lanes instead. Set "
            "dist_hub by hand to the BMCU-to-hub tube length.")


class TestAfcBMCUCalibrateLane:
    def test_refused_on_a_prestaged_lane(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        _prestage(rig, "lane2")
        assert rig.unit.calibrate_lane(rig.lane("lane2"), 5.0) == (False, LANE2_PRESTAGED, 0)
        assert rig.wire.received == []
        assert rig.unit._parked_swap_prestaged[1]["lane"] == "lane2"

    def test_a_prestage_of_another_lane_does_not_refuse(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        _prestage(rig, "lane1")
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 1}]
        assert rig.unit.calibrate_lane(rig.lane("lane2"), 5.0)[0] is True
        assert rig.wire.sent(MSG_CAL_AUTO_START)[0][3] == b"\x02"

    def test_success(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 1}]
        assert rig.unit.calibrate_lane(rig.lane("lane2"), 5.0) == (
            True, "BMCU buffer calibrated for lane2 (channel 2)", 0)
        assert rig.wire.sent(MSG_CAL_AUTO_START)[0][3] == b"\x02"
        assert rig.wire.received[-1][0] == MSG_GET_STATUS
        assert rig.unit._operation_active is False

    def test_success_with_a_failed_refresh(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 1}]
        rig.wire.silent = [MSG_GET_STATUS]
        assert rig.unit.calibrate_lane(rig.lane("lane2"), 5.0)[0] is True

    def test_stopped(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.op_script = [{"state": OP_STATE_FAILED, "reason": 12}]
        assert rig.unit.calibrate_lane(rig.lane("lane2"), 5.0) == (
            False, "BMCU buffer calibration for lane2 stopped: calibration_range", 0)

    def test_refused(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.refuse = {MSG_CAL_AUTO_START: 7}
        assert rig.unit.calibrate_lane(rig.lane("lane2"), 5.0) == (
            False, "BMCU buffer calibration failed for lane2: BMCU BMCU_1: command rejected, "
                   "error 7", 0)

    def test_not_connected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        assert rig.unit.calibrate_lane(rig.lane("lane2"), 5.0) == (False, "BMCU not connected",
                                                                   0)


class TestAfcBMCUCalibrateBowden:
    def test_refused_on_a_prestaged_lane(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        _prestage(rig, "lane2")
        assert rig.unit.calibrate_bowden(rig.lane("lane2"), 10.0, 5.0) == (
            False, LANE2_PRESTAGED, 0)
        assert (rig.wire.received, rig.unit._operation_active) == ([], False)

    def test_not_connected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        assert rig.unit.calibrate_bowden(rig.lane("lane1"), 10.0, 5.0) == (
            False, "BMCU not connected", 0)

    def test_no_hub(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.hub_obj = None
        assert rig.unit.calibrate_bowden(lane, 10.0, 5.0) == (
            False, "Lane has no hub configured", 0)

    def test_no_sensor(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, tool_start=None)
        assert rig.unit.calibrate_bowden(rig.lane("lane1"), 10.0, 5.0) == (
            False, "Bowden calibration needs a toolhead sensor (pin_tool_start)", 0)

    def test_runs_inside_an_operation(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        seen: List[bool] = []

        def inner(*args: Any) -> Any:
            seen.append(rig.unit._operation_active)
            return (True, "ok", 1.0)
        monkeypatch.setattr(rig.unit, "_calibrate_bowden_inner", inner)
        assert rig.unit.calibrate_bowden(rig.lane("lane2"), 10.0, 5.0) == (True, "ok", 1.0)
        assert seen == [True]
        assert rig.unit._operation_active is False


class TestAfcBMCUCalibrateBowdenInner:
    def _run(self, rig: Any, lane: FakeLane) -> Any:
        return rig.unit._calibrate_bowden_inner(connection_of(rig), lane, rig.hub,
                                                rig.unit._channel(lane))

    def test_measures_and_saves_both_lengths(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.sensor_readings = [False, True, True]
        rig.wire.abort_measured_mm = 1012.0
        assert self._run(rig, lane) == (True, "afc_bowden_length calibration: 952.0mm (was "
                                              "900.0mm)", 952.0)
        assert (rig.hub.afc_bowden_length, rig.hub.afc_unload_bowden_length) == (952.0, 1052.0)
        assert [call.args for call in rig.afc.function.ConfigRewrite.call_args_list] == [
            ("AFC_hub BMCU_1_hub", "afc_bowden_length", 952.0,
             "\n afc_bowden_length: New: 952.0 Old: 900.0"),
            ("AFC_hub BMCU_1_hub", "afc_unload_bowden_length", 1052.0,
             "\n afc_unload_bowden_length: 1052.0")]
        assert rig.logger.messages == [
            ("raw", "Calibrating afc_bowden_length for lane1 (up to 5000mm)"),
            ("info", "BMCU calibrate: pulling back 1017mm"),
            ("info", "BMCU calibrate: filament started in the BMCU, taking dist_hub=60mm off "
                     "the measured 1012.0mm")]
        assert rig.wire.sent(MSG_FEED_TO_CONTACT)[0][3] == pack_feed(0, 5000.0, 82, 100000)
        assert rig.wire.runtime_payloads[0] == rig.unit._runtime_payload((0, 1017.0))
        assert rig.extruder.clear_stale_sensor_state.calls == [((lane,), {})] * 2
        assert (lane.loaded_to_hub, lane._load_state) == (True, False)

    def test_staged_lane_keeps_the_measured_length(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.loaded_to_hub = True
        lane.sensor_readings = [False, True, True]
        rig.wire.abort_measured_mm = 912.0
        assert self._run(rig, lane)[2] == 912.0
        assert (lane.loaded_to_hub, rig.unit._unstaged) == (True, {"lane1"})
        assert len(rig.logger.messages) == 2

    def test_zero_dist_hub_keeps_the_measured_length(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.dist_hub = 0.0
        lane.sensor_readings = [False, True, True]
        rig.wire.abort_measured_mm = 912.0
        assert self._run(rig, lane)[2] == 912.0

    def test_measured_shorter_than_dist_hub_floors_at_zero(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.sensor_readings = [False, True, True]
        rig.wire.abort_measured_mm = 40.0
        assert self._run(rig, lane)[2] == 0.0

    def test_sensor_already_triggered(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.sensor = True
        assert self._run(rig, lane) == (False, "Toolhead sensor already triggered, unload "
                                               "first", 0)
        assert rig.wire.received == []

    def test_empty_channel(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        assert self._run(rig, rig.lane("lane4")) == (False, "No filament in BMCU channel 4", 0)

    def test_refused_feed(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.refuse = {MSG_FEED_TO_CONTACT: 7}
        assert self._run(rig, rig.lane("lane1")) == (
            False, "BMCU feed failed: BMCU BMCU_1: command rejected, error 7", 0)

    def test_sensor_never_triggers(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        rig.wire.op_script = [{"state": OP_STATE_FAILED, "reason": 11, "measured_mm": 5000.0}]
        assert self._run(rig, lane) == (
            False, "Toolhead sensor did not trigger after 5000mm (distance_limit). Check "
                   "filament path and sensor wiring.", 5000.0)
        rig.afc.function.ConfigRewrite.assert_not_called()
        assert rig.hub.afc_bowden_length == 900.0

    def test_failed_pull_back_is_logged_and_the_length_kept(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.sensor_readings = [False, True, True]
        rig.wire.abort_measured_mm = 1012.0
        rig.wire.refuse = {MSG_SET_MOTION: 7}
        assert self._run(rig, lane)[0] is True
        assert rig.logger.messages[2] == ("error", "BMCU calibrate: pull-back failed: BMCU "
                                                   "BMCU_1: command rejected, error 7")


# Unit: status and commands

class TestAfcBMCUGetStatus:
    def test_connected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, lanes=(("lane1", 1), ("lane3", 3)))
        rig.wire.route[0] = ROUTE_LOADED
        rig.wire.motion[0] = MOTION_ON_USE
        rig.wire.buffer_pct[0] = 63
        rig.wire.cal_mask = 0b0001
        rig.wire.error_flags = 0x20
        connection_of(rig).refresh()
        status = rig.unit.get_status()
        assert (status["lanes"], status["hubs"], status["extruders"], status["buffers"]) == (
            ["lane1", "lane3"], ["BMCU_1_hub"], ["extruder"], [])
        assert (status["bmcu_connected"], status["bmcu_firmware"], status["bmcu_uid"],
                status["bmcu_session"], status["bmcu_error_flags"]) == (
            True, "1.0.4", UID.hex().upper(), SESSION, 0x20)
        assert status["bmcu_channels"][0] == {"index": 0, "lane": "lane1", "present": True,
                                              "route": "LOADED", "motion": "on_use",
                                              "buffer_pct": 63, "calibrated": True}
        assert status["bmcu_channels"][1] == {"index": 1, "lane": None, "present": True,
                                              "route": "EMPTY", "motion": "idle",
                                              "buffer_pct": 50, "calibrated": False}
        assert status["bmcu_channels"][2]["lane"] == "lane3"

    def test_dropped_link_reports_the_last_state(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        connection_of(rig).disconnect()
        status = rig.unit.get_status()
        assert (status["bmcu_connected"], status["bmcu_firmware"]) == (False, "1.0.4")
        assert status["bmcu_channels"][0]["present"] is True

    def test_never_connected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        status = rig.unit.get_status()
        assert (status["bmcu_connected"], status["bmcu_firmware"], status["bmcu_uid"],
                status["bmcu_session"], status["bmcu_error_flags"]) == (False, "", "", 0, 0)
        assert status["bmcu_channels"] == [
            {"index": ch, "lane": f"lane{ch + 1}", "present": False, "route": "EMPTY",
             "motion": "idle", "buffer_pct": 0, "calibrated": False} for ch in range(4)]


class TestAfcBMCUCmdAFCBMCUSTATUS:
    def test_reports_each_channel(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, lanes=(("lane1", 1),))
        rig.wire.cal_mask = 0b0011
        gcmd = FakeGcmd()
        rig.unit.cmd_AFC_BMCU_STATUS(gcmd)
        lines = [f"BMCU BMCU_1: firmware 1.0.4, session {SESSION}, error flags 0x0000",
                 "Channel 1 (lane1): present=True route=EMPTY motion=idle buffer=50% "
                 "calibrated=True",
                 "Channel 2 (-): present=True route=EMPTY motion=idle buffer=50% "
                 "calibrated=True",
                 "Channel 3 (-): present=False route=EMPTY motion=idle buffer=50% "
                 "calibrated=False",
                 "Channel 4 (-): present=False route=EMPTY motion=idle buffer=50% "
                 "calibrated=False"]
        assert gcmd.responses == ["\n".join(lines)]

    def test_not_connected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        gcmd = FakeGcmd()
        rig.unit.cmd_AFC_BMCU_STATUS(gcmd)
        assert gcmd.responses == ["BMCU BMCU_1 not connected (/dev/ttyACM0)"]

    def test_refresh_failure(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.silent = [MSG_GET_STATUS]
        gcmd = FakeGcmd()
        rig.unit.cmd_AFC_BMCU_STATUS(gcmd)
        assert gcmd.responses == ["BMCU BMCU_1: status refresh failed: BMCU BMCU_1: no reply "
                                  "to command 0x03 (id 5) within 1.0s"]


class TestAfcBMCUCmdAFCBMCUCALIBRATEBUFFER:
    def test_one_lane(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 1}]
        gcmd = FakeGcmd(LANE="lane3")
        rig.unit.cmd_AFC_BMCU_CALIBRATE_BUFFER(gcmd)
        assert gcmd.responses == ["BMCU buffer calibrated for lane3 (channel 3)"]
        assert rig.wire.sent(MSG_CAL_AUTO_START)[0][3] == b"\x04"

    def test_unknown_lane(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        gcmd = FakeGcmd(LANE="lane9")
        rig.unit.cmd_AFC_BMCU_CALIBRATE_BUFFER(gcmd)
        assert gcmd.responses == ["Lane lane9 is not on unit BMCU_1"]
        assert rig.wire.received == []

    def test_every_lane(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, lanes=(("a", 1), ("b", 3)))
        rig.wire.op_script = [{"state": OP_STATE_DONE, "reason": 1}]
        gcmd = FakeGcmd()
        rig.unit.cmd_AFC_BMCU_CALIBRATE_BUFFER(gcmd)
        assert gcmd.responses == ["BMCU buffer calibrated for channels 0x5"]
        assert rig.wire.sent(MSG_CAL_AUTO_START)[0][3] == b"\x05"
        assert rig.unit._operation_active is False

    def test_every_lane_stopped(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.op_script = [{"state": OP_STATE_FAILED, "reason": 4}]
        gcmd = FakeGcmd()
        rig.unit.cmd_AFC_BMCU_CALIBRATE_BUFFER(gcmd)
        assert gcmd.responses == ["BMCU buffer calibration stopped: encoder_io"]

    def test_every_lane_refused(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.refuse = {MSG_CAL_AUTO_START: 7}
        gcmd = FakeGcmd()
        rig.unit.cmd_AFC_BMCU_CALIBRATE_BUFFER(gcmd)
        assert gcmd.responses == ["BMCU buffer calibration failed: BMCU BMCU_1: command "
                                  "rejected, error 7"]

    def test_no_lanes(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, lanes=())
        gcmd = FakeGcmd()
        rig.unit.cmd_AFC_BMCU_CALIBRATE_BUFFER(gcmd)
        assert gcmd.responses == ["No lanes on unit BMCU_1"]

    def test_all_channels_refused_while_a_lane_is_prestaged(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        _prestage(rig, "lane2")
        gcmd = FakeGcmd()
        rig.unit.cmd_AFC_BMCU_CALIBRATE_BUFFER(gcmd)
        assert gcmd.responses == [LANE2_PRESTAGED]
        assert rig.wire.received == []

    def test_one_lane_refused_while_it_is_prestaged(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        _prestage(rig, "lane2")
        gcmd = FakeGcmd(LANE="lane2")
        rig.unit.cmd_AFC_BMCU_CALIBRATE_BUFFER(gcmd)
        assert gcmd.responses == [LANE2_PRESTAGED]
        assert rig.wire.received == []

    def test_not_connected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        gcmd = FakeGcmd()
        rig.unit.cmd_AFC_BMCU_CALIBRATE_BUFFER(gcmd)
        assert gcmd.responses == ["BMCU BMCU_1 not connected"]


class TestAfcBMCUCmdAFCBMCUSTOP:
    def test_stops_and_clears(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        gcmd = FakeGcmd()
        rig.unit.cmd_AFC_BMCU_STOP(gcmd)
        assert [item[0] for item in rig.wire.received] == [MSG_STOP_ALL, MSG_RESET_ERROR]
        assert gcmd.responses == ["BMCU BMCU_1: stopped, errors cleared"]

    def test_stop_only(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        gcmd = FakeGcmd(RESET=0)
        rig.unit.cmd_AFC_BMCU_STOP(gcmd)
        assert [item[0] for item in rig.wire.received] == [MSG_STOP_ALL]
        assert gcmd.responses == ["BMCU BMCU_1: stopped"]

    def test_refused(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.wire.refuse = {MSG_STOP_ALL: 7}
        gcmd = FakeGcmd()
        rig.unit.cmd_AFC_BMCU_STOP(gcmd)
        assert gcmd.responses == ["BMCU BMCU_1: stop failed: BMCU BMCU_1: command rejected, "
                                  "error 7"]

    def test_not_connected(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        gcmd = FakeGcmd()
        rig.unit.cmd_AFC_BMCU_STOP(gcmd)
        assert gcmd.responses == ["BMCU BMCU_1 not connected"]

    def test_forgets_what_a_parked_swap_fed(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit._parked_swap_prestaged[1] = {"lane": "lane2", "extruder": "extruder",
                                              "at_entry": True, "distance_mm": 955.0,
                                              "buffer_pct": 50, "engaged": True,
                                              "gripped_mm": 12.0}
        rig.unit.cmd_AFC_BMCU_STOP(FakeGcmd())
        assert rig.unit._parked_swap_prestaged == {}
        assert rig.unit.parked_swap_engage(rig.lane("lane2"), rig.extruder) == (
            False, "lane2 was not fed to the toolhead by a parked swap")

    def test_nothing_held_flags_nothing(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        rig.unit.cmd_AFC_BMCU_STOP(FakeGcmd())
        assert rig.unit._parked_swap_aborted == set()

    def test_a_parked_swap_is_told_to_stop(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane2")
        lane.tool_loaded = True
        lane.loaded_to_hub = True
        assert rig.unit.parked_swap_pre_tip(lane, rig.extruder) == (True, "")
        rig.unit.cmd_AFC_BMCU_STOP(FakeGcmd())
        assert rig.unit._parked_swap_aborted == {1}
        stop = StopScript()
        assert rig.unit.parked_swap_pull_back(lane, rig.extruder, stop) == (
            False, "stopped by AFC_BMCU_STOP")
        assert stop.calls == 0
        assert rig.wire.sent(MSG_MARK_UNLOADED) == []
        assert (rig.unit._operation_active, rig.unit._parked_swap_held,
                rig.unit._parked_swap_aborted, rig.unit._parked_swap_stop_cause) == (
            False, set(), set(), {})
