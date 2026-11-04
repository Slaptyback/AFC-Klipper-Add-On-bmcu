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
    ROUTE_LOADED, ROUTE_UNCERTAIN, BMCUConnection, BMCUError, BMCUTimeoutError, StreamDecoder,
    afcBMCU, cobs_decode, cobs_encode, crc32, decode_packet, encode_packet, load_config_prefix,
    pack_feed, pack_runtime_sync, pack_slot, parse_ack, parse_calibration, parse_error,
    parse_hello, parse_op_result, parse_rgb, parse_slot, parse_snapshot, parse_status,
)
from extras.AFC_lane import AFCLaneState
from tests.bmcu_helpers import (
    SESSION, UID, BmcuWire, FakeBuffer, FakeGcmd, FakeLane, FakeSerialModule, Recorder,
    ack_payload, calibration_payload, connection_of, default_runtime_payload, error_payload,
    hello_payload, install_serial, make_connection, make_unit, op_result_payload, push_status,
    snapshot_payload, status_payload,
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
        assert lane.loaded_to_hub is False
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
                   "loading.\nTo resolve, manually retract filament from the toolhead or run "
                   "AFC_RESET for lane1." + tail)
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
            False, False, "tool_unloaded")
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
        assert lane.loaded_to_hub is False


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


# Unit: calibration

class TestAfcBMCUCalibrationLaneMessage:
    def test_text(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch, connected=False)
        assert rig.unit.calibration_lane_message() == (
            "BMCU lanes have no hub switch to measure dist_hub against, so lane calibration "
            "runs the BMCU's buffer sensor calibration for the selected lanes instead. Set "
            "dist_hub by hand to the BMCU-to-hub tube length.")


class TestAfcBMCUCalibrateLane:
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
        assert (lane.loaded_to_hub, lane._load_state) == (False, False)

    def test_staged_lane_keeps_the_measured_length(self, monkeypatch: pytest.MonkeyPatch) -> None:
        rig = make_unit(monkeypatch)
        lane = rig.lane("lane1")
        lane.loaded_to_hub = True
        lane.sensor_readings = [False, True, True]
        rig.wire.abort_measured_mm = 912.0
        assert self._run(rig, lane)[2] == 912.0
        assert lane.loaded_to_hub is False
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
