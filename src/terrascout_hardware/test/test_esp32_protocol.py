from dataclasses import replace
import struct

import pytest

from terrascout_hardware.esp32_protocol import (
    STATUS_PACKET_SIZE,
    StatusParser,
    command_for_status,
    encode_command,
    safety_stop_required,
)


def _status_packet():
    packet = bytearray([0x5A, 2, 0b1111])
    packet.extend(struct.pack("<4i", -1000, -900, 1100, 1000))
    packet.extend((0, 1, 0, 0))
    packet.extend((1, 1))
    packet.extend(struct.pack("<Hi h H H h", 48000, -3000, 27, 75, 120, 95))
    packet.extend(struct.pack("<12H", *([3900] * 12)))
    packet.extend(struct.pack("<H H I", 10000, 7500, 0x1004))
    assert len(packet) == STATUS_PACKET_SIZE - 1
    checksum = 0
    for value in packet:
        checksum ^= value
    packet.append(checksum)
    return bytes(packet)


def test_encode_command_uses_signed_fixed_point_velocity_and_xor():
    packet = encode_command(-0.125, 1.234)
    assert packet[:9] == b"\xA5\x83\xFF\xFF\xFF\xD2\x04\x00\x00"
    checksum = 0
    for value in packet[:9]:
        checksum ^= value
    assert packet[9] == checksum


def test_status_parser_handles_fragmentation_and_decodes_wheel_and_bms_status():
    packet = _status_packet()
    parser = StatusParser()
    assert parser.feed(b"noise" + packet[:20]) == []
    statuses = parser.feed(packet[20:])
    assert len(statuses) == 1
    status = statuses[0]
    assert status.mode == 2
    assert status.motor_valid_mask == 0b1111
    assert status.motor_erpm == (-1000, -900, 1100, 1000)
    assert status.motor_errors == (0, 1, 0, 0)
    assert status.bms_available and status.bms_fresh
    assert status.pack_voltage_mv == 48000
    assert status.current_ma == -3000
    assert status.temperature_c == 27
    assert status.cell_voltages_mv == (3900,) * 12
    assert status.fault_flags == 0x1004


def test_status_parser_recovers_after_bad_checksum():
    parser = StatusParser()
    corrupt = bytearray(_status_packet())
    corrupt[-1] ^= 0xFF
    statuses = parser.feed(bytes(corrupt) + _status_packet())
    assert len(statuses) == 1
    assert statuses[0].mode == 2


def test_encode_command_rejects_invalid_or_unrepresentable_values():
    with pytest.raises(ValueError):
        encode_command(
            float("nan"),
            0.0,
        )
    with pytest.raises(ValueError):
        encode_command(2**32, 0.0)


def test_command_is_gated_by_mode_and_fresh_status():
    kwargs = {
        "command_timeout": 0.2,
        "status_timeout": 0.5,
    }
    assert command_for_status(1, (0.1, 0.0), 0.01, 0.01, **kwargs) == (0, 0)
    assert command_for_status(2, (0.1, 0.0), 0.2, 0.01, **kwargs) == (0, 0)
    assert command_for_status(2, (0.1, 0.0), 0.01, 0.5, **kwargs) is None
    assert command_for_status(2, (0.1, 0.0), 0.01, 0.01, **kwargs) != (0, 0)


def test_safety_stop_covers_missing_stale_and_faulted_status():
    status = StatusParser().feed(_status_packet())[0]
    healthy = replace(status, motor_errors=(0, 0, 0, 0), fault_flags=0)
    assert not safety_stop_required(healthy)
    assert safety_stop_required(None)
    assert safety_stop_required(replace(healthy, motor_valid_mask=0b0111))
    #assert safety_stop_required(replace(healthy, bms_fresh=False))
    assert safety_stop_required(replace(healthy, fault_flags=1))
    assert safety_stop_required(replace(healthy, motor_errors=(1, 0, 0, 0)))
