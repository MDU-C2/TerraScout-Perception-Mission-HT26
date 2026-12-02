import math
import struct
from dataclasses import dataclass

COMMAND_PACKET_SIZE = 10
STATUS_PACKET_SIZE = 72
COMMAND_START = 0xA5
STATUS_START = 0x5A


@dataclass(frozen=True)
class Esp32Status:
    mode: int
    motor_valid_mask: int
    motor_erpm: tuple[int, int, int, int]
    motor_errors: tuple[int, int, int, int]
    bms_available: bool
    bms_fresh: bool
    pack_voltage_mv: int
    current_ma: int
    temperature_c: int
    charge_pct: int
    cycle_count: int
    health_pct: int
    cell_voltages_mv: tuple[int, ...]
    design_capacity_mah: int
    remaining_capacity_mah: int
    fault_flags: int


def _xor_checksum(packet: bytes | bytearray) -> int:
    result = 0
    for value in packet:
        result ^= value
    return result


def encode_command(linear_x: float, angular_z: float) -> bytes:
    if not math.isfinite(linear_x) or not math.isfinite(angular_z):
        raise ValueError("velocity command must be finite")
    linear_scaled = linear_x * 1000.0
    angular_scaled = angular_z * 1000.0
    if not math.isfinite(linear_scaled) or not math.isfinite(angular_scaled):
        raise ValueError("velocity command is outside signed 32-bit wire range")
    linear_mm_s = round(linear_scaled)
    angular_mrad_s = round(angular_scaled)
    if not -(2**31) <= linear_mm_s < 2**31 or not -(2**31) <= angular_mrad_s < 2**31:
        raise ValueError("velocity command is outside signed 32-bit wire range")
    packet = bytearray(struct.pack("<Bii", COMMAND_START, linear_mm_s, angular_mrad_s))
    packet.append(_xor_checksum(packet))
    return bytes(packet)


def decode_status_packet(packet: bytes) -> Esp32Status:
    if len(packet) != STATUS_PACKET_SIZE or packet[0] != STATUS_START:
        raise ValueError("invalid ESP32 status packet length or header")
    if _xor_checksum(packet[:-1]) != packet[-1]:
        raise ValueError("ESP32 status packet checksum mismatch")

    offset = 1
    mode, motor_valid_mask = struct.unpack_from("<BB", packet, offset)
    offset += 2
    motor_erpm = struct.unpack_from("<4i", packet, offset)
    offset += 16
    motor_errors = tuple(packet[offset : offset + 4])
    offset += 4
    bms_available, bms_fresh = packet[offset : offset + 2]
    offset += 2
    if mode not in (0, 1, 2) or bms_available not in (0, 1) or bms_fresh not in (0, 1):
        raise ValueError("invalid ESP32 status field")
    if bms_fresh and not bms_available:
        raise ValueError("ESP32 reports fresh BMS data without an available sample")

    pack_voltage_mv = struct.unpack_from("<H", packet, offset)[0]
    offset += 2
    current_ma = struct.unpack_from("<i", packet, offset)[0]
    offset += 4
    temperature_c = struct.unpack_from("<h", packet, offset)[0]
    offset += 2
    charge_pct, cycle_count, health_pct = struct.unpack_from("<H H h", packet, offset)
    offset += 6
    cell_voltages_mv = struct.unpack_from("<12H", packet, offset)
    offset += 24
    design_capacity_mah, remaining_capacity_mah, fault_flags = struct.unpack_from(
        "<H H I", packet, offset
    )

    return Esp32Status(
        mode=mode,
        motor_valid_mask=motor_valid_mask,
        motor_erpm=motor_erpm,
        motor_errors=motor_errors,
        bms_available=bool(bms_available),
        bms_fresh=bool(bms_fresh),
        pack_voltage_mv=pack_voltage_mv,
        current_ma=current_ma,
        temperature_c=temperature_c,
        charge_pct=charge_pct,
        cycle_count=cycle_count,
        health_pct=health_pct,
        cell_voltages_mv=cell_voltages_mv,
        design_capacity_mah=design_capacity_mah,
        remaining_capacity_mah=remaining_capacity_mah,
        fault_flags=fault_flags,
    )


class StatusParser:
    def __init__(self):
        self._buffer = bytearray()

    def feed(self, data: bytes) -> list[Esp32Status]:
        self._buffer.extend(data)
        statuses = []
        while True:
            try:
                start = self._buffer.index(STATUS_START)
            except ValueError:
                self._buffer.clear()
                break
            if start:
                del self._buffer[:start]
            if len(self._buffer) < STATUS_PACKET_SIZE:
                break
            packet = bytes(self._buffer[:STATUS_PACKET_SIZE])
            try:
                status = decode_status_packet(packet)
            except ValueError:
                del self._buffer[0]
                continue
            del self._buffer[:STATUS_PACKET_SIZE]
            statuses.append(status)
        return statuses


def command_for_status(
    mode: int,
    command: tuple[float, float] | None,
    command_age: float | None,
    status_age: float | None,
    *,
    command_timeout: float,
    status_timeout: float,
) -> tuple[float, float] | None:
    if (
        status_age is None
        or not math.isfinite(status_age)
        or status_age < 0
        or status_age >= status_timeout
    ):
        return None
    if (
        mode != 2
        or command is None
        or command_age is None
        or not math.isfinite(command_age)
        or command_age < 0
        or command_age >= command_timeout
    ):
        return 0, 0
    return command


def safety_stop_required(status: Esp32Status | None) -> bool:
    return (
        status is None
        or status.motor_valid_mask & 0x0F != 0x0F
        or any(status.motor_errors)
        # or not status.bms_available
        # or not status.bms_fresh
        or status.fault_flags != 0
    )
