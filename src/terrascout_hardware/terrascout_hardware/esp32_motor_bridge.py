#!/usr/bin/env python3

import math
import time

import rclpy
import serial
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import Bool

from fleet_common import signals
from fleet_common.params import declare
from terrascout_hardware.esp32_protocol import (
    StatusParser,
    command_for_status,
    encode_command,
    safety_stop_required,
)

MODE_NAMES = ("DISABLED", "MANUAL", "AUTONOMOUS")
WHEEL_NAMES = (
    "front_left_wheel_joint",
    "rear_left_wheel_joint",
    "front_right_wheel_joint",
    "rear_right_wheel_joint",
)


class Esp32MotorBridge(Node):
    def __init__(self):
        super().__init__("esp32_motor_bridge")
        self._serial_port = declare(
            self, "serial_port", Parameter.Type.STRING, "ESP32 serial device"
        )
        self._command_topic = declare(
            self, "cmd_vel_topic", Parameter.Type.STRING, "Input stamped velocity topic"
        )
        self._serial_transport = declare(
            self,
            "serial_transport",
            Parameter.Type.STRING,
            "Serial transport: native_usb or uart",
            constraints="one of native_usb or uart",
            default="native_usb",
        )
        if self._serial_transport not in ("native_usb", "uart"):
            raise ValueError(
                "configure ESP32 bridge failed: serial transport must be native_usb or uart"
            )
        self._baud_rate = declare(
            self,
            "baud_rate",
            Parameter.Type.INTEGER,
            "ESP32 serial baud rate",
            1,
            3000000,
        )
        self._command_timeout = declare(
            self,
            "command_timeout",
            Parameter.Type.DOUBLE,
            "Maximum age of a velocity command, in seconds",
            0.001,
            60.0,
        )
        self._status_timeout = declare(
            self,
            "status_timeout",
            Parameter.Type.DOUBLE,
            "Maximum age of ESP32 status, in seconds",
            0.001,
            60.0,
        )
        self._publish_period = declare(
            self,
            "publish_period",
            Parameter.Type.DOUBLE,
            "Interval between status publications and motor commands, in seconds",
            0.001,
            60.0,
        )
        self._gear_ratio = declare(
            self,
            "gear_ratio",
            Parameter.Type.INTEGER,
            "Motor-to-wheel reduction ratio",
            1,
            1000,
        )
        self._pole_pairs = declare(
            self,
            "pole_pairs",
            Parameter.Type.INTEGER,
            "Motor electrical pole-pair count",
            1,
            1000,
        )
        if not self._serial_port or not self._command_topic:
            raise ValueError("configure ESP32 bridge failed: serial port and cmd_vel topic are required")
        if self._baud_rate <= 0 or self._command_timeout <= 0 or self._status_timeout <= 0:
            raise ValueError("configure ESP32 bridge failed: baud rate and timeouts must be positive")
        if self._publish_period <= 0:
            raise ValueError("configure ESP32 bridge failed: publish period must be positive")
        self._parser = StatusParser()
        self._serial = None
        self._last_connect_attempt = 0.0
        self._last_status = None
        self._last_status_time = None
        self._last_command = (0.0, 0.0)
        self._last_command_time = None
        self._last_bad_command_log = 0.0

        self._wheel_pub = self.create_publisher(JointState, "wheel_status", 10)
        self._battery_pub = self.create_publisher(BatteryState, "battery_state", 10)
        self._diagnostics_pub = self.create_publisher(DiagnosticArray, "motor_status", 10)
        self._safety_stop_pub = self.create_publisher(Bool, "safety_stop", 10)
        self.create_subscription(TwistStamped, self._command_topic, self._on_command, 10)
        self.create_timer(self._publish_period, self._tick)
        transport = (
            "native USB Serial/JTAG"
            if self._serial_transport == "native_usb"
            else f"UART at {self._baud_rate} baud, 8E1"
        )
        self.get_logger().info(
            f"ESP32 motor bridge: {self._command_topic} -> {self._serial_port} over {transport}"
        )

    def _on_command(self, message):
        twist = message.twist
        if not math.isfinite(twist.linear.x) or not math.isfinite(twist.angular.z):
            now = time.monotonic()
            if now - self._last_bad_command_log >= 1.0:
                self.get_logger().warning("Ignoring non-finite /cmd_vel; zero command will be sent")
                self._last_bad_command_log = now
            self._last_command = (0.0, 0.0)
            self._last_command_time = now
            return
        self._last_command = (twist.linear.x, twist.angular.z)
        self._last_command_time = time.monotonic()

    def _connect(self):
        now = time.monotonic()
        if self._serial is not None or now - self._last_connect_attempt < 1.0:
            return
        self._last_connect_attempt = now
        try:
            self._serial = serial.Serial(
                self._serial_port,
                baudrate=self._baud_rate,
                bytesize=serial.EIGHTBITS,
                parity=(
                    serial.PARITY_NONE
                    if self._serial_transport == "native_usb"
                    else serial.PARITY_EVEN
                ),
                stopbits=serial.STOPBITS_ONE,
                timeout=0,
                write_timeout=0.1,
            )
            self._parser = StatusParser()
            self._last_status = None
            self._last_status_time = None
            self.get_logger().info(f"Connected to ESP32 motor controller on {self._serial_port}")
        except serial.SerialException as exc:
            self.get_logger().warning(f"Open ESP32 serial port failed: {exc}")

    def _disconnect(self, error):
        if self._serial is not None:
            try:
                self._serial.close()
            finally:
                self._serial = None
        self.get_logger().error(f"ESP32 serial communication failed: {error}")

    def _tick(self):
        self._connect()
        if self._serial is not None:
            try:
                data = self._serial.read(256)
                for status in self._parser.feed(data):
                    self._last_status = status
                    self._last_status_time = time.monotonic()
                self._send_command()
            except serial.SerialException as exc:
                self._disconnect(exc)
        self._publish_status()

    def _send_command(self):
        now = time.monotonic()
        command_age = (
            now - self._last_command_time if self._last_command_time is not None else None
        )
        status_age = (
            now - self._last_status_time if self._last_status_time is not None else None
        )
        try:
            command = command_for_status(
                self._last_status.mode if self._last_status is not None else 0,
                self._last_command if self._last_command_time is not None else None,
                command_age,
                status_age,
                command_timeout=self._command_timeout,
                status_timeout=self._status_timeout,
            )
            if command is None:
                return
            packet = encode_command(*command)
        except ValueError as exc:
            self.get_logger().error(f"Encode /cmd_vel for ESP32 failed: {exc}")
            packet = encode_command(0.0, 0.0)
        if self._serial.write(packet) != len(packet):
            raise serial.SerialException("short write while sending motor command")

    def _publish_status(self):
        now = time.monotonic()
        status_is_fresh = (
            self._last_status is not None
            and self._last_status_time is not None
            and now - self._last_status_time < self._status_timeout
        )
        status = self._last_status if status_is_fresh else None
        stamp = self.get_clock().now().to_msg()
        self._safety_stop_pub.publish(Bool(data=safety_stop_required(status)))

        wheel_msg = JointState()
        wheel_msg.header.stamp = stamp
        wheel_msg.name = list(WHEEL_NAMES)
        wheel_msg.velocity = []
        for index in range(4):
            if status is None or not status.motor_valid_mask & (1 << index):
                wheel_msg.velocity.append(0.0)
                continue
            motor_direction = -1.0 if index < 2 else 1.0
            wheel_msg.velocity.append(
                motor_direction
                * status.motor_erpm[index]
                * (2.0 * math.pi / (60.0 * self._gear_ratio * self._pole_pairs))
            )
        self._wheel_pub.publish(wheel_msg)

        battery_msg = BatteryState()
        battery_msg.header.stamp = stamp
        if status is not None and status.bms_available:
            battery_msg.voltage = status.pack_voltage_mv / 1000.0
            battery_msg.current = status.current_ma / 1000.0
            battery_msg.temperature = float(status.temperature_c)
            battery_msg.percentage = status.charge_pct / 100.0
            battery_msg.capacity = status.remaining_capacity_mah / 1000.0
            battery_msg.design_capacity = status.design_capacity_mah / 1000.0
            battery_msg.cell_voltage = [mv / 1000.0 for mv in status.cell_voltages_mv]
            battery_msg.present = status.bms_fresh
            if status.current_ma > 0:
                battery_msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_CHARGING
            elif status.current_ma < 0:
                battery_msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
            else:
                battery_msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING
            battery_msg.power_supply_health = (
                BatteryState.POWER_SUPPLY_HEALTH_UNSPEC_FAILURE
                if status.fault_flags
                else BatteryState.POWER_SUPPLY_HEALTH_GOOD
                if status.bms_fresh
                else BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
            )
            battery_msg.location = "ESP32 Tattu BMS"
        else:
            battery_msg.present = False
            battery_msg.percentage = -1.0
            battery_msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
        self._battery_pub.publish(battery_msg)

        array = DiagnosticArray()
        array.header.stamp = stamp
        mode = MODE_NAMES[status.mode] if status is not None else "UNKNOWN"
        array.status.append(
            self._diagnostic(
                "esp32_drive",
                DiagnosticStatus.OK if status is not None else DiagnosticStatus.WARN,
                mode if status is not None else "ESP32 status is missing or stale",
                [("mode", mode)],
            )
        )
        for index, name in enumerate(WHEEL_NAMES):
            fresh = status is not None and bool(status.motor_valid_mask & (1 << index))
            error = status.motor_errors[index] if status is not None else 0
            level = (
                DiagnosticStatus.ERROR
                if fresh and error
                else DiagnosticStatus.OK
                if fresh
                else DiagnosticStatus.WARN
            )
            message = f"motor fault {error}" if fresh and error else "fresh" if fresh else "feedback stale"
            erpm = status.motor_erpm[index] if status is not None else 0
            array.status.append(
                self._diagnostic(
                    name,
                    level,
                    message,
                    [("motor_erpm", erpm), ("fault_code", error), ("fresh", fresh)],
                )
            )

        bms_fresh = status is not None and status.bms_available and status.bms_fresh
        bms_faults = status.fault_flags if status is not None else 0
        bms_values = [
            ("fresh", bms_fresh),
            ("fault_flags", f"0x{bms_faults:08X}"),
        ]
        if status is not None and status.bms_available:
            bms_values.extend(
                [
                    ("health_pct", status.health_pct),
                    ("cycle_count", status.cycle_count),
                    ("design_capacity_mah", status.design_capacity_mah),
                    ("remaining_capacity_mah", status.remaining_capacity_mah),
                ]
            )
        bms_level = (
            DiagnosticStatus.ERROR
            if bms_fresh and bms_faults
            else DiagnosticStatus.OK
            if bms_fresh
            else DiagnosticStatus.WARN
        )
        array.status.append(
            self._diagnostic(
                "bms",
                bms_level,
                (
                    f"fault flags 0x{bms_faults:08X}"
                    if bms_fresh and bms_faults
                    else "fresh" if bms_fresh else "BMS data unavailable or stale"
                ),
                bms_values,
            )
        )
        self._diagnostics_pub.publish(array)

    @staticmethod
    def _diagnostic(name, level, message, values):
        status = DiagnosticStatus()
        status.name = name
        status.level = level
        status.message = message
        status.values = [
            KeyValue(key=key, value=str(value)) for key, value in values
        ]
        return status

    def destroy_node(self):
        if self._serial is not None:
            self._serial.close()
        super().destroy_node()


def main(args=None):
    signals.init(args=args)
    node = Esp32MotorBridge()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
