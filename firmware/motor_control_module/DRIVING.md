# Driving and fault handling

## Receiver-only test

Keep motor power disconnected. Build/upload this separate application, then
open the interactive serial monitor (no shell pipes):

```sh
~/.platformio/penv/bin/pio run -e rc-monitor -t upload
~/.platformio/penv/bin/pio device monitor -b 115200
```

It prints throttle, steering, requested mode, neutral status and radio faults
twice per second, including when frames stop. It never initializes CAN or sends
motor commands. Uploading replaces the driving application; restore it with
`pio run -e esp32-c6-devkitm-1 -t upload` before driving. Exit with Control+C.
Neutral uses the current configured midpoint/deadband; this test does not
automatically calibrate or change them.
The current neutral band is 992 ±60 counts (932 through 1052 inclusive)
on both throttle and steering. This band also produces zero manual input.

The RadioMaster uses CH3 (index 2) for throttle and CH1 (index 0) for steering.
Motor CAN runs at 1 Mbit/s on the configured CAN TX/RX GPIOs. Motor IDs are
1/3 left, 2/4 right. Speed requests are limited to 5,000 ERPM (about 0.485 m/s with the configured
21 pole pairs, 9:1 gearing and 0.175 m wheel radius).

## Enabling motion

1. All four motors must report extended status frames 0x2901..0x2904, DLC 8,
   without a nonzero fault byte (byte 7). Missing/stale feedback inhibits driving;
   the configured feedback timeout is 500 ms. Verify motor status publishing.
2. Select disabled and centre throttle and steering. Then select manual.
3. After signal loss, a motor fault, bus-off, or command failure, repeat the
   disable/neutral step. Motion does not re-enable simply because signal returns.
4. To resume autonomous driving after manual takeover: disable, centre sticks,
   then select autonomous. Fresh NUC commands are required (200 ms timeout).

Motor commands are nonblocking. A driver-enqueued frame is not proof that a
motor received or executed it. CAN slots are retained until their exact TX-done
callback; if a driver fails to complete a frame, that slot stays unavailable
rather than being overwritten. Verify bus-off behavior on the actual ESP-IDF.
Controller command watchdogs and independent emergency stopping remain required;
zero ERPM is not torque disable. The control loop runs every 50 ms.

The full-duplex NUC link is 115200 baud, 8 data bits, even parity, one stop bit
(8E1), UART0 GPIO17 TX / GPIO18 RX. Cross TX/RX between the ESP32 and host.
Logging is configured for the native USB Serial/JTAG port, so it does not share
UART0 with the NUC. Use the ESP32 native USB port for the serial monitor.

The host sends fixed 10-byte commands: `0xA5`, signed little-endian linear
velocity in mm/s, signed angular velocity in mrad/s, then XOR of the first nine
bytes. The ESP32 performs differential-drive conversion using its configured
wheel separation, radius, gear ratio and pole-pair count, and applies the motor
ERPM limit while preserving the left/right ratio. ESP32 telemetry is sent
every 100 ms as a fixed 72-byte packet beginning with `0x5A`: active drive mode,
four-motor feedback-valid mask, four signed ERPM readings, four motor fault
bytes, BMS availability/freshness, battery measurements and fault flags, then
XOR of all preceding bytes. Multi-byte telemetry values are little-endian.
The firmware ERPM convention remains physical motor direction: forward is
negative on the left and positive on the right.

## ROS host bridge

Run the bridge with its configuration on the computer connected to UART0:

```sh
ros2 run terrascout_hardware esp32_motor_bridge --ros-args \
  -p serial_port:=/dev/ttyUSB0 \
  -p cmd_vel_topic:=cmd_vel \
  -p baud_rate:=115200 \
  -p command_timeout:=0.2 \
  -p status_timeout:=0.5 \
  -p publish_period:=0.05 \
  -p gear_ratio:=9 \
  -p pole_pairs:=21
```

The node accepts `geometry_msgs/msg/TwistStamped` on relative topic `cmd_vel`
and sends linear velocity in mm/s and angular velocity in mrad/s. Differential
drive conversion, drivetrain ratios and the 5,000 ERPM limit are applied on the
ESP32. The bridge's `gear_ratio` and `pole_pairs` parameters are used only to
convert motor feedback into wheel velocities for status publication. Override
`cmd_vel_topic` or remap the topic as needed.
The physical TerraScout launch starts this node using the
`motor_controller_serial_port` entry in the site configuration.

Commands are forwarded only while recent ESP32 status reports AUTONOMOUS.
Otherwise the node sends a zero velocity command; missing/stale host commands
also become zero. The bridge asserts `platform/safety_stop` if ESP32 status or
any motor feedback is missing/stale, or fresh fault-free BMS data is unavailable.
If ESP32 status disappears, the node stops transmitting and the firmware's
200 ms autonomous-command watchdog disables drive. The firmware still requires
the SBUS disable/neutral/rearm sequence and remains authoritative for mode,
motor feedback, BMS and CAN fault interlocks.

The node publishes four wheel velocities on `wheel_status`
(`sensor_msgs/msg/JointState`), battery measurements on `battery_state`
(`sensor_msgs/msg/BatteryState`) and drive/motor/BMS health on `motor_status`
(`diagnostic_msgs/msg/DiagnosticArray`). A BMS sample is marked absent/stale
unless the firmware battery CAN receiver is enabled and has received fresh
data. The ESP32 firmware is the sole motor CAN controller; there is no parallel
host-side SocketCAN motor driver.

## Separate battery bus

Battery support is prepared in main.cpp but `BATTERY_CAN_ENABLED` defaults to
false. The ROS safety lock therefore remains asserted because BMS data is
unavailable. Both battery GPIOs are deliberately unset (-1). Confirm suitable
board pins, wiring, transceiver, termination and the second CAN-controller
availability before enabling it.
Do not choose pins just from the software without checking the Waveshare pinout.

When enabled, a separate task feeds BmsInterface and publishes status to the
control task. Missing/stale data or any reported fault inhibits driving; recovery
requires disable/neutral. No extra voltage/current thresholds are guessed.
CRC coverage and real battery compatibility still require capture validation.

## Host checks

From this firmware folder:

```sh
python3 test/run_can_host.py
python3 test/run_drive_host.py
python3 test/run_bms_host.py
```

These mock ESP-IDF transport/clock calls. They do not replace an ESP32 build or
physical validation of signs, pin assignments, feedback, watchdogs, or stopping.

## Driving display

The normal driving application prints one DRIVE summary twice per second:
BLOCKED/ENABLED, the current reason, requested SB mode, raw throttle (T),
steering (S), neutral status and feedback for motor IDs 1/3/2/4 in that order.
Y means fresh feedback without a fault, F means fresh feedback with a fault,
and - means missing/stale. ENABLED means commands are permitted, not proof
that wheels are moving or stopped. Detailed SBUS channel values, frame age and receiver counters are also printed
once per second. CAN send failures include the motor ID and driver error.
Each actual mode transition is logged immediately; disarming includes RC
freshness/flags, battery/bus status and each motor feedback age/fault byte.
Capture the MODE transition and its following motor lines when investigating
an unexpected stop; the periodic summary alone may miss brief faults.

Manual driving now ramps both wheel commands together: approximately one second
from zero to full configured speed, two seconds for full forward to full reverse.
Pivot turns remain available. Returning both mixed commands to zero, disabling,
or faults bypass/reset the ramp. Actual physical stopping depends on the motor
controller; autonomous commands retain their existing upstream motion profile.

## Persistent CAN transmit diagnostics

On a persistent send failure, TX DIAG reports occupied persistent slots,
accepted/completed/failed callbacks, unmatched frame callbacks, and timeout
counts split into slot exhaustion, mutex acquisition and driver enqueue.
BUS DIAG reports driver state, TX/RX error counters, free driver queue entries,
cumulative bus errors and dropped RX frames. Save two consecutive snapshots.
Healthy motor feedback proves RX traffic; it does not prove successful TX.
These diagnostics do not change speed, retry policy or automatically restart
CAN. Keep SB OFF while investigating persistent transmission failures.
