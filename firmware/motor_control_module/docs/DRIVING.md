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
Throttle neutral is 992 ±164 counts (828 through 1156 inclusive), approximately
±20% of centre-to-end stick travel.
Steering neutral remains 992 ±60 counts (932 through 1052 inclusive).
These bands produce zero input and are shared by arming, failsafe recovery
and both monitor displays. Input is rescaled smoothly outside each band.

The RadioMaster receiver connects to SBUS RX GPIO22. It uses CH3 (index 2)
for throttle and CH1 (index 0) for steering. The current transmitter uses
`SBUS_THROTTLE_SIGN=-1`: decreasing raw throttle requests forward wheel motion.
This calibration applies only to the manual throttle axis. Positive NUC linear
commands are inverted during autonomous conversion to match the observed NUC
forward direction; angular commands are unchanged. Confirm forward/reverse at a
small command with the wheels raised after changing receiver or transmitter
settings.
Motor CAN runs at 1 Mbit/s on configured GPIO7 TX / GPIO6 RX. Motor IDs are
1/3 left, 2/4 right. Manual speed requests are limited to 10,300 ERPM (about 0.999 m/s with the configured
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
callback. On bus-off or persistent send failure (1 second), the control task
blocks driving and recreates the CAN node. Pending commands and received frames
are discarded only after the old driver is deleted; this also reclaims slots
whose completion callbacks were lost. Restart attempts are limited to once per
second. A failed restart leaves driving blocked and is retried after persistent
send failures. Fresh feedback from all four motors and SB OFF with neutral
sticks are required before selecting MANUAL again. Reconnecting CAN must not
resume motion automatically. Hardware verification of this recovery is pending.
Controller command watchdogs and independent emergency stopping remain required;
zero ERPM is not torque disable. The control loop runs every 50 ms.

The normal vehicle build carries NUC commands and telemetry over the ESP32-C6
native USB Serial/JTAG connection. Runtime firmware logs are suppressed on this
shared binary channel. The NUC no longer uses UART0 GPIO17/GPIO18.

## Separate battery bus

The default `esp32-c6-devkitm-1` build keeps `BATTERY_CAN_ENABLED=false`.
Battery pins are TX GPIO10/RX GPIO11, using a separate transceiver and bus.

Use `drive-monitor` for the first combined test: it enables battery reception and
compact once-per-second logs with `BATTERY_PROTECTION_ENABLED=false`. Missing,
stale or faulted battery observations are displayed without adding a driving
interlock. Battery-task initialization failure is logged and manual driving
remains available. The normal driving safety checks remain active.

When both battery reception and protection are explicitly enabled in a future
configuration, missing/stale data, bus-off or reported battery faults inhibit
driving and require disable/neutral to recover. No extra voltage/current
thresholds are guessed. The standalone capture tests matched the battery app;
current under load and combined operation still need validation. See
[BMS.md](BMS.md#combined-driving-and-battery-monitor) for commands and display.

## Host checks

From the firmware project directory (`firmware/motor_control_module`):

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
or hardware faults bypass/reset the manual ramp. Command-source loss uses the
separate short stop described below. Actual physical stopping depends on the
motor controller; normal autonomous commands retain their upstream profile.

## Persistent CAN transmit diagnostics

On a persistent send failure, TX DIAG reports occupied persistent slots,
accepted/completed/failed callbacks, unmatched frame callbacks, and timeout
counts split into slot exhaustion, mutex acquisition and driver enqueue.
BUS DIAG reports driver state, TX/RX error counters, free driver queue entries,
cumulative bus errors and dropped RX frames. Save two consecutive snapshots.
Healthy motor feedback proves RX traffic; it does not prove successful TX.
Diagnostics do not change speed or retry policy. Bus-off or persistent send
failure triggers the CAN restart described above. Keep SB OFF while investigating
persistent transmission failures.

## Driver files

CAN, UART and the SBUS receiver live together in `src/drivers/`, with their
headers in `include/drivers/`. SBUS owns both receiver UART setup and frame
decoding. Application/control/protocol files remain outside that folder.
CMake lists the source files explicitly for the driving and monitor builds.

## Step 1: tolerate isolated receiver lost frames

The driving application ignores inputs from a valid SBUS frame marked lost and
keeps the last good command with its original timestamp. Good input must resume
within the existing 200 ms timeout, checked every 50 ms control iteration.
Repeated lost frames never renew this timeout. The SBUS log includes a cumulative
`ignored_lost` count; this can rise without a mode change for isolated losses.

An explicit failsafe disarms immediately and stays latched until a valid SB
OFF/neutral frame so that a newer queue entry cannot hide it. Sustained loss
also disarms at the 200 ms input timeout. Both now use the bounded connection
stop below while motor feedback and CAN remain healthy. Ignoring a lost frame
briefly retains the previous motion request; this is not measured stopping-distance
protection.

Raised-wheel test: upload the normal application, enable terminal logging, check
OFF/neutral and healthy motor feedback, then use small manual commands. An
isolated lost frame should increment `ignored_lost` without disarming. A failsafe
or no good frame for 200 ms should still disarm; restoring radio alone must not
resume motion. Turning off the transmitter commonly exercises explicit failsafe,
so it need not exercise the timeout path. Keep the speed configuration unchanged
for comparison, but use only a small throttle input during validation.

## Testing CAN recovery

Keep the robot supported with its wheels clear and SB OFF. To change wiring,
turn off motor power and disconnect ESP32 USB power first. Reconnect the
transceiver while everything is unpowered, then restore ESP32 and motor power.
Save the native USB monitor output using `--filter log2file`.

After a CAN fault, look for `Restarting CAN` followed by `CAN restarted`.
The motor indicators must return to `YYYY`. Centre both sticks, select SB OFF,
then MANUAL and apply a small command. Verify that motion never resumes merely
because CAN returns. If restarts repeat with the transceiver connected, save
the log and investigate power, wiring, bitrate and termination. Stopping the
serial monitor does not reset the CAN controller.

A disconnected CAN link cannot deliver a stop command. Measure and configure
the motor controllers' own command watchdog separately; software restart does
not shorten that independent timeout.

## Short stop after command-source loss

Normal joystick operation is unchanged. RC timeout/failsafe or NUC command timeout
while driving disarms immediately and ramps the last enqueued left/right ERPM
commands linearly to zero over `CONNECTION_STOP_DURATION_US` (300 ms). Both sides
use the same factor, preserving their direction and ratio. This begins after
loss detection: a 200 ms age timeout plus a 300 ms command ramp is approximately
500 ms, with control-loop scheduling added. This is not a guaranteed physical
stopping time or braking-current limit.

Connection returning cannot interrupt, reverse or extend the stop. The gate stays
reset throughout the ramp; after completion, fresh SB OFF with neutral sticks is
required before manual/autonomous motion can resume. SB OFF, motor faults, stale
motor feedback and enabled battery faults cancel the ramp and request zero
immediately. Any failed CAN enqueue cancels it and disarms; a broken CAN link
cannot carry the deceleration commands and relies on the motor controller.

The monitor logs `CONNECTION STOP` at the start and completion; during the ramp
its summary may show `DECELERATING: CONNECTION LOST` with driving BLOCKED.
BLOCKED means new driving is inhibited; wheels may still be decelerating.

Test with raised wheels at a small command and save the log. Turn off the radio
transmitter, leaving CAN connected. Check a decreasing wheel speed followed by
zero, and verify that restoring radio does not resume motion. Centre sticks,
select SB OFF then MANUAL to rearm. Repeat at low reverse speed and while pivoting.
A separate autonomy test should stop NUC command transmission with radio and CAN
still active. Confirm SB OFF overrides the ramp. Hardware validation is pending;
do not increase test speed until the low-speed stopping behavior is acceptable.

## NUC native USB bridge

Connect the ESP32-C6 native USB Serial/JTAG port directly to the NUC. The
vehicle firmware installs the USB Serial/JTAG driver and carries the NUC binary
protocol over that connection; UART0 wiring and a USB-to-UART adapter are not
required. Runtime ESP logs are suppressed because log text would corrupt the
binary stream. Boot output may appear during startup, before the protocol task
starts; the host parser resynchronizes on valid telemetry frames.
Do not run a serial monitor on this port while the ROS bridge is connected.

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

Run the bridge on the NUC using the native USB Serial/JTAG device:

```sh
ros2 run terrascout_hardware esp32_motor_bridge --ros-args \
  -p serial_port:=/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_YOUR-ID-if00 \
  -p serial_transport:=native_usb \
  -p cmd_vel_topic:=cmd_vel \
  -p baud_rate:=115200 \
  -p command_timeout:=0.2 \
  -p status_timeout:=0.5 \
  -p publish_period:=0.05 \
  -p gear_ratio:=9 \
  -p pole_pairs:=21
```

The native USB transport does not use UART baud or parity settings. The node
accepts `geometry_msgs/msg/TwistStamped` on relative topic `cmd_vel`
and sends linear velocity in mm/s and angular velocity in mrad/s. Differential
drive conversion, drivetrain ratios and the autonomous limits described below are applied on the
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


## Separate Autonomous speed limits

Manual driving retains its 10,300 ERPM wheel limit. Autonomous USB commands
are limited to ±1.0 m/s at the vehicle centre and ±1.0 rad/s rotation before
wheel mixing. The common output ceiling is 16,000 ERPM; if reached, both sides
are scaled together to preserve curvature. These are software settings, not
verified motor ratings or measured ground-speed guarantees.

With the currently configured 0.9 m track, a 1 m/s, 1 rad/s command requests
0.55 m/s on the inside and 1.45 m/s on the outside (about 14,954 ERPM).
The outside wheel can exceed the manual limit without increasing centre speed.
Confirm the track measurement: simulation still uses 0.69 m. Test autonomous
forward, reverse, turns and command-loss stopping at low speed before full-speed
operation. Firmware must be rebuilt and uploaded for these settings to apply.
