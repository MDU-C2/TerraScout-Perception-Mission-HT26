# Driving control

`drive_control.cpp` contains the existing driving helpers; its public header is
`include/control/drive_control.hpp`.

- Convert raw receiver input with range checks and a neutral deadband.
- Mix throttle/steering into left/right wheel rad/s, including pivot turns.
- Ramp nonzero manual commands while preserving immediate zero/disabled stops.
- Check command age and require disable/neutral before rearming.
- Convert wheel rad/s to motor ERPM, apply installation signs and output limits,
  and send commands for all four motor IDs.

Manual input uses vehicle-forward wheel rad/s. The current autonomous packet
already carries physical motor ERPM. `send_drive()` applies direction inversion;
`send_drive_erpm()` does not. Never apply the inversion twice.

The application still owns feedback checks, queue reads, mode decisions, and
fault logging. Supervision, motion calculations and motor output may be split
later; this change preserves their behaviour. Inputs do not have permission to
bypass the shared ERPM limit or the application enable gate.

Run [host tests](../../test/README.md) after changing mixing, timeout boundaries,
ramping, or rearming. Test radio-loss and actual braking on raised wheels before
using a new motion policy on the ground.
