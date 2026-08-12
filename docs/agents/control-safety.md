# Motor Control Safety

## Control safety envelope

This project controls a connected physical motor. The control safety envelope is the combined set of conservative output bounds, output-rate limits, stop behavior, and fault latches that keep commanded force safe for people nearby.

## Mandatory rules

- Preserve every existing output bound, rate limit, stop path, and fault protection when changing PID or motor-control code.
- Keep new control logic within the active safety envelope; do not increase permitted motor force or widen the command path.
- Keep telemetry packets read-only. A separately defined debug-command protocol may change only explicitly allowed parameters or modes; it must never delay the control interrupt or interfere with CAN output or SD logging.
- Pause and ask the user before any proposed change could alter motor force, safety behavior, or physical wiring.

## Active limits and original-firmware ceilings

The original firmware baseline is commit `7f071c4`. Its hard limits are a regression ceiling: a future change must never exceed them. The currently compiled control module is deliberately more restrictive where the original code was broad or incomplete. The active column below is the controlling boundary.

| Protection | Original baseline | Active compiled firmware | Governing rule |
| --- | --- | --- | --- |
| Admitted force target | 0 to 25 N | 0 to <25 N | Explicit user-authorized target admission; 25 N itself is rejected |
| Raw-force fault latch | at or above 100 N | at or above 100 N | Explicit user-authorized threshold; then zero output |
| Final PID command | 0 to 300 | 0 to 300 | Same 300 cap |
| Command rate | 10 output units per 20 ms | 10 output units per 20 ms | Same ramp limit |
| Direct torque modes | Rate-limited but no unified fixed final cap | 0 to 150, rate-limited | Explicit user-authorized mode; command remains inside the control module |

`User/control/bsp_control_limits.h` is the single code-level record of these values. `bsp_control.c` applies every accepted source through the same target/command validation, raw-force latch, final output cap, rate limiter, STOP zeroing, and latched-fault behavior. Direct torque is accepted only through this module and is capped at 150.

## Debug serial command policy

The planned dedicated UART may provide telemetry and a narrowly allowlisted command protocol after the user confirms its exact behavior. Commands must use the same global force authorization, output limits, rate limits, stop handling, and fault protections as local controls. It must not provide a bypass, raw CAN torque command, or a way to clear a safety fault without a separately approved recovery procedure.

All local and debug command sources must submit requests through the control safety module. They may not write CAN output or clear its fault latch directly.

## Before modifying control code

Review the active control path in `User/tim/bsp_basic_tim_safe.c`, `User/control/bsp_control.c`, `User/pid/bsp_pid.c`, and `User/can/bsp_can.c`. Confirm that the resulting path still reaches the existing limits, fault latch, and zero-output stop behavior.
