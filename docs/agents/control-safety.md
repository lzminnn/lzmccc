# Motor Control Safety

## Control safety envelope

This project controls a connected physical motor. The control safety envelope is the combined set of conservative output bounds, output-rate limits, stop behavior, and fault latches that keep commanded force safe for people nearby.

## Mandatory rules

- Preserve every existing output bound, rate limit, stop path, and fault protection when changing PID or motor-control code.
- Keep new control logic within the existing safety envelope; do not increase permitted motor force.
- Keep telemetry packets read-only. A separately defined debug-command protocol may change only explicitly allowed parameters or modes; it must never delay the control interrupt or interfere with CAN output or SD logging.
- Pause and ask the user before any proposed change could alter motor force, safety behavior, or physical wiring.

## Current force authorization

Until the user explicitly grants a later authorization, no control path may command or permit motor tension above **15 N**. This applies to the handle, HMI, the planned debug serial link, and every internal mode. Any implementation must preserve all existing protections and add a conservative global interlock for this authorization boundary; a target limit alone is not sufficient for direct-output modes or transient overshoot.

## Debug serial command policy

The planned dedicated UART may provide telemetry and a narrowly allowlisted command protocol after the user confirms its exact behavior. Commands must use the same global force authorization, output limits, rate limits, stop handling, and fault protections as local controls. It must not provide a bypass, raw CAN torque command, or a way to clear a safety fault without a separately approved recovery procedure.

All local and debug command sources must submit requests through the control safety module. They may not write CAN output or clear its fault latch directly.

## Before modifying control code

Review the active control path in `User/tim/bsp_basic_tim.c`, `User/pid/bsp_pid.c`, and `User/can/bsp_can.c`. Confirm that the resulting path still reaches the existing limits, fault latch, and zero-output stop behavior.
