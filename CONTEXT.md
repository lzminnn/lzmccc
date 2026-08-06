# Project Context

## Control safety envelope

The safety envelope is the conservative set of force limits, rate limits, stop behavior, and fault latches governing the connected motor. Every control change preserves it.

The current force authorization is 15 N maximum on every control path until the user explicitly grants a different authorization.

## Control safety module

The control safety module is the sole decision point for control mode, admitted tension target, fault latch, PI output, output cap, and output-rate limit. HMI, handle, and debug UART are adapters that submit requests; only the control safety module determines CAN torque output.

## Periodic work module

The periodic work module owns the 20 ms-derived HMI, SD-log, and debug-telemetry cadences. Its callers consume due-work results and do not manage cadence counters.
