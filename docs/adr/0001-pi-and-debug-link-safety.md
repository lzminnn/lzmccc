# PI and debug-link safety envelope

## Decision

Use the active `PMSM_PI_decomposition36.slx` controller structure: a 20 ms discrete PI feedback term plus an external `Pt * target` feedforward term. The firmware does not use derivative or rpm compensation in this path.

Add a separate, configurable USART3 debug link. It emits 10 Hz non-blocking telemetry and accepts only an allowlisted ASCII command set. Commands are parsed in the main loop and applied at the next 20 ms control boundary.

## Safety consequences

- The current authorization is 15 N maximum. Targets are limited to 12 N and a raw measured tension of 13 N latches an immediate zero-output stop.
- Direct torque modes are disabled because they cannot establish a tension bound.
- Existing CAN/output caps, output-rate limit, stop behavior, and fault latch remain in force.
- The debug link provides no raw torque/CAN command and cannot clear a latch.
- Telemetry never blocks, uses no SD-card operations, and does not run in the control interrupt.
