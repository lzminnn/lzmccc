# PI and debug-link safety envelope

## Decision

Use the non-ESO RBF/variable-universe fuzzy PID structure from `PMSM_PI_decomposition36.slx`: the RBF meta scheduler generates target-dependent base parameters, and the 20 ms firmware controller applies the 49-rule variable-universe fuzzy correction. The current diagnostic calibration uses `Pt=0` while retaining the reference feedback headroom; do not port the ESO path.

Add a separate, configurable USART3 debug link. It emits 10 Hz non-blocking telemetry and accepts only an allowlisted ASCII command set. Commands are parsed in the main loop and applied at the next 20 ms control boundary.

## Safety consequences

- The admitted target is limited to values below 25 N under explicit user authorization. A raw measured tension of 100 N or more latches an immediate zero-output stop.
- Direct torque modes are available only through the control module and are capped at 150 with the same output-rate limit.
- Existing CAN/output caps, output-rate limit, stop behavior, and fault latch remain in force.
- The debug link provides no raw torque/CAN command and cannot clear a latch.
- Telemetry never blocks, uses no SD-card operations, and does not run in the control interrupt.
