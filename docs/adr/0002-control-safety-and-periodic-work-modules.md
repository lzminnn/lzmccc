# Control safety and periodic work modules

## Decision

The `control` module is the only module that converts an admitted tension target or direct command and ADC reading into the CAN torque command. It owns the below-25 N target admission limit, 100 N raw-tension fault latch, 150 direct-command cap, PI output bound, and output-rate limit.

The `scheduler` module owns all 20 ms-derived periodic cadence. Main-loop HMI, SD logging, and debug telemetry consume due-work results; the TIM6 adapter only advances the scheduler.

## Consequences

- HMI, handle, and USART3 are adapters at the same control-request seam.
- `bsp_basic_tim_safe.c` is the sole TIM6 adapter compiled by the Keil project; the previous timer implementation remains source history but is excluded from the build.
- A STOP request is dominant over other queued requests until the next control tick consumes it.
- Telemetry reads a best-effort snapshot and never masks the control interrupt.
