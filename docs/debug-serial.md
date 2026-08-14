# Dedicated debug serial link

## Dedicated debug wiring

The configurable mapping is in `User/debug_link/bsp_debug_link.h`.

| Board signal | Default MCU pin | USB-TTL connection |
| --- | --- | --- |
| USART2 TX | PD5 | Adapter RX |
| USART2 RX | PD6 | Adapter TX |
| GND | Board GND | Adapter GND |

Use a **3.3 V TTL** adapter. Do not connect the adapter 5 V/VCC pin to the board. Change the macro block only after confirming that both selected pins are free and support the selected UART alternate function.

## Settings and telemetry

- 115200 baud, 8 data bits, no parity, 1 stop bit.
- The firmware attempts best-effort CSV at 50 Hz (every 20 ms). A busy transmitter drops a frame rather than delaying control or SD-card logging.
- Format: `TLM,time_ms,mode,target_N,actual_N,adc_raw,output,error,integral,pi_feedback,fault,fault_reason,fault_adc_raw,fault_raw_N,fault_mode,fault_target_N,Kp,Ki,Kd`.
- `Kp`, `Ki`, and `Kd` are read-only samples of the currently effective PID gains. The RBF base is `1.00/4.00/2.00` at 10 N and `1.10/4.00/2.10` at 15 N and 20 N; targets outside 10...20 N use the nearest calibrated base. The reported gains may then vary only within the firmware's bounded, rate-limited variable-universe fuzzy envelope.
- `fault_reason`: `0=none`, `1=raw tension >=100 N`, `2=PID target request outside [0,25) N`, `3=direct command outside 0..150`, `4=invalid retained target state`. The remaining `fault_*` values are latched from the exact control tick that triggered the fault.

## Command protocol

Send one uppercase ASCII command followed by CR or LF. There is no command to emit raw torque/CAN values or to clear a fault.

| Command | Effect |
| --- | --- |
| `STAT?` | Request an immediate telemetry frame if the transmitter is idle. |
| `TARGET 0 <= target < 25` | Set the admitted target only; does **not** start the motor. |
| `MODE PID1` / `MODE PID2` | Start the selected PI mode using the previously admitted target. |
| `STOP` | Queue the dominant zero-output stop request. |
| `KP 0..20`, `KI 0..20`, `PT 0..20` | Queue one PI parameter update. |

In the current `Pt=0` diagnostic firmware, the control tick overrides any queued `PT` value back to `0`; this keeps the comparison condition fixed.

The control loop applies requests at its next 20 ms tick. A queued `STOP` cannot be superseded before that tick. A raw measured tension of 100 N or more latches an immediate stop; only the existing local recovery procedure/restart may clear it.

## First-use sequence

1. Keep the motor mechanically safe and verify the force sensor reports a plausible unloaded value.
2. Connect only TX/RX/GND and verify `TLM` frames before sending commands.
3. Send `TARGET 0`, then `MODE PID1`, and verify output remains zero.
4. Raise the target gradually from a low value while watching `actual_N` and `fault`.
5. Use `STOP` before disconnecting or changing wiring.
