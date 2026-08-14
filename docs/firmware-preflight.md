# Firmware preflight before connecting the motor

## Build gate

Open `Project\RVMDK（uv5）\Fire_H743V.uvprojx` in Keil MDK and run **Rebuild**. Do not download firmware unless the build reports **0 Error(s)**. Confirm that the generated output artifact timestamp is newer than the build start time.

This workspace cannot run Keil/ARMCC itself; the successful local Keil build is the required compilation evidence.

## Source checks included in the branch

- The Keil project compiles `User/tim/bsp_basic_tim_safe.c`, not the legacy timer implementation.
- That TIM6 adapter is the sole compiled caller of `CAN_Send_TorqueControl_Ext`.
- `User/control/bsp_control_limits.h` fixes the admitted target below 25 N and the raw-force latch at 100 N.
- This build uses a target-scheduled RBF base at the firmware's 20 ms sample period: 10 N is `Kp=1.00`, `Ki=4.00`, `Kd=2.00`; 15 N and 20 N are `Kp=1.10`, `Ki=4.00`, `Kd=2.10`. Targets below 10 N and above 20 N hold the nearest calibrated base rather than extrapolating. When absolute error is at least 1 N, variable-universe fuzzy corrections use enlarged but bounded, rate-limited spans; below 0.5 N, they may not increase Kp or Kd. `Pt=0`; the feedback ceiling retains the reference `Pt=5` total command headroom, and final command saturation plus the control safety module remain active.
- Direct torque modes are accepted only through the control module and capped at 150 with the same rate limiter.
- USART2 data is non-blocking and does not share the HMI UART or SD-card path.

## Hardware gate

1. Keep the mechanism unloaded and keep a local physical stop available.
2. Wire only the 3.3 V USB-TTL TX/RX/GND link described in `debug-serial.md`; never connect its 5 V pin.
3. Power the board and verify `TLM` frames at 115200 before sending any command.
4. Send `TARGET 0`, then `MODE PID1`; verify output remains `0` and `fault` remains `0`.
5. Start with a low target and monitor actual force continuously. Use `STOP` before changing any wiring.

If a `fault=1` frame appears, do not attempt remote recovery: use the existing local recovery/restart procedure and investigate the cause first.
