# Linear Hall quadrature encoder — STM32F103

A reusable incremental encoder module for hoverboard BLDC motors fitted with three linear Hall sensors. Each motor has its own STM32F103C8 Blue Pill and independently stored Hall calibration. The ODrive/ODESC receives conventional A/B quadrature feedback.

## Milestone: 2026-12-01 — powered FOC verified (v0.4)

| Test | Observed result |
|---|---|
| One mechanical revolution | 3842 counts (expected 3840), prior to median filter |
| Motor calibration, axis 1 | Passed |
| Encoder offset calibration | Passed with median filter |
| Velocity 0.15 turn/s (9 RPM) | Smooth |
| Velocity 0.05 turn/s (3 RPM) | Some hesitation |
| Powered encoder status | Mode 2, 45237 counts, 1206107 samples, Max_us 95, Faults 0 |

This archive reconstructs the tested firmware from the original CubeIDE project and the supplied v0.4 source, current adc.c and fast_atan2.h. TIM3 period is updated to 399 in source and IOC. It is not a byte-for-byte copy of the final Windows workspace, nor has this reconstructed package been target-built here. The v0.4 firmware itself was built, flashed and tested on hardware by the project owner. Axis 0 conversion and loaded/long-duration testing remain future work.

## Hardware and wiring

- Motor: 6.5-inch hoverboard hub, 15 pole pairs; three DRV5055A4 linear Hall sensors installed in place of digital Halls.
- STM32F103C8: 72 MHz CPU, 12 MHz ADC, TIM3 prescaler 71, ARR 399, 2500 Hz ADC triplets.
- ODrive/ODESC v3.6, firmware 0.5.1, axis 1. Use mating connectors rather than cutting original motor harnesses.

| Signal | STM32 connection |
|---|---|
| U / yellow | PA0 |
| V / green | PA1 |
| W / blue | PA2 |
| Hall supply | 3.3 V |
| Encoder A / B | PB0 / PB1 (open drain, ODrive 3.3 V pull-ups) |
| ADC callback timing | PB10 |
| UART TX / RX | PA9 / PA10, 115200 8N1, 3.3 V logic |
| Power | ODrive 5 V to board 5 V; common GND |

Do not connect a second power output from the UART adapter. Verify supply capacity before powering two modules. Secure the USB connector mechanically. Keep ADC input voltages within their supply rails.

## Build and flash

Import this directory as an existing STM32CubeIDE project. Build and program using SWD. Do not regenerate CubeMX unnecessarily. The linker reserves the final 1 KiB flash page at 0x0800FC00 for calibration. Avoid mass erase if retaining calibration. Check linker reservation and custom code if regenerating.

The project uses ADC1 scan conversion with ranks PA0, PA1, PA2, 55.5-cycle sample time, TIM3 TRGO and DMA1 channel 1 circular halfword buffer. The firmware uses three-sample median filtering, min/max normalization, Clarke transformation, lookup-based atan2, phase unwrap and 256 quadrature transitions per electrical revolution (3840 mechanical CPR). MAX_STEPS=32. Fault history freezes before/at abnormal transitions; normal ADC acquisition continues. A fault stops quadrature: there is not yet a separate hardware fault output to ODrive, so do not treat this as a production safety-rated encoder.

## UART commands

| Command | Action |
|---|---|
| p | Status and raw ADC readings |
| c | Begin Hall calibration |
| g | Save calibration and start RUN |
| r | Reload saved calibration and start RUN |
| t | Artificial 1000-count/s test (axis must be idle) |
| s | Stop encoder and streaming |
| w | Enable live waveform monitoring without changing mode |
| x | Stop waveform monitoring only |
| f | Retrieve frozen fault history |

Modes: 0 IDLE, 1 CAL, 2 RUN, 3 TEST, 4 FAULT. Valid flash calibration automatically starts RUN at boot. Count resets at power-up. To calibrate, with ODrive idle rotate several mechanical revolutions in CAL, then send g. Last recorded calibration ranges: U 1135–2935, V 464–3580, W 158–3922. These are unit-specific, not firmware constants.

Live UART stream nominally 200 Hz: ms,U,V,W,U_filtered,V_filtered,W_filtered. Full-rate fault history: 64 preceding samples plus event. Do not send r before retrieving a fault. Never use c, t, s or r while ODrive is controlling the motor. After an encoder fault, reset or tracking interruption, idle ODrive and redo offset calibration before enabling closed loop. See [commissioning notes](docs/commissioning.md).

## Evidence and next steps

See [rewired alpha-beta plot](docs/results/hall_alpha_beta_rewired.png), [normalized waveforms](docs/results/hall_waveforms_rewired.png), and [raw terminal capture](docs/results/hall-rewired-terminal.txt). These are unpowered waveform captures prior to median filtering. Powered waveform characterization, low-speed tuning, a second independently calibrated F103 for axis 0, and a fault interlock are future work.

Vendor driver license notices are retained in Drivers. No new project-wide license is assigned pending owner decision.
