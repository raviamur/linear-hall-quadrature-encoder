# ODrive v3.6 / firmware 0.5.1 — axis 1 commissioning

Keep axis 0 unchanged. Bench test with wheel raised and axis idle before configuration or wiring changes. Switch power off when reconnecting phases. Confirm STM32 RUN (p), no faults, and manual quadrature response. One marked mechanical revolution measured +3842 counts.

In odrivetool (legacy API):

```python
from odrive.enums import *
a = odrv0.axis1
a.requested_state = AXIS_STATE_IDLE
a.encoder.config.mode = ENCODER_MODE_INCREMENTAL
a.encoder.config.cpr = 3840
a.encoder.config.use_index = False
a.encoder.config.pre_calibrated = False
a.motor.config.pole_pairs = 15
a.motor.config.motor_type = MOTOR_TYPE_HIGH_CURRENT
a.motor.config.calibration_current = 3.0
a.motor.config.current_lim = 5.0
a.motor.config.pre_calibrated = False
a.config.startup_closed_loop_control = False
odrv0.save_configuration()
```

After reconnection redefine `a = odrv0.axis1`. With motor connected, clear errors and run `a.requested_state = AXIS_STATE_MOTOR_CALIBRATION`. Wait for IDLE, inspect `dump_errors(odrv0)`, `a.motor.is_calibrated`, and STM32 status. Measured R=0.3328038 ohm and L=0.0003704903 H. Then request `AXIS_STATE_ENCODER_OFFSET_CALIBRATION`; confirm `a.encoder.is_ready`, IDLE and no errors before closed loop. Repeat offset calibration following encoder reset or tracking interruption; no index pulse is present.

Initial tested controller settings (not a full board configuration backup):

```python
a.controller.config.control_mode = CONTROL_MODE_VELOCITY_CONTROL
a.controller.config.input_mode = INPUT_MODE_VEL_RAMP
a.controller.config.vel_gain = 0.02
a.controller.config.vel_integrator_gain = 0.1
a.controller.config.vel_limit = 1.0
a.controller.config.vel_ramp_rate = 0.2
a.controller.input_vel = 0.0
a.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
a.controller.input_vel = 0.15
```

Stop with input_vel=0 and requested_state=AXIS_STATE_IDLE. Maintain appropriate current limits, watchdog and emergency stop. Do not enable if encoder faulted. The full actual ODrive configuration has not been exported and should be archived separately.

## Commissioning lessons

1. Uncertain Hall connections caused incorrect PA0/PA1 ADC readings and near-collinear normalized U/V waveforms. Rewiring restored an approximately circular alpha-beta trajectory.
2. USB disconnects on abrupt manual wheel pushes were caused by a loose USB connector, not demonstrated back EMF. Securing the cable with a tie resolved the symptom.
3. Powered calibration initially stopped the encoder with fault reason 2. Full-rate capture showed H2 at 0 at -1999 us, then 2970 at the fault (previous 766). H1/H3 were comparatively stable. Angle jump 1364 mrad, 56 requested transitions, 32 emitted. Cause of ADC spike not conclusively isolated. Median filtering allowed calibration and low-speed powered operation to complete without further reported faults.
4. Do not confuse TEST mode 3 (synthetic counts) with RUN mode 2.
