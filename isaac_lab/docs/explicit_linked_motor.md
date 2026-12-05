# Explicit linked-motor training and playback

Flat `train.py` runs use the explicit linked-motor profile and the tuned
contact mechanics by default. `--no-sim2real-tuned-mechanics` restores the
previous defaults, where `--explicit-linked-motor` and `--signed-joint-reference`
enable the explicit drive. Joint-level `--effort-limit-sim` and
`--velocity-limit-sim` select the implicit path unless paired with an explicit
request for the linked drive, which uses its own motor limits. In `play.py`,
the explicit drive still requires `--explicit-linked-motor --signed-joint-reference`.

- Physics: 1 ms, 20 physics steps per 20 ms policy action, position solver 64,
  velocity solver 0; the contact sensor follows the 1 ms physics period.
- Controller: transform joint targets and positions through the existing
  `MotorRawTransform`, round to encoder steps and apply the F103 raw-position
  PID separately to each motor every 20 ms. Its firmware parameters are
  P=7 PWM/step, I=3 PWM/(step s), D=0.13 PWM/(step/s), the accumulated I
  contribution is bounded to +/-100 PWM, and PWM output is limited to +/-1000.
  Derivative uses the measured-position finite difference, without a filter.
  The simulation assumes a fixed 20 ms feedback interval (the real firmware
  uses actual fresh-feedback dt) and rounds the output as the firmware does.
- Firmware-style conditional integration blocks windup at its +/-1000 PWM
  output limit. PWM and predicted current magnitude are held for 20 ms.
  The optional brake and the directional speed cutoff use the live shaft speed.
  The subsequent 1.024 Nm torque
  clamp and 4.6 rad/s directional cutoff are simulation plant constraints
  and do not feed back into firmware anti-windup. An
  individually reset environment clears its own I state and is refreshed on
  the next physics write without advancing other environments' clocks. I,
  previous measured position, previous command, held PWM and current,
  current-model history, initialization and invalid-position guard are included in checkpoints.
- The 42-term current model uses raw target error, motor speed (±3,000 raw/s),
  PID PWM, position travel, scheduled trot phase, load shared across motors,
  and previous predicted current. The 41 fitted coefficients per motor are stored in
  `configs/motor_current_42_terms.json` in physical motor ID order. This is the
  mean-error fit from the recorded F103 PID partial-strength endpoint sweep
  (report entry `winners.mean`). The 42nd term is an additive exponential correction
  whose strength depends on PWM, error, and measured travel. Simulated history
  starts at zero predicted current, is sampled on PID ticks, and forecasts are
  bounded to 0–4 A.
- Torque magnitude is predicted current in amperes times 0.765 N·m/A, the
  rated output torque per ampere from the STS3215-C001 product specification.
  Drive direction follows the sign of commanded PWM. This conversion is an
  approximation because the model was fitted to servo feedback current.
  Joint-level effort and velocity bounds are made nonbinding for this
  profile. The signed-reference event releases the joint position stops.
- Optional `zero_pwm_brake_fraction` in `LinkedMotorActuatorCfg` interpolates the
  strength of an ideal short-circuit braking model. At 0 (default), zero PWM
  produces zero electrical torque. A positive fraction adds electrical braking at
  exactly zero commanded PWM with a torque opposing shaft speed, evaluated on
  every physics step. The 3 ohm effective resistance comes from 6 V / 2 A stall
  in the [FEETECH C001 specifications](https://ftservo.github.io/ftservo-wiki/products/models/st-3215-c001/main/).
  This bounds a modeled braking case, without identifying the actual driver
  state at zero PWM or changing the fitted current feedback.
- Optional `active_brake_nm_s_rad` supplies three shaft braking coefficients
  (shoulder, thigh, shin), shared across the four legs. Every physics step,
  the drive subtracts each coefficient times its signed shaft speed from
  the predicted-current torque, including at nonzero PWM. The coefficients
  default to `(0.290, 0.250, 0.145)` N m s/rad and cannot be enabled with `zero_pwm_brake_fraction`.
- Motor speed 4.6 rad/s is also a directional drive cutoff evaluated every
  physics step, not a hard speed cap. Momentum, contact and gravity can carry
  the actual speed beyond it. Braking torque remains permitted.
- `dof_torques_l2`, `dof_acc_l2`, `joint_vel_l2`, `joint_velocity_excess`
  and `energy` retain their existing names and weights, but use motor-space
  quantities in this profile. The `joint_velocity_excess` reward retains its
  separate 2.3 rad/s threshold and -0.1 weight; this is not the 4.6 rad/s
  drive cutoff. Existing total/per-leg current penalties already transform
  applied joint torques into motor torque estimates; they remain uncalibrated
  current proxies, not actual current limits. The operating-range penalty
  already converts target and measured joint positions to raw motor space.
- A goal or measurement outside the valid 0..4095 encoder range latches a
  zero-output guard for that environment until reset, matching the firmware's
  invalid-position stop in principle, not its full communication safety path.
- Joint axes, action/observation layout and calibration are not modified.
  The ideal linkage is an assumption and must be compared with the hardware.

For a new flat training run, `--signed-joint-reference` still selects the
0/+34/−85 degree action reference explicitly. The default actuator selection
does not change the configured reference. When starting from an older
checkpoint with different physics, reset incompatible environment state with
`--resume-env-state off`. Checkpoints from the same explicit configuration can
use the normal environment-state resume.
When continuing from an explicit checkpoint trained with a previous current
or voltage model, use `--resume-env-state off` to load the policy and reset the environment.
PhysX's internal solver state is not exactly restored by that mechanism.

## December replay mechanics for training

The default flat training profile includes the contact and center-of-mass
profile selected by `--sim2real-contact`. The four shin collision links, including the feet, use
effective static/dynamic friction of 0.675/0.575, and the torso uses 0.80/0.60.
The plane uses friction 1.0/1.0 with multiply combine, stiffness 10,000 N/m,
damping 30 N·s/m and zero restitution.

The explicit actuator adds 0.032 N·m of motor-axis static/sliding friction and
0.050 N·m·s/rad of viscous damping at the 1 ms physics step. The resistance
uses the replay's midpoint model of coupled motor axes and is separate from
the PID and powered motor effort. Resuming a checkpoint from another physics
profile requires `--resume-env-state off` to reset its environment.
