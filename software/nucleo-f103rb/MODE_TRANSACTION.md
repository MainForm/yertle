# Motor mode register control

HELLO capability 0x2000 advertises register-based mode selection. While
DISARMED, the PC opens REGISTER_WRITE, then sends one SET_MOTOR_REGISTER (0x0D) per servo. Register
0x21 takes one byte, 0 for position or 2 for PWM, with the EEPROM option.
GET_MOTOR_REGISTER (0x0C) reads the same register. Writes share readback,
lock restoration and ACK/NACK with the 0x90 diagnostic. An already matching
write confirms the mode cache without programming EEPROM.

At boot the F103 confirms torque OFF and reads all twelve mode registers.
All twelve must be readable and equal before the controller permits ARM
or motor output. Mixed or unverified modes block motion but allow correcting
the mode registers while disarmed. Earlier successful changes survive
disconnect, restart and later write failures. Calibration retains its separate
F103 Flash storage.

EVENT4 keeps its layout. The former epoch word holds a configuration generation.
BLOCKED reason 16 identifies mixed modes and 17 indicates an unverified mode.
SET_CONTROL_MODE (0x0E) is no longer supported.

REGISTER_WRITE is motor FSM phase 10, advertised by HELLO capability 0x4000.
ENTER_REGISTER_WRITE (0x10) and EXIT_REGISTER_WRITE (0x11) have empty
payloads and idempotent ACKs while idle. Entry and exit verify all torque OFF.
While open, heartbeat and 0x06/0x0F requests receive NACK 23
(REGISTER_WRITE_ACTIVE). Writes outside the session receive NACK 24
(REGISTER_WRITE_REQUIRED), and failed entry torque confirmation receives
NACK 25 (TORQUE_OFF_UNVERIFIED). Exit or link loss returns to READY or
BLOCKED according to verified modes; a new heartbeat is required to ARM.
A safety stop waits for any register write or torque check already in progress.
If torque OFF is confirmed it completes immediately in REGISTER_WRITE.
Otherwise it sends torque OFF and verifies it in REGISTER_WRITE, retrying until
confirmed. This path sends only torque OFF and uses no position or PWM output.
Sensor feedback 0x09 stays available. Calibration offset reads stay disarmed.
