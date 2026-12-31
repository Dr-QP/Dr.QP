---
type: bug
stage: done
severity: high
description: The torque limit of the servos was set once, when the control service started, so a servo that rebooted or lost its power ran at full torque.
sources:
- id: hardware-interface
  resource: packages/runtime/drqp_control/src/a1_16_hardware_interface.cpp
- id: driver
  resource: packages/runtime/drqp_a1_16_driver/src/XYZrobotServo.cpp
---

# Bug: servos lose their torque limit after a reboot

## Symptom

This is read from the code; it has not been observed on a servo. The URDF limits
each servo to 25% torque to protect the servo horns and the printed parts. After
a servo reboot or a power loss, the servos run at 100% torque, and nothing
reports it.

## Reproduction

Do one of these, then turn the torque on and read `Max_PWM` from the RAM of a
servo. It is 1023 instead of 255.

- Reboot the servos from the gamepad.
- Replace the main battery while the computer runs on its own supply.
- Start the control service before the servos have power. The log still reports
  the limit as set.

## Root cause

- The hardware interface wrote the limits only in `on_configure`.
- The servo keeps the limits in RAM. It loads the RAM from its EEPROM when it
  starts, and the EEPROM has the default of 1023.
- A RAM write returns no error when no servo is there, and nothing read the
  value back.

## Fix

The hardware interface checks the torque limit each time the torque of a servo
is turned on, sets it when it is wrong, and reads it back. The torque stays off
until the servo confirms the limit. A servo that does not confirm it is tried
again after one second. It does not stop the other servos from turning on, but
each retry delays their next command by up to two reply timeouts. A servo that
is turned on late gets one second to catch up with its goal.

One case remains: a servo that loses its power for a moment while its torque is
on. The position commands that follow do not turn the torque on, so by the
datasheet that servo stays limp until the torque is turned off and on again,
which sets the limit.

## Key references

- `packages/runtime/drqp_control/src/a1_16_hardware_interface.cpp@a1_16_hardware_interface.applyServoLimits`
- `packages/runtime/drqp_control/test/test_a1_16_hardware_interface_unit.cpp@A1_16HardwareInterfaceTorqueLimit`
