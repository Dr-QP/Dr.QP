---
type: guide
description: How to record the serial exchanges that the servo driver tests replay, after a change to the bytes sent to a servo.
sources:
- id: factory
  resource: packages/runtime/drqp_serial/src/SerialFactory.cpp
- id: tests
  resource: packages/runtime/drqp_a1_16_driver/test/TestXYZrobotServo.cpp
---

# Record the serial exchanges of the servo tests

The tests of `drqp_a1_16_driver` replay exchanges recorded from real A1-16
servos, so they check the exact bytes on the wire without hardware. A change to
the framing or to the bytes of a command makes the replay fail until the
recordings are made again.

1. Connect the two servos that
   `packages/runtime/drqp_a1_16_driver/test/TestXYZrobotServo.cpp@kTestServoIds`
   names. The tests move both of them. For servos on another host, run the
   ser2net container of `scripts/ser2net/` there.
2. Build the package:
   `scripts/with-ros-env.sh python3 -m colcon build --packages-up-to drqp_a1_16_driver`.
3. Run the `drqp_a1_16_driver_tests` executable from the build tree with
   `--use-real-hardware`. `--device` selects the port: a path such as
   `/dev/ttySC0`, or `<host>:<port>` for ser2net. `--help` lists the other
   options.
4. The run writes the files in
   `packages/runtime/drqp_a1_16_driver/test/test_data/`. Review their diff. The
   replies hold values measured on the servos, and the number of position polls
   can vary. Apart from repeated polls, the request bytes should differ only for
   the commands that the change is about.
5. Run the tests again without `--use-real-hardware`, and commit the recordings
   with the change.

A recording holds requests from the host and their replies. It cannot hold
output that a servo sends unasked.

`packages/runtime/drqp_serial/src/SerialFactory.cpp@makeSerialForDevice` gives
the device addresses that record and replay outside these tests.
