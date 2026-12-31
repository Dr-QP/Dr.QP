---
type: as-built
description: The ROS 2 software that runs on the robot, from the gamepad to the servo bus, and the containers that hold it.
sources:
- id: brain
  resource: packages/runtime/drqp_brain/drqp_brain/brain_node.py
- id: bringup
  resource: packages/runtime/drqp_brain/launch/bringup.launch.py
- id: ansible
  resource: docker/ros/ansible/playbooks/100_startup_service.yml
- id: baseline
  resource: docs/source/Dev/roadmap/01-baseline.md
---

# Robot runtime as built

The robot runtime is a layered teleop pipeline on the Raspberry Pi. Its nodes
talk through topics and actions. The kinematics and the servo libraries run
inside the process that calls them.
`docs/source/Dev/roadmap/01-baseline.md#what-drqp-does-today` has the diagram.
Gazebo runs the same brain and controllers in place of the hardware layers.

## Parts

- **Input:** `packages/runtime/drqp_joy/src/game_controller.cpp` publishes the
  gamepad.
- **Translation:**
  `packages/runtime/drqp_brain/drqp_brain/joystick_translator_node.py@JoystickTranslatorNode`
  turns it into semantic commands and lifecycle events.
- **Lifecycle:**
  `packages/runtime/drqp_brain/drqp_brain/robot_state/robot_state_machine.py@RobotStateMachine`
  owns the state of the robot, apart from locomotion.
- **Locomotion:**
  `packages/runtime/drqp_brain/drqp_brain/brain_node.py@HexapodBrain` runs the
  gait, the inverse kinematics, and the balance, and publishes short trajectory
  windows.
- **Kinematics:**
  `packages/runtime/drqp_brain/drqp_brain/locomotion_kinematics.py@AnalyticLocomotionKinematics`,
  with the MoveIt planning scene in the same process for the self-collision
  check.
- **Hardware:** `packages/runtime/drqp_control/src/a1_16_hardware_interface.cpp`
  is the ros2_control plugin, on top of `drqp_a1_16_driver` and `drqp_serial`.
- **Instance guard:**
  `packages/runtime/drqp_brain/drqp_brain/instance_guard.py@domain_instance_guard`
  allows one instance of a node for each ROS domain, among the processes that
  share a ROS home directory. Only the brain also checks the ROS graph.
- **Containers:**
  `docker/ros/ansible/playbooks/100_startup_service.yml › "control_service_name:"`
  and
  `docker/ros/ansible/playbooks/100_startup_service.yml › "joystick_service_name:"`
  run the same deploy image. The comment at the top of the playbook gives the
  reasons for two containers, for their user, and for the shared memory.

## Constraints

- A node that has to run together with the gamepad is placed in one of the two
  containers on purpose.
- A servo keeps its torque limit in RAM and returns to full torque after each
  reboot or power loss. So
  `packages/runtime/drqp_control/src/a1_16_hardware_interface.cpp@applyServoLimits`
  runs each time the torque of a servo is turned on, and the torque stays off
  until the servo confirms the limit.

## Decisions

- [The effort interface carries the servo power
  mode](../adr/0001-effort-interface-carries-the-servo-power-mode.md)
- [Gait phase advances by wall
  time](../adr/0002-gait-phase-advances-by-wall-time.md)
- [Balance mode does not walk](../adr/0005-balance-mode-does-not-walk.md)
