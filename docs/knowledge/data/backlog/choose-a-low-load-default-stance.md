---
type: task
description: The default stance is too wide on the robot and loads the servo horns too much, so choose one with an almost vertical tibia, low horn torque, and no contact between the tibia servo and its bracket.
stage: pending
priority: high
created: 2026-12-30
sources:
- id: stance
  resource: packages/runtime/drqp_brain/drqp_brain/walk_controller.py
- id: brain
  resource: packages/runtime/drqp_brain/drqp_brain/brain_node.py
- id: leg
  resource: packages/runtime/drqp_control/urdf/leg.urdf.xacro
- id: servos
  resource: packages/runtime/drqp_control/urdf/ros2_control.urdf.xacro
- id: raised
  resource: https://github.com/Dr-QP/Dr.QP/pull/850
- id: reverted
  resource: https://github.com/Dr-QP/Dr.QP/pull/866
---

# Choose a default stance with a low load on the servo horns

The servo horns are the weakest parts of the robot, and they keep breaking. The
default stance (femur −15°, tibia 110° in the angles of `HexapodModel`) was
tried on the robot: it is much too wide, the steps look wrong, and the tibia
seems to be at about 45° to the ground.

The angle of the tibia is the angle between the ground and the printed part that
ends in the foot. It is not the angle of the servo that holds this part.

## Requirements

- The printed part of the tibia is more or less vertical.
- The torque on the horns is as low as possible, standing, walking and standing
  up.
- The tibia servo stays clear of the F1 bracket, with a gap of at least 1 mm. It
  [touches at 104°](../archive/next-release/bugs/tibia-servo-touches-f1.md), and
  the limit of 98° leaves 1.1 mm.
- `max_torque` of the servos stays at 0.25. It protects the printed parts when
  the software has a bug. A robot that sags is better than a broken one.

## What is known

A quasi-static simulation of `WalkController` gives these peaks for the tripod
gait at the step length of 100 mm. It has no friction and no servo dynamics.
"Foot" is the distance from the femur horn to the foot, seen from above.

| Femur, tibia | Limit | Height | Foot  | Femur horn | Tibia horn | Slowest direction |
| ------------ | ----- | ------ | ----- | ---------- | ---------- | ----------------- |
| −15°, 110°   | 98°   | 105 mm | 53 mm | 0.68 N·m   | 0.76 N·m   | 100 %             |
| −35°, 130°   | 110°  | 85 mm  | 44 mm | 0.57 N·m   | 0.53 N·m   | 63 %              |
| −20°, 120°   | 98°   | 98 mm  | 41 mm | 0.53 N·m   | 0.57 N·m   | 55 %              |

"Slowest direction" is the part of the commanded speed that the joint limits
allow in the worst direction. Below 100 %, the steps are shorter there, which
can lower the peaks, so the rows do not compare equal steps.

- **−35°, 130°** is the stance before #850. It needs the limit of 110°, where
  the servo and the bracket overlap by 1.5 mm. With a limit up to 104° it
  stands, but it cannot step, because lifting a foot straight up by 10 mm takes
  about 105°.
- **−20°, 120°** has the lowest load on the femur horn of the three. It has not
  been on the robot.
- **The owner prefers −35°, 112° in renders**, where the printed part is
  vertical, with the body a little higher. Femur −28° and tibia 105° do that:
  the body is at 89 mm, the middle feet are 484 mm apart, and every direction
  gets the full step of 100 mm within the limit of 98°. The price is the femur
  horn, with a peak of 0.99 N·m in the tripod gait. Steps of 60 mm and turns of
  27° lower it to 0.95 N·m, and to 0.81 N·m in the wave gait. Standing takes
  0.38 N·m.
- Feet further in lower the load on the femur horn, but raise it on the tibia
  horn. Femur 0° and tibia 110° give 0.44 and 1.12 N·m.
- The angle of the printed part to the ground is femur + tibia + 13°, along the
  line from its servo mount to the foot. Above 90°, the foot is closer to the
  body than the mount. So −15°, 110° and −35°, 130° both give 108°, and −20°,
  120° gives 113°. In the model, the foot leans inwards in all three.
- A vertical printed part needs femur + tibia = 77°, which moves the feet out.
  With steps of 60 mm, −20°, 97° has the feet at 90 mm and a peak of 1.02 N·m on
  the femur horn, and −35°, 112° has them at 82 mm and 0.94 N·m. Thus, in the
  model, a vertical printed part and a low load on the femur horn are in
  conflict.
- Walking and turning at the same time loads the femur horn more than the table
  shows: 0.87 N·m in the stance −15°, 110°.

## Work

1. Read `/joint_states` while the robot stands on the floor, and take a photo
   from the side. In the stance −15°, 110°, the femurs should read about −0.49
   rad and the tibias about 1.35 rad. In that pose the foot leans inwards, 18°
   from vertical. A printed part at 45° does not agree with that, in either
   direction. If the readings are different, the servos do not reach their
   targets. If they are the same, look for a difference between the model and
   the robot.
2. Find out which horns break most: coxa, femur or tibia. That decides how to
   share the load between the femur and the tibia.
3. Choose the stance, the step length and the turning rate together. Steps of 60
   mm lower the peak on the tibia horn from 0.76 to 0.46 N·m in the stance −15°,
   110°.
4. Change the stand-up move. Now the feet touch the floor about 120 mm from the
   femur horn and slide inwards under the full weight. With the tibia folded to
   125° first, they touch at about 96 mm.
5. If the steps are too short, move the foot outwards while it is in the air.
   Then the femur does the lift, and the tibia does not bend further.

## Done when

- The robot stands, walks and turns on the floor in the new stance, and the
  owner accepts how it looks.
- A test checks that every gait can step in every direction within the joint
  limits.
