---
type: plan
description: Rebuild the robot's printed parts from the Fusion design as CAD code, check them against the robot model, and use their meshes in it.
created: 2026-12-29
release: internal
sources:
- id: rules
  resource: cad/AGENTS.md
- id: guide
  resource: docs/source/Howto/fusion-mcp.md
- id: leg
  resource: packages/runtime/drqp_control/urdf/leg.urdf.xacro
- id: body
  resource: packages/runtime/drqp_control/urdf/body.urdf.xacro
- id: robot
  resource: packages/runtime/drqp_control/urdf/drqp.urdf.xacro
- id: fusion
  resource: Fusion project "Dr.QP", design "All in one Rpi5" version 16 and the files it links to
---

# Rebuild the robot in CAD code

## Context

The robot's printed parts are to be [CAD code](../architecture/cad-as-code.md).
The servo and F3 are done. The other parts exist only in Fusion, and the robot
model loads meshes that no code in this repository builds.

When this plan is done, `cad/` builds every part of the legs, the body, and the
Raspberry Pi 5 deck, and assembles them into the robot. The robot model loads
meshes that this code exports.

## Approach

### Parts to build

`All in one Rpi5` is the main assembly. These are the parts to rebuild from it,
with the volume and the bounding box they have in Fusion. To open a file, call
`fusion_mcp_execute` with `featureType` set to `document` and this `object`:
`{"operation": "open", "fileId": "<ID>"}`. All IDs start with
`urn:adsk.wipprod:dm.lineage:`. [The Fusion
guide](../../../source/Howto/fusion-mcp.md) has the setup and the rules for
reading a design.

| Part                  | Count | Fusion file, and component           | Volume, mm³ | Size, mm            | What Fusion holds                     |
| --------------------- | ----- | ------------------------------------ | ----------- | ------------------- | ------------------------------------- |
| F2                    | 12    | F2                                   | 7336.3      | 25 × 37.5 × 48.5    | Shape only                            |
| F1                    | 6     | F1                                   | 7784.5      | 38.5 × 34 × 48      | Shape only, 1 dimension               |
| Tibia, first half     | 6     | Tibia, `Printable`                   | 11764.4     | 128.6 × 55.1 × 20.5 | 4 sketches, 14 dimensions             |
| Tibia, second half    | 6     | Tibia, `Printable Top`               | 11563.0     | 128.6 × 55.1 × 17.5 | 1 sketch, 1 dimension                 |
| Bottom plate          | 1     | Main, `Bottom Plate`                 | 126316.2    | 243.7 × 7.5 × 186   | 3 sketches, 20 dimensions             |
| Top plate             | 1     | Main, `TopPlate`                     | 123674.4    | 243.7 × 7.5 × 186   | 2 sketches, 13 dimensions             |
| Head                  | 1     | Main, `Head`                         | 15300.7     | 36.9 × 41 × 51.6    | 8 sketches, 18 dimensions             |
| Head horn             | 2     | Main, `Head`, mirrored               | 286.8       | 24.6 × 17.6 × 17    | In the sketches of the head           |
| Deck standoff         | 1     | Main, `Top plate standoff + battery` | 19332.9     | 214.5 × 12 × 127.9  | 3 sketches, 3 dimensions              |
| Raspberry Pi 5 deck   | 1     | Main, `Pi5top`                       | 19347.1     | 184.5 × 2.6 × 127.9 | 1 sketch, 5 dimensions                |
| Front inner plate     | 1     | Main, `Plate`                        | 16681.3     | 74.8 × 7 × 130.2    | 2 sketches, 7 dimensions              |
| Back inner plate      | 1     | Main, `Back mounting plate`          | 16494.2     | 74.8 × 5 × 130.2    | 2 sketches, 3 dimensions              |
| Battery holder, back  | 1     | Pi, `BatteryHolder`, `Back`          | 35714.1     | 65 × 85 × 27.7      | 7 sketches, 32 dimensions, parameters |
| Battery holder, front | 1     | Pi, `BatteryHolder`, `Front`         | 7331.2      | 65 × 15 × 25.4      | In the sketches of the holder         |
| Lock receiver         | 2     | Pi, `LockReciever`, mirrored         | 592.0       | 10.5 × 24 × 9       | 2 sketches, 4 dimensions, parameters  |

| File                     | ID                       |
| ------------------------ | ------------------------ |
| Main, `All in one Rpi5`  | `5W2-7976TbebZz8tUK2w-A` |
| F1, `F1-printable`       | `1LOaK6rTTzy7MHdnNlbNRw` |
| F2                       | `N5dxp-nRQ-OgVgO-3Ji29Q` |
| Tibia, `Tibia Assembled` | `v4fYx8S7SBGLa_P2gfAanA` |
| Pi, `RPi5 Assembly`      | `ji9kbgrPToGed1Q9TMLVzg` |
| Raspberry Pi 5, `RP 5`   | `bP8zrFSDSUKGcUReEyQpxw` |

Sizes are along X, Y, and Z of the component. For the tibia halves, these are
not the axes of the leg.

The parameters of the Pi file are `bolt_head_diam` 4.7 mm, `bolt_height` 2.3 mm,
`battery_inner_slide_len` 3 mm, `battery_holder_top_wall` 0.2 mm, `end_grid` 1
mm, `battery_holder_length` 93 mm + 2 × `end_grid`, `lock_width` 10 mm, and
`lock_height` 3 mm.

### F1 and F2

Both brackets hold a servo between two arms. They share this interface, in the
frame of their mesh: the origin is on the servo axis, and the axis is Z.

- The arms are 3 mm thick, with their inner faces at Z = ±21 mm. One rests on
  the horn, whose face is at the same height. The back of the servo ends at Z =
  −19 mm, which leaves a gap of 2 mm to the other arm, for the idler.
- The end of each arm is round, with a radius of 11 mm around the axis. It has a
  hole of 8 mm on the axis, and 4 screw holes on a circle with a radius of 8 mm.
  The screw heads sink in from the outside.
- The plate has the hole pattern of F3, with a pitch of 8 mm, and four more
  holes at the corners, 16 mm from the center along Z.

They differ in where the plate is:

| Bracket | Outer face of the plate | Center of the hole pattern |
| ------- | ----------------------- | -------------------------- |
| F1      | Y = −23 mm              | X = 15 mm                  |
| F2      | Y = −26.5 mm            | X = 0                      |

In Fusion the screw holes are 2.6 mm in F1, 2.8 mm in F3, and 2.0 mm in F2,
which has no print allowance. All brackets take the allowances for M2 screws
that F3 already uses. They are in `cad/m2_hardware.py`.

### Where Fusion and the robot model disagree

**Leg lengths: the robot model wins**, because the kinematics are built on it.
In Fusion the leg sits 0.42 mm above the middle of the body. The model has it in
the middle.

**Shape of F1 and F3: the Fusion files win** over the meshes of the model. F1 is
48 mm wide, not 48.5 mm, and F3 is 8.5 mm high, not 9 mm.

**Camera: they agree.** The lens hole in `Head` is at the height of the camera
link, 18.5 mm above the bottom of the body. The link is 0.24 mm in front of the
head.

These lengths of the model have to hold: F2 to F2 53 mm, servo axis to F3 41.5
mm, F3 to the axis of F1 23 mm and −15 mm, and servo axis to the tibia 32.5 mm.
The coxa axes are at (±116.92, ±63.87) mm with a yaw of 45° or 135°, and at (0,
±103) mm.

### How each part is built

Each part follows `cad/AGENTS.md`: three versions, named parameters, connectors,
and tests for holes, joints, and overlap. In addition:

- **Measuring:** read a file through the Fusion server, with read-only scripts.
  Sketch dimensions give the parameters. Where there are none, take them from
  the faces of the body.
- **Match with Fusion:** the high-fidelity version has the bounding box of the
  Fusion body within 0.1 mm, and its volume within 1 %. A deliberate difference,
  such as the screw holes of F2, is named in the docstring of the file. The
  docstring also explains any larger deviation.
- **Body parts** share one frame: the origin at the center of the lower face of
  the bottom plate, X to the head, Z up. A Fusion point (x, y, z) is (−x, z, y)
  there. It is the frame of `body-collision.stl`.
- **One solid per part:** the horns of the head and the two sides of the battery
  holder are parts of their own.

`cad/robot.py` joins the parts through their connectors, for one leg and for the
body. It exports the meshes of the robot model: the low-fidelity version for the
visual, and the collision version for the contact. The two halves of the tibia
become one mesh, as do the bottom plate, the top plate, and the head.

### Order

Tasks 1 to 7 each end in a pull request of their own. Tasks 1 to 3 build the
leg, and tasks 4 to 7 the body. The two groups do not depend on each other.
Tasks 8 to 11 need all of them.

### What the robot has

The main assembly also holds parts that are not on the robot. The maintainer
turned them off: a part is on the robot when it is visible in version 16. On the
robot are `Head`, `Top plate standoff + battery`, `Pi5top`, `Plate`, and
`Back mounting plate`. Not on it are `HeadPlate`, `Top plate standoff`,
`Top comps plate`, and `Inner components plate`.

`Plate` carries the Motors Board. The main assembly shows an Arduino Uno in its
place, which is not on the robot. The Motors Board now does only the level
conversion for the one serial line that drives all 18 servos. Its own model is
the Fusion document `Motors board`, a board of 100 × 80 × 1.5 mm.

Two placements in the main assembly are wrong. Do not take positions from them:

- **Tibia:** it is out of place in five of the legs. Only `Leg:1` has all its
  parts together.
- **Raspberry Pi 5 stack:** the batteries and the UPS board are out of place.
  Take their positions from `RPi5 Assembly`.

## Implementation Steps

### Task 1: F2 is CAD code

**Files:** `cad/f2.py`, `cad/m2_hardware.py`, `cad/f3.py`,
`cad/tests/test_parts.py`

Write the tests first: the holes of both arms and of the plate, F2 and the servo
without overlap over the travel of the coxa and the femur, and two joined F2.

- [x] `cad/f2.py` exports F2, and `part_io.check()` passes for it.
  - **Evidence:** commit 136dfd4,
    `cad/tests/test_parts.py@test_all_versions_match_the_specification`.
- [x] F2 turns around the coxa servo without overlap, from −90° to 90°, as the
  joint in the URDF.
  - **Evidence:** commit 136dfd4,
    `cad/tests/test_parts.py@test_servo_turns_in_f2_without_overlap`.
- [x] The femur servo turns in F2 without overlap, from −98° to 90°, as the
  joint in the URDF.
  - **Evidence:** commit 136dfd4,
    `cad/tests/test_parts.py@test_servo_turns_in_f2_without_overlap`.
- [x] Two F2 joined at their plates have their axes 53 mm apart and at a right
  angle, as in the URDF.
  - **Evidence:** commit 136dfd4,
    `cad/tests/test_parts.py@test_joined_f2_brackets_match_the_robot_model`.
- [x] F3 takes the M2 allowances from the shared file.
  - **Evidence:** commit 136dfd4,
    `cad/tests/test_parts.py@test_f3_uses_the_shared_m2_allowances`.
- [x] The volume of F3 is unchanged.
  - **Evidence:** commit 136dfd4,
    `cad/tests/test_parts.py@test_all_versions_match_the_specification`.

### Task 2: F1 is CAD code

**Files:** `cad/f1.py`, `cad/horn_bracket.py` (what F1 and F2 share),
`cad/f2.py`, `cad/tests/test_parts.py`

Write first: `test_f1_axis_matches_the_urdf`, which joins F1 to F3 and compares
the offset.

- [x] `cad/f1.py` exports F1, and `part_io.check()` passes for it.
  - **Evidence:** commit 7464bf5,
    `cad/tests/test_parts.py@test_all_versions_match_the_specification`.
- [x] F1 joined to the plate of F3 has its axis at the offset in the URDF.
  - **Evidence:** commit 7464bf5,
    `cad/tests/test_parts.py@test_f1_axis_matches_the_urdf`.
- [x] The tibia servo turns in F1 without overlap, from −80° to 104°. The joint
  in the URDF goes on to 110°, where [the servo touches
  F1](../bugs/tibia-servo-touches-f1.md).
  - **Evidence:** commit 7464bf5,
    `cad/tests/test_parts.py@test_servo_turns_in_its_bracket_without_overlap`.

### Task 3: The tibia is CAD code

**Files:** `cad/tibia.py`, `cad/tests/test_parts.py`

Write first: `test_tibia_offset_matches_the_urdf`, which joins the tibia to the
servo and compares the offset.

- [x] `cad/tibia.py` exports both halves, and `part_io.check()` passes for each.
  - **Evidence:** commit b9bed5b,
    `cad/tests/test_parts.py@test_all_versions_match_the_specification`.
- [x] The halves join without overlap.
  - **Evidence:** commit b9bed5b,
    `cad/tests/test_parts.py@test_tibia_halves_join_without_overlap`.
- [x] The screw holes of the joined halves line up.
  - **Evidence:** commit b9bed5b,
    `cad/tests/test_parts.py@test_tibia_screws_pass_through_both_halves`.
- [x] The joined tibia holds the servo at the offset in the URDF. There is no
  overlap when each plate bends by 1 mm, because [the tibia is narrower than its
  servo](../bugs/tibia-is-narrower-than-its-servo.md).
  - **Evidence:** commit b9bed5b,
    `cad/tests/test_parts.py@test_tibia_holds_the_servo`.
- [x] The tip of the tibia is within 1 mm of the foot link in the URDF.
  - **Evidence:** commit b9bed5b,
    `cad/tests/test_parts.py@test_tibia_tip_is_at_the_foot_link`.

### Task 4: The bottom and top plates are CAD code

**Files:** `cad/body_plates.py`, `cad/tests/test_parts.py`

Write first: `test_coxa_servos_match_the_urdf`, which compares the six servo
connectors with the coxa axes.

- [x] `cad/body_plates.py` exports both plates, and `part_io.check()` passes for
  each.
  - **Evidence:** `uv run --only-group cad pytest cad/tests`: 76 passed. Bottom
    126 364.5 mm³ (Fusion 126 316.2), top 123 734.5 mm³ (Fusion 123 674.4).
- [x] Each plate has six connectors for the coxa servos, at the positions and
  yaw angles in the URDF.
  - **Evidence:** `test_coxa_servos_match_the_urdf` passes for both plates.
- [x] Six servos fit between the plates without overlap.
  - **Evidence:** `test_servo_and_f2_fit_between_the_body_plates` passes for
    each leg.

### Task 5: The head is CAD code

**Files:** `cad/head.py`, `cad/tests/test_parts.py`

Write first: `test_head_fits_the_plates`, which joins the head to both plates
and looks for overlap.

- [x] `cad/head.py` exports the head and one horn for each side, and
  `part_io.check()` passes for each.
  - **Evidence:** `uv run --only-group cad python cad/head.py` exports all
    three. Head 15 304.2 mm³ (Fusion 15 300.7), each horn 286.7 mm³ (Fusion
    286.8).
- [x] The head joins both plates without overlap.
  - **Evidence:** `test_head_fits_the_plates` passes.
- [x] The head has a connector for the camera, at the lens hole in Fusion. A
  test finds it at the camera link in the URDF, within 0.5 mm along X.
  - **Evidence:** `test_camera_looks_out_where_the_urdf_has_it` passes.

### Task 6: The Raspberry Pi 5 deck is CAD code

**Files:** `cad/pi5_deck.py`, `cad/tests/test_parts.py`

Write first: `test_deck_stacks_on_the_top_plate`, which joins the parts and
looks for overlap.

- [x] `cad/pi5_deck.py` exports the standoff, the deck, and both sides of the
  battery holder, and `part_io.check()` passes for each. The lock receivers are
  part of the back side: in Fusion they reach 0.5 mm into its wall.
  - **Evidence:** `uv run --only-group cad python cad/pi5_deck.py` exports all
    four, within 0.5 % of the volumes in Fusion.
- [x] Standoff, deck, and battery holder stack on the top plate without overlap.
  - **Evidence:** `test_deck_stacks_on_the_top_plate` and
    `test_battery_holder_halves_plug_together` pass.
- [x] The mounting holes for the Raspberry Pi 5 have its pattern of 58 × 49 mm,
  at the place of the holes in Fusion.
  - **Evidence:** `test_deck_holes_are_in_place` passes. The holes are within
    0.05 mm of those in Fusion.

### Task 7: The inner plates are CAD code

**Files:** `cad/inner_plates.py`, `cad/tests/test_parts.py`

Write first: `test_inner_plates_fit_the_bottom_plate`, which joins both plates
to the bottom plate and looks for overlap.

- [x] `cad/inner_plates.py` exports both plates, and `part_io.check()` passes
  for each.
  - **Evidence:** `uv run --only-group cad python cad/inner_plates.py` exports
    both. Front 16 682.0 mm³ (Fusion 16 681.3), back 16 494.4 mm³ (Fusion 16
    494.2).
- [x] Both plates sit on the bottom plate without overlap.
  - **Evidence:** `test_inner_plates_fit_the_bottom_plate` passes.
- [x] The screw holes of both plates line up with the bottom plate.
  - **Evidence:** `test_inner_plate_holes_are_in_place` passes, at the holes of
    the bottom plate.
- [x] The holes of the front plate match those of `Plate` in Fusion. The model
  of the Motors Board has no mounting holes to compare them with.
  - **Evidence:** `test_inner_plate_holes_are_in_place` passes. The four pegs
    have the hole pattern of an Arduino Uno.

### Task 8: The assembled robot exports the meshes of the robot model

**Files:** `cad/robot.py`, `cad/tests/test_robot.py`

- [x] `test_leg_matches_the_urdf` joins one leg and finds each link of the leg
  at its place in the URDF.
  - **Evidence:** passes for three legs, two of them with the joints turned.
- [x] `test_neutral_robot_does_not_overlap` finds no overlap between the parts
  of the assembled robot with all joints at zero.
  - **Evidence:** passes for all 65 parts. It skips the tibia servos in their
    tibias, because [the tibia is narrower than its
    servo](../bugs/tibia-is-narrower-than-its-servo.md).
- [x] `test_meshes_fit_the_urdf_frames` exports the meshes to a temporary
  folder, and finds each in the frame and in the metres that the URDF expects.
  - **Evidence:** passes for all twelve meshes.

### Task 9: The robot model uses the exported meshes

**Files:** `packages/runtime/drqp_control/meshes/`,
`packages/runtime/drqp_control/urdf/leg.urdf.xacro`,
`packages/runtime/drqp_control/urdf/body.urdf.xacro`,
`packages/runtime/drqp_control/urdf/mass_properties.xacro`,
`packages/runtime/drqp_control/test/test_urdf.py`, `cad/tests/test_robot.py`

The joint origins do not change. The masses, centers of mass, and inertias of
the printed leg parts follow the high-fidelity versions. The total mass stays as
weighed.

- [x] The visual and collision meshes of the servo, F1, F2, F3, the tibia, and
  the body come from `cad/robot.py`.
  - **Evidence:** `test_committed_meshes_are_up_to_date` passes: it compares the
    committed meshes with a new export.
- [x] `test_leg_masses_match_the_urdf` in `cad/tests/test_robot.py`, written
  first, compares the mass and the inertia of F1, F2, F3, and the tibia in the
  URDF with the CAD parts.
  - **Evidence:** the test passes for the four parts, the center of mass of each
    link included.
- [x] `test_leg_inertial_matches_mesh` expects the centers of mass of the CAD
  parts.
  - **Evidence:** the expected values in `test_urdf.py` are those that
    `test_leg_masses_match_the_urdf` compares with the CAD parts.
- [x] Body meshes that no file refers to are deleted.
  - **Evidence:** `body-complex.stl`, `body-simple.stl` and
    `body-with-servos.stl` are deleted; `git grep` finds no reference to them.

### Task 10: The simulated robot works with the new meshes

**Closed by:** the CI job that builds and tests the ROS 2 workspace, on the pull
request of task 9.

- [x] The tests of `drqp_control`, `drqp_moveit`, and `drqp_gazebo` pass with
  the new meshes.
  - **Evidence:** CI run 52498961099 of pull request #840: the jobs that build
    and test the ROS 2 workspace pass on amd64 and arm64.

### Task 11: The robot is assembled in Onshape

**Closed by:** a session with the Onshape API key, in the `Dr.QP Robot`
document.

- [x] Every part of the plan is in the document, with its connectors.
  - **Evidence:** Onshape API check of the exports from commit `a2ee629` (pull
    request #840): each of the 17 parts has a Part Studio with one solid, and
    every new connector feature is OK.
- [x] The assembly mates one leg and the body through connectors, without
  errors.
  - **Evidence:** Onshape API check of the same exports: the assembly `Robot`
    has 20 instances and 19 mates, and the state of every mate is OK. The
    transform of every instance is the one from `cad/robot.py`.

## Spec changes

None — no behavioral change. The robot keeps its joints, link lengths, and total
mass. Contact in the simulation changes slightly, with the new collision shapes.

## Acceptance

### Scenario: The CAD leg is the leg the robot walks with

- **GIVEN** the CAD parts of one leg
- **WHEN** they are joined through their connectors
- **THEN** every link sits where the URDF has it, within 0.01 mm
- **Test:** `cad/tests/test_robot.py@test_leg_matches_the_urdf`

### Scenario: The parts fit together

- **GIVEN** the high-fidelity version of every part
- **WHEN** the robot is assembled with all joints at zero
- **THEN** no two parts overlap, except each tibia servo and its own tibia,
  which [bends around it](../bugs/tibia-is-narrower-than-its-servo.md)
- **Test:** `cad/tests/test_robot.py@test_neutral_robot_does_not_overlap`

### Scenario: The robot model shows the CAD parts

- **GIVEN** the exported meshes
- **WHEN** the URDF loads them
- **THEN** each appears in metres, in the frame its URDF origin expects, with
  the size of its CAD part
- **Test:** `cad/tests/test_robot.py@test_meshes_fit_the_urdf_frames`

## Verification

- `uv run --only-group cad pytest cad/tests` passes.
- `uv run --only-group cad python cad/robot.py` exports the meshes.

## Out of scope

- Improving the design. The rebuilt parts have the shape of the printed ones,
  apart from the shared screw allowances.
- Models of bought parts other than the servo. Boards, batteries, and the camera
  appear only through the holes and connectors they need.
- The idler between servo and bracket. It is not in the main assembly.
- The parts that are not on the robot, and the brackets F4 to F10.
- The black pads on the feet. The robot has them, but the Fusion design does
  not.
- Test prints.

## Key references

Verified anchor points (line numbers as of 2026-12-29):

- `cad/m2_hardware.py:8` — the shared M2 allowances
- `cad/a1_16.py:136` — `CONNECTORS` of the servo
- `cad/part_io.py:44` — `CadPart`, with its three versions
- `cad/part_io.py:165` — `check()`
- `cad/tests/test_parts.py:25` — `PARTS`
- `cad/AGENTS.md:99` — `## Three Versions of Every Part`
- `packages/runtime/drqp_control/urdf/leg.urdf.xacro:62` — F2 to F2
- `packages/runtime/drqp_control/urdf/leg.urdf.xacro:122` — servo axis to F3
- `packages/runtime/drqp_control/urdf/leg.urdf.xacro:149` — F3 to F1
- `packages/runtime/drqp_control/urdf/leg.urdf.xacro:209` — servo axis to tibia
- `packages/runtime/drqp_control/urdf/leg.urdf.xacro:235` — the foot link
- `packages/runtime/drqp_control/urdf/drqp.urdf.xacro:16` — the six coxa axes
- `packages/runtime/drqp_control/urdf/body.urdf.xacro:13` — the body mesh
- `packages/runtime/drqp_control/urdf/mass_properties.xacro:9` — masses of the
  printed leg parts
- `packages/runtime/drqp_control/test/test_urdf.py:108` —
  `test_leg_inertial_matches_mesh`
