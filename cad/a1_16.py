"""
XYZrobot A1-16 smart servo.

A simplified model for fitting brackets: the outline, the mounting holes and
the output horn are accurate; ribs, connectors and cover screws are left out.
Dimensions come from the drawing and the 3D model of the manufacturer, linked at
https://www.pololu.com/product/3400/resources.

The original servo has four hooks on its back that hold the cables. The servos
of Dr.QP have them cut off, so the designs use the model without them. Pass
`cable_hooks=True` for the original.

Frame: the origin is on the output axis, halfway between the mounting faces.
Z points out of the horn, and the body extends towards -Y.
"""

from build123d import (
    Align,
    BuildPart,
    BuildSketch,
    Cylinder,
    extrude,
    GridLocations,
    Location,
    Locations,
    Mode,
    Part,
    Plane,
    PolarLocations,
    Polygon,
    RegularPolygon,
)
from part_io import add_box, CadPart, export

# Body
FRONT_Y = 11.5
CORE_HALF_WIDTH = 12.5
CORE_REAR_Y = -35.5
CORNER_CHAMFER = 3.5
FACE_Z = 16.0  # mounting faces of the brackets, on both sides

# The flanges are the thicker ends of the body that hold the mounting holes.
FLANGE_INNER_Z = 11.0
FLANGE_BODY_HALF_WIDTH = 13.0
FLANGE_REAR_Y = -37.0
FLANGE_HALF_WIDTH = 16.0
FLANGE_Y = (-35.0, -2.5)
REAR_BOSS_X = (4.8, 11.3)
REAR_Y = -38.5

# Mounting holes, clearance for M2
MOUNT_HOLE_DIAMETER = 2.1
SIDE_HOLE_X = 13.5
SIDE_HOLE_FIRST_Y = -6.5
SIDE_HOLE_PITCH = 8.0
SIDE_HOLE_COUNT = 4
REAR_HOLE_X = 8.0
REAR_HOLE_Y = -36.0

# Output horn, with M2 threads
HORN_RADIUS = 11.0
HORN_TOP_Z = 21.0
HORN_HOLE_CIRCLE_RADIUS = 8.0
HORN_HOLE_COUNT = 4
HORN_HOLE_DIAMETER = 2.0
HORN_HOLE_DEPTH = 4.0

# Cover on the horn side
COVER_HALF_WIDTH = 10.0
COVER_Y = (-32.7, -12.0)
COVER_TOP_Z = 18.0

# Passive pivot and connector housing on the back, with an M3 thread
BACK_Z = -19.0
PIVOT_RADIUS = 7.5
PIVOT_HOLE_DIAMETER = 3.0
PIVOT_HOLE_DEPTH = 5.0
HOUSING_Y = (-32.7, -17.0)

# Cable hooks on the back of the original: an arm on each side of the pivot, and
# a hook at each front corner. The cables run between the hooks and the body.
HOOK_Z = (-18.7, -17.4)
HOOK_ARM_X = 12.5
HOOK_ARM_HALF_WIDTH = 1.0
HOOK_CORNER_X = (4.0, 12.0)
HOOK_CORNER_POST_X = 10.5
HOOK_CORNER_Y = 8.0
HOOK_CORNER_CHAMFER = 2.0

COLLISION_HORN_SIDES = 8

# Where other parts attach
CONNECTORS = {
    # The turning axis, on the face of the horn
    'horn': Location((0, 0, HORN_TOP_Z)),
    # Between the four rear mounting holes, halfway between the mounting faces
    'rear_mount': Location((0, REAR_HOLE_Y, 0)),
}

VOLUME = 43_981.8  # mm^3
VOLUME_WITH_HOOKS = 44_085.0  # mm^3


def build_part(cable_hooks: bool = False) -> Part:
    """Build the servo, with the cable hooks of the original on request."""
    with BuildPart() as servo:
        _add_body(CORE_HALF_WIDTH, CORE_REAR_Y, (-FACE_Z, FACE_Z))
        for z in ((FLANGE_INNER_Z, FACE_Z), (-FACE_Z, -FLANGE_INNER_Z)):
            _add_body(FLANGE_BODY_HALF_WIDTH, FLANGE_REAR_Y, z)
            add_box((-FLANGE_HALF_WIDTH, FLANGE_HALF_WIDTH), FLANGE_Y, z)
            add_box(REAR_BOSS_X, (REAR_Y, CORE_REAR_Y), z)
            add_box((-REAR_BOSS_X[1], -REAR_BOSS_X[0]), (REAR_Y, CORE_REAR_Y), z)

        add_box((-COVER_HALF_WIDTH, COVER_HALF_WIDTH), COVER_Y, (FACE_Z, COVER_TOP_Z))
        add_box((-COVER_HALF_WIDTH, COVER_HALF_WIDTH), HOUSING_Y, (BACK_Z, -FACE_Z))
        with Locations((0, 0, FACE_Z)):
            Cylinder(
                HORN_RADIUS,
                HORN_TOP_Z - FACE_Z,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )
        with Locations((0, 0, BACK_Z)):
            Cylinder(
                PIVOT_RADIUS,
                -FACE_Z - BACK_Z,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )

        if cable_hooks:
            _add_cable_hooks()

        _cut_mounting_holes()
        with Locations((0, 0, HORN_TOP_Z)):
            with PolarLocations(HORN_HOLE_CIRCLE_RADIUS, HORN_HOLE_COUNT):
                Cylinder(
                    HORN_HOLE_DIAMETER / 2,
                    HORN_HOLE_DEPTH,
                    align=(Align.CENTER, Align.CENTER, Align.MAX),
                    mode=Mode.SUBTRACT,
                )
        with Locations((0, 0, BACK_Z)):
            Cylinder(
                PIVOT_HOLE_DIAMETER / 2,
                PIVOT_HOLE_DEPTH,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )
    return servo.part


def _add_body(half_width: float, rear_y: float, z: tuple[float, float]) -> None:
    """Add a block with chamfered front corners."""
    shoulder_y = FRONT_Y - CORNER_CHAMFER
    corner_x = half_width - CORNER_CHAMFER
    with BuildSketch(Plane.XY.offset(z[0])) as sketch:
        Polygon(
            (-half_width, rear_y),
            (half_width, rear_y),
            (half_width, shoulder_y),
            (corner_x, FRONT_Y),
            (-corner_x, FRONT_Y),
            (-half_width, shoulder_y),
            align=None,
        )
    extrude(sketch.sketch, amount=z[1] - z[0])


def _add_cable_hooks() -> None:
    add_box(
        (-HOOK_ARM_X, HOOK_ARM_X),
        (-HOOK_ARM_HALF_WIDTH, HOOK_ARM_HALF_WIDTH),
        HOOK_Z,
    )
    tip_x, outer_x = HOOK_CORNER_X
    # The posts join the hooks to the body.
    for inner_x, z in ((tip_x, HOOK_Z), (HOOK_CORNER_POST_X, (HOOK_Z[0], -FACE_Z))):
        profile = [
            (inner_x, HOOK_CORNER_Y),
            (outer_x, HOOK_CORNER_Y),
            (outer_x, FRONT_Y - HOOK_CORNER_CHAMFER),
        ]
        if inner_x < outer_x - HOOK_CORNER_CHAMFER:
            profile += [(outer_x - HOOK_CORNER_CHAMFER, FRONT_Y), (inner_x, FRONT_Y)]
        else:
            chamfer_y = FRONT_Y - HOOK_CORNER_CHAMFER + outer_x - inner_x
            profile += [(inner_x, chamfer_y)]
        with BuildSketch(Plane.XY.offset(z[0])) as sketch:
            Polygon(*profile, align=None)
            Polygon(*((-x, y) for x, y in reversed(profile)), align=None)
        extrude(sketch.sketch, amount=z[1] - z[0])


def _cut_mounting_holes() -> None:
    flange_center_z = (FLANGE_INNER_Z + FACE_Z) / 2
    side_center_y = SIDE_HOLE_FIRST_Y - SIDE_HOLE_PITCH * (SIDE_HOLE_COUNT - 1) / 2
    for z in (flange_center_z, -flange_center_z):
        with Locations((0, side_center_y, z)):
            with GridLocations(2 * SIDE_HOLE_X, SIDE_HOLE_PITCH, 2, SIDE_HOLE_COUNT):
                _mounting_hole()
        with Locations((REAR_HOLE_X, REAR_HOLE_Y, z), (-REAR_HOLE_X, REAR_HOLE_Y, z)):
            _mounting_hole()


def _mounting_hole() -> None:
    Cylinder(
        MOUNT_HOLE_DIAMETER / 2,
        FACE_Z - FLANGE_INNER_Z,
        mode=Mode.SUBTRACT,
    )


def build_collision(cable_hooks: bool = False) -> Part:
    """Build the collision model: boxes around the body, a prism on the horn."""
    body_x = (-FLANGE_BODY_HALF_WIDTH, FLANGE_BODY_HALF_WIDTH)
    with BuildPart() as collision:
        add_box(body_x, (REAR_Y, FRONT_Y), (-FACE_Z, FACE_Z))
        for z in ((FLANGE_INNER_Z, FACE_Z), (-FACE_Z, -FLANGE_INNER_Z)):
            add_box((-FLANGE_HALF_WIDTH, FLANGE_HALF_WIDTH), FLANGE_Y, z)
        add_box((-COVER_HALF_WIDTH, COVER_HALF_WIDTH), COVER_Y, (FACE_Z, COVER_TOP_Z))
        # One box covers the housing, the pivot and, on the original, the hooks.
        back_half_width = HOOK_ARM_X if cable_hooks else COVER_HALF_WIDTH
        add_box(
            (-back_half_width, back_half_width),
            (HOUSING_Y[0], FRONT_Y if cable_hooks else PIVOT_RADIUS),
            (BACK_Z, -FACE_Z),
        )
        with BuildSketch(Plane.XY.offset(FACE_Z)) as sketch:
            RegularPolygon(
                HORN_RADIUS,
                COLLISION_HORN_SIDES,
                major_radius=False,
                rotation=180 / COLLISION_HORN_SIDES,
            )
        extrude(sketch.sketch, amount=HORN_TOP_Z - FACE_Z)
    return collision.part


def build(cable_hooks: bool = False) -> CadPart:
    """Return the servo with its collision model: trimmed, or the original."""
    return CadPart(
        name='a1_16-original' if cable_hooks else 'a1_16',
        part=build_part(cable_hooks),
        collision=build_collision(cable_hooks),
        volume=VOLUME_WITH_HOOKS if cable_hooks else VOLUME,
        bbox_min=(-FLANGE_HALF_WIDTH, REAR_Y, BACK_Z),
        bbox_max=(FLANGE_HALF_WIDTH, FRONT_Y, HORN_TOP_Z),
        connectors=CONNECTORS,
    )


if __name__ == '__main__':
    export(build())
    export(build(cable_hooks=True))
