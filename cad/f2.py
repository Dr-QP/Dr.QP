"""
F2 bracket: holds the horn of an A1-16 servo between two arms.

Each leg has two, joined at their plates. One turns around the coxa servo, and
the femur servo turns in the other. The plate has the 8 mm hole pattern of the
servo horn, with four more holes at the corners and pockets for M2 nuts. A slot
at each end guides a servo cable through the plate: the cable goes in through
the narrow opening beside the slot.

Frame: the origin is on the servo axis, halfway between the arms. The axis is Z,
and the plate is towards -Y.

Differences from the Fusion design: the screw holes and head recesses have the M2
allowances of the other brackets, where Fusion has 2 mm holes without any. The
rings around the head recesses, 0.25 mm high, are left out, so the part is
48 mm high instead of 48.5 mm. Small fillets are left out.

The low-fidelity model leaves out the chamfers, the nut pockets, the recesses,
the openings and notches of the cable slots, and the tapers of the arms. It fills the
corners between the plate and the arms. The walls beside the cable slots keep
their slope, so the collision model around them can stay clear of the servo.
"""

from math import acos, atan2, cos, hypot, sin

import a1_16
from build123d import (
    BuildPart,
    BuildSketch,
    Circle,
    extrude,
    Location,
    Locations,
    Mode,
    Part,
    Plane,
    Polygon,
    RegularPolygon,
)
from m2_hardware import (
    NUT_ACROSS_FLATS,
    NUT_BOSS_DIAMETER,
    NUT_BOSS_TOP,
    NUT_FLOOR,
    SCREW_HEAD_DEPTH,
    SCREW_HEAD_DIAMETER,
    SCREW_HOLE_DIAMETER,
)
from part_io import add_box, CadPart, export

HALF_WIDTH = 12.5

# Arms. The upper or the lower one rests on the horn.
ARM_THICKNESS = 3.0
ARM_INNER_Z = a1_16.HORN_TOP_Z
ARM_OUTER_Z = ARM_INNER_Z + ARM_THICKNESS
ARM_END_RADIUS = a1_16.HORN_RADIUS
ARM_TAPER_Y = -11.0  # the arms narrow from here to the round end
AXIS_HOLE_DIAMETER = 8.0
OUTER_CHAMFER = 5.0

# Plate. The offset is half of the F2 to F2 distance in leg.urdf.xacro.
PLATE_Y = -26.5
PLATE_THICKNESS = 3.0
PLATE_INNER_Y = PLATE_Y + PLATE_THICKNESS

# Screw holes
PATTERN_PITCH = a1_16.HORN_HOLE_CIRCLE_RADIUS
CORNER_HOLE_Z = 2 * PATTERN_PITCH
ARM_CORNER_HOLE_Y = -16.0

# Rims along both sides of the plate, which curve up into the arms
RIM_INNER_X = 11.0
RIM_TOP_Y = -19.5
RIM_CURVE_RADIUS = 5.0
RIM_CURVE_Z = ARM_INNER_Z - RIM_CURVE_RADIUS
RIM_CURVE_TOP_Y = RIM_TOP_Y + RIM_CURVE_RADIUS

# Corner between the plate and an arm, filled at 45 degrees
CORNER_FILL = 3.24

# Cable slots. The outer end of the plate and the arm are open above a slot.
SLOT_HALF_WIDTH = 3.5
SLOT_Z = (14.85, 17.75)
SLOT_OPENING_X = (2.5, 3.5)
NOTCH_HALF_WIDTH = 5.0
NOTCH_TOP_Y = -18.5
NOTCH_Z = 19.0

# Stiffeners: a wall beside each cable slot, a frame around the cable window, and
# rails between them. Points are (z, y) for the wall, and (x, z) for the rail.
WALL_X = (NOTCH_HALF_WIDTH, 6.0)
SPINE_TOP_Y = -22.0
WALL_SLOPE = ((SLOT_Z[0], SPINE_TOP_Y), (19.5, -17.0), (ARM_INNER_Z, -11.5))
FRAME_HALF_WIDTH = 4.5
FRAME_HALF_LENGTH = 6.0
RAIL_THICKNESS = 1.0
RAIL_BEND_Z = 9.5

# Cable window, with a recess for the hub of a horn
WINDOW_HALF_WIDTH = 2.96
WINDOW_HALF_LENGTH = 5.0
WINDOW_RECESS_DIAMETER = 8.0
WINDOW_RECESS_DEPTH = 1.5

# Where other parts attach
CONNECTORS = {
    # The turning axis on the inner face of each arm, faces `horn` of the servo.
    # At angle zero the body of the servo points away from the plate.
    'horn_top': Location(Plane(origin=(0, 0, ARM_INNER_Z), x_dir=(-1, 0, 0), z_dir=(0, 0, -1))),
    'horn_bottom': Location(Plane(origin=(0, 0, -ARM_INNER_Z), x_dir=(1, 0, 0), z_dir=(0, 0, 1))),
    # The center of the outer face of the plate, with Z out of the face. Join
    # `plate_turned` to `plate` of another bracket to turn that by 90 degrees.
    'plate': Location(Plane(origin=(0, PLATE_Y, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))),
    'plate_turned': Location(Plane(origin=(0, PLATE_Y, 0), x_dir=(0, 0, -1), z_dir=(0, -1, 0))),
}

# Expected volumes in mm^3
HIGH_FIDELITY_VOLUME = 7_061.7
LOW_FIDELITY_VOLUME = 8_622.2

INNER_HOLES = tuple(
    (x * PATTERN_PITCH, z * PATTERN_PITCH)
    for x in (-1, 0, 1)
    for z in (-1, 0, 1)
    if (x, z) != (0, 0)
)
CORNER_HOLES = tuple(
    (x, z) for x in (-PATTERN_PITCH, PATTERN_PITCH) for z in (-CORNER_HOLE_Z, CORNER_HOLE_Z)
)
HORN_HOLES = (
    (PATTERN_PITCH, 0),
    (0, PATTERN_PITCH),
    (-PATTERN_PITCH, 0),
    (0, -PATTERN_PITCH),
)
ARM_CORNER_HOLES = ((-PATTERN_PITCH, ARM_CORNER_HOLE_Y), (PATTERN_PITCH, ARM_CORNER_HOLE_Y))

Points = tuple[tuple[float, float], ...]


def _taper_end() -> tuple[float, float]:
    """Return where the tapered edge of an arm touches its round end."""
    distance = hypot(HALF_WIDTH, ARM_TAPER_Y)
    angle = atan2(ARM_TAPER_Y, HALF_WIDTH) + acos(ARM_END_RADIUS / distance)
    return ARM_END_RADIUS * cos(angle), ARM_END_RADIUS * sin(angle)


def _mirrored(half: Points) -> list[tuple[float, float]]:
    """Return a closed outline from its half at positive X."""
    return [*half, *((-x, y) for x, y in reversed(half))]


def _xz_plane(y: float) -> Plane:
    """Return a plane at height y whose local axes are X and Z, facing -Y."""
    return Plane(origin=(0, y, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))


def _add_side_profile(points: Points, x: tuple[float, float], mode: Mode = Mode.ADD) -> None:
    """Extrude an outline of (z, y) points along X, at both ends of the part."""
    for side in (-1, 1):
        # The local axes of the plane are Y and Z.
        with BuildSketch(Plane.YZ.offset(x[0])) as sketch:
            Polygon(*((y, side * z) for z, y in points), align=None)
        extrude(sketch.sketch, amount=x[1] - x[0], mode=mode)


def build_part(*, high_fidelity: bool) -> Part:
    """Build the bracket."""
    with BuildPart() as bracket:
        add_box(
            (-HALF_WIDTH, HALF_WIDTH),
            (PLATE_Y, PLATE_INNER_Y),
            (-ARM_OUTER_Z, ARM_OUTER_Z),
        )
        _add_arms(tapered=high_fidelity)
        if high_fidelity:
            _add_side_profile(
                (
                    (ARM_OUTER_Z - OUTER_CHAMFER, PLATE_Y),
                    (ARM_OUTER_Z, PLATE_Y),
                    (ARM_OUTER_Z, PLATE_Y + OUTER_CHAMFER),
                ),
                (-HALF_WIDTH, HALF_WIDTH),
                Mode.SUBTRACT,
            )
        _add_rims(curved=high_fidelity)
        _add_corner_fills(sloped=high_fidelity)
        _add_stiffeners()
        _add_nut_bosses()
        _cut_cable_openings(notches=high_fidelity)
        if high_fidelity:
            _cut_nut_pockets()
        _cut_plate_holes()
        _cut_arm_holes(head_recesses=high_fidelity)
    return bracket.part


def _add_arms(*, tapered: bool) -> None:
    taper_end = _taper_end()
    if tapered:
        half = ((HALF_WIDTH, PLATE_Y), (HALF_WIDTH, ARM_TAPER_Y), taper_end)
    else:
        half = ((HALF_WIDTH, PLATE_Y), (HALF_WIDTH, taper_end[1]))
    for start_z in (-ARM_OUTER_Z, ARM_INNER_Z):
        with BuildSketch(Plane.XY.offset(start_z)) as sketch:
            Polygon(*_mirrored(half), align=None)
            Circle(ARM_END_RADIUS)
            Circle(AXIS_HOLE_DIAMETER / 2, mode=Mode.SUBTRACT)
        extrude(sketch.sketch, amount=ARM_THICKNESS)


def _add_rims(*, curved: bool) -> None:
    for x in ((-HALF_WIDTH, -RIM_INNER_X), (RIM_INNER_X, HALF_WIDTH)):
        add_box(x, (PLATE_INNER_Y, RIM_TOP_Y), (-ARM_INNER_Z, ARM_INNER_Z))
        for side in (-1, 1):
            z = sorted((side * RIM_CURVE_Z, side * ARM_INNER_Z))
            with BuildSketch(Plane.YZ.offset(x[0])) as sketch:
                Polygon(
                    (RIM_TOP_Y, z[0]),
                    (RIM_CURVE_TOP_Y, z[0]),
                    (RIM_CURVE_TOP_Y, z[1]),
                    (RIM_TOP_Y, z[1]),
                    align=None,
                )
                if curved:
                    with Locations((RIM_CURVE_TOP_Y, side * RIM_CURVE_Z)):
                        Circle(RIM_CURVE_RADIUS, mode=Mode.SUBTRACT)
            extrude(sketch.sketch, amount=x[1] - x[0])


def _add_corner_fills(*, sloped: bool) -> None:
    inner_z = ARM_INNER_Z - CORNER_FILL
    top_y = PLATE_INNER_Y + CORNER_FILL
    points = [(inner_z, PLATE_INNER_Y), (ARM_INNER_Z, top_y), (ARM_INNER_Z, PLATE_INNER_Y)]
    if not sloped:
        points.insert(1, (inner_z, top_y))
    for x in ((-RIM_INNER_X, -WALL_X[1]), (WALL_X[1], RIM_INNER_X)):
        _add_side_profile(tuple(points), x)


def _add_stiffeners() -> None:
    wall = ((SLOT_Z[0], PLATE_INNER_Y), *WALL_SLOPE, (ARM_INNER_Z, PLATE_INNER_Y))
    for x in ((-WALL_X[1], -WALL_X[0]), WALL_X):
        _add_side_profile(wall, x)
    add_box(
        (-FRAME_HALF_WIDTH, FRAME_HALF_WIDTH),
        (PLATE_INNER_Y, SPINE_TOP_Y),
        (-FRAME_HALF_LENGTH, FRAME_HALF_LENGTH),
    )
    rail_x = FRAME_HALF_WIDTH - RAIL_THICKNESS
    outline = (
        (rail_x, FRAME_HALF_LENGTH),
        (FRAME_HALF_WIDTH, FRAME_HALF_LENGTH),
        (FRAME_HALF_WIDTH, RAIL_BEND_Z),
        (WALL_X[1], SLOT_Z[0]),
        (WALL_X[0], SLOT_Z[0]),
        (rail_x, RAIL_BEND_Z),
    )
    with BuildSketch(_xz_plane(SPINE_TOP_Y)) as sketch:
        for side_x in (-1, 1):
            for side_z in (-1, 1):
                Polygon(*((side_x * x, side_z * z) for x, z in outline), align=None)
    extrude(sketch.sketch, amount=SPINE_TOP_Y - PLATE_INNER_Y)


def _draw_nut_shapes(across_flats: float) -> None:
    """Draw a hexagon around each hole of the plate, in the active sketch."""
    # At the corners, two sides are parallel to the wall beside the cable slot.
    for holes, rotation in ((INNER_HOLES, 0), (CORNER_HOLES, 30)):
        with Locations(*holes):
            RegularPolygon(across_flats / 2, 6, major_radius=False, rotation=rotation)


def _add_nut_bosses() -> None:
    with BuildSketch(_xz_plane(PLATE_Y + NUT_BOSS_TOP)) as sketch:
        _draw_nut_shapes(NUT_BOSS_DIAMETER)
    extrude(sketch.sketch, amount=NUT_BOSS_TOP - PLATE_THICKNESS)


def _cut_cable_openings(*, notches: bool) -> None:
    for side in (-1, 1):
        slot_z = sorted((side * SLOT_Z[0], side * SLOT_Z[1]))
        opening_z = sorted((side * SLOT_Z[0], side * NOTCH_Z))
        notch_z = sorted((side * NOTCH_Z, side * ARM_OUTER_Z))
        cuts = [((-SLOT_HALF_WIDTH, SLOT_HALF_WIDTH), (PLATE_Y, PLATE_INNER_Y), slot_z)]
        if notches:
            cuts += [
                (SLOT_OPENING_X, (PLATE_Y, PLATE_INNER_Y), opening_z),
                ((-NOTCH_HALF_WIDTH, NOTCH_HALF_WIDTH), (PLATE_Y, NOTCH_TOP_Y), notch_z),
            ]
        for x, y, z in cuts:
            add_box(x, y, tuple(z), mode=Mode.SUBTRACT)
    add_box(
        (-WINDOW_HALF_WIDTH, WINDOW_HALF_WIDTH),
        (PLATE_Y, SPINE_TOP_Y),
        (-WINDOW_HALF_LENGTH, WINDOW_HALF_LENGTH),
        mode=Mode.SUBTRACT,
    )
    if notches:
        with BuildSketch(_xz_plane(PLATE_Y)) as sketch:
            Circle(WINDOW_RECESS_DIAMETER / 2)
        extrude(sketch.sketch, amount=-WINDOW_RECESS_DEPTH, mode=Mode.SUBTRACT)


def _cut_nut_pockets() -> None:
    with BuildSketch(_xz_plane(PLATE_Y + NUT_FLOOR)) as sketch:
        _draw_nut_shapes(NUT_ACROSS_FLATS)
    extrude(sketch.sketch, amount=PLATE_Y + NUT_FLOOR - RIM_TOP_Y, mode=Mode.SUBTRACT)


def _cut_plate_holes() -> None:
    with BuildSketch(_xz_plane(PLATE_Y)) as sketch:
        with Locations(*INNER_HOLES, *CORNER_HOLES):
            Circle(SCREW_HOLE_DIAMETER / 2)
    extrude(sketch.sketch, amount=PLATE_Y - RIM_TOP_Y, mode=Mode.SUBTRACT)


def _cut_arm_holes(*, head_recesses: bool) -> None:
    with BuildSketch(Plane.XY) as sketch:
        with Locations(*HORN_HOLES, *ARM_CORNER_HOLES):
            Circle(SCREW_HOLE_DIAMETER / 2)
    extrude(sketch.sketch, amount=ARM_OUTER_Z, both=True, mode=Mode.SUBTRACT)
    if not head_recesses:
        return
    for face_z in (ARM_OUTER_Z, SCREW_HEAD_DEPTH - ARM_OUTER_Z):
        with BuildSketch(Plane.XY.offset(face_z)) as sketch:
            with Locations(*HORN_HOLES):
                Circle(SCREW_HEAD_DIAMETER / 2)
        extrude(sketch.sketch, amount=-SCREW_HEAD_DEPTH, mode=Mode.SUBTRACT)


def build_collision() -> Part:
    """Build the collision model: the plate, two arms, and the corners between them."""
    x = (-HALF_WIDTH, HALF_WIDTH)
    # The round end of an arm becomes half of an octagon around it.
    corner = ARM_END_RADIUS * (2**0.5 - 1)
    half = (
        (HALF_WIDTH, PLATE_Y),
        (HALF_WIDTH, _taper_end()[1]),
        (ARM_END_RADIUS, corner),
        (corner, ARM_END_RADIUS),
    )
    # The corners stay above the mounting faces of the servo, which turns past them.
    slope_z, slope_y = WALL_SLOPE[1]
    arm_z, arm_y = WALL_SLOPE[2]
    corner_z = slope_z + (RIM_CURVE_TOP_Y - slope_y) * (arm_z - slope_z) / (arm_y - slope_y)
    with BuildPart() as collision:
        add_box(x, (PLATE_Y, RIM_TOP_Y), (-ARM_OUTER_Z, ARM_OUTER_Z))
        for start_z in (-ARM_OUTER_Z, ARM_INNER_Z):
            with BuildSketch(Plane.XY.offset(start_z)) as sketch:
                Polygon(*_mirrored(half), align=None)
            extrude(sketch.sketch, amount=ARM_THICKNESS)
        _add_side_profile(
            (
                (RIM_CURVE_Z, RIM_TOP_Y),
                (RIM_CURVE_Z, RIM_CURVE_TOP_Y),
                (corner_z, RIM_CURVE_TOP_Y),
                (arm_z, arm_y),
                (arm_z, RIM_TOP_Y),
            ),
            x,
        )
    return collision.part


def build() -> CadPart:
    """Return all versions of the bracket."""
    return CadPart(
        name='F2',
        high_fidelity=build_part(high_fidelity=True),
        low_fidelity=build_part(high_fidelity=False),
        collision=build_collision(),
        high_fidelity_volume=HIGH_FIDELITY_VOLUME,
        low_fidelity_volume=LOW_FIDELITY_VOLUME,
        bbox_min=(-HALF_WIDTH, PLATE_Y, -ARM_OUTER_Z),
        bbox_max=(HALF_WIDTH, ARM_END_RADIUS, ARM_OUTER_Z),
        connectors=CONNECTORS,
    )


if __name__ == '__main__':
    export(build())
