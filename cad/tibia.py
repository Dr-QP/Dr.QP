"""
Tibia: two halves that hold the back of the tibia servo and end in the foot.

Each half is a plate with three columns. The columns meet halfway between the
plates, where a peg on the first half fits into a recess of the second. M3 screws
go through the columns: the heads are in the first half, and the nuts in the
second.

Frame: that of the tibia link in the robot model. X points away from the servo, Y
is parallel to the servo axis, and Z is up. The origin is between the plates,
where the slots for the servo end. The first half is towards -Y.

Differences from the Fusion design: the plates are 32 mm apart, as on the robot,
where Fusion has 30 mm, less than the width of the servo. The columns are longer
to match. The holes for the servo have the M2 allowance of the brackets, where
Fusion has 2.2 mm. They are where the servo has its holes, which moves some by
0.27 mm. The chamfers of 0.3 mm at the holes and pegs, and the rounded edges of
the slope at the tip are left out.

The low-fidelity model leaves out the slope at the tip, the chamfers of the
arms, the pockets of the nuts and the screw heads, and the recesses. The widened base of each column is a step.
"""

from dataclasses import dataclass
from math import atan2, cos, dist, hypot, radians, sin, tan

import a1_16
from build123d import (
    add,
    BuildPart,
    BuildSketch,
    Circle,
    extrude,
    fillet,
    Location,
    Locations,
    Mode,
    Part,
    Plane,
    Polygon,
    Rectangle,
    RegularPolygon,
    Sketch,
)
from m2_hardware import SCREW_HOLE_DIAMETER
from part_io import CadPart, export

Point = tuple[float, float]

# Plates, measured from the plane where the halves meet
PLATE_INNER_Y = a1_16.FACE_Z  # the plates hold the servo between them
PLATE_THICKNESS = 2.5
PLATE_OUTER_Y = PLATE_INNER_Y + PLATE_THICKNESS

# Servo. The offset is the one in leg.urdf.xacro.
SERVO_AXIS_X = -32.5
SERVO_HOLES = (
    *((SERVO_AXIS_X - a1_16.REAR_HOLE_Y, side * a1_16.REAR_HOLE_X) for side in (-1, 1)),
    # The first of the side holes stays free: the arms are too short for it.
    *(
        (
            SERVO_AXIS_X - a1_16.SIDE_HOLE_FIRST_Y + i * a1_16.SIDE_HOLE_PITCH,
            side * a1_16.SIDE_HOLE_X,
        )
        for side in (-1, 1)
        for i in range(1, a1_16.SIDE_HOLE_COUNT)
    ),
)
SLOT_HALF_WIDTH = a1_16.COVER_HALF_WIDTH
ARM_END_X = -21.73
ARM_HALF_WIDTH = 17.85
ARM_CHAMFER = 2.0

# The leg goes down from the plate, at this angle to the X axis.
LEG_ANGLE = 56.89

# Where the edges of the plate meet, before rounding, and the radius there
UPPER_CORNER = (6.889, ARM_HALF_WIDTH)
KNEE_CORNER = (35.556, -2.229)
TIP_FRONT_CORNER = (56.53, -85.914)
TIP_BACK_CORNER = (50.216, -90.028)
LEG_CORNER = (7.513, -24.55)
LOWER_CORNER = (-2.051, -ARM_HALF_WIDTH)
ROUNDINGS = (
    (UPPER_CORNER, 3.0),
    (KNEE_CORNER, 5.0),
    (TIP_FRONT_CORNER, 3.0),
    (TIP_BACK_CORNER, 3.0),
    (LEG_CORNER, 4.0),
    (LOWER_CORNER, 3.0),
)

# The outermost points of the rounded tip
TIP_FRONT_X = 56.10
TIP_BOTTOM_Z = -88.878

# The lower end of the tip, which touches the ground
FOOT = (52.73, -88.39)

# The tip is sloped on the outside. Points are (distance along the leg, Y).
TIP_SLOPE = ((102.84, 5.0), (95.62, PLATE_OUTER_Y))

# Columns. The base is wider by the same amount as it is high, so its slope is at 45
# degrees.
COLUMN_RADIUS = 5.0
COLUMN_BASE = 3.0
COLUMN_BASE_SLOPE = 45.0
FOOT_BLOCK_START = 84.84  # distance along the leg
PAST_THE_EDGE = 40.0  # longer than from any section to the edge of the plate

# M3 hardware
SCREW_DIAMETER = 3.35
HEAD_BORE_DIAMETER = 6.0
HEAD_SEAT_Y = 6.0
NUT_ACROSS_FLATS = 5.6
NUT_SEAT_Y = 11.0
PEG_DIAMETER = 6.75
RECESS_DIAMETER = 7.05
PEG_LENGTH = 3.0


@dataclass(frozen=True)
class Column:
    """A column around a screw, with walls to the edges of the plate."""

    center: Point
    wall_angles: tuple[float, ...]  # directions of the walls, from the X axis
    nut_angle: float  # keeps the corners of the nut away from the edges


COLUMNS = (
    Column((31.16, -5.25), (55.0, 14.1), 44.0),
    Column((21.40, -36.69), (-LEG_ANGLE - 90,), 3.0),
    # At the tip, a block that fills the end of the leg takes the place of walls.
    Column((48.55, -76.79), (), 33.0),
)

# Where other parts attach
CONNECTORS_FIRST = {
    # Between the two rear mounting holes, faces `rear_mount` of the servo
    'servo': Location(
        Plane(
            origin=(SERVO_AXIS_X - a1_16.REAR_HOLE_Y, 0, 0),
            x_dir=(0, 0, -1),
            z_dir=(0, -1, 0),
        )
    ),
    # Where the halves meet
    'second_half': Location(Plane(origin=(0, 0, 0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))),
    # Where the robot touches the ground
    'foot': Location(Plane(origin=(FOOT[0], 0, FOOT[1]), x_dir=(1, 0, 0), z_dir=(0, 0, -1))),
}
CONNECTORS_SECOND = {
    'first_half': Location(Plane(origin=(0, 0, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))),
}

# Expected volumes in mm^3
HIGH_FIDELITY_VOLUMES = (12_019.3, 11_821.5)
LOW_FIDELITY_VOLUMES = (13_463.0, 13_220.3)
FIRST, SECOND = -1, 1  # the side of each half along Y


def _extrude_y(sketch: Sketch, y: tuple[float, float], mode: Mode = Mode.ADD) -> None:
    """Extrude a sketch, drawn on the plane at the start, to the end along Y."""
    extrude(sketch, amount=y[0] - y[1], mode=mode)


def _plane(y: float) -> Plane:
    """Return a plane at Y with the local axes X and Z."""
    return Plane(origin=(0, y, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))


def _extrude_section(
    center: Point, angle: float, points: list[Point], *, both: bool = False, mode: Mode = Mode.ADD
) -> None:
    """
    Extrude a section past the edge of the plate, in a direction in its plane.

    The points are (distance to the side, Y).
    """
    x, z = cos(radians(angle)), sin(radians(angle))
    plane = Plane(origin=(center[0], 0, center[1]), x_dir=(z, 0, -x), z_dir=(x, 0, z))
    with BuildSketch(plane) as sketch:
        Polygon(*points, align=None)
    extrude(sketch.sketch, amount=PAST_THE_EDGE, both=both, mode=mode)


def _extrude_along_leg(side: int, points: tuple[Point, ...], mode: Mode = Mode.ADD) -> None:
    """Extrude a section of (distance along the leg, Y) across the leg."""
    section = [(-distance, side * y) for distance, y in points]
    _extrude_section((0, 0), -LEG_ANGLE - 90, section, both=True, mode=mode)


def _on_edge(start: Point, end: Point, *, x: float | None = None, z: float | None = None) -> Point:
    """Return the point of an edge at an X or a Z coordinate."""
    ratio = (
        (z - start[1]) / (end[1] - start[1]) if x is None else (x - start[0]) / (end[0] - start[0])
    )
    return tuple(a + ratio * (b - a) for a, b in zip(start, end, strict=True))


def _along_edge(start: Point, end: Point, distance: float) -> Point:
    """Return the point of an edge at a distance from its start."""
    return _on_edge(start, end, x=start[0] + distance * (end[0] - start[0]) / dist(start, end))


def _tangent_length(before: Point, corner: Point, after: Point, radius: float) -> float:
    """Return how far from a corner its rounding starts."""
    turn = [atan2(p[1] - corner[1], p[0] - corner[0]) for p in (before, after)]
    return radius / abs(tan((turn[1] - turn[0]) / 2))


def _collision_outline() -> tuple[Point, ...]:
    """Return an outline around the rounded one, inside its bounding box."""
    radius = dict(ROUNDINGS)
    lower_end = (ARM_END_X, -ARM_HALF_WIDTH)
    # One edge covers both inner corners.
    leg_rounding = _tangent_length(TIP_BACK_CORNER, LEG_CORNER, LOWER_CORNER, radius[LEG_CORNER])
    lower_rounding = _tangent_length(LEG_CORNER, LOWER_CORNER, lower_end, radius[LOWER_CORNER])
    return (
        (0, SLOT_HALF_WIDTH),
        (ARM_END_X, SLOT_HALF_WIDTH),
        (ARM_END_X, ARM_HALF_WIDTH),
        UPPER_CORNER,
        KNEE_CORNER,
        _on_edge(KNEE_CORNER, TIP_FRONT_CORNER, x=TIP_FRONT_X),
        _on_edge(TIP_FRONT_CORNER, TIP_BACK_CORNER, x=TIP_FRONT_X),
        _on_edge(TIP_FRONT_CORNER, TIP_BACK_CORNER, z=TIP_BOTTOM_Z),
        _on_edge(TIP_BACK_CORNER, LEG_CORNER, z=TIP_BOTTOM_Z),
        _along_edge(LEG_CORNER, TIP_BACK_CORNER, leg_rounding),
        _along_edge(LOWER_CORNER, lower_end, lower_rounding),
        lower_end,
        (ARM_END_X, -SLOT_HALF_WIDTH),
        (0, -SLOT_HALF_WIDTH),
    )


def _add_collision_outline(y: tuple[float, float], mode: Mode = Mode.ADD) -> None:
    with BuildSketch(_plane(y[0])) as sketch:
        Polygon(*_collision_outline(), align=None)
    _extrude_y(sketch.sketch, y, mode)


def _outline(arm_chamfer: float) -> tuple[Point, ...]:
    """Return the outline of the plate, before rounding."""
    arm_corner = (
        ((ARM_END_X, ARM_HALF_WIDTH - arm_chamfer), (ARM_END_X + arm_chamfer, ARM_HALF_WIDTH))
        if arm_chamfer
        else ((ARM_END_X, ARM_HALF_WIDTH),)
    )
    return (
        (0, SLOT_HALF_WIDTH),
        (ARM_END_X, SLOT_HALF_WIDTH),
        *arm_corner,
        UPPER_CORNER,
        KNEE_CORNER,
        TIP_FRONT_CORNER,
        TIP_BACK_CORNER,
        LEG_CORNER,
        LOWER_CORNER,
        *((x, -z) for x, z in reversed(arm_corner)),
        (ARM_END_X, -SLOT_HALF_WIDTH),
        (0, -SLOT_HALF_WIDTH),
    )


def _add_outline(
    y: tuple[float, float], mode: Mode = Mode.ADD, *, arm_chamfer: float = ARM_CHAMFER
) -> None:
    """Extrude the outline of the plate, with its rounded corners."""
    with BuildSketch(_plane(y[0])) as sketch:
        Polygon(*_outline(arm_chamfer), align=None)
        for corner, radius in ROUNDINGS:
            vertex = min(sketch.vertices(), key=lambda v: hypot(v.X - corner[0], v.Z - corner[1]))
            fillet(vertex, radius)
    _extrude_y(sketch.sketch, y, mode)


def _build_columns(side: int, *, sloped: bool) -> Part:
    """Build the columns, cut off at the edges of the plate."""
    wide = COLUMN_RADIUS + COLUMN_BASE
    neck_y = PLATE_INNER_Y - COLUMN_BASE
    neck = (COLUMN_RADIUS,) if sloped else (wide, COLUMN_RADIUS)
    half = [(wide, PLATE_INNER_Y), *((r, neck_y) for r in neck), (COLUMN_RADIUS, 0)]
    section = [(x, side * y) for x, y in half]
    section += [(-x, y) for x, y in reversed(section)]
    with BuildPart() as columns:
        for column in COLUMNS:
            if not column.wall_angles:
                continue
            for angle in column.wall_angles:
                _extrude_section(column.center, angle, section)
            _circles([column.center], 2 * COLUMN_RADIUS, (0, side * PLATE_INNER_Y))
            with BuildSketch(_plane(side * PLATE_INNER_Y)) as sketch:
                with Locations(column.center):
                    Circle(wide)
            extrude(
                sketch.sketch, amount=side * COLUMN_BASE, taper=COLUMN_BASE_SLOPE if sloped else 0
            )
        end = 2 * FOOT_BLOCK_START
        start = FOOT_BLOCK_START
        base_start = start - COLUMN_BASE
        base = ((start, neck_y),) if sloped else ((base_start, neck_y), (start, neck_y))
        _extrude_along_leg(
            side,
            ((end, PLATE_INNER_Y), (base_start, PLATE_INNER_Y), *base, (start, 0), (end, 0)),
        )
        _add_outline((0, side * PLATE_INNER_Y), Mode.INTERSECT)
    return columns.part


def build_part(side: int, *, high_fidelity: bool) -> Part:
    """Build one half."""
    outer_y = side * PLATE_OUTER_Y
    with BuildPart() as half:
        _add_outline(
            (side * PLATE_INNER_Y, outer_y), arm_chamfer=ARM_CHAMFER if high_fidelity else 0
        )
        add(_build_columns(side, sloped=high_fidelity))
        if high_fidelity:
            (start, start_y), (end, end_y) = TIP_SLOPE
            _extrude_along_leg(
                side,
                ((start, start_y), (end, end_y), (start + 1, end_y), (start + 1, start_y)),
                Mode.SUBTRACT,
            )
        centers = [column.center for column in COLUMNS]
        if side == FIRST:
            _circles(centers, PEG_DIAMETER, (0, PEG_LENGTH))
        if high_fidelity:
            _cut_pockets(side)
        inner_y = PEG_LENGTH if side == FIRST else 0
        _circles(centers, SCREW_DIAMETER, (outer_y, inner_y), Mode.SUBTRACT)
        _circles(SERVO_HOLES, SCREW_HOLE_DIAMETER, (outer_y, side * PLATE_INNER_Y), Mode.SUBTRACT)
    return half.part


def _circles(
    centers: list[Point], diameter: float, y: tuple[float, float], mode: Mode = Mode.ADD
) -> None:
    """Add or cut a round shape at each center."""
    with BuildSketch(_plane(y[0])) as sketch:
        with Locations(*centers):
            Circle(diameter / 2)
    _extrude_y(sketch.sketch, y, mode)


def _cut_pockets(side: int) -> None:
    """Cut the room for the screw heads, or for the nuts and the pegs."""
    centers = [column.center for column in COLUMNS]
    if side == FIRST:
        _circles(centers, HEAD_BORE_DIAMETER, (-PLATE_OUTER_Y, -HEAD_SEAT_Y), Mode.SUBTRACT)
        return
    _circles(centers, RECESS_DIAMETER, (0, PEG_LENGTH), Mode.SUBTRACT)
    with BuildSketch(_plane(NUT_SEAT_Y)) as sketch:
        for column in COLUMNS:
            with Locations(column.center):
                RegularPolygon(
                    NUT_ACROSS_FLATS / 2, 6, major_radius=False, rotation=column.nut_angle
                )
    _extrude_y(sketch.sketch, (NUT_SEAT_Y, PLATE_OUTER_Y), Mode.SUBTRACT)


def _add_collision_column(column: Column, y: tuple[float, float]) -> None:
    """Add a block around a column and its walls, at the full width of its base."""
    wide = COLUMN_RADIUS + COLUMN_BASE
    middle = sum(column.wall_angles) / len(column.wall_angles)
    spread = radians(max(column.wall_angles) - middle)
    # The sides follow the outer walls, from the back of the column past the edge.
    half = [(x, (wide + x * sin(spread)) / cos(spread)) for x in (-wide, 3 * wide)]
    with BuildSketch(_plane(y[0])) as sketch:
        with Locations(Location(column.center, middle)):
            Polygon(*half, *((x, -z) for x, z in reversed(half)), align=None)
    _extrude_y(sketch.sketch, y)


def build_collision(side: int) -> Part:
    """Build the collision model of one half: the plate, and a block for each column."""
    y = (0, side * PLATE_INNER_Y)
    with BuildPart() as columns:
        for column in COLUMNS:
            if column.wall_angles:
                _add_collision_column(column, y)
        start, end = FOOT_BLOCK_START - COLUMN_BASE, 2 * FOOT_BLOCK_START
        _extrude_along_leg(
            side, ((start, 0), (end, 0), (end, PLATE_INNER_Y), (start, PLATE_INNER_Y))
        )
        _add_collision_outline(y, Mode.INTERSECT)
    with BuildPart() as half:
        _add_collision_outline((side * PLATE_INNER_Y, side * PLATE_OUTER_Y))
        add(columns.part)
        if side == FIRST:
            with BuildSketch(_plane(0)) as sketch:
                with Locations(*(column.center for column in COLUMNS)):
                    Rectangle(PEG_DIAMETER, PEG_DIAMETER)
            _extrude_y(sketch.sketch, (0, PEG_LENGTH))
    return half.part


def _build(side: int) -> CadPart:
    index = (FIRST, SECOND).index(side)
    y = sorted((side * PLATE_OUTER_Y, PEG_LENGTH if side == FIRST else 0))
    return CadPart(
        name=('Tibia-first', 'Tibia-second')[index],
        high_fidelity=build_part(side, high_fidelity=True),
        low_fidelity=build_part(side, high_fidelity=False),
        collision=build_collision(side),
        high_fidelity_volume=HIGH_FIDELITY_VOLUMES[index],
        low_fidelity_volume=LOW_FIDELITY_VOLUMES[index],
        bbox_min=(ARM_END_X, y[0], TIP_BOTTOM_Z),
        bbox_max=(TIP_FRONT_X, y[1], ARM_HALF_WIDTH),
        connectors=(CONNECTORS_FIRST, CONNECTORS_SECOND)[index],
    )


def build_first() -> CadPart:
    """Return all versions of the half with the screw heads."""
    return _build(FIRST)


def build_second() -> CadPart:
    """Return all versions of the half with the nuts."""
    return _build(SECOND)


if __name__ == '__main__':
    export(build_first())
    export(build_second())
