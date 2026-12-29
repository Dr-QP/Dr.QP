"""
What F1 and F2 share: two arms around a servo, and the plate between them.

Both brackets have the frame of their mesh in the robot model: the origin is on
the servo axis, halfway between the arms. The axis is Z, and the plate is towards
-Y. The plate has the 8 mm hole pattern of the servo horn, with four more holes
at the corners and pockets for M2 nuts. A slot at each end guides a servo cable
through the plate: the cable goes in through the narrow opening beside the slot.
"""

from dataclasses import dataclass
from math import acos, atan2, cos, hypot, sin

import a1_16
from build123d import (
    BuildSketch,
    Circle,
    extrude,
    Locations,
    Mode,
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
from part_io import add_box

Point = tuple[float, float]

# Arms. One of them rests on the horn.
ARM_THICKNESS = 3.0
ARM_INNER_Z = a1_16.HORN_TOP_Z
ARM_OUTER_Z = ARM_INNER_Z + ARM_THICKNESS
ARM_END_RADIUS = a1_16.HORN_RADIUS
AXIS_HOLE_DIAMETER = 8.0
OUTER_CHAMFER = 5.0

# Plate. Heights are measured from its outer face, and X from its center.
PLATE_HALF_WIDTH = 12.5
PLATE_THICKNESS = 3.0
RIM_THICKNESS = 1.5
CORNER_FILL = 3.24  # between the plate and an arm, at 45 degrees

# Screw holes
PATTERN_PITCH = a1_16.HORN_HOLE_CIRCLE_RADIUS
CORNER_HOLE_Z = 2 * PATTERN_PITCH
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

# Cable slots. The outer end of the plate and the arm have a notch above a slot.
SLOT_HALF_WIDTH = 3.5
SLOT_Z = (14.85, 17.75)
SLOT_OPENING_X = (2.5, 3.5)
NOTCH_Z = 19.0

# Stiffeners: a wall beside each cable slot, a frame around the cable window, and
# rails between them. Points are (z, height) for the slope of the wall.
WALL_X = 6.0  # outer side
FRAME_HEIGHT = 4.5
WALL_SLOPE = ((SLOT_Z[0], FRAME_HEIGHT), (19.5, 9.5), (ARM_INNER_Z, 15.0))
FRAME_HALF_WIDTH = 4.5
FRAME_HALF_LENGTH = 6.0
RAIL_THICKNESS = 1.0
RAIL_BEND_Z = 9.5

# Corner of an octagon around the round end of an arm, for the collision models
END_OCTAGON_CORNER = ARM_END_RADIUS * (2**0.5 - 1)

# Cable window
WINDOW_HALF_WIDTH = 2.96
WINDOW_HALF_LENGTH = 5.0


@dataclass(frozen=True)
class HornBracket:
    """Where the plate of a bracket is, and the dimensions that differ."""

    center_x: float  # center of the hole pattern
    plate_y: float  # outer face of the plate
    notch_half_width: float
    notch_height: float  # of the notch in the arms, from the outer face

    def y(self, height: float) -> float:
        """Return the Y coordinate at a height above the outer face."""
        return self.plate_y + height

    def x(self, low: float, high: float) -> Point:
        """Return a range along X, given from the center of the plate."""
        return self.center_x + low, self.center_x + high

    def plane(self, height: float) -> Plane:
        """Return a plane at a height, with the local axes X and Z, facing -Y."""
        return Plane(
            origin=(self.center_x, self.y(height), 0),
            x_dir=(1, 0, 0),
            z_dir=(0, -1, 0),
        )


def tangent_point(corner: Point, turn: int) -> Point:
    """
    Return where a line from a corner touches the round end of an arm.

    With turn 1, the point is counterclockwise from the corner, and with -1
    clockwise.
    """
    distance = hypot(*corner)
    angle = atan2(corner[1], corner[0]) + turn * acos(ARM_END_RADIUS / distance)
    return ARM_END_RADIUS * cos(angle), ARM_END_RADIUS * sin(angle)


def add_side_profile(
    points: tuple[Point, ...], x: tuple[float, float], mode: Mode = Mode.ADD
) -> None:
    """Extrude an outline of (z, y) points along X, at both ends of the part."""
    for side in (-1, 1):
        # The local axes of the plane are Y and Z.
        with BuildSketch(Plane.YZ.offset(x[0])) as sketch:
            Polygon(*((y, side * z) for z, y in points), align=None)
        extrude(sketch.sketch, amount=x[1] - x[0], mode=mode)


def add_arms(outline: tuple[Point, ...]) -> None:
    """Add both arms: an outline, with a round end around the servo axis."""
    for start_z in (-ARM_OUTER_Z, ARM_INNER_Z):
        with BuildSketch(Plane.XY.offset(start_z)) as sketch:
            Polygon(*outline, align=None)
            Circle(ARM_END_RADIUS)
            Circle(AXIS_HOLE_DIAMETER / 2, mode=Mode.SUBTRACT)
        extrude(sketch.sketch, amount=ARM_THICKNESS)


def cut_outer_chamfers(bracket: HornBracket, x: tuple[float, float]) -> None:
    """Cut the edges between the plate and the arms."""
    add_side_profile(
        (
            (ARM_OUTER_Z - OUTER_CHAMFER, bracket.y(0)),
            (ARM_OUTER_Z, bracket.y(0)),
            (ARM_OUTER_Z, bracket.y(OUTER_CHAMFER)),
        ),
        x,
        Mode.SUBTRACT,
    )


def add_corner_fill(bracket: HornBracket, x: tuple[float, float], *, sloped: bool) -> None:
    """Fill the corner between the plate and the arms, over a range along X."""
    inner_z = ARM_INNER_Z - CORNER_FILL
    base_y = bracket.y(PLATE_THICKNESS)
    top_y = base_y + CORNER_FILL
    points = [(inner_z, base_y), (ARM_INNER_Z, top_y), (ARM_INNER_Z, base_y)]
    if not sloped:
        points.insert(1, (inner_z, top_y))
    add_side_profile(tuple(points), x)


def add_stiffeners(bracket: HornBracket) -> None:
    """Add the walls beside the cable slots, the frame of the window, and the rails."""
    base_y = bracket.y(PLATE_THICKNESS)
    wall = (
        (SLOT_Z[0], base_y),
        *((z, bracket.y(height)) for z, height in WALL_SLOPE),
        (ARM_INNER_Z, base_y),
    )
    inner_x = bracket.notch_half_width
    for x in ((-WALL_X, -inner_x), (inner_x, WALL_X)):
        add_side_profile(wall, bracket.x(*x))
    add_box(
        bracket.x(-FRAME_HALF_WIDTH, FRAME_HALF_WIDTH),
        (base_y, bracket.y(FRAME_HEIGHT)),
        (-FRAME_HALF_LENGTH, FRAME_HALF_LENGTH),
    )
    rail_x = FRAME_HALF_WIDTH - RAIL_THICKNESS
    outline = (
        (rail_x, FRAME_HALF_LENGTH),
        (FRAME_HALF_WIDTH, FRAME_HALF_LENGTH),
        (FRAME_HALF_WIDTH, RAIL_BEND_Z),
        (WALL_X, SLOT_Z[0]),
        (WALL_X - RAIL_THICKNESS, SLOT_Z[0]),
        (rail_x, RAIL_BEND_Z),
    )
    with BuildSketch(bracket.plane(FRAME_HEIGHT)) as sketch:
        for side_x in (-1, 1):
            for side_z in (-1, 1):
                Polygon(*((side_x * x, side_z * z) for x, z in outline), align=None)
    extrude(sketch.sketch, amount=FRAME_HEIGHT - PLATE_THICKNESS)


def _draw_nut_shapes(across_flats: float) -> None:
    """Draw a hexagon around each hole of the plate, in the active sketch."""
    # At the corners, two sides are parallel to the wall beside the cable slot.
    for holes, rotation in ((INNER_HOLES, 0), (CORNER_HOLES, 30)):
        with Locations(*holes):
            RegularPolygon(across_flats / 2, 6, major_radius=False, rotation=rotation)


def add_nut_bosses(bracket: HornBracket) -> None:
    """Add the raised seats of the nuts."""
    with BuildSketch(bracket.plane(NUT_BOSS_TOP)) as sketch:
        _draw_nut_shapes(NUT_BOSS_DIAMETER)
    extrude(sketch.sketch, amount=NUT_BOSS_TOP - PLATE_THICKNESS)


def cut_cable_openings(bracket: HornBracket, *, notches: bool) -> None:
    """Cut the cable slots and the window, and the way for a cable into the slots."""
    slot_y = (bracket.y(0), bracket.y(PLATE_THICKNESS))
    notch_y = (bracket.y(0), bracket.y(bracket.notch_height))
    notch_x = bracket.x(-bracket.notch_half_width, bracket.notch_half_width)
    for side in (-1, 1):
        cuts = [(bracket.x(-SLOT_HALF_WIDTH, SLOT_HALF_WIDTH), slot_y, SLOT_Z)]
        if notches:
            cuts += [
                (bracket.x(*SLOT_OPENING_X), slot_y, (SLOT_Z[0], NOTCH_Z)),
                (notch_x, notch_y, (NOTCH_Z, ARM_OUTER_Z)),
            ]
        for x, y, z in cuts:
            low, high = sorted(side * value for value in z)
            add_box(x, y, (low, high), mode=Mode.SUBTRACT)
    add_box(
        bracket.x(-WINDOW_HALF_WIDTH, WINDOW_HALF_WIDTH),
        (bracket.y(0), bracket.y(FRAME_HEIGHT)),
        (-WINDOW_HALF_LENGTH, WINDOW_HALF_LENGTH),
        mode=Mode.SUBTRACT,
    )


def cut_plate_holes(bracket: HornBracket, *, nut_pockets: bool) -> None:
    """Cut the screw holes of the plate, and the pockets for their nuts."""
    # The pockets go on through the corner fills, so the nuts can go in.
    above = CORNER_FILL + PLATE_THICKNESS
    if nut_pockets:
        with BuildSketch(bracket.plane(NUT_FLOOR)) as sketch:
            _draw_nut_shapes(NUT_ACROSS_FLATS)
        extrude(sketch.sketch, amount=NUT_FLOOR - above, mode=Mode.SUBTRACT)
    with BuildSketch(bracket.plane(0)) as sketch:
        with Locations(*INNER_HOLES, *CORNER_HOLES):
            Circle(SCREW_HOLE_DIAMETER / 2)
    extrude(sketch.sketch, amount=-above, mode=Mode.SUBTRACT)


def cut_arm_holes(extra_holes: tuple[Point, ...], *, head_recesses: bool) -> None:
    """Cut the screw holes of the arms. Those of the horn have head recesses."""
    with BuildSketch(Plane.XY) as sketch:
        with Locations(*HORN_HOLES, *extra_holes):
            Circle(SCREW_HOLE_DIAMETER / 2)
    extrude(sketch.sketch, amount=ARM_OUTER_Z, both=True, mode=Mode.SUBTRACT)
    if not head_recesses:
        return
    for face_z in (ARM_OUTER_Z, SCREW_HEAD_DEPTH - ARM_OUTER_Z):
        with BuildSketch(Plane.XY.offset(face_z)) as sketch:
            with Locations(*HORN_HOLES):
                Circle(SCREW_HEAD_DIAMETER / 2)
        extrude(sketch.sketch, amount=-SCREW_HEAD_DEPTH, mode=Mode.SUBTRACT)


def add_collision_arms(outline: tuple[Point, ...]) -> None:
    """Add both arms as plain prisms."""
    for start_z in (-ARM_OUTER_Z, ARM_INNER_Z):
        with BuildSketch(Plane.XY.offset(start_z)) as sketch:
            Polygon(*outline, align=None)
        extrude(sketch.sketch, amount=ARM_THICKNESS)


def add_collision_corners(
    bracket: HornBracket, x: tuple[float, float], base_height: float, block_height: float
) -> None:
    """
    Cover what joins the plate to the arms.

    The corners stay above the mounting faces of the servo, which turns past them.
    """
    (slope_z, slope), (end_z, end) = WALL_SLOPE[1:]
    corner_z = slope_z + (block_height - slope) * (end_z - slope_z) / (end - slope)
    base_y, block_y = bracket.y(base_height), bracket.y(block_height)
    add_side_profile(
        (
            (a1_16.FACE_Z, base_y),
            (a1_16.FACE_Z, block_y),
            (corner_z, block_y),
            (end_z, bracket.y(end)),
            (end_z, base_y),
        ),
        x,
    )
