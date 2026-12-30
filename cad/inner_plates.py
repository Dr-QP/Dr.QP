"""
Inner plates: carry the electronics between the two body plates.

Both lie on the bottom plate, and the standoffs between the body plates go through
them. The front one has four pegs in the hole pattern of an Arduino Uno, and four
bridges for cable ties. The back one stands on four feet, and has a grid of screw
holes.

Both are in the frame of the body, described in body_plates.py, where the assembled
robot has them.

Differences from the Fusion design: none that matter for the fit. The steps of 0.02 mm
in the front edge are left out.

The low-fidelity models leave out the notches in the edge and the openings under the
bridges, and draw the pegs and the feet as cylinders. The rounded corners stay.
"""

from math import atan2, radians, tan

from body_plates import INNER_PLATE_X, PLATE_THICKNESS, STANDOFF_HOLE_DIAMETER, STANDOFF_HOLES
from build123d import (
    BuildPart,
    BuildSketch,
    Circle,
    Cone,
    extrude,
    insert,
    Location,
    Locations,
    Mode,
    Part,
    Plane,
    Polygon,
    Rectangle,
)
from part_io import add_box, CadPart, Corner, export, rounded_polygon

Point = tuple[float, float]
Range = tuple[float, float]

# Outline of the front plate, for positive Y. The back plate mirrors it.
END_X = 74.774
SIDE_Y = 50.65
MIDDLE_Y = 65.096
INNER_Y = 60.0
CORNERS: tuple[Corner, ...] = (
    ((END_X, SIDE_Y), 2.0),
    ((39.83, SIDE_Y), 6.0),
    ((25.38, MIDDLE_Y), 2.0),
    ((20.32, MIDDLE_Y), 2.0),
    ((18.19, INNER_Y), 6.29),
    ((0, INNER_Y), 2.0),
)

BOTTOM_Z = PLATE_THICKNESS
HOLES = tuple(
    (x, y) for x, y in STANDOFF_HOLES if 0 < x <= INNER_PLATE_X['front']
)  # of the front plate

# Front plate
FRONT_THICKNESS = 2.0
FRONT_TOP_Z = BOTTOM_Z + FRONT_THICKNESS
NOTCH_DEPTH = 10.0
NOTCH_Y = (36.68, 48.68)
# Pegs for a board
BOARD_HOLES = ((8.65, 23.91), (8.65, -4.03), (59.45, 39.15), (60.72, -9.11))
PEG_DIAMETER = 4.5
PEG_FLARE = 1.0  # wider by this much at the plate, at 45 degrees
BOARD_Z = 10.0  # the board rests here
PEG_TIP_DIAMETER = 2.96
PEG_TOP_Z = 11.6
PEG_HOLE_DIAMETER = 1.8
# Bridges for cable ties, as their centers
BRIDGES = tuple((x, y) for x in (24.94, 49.51) for y in (-43.23, -19.23))
BRIDGE_SIZE = (8.0, 3.0)
BRIDGE_LEG = 2.0
BRIDGE_Z = (10.0, 12.0)
BRIDGE_FLARE = 1.0
MOTORS_BOARD_X = 25.0  # its center, estimated from photos

# Back plate
BACK_Z = (8.0, 10.0)
FOOT_DIAMETER = 9.0
FOOT_FLARE = 1.0
BACK_HOLE_DIAMETER = 5.2  # a standoff goes through
GRID_PITCH = 10.0
GRID_HOLE_DIAMETER = 2.2
GRID_FIRST = (-4.15, 0.02)  # X of the first column, and Y of the center
# The number of holes in the rows, from the center to each side
GRID_ROWS = (7, 7, 7, 7, 6, 2)
GRID_HOLES = tuple(
    (GRID_FIRST[0] - column * GRID_PITCH, GRID_FIRST[1] + side * (row + 0.5) * GRID_PITCH)
    for row, count in enumerate(GRID_ROWS)
    for side in (-1, 1)
    for column in range(count)
)


def _seat(name: str) -> dict[str, Location]:
    """Return the connector that meets the bottom plate."""
    origin = (INNER_PLATE_X[name], 0, BOTTOM_Z)
    return {'bottom_plate': Location(Plane(origin=origin, x_dir=(1, 0, 0), z_dir=(0, 0, -1)))}


# Where other parts attach
FRONT_CONNECTORS = {
    **_seat('front'),
    # The Motors Board lies on the bridges, over the pegs, and is tied to them.
    'motors_board': Location(
        Plane(origin=(MOTORS_BOARD_X, 0, BRIDGE_Z[1]), x_dir=(1, 0, 0), z_dir=(0, 0, 1))
    ),
}
BACK_CONNECTORS = _seat('back')

# Expected volumes in mm^3, of the high- and the low-fidelity version
FRONT_VOLUMES = (16_682.0, 17_950.2)
BACK_VOLUMES = (16_494.4, 16_773.5)


def _add_outline(side: int, z: Range, mode: Mode = Mode.ADD) -> None:
    """Extrude the outline of the front (1) or the back (-1) plate."""
    half = [((side * x, y), radius) for (x, y), radius in CORNERS]
    corners = (*half, *(((x, -y), radius) for (x, y), radius in reversed(half)))
    extrude(rounded_polygon(corners, z[0]), amount=z[1] - z[0], mode=mode)


def _add_simple_outline(side: int, z: Range) -> None:
    """Extrude straight edges around the outline."""
    (_, ((side_x, _), radius), outer, inner, ((foot_x, _), foot_radius), end) = CORNERS
    # Slanted edges cover the rounded inner corners, from the end of their rounding.
    side_x += radius * tan(radians(45) / 2)
    foot_x -= foot_radius * tan(atan2(MIDDLE_Y - INNER_Y, inner[0][0] - foot_x) / 2)
    half = (
        (END_X, SIDE_Y),
        (side_x, SIDE_Y),
        outer[0],
        inner[0],
        (foot_x, INNER_Y),
        end[0],
    )
    with BuildSketch(Plane.XY.offset(z[0])) as sketch:
        Polygon(
            *((side * x, y) for x, y in half),
            *((side * x, -y) for x, y in reversed(half)),
            align=None,
        )
    extrude(sketch.sketch, amount=z[1] - z[0])


def _cylinders(
    centers: tuple[Point, ...], diameter: float, z: Range, mode: Mode = Mode.ADD
) -> None:
    with BuildSketch(Plane.XY.offset(z[0])) as sketch:
        with Locations(*centers):
            Circle(diameter / 2)
    extrude(sketch.sketch, amount=z[1] - z[0], mode=mode)


def _add_bridges(*, high_fidelity: bool) -> None:
    length, width = BRIDGE_SIZE
    flare = 2 * BRIDGE_FLARE
    if not high_fidelity:
        for x, y in BRIDGES:
            half_x, half_y = (length + flare) / 2, (width + flare) / 2
            add_box((x - half_x, x + half_x), (y - half_y, y + half_y), (FRONT_TOP_Z, BRIDGE_Z[1]))
        return
    offset = (length - BRIDGE_LEG) / 2
    legs = [(x + side * offset, y) for x, y in BRIDGES for side in (-1, 1)]
    for size, height, taper in (
        ((BRIDGE_LEG, width), BRIDGE_Z[1] - FRONT_TOP_Z, 0),
        ((BRIDGE_LEG + flare, width + flare), BRIDGE_FLARE, 45),
    ):
        with BuildSketch(Plane.XY.offset(FRONT_TOP_Z)) as sketch:
            with Locations(*legs):
                Rectangle(*size)
        extrude(sketch.sketch, amount=height, taper=taper)
    with BuildSketch(Plane.XY.offset(BRIDGE_Z[0])) as tops:
        with Locations(*BRIDGES):
            Rectangle(length, width)
    extrude(tops.sketch, amount=BRIDGE_Z[1] - BRIDGE_Z[0])


def build_front_part(*, high_fidelity: bool) -> Part:
    """Build the front plate."""
    wide = PEG_DIAMETER + 2 * PEG_FLARE
    with BuildPart() as part:
        _add_outline(1, (BOTTOM_Z, FRONT_TOP_Z))
        if high_fidelity:
            for side in (-1, 1):
                y = sorted(side * value for value in NOTCH_Y)
                add_box((0, NOTCH_DEPTH), tuple(y), (BOTTOM_Z, FRONT_TOP_Z), Mode.SUBTRACT)
            _cylinders(BOARD_HOLES, PEG_DIAMETER, (FRONT_TOP_Z, BOARD_Z))
            with Locations(*((x, y, FRONT_TOP_Z + PEG_FLARE / 2) for x, y in BOARD_HOLES)):
                Cone(wide / 2, PEG_DIAMETER / 2, PEG_FLARE)
        else:
            _cylinders(BOARD_HOLES, wide, (FRONT_TOP_Z, BOARD_Z))
        _cylinders(BOARD_HOLES, PEG_TIP_DIAMETER, (BOARD_Z, PEG_TOP_Z))
        _add_bridges(high_fidelity=high_fidelity)
        _cylinders(BOARD_HOLES, PEG_HOLE_DIAMETER, (BOTTOM_Z, PEG_TOP_Z), Mode.SUBTRACT)
        _cylinders(HOLES, STANDOFF_HOLE_DIAMETER, (BOTTOM_Z, FRONT_TOP_Z), Mode.SUBTRACT)
    return part.part


def build_front_collision() -> Part:
    """Build the collision model: a slab, with a block for each peg and row of bridges."""
    half = PEG_DIAMETER / 2 + PEG_FLARE
    with BuildPart() as part:
        _add_simple_outline(1, (BOTTOM_Z, FRONT_TOP_Z))
        for x, y in BOARD_HOLES:
            add_box((x - half, x + half), (y - half, y + half), (FRONT_TOP_Z, PEG_TOP_Z))
        # One block covers both bridges of a row.
        half_x = BRIDGE_SIZE[0] / 2 + BRIDGE_FLARE
        half_y = BRIDGE_SIZE[1] / 2 + BRIDGE_FLARE
        x = (min(x for x, _ in BRIDGES) - half_x, max(x for x, _ in BRIDGES) + half_x)
        for y in {y for _, y in BRIDGES}:
            add_box(x, (y - half_y, y + half_y), (FRONT_TOP_Z, BRIDGE_Z[1]))
    return part.part


def build_back_part(*, high_fidelity: bool) -> Part:
    """Build the back plate."""
    holes = tuple((-x, y) for x, y in HOLES)
    wide = FOOT_DIAMETER + 2 * FOOT_FLARE
    with BuildPart() as feet:
        if high_fidelity:
            _cylinders(holes, FOOT_DIAMETER, (BOTTOM_Z, BACK_Z[0]))
            with Locations(*((x, y, BACK_Z[0] - FOOT_FLARE / 2) for x, y in holes)):
                Cone(FOOT_DIAMETER / 2, wide / 2, FOOT_FLARE)
        else:
            _cylinders(holes, wide, (BOTTOM_Z, BACK_Z[0]))
        # The feet end at the edge of the plate.
        _add_outline(-1, (BOTTOM_Z, BACK_Z[0]), Mode.INTERSECT)
    with BuildPart() as part:
        _add_outline(-1, BACK_Z)
        insert(feet.part)
        _cylinders(holes, BACK_HOLE_DIAMETER, (BOTTOM_Z, BACK_Z[1]), Mode.SUBTRACT)
        _cylinders(GRID_HOLES, GRID_HOLE_DIAMETER, BACK_Z, Mode.SUBTRACT)
    return part.part


def build_back_collision() -> Part:
    """Build the collision model: one block, with the room under the plate."""
    with BuildPart() as part:
        _add_simple_outline(-1, (BOTTOM_Z, BACK_Z[1]))
    return part.part


def build_front() -> CadPart:
    """Return all versions of the front plate."""
    return CadPart(
        name='Inner-plate-front',
        high_fidelity=build_front_part(high_fidelity=True),
        low_fidelity=build_front_part(high_fidelity=False),
        collision=build_front_collision(),
        high_fidelity_volume=FRONT_VOLUMES[0],
        low_fidelity_volume=FRONT_VOLUMES[1],
        bbox_min=(0, -MIDDLE_Y, BOTTOM_Z),
        bbox_max=(END_X, MIDDLE_Y, BRIDGE_Z[1]),
        connectors=FRONT_CONNECTORS,
    )


def build_back() -> CadPart:
    """Return all versions of the back plate."""
    return CadPart(
        name='Inner-plate-back',
        high_fidelity=build_back_part(high_fidelity=True),
        low_fidelity=build_back_part(high_fidelity=False),
        collision=build_back_collision(),
        high_fidelity_volume=BACK_VOLUMES[0],
        low_fidelity_volume=BACK_VOLUMES[1],
        bbox_min=(-END_X, -MIDDLE_Y, BOTTOM_Z),
        bbox_max=(0, MIDDLE_Y, BACK_Z[1]),
        connectors=BACK_CONNECTORS,
    )


if __name__ == '__main__':
    export(build_front())
    export(build_back())
