"""
Bottom and top plate of the body: hold the six coxa servos between them.

Both plates have the same shape, apart from the openings for cables and parts. The
top plate is upside down. Each has six seats with a rim around the back of a servo,
a slot for the covers of the servo, and the screw holes of its flange. M3
standoffs join the plates, and carry other parts.

Frame of the body: the origin is at the center of the lower face of the bottom
plate. X points to the head, and Z up. Both plates are built in this frame, where
the assembled robot has them.

Differences from the Fusion design: the holes for the servos have the M2
allowance of the brackets, where Fusion has 2.4 mm. The chamfers of 0.5 mm along
the lower edges, holes and openings, and the small fillets next to the seats are
left out.

The low-fidelity model leaves out the recesses of the seats, and the step along the
edge between them. It keeps the chamfers at the ends of the rims, and so does the
collision model: the brackets on the coxa servos move past them.
"""

from dataclasses import dataclass
from math import cos, hypot, radians, sin

import a1_16
from build123d import (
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
)
from m2_hardware import SCREW_HOLE_DIAMETER
from part_io import CadPart, export

Point = tuple[float, float]

# Height of the body, as in body.urdf.xacro
BODY_HEIGHT = 37.0

# Each leg as the position of its coxa axis and the direction it points to, in
# degrees, as in drqp.urdf.xacro
LEGS = {
    'left_front': ((116.92, 63.87), 45.0),
    'right_front': ((116.92, -63.87), -45.0),
    'left_middle': ((0.0, 103.0), 90.0),
    'right_middle': ((0.0, -103.0), -90.0),
    'left_back': ((-116.92, 63.87), 135.0),
    'right_back': ((-116.92, -63.87), -135.0),
}

# Heights above the outer face of a plate
SEAT_HEIGHT = BODY_HEIGHT / 2 - a1_16.FACE_Z  # the flange of the servo rests here
STEP_HEIGHT = 2.8
PLATE_THICKNESS = 5.0
RIM_HEIGHT = 7.5

# Outline between the seats, for the quarter with positive X and Y: the lines X + Y,
# Y, and X. The step along the edge is narrower.
EDGE_SUM, STEP_SUM = 95.0, 91.89
EDGE_Y, STEP_Y = 53.85, 51.65
EDGE_X, STEP_X = 106.9, 104.9
EDGE_RADIUS = 5.0

# Seat of a servo. X points out of the body from the coxa axis, and Y sideways.
SEAT_END_X = -10.0
SEAT_HALF_WIDTH = 16.0
SEAT_BACK_X = -38.7
SEAT_BACK_RADIUS = 2.0
RIM_THICKNESS = 4.0
RIM_END_CHAMFER = 3.0
RIM_HALF_WIDTH = SEAT_HALF_WIDTH + RIM_THICKNESS
RIM_BACK_X = SEAT_BACK_X - RIM_THICKNESS
SLOT_HALF_WIDTH = a1_16.COVER_HALF_WIDTH
SLOT_BACK_X = -32.5
SERVO_HOLES = (
    *((a1_16.REAR_HOLE_Y, side * a1_16.REAR_HOLE_X) for side in (-1, 1)),
    # The first of the side holes stays free: the seat is too short for it.
    *(
        (a1_16.SIDE_HOLE_FIRST_Y - i * a1_16.SIDE_HOLE_PITCH, side * a1_16.SIDE_HOLE_X)
        for side in (-1, 1)
        for i in range(1, a1_16.SIDE_HOLE_COUNT)
    ),
)

# Holes for M3 screws and standoffs
STANDOFF_HOLE_DIAMETER = 3.4
HEAD_HOLE = (98.90, 18.29)  # the head has its screws here
OUTER_HOLE_X, INNER_HOLE_X = 70.33, 24.12  # of the standoffs that also hold the inner plates
STANDOFF_HOLES = tuple(
    (side_x * x, side_y * y)
    for x, y in ((INNER_HOLE_X, 59.54), (OUTER_HOLE_X, 44.83), HEAD_HOLE)
    for side_x in (-1, 1)
    for side_y in (-1, 1)
)

INNER_PLATE_X = {'front': OUTER_HOLE_X, 'back': -OUTER_HOLE_X}


@dataclass(frozen=True)
class Opening:
    """A rectangular opening, given by its center, size, and angle in degrees."""

    center: Point
    size: tuple[float, float]
    angle: float = 0


BOTTOM_OPENINGS = (
    *(Opening((6.5, side * 42.68), (6.0, 11.0)) for side in (-1, 1)),
    *(
        Opening((side_x * 84.57, side_y * 18.80), (6.0, 11.0), side_x * side_y * 47.3)
        for side_x in (-1, 1)
        for side_y in (-1, 1)
    ),
)
# These go on through the Raspberry Pi 5 deck.
DECK_OPENINGS = (
    *(Opening((0, side * 41.3), (21.0, 11.0)) for side in (-1, 1)),
    Opening((-77.85, 0), (13.0, 28.0)),
)
TOP_OPENINGS = (*DECK_OPENINGS, Opening((90.9, 13.59), (6.0, 16.0)))


def _coxa_connector(axis: Point, angle: float) -> Location:
    """Return the frame between the rear mounting holes of a servo."""
    x, y = cos(radians(angle)), sin(radians(angle))
    return Location(
        Plane(
            origin=(
                axis[0] + a1_16.REAR_HOLE_Y * x,
                axis[1] + a1_16.REAR_HOLE_Y * y,
                BODY_HEIGHT / 2,
            ),
            x_dir=(y, -x, 0),
            z_dir=(0, 0, -1),
        )
    )


# Where other parts attach. The servos are between the plates, so both plates have
# the same connectors for them, which face `rear_mount` of the servo.
COXA_CONNECTORS = {
    f'coxa_{name}': _coxa_connector(axis, angle) for name, (axis, angle) in LEGS.items()
}
BOTTOM_CONNECTORS = {
    **COXA_CONNECTORS,
    # Halfway between the plates, at the center of the body
    'top_plate': Location(Plane(origin=(0, 0, BODY_HEIGHT / 2), x_dir=(1, 0, 0), z_dir=(0, 0, 1))),
    # The flanges of the head are on the outer faces of both plates.
    'head': Location(Plane(origin=(HEAD_HOLE[0], 0, 0), x_dir=(1, 0, 0), z_dir=(0, 0, -1))),
    # The inner plates lie on the inner face, in front of the center and behind it.
    **{
        f'inner_plate_{name}': Location(
            Plane(origin=(x, 0, PLATE_THICKNESS), x_dir=(1, 0, 0), z_dir=(0, 0, 1))
        )
        for name, x in INNER_PLATE_X.items()
    },
}
TOP_CONNECTORS = {
    **COXA_CONNECTORS,
    'bottom_plate': Location(
        Plane(origin=(0, 0, BODY_HEIGHT / 2), x_dir=(1, 0, 0), z_dir=(0, 0, -1))
    ),
    'head': Location(
        Plane(origin=(HEAD_HOLE[0], 0, BODY_HEIGHT), x_dir=(1, 0, 0), z_dir=(0, 0, 1))
    ),
    'deck_standoff': Location(Plane(origin=(0, 0, BODY_HEIGHT), x_dir=(1, 0, 0), z_dir=(0, 0, 1))),
}

# Expected volumes in mm^3, of the bottom and the top plate
HIGH_FIDELITY_VOLUMES = (126_364.5, 123_734.5)
LOW_FIDELITY_VOLUMES = (140_598.9, 137_968.9)
BOTTOM, TOP = 0, 1
OUTER_SIZE = (243.74, 186.0)

SEAT_LOCATIONS = [Location((*axis, 0), (0, 0, angle)) for axis, angle in LEGS.values()]


def _height(plate: int, height: float) -> float:
    """Return Z at a height above the outer face of a plate."""
    return BODY_HEIGHT - height if plate == TOP else height


def _base(plate: int, low: float, high: float) -> Plane:
    """Return the lower plane of a layer between two heights of a plate."""
    return Plane.XY.offset(min(_height(plate, low), _height(plate, high)))


def _edge_polygon(edge_sum: float, edge_y: float, edge_x: float) -> list[Point]:
    """Return the outline between the seats, from its lines."""
    # The ends of the edges are inside the seats.
    seat = LEGS['left_front'][0]
    inside = sum(seat) + SLOT_BACK_X * 2**0.5
    quarter = [
        (edge_x, inside - edge_x),
        (inside - edge_y, edge_y),
        (edge_sum - edge_y, edge_y),
        (RIM_HALF_WIDTH, edge_sum - RIM_HALF_WIDTH),
        (RIM_HALF_WIDTH, LEGS['left_middle'][0][1] + RIM_BACK_X + RIM_THICKNESS),
    ]
    half = [*quarter, *((-x, y) for x, y in reversed(quarter))]
    return [*half, *((x, -y) for x, y in reversed(half))]


def _add_web(plate: int, heights: tuple[float, float], edges: tuple[float, float, float]) -> None:
    """Add a layer between the seats."""
    low, high = heights
    corner = (edges[0] - edges[1], edges[1])
    with BuildSketch(_base(plate, low, high)) as sketch:
        Polygon(*_edge_polygon(*edges), align=None)
        corners = [
            vertex
            for vertex in sketch.vertices()
            if abs(abs(vertex.X) - corner[0]) < 0.01 and abs(abs(vertex.Y) - corner[1]) < 0.01
        ]
        fillet(corners, EDGE_RADIUS)
    extrude(sketch.sketch, amount=high - low)


def _seat_outline(half_width: float, back_x: float, end_chamfer: float) -> list[Point]:
    half = [(back_x, half_width), (SEAT_END_X - end_chamfer, half_width)]
    if end_chamfer:
        half.append((SEAT_END_X, half_width - end_chamfer))
    return [*half, *((x, -y) for x, y in reversed(half))]


def _add_seat_shapes(
    plate: int,
    heights: tuple[float, float],
    outline: list[Point],
    back_radius: float,
    mode: Mode = Mode.ADD,
) -> None:
    """Add or cut the same outline at each servo."""
    low, high = heights
    with BuildSketch(_base(plate, low, high)) as sketch:
        with Locations(*SEAT_LOCATIONS):
            Polygon(*outline, align=None)
        if back_radius:
            backs = [
                location * Location((outline[0][0], y))
                for location in SEAT_LOCATIONS
                for y in (outline[0][1], -outline[0][1])
            ]
            corners = [
                vertex
                for vertex in sketch.vertices()
                if any(
                    hypot(vertex.X - b.position.X, vertex.Y - b.position.Y) < 0.01 for b in backs
                )
            ]
            fillet(corners, back_radius)
    extrude(sketch.sketch, amount=high - low, mode=mode)


def _cut_holes(plate: int, centers: list[Point], diameter: float) -> None:
    with BuildSketch(_base(plate, 0, RIM_HEIGHT)) as sketch:
        with Locations(*centers):
            Circle(diameter / 2)
    extrude(sketch.sketch, amount=RIM_HEIGHT, mode=Mode.SUBTRACT)


def _cut_openings(plate: int) -> None:
    with BuildSketch(_base(plate, 0, RIM_HEIGHT)) as sketch:
        for opening in (BOTTOM_OPENINGS, TOP_OPENINGS)[plate]:
            with Locations(opening.center):
                Rectangle(*opening.size, rotation=opening.angle)
    extrude(sketch.sketch, amount=RIM_HEIGHT, mode=Mode.SUBTRACT)


def servo_hole_center(leg: str, hole: Point) -> Point:
    """Return where a hole of the servo of a leg is in the body."""
    axis, angle = LEGS[leg]
    place = Location((*axis, 0), (0, 0, angle)) * Location(hole)
    return place.position.X, place.position.Y


def servo_hole_centers() -> list[Point]:
    """Return the holes for the screws of all six servos."""
    return [servo_hole_center(leg, hole) for leg in LEGS for hole in SERVO_HOLES]


def build_part(plate: int, *, high_fidelity: bool) -> Part:
    """Build the bottom or the top plate."""
    edges, step = (EDGE_SUM, EDGE_Y, EDGE_X), (STEP_SUM, STEP_Y, STEP_X)
    rim = _seat_outline(RIM_HALF_WIDTH, RIM_BACK_X, RIM_END_CHAMFER)
    seat = _seat_outline(SEAT_HALF_WIDTH, SEAT_BACK_X, 0)
    slot = _seat_outline(SLOT_HALF_WIDTH, SLOT_BACK_X, 0)
    with BuildPart() as part:
        if high_fidelity:
            _add_web(plate, (0, STEP_HEIGHT), edges)
            _add_web(plate, (STEP_HEIGHT, PLATE_THICKNESS), step)
        else:
            _add_web(plate, (0, PLATE_THICKNESS), edges)
        _add_seat_shapes(plate, (0, RIM_HEIGHT), rim, RIM_THICKNESS + SEAT_BACK_RADIUS)
        if high_fidelity:
            _add_seat_shapes(
                plate, (SEAT_HEIGHT, RIM_HEIGHT), seat, SEAT_BACK_RADIUS, Mode.SUBTRACT
            )
        _add_seat_shapes(plate, (0, RIM_HEIGHT), slot, 0, Mode.SUBTRACT)
        _cut_openings(plate)
        _cut_holes(plate, servo_hole_centers(), SCREW_HOLE_DIAMETER)
        _cut_holes(plate, STANDOFF_HOLES, STANDOFF_HOLE_DIAMETER)
    return part.part


def build_collision(plate: int) -> Part:
    """Build the collision model: one flat block, with the ends of the seats."""
    corners = _edge_polygon(EDGE_SUM, EDGE_Y, EDGE_X)
    # Straight edges between the seats cover the inner corners next to them.
    inner = EDGE_SUM - EDGE_Y
    outline = [point for point in corners if abs(point[0]) != inner]
    with BuildPart() as collision:
        with BuildSketch(_base(plate, 0, RIM_HEIGHT)) as sketch:
            Polygon(*outline, align=None)
            with Locations(*SEAT_LOCATIONS):
                Polygon(*_seat_outline(RIM_HALF_WIDTH, RIM_BACK_X, RIM_END_CHAMFER), align=None)
        extrude(sketch.sketch, amount=RIM_HEIGHT)
    return collision.part


def _build(plate: int) -> CadPart:
    extent_x, extent_y = OUTER_SIZE
    z = sorted((_height(plate, 0), _height(plate, RIM_HEIGHT)))
    return CadPart(
        name=('Bottom-plate', 'Top-plate')[plate],
        high_fidelity=build_part(plate, high_fidelity=True),
        low_fidelity=build_part(plate, high_fidelity=False),
        collision=build_collision(plate),
        high_fidelity_volume=HIGH_FIDELITY_VOLUMES[plate],
        low_fidelity_volume=LOW_FIDELITY_VOLUMES[plate],
        bbox_min=(-extent_x / 2, -extent_y / 2, z[0]),
        bbox_max=(extent_x / 2, extent_y / 2, z[1]),
        connectors=(BOTTOM_CONNECTORS, TOP_CONNECTORS)[plate],
    )


def build_bottom() -> CadPart:
    """Return all versions of the bottom plate."""
    return _build(BOTTOM)


def build_top() -> CadPart:
    """Return all versions of the top plate."""
    return _build(TOP)


if __name__ == '__main__':
    export(build_bottom())
    export(build_top())
