"""
Output horn of the A1-16 servo, for CNC machining in metal.

It replaces the plastic horn of the servo, whose square socket wears round on the
metal output shaft. The shape comes from the horns that were printed for Dr.QP.
The disc, its height and its hole circle match the manufacturer's drawing and
model, linked in `a1_16.py`. Those files show neither the hub nor the shaft.

Unlike the manufacturer's horn, this one has no recess for the head of the center
screw. The head sits on the face, inside the axis hole of the bracket, and there
is twice as much metal under it. The screw reaches 1.5 mm less far into the shaft.

The corners of the socket have reliefs, because a round cutter leaves a radius
that the corners of the shaft would touch. The four rim holes are drilled for
M2x0.4 threads, which the drawing for the machine shop has to ask for.

Frame: the same as the `horn` connector of the servo. The origin is on the output
axis, in the face that carries the bracket. Z points out of the servo, and X at
the groove that marks the zero position.

The low-fidelity model leaves out the chamfers, the groove and the corner reliefs,
and draws the socket as the round hole that fits inside it.
"""

from math import sqrt

import a1_16
from build123d import (
    Align,
    Axis,
    BuildPart,
    BuildSketch,
    chamfer,
    Circle,
    Cone,
    Cylinder,
    extrude,
    GeomType,
    Location,
    Locations,
    Mode,
    Part,
    Plane,
    PolarLocations,
    Polygon,
    RegularPolygon,
)
from part_io import CadPart, export

# Disc, the same as on the original horn
RADIUS = a1_16.HORN_RADIUS
THICKNESS = a1_16.HORN_TOP_Z - a1_16.HORN_BOTTOM_Z
HOLE_CIRCLE_RADIUS = a1_16.HORN_HOLE_CIRCLE_RADIUS
HOLE_COUNT = a1_16.HORN_HOLE_COUNT
TAP_DRILL_DIAMETER = 1.6  # for M2x0.4
COUNTERSINK_RADIUS = 1.4
GROOVE_RADIUS = 0.5
GROOVE_DEPTH = 0.25
EDGE_CHAMFER = 0.2

# Hub around the shaft
HUB_RADIUS = 4.375
BOTTOM_Z = -6.3
SCREW_HOLE_DIAMETER = 3.2

# Output shaft: a square with one corner cut off. These are nominal sizes, not
# measured ones. The socket of the printed horns is 4.1 mm wide.
SHAFT_WIDTH = 4.0
SHAFT_CUT_CORNER_DISTANCE = 2.05  # from the axis
SHAFT_END_Z = -3.0

# Socket
SHAFT_CLEARANCE = 0.03  # on the width
CUT_CORNER_CLEARANCE = 0.1  # the flats carry the torque, not the cut corner
SOCKET_WIDTH = SHAFT_WIDTH + SHAFT_CLEARANCE
SOCKET_CUT_CORNER_DISTANCE = SHAFT_CUT_CORNER_DISTANCE + CUT_CORNER_CLEARANCE
RELIEF_RADIUS = 0.5  # common for aluminum; other metals often need 0.75

COLLISION_SIDES = 8

# Where other parts attach
CONNECTORS = {
    # The face that carries the bracket. On a servo it coincides with the `horn`
    # connector, in the same direction, because it takes the place of that horn.
    'face': Location((0, 0, 0)),
    # The end of the shaft, with Z out of the socket. The servo model has no
    # connector for it, because that model includes a horn.
    'shaft': Location(Plane(origin=(0, 0, SHAFT_END_Z), x_dir=(1, 0, 0), z_dir=(0, 0, -1))),
}

# Expected volumes in mm^3
HIGH_FIDELITY_VOLUME = 1_696.7
LOW_FIDELITY_VOLUME = 1_716.4


def socket_outline(width: float, cut_corner_distance: float) -> list[tuple[float, float]]:
    """Return the corners of a square whose +X -Y corner is cut off."""
    half = width / 2
    cut = cut_corner_distance * sqrt(2) - half
    return [(-half, -half), (cut, -half), (half, -cut), (half, half), (-half, half)]


def build_part(*, high_fidelity: bool) -> Part:
    """Build the horn."""
    top = (Align.CENTER, Align.CENTER, Align.MAX)
    with BuildPart() as horn:
        Cylinder(RADIUS, THICKNESS, align=top)
        Cylinder(HUB_RADIUS, -BOTTOM_Z, align=top)
        if high_fidelity:
            circles = horn.edges().filter_by(GeomType.CIRCLE)
            outer = [edge for edge in circles if edge.radius == RADIUS]
            outer += circles.group_by(Axis.Z)[0]
            chamfer(outer, EDGE_CHAMFER)
            _cut_groove()
        _cut_rim_holes(countersinks=high_fidelity)
        Cylinder(SCREW_HOLE_DIAMETER / 2, -BOTTOM_Z, align=top, mode=Mode.SUBTRACT)
        _cut_socket(exact=high_fidelity)
    return horn.part


def _cut_groove() -> None:
    with Locations((RADIUS + GROOVE_RADIUS - GROOVE_DEPTH, 0, 0)):
        Cylinder(GROOVE_RADIUS, 2 * THICKNESS + 1, mode=Mode.SUBTRACT)


def _cut_rim_holes(*, countersinks: bool) -> None:
    top = (Align.CENTER, Align.CENTER, Align.MAX)
    with PolarLocations(HOLE_CIRCLE_RADIUS, HOLE_COUNT):
        Cylinder(TAP_DRILL_DIAMETER / 2, THICKNESS, align=top, mode=Mode.SUBTRACT)
        if countersinks:
            drill = TAP_DRILL_DIAMETER / 2
            depth = COUNTERSINK_RADIUS - drill
            Cone(drill, COUNTERSINK_RADIUS, depth, align=top, mode=Mode.SUBTRACT)


def _cut_socket(*, exact: bool) -> None:
    half = SOCKET_WIDTH / 2
    with BuildSketch(Plane.XY.offset(SHAFT_END_Z)) as sketch:
        if exact:
            Polygon(*socket_outline(SOCKET_WIDTH, SOCKET_CUT_CORNER_DISTANCE), align=None)
            # Each relief passes through the corner, so it does not thin the hub
            center = half - RELIEF_RADIUS / sqrt(2)
            with Locations((-center, -center), (-center, center), (center, center)):
                Circle(RELIEF_RADIUS)
        else:
            Circle(half)
    extrude(sketch.sketch, amount=BOTTOM_Z - SHAFT_END_Z, mode=Mode.SUBTRACT)


def build_collision() -> Part:
    """Build the collision model: a prism for the disc, and one for the hub."""
    with BuildPart() as collision:
        for radius, depth in ((RADIUS, THICKNESS), (HUB_RADIUS, -BOTTOM_Z)):
            with BuildSketch() as sketch:
                RegularPolygon(
                    radius,
                    COLLISION_SIDES,
                    major_radius=False,
                    rotation=180 / COLLISION_SIDES,
                )
            extrude(sketch.sketch, amount=-depth)
    return collision.part


def build() -> CadPart:
    """Return all versions of the horn."""
    return CadPart(
        name='Servo-horn',
        high_fidelity=build_part(high_fidelity=True),
        low_fidelity=build_part(high_fidelity=False),
        collision=build_collision(),
        high_fidelity_volume=HIGH_FIDELITY_VOLUME,
        low_fidelity_volume=LOW_FIDELITY_VOLUME,
        bbox_min=(-RADIUS, -RADIUS, BOTTOM_Z),
        bbox_max=(RADIUS, RADIUS, 0),
        connectors=CONNECTORS,
    )


if __name__ == '__main__':
    export(build())
