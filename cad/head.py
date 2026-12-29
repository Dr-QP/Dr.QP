"""
Head and its two horns: hold the camera at the front of the body.

The head is a hollow box with slanted faces. Two flanges grip the body plates: the
lower one is under the bottom plate, and the upper one is on the top plate. Inside,
four posts carry the camera board, and a square recess with a round hole leaves room
for its lens. Each horn is a small plate with two spikes, glued into a recess of a
slanted face.

All parts are in the frame of the body, described in body_plates.py, where the
assembled robot has them.

Differences from the Fusion design: the chamfers of 0.4 mm and the rounded edges
where the flanges meet the box are left out, and so are the small chamfers at the tips
of the camera posts.

The low-fidelity model of the head leaves out the recesses of the horns and of the
lens, and draws the camera posts as cylinders. The horns are simple enough to have the
same shape in all versions.
"""

from dataclasses import dataclass

from body_plates import BODY_HEIGHT, HEAD_HOLE
from build123d import (
    BuildPart,
    BuildSketch,
    Circle,
    Cone,
    Cylinder,
    extrude,
    insert,
    Keep,
    Kind,
    Location,
    Locations,
    loft,
    Mode,
    offset,
    Part,
    Plane,
    Polygon,
    Rectangle,
    split,
    Vector,
    Vertex,
)
from part_io import add_box, CadPart, export

Point = tuple[float, float]
Point3 = tuple[float, float, float]

LEFT, RIGHT = 1, -1
# The head is symmetric around this height, except for the recesses of the horns.
CENTER_Z = BODY_HEIGHT / 2


@dataclass(frozen=True)
class SlantedBox:
    """
    A box with slanted faces, symmetric in Y and around CENTER_Z.

    The outlines give one half of the box: the one from above as (X, Y), and the one
    from the side as (X, height above CENTER_Z). The corners lie on a plane that cuts
    the edge between both, given by three points (X, Y, height above CENTER_Z).
    """

    from_above: tuple[Point, ...]
    from_side: tuple[Point, ...]
    corner: tuple[Point3, Point3, Point3]


FRONT_X = 131.763
BACK_X = 94.903
HALF_WIDTH = 25.788
FLANGE_THICKNESS = 2.0
HALF_HEIGHT = CENTER_Z + FLANGE_THICKNESS
OUTSIDE = SlantedBox(
    from_above=(
        (BACK_X, 22.316),
        (98.376, HALF_WIDTH),
        (111.264, HALF_WIDTH),
        (114.591, 24.41),
        (FRONT_X, 12.386),
    ),
    from_side=(
        (BACK_X, HALF_HEIGHT),
        (118.591, HALF_HEIGHT),
        (126.175, 18.109),
        (129.774, 16.334),
        (FRONT_X, 14.942),
    ),
    corner=(
        (118.591, 14.244, HALF_HEIGHT),
        (107.047, HALF_WIDTH, HALF_HEIGHT),
        (FRONT_X, 12.386, 12.5),
    ),
)
# The box starts behind the edge of the plates, and the flanges reach over them.
BOX_BACK_X = 107.203
CAVITY_FRONT_X = 128.763
CAVITY_HALF_HEIGHT = 15.7
CAVITY = SlantedBox(
    from_above=(
        (BOX_BACK_X, 22.788),
        (111.6, 22.788),
        (118.425, 19.962),
        (CAVITY_FRONT_X, 12.723),
    ),
    from_side=(
        (BOX_BACK_X, CAVITY_HALF_HEIGHT),
        (126.194, CAVITY_HALF_HEIGHT),
        (CAVITY_FRONT_X, 13.132),
    ),
    corner=(
        (BOX_BACK_X, 20.01, CAVITY_HALF_HEIGHT),
        (126.194, 9.904, CAVITY_HALF_HEIGHT),
        (111.6, 22.788, 12.359),
    ),
)

# The flanges are screwed to the plates here.
FLANGE_HOLE_DIAMETER = 2.2

# Camera
LENS_HOLE_DIAMETER = 7.8
LENS_RECESS_SIZE = 8.6
LENS_RECESS_DEPTH = 1.5
CAMERA_HOLES = tuple((side * 10.5, z) for side in (-1, 1) for z in (18.4, 30.98))
POST_DIAMETER = 3.5
POST_LENGTH = 1.8
POST_BASE_DIAMETER = 5.9
POST_BASE_LENGTH = 1.2
POST_HOLE_DIAMETER = 1.8

# Horns. Points are in the plane of the recess: X to the outside of the head and up
# along the slope is Y. These are for the left side; X is mirrored on the right.
RECESS_ORIGIN = (119.16, 17.336, 35.705)
RECESS_DEPTH = 0.5
RECESS_OUTLINE = (
    (-1.77, 4.07),
    (-10.08, 0.70),
    (-13.37, -1.80),
    (-14.75, -3.70),
    (-12.37, -7.05),
    (8.20, -1.92),
    (11.50, 0.01),
    (14.37, 4.07),
)
RECESS_DRAFT = 10.0  # degrees
HORN_CLEARANCE = 0.15
HORN_THICKNESS = 0.8
# Each spike as the center and the size of its square base, and its tip
SPIKES = (
    ((2.895, 1.108), 5.774, (6.727, 9.511, 8.5)),
    ((-7.918, -1.944), 4.812, (-4.055, 5.997, 8.5)),
)


def _recess_plane(side: int) -> Plane:
    """Return the floor of the recess for a horn, with Z out of the head."""
    x, y, z = RECESS_ORIGIN
    return Plane(origin=(x, side * y, z), x_dir=(-side, 1, 0), z_dir=(1, side, 2**0.5))


def _facing(plane: Plane) -> Location:
    """Return the connector that meets one on the same plane."""
    return Location(Plane(origin=plane.origin, x_dir=plane.x_dir, z_dir=-plane.z_dir))


# Where other parts attach. The camera looks out along Z, from the center of the lens
# hole.
CONNECTORS = {
    'bottom_plate': Location(Plane(origin=(HEAD_HOLE[0], 0, 0), x_dir=(1, 0, 0), z_dir=(0, 0, 1))),
    'top_plate': Location(
        Plane(origin=(HEAD_HOLE[0], 0, BODY_HEIGHT), x_dir=(1, 0, 0), z_dir=(0, 0, -1))
    ),
    'camera': Location(Plane(origin=(FRONT_X, 0, CENTER_Z), x_dir=(0, 1, 0), z_dir=(1, 0, 0))),
    'horn_left': Location(_recess_plane(LEFT)),
    'horn_right': Location(_recess_plane(RIGHT)),
}
HORN_CONNECTORS = {side: {'head': _facing(_recess_plane(side))} for side in (LEFT, RIGHT)}

# Expected volumes in mm^3
HIGH_FIDELITY_VOLUME = 15_304.2
LOW_FIDELITY_VOLUME = 15_602.9
HORN_VOLUME = 286.7


def _mirrored(half: tuple[Point, ...]) -> list[Point]:
    return [*half, *((x, -y) for x, y in reversed(half))]


def _build_slanted_box(box: SlantedBox) -> Part:
    a, b, c = (Vector(*point) for point in box.corner)
    normal = (b - a).cross(c - a).normalized()
    if normal.X < 0:
        normal = -normal
    with BuildPart() as part:
        with BuildSketch(Plane.XY.offset(CENTER_Z)):
            Polygon(*_mirrored(box.from_above), align=None)
        extrude(amount=CENTER_Z * 2, both=True)
        with BuildSketch(Plane(origin=(0, 0, CENTER_Z), x_dir=(1, 0, 0), z_dir=(0, -1, 0))):
            Polygon(*_mirrored(box.from_side), align=None)
        extrude(amount=HALF_WIDTH * 2, both=True, mode=Mode.INTERSECT)
        for side_y in (-1, 1):
            for side_z in (-1, 1):
                plane = Plane(
                    origin=(a.X, side_y * a.Y, CENTER_Z + side_z * a.Z),
                    z_dir=(normal.X, side_y * normal.Y, side_z * normal.Z),
                )
                split(bisect_by=plane, keep=Keep.BOTTOM)
    return part.part


def _horn_outline(side: int) -> list[Point]:
    return [(side * x, y) for x, y in RECESS_OUTLINE]


def _build_recess(side: int) -> Part:
    with BuildPart() as recess:
        with BuildSketch(_recess_plane(side)):
            Polygon(*_horn_outline(side), align=None)
        # Twice the depth reaches past the slanted face.
        extrude(amount=2 * RECESS_DEPTH, taper=-RECESS_DRAFT)
    return recess.part


def build_part(*, high_fidelity: bool) -> Part:
    """Build the high- or the low-fidelity model of the head."""
    outside, cavity = _build_slanted_box(OUTSIDE), _build_slanted_box(CAVITY)
    inner_face = Plane(origin=(CAVITY_FRONT_X, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    with BuildPart() as part:
        insert(outside)
        insert(cavity, mode=Mode.SUBTRACT)
        # Room for the plates between the flanges
        add_box(
            (BACK_X - 1, BOX_BACK_X), (-HALF_WIDTH, HALF_WIDTH), (0, BODY_HEIGHT), Mode.SUBTRACT
        )
        with Locations(*((HEAD_HOLE[0], side * HEAD_HOLE[1], CENTER_Z) for side in (-1, 1))):
            Cylinder(FLANGE_HOLE_DIAMETER / 2, 3 * CENTER_Z, mode=Mode.SUBTRACT)

        # Posts of the camera, from the inner face backwards
        base, post = POST_BASE_DIAMETER / 2, POST_DIAMETER / 2
        with Locations(*(inner_face.location * Location((*c, 0)) for c in CAMERA_HOLES)):
            with Locations((0, 0, -POST_LENGTH / 2)):
                Cylinder(post if high_fidelity else base, POST_LENGTH)
            if high_fidelity:
                with Locations((0, 0, -POST_BASE_LENGTH / 2)):
                    Cone(post, base, POST_BASE_LENGTH)
            with Locations((0, 0, -POST_LENGTH / 2)):
                Cylinder(POST_HOLE_DIAMETER / 2, POST_LENGTH, mode=Mode.SUBTRACT)

        # The posts next to the slanted corners would stick out of them.
        insert(outside, mode=Mode.INTERSECT)

        with BuildSketch(inner_face):
            with Locations((0, CENTER_Z)):
                Circle(LENS_HOLE_DIAMETER / 2)
        extrude(amount=FRONT_X - CAVITY_FRONT_X, mode=Mode.SUBTRACT)
        if high_fidelity:
            with BuildSketch(inner_face):
                with Locations((0, CENTER_Z)):
                    Rectangle(LENS_RECESS_SIZE, LENS_RECESS_SIZE)
            extrude(amount=LENS_RECESS_DEPTH, mode=Mode.SUBTRACT)
            for side in (LEFT, RIGHT):
                insert(_build_recess(side), mode=Mode.SUBTRACT)
    return part.part


def build_collision() -> Part:
    """Build the collision model: the outside of the head, without its cavity."""
    return _build_slanted_box(OUTSIDE)


def build() -> CadPart:
    """Return all versions of the head."""
    return CadPart(
        name='Head',
        high_fidelity=build_part(high_fidelity=True),
        low_fidelity=build_part(high_fidelity=False),
        collision=build_collision(),
        high_fidelity_volume=HIGH_FIDELITY_VOLUME,
        low_fidelity_volume=LOW_FIDELITY_VOLUME,
        bbox_min=(BACK_X, -HALF_WIDTH, -FLANGE_THICKNESS),
        bbox_max=(FRONT_X, HALF_WIDTH, BODY_HEIGHT + FLANGE_THICKNESS),
        connectors=CONNECTORS,
    )


def build_horn_part(side: int) -> Part:
    """Build the horn of the left or the right side."""
    floor = _recess_plane(side)
    front = floor.offset(HORN_THICKNESS)
    with BuildPart() as part:
        with BuildSketch(floor):
            Polygon(*_horn_outline(side), align=None)
            offset(amount=-HORN_CLEARANCE, kind=Kind.INTERSECTION)
        extrude(amount=HORN_THICKNESS, taper=-RECESS_DRAFT)
        for (x, y), size, (tip_x, tip_y, tip_z) in SPIKES:
            with BuildSketch(front, mode=Mode.PRIVATE) as base:
                with Locations((side * x, y)):
                    Rectangle(size, size)
            tip = Vertex(*floor.from_local_coords(Vector(side * tip_x, tip_y, tip_z)))
            loft(sections=[base.sketch, tip])
    return part.part


def _build_horn(side: int) -> CadPart:
    horn = build_horn_part(side)
    y = sorted((side * 8.891, side * 25.854))
    return CadPart(
        name={LEFT: 'Horn-left', RIGHT: 'Horn-right'}[side],
        high_fidelity=horn,
        low_fidelity=horn,
        collision=horn,
        high_fidelity_volume=HORN_VOLUME,
        low_fidelity_volume=HORN_VOLUME,
        bbox_min=(107.242, y[0], 30.838),
        bbox_max=(131.829, y[1], 48.441),
        connectors=HORN_CONNECTORS[side],
    )


def build_horn_left() -> CadPart:
    """Return all versions of the left horn."""
    return _build_horn(LEFT)


def build_horn_right() -> CadPart:
    """Return all versions of the right horn."""
    return _build_horn(RIGHT)


if __name__ == '__main__':
    export(build())
    export(build_horn_left())
    export(build_horn_right())
