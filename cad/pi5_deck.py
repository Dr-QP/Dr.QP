"""
Raspberry Pi 5 deck: carries the Raspberry Pi and its batteries above the body.

It has four parts. The standoff lifts the deck off the top plate, and reaches to the
back, where it holds the main battery. The deck lies on the standoff. The battery
holder hangs through the window of the deck, and rests on it with a tab at each side.
It has two halves: the front one plugs into the back one, which also carries the
Raspberry Pi on four posts.

All parts are in the frame of the body, described in body_plates.py, where the
assembled robot has them.

Differences from the Fusion design: the tabs, where the holder is screwed to the
deck, are separate bodies there, which reach 0.5 mm into the wall of the holder. Here
they are part of it. The holes for the Raspberry Pi are 58 mm apart along X, as on the
board, where Fusion has 58.09 mm. The chamfers of 0.3 to 0.7 mm at the edges and holes
are left out.

The low-fidelity models draw the posts as cylinders, without the flare. The standoff
and the deck keep the rounded corners of their outlines, which add material in the
inner corners. The battery holder leaves out the bays of the batteries, the vents, the
openings for cables, and the socket of the joint. The front half keeps its plug, which
overlaps the solid back half.
"""

from math import radians, tan

import a1_16
from body_plates import (
    BODY_HEIGHT,
    DECK_OPENINGS,
    HEAD_HOLE,
    servo_hole_center,
    STANDOFF_HOLE_DIAMETER,
    STANDOFF_HOLES,
)
from build123d import (
    BuildPart,
    BuildSketch,
    Cone,
    Cylinder,
    extrude,
    fillet,
    insert,
    Location,
    Locations,
    loft,
    Mode,
    Part,
    Plane,
    Polygon,
    Rectangle,
    RectangleRounded,
    RegularPolygon,
    Sketch,
    Torus,
)
from part_io import add_box, CadPart, export

Point = tuple[float, float]
Range = tuple[float, float]
Corner = tuple[Point, float]  # where two edges meet, and the radius there

# Outline of the standoff and the deck, for the quarter with positive X and Y. Only the
# standoff reaches further back.
FRONT_X = 92.243
STANDOFF_BACK_X = -122.243
SIDE_Y = 49.85
MIDDLE_Y = 63.928
OUTER_CORNERS: tuple[Corner, ...] = (
    ((39.49, SIDE_Y), 9.0),
    ((25.41, MIDDLE_Y), 5.0),
)
OUTER_CORNER_RADIUS = 5.0

# Heights
STANDOFF_Z = (BODY_HEIGHT, 49.0)
FRAME_THICKNESS = 2.0
FRAME_Z = STANDOFF_Z[1] - FRAME_THICKNESS
DECK_THICKNESS = 1.5
DECK_Z = (STANDOFF_Z[1], STANDOFF_Z[1] + DECK_THICKNESS)
BOSS_TOP_Z = 51.6

# Standoff: a frame on eight pillars, where the plates have their standoffs, and two
# posts at the back. These stand on the screws of the coxa servos.
WINDOW_END_X = 86.243
WINDOW_CORNERS: tuple[Corner, ...] = (
    ((WINDOW_END_X, 39.35), 5.0),
    ((31.74, 39.35), 19.5),
    ((17.66, 53.428), 5.0),
    ((-24.46, 53.428), 5.0),
    ((-38.54, 39.35), 19.5),
    ((-WINDOW_END_X, 39.35), 5.0),
)
PILLARS = tuple(hole for hole in STANDOFF_HOLES if abs(hole[0]) != HEAD_HOLE[0])
PILLAR_DIAMETER = 7.2
PILLAR_FLARE = 2.0  # radius of the rounding under the frame
BACK_POSTS = tuple(
    servo_hole_center(
        f'{side}_back', (a1_16.SIDE_HOLE_FIRST_Y - a1_16.SIDE_HOLE_PITCH, sign * a1_16.SIDE_HOLE_X)
    )
    for side, sign in (('left', 1), ('right', -1))
)
BACK_POST_DIAMETER = 8.0
BACK_POST_HOLES = ((2.4, (BODY_HEIGHT, 40.25)), (3.8, (40.25, STANDOFF_Z[1])))

# Deck
DECK_WINDOW_X = (-14.257, 81.743)
DECK_WINDOW_HALF_WIDTH = 33.0
# More room next to the tabs of the holder: half the width at the window, at 45 degrees
DECK_NOTCH_HALF_WIDTH = 11.5
DECK_NOTCH_DEPTH = 1.0
TAB_HOLES = ((33.743, 38.5), (33.743, -38.5))
BOSS_DIAMETER = 7.9
BOSS_HOLE_DIAMETER = 3.9

# Battery holder
HOLDER_X = (-13.757, 81.243)
JOINT_X = -3.757  # the front half ends here
HOLDER_HALF_WIDTH = 32.5
HOLDER_Z = (37.1, 62.5)
HOLDER_RADIUS = 3.0
HOLDER_CENTER_Z = sum(HOLDER_Z) / 2
BAY_HALF_WIDTH = 30.2
BAYS_Z = ((39.6, 49.0), (50.6, 60.0))
BAY_RADIUS = 4.2
# Bars across both ends keep the batteries in.
BARS_Y = ((-17.5, -12.5), (12.5, 17.5))
BAR_THICKNESS = 1.0
# The plug of the front half and the socket of the back half have a snap fit.
PLUG_LENGTH = 5.0
PLUG_HALF_WIDTH = 31.5
PLUG_HALF_HEIGHT = 11.7
PLUG_RADIUS = 2.0
PLUG_CLEARANCE = 0.1
SNAP_X = -1.257
SNAP_DEPTH = 0.5  # and half its width
SNAP_Z = (44.8, 54.8)
# Openings for cables in the front half
CABLE_X = (HOLDER_X[0], -8.757)
CABLES_Z = ((42.8, 45.8), (53.8, 56.8))
CABLE_OVERCUT = 1.0  # past the wall, into the bay

VENT_RADIUS = 5.0
VENT_PITCH = 14.0
VENT_FIRST_X = 8.66
VENT_COLUMN_PITCH = VENT_PITCH * 3**0.5 / 2
VENT_COLUMNS = (
    (-0.5, 0.5),  # there is a post on each side
    (-1, 0, 1),
    (-1.5, -0.5, 0.5, 1.5),
    (-1, 0, 1),
    (-1.5, -0.5, 0.5, 1.5),
    (-1, 0, 1),
)
VENTS = tuple(
    (VENT_FIRST_X + column * VENT_COLUMN_PITCH, row * VENT_PITCH)
    for column, rows in enumerate(VENT_COLUMNS)
    for row in rows
)

# Raspberry Pi 5. The screws come from below, through the holder.
PI_CENTER = (38.698, 0.142)
PI_HOLE_PITCH = (58.0, 49.0)
PI_HOLES = tuple(
    (PI_CENTER[0] + x * PI_HOLE_PITCH[0] / 2, PI_CENTER[1] + y * PI_HOLE_PITCH[1] / 2)
    for x in (-1, 1)
    for y in (-1, 1)
)
PI_POST_TOP_Z = 64.8
PI_POST_DIAMETERS = (9.26, 4.7)  # at the holder and at the top
PI_HOLE_DIAMETER = 2.728
PI_HEAD_DIAMETER = 4.7
PI_HEAD_SEAT_Z = 62.4

# Tab at each side of the holder. It narrows from its root to the screw.
TAB_Z = (BOSS_TOP_Z, 54.6)
TAB_CENTER_Z = sum(TAB_Z) / 2
TAB_HOLE_DIAMETER = 3.3
TAB_ROOT = 2.0  # wider by this much at the holder, at 45 degrees
TAB_OUTLINE = ((-10.0, 34.5), (10.0, 34.5), (2.0, 42.5), (-2.0, 42.5))  # X from the hole


def _on_z(x: float, z: float, up: int, y: float = 0) -> Location:
    """Return a connector on a horizontal face."""
    return Location(Plane(origin=(x, y, z), x_dir=(1, 0, 0), z_dir=(0, 0, up)))


def _on_joint(direction: int) -> Location:
    """Return the connector between the halves of the battery holder."""
    origin = (JOINT_X, 0, HOLDER_CENTER_Z)
    return Location(Plane(origin=origin, x_dir=(0, 1, 0), z_dir=(direction, 0, 0)))


# Where other parts attach
STANDOFF_CONNECTORS = {
    'top_plate': _on_z(0, STANDOFF_Z[0], -1),
    'deck': _on_z(0, STANDOFF_Z[1], 1),
}
DECK_CONNECTORS = {
    'standoff': _on_z(0, DECK_Z[0], -1),
    # Halfway between the bosses
    'battery_holder': _on_z(TAB_HOLES[0][0], BOSS_TOP_Z, 1),
}
HOLDER_BACK_CONNECTORS = {
    'deck': _on_z(TAB_HOLES[0][0], BOSS_TOP_Z, -1),
    'front_half': _on_joint(-1),
    # The center of the four mounting holes
    'raspberry_pi': _on_z(PI_CENTER[0], PI_POST_TOP_Z, 1, PI_CENTER[1]),
}
HOLDER_FRONT_CONNECTORS = {'back_half': _on_joint(1)}

# Expected volumes in mm^3, of the high- and the low-fidelity version
STANDOFF_VOLUMES = (19_387.4, 23_257.1)
DECK_VOLUMES = (19_433.7, 19_499.7)
HOLDER_BACK_VOLUMES = (36_685.4, 141_211.8)
HOLDER_FRONT_VOLUMES = (7_331.2, 23_791.6)


def _cylinders(
    centers: tuple[Point, ...], diameter: float, z: Range, mode: Mode = Mode.ADD
) -> None:
    with Locations(*((x, y, sum(z) / 2) for x, y in centers)):
        Cylinder(diameter / 2, z[1] - z[0], mode=mode)


def _mirrored(half: tuple[Corner, ...]) -> tuple[Corner, ...]:
    """Return all corners from those with positive Y."""
    return (*half, *(((x, -y), radius) for (x, y), radius in reversed(half)))


def _outer_corners(back_x: float) -> tuple[Corner, ...]:
    return _mirrored(
        (
            ((FRONT_X, SIDE_Y), OUTER_CORNER_RADIUS),
            *OUTER_CORNERS,
            *(((-x, y), radius) for (x, y), radius in reversed(OUTER_CORNERS)),
            ((back_x, SIDE_Y), OUTER_CORNER_RADIUS),
        )
    )


def _rounded_polygon(corners: tuple[Corner, ...], z: float) -> Sketch:
    with BuildSketch(Plane.XY.offset(z)) as sketch:
        Polygon(*(point for point, _ in corners), align=None)
        for (x, y), radius in corners:
            corner = min(sketch.vertices(), key=lambda v: (v.X - x) ** 2 + (v.Y - y) ** 2)
            fillet(corner, radius)
    return sketch.sketch


def build_standoff_part(*, high_fidelity: bool) -> Part:
    """Build the standoff."""
    outline = _outer_corners(STANDOFF_BACK_X)
    flare = PILLAR_DIAMETER / 2 + PILLAR_FLARE
    with BuildPart() as pillars:
        if high_fidelity:
            flare_z = FRAME_Z - PILLAR_FLARE
            _cylinders(PILLARS, 2 * flare, (flare_z, FRAME_Z))
            with Locations(*((x, y, flare_z) for x, y in PILLARS)):
                Torus(flare, PILLAR_FLARE, mode=Mode.SUBTRACT)
            _cylinders(PILLARS, PILLAR_DIAMETER, (STANDOFF_Z[0], FRAME_Z))
        else:
            _cylinders(PILLARS, 2 * flare, (STANDOFF_Z[0], FRAME_Z))
        # The flares end at the edge of the frame.
        extrude(
            _rounded_polygon(outline, STANDOFF_Z[0]),
            amount=STANDOFF_Z[1] - STANDOFF_Z[0],
            mode=Mode.INTERSECT,
        )
    with BuildPart() as part:
        extrude(_rounded_polygon(outline, FRAME_Z), amount=FRAME_THICKNESS)
        extrude(
            _rounded_polygon(_mirrored(WINDOW_CORNERS), FRAME_Z),
            amount=FRAME_THICKNESS,
            mode=Mode.SUBTRACT,
        )
        insert(pillars.part)
        _cylinders(BACK_POSTS, BACK_POST_DIAMETER, (STANDOFF_Z[0], FRAME_Z))
        _cylinders(PILLARS, STANDOFF_HOLE_DIAMETER, STANDOFF_Z, Mode.SUBTRACT)
        for diameter, z in BACK_POST_HOLES:
            _cylinders(BACK_POSTS, diameter, z, Mode.SUBTRACT)
    return part.part


def _add_outline_block(x: Range, z: Range) -> None:
    """Add a plain block around the outline, between two X coordinates."""
    ((inner_x, _), radius), ((middle_x, _), _) = OUTER_CORNERS
    # The slanted edge starts where the rounding of the inner corner ends.
    inner_x += radius * tan(radians(45 / 2))
    half = (
        (x[1], SIDE_Y),
        (inner_x, SIDE_Y),
        (middle_x, MIDDLE_Y),
        (-middle_x, MIDDLE_Y),
        (-inner_x, SIDE_Y),
        (x[0], SIDE_Y),
    )
    with BuildSketch(Plane.XY.offset(z[0])) as sketch:
        Polygon(*half, *((px, -py) for px, py in reversed(half)), align=None)
    extrude(sketch.sketch, amount=z[1] - z[0])


def build_standoff_collision() -> Part:
    """Build the collision model: a slab, a block around the pillars, and the posts."""
    pillar_end = max(x for x, _ in PILLARS) + PILLAR_DIAMETER / 2 + PILLAR_FLARE
    with BuildPart() as part:
        _add_outline_block((STANDOFF_BACK_X, FRONT_X), (FRAME_Z, STANDOFF_Z[1]))
        _add_outline_block((-pillar_end, pillar_end), (STANDOFF_Z[0], FRAME_Z))
        # The bracket of the coxa turns past the posts.
        with BuildSketch(Plane.XY.offset(STANDOFF_Z[0])) as posts:
            with Locations(*BACK_POSTS):
                RegularPolygon(BACK_POST_DIAMETER / 2, 8, major_radius=False)
        extrude(posts.sketch, amount=FRAME_Z - STANDOFF_Z[0])
    return part.part


def build_deck_part(*, high_fidelity: bool) -> Part:
    """Build the deck."""
    x, y = DECK_WINDOW_X, DECK_WINDOW_HALF_WIDTH
    with BuildPart() as part:
        extrude(_rounded_polygon(_outer_corners(-FRONT_X), DECK_Z[0]), amount=DECK_THICKNESS)
        add_box(x, (-y, y), DECK_Z, Mode.SUBTRACT)
        with BuildSketch(Plane.XY.offset(DECK_Z[0])) as openings:
            if high_fidelity:
                wide = DECK_NOTCH_HALF_WIDTH
                half = ((-wide, y), (DECK_NOTCH_DEPTH - wide, y + DECK_NOTCH_DEPTH))
                half = (*half, *((-px, py) for px, py in reversed(half)))
                for side in (-1, 1):
                    points = ((TAB_HOLES[0][0] + px, side * py) for px, py in half)
                    Polygon(*points, align=None)
            for opening in DECK_OPENINGS:
                with Locations(opening.center):
                    Rectangle(*opening.size)
        extrude(openings.sketch, amount=DECK_THICKNESS, mode=Mode.SUBTRACT)
        _cylinders(TAB_HOLES, BOSS_DIAMETER, (DECK_Z[0], BOSS_TOP_Z))
        _cylinders(TAB_HOLES, BOSS_HOLE_DIAMETER, (DECK_Z[0], BOSS_TOP_Z), Mode.SUBTRACT)
        _cylinders(PILLARS, STANDOFF_HOLE_DIAMETER, DECK_Z, Mode.SUBTRACT)
    return part.part


def build_deck_collision() -> Part:
    """Build the collision model: a slab with a block for each boss."""
    half = BOSS_DIAMETER / 2
    with BuildPart() as part:
        _add_outline_block((-FRONT_X, FRONT_X), DECK_Z)
        for x, y in TAB_HOLES:
            add_box((x - half, x + half), (y - half, y + half), (DECK_Z[1], BOSS_TOP_Z))
    return part.part


def _add_tube(x: Range, half_width: float, z: Range, radius: float, mode: Mode = Mode.ADD) -> None:
    """Add or cut a bar along X with rounded edges."""
    with BuildSketch(Plane.YZ.offset(x[0])) as sketch:
        with Locations((0, sum(z) / 2)):
            RectangleRounded(2 * half_width, z[1] - z[0], radius)
    extrude(sketch.sketch, amount=x[1] - x[0], mode=mode)


def _add_plug(clearance: float, mode: Mode = Mode.ADD) -> None:
    """Add the plug, or cut the socket for it."""
    x = (JOINT_X, JOINT_X + PLUG_LENGTH)
    half_width = PLUG_HALF_WIDTH + clearance
    half_height = PLUG_HALF_HEIGHT + clearance
    z = (HOLDER_CENTER_Z - half_height, HOLDER_CENTER_Z + half_height)
    _add_tube(x, half_width, z, PLUG_RADIUS + clearance, mode)
    with BuildSketch(Plane.XY.offset(SNAP_Z[0])) as snaps:
        for side in (-1, 1):
            edge = side * half_width
            Polygon(
                (SNAP_X - SNAP_DEPTH, edge),
                (SNAP_X + SNAP_DEPTH, edge),
                (SNAP_X, edge + side * SNAP_DEPTH),
                align=None,
            )
    extrude(snaps.sketch, amount=SNAP_Z[1] - SNAP_Z[0], mode=mode)


def _cut_bays(x: Range, bars_x: Range) -> None:
    """Cut the bays for the batteries, except for the bars across their end."""
    with BuildPart(mode=Mode.PRIVATE) as bays:
        for z in BAYS_Z:
            _add_tube(x, BAY_HALF_WIDTH, z, BAY_RADIUS)
        for y in BARS_Y:
            add_box(bars_x, y, HOLDER_Z, Mode.SUBTRACT)
    insert(bays.part, mode=Mode.SUBTRACT)


def _add_tab(side: int) -> None:
    """Add a tab with its root on the side of the holder, without its hole."""
    hole_x = TAB_HOLES[0][0]
    outer_x, outer_y = TAB_OUTLINE[1]
    thickness = TAB_Z[1] - TAB_Z[0]
    sections = []
    for y, wider in ((HOLDER_HALF_WIDTH, 2 * TAB_ROOT), (outer_y, 0)):
        plane = Plane(origin=(hole_x, side * y, TAB_CENTER_Z), x_dir=(1, 0, 0), z_dir=(0, side, 0))
        with BuildSketch(plane, mode=Mode.PRIVATE) as section:
            Rectangle(2 * outer_x + wider, thickness + wider)
        sections.append(section.sketch)
    loft(sections)
    with BuildSketch(Plane.XY.offset(TAB_Z[0])) as sketch:
        Polygon(*((hole_x + x, side * y) for x, y in TAB_OUTLINE), align=None)
    extrude(sketch.sketch, amount=thickness)


def build_holder_back_part(*, high_fidelity: bool) -> Part:
    """Build the back half of the battery holder."""
    x = (JOINT_X, HOLDER_X[1])
    with BuildPart() as part:
        _add_tube(x, HOLDER_HALF_WIDTH, HOLDER_Z, HOLDER_RADIUS)
        for side in (-1, 1):
            _add_tab(side)
        _cylinders(TAB_HOLES, TAB_HOLE_DIAMETER, TAB_Z, Mode.SUBTRACT)
        base, top = PI_POST_DIAMETERS
        post_z = (HOLDER_Z[1], PI_POST_TOP_Z)
        if high_fidelity:
            with Locations(*((*hole, sum(post_z) / 2) for hole in PI_HOLES)):
                Cone(base / 2, top / 2, post_z[1] - post_z[0])
            _add_plug(PLUG_CLEARANCE, Mode.SUBTRACT)
            _cut_bays((JOINT_X, x[1]), (x[1] - BAR_THICKNESS, x[1]))
            with BuildSketch(Plane.XY.offset(HOLDER_Z[0])) as vents:
                with Locations(*VENTS):
                    RegularPolygon(VENT_RADIUS, 6)
            extrude(vents.sketch, amount=HOLDER_Z[1] - HOLDER_Z[0], mode=Mode.SUBTRACT)
            _cylinders(PI_HOLES, PI_HEAD_DIAMETER, (HOLDER_Z[0], PI_HEAD_SEAT_Z), Mode.SUBTRACT)
        else:
            _cylinders(PI_HOLES, base, post_z)
        _cylinders(PI_HOLES, PI_HOLE_DIAMETER, (PI_HEAD_SEAT_Z, PI_POST_TOP_Z), Mode.SUBTRACT)
    return part.part


def build_holder_back_collision() -> Part:
    """Build the collision model: a box, with one for each post and tab."""
    half = PI_POST_DIAMETERS[0] / 2
    hole_x = TAB_HOLES[0][0]
    half_tab = TAB_OUTLINE[1][0] + TAB_ROOT
    tab_y = sorted((HOLDER_HALF_WIDTH, TAB_OUTLINE[2][1]))
    with BuildPart() as part:
        width = (-HOLDER_HALF_WIDTH, HOLDER_HALF_WIDTH)
        add_box((JOINT_X, HOLDER_X[1]), width, HOLDER_Z)
        for x, y in PI_HOLES:
            add_box((x - half, x + half), (y - half, y + half), (HOLDER_Z[1], PI_POST_TOP_Z))
        for side in (-1, 1):
            add_box(
                (hole_x - half_tab, hole_x + half_tab),
                tuple(sorted(side * y for y in tab_y)),
                (TAB_Z[0] - TAB_ROOT, TAB_Z[1] + TAB_ROOT),
            )
    return part.part


def build_holder_front_part(*, high_fidelity: bool) -> Part:
    """Build the front half of the battery holder."""
    end = HOLDER_X[0]
    with BuildPart() as part:
        _add_tube((end, JOINT_X), HOLDER_HALF_WIDTH, HOLDER_Z, HOLDER_RADIUS)
        _add_plug(0)
        if high_fidelity:
            _cut_bays((end, JOINT_X + PLUG_LENGTH), (end, end + BAR_THICKNESS))
            for z in CABLES_Z:
                add_box(
                    CABLE_X, (-HOLDER_HALF_WIDTH, CABLE_OVERCUT - BAY_HALF_WIDTH), z, Mode.SUBTRACT
                )
    return part.part


def build_holder_front_collision() -> Part:
    """Build the collision model: a box for the half and one for its plug."""
    half_width = PLUG_HALF_WIDTH + SNAP_DEPTH
    z = (HOLDER_CENTER_Z - PLUG_HALF_HEIGHT, HOLDER_CENTER_Z + PLUG_HALF_HEIGHT)
    with BuildPart() as part:
        add_box((HOLDER_X[0], JOINT_X), (-HOLDER_HALF_WIDTH, HOLDER_HALF_WIDTH), HOLDER_Z)
        add_box((JOINT_X, JOINT_X + PLUG_LENGTH), (-half_width, half_width), z)
    return part.part


def build_standoff() -> CadPart:
    """Return all versions of the standoff."""
    return CadPart(
        name='Deck-standoff',
        high_fidelity=build_standoff_part(high_fidelity=True),
        low_fidelity=build_standoff_part(high_fidelity=False),
        collision=build_standoff_collision(),
        high_fidelity_volume=STANDOFF_VOLUMES[0],
        low_fidelity_volume=STANDOFF_VOLUMES[1],
        bbox_min=(STANDOFF_BACK_X, -MIDDLE_Y, STANDOFF_Z[0]),
        bbox_max=(FRONT_X, MIDDLE_Y, STANDOFF_Z[1]),
        connectors=STANDOFF_CONNECTORS,
    )


def build_deck() -> CadPart:
    """Return all versions of the deck."""
    return CadPart(
        name='Pi5-deck',
        high_fidelity=build_deck_part(high_fidelity=True),
        low_fidelity=build_deck_part(high_fidelity=False),
        collision=build_deck_collision(),
        high_fidelity_volume=DECK_VOLUMES[0],
        low_fidelity_volume=DECK_VOLUMES[1],
        bbox_min=(-FRONT_X, -MIDDLE_Y, DECK_Z[0]),
        bbox_max=(FRONT_X, MIDDLE_Y, BOSS_TOP_Z),
        connectors=DECK_CONNECTORS,
    )


def build_holder_back() -> CadPart:
    """Return all versions of the back half of the battery holder."""
    tab_end = TAB_OUTLINE[2][1]
    return CadPart(
        name='Battery-holder-back',
        high_fidelity=build_holder_back_part(high_fidelity=True),
        low_fidelity=build_holder_back_part(high_fidelity=False),
        collision=build_holder_back_collision(),
        high_fidelity_volume=HOLDER_BACK_VOLUMES[0],
        low_fidelity_volume=HOLDER_BACK_VOLUMES[1],
        bbox_min=(JOINT_X, -tab_end, HOLDER_Z[0]),
        bbox_max=(HOLDER_X[1], tab_end, PI_POST_TOP_Z),
        connectors=HOLDER_BACK_CONNECTORS,
    )


def build_holder_front() -> CadPart:
    """Return all versions of the front half of the battery holder."""
    return CadPart(
        name='Battery-holder-front',
        high_fidelity=build_holder_front_part(high_fidelity=True),
        low_fidelity=build_holder_front_part(high_fidelity=False),
        collision=build_holder_front_collision(),
        high_fidelity_volume=HOLDER_FRONT_VOLUMES[0],
        low_fidelity_volume=HOLDER_FRONT_VOLUMES[1],
        bbox_min=(HOLDER_X[0], -HOLDER_HALF_WIDTH, HOLDER_Z[0]),
        bbox_max=(JOINT_X + PLUG_LENGTH, HOLDER_HALF_WIDTH, HOLDER_Z[1]),
        connectors=HOLDER_FRONT_CONNECTORS,
    )


if __name__ == '__main__':
    export(build_standoff())
    export(build_deck())
    export(build_holder_back())
    export(build_holder_front())
