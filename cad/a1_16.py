"""
XYZrobot A1-16 smart servo.

The high-fidelity model follows the outer shape of the original: mounting tabs
with their nut slots, output horn, covers and rear pivot. The low-fidelity model
draws these as plain blocks, with the holes in place. Both show the cooling ribs
as one flat wall at their full height, and leave out the connectors, labels,
cover screws with their pockets, and edge fillets.
Dimensions come from the drawing and the 3D model of the manufacturer, linked at
https://www.pololu.com/product/3400/resources.

The original servo has four hooks on its back that hold the cables. The servos
of Dr.QP have them cut off, so the designs use the model without them. Pass
`cable_hooks=True` for the original.

Frame: the origin is on the output axis, halfway between the mounting faces.
Z points out of the horn, and the body extends towards -Y.
"""

from math import pi, tan

from build123d import (
    Align,
    Axis,
    BuildPart,
    BuildSketch,
    chamfer,
    Circle,
    Cylinder,
    extrude,
    GridLocations,
    Location,
    Locations,
    mirror,
    Mode,
    Part,
    Plane,
    PolarLocations,
    Polygon,
    Rectangle,
    RegularPolygon,
    revolve,
)
from part_io import add_box, CadPart, export

# Body
FRONT_Y = 11.5
CORE_HALF_WIDTH = 13.0
CORE_REAR_Y = -35.5
CORNER_CHAMFER = 3.0
CORE_RIM_CHAMFER = 1.0
FACE_Z = 16.0  # mounting faces of the brackets, on both sides

# The flanges are the thicker ends of the body. Each mounting hole has a tab,
# and the edge of the flange steps back between the tabs.
FLANGE_INNER_Z = 11.0
FLANGE_BASE_HALF_WIDTH = 14.3
FLANGE_BASE_Y = (-35.0, -2.0)
FLANGE_REAR_HALF_WIDTH = 12.5
FLANGE_REAR_Y = -36.8
FLANGE_BASE_CHAMFER = 1.5
TAB_HALF_WIDTH = 3.3
TAB_OUTER_CHAMFER = 1.1
TAB_INNER_CHAMFER = 1.0
FLANGE_HALF_WIDTH = 16.0
REAR_Y = -38.5

# Mounting holes, clearance for M2
MOUNT_HOLE_DIAMETER = 2.1
SIDE_HOLE_X = 13.5
SIDE_HOLE_FIRST_Y = -6.5
SIDE_HOLE_PITCH = 8.0
SIDE_HOLE_COUNT = 4
REAR_HOLE_X = 8.0
REAR_HOLE_Y = -36.0

# Slot for an M2 nut, open at the edge of each tab, and the relief for the end
# of the screw, on the inner side of the nut. Measured from the hole.
NUT_SLOT_Z = (12.5, 14.0)
NUT_SLOT_HALF_WIDTH = 2.1
NUT_SLOT_SHOULDER = 1.1
RELIEF_RADIUS = 1.1
RELIEF_NECK = (0.95, -0.55)
RELIEF_MOUTH = (NUT_SLOT_HALF_WIDTH, 1.44)
TAB_EDGE = 2.5

# Output horn, with M2 threads
HORN_RADIUS = 11.0
HORN_TOP_Z = 21.0
HORN_HUB_RADIUS = 5.0
HORN_BOTTOM_Z = 16.5
HORN_RIM = ((10.57, HORN_BOTTOM_Z), (10.93, 16.85), (HORN_RADIUS, HORN_TOP_Z))
HORN_RECESS_RADIUS = 2.9
HORN_RECESS_DEPTH = 1.5
HORN_HOLE_CIRCLE_RADIUS = 8.0
HORN_HOLE_COUNT = 4
HORN_HOLE_DIAMETER = 2.0
HORN_HOLE_DEPTH = 4.0

# Cover on the horn side
COVER_HALF_WIDTH = 10.0
COVER_Y = (-32.5, -8.0)
COVER_TOP_Z = 18.0
COVER_FRONT_Z = 16.57
COVER_SLOPE_END_Y = -12.1
COVER_HORN_GAP_RADIUS = 11.5
COVER_CORNER = (9.8, -32.3)
COVER_CORNER_RADIUS = 2.5

# Passive pivot and connector housing on the back, with an M3 thread
BACK_Z = -19.0
PIVOT_RADIUS = 8.0
PIVOT_TOP_RADIUS = 7.0
PIVOT_TOP_Z = -18.0
PIVOT_RING_RADII = (4.0, 5.5)
PIVOT_FLOOR_Z = -18.4
PIVOT_HOLE_DIAMETER = 3.0
PIVOT_HOLE_END_Z = -12.9
HOUSING_Y = (-32.5, -15.3)
HOUSING_CHANNEL_HALF_WIDTH = 3.0
HOUSING_CHANNEL_Z = -17.5

# Cable hooks on the back of the original: an arm on each side of the pivot, and
# a hook at each front corner. The cables run between the hooks and the body.
HOOK_Z = (-18.7, -17.4)
HOOK_ARM_X = (6.5, 12.5)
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

# Expected volumes in mm^3
HIGH_FIDELITY_VOLUME = 43_320.7
LOW_FIDELITY_VOLUME = 45_156.2
HIGH_FIDELITY_VOLUME_WITH_HOOKS = 43_427.5
LOW_FIDELITY_VOLUME_WITH_HOOKS = 45_256.8


def build_part(*, high_fidelity: bool, cable_hooks: bool = False) -> Part:
    """Build the servo, with the cable hooks of the original on request."""
    with BuildPart() as servo:
        if high_fidelity:
            _add_core(CORE_RIM_CHAMFER)
            _add_flange()
            mirror(about=Plane.XY)
            _add_cover()
            _add_housing()
            _add_pivot()
            _add_horn()
        else:
            _add_core()
            _add_plain_blocks()
        if cable_hooks:
            _add_cable_hooks()

        _cut_mounting_holes()
        if high_fidelity:
            _cut_nut_slots()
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
                PIVOT_HOLE_END_Z - BACK_Z,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )
    return servo.part


def _side_hole_y() -> list[float]:
    return [SIDE_HOLE_FIRST_Y - i * SIDE_HOLE_PITCH for i in range(SIDE_HOLE_COUNT)]


def _add_core(rim_chamfer: float = 0) -> None:
    """Add the block between the mounting faces, with its corners cut off."""
    with BuildSketch(Plane.XY.offset(-FACE_Z)) as sketch:
        with Locations((0, (FRONT_Y + CORE_REAR_Y) / 2)):
            outline = Rectangle(2 * CORE_HALF_WIDTH, FRONT_Y - CORE_REAR_Y)
        chamfer(outline.vertices(), CORNER_CHAMFER)
    core = extrude(sketch.sketch, amount=2 * FACE_Z)
    if rim_chamfer:
        ends = core.faces().sort_by(Axis.Z)
        chamfer([*ends[0].edges(), *ends[-1].edges()], rim_chamfer)


def _add_plain_blocks() -> None:
    """Add the flanges, covers, pivot and horn without their details."""
    for z in ((FLANGE_INNER_Z, FACE_Z), (-FACE_Z, -FLANGE_INNER_Z)):
        add_box((-FLANGE_HALF_WIDTH, FLANGE_HALF_WIDTH), FLANGE_BASE_Y, z)
        add_box(
            (-FLANGE_REAR_HALF_WIDTH, FLANGE_REAR_HALF_WIDTH),
            (FLANGE_REAR_Y, FLANGE_BASE_Y[0]),
            z,
        )
        for x in (-REAR_HOLE_X, REAR_HOLE_X):
            tab_x = (x - TAB_HALF_WIDTH, x + TAB_HALF_WIDTH)
            add_box(tab_x, (REAR_Y, FLANGE_BASE_Y[0]), z)

    cover_x = (-COVER_HALF_WIDTH, COVER_HALF_WIDTH)
    add_box(cover_x, COVER_Y, (FACE_Z, COVER_TOP_Z))
    add_box(cover_x, HOUSING_Y, (BACK_Z, -FACE_Z))
    for radius, low, high in (
        (HORN_RADIUS, FACE_Z, HORN_TOP_Z),
        (PIVOT_RADIUS, BACK_Z, -FACE_Z),
    ):
        with Locations((0, 0, low)):
            Cylinder(radius, high - low, align=(Align.CENTER, Align.CENTER, Align.MIN))


def _add_flange() -> None:
    """Add the flange on the horn side."""
    low, high = FLANGE_INNER_Z, FACE_Z
    base_edge = high - FLANGE_BASE_CHAMFER
    tab_edge = high - TAB_OUTER_CHAMFER

    def profile(outer: float, edge_z: float, inner_chamfer: float) -> list[tuple[float, float]]:
        """Return half of a section, from the middle of the servo outwards."""
        return [
            (0, low),
            (outer - inner_chamfer, low),
            (outer, low + inner_chamfer),
            (outer, edge_z),
            (outer - high + edge_z, high),
            (0, high),
        ]

    base = profile(FLANGE_BASE_HALF_WIDTH, base_edge, 0)
    side_tab = profile(FLANGE_HALF_WIDTH, tab_edge, TAB_INNER_CHAMFER)
    _extrude_sides(base, FLANGE_BASE_Y)
    for y in _side_hole_y():
        _extrude_sides(side_tab, (y - TAB_HALF_WIDTH, y + TAB_HALF_WIDTH))

    rear = profile(-FLANGE_REAR_Y, base_edge, 0)
    _extrude_rear(rear, (-FLANGE_REAR_HALF_WIDTH, FLANGE_REAR_HALF_WIDTH))
    rear_tab = profile(-REAR_Y, tab_edge, TAB_INNER_CHAMFER)
    for x in (-REAR_HOLE_X, REAR_HOLE_X):
        _extrude_rear(rear_tab, (x - TAB_HALF_WIDTH, x + TAB_HALF_WIDTH))


def _extrude_sides(profile: list[tuple[float, float]], y: tuple[float, float]) -> None:
    """Extrude a profile of (x, z) points and its mirror image along Y."""
    points = list(dict.fromkeys(profile))
    with BuildSketch(Plane.XZ.offset(-y[1])) as sketch:
        Polygon(*points, align=None)
        Polygon(*((-x, z) for x, z in reversed(points)), align=None)
    extrude(sketch.sketch, amount=y[1] - y[0])


def _extrude_rear(profile: list[tuple[float, float]], x: tuple[float, float]) -> None:
    """Extrude a profile of (distance to the rear, z) points along X."""
    points = [(-distance, z) for distance, z in reversed(dict.fromkeys(profile))]
    with BuildSketch(Plane.YZ.offset(x[0])) as sketch:
        Polygon(*points, align=None)
    extrude(sketch.sketch, amount=x[1] - x[0])


def _add_cover() -> None:
    """Add the cover next to the horn, which slopes down towards it."""
    corner_x, corner_y = COVER_CORNER
    rear_y, front_y = COVER_Y
    with BuildSketch(Plane.XY.offset(FACE_Z)) as sketch:
        with Locations((0, (rear_y + front_y) / 2)):
            Rectangle(2 * COVER_HALF_WIDTH, front_y - rear_y)
        Circle(COVER_HORN_GAP_RADIUS, mode=Mode.SUBTRACT)
        with Locations((corner_x, corner_y), (-corner_x, corner_y)):
            Circle(COVER_CORNER_RADIUS, mode=Mode.SUBTRACT)
    extrude(sketch.sketch, amount=COVER_TOP_Z - FACE_Z)
    with BuildSketch(Plane.YZ.offset(-COVER_HALF_WIDTH)) as slope:
        Polygon(
            (COVER_SLOPE_END_Y, COVER_TOP_Z),
            (front_y, COVER_FRONT_Z),
            (front_y, COVER_TOP_Z),
            align=None,
        )
    extrude(slope.sketch, amount=2 * COVER_HALF_WIDTH, mode=Mode.SUBTRACT)


def _add_housing() -> None:
    """Add the housing on the back, with its sloped ends and cable channel."""
    rear_y, front_y = HOUSING_Y
    height = -FACE_Z - BACK_Z
    with BuildSketch(Plane.YZ.offset(-COVER_HALF_WIDTH)) as sketch:
        Polygon(
            (rear_y, -FACE_Z),
            (rear_y + height, BACK_Z),
            (front_y - height, BACK_Z),
            (front_y, -FACE_Z),
            align=None,
        )
    extrude(sketch.sketch, amount=2 * COVER_HALF_WIDTH)
    add_box(
        (-HOUSING_CHANNEL_HALF_WIDTH, HOUSING_CHANNEL_HALF_WIDTH),
        HOUSING_Y,
        (BACK_Z, HOUSING_CHANNEL_Z),
        mode=Mode.SUBTRACT,
    )


def _add_pivot() -> None:
    ring_inner, ring_outer = PIVOT_RING_RADII
    _revolve(
        (0, -FACE_Z),
        (0, PIVOT_FLOOR_Z),
        (ring_inner, PIVOT_FLOOR_Z),
        (ring_inner, BACK_Z),
        (ring_outer, BACK_Z),
        (ring_outer, PIVOT_TOP_Z),
        (PIVOT_TOP_RADIUS, PIVOT_TOP_Z),
        (PIVOT_RADIUS, -FACE_Z),
    )


def _add_horn() -> None:
    recess_z = HORN_TOP_Z - HORN_RECESS_DEPTH
    _revolve(
        (0, FACE_Z),
        (HORN_HUB_RADIUS, FACE_Z),
        (HORN_HUB_RADIUS, HORN_BOTTOM_Z),
        *HORN_RIM,
        (HORN_RECESS_RADIUS, HORN_TOP_Z),
        (HORN_RECESS_RADIUS, recess_z),
        (0, recess_z),
    )


def _revolve(*profile: tuple[float, float]) -> None:
    """Revolve a profile of (radius, z) points around the output axis."""
    with BuildSketch(Plane.XZ) as sketch:
        Polygon(*profile, align=None)
    revolve(sketch.sketch, axis=Axis.Z)


def _add_cable_hooks() -> None:
    inner_x, end_x = HOOK_ARM_X
    for x in (HOOK_ARM_X, (-end_x, -inner_x)):
        add_box(x, (-HOOK_ARM_HALF_WIDTH, HOOK_ARM_HALF_WIDTH), HOOK_Z)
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


def _cut_nut_slots() -> None:
    """Cut the slots from the edge of each tab, on both flanges."""
    width, shoulder = NUT_SLOT_HALF_WIDTH, -NUT_SLOT_SHOULDER
    # The nut rests in the corner of a hexagon.
    nut = [(width, TAB_EDGE), (width, shoulder), (0, shoulder - width * tan(pi / 6))]
    relief = [(RELIEF_MOUTH[0], TAB_EDGE), RELIEF_MOUTH, RELIEF_NECK]
    # Each slot is drawn with its open end along +Y, then turned outwards.
    places = [
        *(Location((SIDE_HOLE_X, y), -90) for y in _side_hole_y()),
        *(Location((-SIDE_HOLE_X, y), 90) for y in _side_hole_y()),
        *(Location((x, REAR_HOLE_Y), 180) for x in (-REAR_HOLE_X, REAR_HOLE_X)),
    ]
    for half, radius, (low, high) in (
        (nut, None, NUT_SLOT_Z),
        (relief, RELIEF_RADIUS, (FLANGE_INNER_Z, NUT_SLOT_Z[0])),
    ):
        outline = [*half, *((-x, y) for x, y in reversed(half) if x)]
        for start_z in (low, -high):
            with BuildSketch(Plane.XY.offset(start_z)) as sketch:
                with Locations(*places):
                    Polygon(*outline, align=None)
                    if radius:
                        Circle(radius)
            extrude(sketch.sketch, amount=high - low, mode=Mode.SUBTRACT)


def build_collision(cable_hooks: bool = False) -> Part:
    """Build the collision model: boxes around the body, a prism on the horn."""
    body_x = (-CORE_HALF_WIDTH, CORE_HALF_WIDTH)
    with BuildPart() as collision:
        add_box(body_x, (REAR_Y, FRONT_Y), (-FACE_Z, FACE_Z))
        for z in ((FLANGE_INNER_Z, FACE_Z), (-FACE_Z, -FLANGE_INNER_Z)):
            add_box((-FLANGE_HALF_WIDTH, FLANGE_HALF_WIDTH), FLANGE_BASE_Y, z)
        add_box((-COVER_HALF_WIDTH, COVER_HALF_WIDTH), COVER_Y, (FACE_Z, COVER_TOP_Z))
        # One box covers the housing, the pivot and, on the original, the hooks.
        back_half_width = HOOK_ARM_X[1] if cable_hooks else COVER_HALF_WIDTH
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
    """Return all versions of the servo: trimmed, or the original."""
    return CadPart(
        name='a1_16-original' if cable_hooks else 'a1_16',
        high_fidelity=build_part(high_fidelity=True, cable_hooks=cable_hooks),
        low_fidelity=build_part(high_fidelity=False, cable_hooks=cable_hooks),
        collision=build_collision(cable_hooks),
        high_fidelity_volume=(
            HIGH_FIDELITY_VOLUME_WITH_HOOKS if cable_hooks else HIGH_FIDELITY_VOLUME
        ),
        low_fidelity_volume=(
            LOW_FIDELITY_VOLUME_WITH_HOOKS if cable_hooks else LOW_FIDELITY_VOLUME
        ),
        bbox_min=(-FLANGE_HALF_WIDTH, REAR_Y, BACK_Z),
        bbox_max=(FLANGE_HALF_WIDTH, FRONT_Y, HORN_TOP_Z),
        connectors=CONNECTORS,
    )


if __name__ == '__main__':
    export(build())
    export(build(cable_hooks=True))
