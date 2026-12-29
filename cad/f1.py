"""
F1 bracket: joins F3 to the horn of the tibia servo.

Two arms hold the servo, as in F2. The plate is beside the servo axis, so a
slanted wall joins its inner edge to the arms.

Frame: the origin is on the servo axis, halfway between the arms. The axis is Z,
and the plate is towards -Y, with its center at positive X.

Differences from the Fusion design: the screw holes and head recesses have the M2
allowances of F3, where Fusion has holes of 2.6 mm, one of 2 mm, and recesses of
4.2 mm. Small fillets are left out.

The low-fidelity model leaves out the chamfers, the nut pockets, the recesses,
the openings and notches of the cable slots, and the point of the axis holes. It
fills the slopes at the ends of the walls. The walls beside the cable slots keep
their slope, and the arms keep their taper, so the collision model around them
can stay tight.
"""

from math import hypot

from build123d import (
    BuildPart,
    BuildSketch,
    extrude,
    Location,
    Mode,
    Part,
    Plane,
    Polygon,
)
from horn_bracket import (
    add_arms,
    add_collision_arms,
    add_collision_corners,
    add_corner_fill,
    add_nut_bosses,
    add_stiffeners,
    ARM_END_RADIUS,
    ARM_INNER_Z,
    ARM_OUTER_Z,
    cut_arm_holes,
    cut_cable_openings,
    cut_outer_chamfers,
    cut_plate_holes,
    END_OCTAGON_CORNER,
    HornBracket,
    PLATE_HALF_WIDTH,
    PLATE_THICKNESS,
    Point,
    RIM_THICKNESS,
    tangent_point,
    WALL_X,
)
from part_io import add_box, CadPart, export

# The center of the plate, as the offset from F3 to F1 in leg.urdf.xacro
PLATE_X = 15.0
PLATE_Y = -23.0
BRACKET = HornBracket(center_x=PLATE_X, plate_y=PLATE_Y, notch_half_width=5.25, notch_height=9.0)
PLATE_INNER_Y = PLATE_Y + PLATE_THICKNESS
INNER_X, OUTER_X = BRACKET.x(-PLATE_HALF_WIDTH, PLATE_HALF_WIDTH)

ARM_TAPER_Y = -5.5  # the arms narrow from here to the round end
ARM_EXTRA_HOLES = ((16.0, -8.0),)

# The end of the axis hole has a point, so it prints without supports.
AXIS_HOLE_POINT = ((-3.02, 2.62), (-1.39, 4.5), (1.39, 4.5), (3.02, 2.62))

# Rim on the outer side, and the slanted wall on the inner side. Each slopes up
# to the arms at its ends. Lengths are along the wall, from the plate.
SLOPE_Z = (16.0, ARM_INNER_Z)
RIM_LENGTHS = (3.0, 8.0)
WALL_THICKNESS = 2.0
WALL_LENGTHS = (3.93, 10.5)

# Where other parts attach
CONNECTORS = {
    # The turning axis on the inner face of the arm, faces `horn` of the servo.
    # At angle zero the body of the servo points away from the plate.
    'horn': Location(Plane(origin=(0, 0, ARM_INNER_Z), x_dir=(-1, 0, 0), z_dir=(0, 0, -1))),
    # The center of the outer face of the plate, with Z out of the face. Faces
    # `plate` of F3.
    'plate': Location(Plane(origin=(PLATE_X, PLATE_Y, 0), x_dir=(-1, 0, 0), z_dir=(0, -1, 0))),
}

# Expected volumes in mm^3
HIGH_FIDELITY_VOLUME = 7_701.2
LOW_FIDELITY_VOLUME = 9_222.7


def _arm_outline() -> tuple[Point, ...]:
    """Return the outline of an arm, without its round end."""
    return (
        (INNER_X, PLATE_Y),
        (OUTER_X, PLATE_Y),
        (OUTER_X, ARM_TAPER_Y),
        tangent_point((OUTER_X, ARM_TAPER_Y), 1),
        tangent_point((INNER_X, PLATE_INNER_Y), -1),
        (INNER_X, PLATE_INNER_Y),
    )


def _wall_plane() -> Plane:
    """Return the outer face of the slanted wall: X goes up the wall, Z into it."""
    end = tangent_point((INNER_X, PLATE_INNER_Y), -1)
    x, y = end[0] - INNER_X, end[1] - PLATE_INNER_Y
    length = hypot(x, y)
    return Plane(
        origin=(INNER_X, PLATE_INNER_Y, 0),
        x_dir=(x / length, y / length, 0),
        z_dir=(y / length, -x / length, 0),
    )


def _add_wall(
    plane: Plane, thickness: float, start: float, lengths: tuple[float, float], *, sloped: bool
) -> None:
    """Add a wall between the arms, which is longer at both ends."""
    middle, end = lengths
    low_z, high_z = SLOPE_Z
    # Without the slope, the ends of the wall are blocks.
    slope_start = middle if sloped else end
    outline = [(start, high_z), (end, high_z), (slope_start, low_z), (middle, low_z)]
    points = [*outline, *((s, -z) for s, z in reversed(outline))]
    with BuildSketch(plane) as sketch:
        Polygon(*dict.fromkeys(points), align=None)
    extrude(sketch.sketch, amount=thickness)


def _add_walls(*, sloped: bool) -> None:
    rim = Plane(origin=(OUTER_X, PLATE_INNER_Y, 0), x_dir=(0, 1, 0), z_dir=(-1, 0, 0))
    _add_wall(rim, RIM_THICKNESS, 0, RIM_LENGTHS, sloped=sloped)
    # The slanted wall starts inside the plate, so no gap is left below it.
    _add_wall(_wall_plane(), WALL_THICKNESS, -WALL_THICKNESS, WALL_LENGTHS, sloped=sloped)


def build_part(*, high_fidelity: bool) -> Part:
    """Build the bracket."""
    with BuildPart() as bracket:
        add_box((INNER_X, OUTER_X), (PLATE_Y, PLATE_INNER_Y), (-ARM_OUTER_Z, ARM_OUTER_Z))
        add_arms(_arm_outline())
        add_nut_bosses(BRACKET)
        _add_walls(sloped=high_fidelity)
        fill_x = PLATE_HALF_WIDTH - RIM_THICKNESS
        for x in ((-PLATE_HALF_WIDTH, -WALL_X), (WALL_X, fill_x)):
            add_corner_fill(BRACKET, BRACKET.x(*x), sloped=high_fidelity)
        add_stiffeners(BRACKET)
        cut_cable_openings(BRACKET, notches=high_fidelity)
        if high_fidelity:
            cut_outer_chamfers(BRACKET, (-ARM_END_RADIUS, OUTER_X))
            with BuildSketch(Plane.XY) as sketch:
                Polygon(*AXIS_HOLE_POINT, align=None)
            extrude(sketch.sketch, amount=ARM_OUTER_Z, both=True, mode=Mode.SUBTRACT)
        cut_plate_holes(BRACKET, nut_pockets=high_fidelity)
        cut_arm_holes(ARM_EXTRA_HOLES, head_recesses=high_fidelity)
    return bracket.part


def _collision_arm_outline() -> tuple[Point, ...]:
    """Return the outline of an arm, with an octagon in place of its round end."""
    _, _, outer, outer_end, inner_end, inner = _arm_outline()
    # Extend the straight edges to the box around the round end.
    top, left = ARM_END_RADIUS, -ARM_END_RADIUS
    outer_slope = (outer_end[0] - outer[0]) / (outer_end[1] - outer[1])
    inner_slope = (inner_end[1] - inner[1]) / (inner_end[0] - inner[0])
    return (
        (INNER_X, PLATE_Y),
        (OUTER_X, PLATE_Y),
        outer,
        (outer[0] + (top - outer[1]) * outer_slope, top),
        (-END_OCTAGON_CORNER, top),
        (left, END_OCTAGON_CORNER),
        (left, inner[1] + (left - inner[0]) * inner_slope),
        inner,
    )


def build_collision() -> Part:
    """Build the collision model: the plate, two arms, and the walls between them."""
    x = (INNER_X, OUTER_X)
    rim_height, block_height = (PLATE_THICKNESS + length for length in RIM_LENGTHS)
    with BuildPart() as collision:
        add_box(x, (PLATE_Y, BRACKET.y(rim_height)), (-ARM_OUTER_Z, ARM_OUTER_Z))
        add_collision_arms(_collision_arm_outline())
        # The horn of the servo is next to the inner part of the plate.
        fill_x, wall_x = BRACKET.x(-PLATE_HALF_WIDTH, -WALL_X)
        add_corner_fill(BRACKET, (fill_x, wall_x), sloped=False)
        add_collision_corners(BRACKET, (wall_x, OUTER_X), rim_height, block_height)
        _add_wall(_wall_plane(), WALL_THICKNESS, -WALL_THICKNESS, WALL_LENGTHS, sloped=False)
    return collision.part


def build() -> CadPart:
    """Return all versions of the bracket."""
    return CadPart(
        name='F1',
        high_fidelity=build_part(high_fidelity=True),
        low_fidelity=build_part(high_fidelity=False),
        collision=build_collision(),
        high_fidelity_volume=HIGH_FIDELITY_VOLUME,
        low_fidelity_volume=LOW_FIDELITY_VOLUME,
        bbox_min=(-ARM_END_RADIUS, PLATE_Y, -ARM_OUTER_Z),
        bbox_max=(OUTER_X, ARM_END_RADIUS, ARM_OUTER_Z),
        connectors=CONNECTORS,
    )


if __name__ == '__main__':
    export(build())
