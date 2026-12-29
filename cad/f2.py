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
their slope, and the rims their curve, so the collision model around them can stay
clear of the servo and of the body plates.
"""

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
)
from horn_bracket import (
    add_arms,
    add_collision_arms,
    add_collision_corners,
    add_corner_fill,
    add_nut_bosses,
    add_side_profile,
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
    PATTERN_PITCH,
    PLATE_HALF_WIDTH,
    PLATE_THICKNESS,
    Point,
    RIM_THICKNESS,
    tangent_point,
    WALL_X,
)
from part_io import add_box, CadPart, export

HALF_WIDTH = PLATE_HALF_WIDTH
ARM_TAPER_Y = -11.0  # the arms narrow from here to the round end
ARM_CORNER_HOLES = ((-PATTERN_PITCH, -16.0), (PATTERN_PITCH, -16.0))

# The offset is half of the F2 to F2 distance in leg.urdf.xacro.
PLATE_Y = -26.5
BRACKET = HornBracket(center_x=0, plate_y=PLATE_Y, notch_half_width=5.0, notch_height=8.0)
PLATE_INNER_Y = PLATE_Y + PLATE_THICKNESS

# Rims along both sides of the plate, which curve up into the arms
RIM_INNER_X = HALF_WIDTH - RIM_THICKNESS
RIM_TOP_Y = -19.5
RIM_CURVE_RADIUS = 5.0
RIM_CURVE_Z = ARM_INNER_Z - RIM_CURVE_RADIUS
RIM_CURVE_TOP_Y = RIM_TOP_Y + RIM_CURVE_RADIUS

# Recess around the cable window, for the hub of a horn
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
LOW_FIDELITY_VOLUME = 8_504.4


def _mirrored(half: tuple[Point, ...]) -> tuple[Point, ...]:
    """Return a closed outline from its half at positive X."""
    return (*half, *((-x, y) for x, y in reversed(half)))


def build_part(*, high_fidelity: bool) -> Part:
    """Build the bracket."""
    x = (-HALF_WIDTH, HALF_WIDTH)
    taper_end = tangent_point((HALF_WIDTH, ARM_TAPER_Y), 1)
    if high_fidelity:
        half = ((HALF_WIDTH, PLATE_Y), (HALF_WIDTH, ARM_TAPER_Y), taper_end)
    else:
        half = ((HALF_WIDTH, PLATE_Y), (HALF_WIDTH, taper_end[1]))
    with BuildPart() as bracket:
        add_box(x, (PLATE_Y, PLATE_INNER_Y), (-ARM_OUTER_Z, ARM_OUTER_Z))
        add_arms(_mirrored(half))
        if high_fidelity:
            cut_outer_chamfers(BRACKET, x)
        _add_rims()
        for fill_x in ((-RIM_INNER_X, -WALL_X), (WALL_X, RIM_INNER_X)):
            add_corner_fill(BRACKET, fill_x, sloped=high_fidelity)
        add_stiffeners(BRACKET)
        add_nut_bosses(BRACKET)
        cut_cable_openings(BRACKET, notches=high_fidelity)
        if high_fidelity:
            with BuildSketch(BRACKET.plane(0)) as sketch:
                Circle(WINDOW_RECESS_DIAMETER / 2)
            extrude(sketch.sketch, amount=-WINDOW_RECESS_DEPTH, mode=Mode.SUBTRACT)
        cut_plate_holes(BRACKET, nut_pockets=high_fidelity)
        cut_arm_holes(ARM_CORNER_HOLES, head_recesses=high_fidelity)
    return bracket.part


def _add_rims() -> None:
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
                with Locations((RIM_CURVE_TOP_Y, side * RIM_CURVE_Z)):
                    Circle(RIM_CURVE_RADIUS, mode=Mode.SUBTRACT)
            extrude(sketch.sketch, amount=x[1] - x[0])


def build_collision() -> Part:
    """Build the collision model: the plate, two arms, and the corners between them."""
    x = (-HALF_WIDTH, HALF_WIDTH)
    half = (
        (HALF_WIDTH, PLATE_Y),
        (HALF_WIDTH, tangent_point((HALF_WIDTH, ARM_TAPER_Y), 1)[1]),
        (ARM_END_RADIUS, END_OCTAGON_CORNER),
        (END_OCTAGON_CORNER, ARM_END_RADIUS),
    )
    # Two chords follow the curve of the rims, which move past the body plates.
    middle = RIM_CURVE_RADIUS / 2**0.5
    rim_curve = (
        (RIM_CURVE_Z, RIM_TOP_Y),
        (RIM_CURVE_Z + middle, RIM_CURVE_TOP_Y - middle),
        (ARM_INNER_Z, RIM_CURVE_TOP_Y),
        (ARM_INNER_Z, RIM_TOP_Y),
    )
    with BuildPart() as collision:
        add_box(x, (PLATE_Y, RIM_TOP_Y), (-ARM_OUTER_Z, ARM_OUTER_Z))
        add_collision_arms(_mirrored(half))
        add_side_profile(rim_curve, x)
        add_collision_corners(
            BRACKET, (-WALL_X, WALL_X), RIM_TOP_Y - PLATE_Y, RIM_CURVE_TOP_Y - PLATE_Y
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
