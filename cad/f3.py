"""
F3 bracket: joins the back of an A1-16 servo to the next bracket.

Two pairs of lugs hold the servo by its rear mounting holes. The plate has the
8 mm hole pattern of the servo horn, with pockets for M2 nuts. A slot at each
end guides a servo cable past the lugs.

Frame: the origin is at the center of the flat face that meets the next
bracket. Y points at the servo, whose output axis is parallel to Z.
Print it with the flat face on the bed.

The low-fidelity model leaves out the chamfers, the nut pockets and the recesses
of the screw heads.
"""

import a1_16
from build123d import (
    Axis,
    BuildPart,
    BuildSketch,
    chamfer,
    Circle,
    extrude,
    Location,
    Locations,
    Mode,
    Part,
    Plane,
    Polygon,
    RegularPolygon,
)
from part_io import add_box, CadPart, export, join

# Plate
HALF_WIDTH = 12.5
HALF_LENGTH = 19.0
PLATE_THICKNESS = 3.0

# Lugs. The hole height is the 5.5 mm offset in leg.urdf.xacro.
LUG_HOLE_Y = 5.5
LUG_HOLE_X = a1_16.REAR_HOLE_X
LUG_X = (3.5, HALF_WIDTH)
LUG_HEIGHT = 8.5  # stays clear of the covers of the servo
LUG_CHAMFER = 3.0
SERVO_CLEARANCE = 0.1  # between a lug and the mounting face of the servo
LUG_INNER_Z = a1_16.FACE_Z + SERVO_CLEARANCE
BOTTOM_CHAMFER = 2.0

# M2 hardware, with the allowances of the original printed bracket
SCREW_HOLE_DIAMETER = 2.8
SCREW_HEAD_DIAMETER = 4.8
SCREW_HEAD_DEPTH = 1.0
NUT_ACROSS_FLATS = 4.0
NUT_FLOOR = 2.5  # plate left under a nut
NUT_BOSS_DIAMETER = 6.0
NUT_BOSS_TOP = 4.0

# Hole pattern of the servo horn, on all sides of the cable window
PATTERN_PITCH = a1_16.HORN_HOLE_CIRCLE_RADIUS

# Stiffeners. The spine fits the recess in the back of the servo.
SPINE_HALF_WIDTH = 4.3
SPINE_TOP = 4.4
RIM_THICKNESS = 1.0
RIM_TOP = 4.5
STIFFENER_HALF_LENGTH = LUG_INNER_Z

# Cable routing
WINDOW_HALF_WIDTH = 3.0
WINDOW_HALF_LENGTH = 5.0
CLIP_THICKNESS = 1.0
CLIP_HEIGHT = 6.0
CLIP_END_X = -1.5

# Where other parts attach
CONNECTORS = {
    # Between the lug holes, faces `rear_mount` of the servo
    'servo': Location(Plane(origin=(0, LUG_HOLE_Y, 0), x_dir=(1, 0, 0), z_dir=(0, 0, -1))),
    # The center of the flat face, with Z out of the face
    'plate': Location(Plane(origin=(0, 0, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))),
}

# Where the servo sits in the frame of this bracket
SERVO_LOCATION = join(CONNECTORS['servo'], a1_16.CONNECTORS['rear_mount'])

# Expected volumes in mm^3
HIGH_FIDELITY_VOLUME = 3_159.5
LOW_FIDELITY_VOLUME = 3_478.9

NUT_POSITIONS = tuple(
    (x * PATTERN_PITCH, z * PATTERN_PITCH)
    for x in (-1, 0, 1)
    for z in (-1, 0, 1)
    if (x, z) != (0, 0)
)


def _plate_plane(y: float) -> Plane:
    """Return a plane at height y whose local axes are X and Z."""
    return Plane(origin=(0, y, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))


def build_part(*, high_fidelity: bool) -> Part:
    """Build the bracket."""
    with BuildPart() as bracket:
        add_box(
            (-HALF_WIDTH, HALF_WIDTH),
            (0, PLATE_THICKNESS),
            (-HALF_LENGTH, HALF_LENGTH),
        )
        _add_lugs(LUG_CHAMFER if high_fidelity else 0)
        if high_fidelity:
            bottom = bracket.faces().sort_by(Axis.Y)[0]
            bottom_ends = bottom.edges().filter_by(Axis.X).group_by(Axis.Z)
            chamfer([*bottom_ends[0], *bottom_ends[-1]], BOTTOM_CHAMFER)

        z = (-STIFFENER_HALF_LENGTH, STIFFENER_HALF_LENGTH)
        add_box((-SPINE_HALF_WIDTH, SPINE_HALF_WIDTH), (0, SPINE_TOP), z)
        add_box((-HALF_WIDTH, RIM_THICKNESS - HALF_WIDTH), (0, RIM_TOP), z)
        add_box((HALF_WIDTH - RIM_THICKNESS, HALF_WIDTH), (0, RIM_TOP), z)

        _add_cable_slots()
        _add_plate_holes(nut_pockets=high_fidelity)
        _cut_lug_holes(head_recesses=high_fidelity)
    return bracket.part


def _add_lugs(top_chamfer: float) -> None:
    inner, outer = LUG_X
    shoulder = LUG_HEIGHT - top_chamfer
    profile = [(inner, 0), (outer, 0), (outer, shoulder)]
    if top_chamfer:
        profile += [(outer - top_chamfer, LUG_HEIGHT), (inner + top_chamfer, LUG_HEIGHT)]
    profile += [(inner, shoulder)]
    for start_z in (LUG_INNER_Z, -HALF_LENGTH):
        with BuildSketch(Plane.XY.offset(start_z)) as sketch:
            Polygon(*profile, align=None)
            Polygon(*((-x, y) for x, y in reversed(profile)), align=None)
        extrude(sketch.sketch, amount=HALF_LENGTH - LUG_INNER_Z)


def _add_cable_slots() -> None:
    slot_half_width = LUG_X[0]
    clip_inner_z = HALF_LENGTH - CLIP_THICKNESS
    for slot_z, clip_z in (
        ((LUG_INNER_Z, HALF_LENGTH), (clip_inner_z, HALF_LENGTH)),
        ((-HALF_LENGTH, -LUG_INNER_Z), (-HALF_LENGTH, -clip_inner_z)),
    ):
        add_box(
            (-slot_half_width, slot_half_width),
            (0, LUG_HEIGHT),
            slot_z,
            mode=Mode.SUBTRACT,
        )
        # Reach into the lug, so the two join on more than a face.
        add_box((CLIP_END_X, slot_half_width + CLIP_THICKNESS), (0, CLIP_HEIGHT), clip_z)
    add_box(
        (-WINDOW_HALF_WIDTH, WINDOW_HALF_WIDTH),
        (0, SPINE_TOP),
        (-WINDOW_HALF_LENGTH, WINDOW_HALF_LENGTH),
        mode=Mode.SUBTRACT,
    )


def _add_plate_holes(*, nut_pockets: bool) -> None:
    # The local Y axis of the plate plane is -Z or Z; the pattern is symmetric.
    # The spine itself holds the nuts at X = 0.
    with BuildSketch(_plate_plane(PLATE_THICKNESS)) as sketch:
        with Locations(*(position for position in NUT_POSITIONS if position[0])):
            Circle(NUT_BOSS_DIAMETER / 2)
    extrude(sketch.sketch, amount=PLATE_THICKNESS - NUT_BOSS_TOP)
    if nut_pockets:
        with BuildSketch(_plate_plane(NUT_FLOOR)) as sketch:
            with Locations(*NUT_POSITIONS):
                RegularPolygon(NUT_ACROSS_FLATS / 2, 6, major_radius=False, rotation=30)
        extrude(sketch.sketch, amount=NUT_FLOOR - LUG_HEIGHT, mode=Mode.SUBTRACT)
    with BuildSketch(_plate_plane(0)) as sketch:
        with Locations(*NUT_POSITIONS):
            Circle(SCREW_HOLE_DIAMETER / 2)
    extrude(sketch.sketch, amount=-LUG_HEIGHT, mode=Mode.SUBTRACT)


def _cut_lug_holes(*, head_recesses: bool) -> None:
    holes = ((LUG_HOLE_X, LUG_HOLE_Y), (-LUG_HOLE_X, LUG_HOLE_Y))
    with BuildSketch(Plane.XY) as sketch:
        with Locations(*holes):
            Circle(SCREW_HOLE_DIAMETER / 2)
    extrude(sketch.sketch, amount=HALF_LENGTH, both=True, mode=Mode.SUBTRACT)
    if not head_recesses:
        return
    for face_z in (HALF_LENGTH, SCREW_HEAD_DEPTH - HALF_LENGTH):
        with BuildSketch(Plane.XY.offset(face_z)) as sketch:
            with Locations(*holes):
                Circle(SCREW_HEAD_DIAMETER / 2)
        extrude(sketch.sketch, amount=-SCREW_HEAD_DEPTH, mode=Mode.SUBTRACT)


def build_collision() -> Part:
    """Build the collision model: a plate with a wall at each end."""
    x = (-HALF_WIDTH, HALF_WIDTH)
    with BuildPart() as collision:
        add_box(x, (0, RIM_TOP), (-HALF_LENGTH, HALF_LENGTH))
        add_box(x, (0, LUG_HEIGHT), (LUG_INNER_Z, HALF_LENGTH))
        add_box(x, (0, LUG_HEIGHT), (-HALF_LENGTH, -LUG_INNER_Z))
    return collision.part


def build() -> CadPart:
    """Return all versions of the bracket."""
    return CadPart(
        name='F3',
        high_fidelity=build_part(high_fidelity=True),
        low_fidelity=build_part(high_fidelity=False),
        collision=build_collision(),
        high_fidelity_volume=HIGH_FIDELITY_VOLUME,
        low_fidelity_volume=LOW_FIDELITY_VOLUME,
        bbox_min=(-HALF_WIDTH, 0, -HALF_LENGTH),
        bbox_max=(HALF_WIDTH, LUG_HEIGHT, HALF_LENGTH),
        connectors=CONNECTORS,
    )


if __name__ == '__main__':
    export(build())
