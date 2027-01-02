"""Check how the metal horn fits the shaft, the servo and the brackets."""

from math import hypot, sqrt
from types import ModuleType

import a1_16
from build123d import (
    BuildPart,
    BuildSketch,
    Cylinder,
    extrude,
    Location,
    Part,
    Plane,
    Polygon,
    Vector,
)
import f1
import f2
import part_io
import pytest
import servo_horn


def overlap_volume(first: Part, second: Part) -> float:
    """Return the volume that two parts share."""
    return sum(solid.volume for solid in (first & second).solids())


@pytest.fixture(scope='module')
def horn() -> Part:
    """Return the horn."""
    return servo_horn.build_part(high_fidelity=True)


def shaft(width: float) -> Part:
    """Return the end of the output shaft, with sharp corners."""
    outline = servo_horn.socket_outline(width, servo_horn.SHAFT_CUT_CORNER_DISTANCE)
    with BuildPart() as part:
        with BuildSketch(Plane.XY.offset(servo_horn.SHAFT_END_Z)) as sketch:
            Polygon(*outline, align=None)
        extrude(sketch.sketch, amount=servo_horn.BOTTOM_Z - servo_horn.SHAFT_END_Z)
    return part.part


def test_shaft_fits_the_socket(horn: Part) -> None:
    """Check that a sharp-cornered shaft goes in, and a slightly wider one does not."""
    too_wide = servo_horn.SOCKET_WIDTH + 0.02

    assert overlap_volume(horn, shaft(servo_horn.SHAFT_WIDTH)) == pytest.approx(0, abs=1e-6)
    assert overlap_volume(horn, shaft(too_wide)) > 0


def test_shaft_fits_in_one_direction_only(horn: Part) -> None:
    """Check that the cut corner keeps the zero position of the servo."""
    for angle in (90, 180, 270):
        turned = shaft(servo_horn.SHAFT_WIDTH).moved(Location((0, 0, 0), (0, 0, angle)))
        assert overlap_volume(horn, turned) > 0


def test_reliefs_do_not_thin_the_hub(horn: Part) -> None:
    """Probe a ring of metal around the corners of the socket."""
    corner = hypot(servo_horn.SOCKET_WIDTH, servo_horn.SOCKET_WIDTH) / 2
    depth = servo_horn.SHAFT_END_Z - servo_horn.BOTTOM_Z - servo_horn.EDGE_CHAMFER
    middle = (servo_horn.SHAFT_END_Z + servo_horn.BOTTOM_Z + servo_horn.EDGE_CHAMFER) / 2
    ring = Cylinder(servo_horn.HUB_RADIUS, depth) - Cylinder(corner + 0.001, depth)
    ring = ring.moved(Location((0, 0, middle)))

    assert overlap_volume(horn, ring) == pytest.approx(ring.volume, rel=1e-4)


def test_corners_have_reliefs(horn: Part) -> None:
    """Find each relief empty, just outside the flats next to its corner."""
    half = servo_horn.SOCKET_WIDTH / 2
    along = half - servo_horn.RELIEF_RADIUS / sqrt(2)
    out = half + 0.06
    middle = (servo_horn.SHAFT_END_Z + servo_horn.BOTTOM_Z) / 2
    for side_x, side_y in ((-1, -1), (-1, 1), (1, 1)):
        for x, y in ((along, out), (out, along)):
            pin = Cylinder(0.04, 2).moved(Location((side_x * x, side_y * y, middle)))
            assert overlap_volume(horn, pin) == pytest.approx(0, abs=1e-6)


def test_screw_hole_is_on_the_axis(horn: Part) -> None:
    """Find the hole of the center screw empty, with metal around it up to the face."""
    radius = servo_horn.SCREW_HOLE_DIAMETER / 2
    length = -servo_horn.SHAFT_END_Z
    place = Location((0, 0, -length / 2))
    pin = Cylinder(radius - 0.01, length).moved(place)
    ring = (Cylinder(radius + 0.3, length) - Cylinder(radius + 0.01, length)).moved(place)

    assert overlap_volume(horn, pin) == pytest.approx(0, abs=1e-6)
    assert overlap_volume(horn, ring) == pytest.approx(ring.volume, rel=1e-3)


def test_holes_match_the_horn_of_the_servo(horn: Part) -> None:
    """Check that the thread holes are where the screws of the original horn go."""
    servo = a1_16.build_part(high_fidelity=True)
    face = a1_16.CONNECTORS['horn']
    radius = servo_horn.TAP_DRILL_DIAMETER / 2
    for x, y in ((8, 0), (0, 8), (-8, 0), (0, -8)):
        pin = Cylinder(radius - 0.01, 2).moved(Location((x, y, -2)))
        assert overlap_volume(horn, pin) == pytest.approx(0, abs=1e-6)
        assert overlap_volume(servo, pin.moved(face)) == pytest.approx(0, abs=1e-6)


def test_disc_is_as_thick_as_the_original(horn: Part) -> None:
    """Find metal just above the bottom of the disc, and none just below it."""
    bottom = a1_16.HORN_BOTTOM_Z - a1_16.HORN_TOP_Z
    probe = Cylinder(0.5, 0.1)
    above = probe.moved(Location((5, 5, bottom + 0.06)))
    below = probe.moved(Location((5, 5, bottom - 0.06)))

    assert overlap_volume(horn, above) == pytest.approx(probe.volume, rel=1e-3)
    assert overlap_volume(horn, below) == pytest.approx(0, abs=1e-6)


def test_groove_marks_the_zero_position(horn: Part) -> None:
    """Find the groove on +X, and full metal on the other sides of the rim."""
    pin = Cylinder(0.05, 1)
    for angle in (0, 90, 180, 270):
        turn = Location((0, 0, 0), (0, 0, angle))
        place = turn * Location((servo_horn.RADIUS - 0.1, 0, -servo_horn.THICKNESS / 2))
        expected = 0 if angle == 0 else pin.volume
        assert overlap_volume(horn, pin.moved(place)) == pytest.approx(expected, abs=1e-5)


def test_connectors_are_pinned() -> None:
    """Pin the names and frames, because Onshape mates use them."""
    frames = {
        name: tuple(tuple(axis) for axis in (plane.origin, plane.x_dir, plane.z_dir))
        for name, plane in ((n, Plane(c)) for n, c in servo_horn.CONNECTORS.items())
    }

    assert frames == {
        'face': tuple(map(pytest.approx, ((0, 0, 0), (1, 0, 0), (0, 0, 1)))),
        'shaft': tuple(map(pytest.approx, ((0, 0, -3), (1, 0, 0), (0, 0, -1)))),
    }


def test_face_meets_the_servo_connector() -> None:
    """Check that the horn sits in the servo frame where the original one does."""
    location = a1_16.CONNECTORS['horn'] * servo_horn.CONNECTORS['face'].inverse()
    disc = servo_horn.build_part(high_fidelity=True).moved(location).bounding_box()

    assert disc.max.Z == pytest.approx(a1_16.HORN_TOP_Z)
    assert part_io.BBOX_TOLERANCE > abs(disc.max.Y - a1_16.HORN_RADIUS)


@pytest.mark.parametrize(
    ('bracket', 'connector'), [(f1, 'horn'), (f2, 'horn_top'), (f2, 'horn_bottom')]
)
def test_horn_seats_on_its_bracket(horn: Part, bracket: ModuleType, connector: str) -> None:
    """Join the horn to each bracket: it touches, and the screws go through both."""
    frame = bracket.CONNECTORS[connector]
    arms = bracket.build_part(high_fidelity=True)
    seated = horn.moved(part_io.join(frame, servo_horn.CONNECTORS['face']))

    assert arms.distance_to(seated) == pytest.approx(0, abs=1e-6)
    assert overlap_volume(arms, seated) == pytest.approx(0, abs=1e-6)
    # Pushed into the arm, they do overlap, so the horn is on the right side.
    assert overlap_volume(arms, seated.moved(Location(-0.5 * frame_z(frame)))) > 0
    for x, y in ((8, 0), (0, 8), (-8, 0), (0, -8)):
        screw = Cylinder(servo_horn.TAP_DRILL_DIAMETER / 2 - 0.01, 8)
        screw = screw.moved(frame * Location((x, y, 0)))
        assert overlap_volume(arms, screw) == pytest.approx(0, abs=1e-6)
        assert overlap_volume(seated, screw) == pytest.approx(0, abs=1e-6)


def frame_z(frame: Location) -> Vector:
    """Return the Z axis of a connector."""
    return Plane(frame).z_dir
