"""Check every CAD part in its three versions, and how the parts fit together."""

from dataclasses import replace
from functools import partial
import json
from pathlib import Path
import re
import struct

import a1_16
from build123d import Cylinder, Location, Part
import f3
import part_io
import pytest

PARTS = {
    'a1_16': a1_16.build,
    'a1_16-original': partial(a1_16.build, cable_hooks=True),
    'F3': f3.build,
}
LEG_URDF = (
    Path(__file__).resolve().parents[2] / 'packages/runtime/drqp_control/urdf/leg.urdf.xacro'
)


@pytest.fixture(params=PARTS.values(), ids=PARTS.keys())
def cad_part(request: pytest.FixtureRequest) -> part_io.CadPart:
    """Return each part in turn."""
    return request.param()


@pytest.fixture
def mounted_servo() -> Part:
    """Return the servo where F3 holds it."""
    return a1_16.build_part(high_fidelity=True).moved(f3.SERVO_LOCATION)


def test_all_versions_match_the_specification(cad_part: part_io.CadPart) -> None:
    """Check the shape, volume and size, and that each version covers the next."""
    part_io.check(cad_part)


@pytest.mark.parametrize(
    ('version', 'message'),
    [('low_fidelity', r'F3: .* outside F3-low'), ('collision', 'F3-low: .* outside F3-collision')],
)
def test_check_rejects_a_version_that_leaves_the_part_out(version: str, message: str) -> None:
    """Catch a version that does not contain the more detailed one."""
    bracket = f3.build()
    holed = getattr(bracket, version) - Cylinder(2, 40).moved(Location((8, 5.5, 0)))
    changes = {version: holed, 'low_fidelity_volume': bracket.low_fidelity.volume}
    if version == 'low_fidelity':
        changes['low_fidelity_volume'] = holed.volume
    broken = replace(bracket, **changes)

    with pytest.raises(ValueError, match=message):
        part_io.check(broken)


def test_exported_meshes_are_in_metres(cad_part: part_io.CadPart, tmp_path: Path) -> None:
    """Compare the size of the STL files, which ROS reads, with the part."""
    part_io.export(cad_part, tmp_path)

    assert (tmp_path / f'{cad_part.name}.step').stat().st_size > 0
    expected = [part_io.MM_TO_M * v for v in (*cad_part.bbox_min, *cad_part.bbox_max)]
    for name, shape in cad_part.versions().items():
        data = (tmp_path / f'{name}.stl').read_bytes()
        vertices = [
            struct.unpack_from('<3f', data, offset + 12 * corner)
            for offset in range(84 + 12, len(data), 50)
            for corner in range(3)
        ]
        axes = list(zip(*vertices, strict=True))
        actual = [*map(min, axes), *map(max, axes)]
        assert actual == pytest.approx(expected, abs=1e-5)
        # The volume inside the mesh is positive only when it faces outward.
        volume = sum(
            ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx)
            for (ax, ay, az), (bx, by, bz), (cx, cy, cz) in zip(
                vertices[::3], vertices[1::3], vertices[2::3], strict=True
            )
        )
        assert volume / 6 == pytest.approx(shape.volume * part_io.MM_TO_M**3, rel=0.01)


def exported_connectors(cad_part: part_io.CadPart, directory: Path) -> dict:
    """Return the connectors of a part as Onshape reads them."""
    part_io.export(cad_part, directory)
    return json.loads((directory / f'{cad_part.name}-connectors.json').read_text())


@pytest.mark.parametrize('cable_hooks', [False, True])
def test_servo_exports_its_connectors(tmp_path: Path, cable_hooks: bool) -> None:
    """Pin the names and frames of the servo, which mates in Onshape depend on."""
    assert exported_connectors(a1_16.build(cable_hooks), tmp_path) == {
        'horn': {'origin': [0, 0, 21], 'x_axis': [1, 0, 0], 'z_axis': [0, 0, 1]},
        'rear_mount': {'origin': [0, -36, 0], 'x_axis': [1, 0, 0], 'z_axis': [0, 0, 1]},
    }


def test_f3_exports_its_connectors(tmp_path: Path) -> None:
    """Pin the names and frames of F3, which mates in Onshape depend on."""
    assert exported_connectors(f3.build(), tmp_path) == {
        'servo': {'origin': [0, 5.5, 0], 'x_axis': [1, 0, 0], 'z_axis': [0, 0, -1]},
        'plate': {'origin': [0, 0, 0], 'x_axis': [1, 0, 0], 'z_axis': [0, -1, 0]},
    }


def overlap_volume(first: Part, second: Part) -> float:
    """Return the volume two shapes share."""
    shared = first & second
    return sum(solid.volume for solid in shared.solids()) if shared else 0.0


def test_joined_faces_meet_without_overlap() -> None:
    """Seat the flat face of F3 on the horn, with F3 outside the servo."""
    location = part_io.join(a1_16.CONNECTORS['horn'], f3.CONNECTORS['plate'])
    bracket = f3.build_part(high_fidelity=True).moved(location)

    assert bracket.bounding_box().min.Z == pytest.approx(a1_16.HORN_TOP_Z)
    assert overlap_volume(a1_16.build_part(high_fidelity=True), bracket) == pytest.approx(
        0, abs=1e-6
    )


SIDE_HOLES = [
    (side * a1_16.SIDE_HOLE_X, a1_16.SIDE_HOLE_FIRST_Y - i * a1_16.SIDE_HOLE_PITCH)
    for side in (-1, 1)
    for i in range(a1_16.SIDE_HOLE_COUNT)
]
REAR_HOLES = [(side * a1_16.REAR_HOLE_X, a1_16.REAR_HOLE_Y) for side in (-1, 1)]
HORN_HOLES = [
    (a1_16.HORN_HOLE_CIRCLE_RADIUS * x, a1_16.HORN_HOLE_CIRCLE_RADIUS * y)
    for x, y in ((1, 0), (0, 1), (-1, 0), (0, -1))
]


@pytest.mark.parametrize(
    ('holes', 'diameter', 'z'),
    [
        (SIDE_HOLES + REAR_HOLES, a1_16.MOUNT_HOLE_DIAMETER, (11, 16)),
        (SIDE_HOLES + REAR_HOLES, a1_16.MOUNT_HOLE_DIAMETER, (-16, -11)),
        (HORN_HOLES, a1_16.HORN_HOLE_DIAMETER, (17, 21)),
        ([(0, 0)], a1_16.PIVOT_HOLE_DIAMETER, (-19, -14)),
    ],
    ids=['front-flange', 'back-flange', 'horn', 'pivot'],
)
@pytest.mark.parametrize('high_fidelity', [False, True])
def test_servo_holes_are_in_place(
    holes: list[tuple[float, float]],
    diameter: float,
    z: tuple[float, float],
    high_fidelity: bool,
) -> None:
    """Find each hole empty, with material around it."""
    servo = a1_16.build_part(high_fidelity=high_fidelity)
    center_z = (z[0] + z[1]) / 2
    for x, y in holes:
        place = Location((x, y, center_z))
        pin = Cylinder(diameter / 2 - 0.05, z[1] - z[0]).moved(place)
        wall = Cylinder(diameter / 2 + 0.05, z[1] - z[0]).moved(place)

        assert overlap_volume(servo, pin) == pytest.approx(0, abs=1e-6)
        assert overlap_volume(servo, wall) > 0


def test_servo_nut_slots_open_at_the_edge_of_the_tabs() -> None:
    """Slide an M2 nut from outside each tab to its hole, past the screw relief."""
    servo = a1_16.build_part(high_fidelity=True)
    low, high = a1_16.NUT_SLOT_Z
    relief_z = (a1_16.FLANGE_INNER_Z + low) / 2
    for side in (-1, 1):
        z = side * (low + high) / 2
        paths = [
            *((x, y, z, 1 if x > 0 else -1, 0) for x, y in SIDE_HOLES),
            *((x, y, z, 0, -1) for x, y in REAR_HOLES),
        ]
        for x, y, center_z, out_x, out_y in paths:
            for distance in (0, 1, 2, 3):
                place = Location((x + distance * out_x, y + distance * out_y, center_z))
                nut = Cylinder(2.0, 1.4).moved(place)
                assert overlap_volume(servo, nut) == pytest.approx(0, abs=1e-6)
            place = Location((x + 2 * out_x, y + 2 * out_y, side * relief_z))
            screw_end = Cylinder(1.0, 1.4).moved(place)
            assert overlap_volume(servo, screw_end) == pytest.approx(0, abs=1e-6)
            # The walls of the slot keep the nut from turning.
            # A 4 mm nut needs 2.31 mm to turn.
            probe = Cylinder(0.1, 1.4)
            for sideways in (-2.25, 2.25):
                place = Location((x + sideways * out_y, y + sideways * out_x, center_z))
                assert overlap_volume(servo, probe.moved(place)) == pytest.approx(probe.volume)


def test_servo_tabs_have_notches_between_them() -> None:
    """Find material in each side tab, and none between the tabs."""
    servo = a1_16.build_part(high_fidelity=True)
    edge_x = (a1_16.FLANGE_BASE_HALF_WIDTH + a1_16.FLANGE_HALF_WIDTH) / 2
    probe = Cylinder(0.2, 0.5)
    for x, y in SIDE_HOLES:
        side = 1 if x > 0 else -1
        for z in (-14.5, 14.5):
            tab = probe.moved(Location((side * edge_x, y, z)))
            notch = probe.moved(Location((side * edge_x, y - a1_16.SIDE_HOLE_PITCH / 2, z)))
            assert overlap_volume(servo, tab) == pytest.approx(probe.volume)
            assert overlap_volume(servo, notch) == pytest.approx(0, abs=1e-6)


def test_only_the_original_servo_has_cable_hooks() -> None:
    """Find material above the cable channel of the original servo only."""
    x = (a1_16.HOOK_CORNER_X[0] + a1_16.HOOK_CORNER_POST_X) / 2
    probe = Cylinder(1, 1.0).moved(Location((x, 10, sum(a1_16.HOOK_Z) / 2)))

    assert overlap_volume(a1_16.build_part(high_fidelity=True), probe) == 0
    assert overlap_volume(a1_16.build_part(high_fidelity=True, cable_hooks=True), probe) > 0


def test_f3_plate_holes_match_the_servo_horn() -> None:
    """Find each screw hole and nut pocket empty, with material around it."""
    bracket = f3.build_part(high_fidelity=True)
    along_y = (90, 0, 0)
    pitch = a1_16.HORN_HOLE_CIRCLE_RADIUS
    positions = [
        (x, z) for x in (-pitch, 0, pitch) for z in (-pitch, 0, pitch) if (x, z) != (0, 0)
    ]
    # Each hole as its radius and its range along Y. The nut pocket is probed
    # with the circle inside its flats, and its wall outside its corners.
    nut_radius = f3.NUT_ACROSS_FLATS / 2
    for radius, wall_radius, y in (
        (f3.SCREW_HOLE_DIAMETER / 2, f3.SCREW_HOLE_DIAMETER / 2 + 0.05, (0, f3.NUT_FLOOR)),
        (nut_radius, nut_radius * 1.2, (f3.NUT_FLOOR, f3.NUT_BOSS_TOP)),
    ):
        for x, z in positions:
            place = Location((x, (y[0] + y[1]) / 2, z), along_y)
            pin = Cylinder(radius - 0.05, y[1] - y[0]).moved(place)
            wall = Cylinder(wall_radius, y[1] - y[0]).moved(place)

            assert overlap_volume(bracket, pin) == pytest.approx(0, abs=1e-6)
            assert overlap_volume(bracket, wall) > 0


def test_f3_does_not_overlap_the_servo(mounted_servo: Part) -> None:
    """Keep the bracket out of the servo, whose seating faces it touches."""
    assert overlap_volume(f3.build_part(high_fidelity=True), mounted_servo) == pytest.approx(
        0, abs=1e-6
    )


@pytest.mark.parametrize('x', [-f3.LUG_HOLE_X, f3.LUG_HOLE_X])
@pytest.mark.parametrize('side', [-1, 1])
def test_screw_passes_through_f3_and_the_servo(mounted_servo: Part, x: float, side: int) -> None:
    """Push an M2 screw through each lug and the flange behind it."""
    length = f3.HALF_LENGTH - a1_16.FLANGE_INNER_Z
    center_z = side * (f3.HALF_LENGTH + a1_16.FLANGE_INNER_Z) / 2
    screw = Cylinder(1.0, length).moved(Location((x, f3.LUG_HOLE_Y, center_z)))

    assert overlap_volume(f3.build_part(high_fidelity=True), screw) == pytest.approx(0, abs=1e-6)
    assert overlap_volume(mounted_servo, screw) == pytest.approx(0, abs=1e-6)


def test_f3_offset_matches_the_robot_model() -> None:
    """Compare the distance from the servo axis to F3 with the URDF."""
    urdf = LEG_URDF.read_text()
    joint = re.search(r'_femur_inner_1" type="fixed">\s*<origin [^>]*xyz="\$\{([^}]*)\}', urdf)
    assert joint is not None
    offset_mm = 1000 * sum(float(term) for term in joint[1].split('+'))

    assert f3.SERVO_LOCATION.position.Y == pytest.approx(offset_mm)
