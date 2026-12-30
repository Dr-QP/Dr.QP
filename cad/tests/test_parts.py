"""Check every CAD part in its three versions, and how the parts fit together."""

from dataclasses import replace
from functools import partial
import json
from pathlib import Path
import re
import struct
from types import ModuleType

import a1_16
import body_plates
from build123d import Box, Cylinder, Location, Part, Plane, Vector
import electronics
import f1
import f2
import f3
import head
import inner_plates
import m2_hardware as m2
import part_io
import pi5_deck
import pytest
import tibia

PARTS = {
    'a1_16': a1_16.build,
    'a1_16-original': partial(a1_16.build, cable_hooks=True),
    'F1': f1.build,
    'F2': f2.build,
    'F3': f3.build,
    'Tibia-first': tibia.build_first,
    'Tibia-second': tibia.build_second,
    'Bottom-plate': body_plates.build_bottom,
    'Top-plate': body_plates.build_top,
    'Head': head.build,
    'Horn-left': head.build_horn_left,
    'Horn-right': head.build_horn_right,
    'Deck-standoff': pi5_deck.build_standoff,
    'Pi5-deck': pi5_deck.build_deck,
    'Battery-holder-back': pi5_deck.build_holder_back,
    'Battery-holder-front': pi5_deck.build_holder_front,
    'Inner-plate-front': inner_plates.build_front,
    'Inner-plate-back': inner_plates.build_back,
    'UPS-board': electronics.build_ups_board,
    'Raspberry-Pi-5': electronics.build_raspberry_pi,
    'M2-HAT': electronics.build_m2_hat,
    'Serial-HAT': electronics.build_serial_hat,
    'IMU-HAT': electronics.build_imu_hat,
    'Motors-board': electronics.build_motors_board,
    'Camera': electronics.build_camera,
    'UPS-battery': electronics.build_ups_battery,
    'Main-battery': electronics.build_main_battery,
}
URDF_DIR = Path(__file__).resolve().parents[2] / 'packages/runtime/drqp_control/urdf'
LEG_URDF = URDF_DIR / 'leg.urdf.xacro'
ROBOT_URDF = URDF_DIR / 'drqp.urdf.xacro'
BODY_URDF = URDF_DIR / 'body.urdf.xacro'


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
        assert actual == pytest.approx(expected, abs=part_io.MM_TO_M * part_io.MESH_TOLERANCE)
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
    nut_radius = m2.NUT_ACROSS_FLATS / 2
    for radius, wall_radius, y in (
        (m2.SCREW_HOLE_DIAMETER / 2, m2.SCREW_HOLE_DIAMETER / 2 + 0.05, (0, m2.NUT_FLOOR)),
        (nut_radius, nut_radius * 1.2, (m2.NUT_FLOOR, m2.NUT_BOSS_TOP)),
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


def test_f3_uses_the_shared_m2_allowances() -> None:
    """Keep one source for the screw and nut allowances of the brackets."""
    for name in vars(m2):
        if name.isupper():
            assert getattr(f3, name) == getattr(m2, name)


def test_f2_exports_its_connectors(tmp_path: Path) -> None:
    """Pin the names and frames of F2, which mates in Onshape depend on."""
    assert exported_connectors(f2.build(), tmp_path) == {
        'horn_top': {'origin': [0, 0, 21], 'x_axis': [-1, 0, 0], 'z_axis': [0, 0, -1]},
        'horn_bottom': {'origin': [0, 0, -21], 'x_axis': [1, 0, 0], 'z_axis': [0, 0, 1]},
        'plate': {'origin': [0, -26.5, 0], 'x_axis': [1, 0, 0], 'z_axis': [0, -1, 0]},
        'plate_turned': {'origin': [0, -26.5, 0], 'x_axis': [0, 0, -1], 'z_axis': [0, -1, 0]},
    }


PLATE_HOLES = [(x, z) for x in (-8, 0, 8) for z in (-16, -8, 0, 8, 16) if x or abs(z) == 8]
# The tabs of the tibia servo touch F1 beyond this angle, within the travel in
# the URDF: docs/knowledge/data/bugs/tibia-servo-touches-f1.md.
F1_FREE_ANGLE = 104
HORN_BRACKETS = [
    pytest.param(f1, (15, -23), [(16, -8)], id='F1'),
    pytest.param(f2, (0, -26.5), [(-8, -16), (8, -16)], id='F2'),
]


@pytest.mark.parametrize('high_fidelity', [False, True])
@pytest.mark.parametrize(('module', 'plate', 'arm_holes'), HORN_BRACKETS)
def test_horn_bracket_screw_holes_are_in_place(
    module: ModuleType,
    plate: tuple[float, float],
    arm_holes: list[tuple[float, float]],
    high_fidelity: bool,
) -> None:
    """Find each screw hole of the arms and the plate, with material around it."""
    bracket = module.build_part(high_fidelity=high_fidelity)
    radius = m2.SCREW_HOLE_DIAMETER / 2
    places = [Location((x, y, z)) for x, y in HORN_HOLES + arm_holes for z in (-22, 22)]
    places += [Location((plate[0] + x, plate[1] + 1.25, z), (90, 0, 0)) for x, z in PLATE_HOLES]
    for place in places:
        pin = Cylinder(radius - 0.05, 2).moved(place)
        ring = (Cylinder(radius + 0.3, 2) - Cylinder(radius + 0.05, 2)).moved(place)

        assert overlap_volume(bracket, pin) == pytest.approx(0, abs=1e-6)
        assert overlap_volume(bracket, ring) == pytest.approx(ring.volume, rel=1e-3)


@pytest.mark.parametrize(('module', 'plate', 'arm_holes'), HORN_BRACKETS)
def test_horn_brackets_hold_nuts_and_screw_heads(
    module: ModuleType, plate: tuple[float, float], arm_holes: list[tuple[float, float]]
) -> None:
    """Find room for each nut in the plate, and each head in the arms."""
    bracket = module.build_part(high_fidelity=True)
    nut_y = plate[1] + (m2.NUT_FLOOR + m2.NUT_BOSS_TOP) / 2
    nut = Cylinder(m2.NUT_ACROSS_FLATS / 2 - 0.05, m2.NUT_BOSS_TOP - m2.NUT_FLOOR)
    # A nut turns when there is room outside its corners.
    corners = Cylinder(m2.NUT_ACROSS_FLATS / 2 * 1.2, m2.NUT_BOSS_TOP - m2.NUT_FLOOR)
    for x, z in PLATE_HOLES:
        place = Location((plate[0] + x, nut_y, z), (90, 0, 0))
        assert overlap_volume(bracket, nut.moved(place)) == pytest.approx(0, abs=1e-6)
        assert overlap_volume(bracket, corners.moved(place)) > 0
    head = Cylinder(m2.SCREW_HEAD_DIAMETER / 2 - 0.05, m2.SCREW_HEAD_DEPTH)
    for x, y in HORN_HOLES:
        for side in (-1, 1):
            place = Location((x, y, side * (module.ARM_OUTER_Z - m2.SCREW_HEAD_DEPTH / 2)))
            assert overlap_volume(bracket, head.moved(place)) == pytest.approx(0, abs=1e-6)


def coxa_limits(leg: str) -> tuple[int, int]:
    """Return the travel of the coxa of a leg in the URDF, in degrees."""
    macro = re.search(r'<xacro:macro name="leg"[^>]*>', LEG_URDF.read_text())
    robot = LEG_URDF.with_name('drqp.urdf.xacro').read_text()
    call = re.search(rf'<xacro:leg [^>]*prefix="{leg}"[^>]*>', robot)
    assert macro is not None
    assert call is not None
    # A value in the call replaces the default in the macro.
    limits = dict(re.findall(r'(coxa_lower|coxa_upper):?="?(-?\d+)', macro[0] + call[0]))
    return int(limits['coxa_lower']), int(limits['coxa_upper'])


@pytest.mark.parametrize(
    ('module', 'connector', 'joint', 'limits'),
    [
        # The bracket turns around the coxa servo, so the servo turns the other way.
        (f2, 'horn_top', 'coxa', (-85, 85)),
        # The Z axes of F2 and of the femur joint are opposite.
        (f2, 'horn_bottom', 'femur', (-98, 90)),
        (f1, 'horn', 'tibia', (-80, 110)),
    ],
    ids=['coxa', 'femur', 'tibia'],
)
def test_servo_turns_in_its_bracket_without_overlap(
    module: ModuleType, connector: str, joint: str, limits: tuple[int, int]
) -> None:
    """Turn the servo of each joint over its travel in the URDF."""
    if joint == 'coxa':
        assert coxa_limits('left_middle') == limits
    else:
        travel = re.search(
            rf'_{joint}" type="revolute">.*?lower="\$\{{radians\((-?\d+)\)\}}"'
            r' upper="\$\{radians\((-?\d+)\)\}"',
            LEG_URDF.read_text(),
            re.DOTALL,
        )
        assert travel is not None
        assert (int(travel[1]), int(travel[2])) == limits

    brackets = (module.build_part(high_fidelity=True), module.build_collision())
    servo = a1_16.build_part(high_fidelity=True)
    seat = part_io.join(module.CONNECTORS[connector], a1_16.CONNECTORS['horn'])
    # The horn of each servo points along the axis of its joint, so a positive
    # angle of the joint is one of the servo.
    end = min(limits[1], F1_FREE_ANGLE) if module is f1 else limits[1]
    for angle in (*range(limits[0], end, 15), end):
        turned = servo.moved(seat * Location((0, 0, 0), (0, 0, angle)))
        for bracket in brackets:
            assert overlap_volume(bracket, turned) == pytest.approx(0, abs=1e-6), angle


def urdf_mesh_location(link: str, urdf: str) -> Location:
    """Return where the visual mesh sits in a link of the leg, in mm."""
    match = re.search(rf'<link name="[^"]*_{link}">\s*<visual>\s*<origin ([^>]*)/>', urdf)
    assert match is not None
    rpy = re.search(r'rpy="([^"]*)"', match[1])
    assert rpy is not None
    turns = {'0': 0.0, '${pi}': 180.0, '${pi/2}': 90.0, '${-pi/2}': -90.0}
    roll, pitch, yaw = (turns[value] for value in rpy[1].split())
    about_z = Location((0, 0, 0), (0, 0, yaw))
    return about_z * Location((0, 0, 0), (0, pitch, 0)) * Location((0, 0, 0), (roll, 0, 0))


def test_joined_f2_brackets_match_the_robot_model() -> None:
    """Compare two F2, joined at their plates, with the coxa of the URDF."""
    urdf = LEG_URDF.read_text()
    joint = re.search(
        r'_coxa_inner" type="fixed">\s*<origin rpy="0 0 0" xyz="\$\{([\d.]+) \* 2\} 0 0"', urdf
    )
    assert joint is not None
    first = urdf_mesh_location('coxa_f2_link_1', urdf)
    second = Location((2000 * float(joint[1]), 0, 0)) * urdf_mesh_location('coxa_f2_link_2', urdf)
    expected = first.inverse() * second

    actual = part_io.join(f2.CONNECTORS['plate_turned'], f2.CONNECTORS['plate'])
    difference = actual.inverse() * expected
    assert difference.position.length == pytest.approx(0, abs=1e-6)
    assert difference.orientation.length == pytest.approx(0, abs=1e-6)
    assert actual.position.length == pytest.approx(53)
    # The axes are at a right angle: that of the first bracket is Z.
    assert Plane(actual).z_dir.Z == pytest.approx(0, abs=1e-9)

    bracket = f2.build_part(high_fidelity=True)
    assert overlap_volume(bracket, bracket.moved(actual)) == pytest.approx(0, abs=1e-6)


def test_f1_exports_its_connectors(tmp_path: Path) -> None:
    """Pin the names and frames of F1, which mates in Onshape depend on."""
    assert exported_connectors(f1.build(), tmp_path) == {
        'horn': {'origin': [0, 0, 21], 'x_axis': [-1, 0, 0], 'z_axis': [0, 0, -1]},
        'plate': {'origin': [15, -23, 0], 'x_axis': [-1, 0, 0], 'z_axis': [0, -1, 0]},
    }


def test_f1_axis_matches_the_urdf() -> None:
    """Join F1 to the plate of F3, and compare its pose with the URDF."""
    urdf = LEG_URDF.read_text()
    joint = re.search(r'_femur_inner_2" type="fixed">\s*<origin rpy="0 0 0" xyz="([^"]*)"', urdf)
    assert joint is not None
    offset = Location(tuple(1000 * float(value) for value in joint[1].split()))
    f3_mesh = urdf_mesh_location('femur_link_f3', urdf)
    expected = f3_mesh.inverse() * offset * urdf_mesh_location('femur_link_f1', urdf)

    actual = part_io.join(f3.CONNECTORS['plate'], f1.CONNECTORS['plate'])
    difference = actual.inverse() * expected
    assert difference.position.length == pytest.approx(0, abs=1e-6)
    assert difference.orientation.length == pytest.approx(0, abs=1e-6)

    brackets = (module.build_part(high_fidelity=True) for module in (f3, f1))
    assert overlap_volume(next(brackets), next(brackets).moved(actual)) == pytest.approx(
        0, abs=1e-6
    )


@pytest.fixture
def tibia_halves() -> tuple[Part, Part]:
    """Return both halves, joined by their connectors."""
    location = part_io.join(
        tibia.CONNECTORS_FIRST['second_half'], tibia.CONNECTORS_SECOND['first_half']
    )
    second = tibia.build_part(tibia.SECOND, high_fidelity=True).moved(location)
    return tibia.build_part(tibia.FIRST, high_fidelity=True), second


def test_tibia_exports_its_connectors(tmp_path: Path) -> None:
    """Pin the names and frames of the tibia, which mates in Onshape depend on."""
    assert exported_connectors(tibia.build_first(), tmp_path) == {
        'servo': {'origin': [3.5, 0, 0], 'x_axis': [0, 0, -1], 'z_axis': [0, -1, 0]},
        'second_half': {'origin': [0, 0, 0], 'x_axis': [1, 0, 0], 'z_axis': [0, 1, 0]},
        'foot': {'origin': [52.73, 0, -88.39], 'x_axis': [1, 0, 0], 'z_axis': [0, 0, -1]},
    }
    assert exported_connectors(tibia.build_second(), tmp_path) == {
        'first_half': {'origin': [0, 0, 0], 'x_axis': [1, 0, 0], 'z_axis': [0, -1, 0]},
    }


def urdf_offset_mm(joint: str) -> tuple[float, ...]:
    """Return the offset of a fixed joint of the leg that has no rotation."""
    match = re.search(
        rf'_{joint}" type="fixed">\s*<origin rpy="0 0 0" xyz="([^"]*)"', LEG_URDF.read_text()
    )
    assert match is not None
    return tuple(1000 * float(value) for value in match[1].split())


def test_tibia_offset_matches_the_urdf() -> None:
    """Join the servo to the tibia, and compare its pose with the URDF."""
    servo = urdf_mesh_location('tibia_servo', LEG_URDF.read_text())
    expected = Location(urdf_offset_mm('tibia_leg_joint')).inverse() * servo

    actual = part_io.join(tibia.CONNECTORS_FIRST['servo'], a1_16.CONNECTORS['rear_mount'])
    difference = actual.inverse() * expected
    assert difference.position.length == pytest.approx(0, abs=1e-6)
    assert difference.orientation.length == pytest.approx(0, abs=1e-6)


def test_tibia_tip_is_at_the_foot_link(tibia_halves: tuple[Part, Part]) -> None:
    """Find the end of the tibia where the URDF has the foot."""
    foot = tibia.CONNECTORS_FIRST['foot'].position
    assert (foot - Vector(urdf_offset_mm('foot'))).length < 1
    for half in tibia_halves:
        assert half.distance_to(foot) == pytest.approx(0, abs=0.01)
        assert half.bounding_box().min.Z == pytest.approx(foot.Z, abs=1)


def test_tibia_halves_join_without_overlap(tibia_halves: tuple[Part, Part]) -> None:
    """Put the pegs into the recesses until the columns meet."""
    first, second = tibia_halves
    assert overlap_volume(first, second) == pytest.approx(0, abs=1e-6)
    assert first.distance_to(second) == pytest.approx(0, abs=1e-6)


def test_tibia_screws_pass_through_both_halves(tibia_halves: tuple[Part, Part]) -> None:
    """Push an M3 screw with its head and nut into each column."""
    parts = [
        # Radius, and the range along Y, of the head, the screw and the nut
        (2.75, (-17.51, -6.01)),
        (1.5, (-6, 17.5)),
        (2.75, (11.01, 13.4)),
    ]
    for column in tibia.COLUMNS:
        x, z = column.center
        for radius, y in parts:
            place = Location((x, sum(y) / 2, z), (90, 0, 0))
            cylinder = Cylinder(radius, y[1] - y[0]).moved(place)
            for half in tibia_halves:
                assert overlap_volume(half, cylinder) == pytest.approx(0, abs=1e-6)
        # Both the head and the nut have a seat.
        for y in (-5, 10):
            seat = Cylinder(2.75, 1).moved(Location((x, y, z), (90, 0, 0)))
            assert sum(overlap_volume(half, seat) for half in tibia_halves) > 10


def test_tibia_holds_the_servo(tibia_halves: tuple[Part, Part]) -> None:
    """Seat the servo between the plates, and look for overlap, a gap, and the holes."""
    servo = a1_16.build_part(high_fidelity=True).moved(
        part_io.join(tibia.CONNECTORS_FIRST['servo'], a1_16.CONNECTORS['rear_mount'])
    )
    screw = Cylinder(1.0, 6.4)
    for half, side in zip(tibia_halves, (-1, 1), strict=True):
        assert overlap_volume(half, servo) == pytest.approx(0, abs=1e-6)
        assert half.distance_to(servo) == pytest.approx(0, abs=1e-6)
        assert len(tibia.SERVO_HOLES) == 8
        for x, z in tibia.SERVO_HOLES:
            pushed = screw.moved(Location((x, side * 14.3, z), (90, 0, 0)))
            assert overlap_volume(half, pushed) == pytest.approx(0, abs=1e-6)
            assert overlap_volume(servo, pushed) == pytest.approx(0, abs=1e-6)


@pytest.mark.parametrize('side', [tibia.FIRST, tibia.SECOND])
def test_low_fidelity_tibia_has_the_same_holes(side: int) -> None:
    """Find the holes of the servo and the columns in the simpler model."""
    half = tibia.build_part(side, high_fidelity=False)
    # The holes of the servo go through the plate, and those of the columns on to
    # where the halves meet.
    plate_y, column_y = side * tibia.PLATE_INNER_Y, 0
    for (x, z), diameter, inner_y in [
        *((hole, m2.SCREW_HOLE_DIAMETER, plate_y) for hole in tibia.SERVO_HOLES),
        *((column.center, tibia.SCREW_DIAMETER, column_y) for column in tibia.COLUMNS),
    ]:
        outer_y = side * tibia.PLATE_OUTER_Y
        place = Location((x, (outer_y + inner_y) / 2, z), (90, 0, 0))
        length = abs(outer_y - inner_y)
        pin = Cylinder(diameter / 2 - 0.05, length).moved(place)
        ring = Cylinder(diameter / 2 + 0.3, length) - Cylinder(diameter / 2 + 0.05, length)
        assert overlap_volume(half, pin) == pytest.approx(0, abs=1e-6)
        assert overlap_volume(half, ring.moved(place)) == pytest.approx(ring.volume, rel=1e-3)


PLATES = [body_plates.BOTTOM, body_plates.TOP]


def urdf_coxa_axes() -> dict[str, tuple[float, float, float]]:
    """Return X and Y in mm, and the yaw in degrees, of each leg in the URDF."""
    legs = re.findall(
        r'prefix="(\w+)" x="([^"]+)" y="([^"]+)" yaw="\$\{([^}]+)\}"', ROBOT_URDF.read_text()
    )
    axes = {}
    for name, x, y, yaw in legs:
        factor, divisor = re.fullmatch(r'(-?(?:\d\*)?)pi/(\d)', yaw).groups()
        turns = {'': 1, '-': -1}.get(factor) or int(factor.rstrip('*'))
        axes[name] = (1000 * float(x), 1000 * float(y), turns * 180 / int(divisor))
    return axes


@pytest.fixture(scope='module')
def body_height_mm() -> float:
    """Return the height of the body in the URDF."""
    match = re.search(r'name="body_height" value="([^"]+)"', BODY_URDF.read_text())
    assert match is not None
    return 1000 * float(match[1])


@pytest.mark.parametrize('connectors', [body_plates.BOTTOM_CONNECTORS, body_plates.TOP_CONNECTORS])
def test_coxa_servos_match_the_urdf(
    connectors: dict[str, Location], body_height_mm: float
) -> None:
    """Join a servo to each seat, and compare its pose with the URDF."""
    servo_mesh = Location((0, 0, 0), (0, 0, -90))
    assert re.search(
        r'_coxa_servo">\s*<visual>\s*<origin xyz="0 0 0" rpy="0 0 \$\{-pi/2\}"',
        LEG_URDF.read_text(),
    )
    axes = urdf_coxa_axes()
    assert len(axes) == 6
    assert {name for name in connectors if name.startswith('coxa_')} == {
        f'coxa_{leg}' for leg in axes
    }
    for leg, (x, y, yaw) in axes.items():
        expected = Location((x, y, body_height_mm / 2), (0, 0, yaw)) * servo_mesh
        actual = part_io.join(connectors[f'coxa_{leg}'], a1_16.CONNECTORS['rear_mount'])
        difference = actual.inverse() * expected
        assert difference.position.length == pytest.approx(0, abs=1e-6)
        assert difference.orientation.length == pytest.approx(0, abs=1e-6)


def test_body_plates_export_their_connectors(tmp_path: Path) -> None:
    """Pin the names and frames, which mates in Onshape depend on."""
    seats = {
        'coxa_left_middle': {'origin': [0, 67, 18.5], 'x_axis': [1, 0, 0]},
        'coxa_right_middle': {'origin': [0, -67, 18.5], 'x_axis': [-1, 0, 0]},
    }
    for build, name, up, others in (
        (
            body_plates.build_bottom,
            'top_plate',
            1,
            {'head', 'inner_plate_front', 'inner_plate_back'},
        ),
        (body_plates.build_top, 'bottom_plate', -1, {'head', 'deck_standoff'}),
    ):
        connectors = exported_connectors(build(), tmp_path)
        assert set(connectors) == {name, *others, *(f'coxa_{leg}' for leg in body_plates.LEGS)}
        assert connectors[name] == {
            'origin': [0, 0, 18.5],
            'x_axis': [1, 0, 0],
            'z_axis': [0, 0, up],
        }
        for seat, frame in seats.items():
            assert connectors[seat] == {**frame, 'z_axis': [0, 0, -1]}
        diagonal = 0.5**0.5
        assert connectors['coxa_left_front']['x_axis'] == pytest.approx([diagonal, -diagonal, 0])


def test_body_plates_join_in_the_frame_of_the_body() -> None:
    """Keep both plates where the assembled robot has them."""
    location = part_io.join(
        body_plates.BOTTOM_CONNECTORS['top_plate'], body_plates.TOP_CONNECTORS['bottom_plate']
    )
    assert location.position.length == pytest.approx(0, abs=1e-9)
    assert location.orientation.length == pytest.approx(0, abs=1e-9)


@pytest.mark.parametrize('leg', body_plates.LEGS)
def test_servo_and_f2_fit_between_the_body_plates(leg: str) -> None:
    """Mount the servo of each leg, and turn its F2 between both ends of the travel."""
    plates = [body_plates.build_part(plate, high_fidelity=True) for plate in PLATES]
    seat = part_io.join(
        body_plates.BOTTOM_CONNECTORS[f'coxa_{leg}'], a1_16.CONNECTORS['rear_mount']
    )
    servo = a1_16.build_part(high_fidelity=True).moved(seat)
    # Both flanges rest on their plate.
    for plate in plates:
        assert overlap_volume(plate, servo) == pytest.approx(0, abs=1e-6)
        assert plate.distance_to(servo) == pytest.approx(0, abs=1e-6)

    # The simulation turns the collision models past each other.
    plates += [body_plates.build_collision(plate) for plate in PLATES]
    on_horn = part_io.join(a1_16.CONNECTORS['horn'], f2.CONNECTORS['horn_top'])
    for bracket in (f2.build_part(high_fidelity=True), f2.build_collision()):
        for angle in (coxa_limits(leg)[0], -45, 0, 45, coxa_limits(leg)[1]):
            turned = bracket.moved(seat * Location((0, 0, 0), (0, 0, angle)) * on_horn)
            for plate in plates:
                assert overlap_volume(plate, turned) == pytest.approx(0, abs=1e-6), angle


@pytest.mark.parametrize('high_fidelity', [False, True])
def test_body_plate_holes_line_up(high_fidelity: bool) -> None:
    """Push the screws of the servos and the standoffs through both plates."""
    plates = [body_plates.build_part(plate, high_fidelity=high_fidelity) for plate in PLATES]
    centers = [
        *((center, m2.SCREW_HOLE_DIAMETER) for center in body_plates.servo_hole_centers()),
        *((center, 3.4) for center in body_plates.STANDOFF_HOLES),
    ]
    assert len(centers) == 6 * 8 + 12
    for plate, z in zip(plates, (1.0, 36.0), strict=True):
        for (x, y), diameter in centers:
            place = Location((x, y, z))
            pin = Cylinder(diameter / 2 - 0.05, 2).moved(place)
            ring = (Cylinder(diameter / 2 + 0.3, 2) - Cylinder(diameter / 2 + 0.05, 2)).moved(
                place
            )
            assert overlap_volume(plate, pin) == pytest.approx(0, abs=1e-6)
            assert overlap_volume(plate, ring) == pytest.approx(ring.volume, rel=1e-3)


def test_servo_screws_pass_through_the_body_plates() -> None:
    """Push the M2 screws through a seat of each plate and the servo in it."""
    plates = [body_plates.build_part(plate, high_fidelity=True) for plate in PLATES]
    seat = part_io.join(
        body_plates.BOTTOM_CONNECTORS['coxa_left_front'], a1_16.CONNECTORS['rear_mount']
    )
    servo = a1_16.build_part(high_fidelity=True).moved(seat)
    axis, angle = body_plates.LEGS['left_front']
    for hole in body_plates.SERVO_HOLES:
        place = Location((*axis, 0), (0, 0, angle)) * Location(hole)
        for plate, z in zip(plates, (3.5, 33.5), strict=True):
            screw = Cylinder(1.0, 7).moved(Location((place.position.X, place.position.Y, z)))
            assert overlap_volume(plate, screw) == pytest.approx(0, abs=1e-6)
            assert overlap_volume(servo, screw) == pytest.approx(0, abs=1e-6)


def test_head_exports_its_connectors(tmp_path: Path) -> None:
    """Pin the names and frames of the head, which mates in Onshape depend on."""
    connectors = exported_connectors(head.build(), tmp_path)
    assert set(connectors) == {'bottom_plate', 'top_plate', 'camera', 'horn_left', 'horn_right'}
    along_x = {'x_axis': [1, 0, 0]}
    assert connectors['bottom_plate'] == {**along_x, 'origin': [98.9, 0, 0], 'z_axis': [0, 0, 1]}
    assert connectors['top_plate'] == {**along_x, 'origin': [98.9, 0, 37], 'z_axis': [0, 0, -1]}
    assert connectors['camera'] == {
        'origin': [131.763, 0, 18.5],
        'x_axis': [0, 1, 0],
        'z_axis': [1, 0, 0],
    }


def test_horns_export_their_connectors(tmp_path: Path) -> None:
    """Pin the frames where the horns meet the head."""
    on_head = exported_connectors(head.build(), tmp_path)
    slope, up = 0.5, 0.5**0.5
    for build, name, side in (
        (head.build_horn_left, 'horn_left', 1),
        (head.build_horn_right, 'horn_right', -1),
    ):
        on_horn = exported_connectors(build(), tmp_path)
        assert set(on_horn) == {'head'}
        for connector, facing in ((on_head[name], 1), (on_horn['head'], -1)):
            assert connector['origin'] == [119.16, side * 17.336, 35.705]
            assert connector['x_axis'] == pytest.approx([-side * up, up, 0])
            assert connector['z_axis'] == pytest.approx(
                [facing * slope, facing * side * slope, facing * up]
            )


def test_head_has_a_recess_for_the_lens() -> None:
    """Find the square recess behind the lens hole."""
    shape = head.build_part(high_fidelity=True)
    place = Location((129.513, 0, 18.5))
    inside, around, wide = (Box(1.4, size, size) for size in (8.5, 8.7, 10))
    assert overlap_volume(shape, inside.moved(place)) == pytest.approx(0, abs=1e-6)
    ring = wide - around
    assert overlap_volume(shape, ring.moved(place)) == pytest.approx(ring.volume, rel=1e-3)


def test_head_fits_the_plates() -> None:
    """Join the head to both plates, and look for overlap and the screw holes."""
    shape = head.build_part(high_fidelity=True)
    x, y = body_plates.HEAD_HOLE
    screws = [Cylinder(1.05, 60).moved(Location((x, side * y, 18.5))) for side in (-1, 1)]
    for plate, name in zip(PLATES, ('bottom_plate', 'top_plate'), strict=True):
        connectors = (body_plates.BOTTOM_CONNECTORS, body_plates.TOP_CONNECTORS)[plate]
        location = part_io.join(connectors['head'], head.CONNECTORS[name])
        # All parts of the body share one frame.
        assert location.position.length == pytest.approx(0, abs=1e-9)
        assert location.orientation.length == pytest.approx(0, abs=1e-9)

        plate_shape = body_plates.build_part(plate, high_fidelity=True)
        assert overlap_volume(plate_shape, shape) == pytest.approx(0, abs=1e-6)
        assert plate_shape.distance_to(shape) == pytest.approx(0, abs=1e-6)
        for screw in screws:
            assert overlap_volume(plate_shape, screw) == pytest.approx(0, abs=1e-6)
            assert overlap_volume(shape, screw) == pytest.approx(0, abs=1e-6)


@pytest.mark.parametrize('high_fidelity', [False, True])
def test_head_holes_are_in_place(high_fidelity: bool) -> None:
    """Find the holes for the plates, the camera board and the lens."""
    shape = head.build_part(high_fidelity=high_fidelity)
    along_x = (0, 90, 0)
    x, y = body_plates.HEAD_HOLE
    holes = [
        *(((x, side * y, z), (0, 0, 0), 2.2, 2.0) for side in (-1, 1) for z in (-1, 38)),
        *(((127.863, *center), along_x, 1.8, 1.8) for center in head.CAMERA_HOLES),
        # In front of the recess for the lens
        ((131.013, 0, 18.5), along_x, 7.8, 1.5),
    ]
    assert len(holes) == 9
    for position, rotation, diameter, length in holes:
        place = Location(position, rotation)
        pin = Cylinder(diameter / 2 - 0.05, length)
        ring = Cylinder(diameter / 2 + 0.3, length) - Cylinder(diameter / 2 + 0.05, length)
        assert overlap_volume(shape, pin.moved(place)) == pytest.approx(0, abs=1e-6)
        assert overlap_volume(shape, ring.moved(place)) == pytest.approx(ring.volume, rel=1e-3)


def test_camera_looks_out_where_the_urdf_has_it(body_height_mm: float) -> None:
    """Compare the center of the lens hole with the camera link."""
    joint = re.search(
        r'name="base_bottom_to_camera" type="fixed">\s*<origin rpy="0 0 0" xyz="([^"]*)"',
        BODY_URDF.read_text(),
    )
    assert joint is not None
    link = Vector(*(1000 * float(value) for value in joint[1].split()))
    link += Vector(0, 0, body_height_mm / 2)
    lens = head.CONNECTORS['camera'].position
    assert lens.Y == pytest.approx(link.Y)
    assert lens.Z == pytest.approx(link.Z)
    # The URDF rounds this to whole millimetres.
    assert lens.X == pytest.approx(link.X, abs=0.5)


@pytest.mark.parametrize(('side', 'name'), [(head.LEFT, 'horn_left'), (head.RIGHT, 'horn_right')])
def test_horn_fits_its_recess(side: int, name: str) -> None:
    """Join a horn to the head, and look for overlap."""
    location = part_io.join(head.CONNECTORS[name], head.HORN_CONNECTORS[side]['head'])
    assert location.position.length == pytest.approx(0, abs=1e-6)
    horn = head.build_horn_part(side)
    assert head.build_part(high_fidelity=True).distance_to(horn) == pytest.approx(0, abs=1e-6)
    assert overlap_volume(head.build_part(high_fidelity=True), horn) == pytest.approx(0, abs=1e-6)
    # The recess holds the horn on all sides.
    pushed = horn.moved(Location((0, 0, 0.5)))
    assert overlap_volume(head.build_part(high_fidelity=True), pushed) > 0.1


@pytest.fixture(scope='module')
def deck_parts() -> dict[str, Part]:
    """Return the detailed parts of the Raspberry Pi 5 deck."""
    return {
        'standoff': pi5_deck.build_standoff_part(high_fidelity=True),
        'deck': pi5_deck.build_deck_part(high_fidelity=True),
        'holder_back': pi5_deck.build_holder_back_part(high_fidelity=True),
        'holder_front': pi5_deck.build_holder_front_part(high_fidelity=True),
    }


def test_battery_holder_has_its_vents(deck_parts: dict[str, Part]) -> None:
    """Find vents at the ends of the pattern, and the walls between them."""
    holder = deck_parts['holder_back']
    for x, y in ((8.66, 7), (8.66, -7), (57.16, 21), (57.16, -21), (69.28, 14), (69.28, -14)):
        pin = Cylinder(4.2, 26).moved(Location((x, y, 49.8)))
        assert overlap_volume(holder, pin) == pytest.approx(0, abs=1e-6)
        assert overlap_volume(holder, pin.moved(Location((0, 1, 0)))) > 1


def test_deck_parts_export_their_connectors(tmp_path: Path) -> None:
    """Pin the names and frames of the deck, which mates in Onshape depend on."""

    def frame(origin: list[float], x_axis: list[float], z_axis: list[float]) -> dict:
        return {'origin': origin, 'x_axis': x_axis, 'z_axis': z_axis}

    x, y, up, down = [1, 0, 0], [0, 1, 0], [0, 0, 1], [0, 0, -1]
    assert exported_connectors(pi5_deck.build_standoff(), tmp_path) == {
        'top_plate': frame([0, 0, 37], x, down),
        'deck': frame([0, 0, 49], x, up),
        'main_battery': frame([-109.243, 0, 49], x, up),
    }
    assert exported_connectors(pi5_deck.build_deck(), tmp_path) == {
        'standoff': frame([0, 0, 49], x, down),
        'battery_holder': frame([33.743, 0, 51.6], x, up),
    }
    assert exported_connectors(pi5_deck.build_holder_back(), tmp_path) == {
        'deck': frame([33.743, 0, 51.6], x, down),
        'front_half': frame([-3.757, 0, 49.8], y, [-1, 0, 0]),
        'raspberry_pi': frame([38.698, 0.142, 64.8], x, up),
        'battery_lower': frame([33.743, 0, 39.6], x, up),
        'battery_upper': frame([33.743, 0, 50.6], x, up),
    }
    assert exported_connectors(pi5_deck.build_holder_front(), tmp_path) == {
        'back_half': frame([-3.757, 0, 49.8], y, x),
    }


def test_deck_stacks_on_the_top_plate(deck_parts: dict[str, Part]) -> None:
    """Join the parts from the top plate up, and look for overlap."""
    top_plate = body_plates.build_part(body_plates.TOP, high_fidelity=True)
    stack = [top_plate]
    for lower, upper, part in (
        (
            body_plates.TOP_CONNECTORS['deck_standoff'],
            pi5_deck.STANDOFF_CONNECTORS['top_plate'],
            deck_parts['standoff'],
        ),
        (
            pi5_deck.STANDOFF_CONNECTORS['deck'],
            pi5_deck.DECK_CONNECTORS['standoff'],
            deck_parts['deck'],
        ),
        (
            pi5_deck.DECK_CONNECTORS['battery_holder'],
            pi5_deck.HOLDER_BACK_CONNECTORS['deck'],
            deck_parts['holder_back'],
        ),
    ):
        location = part_io.join(lower, upper)
        # All parts of the body share one frame.
        assert location.position.length == pytest.approx(0, abs=1e-6)
        assert location.orientation.length == pytest.approx(0, abs=1e-6)
        assert stack[-1].distance_to(part) == pytest.approx(0, abs=1e-6)
        for below in stack:
            assert overlap_volume(below, part) == pytest.approx(0, abs=1e-6)
        stack.append(part)


def test_battery_holder_halves_plug_together(deck_parts: dict[str, Part]) -> None:
    """Join the halves, and find the snap fit."""
    location = part_io.join(
        pi5_deck.HOLDER_BACK_CONNECTORS['front_half'],
        pi5_deck.HOLDER_FRONT_CONNECTORS['back_half'],
    )
    assert location.position.length == pytest.approx(0, abs=1e-6)
    assert location.orientation.length == pytest.approx(0, abs=1e-6)
    back, front = deck_parts['holder_back'], deck_parts['holder_front']
    assert overlap_volume(back, front) == pytest.approx(0, abs=1e-6)
    assert back.distance_to(front) == pytest.approx(0, abs=1e-6)
    # Pulling the front half out presses its snaps against the back half.
    assert overlap_volume(back, front.moved(Location((-0.5, 0, 0)))) > 1
    for part in ('deck', 'standoff'):
        assert overlap_volume(deck_parts[part], front) == pytest.approx(0, abs=1e-6)


def test_batteries_fit_the_holder(deck_parts: dict[str, Part]) -> None:
    """Find both bays free from the bars at one end to those at the other."""
    for z in (44.3, 55.3):
        battery = Box(92.9, 51.9, 9.3).moved(Location((33.743, 0, z)))
        for part in ('holder_back', 'holder_front'):
            assert overlap_volume(deck_parts[part], battery) == pytest.approx(0, abs=1e-6)
            longer = battery.moved(Location((-1 if part == 'holder_front' else 1, 0, 0)))
            assert overlap_volume(deck_parts[part], longer) > 1


@pytest.mark.parametrize('high_fidelity', [False, True])
def test_deck_holes_are_in_place(high_fidelity: bool) -> None:
    """Find the screw holes of the deck, and those for the Raspberry Pi."""
    standoff = pi5_deck.build_standoff_part(high_fidelity=high_fidelity)
    deck = pi5_deck.build_deck_part(high_fidelity=high_fidelity)
    holder = pi5_deck.build_holder_back_part(high_fidelity=high_fidelity)
    pillars = [(x, y) for x, y in body_plates.STANDOFF_HOLES if abs(x) < 90]
    # The mounting holes of a Raspberry Pi 5 are 58 mm and 49 mm apart.
    pi_holes = [(38.698 + x, 0.142 + y) for x in (-29, 29) for y in (-24.5, 24.5)]
    tabs = [(33.743, 38.5), (33.743, -38.5)]
    posts = [(-116.217, 44.072), (-116.217, -44.072)]
    for part, centers, diameter, z, length in (
        (standoff, pillars, 3.4, 43.0, 11.9),
        (standoff, posts, 2.4, 38.6, 3.0),
        (standoff, posts, 3.8, 44.6, 8.5),
        (deck, pillars, 3.4, 49.75, 1.5),
        (deck, tabs, 3.9, 50.3, 2.5),
        (holder, tabs, 3.3, 53.1, 3.0),
        (holder, pi_holes, 2.728, 63.6, 2.3),
    ):
        pin = Cylinder(diameter / 2 - 0.05, length)
        ring = Cylinder(diameter / 2 + 0.3, length) - Cylinder(diameter / 2 + 0.05, length)
        for x, y in centers:
            place = Location((x, y, z))
            assert overlap_volume(part, pin.moved(place)) == pytest.approx(0, abs=1e-6)
            assert overlap_volume(part, ring.moved(place)) == pytest.approx(ring.volume, rel=1e-3)


@pytest.mark.parametrize('leg', ['left_back', 'right_back', 'left_middle', 'left_front'])
def test_coxa_bracket_clears_the_standoff(leg: str, deck_parts: dict[str, Part]) -> None:
    """Turn F2 on the coxa servos past the standoff, over the travel in the URDF."""
    limits = coxa_limits(leg)
    seat = part_io.join(body_plates.TOP_CONNECTORS[f'coxa_{leg}'], a1_16.CONNECTORS['rear_mount'])
    on_horn = part_io.join(a1_16.CONNECTORS['horn'], f2.CONNECTORS['horn_top'])
    standoffs = (deck_parts['standoff'], pi5_deck.build_standoff_collision())
    for bracket in (f2.build_part(high_fidelity=True), f2.build_collision()):
        for angle in {*range(limits[0], limits[1], 10), *limits}:
            turned = bracket.moved(seat * Location((0, 0, 0), (0, 0, angle)) * on_horn)
            for standoff in standoffs:
                assert overlap_volume(standoff, turned) == pytest.approx(0, abs=1e-6), angle


INNER_PLATES = {
    'front': (inner_plates.build_front, inner_plates.build_front_part),
    'back': (inner_plates.build_back, inner_plates.build_back_part),
}


@pytest.mark.parametrize(('name', 'x'), [('front', 70.33), ('back', -70.33)])
def test_inner_plates_export_their_connectors(name: str, x: float, tmp_path: Path) -> None:
    """Pin the frame where each inner plate lies on the bottom plate."""
    bottom_plate = exported_connectors(body_plates.build_bottom(), tmp_path)
    assert bottom_plate[f'inner_plate_{name}'] == {
        'origin': [x, 0, 5],
        'x_axis': [1, 0, 0],
        'z_axis': [0, 0, 1],
    }
    expected = {'bottom_plate': {'origin': [x, 0, 5], 'x_axis': [1, 0, 0], 'z_axis': [0, 0, -1]}}
    if name == 'front':
        up = {'x_axis': [1, 0, 0], 'z_axis': [0, 0, 1]}
        expected['motors_board'] = {'origin': [40.39, 15, 10], **up}
    assert exported_connectors(INNER_PLATES[name][0](), tmp_path) == expected


def test_inner_plates_fit_the_bottom_plate() -> None:
    """Join both plates to the bottom plate, and look for overlap."""
    others = [body_plates.build_part(plate, high_fidelity=True) for plate in PLATES]
    for leg in body_plates.LEGS:
        seat = part_io.join(
            body_plates.BOTTOM_CONNECTORS[f'coxa_{leg}'], a1_16.CONNECTORS['rear_mount']
        )
        others.append(a1_16.build_part(high_fidelity=True).moved(seat))
    for name, (build, _) in INNER_PLATES.items():
        cad_part = build()
        location = part_io.join(
            body_plates.BOTTOM_CONNECTORS[f'inner_plate_{name}'],
            cad_part.connectors['bottom_plate'],
        )
        # All parts of the body share one frame.
        assert location.position.length == pytest.approx(0, abs=1e-6)
        assert location.orientation.length == pytest.approx(0, abs=1e-6)
        assert others[0].distance_to(cad_part.high_fidelity) == pytest.approx(0, abs=1e-6)
        for other in others:
            assert overlap_volume(cad_part.high_fidelity, other) == pytest.approx(0, abs=1e-6)
        others.append(cad_part.high_fidelity)


@pytest.mark.parametrize('high_fidelity', [False, True])
def test_inner_plate_holes_are_in_place(high_fidelity: bool) -> None:
    """Find the holes for the standoffs, the board and the grid."""
    plates = {
        name: build(high_fidelity=high_fidelity) for name, (_, build) in INNER_PLATES.items()
    }
    standoffs = [(x, y) for x, y in body_plates.STANDOFF_HOLES if abs(x) < 90]
    front = [hole for hole in standoffs if hole[0] > 0]
    back = [hole for hole in standoffs if hole[0] < 0]
    board = [(8.65, 23.91), (8.65, -4.03), (59.45, 39.15), (60.72, -9.11)]
    grid = [(-4.15 - 10 * i, 5.02 + 10 * j) for i in range(7) for j in range(-6, 6)]
    # The corners of the grid are outside the plate, or at a standoff.
    grid = [
        (x, y)
        for x, y in grid
        if abs(y - 0.02) < 40 or (abs(y - 0.02) < 50 and x > -60) or x > -20
    ]
    assert (len(front), len(back), len(grid)) == (4, 4, 72)
    for name, centers, diameter, z, length in (
        ('front', front, 3.4, 6, 2),
        ('front', board, 1.8, 8.3, 6.6),
        ('back', back, 5.2, 7.5, 5),
        ('back', grid, 2.2, 9, 2),
    ):
        pin = Cylinder(diameter / 2 - 0.05, length)
        ring = Cylinder(diameter / 2 + 0.3, length) - Cylinder(diameter / 2 + 0.05, length)
        for x, y in centers:
            place = Location((x, y, z))
            assert overlap_volume(plates[name], pin.moved(place)) == pytest.approx(0, abs=1e-6)
            shared = overlap_volume(plates[name], ring.moved(place))
            assert shared == pytest.approx(ring.volume, rel=1e-3)


@pytest.mark.parametrize(
    ('name', 'below', 'above'),
    [
        ('UPS-board', 'battery_holder', {'raspberry_pi': 7.0}),
        ('Raspberry-Pi-5', 'ups_board', {'m2_hat': 17.6}),
        ('M2-HAT', 'raspberry_pi', {'serial_hat': 13.6}),
        ('Serial-HAT', 'm2_hat', {'imu_hat': 12.6}),
        ('IMU-HAT', 'serial_hat', {}),
        ('Motors-board', 'inner_plate', {}),
        ('Camera', 'head', {}),
        ('UPS-battery', 'battery_holder', {}),
        ('Main-battery', 'standoff', {}),
    ],
)
def test_electronics_export_their_connectors(
    name: str, below: str, above: dict[str, float], tmp_path: Path
) -> None:
    """Pin the names and frames of the electronics, which mates in Onshape depend on."""
    x = [1, 0, 0]
    expected = {below: {'origin': [0, 0, 0], 'x_axis': x, 'z_axis': [0, 0, -1]}}
    for connector, height in above.items():
        expected[connector] = {'origin': [0, 0, height], 'x_axis': x, 'z_axis': [0, 0, 1]}
    assert exported_connectors(PARTS[name](), tmp_path) == expected


@pytest.mark.parametrize('version', ['high_fidelity', 'low_fidelity'])
def test_board_holes_are_in_place(version: str) -> None:
    """Find the mounting holes of the boards, on the pattern of the Raspberry Pi."""
    pattern = [(x, y) for x in (-29, 29) for y in (-24.5, 24.5)]
    # The serial HAT is half as wide. Its holes are 23 mm apart.
    half = [(x, y) for x in (-29, 29) for y in (-24.5, -1.5)]
    camera = [(x, y) for x in (-10.5, 10.5) for y in (-0.1, 12.48)]
    # The holes of an Arduino Uno, for the pegs of the front inner plate
    pegs = [(-31.74, 8.91), (-31.74, -19.03), (19.06, 24.15), (20.33, -24.11)]
    for name, centers, diameter, z in (
        ('UPS-board', pattern, 2.7, 1.0),
        ('Raspberry-Pi-5', pattern, 2.7, 0.8),
        ('M2-HAT', pattern, 2.7, 0.8),
        ('Serial-HAT', half, 2.7, 0.8),
        ('IMU-HAT', pattern, 2.7, 0.8),
        ('Camera', camera, 2.1, -5.3),
        ('Motors-board', pegs, 3.2, 0.8),
    ):
        part = getattr(PARTS[name](), version)
        pin = Cylinder(diameter / 2 - 0.05, 0.9)
        ring = Cylinder(diameter / 2 + 0.3, 0.9) - Cylinder(diameter / 2 + 0.05, 0.9)
        for x, y in centers:
            place = Location((x, y, z))
            assert overlap_volume(part, pin.moved(place)) == pytest.approx(0, abs=1e-6), name
            shared = overlap_volume(part, ring.moved(place))
            assert shared == pytest.approx(ring.volume, rel=1e-3), name
