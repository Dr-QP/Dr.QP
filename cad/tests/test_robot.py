"""Check the assembled robot against the URDF, and its meshes."""

from itertools import combinations
from math import degrees, pi
from pathlib import Path
import re
import struct
import xml.etree.ElementTree as ET

from build123d import CenterOf, Compound, Location, Part, Vector
import electronics
import part_io
import pytest
import robot

PACKAGE_DIR = Path(__file__).resolve().parents[2] / 'packages/runtime/drqp_control'
URDF_DIR = PACKAGE_DIR / 'urdf'
MESH_DIR = PACKAGE_DIR / 'meshes'
XACRO = '{http://ros.org/wiki/xacro}'
TOLERANCE = 0.01  # mm


def evaluate(text: str, values: dict[str, float]) -> list[float]:
    """Return the numbers of an attribute, with its xacro expressions."""

    def number(match: re.Match) -> str:
        # The expressions are arithmetic, from a file of this repository.
        return repr(float(eval(match[1], {'__builtins__': {}, 'pi': pi}, values)))

    return [float(value) for value in re.sub(r'\$\{([^}]*)\}', number, text).split()]


def urdf_location(element: ET.Element | None, values: dict[str, float]) -> Location:
    """Return the location of an <origin> element in mm."""
    if element is None:
        return Location()
    xyz = evaluate(element.get('xyz', '0 0 0'), values)
    roll, pitch, yaw = map(degrees, evaluate(element.get('rpy', '0 0 0'), values))
    turned = Location((0, 0, 0), (0, 0, yaw)) * Location((0, 0, 0), (0, pitch, 0))
    return Location(tuple(1000 * v for v in xyz)) * turned * Location((0, 0, 0), (roll, 0, 0))


def urdf_leg(leg: str, angles: dict[str, float]) -> dict[str, Location]:
    """Return where the URDF has the mesh of each link of a leg, in the frame of the body."""
    body = ET.parse(URDF_DIR / 'body.urdf.xacro').getroot()
    height = float(body.find(f'{XACRO}property[@name="body_height"]').get('value'))
    call = ET.parse(URDF_DIR / 'drqp.urdf.xacro').getroot().find(f'{XACRO}leg[@prefix="{leg}"]')
    values = {name: evaluate(call.get(name), {})[0] for name in ('x', 'y', 'yaw')}
    macro = ET.parse(URDF_DIR / 'leg.urdf.xacro').getroot().find(f'{XACRO}macro')

    def short(name: str) -> str:
        return name.rpartition('${prefix}_')[2]

    values['robot_name'] = 0
    links = {'${robot_name}/base_center_link': Location((0, 0, 1000 * height / 2))}
    for joint in macro.iter('joint'):
        place = links[joint.find('parent').get('link')]
        place *= urdf_location(joint.find('origin'), values)
        if joint.get('type') == 'revolute':
            axis = tuple(evaluate(joint.find('axis').get('xyz'), {}))
            angle = angles[short(joint.get('name'))]
            place *= Location((0, 0, 0), axis, angle)
        links[joint.find('child').get('link')] = place
    return {
        short(link.get('name')): links[link.get('name')]
        * urdf_location(link.find('visual/origin'), {})
        for link in macro.iter('link')
        if link.find('visual') is not None
    }


@pytest.mark.parametrize(
    ('leg', 'angles'),
    [
        ('left_front', (0, 0, 0)),
        ('left_middle', (30, -40, 50)),
        ('right_back', (-20, 35, -60)),
    ],
)
def test_leg_matches_the_urdf(leg: str, angles: tuple[float, float, float]) -> None:
    """Join a leg, and find each link at its place in the URDF."""
    coxa, femur, tibia = angles
    actual = robot.place_leg(leg, coxa=coxa, femur=femur, tibia_angle=tibia)
    expected = urdf_leg(leg, {'coxa': coxa, 'femur': femur, 'tibia': tibia})
    # The URDF has both halves of the tibia as one link, so they share its frame.
    expected['tibia_leg_second'] = expected['tibia_leg']
    assert set(actual) == set(expected)
    for link, place in expected.items():
        difference = actual[link].inverse() * place
        assert difference.position.length < TOLERANCE, link
        # An angle that moves a point at 100 mm by the tolerance
        assert difference.orientation.length < degrees(TOLERANCE / 100), link


def overlap_volume(first: Part, second: Part) -> float:
    """Return the volume two shapes share."""
    shared = first & second
    return sum(solid.volume for solid in shared.solids()) if shared else 0.0


def boxes_touch(first: Part, second: Part) -> bool:
    """Tell if the bounding boxes of two shapes meet."""
    a, b = first.bounding_box(), second.bounding_box()
    return all(
        low_a <= high_b and low_b <= high_a
        for low_a, high_a, low_b, high_b in zip(a.min, a.max, b.min, b.max, strict=True)
    )


def test_neutral_robot_does_not_overlap() -> None:
    """Assemble the robot with all joints at zero, and look for overlap."""
    fixed = {**robot.place_body(), **robot.place_electronics()}
    shapes = {name: part.high_fidelity.moved(place) for name, (part, place) in fixed.items()}
    leg_parts = robot.build_leg_parts()
    for leg in robot.LEGS:
        for link, place in robot.place_leg(leg).items():
            shapes[f'{leg}/{link}'] = leg_parts[link].high_fidelity.moved(place)
    assert len(shapes) == 11 + 10 + 6 * 9

    checked = 0
    for (first_name, first), (second_name, second) in combinations(shapes.items(), 2):
        if boxes_touch(first, second):
            checked += 1
            shared = overlap_volume(first, second)
            assert shared == pytest.approx(0, abs=1e-3), (first_name, second_name)
    assert checked > 100


def test_imu_is_where_the_urdf_has_it() -> None:
    """Stack the boards up to the IMU, and compare the place of its chip with the URDF."""
    body = ET.parse(URDF_DIR / 'body.urdf.xacro').getroot()
    height = float(body.find(f'{XACRO}property[@name="body_height"]').get('value'))
    joint = body.find('.//joint[@name="base_center_to_imu"]')
    chip = Location((0, 0, 1000 * height / 2)) * urdf_location(joint.find('origin'), {})

    part, place = robot.place_electronics()['IMU-HAT']
    module = electronics.IMU_BOARD.blocks[-1]
    center = place * Location((sum(module.x) / 2, sum(module.y) / 2, module.z[1]))
    assert center.position.X == pytest.approx(chip.position.X, abs=0.01)
    assert center.position.Y == pytest.approx(chip.position.Y, abs=0.01)
    # The gaps between the boards come from photos.
    assert center.position.Z == pytest.approx(chip.position.Z, abs=1)
    assert part.high_fidelity.bounding_box().max.Z > module.z[1]


def test_main_battery_matches_the_urdf() -> None:
    """Compare the size and the place of the main battery with its box in the URDF."""
    body = ET.parse(URDF_DIR / 'body.urdf.xacro').getroot()
    values = {
        element.get('name'): float(element.get('value'))
        for element in body.iter(f'{XACRO}property')
        if element.get('name') in {'body_height', 'battery_x', 'battery_y', 'battery_z'}
    }
    size = [1000 * values[f'battery_{axis}'] for axis in 'xyz']
    joint = body.find('.//joint[@name="base_center_to_battery"]')
    center = Location((0, 0, 1000 * values['body_height'] / 2))
    center *= urdf_location(joint.find('origin'), {})

    part, place = robot.place_electronics()['Main-battery']
    box = part.high_fidelity.moved(place).bounding_box()
    assert tuple(box.size) == pytest.approx(size, abs=TOLERANCE)
    assert tuple(box.center()) == pytest.approx(tuple(center.position), abs=TOLERANCE)


def read_stl(path: Path) -> list[tuple[float, float, float]]:
    """Return the corners of all triangles of a binary STL file."""
    data = path.read_bytes()
    return [
        struct.unpack_from('<3f', data, offset + 12 * corner)
        for offset in range(84 + 12, len(data), 50)
        for corner in range(3)
    ]


def test_meshes_fit_the_urdf_frames(tmp_path: Path) -> None:
    """Export the meshes, and find each in metres and in the frame of its CAD part."""
    robot.export_meshes(tmp_path)
    body = robot.place_body()
    leg = robot.build_leg_parts()
    # The frames of the leg parts are those of their meshes, as the leg test shows. The
    # body mesh starts at the lower face of the bottom plate.
    expected = {
        'servo': [leg['coxa_servo']],
        'F1': [leg['femur_link_f1']],
        'F2': [leg['coxa_f2_link_1']],
        'F3': [leg['femur_link_f3']],
        'Tibia': [leg['tibia_leg'], leg['tibia_leg_second']],
        'body': [
            body[name][0]
            for name in ('Bottom-plate', 'Top-plate', 'Head', 'Horn-left', 'Horn-right')
        ],
    }
    files = {f'{name}{suffix}.stl' for name in expected for suffix in ('', '-collision')}
    assert {path.name for path in tmp_path.iterdir()} == files
    for name, parts in expected.items():
        low = [min(values) for values in zip(*(part.bbox_min for part in parts), strict=True)]
        high = [max(values) for values in zip(*(part.bbox_max for part in parts), strict=True)]
        for suffix, version in (('', 'low_fidelity'), ('-collision', 'collision')):
            corners = read_stl(tmp_path / f'{name}{suffix}.stl')
            # All versions share one box, so the triangles tell which one this is.
            count = sum(part_io.triangle_count(getattr(part, version)) for part in parts)
            assert len(corners) == 3 * count, name + suffix
            axes = list(zip(*corners, strict=True))
            size = [*map(min, axes), *map(max, axes)]
            assert size == pytest.approx(
                [part_io.MM_TO_M * value for value in (*low, *high)],
                abs=part_io.MM_TO_M * part_io.MESH_TOLERANCE,
            )


def test_body_mesh_starts_at_the_lower_face() -> None:
    """Find the frame of the body meshes at the bottom of the body link, not turned."""
    root = ET.parse(URDF_DIR / 'body.urdf.xacro').getroot()
    height = float(root.find(f'{XACRO}property[@name="body_height"]').get('value'))
    link = root.find('link[@name="$(arg robot_name)/base_center_link"]')
    for name in ('visual', 'collision'):
        origin = link.find(f'{name}/origin')
        # The sign is outside of the expression: -${body_height/2}
        x, y, z = origin.get('xyz').split()
        assert (x, y, z[0]) == ('0', '0', '-'), name
        assert evaluate(z[1:], {'body_height': height}) == [height / 2], name
        assert evaluate(origin.get('rpy'), {}) == [0, 0, 0], name


@pytest.mark.parametrize(
    ('name', 'links', 'parts'),
    [
        ('f1', ('femur_link_f1',), ('femur_link_f1',)),
        ('f2', ('coxa_f2_link_1', 'coxa_f2_link_2'), ('coxa_f2_link_1',)),
        ('f3', ('femur_link_f3',), ('femur_link_f3',)),
        ('tibia', ('tibia_leg',), ('tibia_leg', 'tibia_leg_second')),
    ],
)
def test_leg_masses_match_the_urdf(
    name: str, links: tuple[str, ...], parts: tuple[str, ...]
) -> None:
    """Compare the mass, the center of mass and the inertia of the printed leg parts."""
    leg_parts = robot.build_leg_parts()
    shape = Compound([leg_parts[part].high_fidelity for part in parts])
    masses = ET.parse(URDF_DIR / 'mass_properties.xacro').getroot()

    # The mass is the volume in m^3 times the density of PLA in kg/m^3.
    mass = evaluate(masses.find(f'{XACRO}property[@name="{name}_mass"]').get('value'), {})[0]
    assert mass == pytest.approx(1240e-9 * shape.volume, rel=1e-3)

    macro = masses.find(f'{XACRO}macro[@name="{name}_inertial"]/{XACRO}mesh_inertial')
    per_mass = 1e-6 / shape.volume  # to m^2
    for i, j in ((0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2)):
        unit = float(macro.get(f'unit_i{"xyz"[i]}{"xyz"[j]}', 0))
        assert unit == pytest.approx(per_mass * shape.matrix_of_inertia[i][j], abs=1e-6)

    center = Location(shape.center(CenterOf.MASS))
    leg = ET.parse(URDF_DIR / 'leg.urdf.xacro').getroot().find(f'{XACRO}macro')
    for link in links:
        element = leg.find(f'link[@name="${{robot_name}}/${{prefix}}_{link}"]')
        mesh = urdf_location(element.find('visual/origin'), {})
        inertial = element.find(f'{XACRO}{name}_inertial')
        assert inertial.get('rpy') == element.find('visual/origin').get('rpy')
        expected = (mesh * center).position
        actual = Vector(*(1000 * value for value in evaluate(inertial.get('xyz'), {})))
        assert (actual - expected).length < 0.05, link


def test_committed_meshes_are_up_to_date(tmp_path: Path) -> None:
    """Compare the meshes that the robot model loads with a new export."""
    robot.export_meshes(tmp_path)
    names = {path.name for path in tmp_path.iterdir()}
    assert {path.name for path in MESH_DIR.glob('*.stl')} == names
    for name in names:
        corners, committed = read_stl(tmp_path / name), read_stl(MESH_DIR / name)
        assert len(committed) == len(corners), name
        for actual, expected in (
            (map(f, zip(*committed, strict=True)), map(f, zip(*corners, strict=True)))
            for f in (min, max, sum)
        ):
            assert [*actual] == pytest.approx([*expected], abs=1e-4), name
