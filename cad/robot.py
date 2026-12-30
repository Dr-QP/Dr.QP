"""
The assembled robot, and the meshes of the robot model.

Every part is placed through its connectors, as in Onshape. All locations are in the
frame of the body, described in body_plates.py. The joints and links have the names and
directions of the URDF.

Usage:
    python cad/robot.py [directory]    # default: cad/build/meshes
"""

from pathlib import Path
import sys

import a1_16
import body_plates
from build123d import Compound, Location, Part
import electronics
import f1
import f2
import f3
import head
import inner_plates
from part_io import BUILD_DIR, CadPart, join, write_ros_mesh
import pi5_deck
import tibia

LEGS = tuple(body_plates.LEGS)


def _turn(angle: float) -> Location:
    """Return a turn of a servo around its horn, in degrees."""
    return Location((0, 0, 0), (0, 0, angle))


def place_leg(
    leg: str, *, coxa: float = 0, femur: float = 0, tibia_angle: float = 0
) -> dict[str, Location]:
    """
    Return where the parts of a leg are, by the end of their link name.

    The angles of the joints are in degrees. `tibia_leg` is the place of the first half
    of the tibia, and `tibia_leg_second` that of the other half.
    """
    horn_to_f2 = join(a1_16.CONNECTORS['horn'], f2.CONNECTORS['horn_top'])
    f2_to_f2 = join(f2.CONNECTORS['plate_turned'], f2.CONNECTORS['plate'])
    f2_to_horn = join(f2.CONNECTORS['horn_bottom'], a1_16.CONNECTORS['horn'])
    servo_to_f3 = join(a1_16.CONNECTORS['rear_mount'], f3.CONNECTORS['servo'])
    f3_to_f1 = join(f3.CONNECTORS['plate'], f1.CONNECTORS['plate'])
    f1_to_horn = join(f1.CONNECTORS['horn'], a1_16.CONNECTORS['horn'])
    servo_to_tibia = join(a1_16.CONNECTORS['rear_mount'], tibia.CONNECTORS_FIRST['servo'])
    halves = join(tibia.CONNECTORS_FIRST['second_half'], tibia.CONNECTORS_SECOND['first_half'])

    links = {
        'coxa_servo': join(
            body_plates.BOTTOM_CONNECTORS[f'coxa_{leg}'], a1_16.CONNECTORS['rear_mount']
        )
    }
    links['coxa_f2_link_1'] = links['coxa_servo'] * _turn(coxa) * horn_to_f2
    links['coxa_f2_link_2'] = links['coxa_f2_link_1'] * f2_to_f2
    links['femur_servo'] = links['coxa_f2_link_2'] * f2_to_horn * _turn(femur)
    links['femur_link_f3'] = links['femur_servo'] * servo_to_f3
    links['femur_link_f1'] = links['femur_link_f3'] * f3_to_f1
    links['tibia_servo'] = links['femur_link_f1'] * f1_to_horn * _turn(tibia_angle)
    links['tibia_leg'] = links['tibia_servo'] * servo_to_tibia
    links['tibia_leg_second'] = links['tibia_leg'] * halves
    return links


def build_leg_parts() -> dict[str, CadPart]:
    """Return the parts of a leg, with the keys of place_leg()."""
    servo, bracket = a1_16.build(), f2.build()
    return {
        'coxa_servo': servo,
        'coxa_f2_link_1': bracket,
        'coxa_f2_link_2': bracket,
        'femur_servo': servo,
        'femur_link_f3': f3.build(),
        'femur_link_f1': f1.build(),
        'tibia_servo': servo,
        'tibia_leg': tibia.build_first(),
        'tibia_leg_second': tibia.build_second(),
    }


def place_body() -> dict[str, tuple[CadPart, Location]]:
    """Return the parts of the body and where they are, joined from the bottom plate up."""
    placed = {'Bottom-plate': (body_plates.build_bottom(), Location())}
    for base, connector, part, seat in (
        ('Bottom-plate', 'top_plate', body_plates.build_top(), 'bottom_plate'),
        ('Bottom-plate', 'head', head.build(), 'bottom_plate'),
        ('Head', 'horn_left', head.build_horn_left(), 'head'),
        ('Head', 'horn_right', head.build_horn_right(), 'head'),
        ('Bottom-plate', 'inner_plate_front', inner_plates.build_front(), 'bottom_plate'),
        ('Bottom-plate', 'inner_plate_back', inner_plates.build_back(), 'bottom_plate'),
        ('Top-plate', 'deck_standoff', pi5_deck.build_standoff(), 'top_plate'),
        ('Deck-standoff', 'deck', pi5_deck.build_deck(), 'standoff'),
        ('Pi5-deck', 'battery_holder', pi5_deck.build_holder_back(), 'deck'),
        ('Battery-holder-back', 'front_half', pi5_deck.build_holder_front(), 'back_half'),
    ):
        base_part, location = placed[base]
        placed[part.name] = (
            part,
            location * join(base_part.connectors[connector], part.connectors[seat]),
        )
    return placed


def place_electronics() -> dict[str, tuple[CadPart, Location]]:
    """Return the electronics and the batteries and where they are, joined to the body."""
    placed = place_body()
    body = set(placed)
    battery = electronics.build_ups_battery()
    for name, base, connector, part, seat in (
        ('UPS-battery-lower', 'Battery-holder-back', 'battery_lower', battery, 'battery_holder'),
        ('UPS-battery-upper', 'Battery-holder-back', 'battery_upper', battery, 'battery_holder'),
        (
            'UPS-board',
            'Battery-holder-back',
            'raspberry_pi',
            electronics.build_ups_board(),
            'battery_holder',
        ),
        (
            'Raspberry-Pi-5',
            'UPS-board',
            'raspberry_pi',
            electronics.build_raspberry_pi(),
            'ups_board',
        ),
        ('M2-HAT', 'Raspberry-Pi-5', 'm2_hat', electronics.build_m2_hat(), 'raspberry_pi'),
        ('Serial-HAT', 'M2-HAT', 'serial_hat', electronics.build_serial_hat(), 'm2_hat'),
        ('IMU-HAT', 'Serial-HAT', 'imu_hat', electronics.build_imu_hat(), 'serial_hat'),
        (
            'Main-battery',
            'Deck-standoff',
            'main_battery',
            electronics.build_main_battery(),
            'standoff',
        ),
        (
            'Motors-board',
            'Inner-plate-front',
            'motors_board',
            electronics.build_motors_board(),
            'inner_plate',
        ),
        ('Camera', 'Head', 'camera', electronics.build_camera(), 'head'),
    ):
        base_part, location = placed[base]
        placed[name] = (
            part,
            location * join(base_part.connectors[connector], part.connectors[seat]),
        )
    return {name: place for name, place in placed.items() if name not in body}


# Parts of the body in the robot model
BODY_MESH_PARTS = ('Bottom-plate', 'Top-plate', 'Head', 'Horn-left', 'Horn-right')


def build_meshes() -> dict[str, Part]:
    """
    Return the shapes of the robot model by file name, each in the frame of its link.

    The low-fidelity versions are for the eye, and the collision versions for contact.
    """
    first = tibia.build_first()
    halves = join(first.connectors['second_half'], tibia.CONNECTORS_SECOND['first_half'])
    body = place_body()
    links = {
        'servo': [(a1_16.build(), Location())],
        'F1': [(f1.build(), Location())],
        'F2': [(f2.build(), Location())],
        'F3': [(f3.build(), Location())],
        'Tibia': [(first, Location()), (tibia.build_second(), halves)],
        'body': [body[name] for name in BODY_MESH_PARTS],
    }
    meshes = {}
    for name, parts in links.items():
        meshes[name] = Compound([part.low_fidelity.moved(at) for part, at in parts])
        meshes[f'{name}-collision'] = Compound([part.collision.moved(at) for part, at in parts])
    return meshes


def export_meshes(directory: Path = BUILD_DIR / 'meshes') -> None:
    """Write the meshes of the robot model."""
    directory.mkdir(parents=True, exist_ok=True)
    for name, shape in build_meshes().items():
        write_ros_mesh(shape, directory / f'{name}.stl')


if __name__ == '__main__':
    export_meshes(*map(Path, sys.argv[1:]))
