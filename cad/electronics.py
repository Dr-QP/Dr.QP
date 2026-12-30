"""
Electronics and batteries: bought parts, as simple shapes to assemble the robot with.

They show how much room the parts take and where they are mounted. Each is a board or a
battery with a block for every large component. Small components, cables, and the USB
stick are left out.

The boards of the Raspberry Pi stack share a frame: the origin is at the center of the
four mounting holes, on the lower face of the board. X points to the end of the
Raspberry Pi with the SD card, which is the front of the robot, and Z up. The pin header
is at negative Y. The other parts have the origin where they are mounted, with Z away
from it.

Where the dimensions come from:

- UPS board, a Geekworm X1203: outline and connectors from the drawing of the maker
  (https://wiki.geekworm.com/X1203), thickness and heights from the Fusion design.
- Raspberry Pi 5: the Fusion design.
- Active cooler: the product brief
  (https://datasheets.raspberrypi.com/cooling/raspberry-pi-active-cooler-product-brief.pdf).
  Its place on the board is estimated from photos.
- M.2 HAT+, with an AI accelerator of the size 2242: the product brief
  (https://datasheets.raspberrypi.com/m2-hat-plus/raspberry-pi-m2-hat-plus-product-brief.pdf).
- Serial HAT, a Waveshare Serial Expansion HAT: size from the maker
  (https://www.waveshare.com/wiki/Serial_Expansion_HAT), connectors from photos.
- IMU HAT, a prototyping board with a GY-BNO055: shape of a standard HAT
  (https://github.com/raspberrypi/hats/blob/master/hat-board-mechanical.pdf). The IMU is
  centered where the robot model has it, and its size is estimated from photos.
- Heights in the stack: the spacers of the M.2 HAT+ are 16 mm. The gaps above it are
  measured in photos against those, and rounded to the usual sizes of 12 mm and 11 mm.
- Batteries of the UPS: the Fusion design.
- Main battery, a Turnigy Heavy Duty 2200 mAh 3S 60C: measured on the robot. The label is on
  top. The seller lists other sizes
  (https://hobbyking.com/turnigy-heavy-duty-2200mah-3s-60c-lipo-pack-w-xt60-1.html).
- Camera: the Camera Module 2 of the Fusion design.
- Motors Board: a universal prototyping board, with the size of the Arduino Uno that the
  Fusion design has in its place. Its parts are left out.

The low-fidelity models have square corners, no notches in the boards, and one block for
the pins. The collision models are one box for each part.
"""

from collections.abc import Callable
from dataclasses import dataclass
from functools import partial

from build123d import (
    Axis,
    BuildPart,
    BuildSketch,
    Circle,
    Cylinder,
    extrude,
    GridLocations,
    Location,
    Locations,
    Mode,
    Part,
    Plane,
    Rectangle,
    RectangleRounded,
)
import head
import inner_plates
from part_io import add_box, CadPart, export

Point = tuple[float, float]
Range = tuple[float, float]


@dataclass(frozen=True)
class Block:
    """A box, as its range on each axis."""

    x: Range
    y: Range
    z: Range


@dataclass(frozen=True)
class Board:
    """A circuit board with its components, on the XY plane."""

    x: Range
    y: Range
    thickness: float
    corner_radius: float = 0
    holes: tuple[Point, ...] = ()
    hole_diameter: float = 0
    notches: tuple[tuple[Range, Range], ...] = ()
    blocks: tuple[Block, ...] = ()
    spacers: tuple[Point, ...] = ()  # on top of the board, at some of the holes
    spacer_length: float = 0


# Raspberry Pi stack
HOLE_PITCH = (58.0, 49.0)
EDGE_TO_HOLE = 3.5
FRONT = HOLE_PITCH[0] / 2 + EDGE_TO_HOLE  # the edge with the SD card
SIDE = HOLE_PITCH[1] / 2 + EDGE_TO_HOLE  # the edge along the pin header, at -SIDE
HAT_LENGTH = 65.0
PCB_THICKNESS = 1.6
PCB_CORNER_RADIUS = 3.0
PCB_HOLE_DIAMETER = 2.7
STACK_HOLES = tuple(
    (x * HOLE_PITCH[0] / 2, y * HOLE_PITCH[1] / 2) for x in (-1, 1) for y in (-1, 1)
)
HEADER_HOLES = tuple(hole for hole in STACK_HOLES if hole[1] < 0)
SPACER_DIAMETER = 5.0

HEADER_PITCH = 2.54
HEADER_PINS = (20, 2)  # along X and Y
HEADER_CENTER_Y = -HOLE_PITCH[1] / 2
HEADER_HALF_SIZE = tuple(count * HEADER_PITCH / 2 for count in HEADER_PINS)
HEADER_X = (-HEADER_HALF_SIZE[0], HEADER_HALF_SIZE[0])
HEADER_Y = (HEADER_CENTER_Y - HEADER_HALF_SIZE[1], HEADER_CENTER_Y + HEADER_HALF_SIZE[1])
HEADER_BASE = 2.5  # plastic at the foot of the pins

# Space between the boards
UPS_TO_PI = 5.0
PI_TO_M2 = 16.0
M2_TO_SERIAL = 12.0
SERIAL_TO_IMU = 11.0


def _header(top: float) -> Block:
    """Return the foot of a pin header on a board."""
    return Block(HEADER_X, HEADER_Y, (top, top + HEADER_BASE))


def _socket(length: float) -> Block:
    """Return a socket under a board, down to what is below it."""
    return Block(HEADER_X, HEADER_Y, (-length, 0))


def _ups(x: Range, y: Range, height: float, bottom: float = 0) -> Block:
    """Return a component of the UPS board, placed as in the drawing of the maker."""
    z = (UPS_THICKNESS + bottom, UPS_THICKNESS + height)
    return Block((FRONT - y[1], FRONT - y[0]), (x[0] + UPS_SIDE, x[1] + UPS_SIDE), z)


# The Raspberry Pi covers the UPS board from here on, next to the connectors.
UPS_PI_EDGE = 12.05
UPS_SIDE = -SIDE - UPS_PI_EDGE
UPS_SIZE = (85.0, 68.05)
UPS_THICKNESS = 2.0
UPS_SOCKETS_Y = (13.5, 27.5, 37.5, 51.5, 61.5)  # the switch, two 5 V outputs, two batteries
UPS_BOARD = Board(
    x=(FRONT - UPS_SIZE[0], FRONT),
    y=(UPS_SIDE, UPS_SIDE + UPS_SIZE[1]),
    thickness=UPS_THICKNESS,
    corner_radius=PCB_CORNER_RADIUS,
    holes=STACK_HOLES,
    hole_diameter=PCB_HOLE_DIAMETER,
    blocks=(
        *(_ups((2.3, 9.8), (y - 3.075, y + 3.075), 7.0) for y in UPS_SOCKETS_Y),
        _ups((1.55, 10.55), (71.7, 86.0), 11.0),  # power jack
        _ups((2.9, 10.2), (0.3, 6.8), 7.0),  # push button
        _ups((4.8, 8.3), (-4.7, 0.3), 5.0, bottom=1.5),
        _ups((62.7, 69.55), (47.33, 56.27), 3.2),  # USB-C
    ),
    spacers=STACK_HOLES,
    spacer_length=UPS_TO_PI,
)

PI_LENGTH = 85.0
COOLER_HEIGHT = 13.0


def _pi(x: Range, y: Range, height: float) -> Block:
    """Return a component of the Raspberry Pi, placed as in the Fusion design."""
    x_offset = FRONT - PI_LENGTH
    return Block(
        (y[0] + x_offset, y[1] + x_offset),
        (SIDE - x[1], SIDE - x[0]),
        (PCB_THICKNESS, PCB_THICKNESS + height),
    )


PI_BOARD = Board(
    x=(FRONT - PI_LENGTH, FRONT),
    y=(-SIDE, SIDE),
    thickness=PCB_THICKNESS,
    corner_radius=PCB_CORNER_RADIUS,
    holes=STACK_HOLES,
    hole_diameter=PCB_HOLE_DIAMETER,
    blocks=(
        _header(PCB_THICKNESS),
        _pi((40.12, 53.88), (-2.46, 14.61), 15.5),  # USB 2
        _pi((22.22, 35.98), (-2.66, 14.41), 15.5),  # USB 3
        _pi((2.2, 18.2), (-3.0, 19.84), 13.55),  # Ethernet
        _pi((-2.0, 5.7), (42.55, 49.05), 2.9),  # HDMI
        _pi((-2.0, 5.7), (56.05, 62.55), 2.9),
        _pi((-1.48, 6.02), (69.3, 78.3), 3.2),  # USB-C
        _pi((0.66, 16.16), (28.82, 31.82), 4.1),  # camera and display
        _pi((0.66, 16.16), (35.02, 38.02), 4.1),
        _pi((24.69, 35.19), (80.72, 83.72), 4.1),  # PCIe
        _pi((9.4, 49.4), (56.0, 76.5), COOLER_HEIGHT),  # fins of the cooler, and its fan
        _pi((19.4, 49.4), (19.5, 56.0), COOLER_HEIGHT),
    ),
    spacers=STACK_HOLES,
    spacer_length=PI_TO_M2,
)


def _hat(x: Range, y: Range, height: float, bottom: float = 0) -> Block:
    """Return a component of a HAT, from the front edge and the edge at the header."""
    z = (PCB_THICKNESS + bottom, PCB_THICKNESS + height)
    return Block((FRONT - x[1], FRONT - x[0]), (y[0] - SIDE, y[1] - SIDE), z)


def _hat_notch(x: Range, y: Range) -> tuple[Range, Range]:
    """Return a notch in a HAT, from the same edges."""
    return (FRONT - x[1], FRONT - x[0]), (y[0] - SIDE, y[1] - SIDE)


M2_WIDTH = 56.5
M2_BOARD = Board(
    x=(FRONT - HAT_LENGTH, FRONT),
    y=(-SIDE, M2_WIDTH - SIDE),
    thickness=PCB_THICKNESS,
    corner_radius=PCB_CORNER_RADIUS,
    holes=STACK_HOLES,
    hole_diameter=PCB_HOLE_DIAMETER,
    notches=(
        _hat_notch((0, 5.0), (17.5, 35.5)),
        _hat_notch((47.5, 57.5), (M2_WIDTH - 16.5, M2_WIDTH)),
    ),
    blocks=(
        _socket(PI_TO_M2 - HEADER_BASE),
        _hat((5.9, 10.4), (17.6, 34.2), 2.0),  # PCIe cable
        _hat((14.5, 20.0), (17.0, 39.0), 4.2),  # M.2 socket
        _hat((20.0, 61.0), (17.0, 39.0), 3.8),  # AI accelerator, 2242
    ),
    spacers=HEADER_HOLES,
    spacer_length=M2_TO_SERIAL,
)

SERIAL_WIDTH = 30.0
SERIAL_HOLE_PITCH = 23.0
SERIAL_BOARD = Board(
    x=(FRONT - HAT_LENGTH, FRONT),
    y=(-SIDE, SERIAL_WIDTH - SIDE),
    thickness=PCB_THICKNESS,
    corner_radius=PCB_CORNER_RADIUS,
    holes=tuple((x, y + offset) for x, y in HEADER_HOLES for offset in (0, SERIAL_HOLE_PITCH)),
    hole_diameter=PCB_HOLE_DIAMETER,
    blocks=(
        _socket(M2_TO_SERIAL),
        _header(PCB_THICKNESS),
        *(_hat((x, x + 15.0), (22.4, SERIAL_WIDTH), 6.0) for x in (17.0, 37.0)),
    ),
)

IMU_HAT_WIDTH = 56.0
IMU_CENTER = (15.935, -0.142)  # over the Raspberry Pi, as in the robot model
IMU_SIZE = (20.0, 12.0)
IMU_PINS_TOP = 11.0  # above the board
PIN_WIDTH = 0.64


def _imu(y: Range, z: Range) -> Block:
    """Return a part of the IMU, along Y from its edge at the header."""
    edge = IMU_CENTER[1] - IMU_SIZE[1] / 2
    half = IMU_SIZE[0] / 2
    return Block(
        (IMU_CENTER[0] - half, IMU_CENTER[0] + half),
        (edge + y[0], edge + y[1]),
        (PCB_THICKNESS + z[0], PCB_THICKNESS + z[1]),
    )


IMU_BOARD = Board(
    x=(FRONT - HAT_LENGTH, FRONT),
    y=(-SIDE, IMU_HAT_WIDTH - SIDE),
    thickness=PCB_THICKNESS,
    corner_radius=PCB_CORNER_RADIUS,
    holes=STACK_HOLES,
    hole_diameter=PCB_HOLE_DIAMETER,
    notches=(_hat_notch((0, 5.0), (19.5, 36.5)),),
    blocks=(
        _socket(SERIAL_TO_IMU - HEADER_BASE),
        _imu((0, HEADER_PITCH), (0, HEADER_BASE)),
        _imu((0, IMU_SIZE[1]), (HEADER_BASE, HEADER_BASE + PCB_THICKNESS)),
    ),
)

# Motors Board. It lies on the pegs of the inner plate, with its long side along X.
MOTORS_SIZE = (68.6, 53.3)
MOTORS_BOARD = Board(
    x=(-MOTORS_SIZE[0] / 2, MOTORS_SIZE[0] / 2),
    y=(-MOTORS_SIZE[1] / 2, MOTORS_SIZE[1] / 2),
    thickness=PCB_THICKNESS,
    holes=tuple(
        (x - inner_plates.BOARD_CENTER[0], y - inner_plates.BOARD_CENTER[1])
        for x, y in inner_plates.BOARD_HOLES
    ),
    hole_diameter=3.2,
)

# Camera, seen from its front: Y is up, and Z out of the head, from its outer face
CAMERA_SIZE = (25.0, 24.0)
CAMERA_TOP = 14.48  # above the lens
CAMERA_THICKNESS = 1.0
CAMERA_CORNER_RADIUS = 2.0
# Rests on the posts of the head, behind its front wall
CAMERA_FACE_Z = -(head.FRONT_X - head.CAVITY_FRONT_X + head.POST_LENGTH)
CAMERA_HOLES = tuple((x, z - head.CENTER_Z) for x, z in head.CAMERA_HOLES)  # on its posts
CAMERA_HOLE_DIAMETER = 2.1
CAMERA_BACK_Z = CAMERA_FACE_Z - CAMERA_THICKNESS
CAMERA_SOCKET = Block(
    (-10.95, 10.95),
    (CAMERA_TOP - CAMERA_SIZE[1], CAMERA_TOP - 18.5),
    (CAMERA_BACK_Z - 2.4, CAMERA_BACK_Z),
)
SENSOR_HALF_WIDTH = 4.0
SENSOR_TOP_Z = -1.5
LENS_DIAMETERS = ((7.2, 0.0), (4.8, 0.7))  # and the height where each ends

# Batteries, as length along X, width along Y, and height
UPS_BATTERY_SIZE = (90.0, 60.0, 9.0)
UPS_BATTERY_RADIUS = 4.0
MAIN_BATTERY_SIZE = (34.0, 107.0, 29.0)
MAIN_BATTERY_RADIUS = 3.0


def _facing(up: int, z: float = 0) -> Location:
    """Return a connector over the origin, with Z up (1) or down (-1)."""
    return Location(Plane(origin=(0, 0, z), x_dir=(1, 0, 0), z_dir=(0, 0, up)))


# Where other parts attach
UPS_CONNECTORS = {
    'battery_holder': _facing(-1),
    'raspberry_pi': _facing(1, UPS_THICKNESS + UPS_TO_PI),
}
PI_CONNECTORS = {
    'ups_board': _facing(-1),
    'm2_hat': _facing(1, PCB_THICKNESS + PI_TO_M2),
}
M2_CONNECTORS = {
    'raspberry_pi': _facing(-1),
    'serial_hat': _facing(1, PCB_THICKNESS + M2_TO_SERIAL),
}
SERIAL_CONNECTORS = {
    'm2_hat': _facing(-1),
    'imu_hat': _facing(1, PCB_THICKNESS + SERIAL_TO_IMU),
}
IMU_CONNECTORS = {'serial_hat': _facing(-1)}
MOTORS_CONNECTORS = {'inner_plate': _facing(-1)}
CAMERA_CONNECTORS = {'head': _facing(-1)}
UPS_BATTERY_CONNECTORS = {'battery_holder': _facing(-1)}
MAIN_BATTERY_CONNECTORS = {'standoff': _facing(-1)}

# Expected volumes in mm^3, of the high- and the low-fidelity version
VOLUMES = {
    'UPS-board': (15_404.9, 15_420.3),
    'Raspberry-Pi-5': (47_247.2, 47_259.5),
    'M2-HAT': (13_321.9, 13_742.2),
    'Serial-HAT': (8_180.9, 8_193.3),
    'IMU-HAT': (8_523.8, 10_202.4),
    'Motors-board': (5_798.7, 5_798.7),
    'Camera': (1_156.7, 1_160.2),
    'UPS-battery': (47_363.9, 48_600.0),
    'Main-battery': (104_675.4, 105_502.0),
}

# Expected bounding boxes in mm, as the lowest and the highest corner
BOUNDS = {
    'UPS-board': ((-53.5, -40.05, 0), (37.2, 29.5, 13)),
    'Raspberry-Pi-5': ((-55.5, -28, 0), (32.5, 30, 17.6)),
    'M2-HAT': ((-32.5, -28, -13.5), (32.5, 28.5, 13.6)),
    'Serial-HAT': ((-32.5, -28, -12), (32.5, 2, 7.6)),
    'IMU-HAT': ((-32.5, -28, -8.5), (32.5, 28, 12.6)),
    'Motors-board': ((-34.3, -26.65, 0), (34.3, 26.65, 1.6)),
    'Camera': ((-12.5, -9.52, -8.2), (12.5, 14.48, 0.7)),
    'UPS-battery': ((-45, -30, 0), (45, 30, 9)),
    'Main-battery': ((-17, -53.5, 0), (17, 53.5, 29)),
}


def _middle(span: Range) -> float:
    return sum(span) / 2


def _add_plate(x: Range, y: Range, z: Range, radius: float) -> None:
    """Add a plate with rounded corners, or square ones for a radius of zero."""
    size = (x[1] - x[0], y[1] - y[0])
    with BuildSketch(Plane.XY.offset(z[0])) as sketch:
        with Locations((_middle(x), _middle(y))):
            if radius:
                RectangleRounded(*size, radius)
            else:
                Rectangle(*size)
    extrude(sketch.sketch, amount=z[1] - z[0])


def _cut_holes(centers: tuple[Point, ...], diameter: float, z: Range) -> None:
    with Locations(*((x, y, _middle(z)) for x, y in centers)):
        Cylinder(diameter / 2, z[1] - z[0], mode=Mode.SUBTRACT)


def build_board_part(board: Board, *, high_fidelity: bool, pins_top: float = 0) -> Part:
    """Build a board with its components, and with pins up to a height above it."""
    top = board.thickness
    with BuildPart() as part:
        _add_plate(board.x, board.y, (0, top), board.corner_radius if high_fidelity else 0)
        if high_fidelity:
            for x, y in board.notches:
                add_box(x, y, (0, top), Mode.SUBTRACT)
        for block in board.blocks:
            add_box(block.x, block.y, block.z)
        if board.spacers:
            with Locations(*((x, y, top + board.spacer_length / 2) for x, y in board.spacers)):
                Cylinder(SPACER_DIAMETER / 2, board.spacer_length)
        if pins_top:
            half = PIN_WIDTH / 2
            if high_fidelity:
                with BuildSketch(Plane.XY.offset(top)) as pins:
                    with Locations((0, HEADER_CENTER_Y)):
                        with GridLocations(HEADER_PITCH, HEADER_PITCH, *HEADER_PINS):
                            Rectangle(PIN_WIDTH, PIN_WIDTH)
                extrude(pins.sketch, amount=pins_top)
            else:
                # Around the outer pins
                x, y = (size - HEADER_PITCH / 2 + half for size in HEADER_HALF_SIZE)
                outer_y = (HEADER_CENTER_Y - y, HEADER_CENTER_Y + y)
                add_box((-x, x), outer_y, (top, top + pins_top))
        if board.holes:
            _cut_holes(board.holes, board.hole_diameter, (0, top + board.spacer_length))
    return part.part


def build_camera_part(*, high_fidelity: bool) -> Part:
    """Build the camera."""
    half = CAMERA_SIZE[0] / 2
    y = (CAMERA_TOP - CAMERA_SIZE[1], CAMERA_TOP)
    z = (CAMERA_BACK_Z, CAMERA_FACE_Z)
    sensor = (-SENSOR_HALF_WIDTH, SENSOR_HALF_WIDTH)
    with BuildPart() as part:
        _add_plate((-half, half), y, z, CAMERA_CORNER_RADIUS if high_fidelity else 0)
        _cut_holes(CAMERA_HOLES, CAMERA_HOLE_DIAMETER, z)
        add_box(CAMERA_SOCKET.x, CAMERA_SOCKET.y, CAMERA_SOCKET.z)
        add_box(sensor, sensor, (CAMERA_FACE_Z, SENSOR_TOP_Z))
        for diameter, end in LENS_DIAMETERS:
            with BuildSketch(Plane.XY.offset(SENSOR_TOP_Z)) as lens:
                Circle(diameter / 2)
            extrude(lens.sketch, amount=end - SENSOR_TOP_Z)
    return part.part


def build_battery_part(
    size: tuple[float, float, float], radius: float, along: Axis, *, high_fidelity: bool
) -> Part:
    """Build a battery, with rounded edges along its length."""
    length, width, height = size
    if not high_fidelity:
        radius = 0
    with BuildPart() as part:
        if radius:
            lengthwise = along == Axis.X
            plane = Plane.YZ if lengthwise else Plane.XZ
            across, amount = (width, length) if lengthwise else (length, width)
            with BuildSketch(plane) as section:
                with Locations((0, height / 2)):
                    RectangleRounded(across, height, radius)
            extrude(section.sketch, amount=amount / 2, both=True)
        else:
            _add_plate((-length / 2, length / 2), (-width / 2, width / 2), (0, height), 0)
    return part.part


def _cad_part(name: str, build: Callable[..., Part], connectors: dict[str, Location]) -> CadPart:
    """Return all versions of a part, with a box around it for contact."""
    low, high = BOUNDS[name]
    with BuildPart() as collision:
        add_box(*zip(low, high, strict=True))
    return CadPart(
        name=name,
        high_fidelity=build(high_fidelity=True),
        low_fidelity=build(high_fidelity=False),
        collision=collision.part,
        high_fidelity_volume=VOLUMES[name][0],
        low_fidelity_volume=VOLUMES[name][1],
        bbox_min=low,
        bbox_max=high,
        connectors=connectors,
    )


def build_ups_board() -> CadPart:
    """Return all versions of the UPS board, with the spacers under the Raspberry Pi."""
    return _cad_part('UPS-board', partial(build_board_part, UPS_BOARD), UPS_CONNECTORS)


def build_raspberry_pi() -> CadPart:
    """Return all versions of the Raspberry Pi 5, with its cooler and the spacers on it."""
    return _cad_part('Raspberry-Pi-5', partial(build_board_part, PI_BOARD), PI_CONNECTORS)


def build_m2_hat() -> CadPart:
    """Return all versions of the M.2 HAT+, with its AI accelerator and the spacers on it."""
    return _cad_part('M2-HAT', partial(build_board_part, M2_BOARD), M2_CONNECTORS)


def build_serial_hat() -> CadPart:
    """Return all versions of the serial HAT."""
    return _cad_part('Serial-HAT', partial(build_board_part, SERIAL_BOARD), SERIAL_CONNECTORS)


def build_imu_hat() -> CadPart:
    """Return all versions of the prototyping HAT with the IMU."""
    build = partial(build_board_part, IMU_BOARD, pins_top=IMU_PINS_TOP)
    return _cad_part('IMU-HAT', build, IMU_CONNECTORS)


def build_motors_board() -> CadPart:
    """Return all versions of the Motors Board."""
    return _cad_part('Motors-board', partial(build_board_part, MOTORS_BOARD), MOTORS_CONNECTORS)


def build_camera() -> CadPart:
    """Return all versions of the camera."""
    return _cad_part('Camera', build_camera_part, CAMERA_CONNECTORS)


def build_ups_battery() -> CadPart:
    """Return all versions of a battery of the UPS. The robot has two."""
    build = partial(build_battery_part, UPS_BATTERY_SIZE, UPS_BATTERY_RADIUS, Axis.X)
    return _cad_part('UPS-battery', build, UPS_BATTERY_CONNECTORS)


def build_main_battery() -> CadPart:
    """Return all versions of the main battery."""
    build = partial(build_battery_part, MAIN_BATTERY_SIZE, MAIN_BATTERY_RADIUS, Axis.Y)
    return _cad_part('Main-battery', build, MAIN_BATTERY_CONNECTORS)


BUILDERS = (
    build_ups_board,
    build_raspberry_pi,
    build_m2_hat,
    build_serial_hat,
    build_imu_hat,
    build_motors_board,
    build_camera,
    build_ups_battery,
    build_main_battery,
)

if __name__ == '__main__':
    for build in BUILDERS:
        export(build())
