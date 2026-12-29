"""Check and export CAD parts together with their collision models."""

from collections.abc import Iterable
from dataclasses import dataclass
import json
from pathlib import Path
import struct

from build123d import (
    Align,
    Box,
    export_step,
    Location,
    Locations,
    Mode,
    Part,
    Plane,
)

BUILD_DIR = Path(__file__).resolve().parent / 'build'

# ROS meshes are in metres, the CAD source is in millimetres.
MM_TO_M = 0.001
# Largest distance between the visual mesh and the exact surface, in mm.
MESH_TOLERANCE = 0.05
MESH_ANGULAR_TOLERANCE = 0.3

BBOX_TOLERANCE = 0.01  # mm
VOLUME_TOLERANCE = 1.0  # mm^3, well below the smallest screw hole
# Volume of the part that may stick out of its collision model, in mm^3.
UNCOVERED_TOLERANCE = 0.01
MAX_COLLISION_TRIANGLES = 150
CONNECTOR_DECIMALS = 9  # hides the rounding noise of the kernel
FACE_TO_FACE = Location((0, 0, 0), (180, 0, 0))  # half a turn around X


@dataclass(frozen=True)
class CadPart:
    """
    A part, its collision model, and the measurements both must keep.

    The connectors are the named frames where other parts attach.
    """

    name: str
    part: Part
    collision: Part
    volume: float
    bbox_min: tuple[float, float, float]
    bbox_max: tuple[float, float, float]
    connectors: dict[str, Location]


def add_box(
    x: tuple[float, float],
    y: tuple[float, float],
    z: tuple[float, float],
    mode: Mode = Mode.ADD,
) -> None:
    """Add a box, given as (min, max) on each axis, to the active builder."""
    with Locations((x[0], y[0], z[0])):
        Box(
            x[1] - x[0],
            y[1] - y[0],
            z[1] - z[0],
            align=(Align.MIN, Align.MIN, Align.MIN),
            mode=mode,
        )


def join(parent: Location, child: Location) -> Location:
    """
    Return where a part sits when its connector meets one of another part.

    Joined connectors face each other: their origins and X axes coincide, and
    their Z axes are opposite. The result is in the frame of the part that owns
    the parent connector.
    """
    return parent * FACE_TO_FACE * child.inverse()


def triangle_count(part: Part) -> int:
    """Return the number of triangles in the exported mesh of a part."""
    return len(part.tessellate(MESH_TOLERANCE, MESH_ANGULAR_TOLERANCE)[1])


def write_ros_mesh(part: Part, path: Path) -> None:
    """
    Write a binary STL file in metres.

    The mesh is scaled, not the part: a scaled part has free-form curves in
    place of its circles, which take several times more triangles.
    """
    vertices, triangles = part.tessellate(MESH_TOLERANCE, MESH_ANGULAR_TOLERANCE)
    points = [tuple(MM_TO_M * value for value in vertex) for vertex in vertices]
    with path.open('wb') as file:
        file.write(struct.pack('<80xI', len(triangles)))
        for corners in triangles:
            a, b, c = (vertices[corner] for corner in corners)
            normal = (b - a).cross(c - a).normalized()
            values = [*normal, *(value for corner in corners for value in points[corner])]
            file.write(struct.pack('<12fH', *values, 0))


def write_connectors(connectors: dict[str, Location], path: Path) -> None:
    """Write the connectors, in mm, for the Onshape feature that reads them."""

    def rounded(vector: Iterable[float]) -> list[float]:
        # Adding zero turns -0.0 into 0.0.
        return [round(value, CONNECTOR_DECIMALS) + 0.0 for value in vector]

    frames = {name: Plane(location) for name, location in connectors.items()}
    data = {
        name: {
            'origin': rounded(frame.origin),
            'x_axis': rounded(frame.x_dir),
            'z_axis': rounded(frame.z_dir),
        }
        for name, frame in frames.items()
    }
    path.write_text(json.dumps(data, indent=2) + '\n')


def uncovered_volume(part: Part, collision: Part) -> float:
    """Return the volume of the part that its collision model leaves out."""
    rest = part - collision
    return sum(solid.volume for solid in rest.solids())


def _check_bbox(label: str, shape: Part, expected: CadPart) -> None:
    box = shape.bounding_box()
    actual = (*box.min, *box.max)
    wanted = (*expected.bbox_min, *expected.bbox_max)
    if any(abs(a - w) > BBOX_TOLERANCE for a, w in zip(actual, wanted, strict=True)):
        raise ValueError(f'{label}: bounding box {actual}, expected {wanted}')


def check(cad_part: CadPart) -> None:
    """Raise ValueError when a part or its collision model is not as specified."""
    name, part, collision = cad_part.name, cad_part.part, cad_part.collision
    for label, shape in ((name, part), (f'{name}-collision', collision)):
        if not shape.is_valid or not shape.is_manifold:
            raise ValueError(f'{label}: not a valid closed solid')
        if len(shape.solids()) != 1:
            raise ValueError(f'{label}: {len(shape.solids())} solids, expected 1')
        _check_bbox(label, shape, cad_part)
    if abs(part.volume - cad_part.volume) > VOLUME_TOLERANCE:
        raise ValueError(f'{name}: volume {part.volume:.1f}, expected {cad_part.volume}')
    uncovered = uncovered_volume(part, collision)
    if uncovered > UNCOVERED_TOLERANCE:
        raise ValueError(f'{name}: {uncovered:.2f} mm^3 outside the collision model')
    triangles = triangle_count(collision)
    if triangles > MAX_COLLISION_TRIANGLES:
        raise ValueError(f'{name}-collision: {triangles} triangles')


def export(cad_part: CadPart, directory: Path = BUILD_DIR) -> None:
    """Check a part, then write its STEP file, connectors, and two STL meshes."""
    check(cad_part)
    directory.mkdir(parents=True, exist_ok=True)
    name = cad_part.name
    export_step(cad_part.part, directory / f'{name}.step')
    write_connectors(cad_part.connectors, directory / f'{name}-connectors.json')
    for label, shape in ((name, cad_part.part), (f'{name}-collision', cad_part.collision)):
        write_ros_mesh(shape, directory / f'{label}.stl')
        print(f'{label}: {shape.volume:.1f} mm^3, {triangle_count(shape)} triangles')
