"""
Tests that the meshes of the ACRAMbly objects ship in the resources of the distribution,
in metres, and that each concrete part and block class names its own.
"""

# %% Imports

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
from pathlib import Path

import pytest

from krrood.patterns.specificity_ranking import concrete_subclasses
from semantic_digital_twin.world_description.geometry import Mesh
from semantic_digital_twin_acrambly.exceptions import MeshFileOfAbstractPart
from semantic_digital_twin_acrambly.meshes import MeshFile
from semantic_digital_twin_acrambly.semantic_annotations import (
    AircraftPart,
    BottomWing,
    Chassis,
    CornerTetrisBlock,
    FrontWheel,
    LeftRearWheel,
    MotorGrill,
    Propeller,
    RearWing,
    RightRearWheel,
    StraightTetrisBlock,
    TetrisBlock,
    TopWing,
    UnderBody,
    UpperBody,
    Window,
)

# %% Expected meshes


class AircraftMeshFile(StrEnum):
    """
    The file of each aircraft part's surface mesh.
    """

    BOTTOM_WING = "BottomWing.stl"
    CHASSIS = "Chassis.stl"
    FRONT_WHEEL = "FrontWheel.stl"
    MOTOR_GRILL = "MotorGrill.stl"
    PROPELLER = "Propeller.stl"
    REAR_WHEEL_LEFT = "RearWheelLeft.stl"
    REAR_WHEEL_RIGHT = "RearWheelRight.stl"
    REAR_WING = "RearWing.stl"
    TOP_WING = "TopWing.stl"
    UNDER_BODY = "UnderBody.stl"
    UPPER_BODY = "UpperBody.stl"
    WINDOW = "Window.stl"


class TetrisBlockMeshFile(StrEnum):
    """
    The file of each tetris block's surface mesh.
    """

    STRAIGHT = "child_cube_0_colored.stl"
    CORNER = "child_cube_2_colored.stl"


# %% Mesh locations


@pytest.fixture
def meshes_directory() -> Path:
    """
    :return: The directory in the resources of the distribution that holds the meshes.
    """
    return (
        Path(__file__).resolve().parents[2]
        / "semantic_digital_twin_acrambly"
        / "resources"
        / "meshes"
    )


def test_aircraft_mesh_directory_holds_a_surface_mesh_per_aircraft_part(
    meshes_directory: Path,
) -> None:
    """
    Every aircraft part has its surface mesh in the aircraft mesh directory.
    """
    surface_meshes = {
        path.name for path in (meshes_directory / "aircraft").glob("*.stl")
    }

    assert surface_meshes == set(AircraftMeshFile)


def test_tetris_block_mesh_directory_holds_a_surface_mesh_per_tetris_block(
    meshes_directory: Path,
) -> None:
    """
    Every tetris block has its surface mesh in the tetris block mesh directory.
    """
    surface_meshes = {
        path.name for path in (meshes_directory / "tetris_block").glob("*.stl")
    }

    assert surface_meshes == set(TetrisBlockMeshFile)


# %% Mesh of each class


@pytest.mark.parametrize(
    "part_type, mesh_file_name",
    [
        (BottomWing, AircraftMeshFile.BOTTOM_WING),
        (Chassis, AircraftMeshFile.CHASSIS),
        (FrontWheel, AircraftMeshFile.FRONT_WHEEL),
        (MotorGrill, AircraftMeshFile.MOTOR_GRILL),
        (Propeller, AircraftMeshFile.PROPELLER),
        (LeftRearWheel, AircraftMeshFile.REAR_WHEEL_LEFT),
        (RightRearWheel, AircraftMeshFile.REAR_WHEEL_RIGHT),
        (RearWing, AircraftMeshFile.REAR_WING),
        (TopWing, AircraftMeshFile.TOP_WING),
        (UnderBody, AircraftMeshFile.UNDER_BODY),
        (UpperBody, AircraftMeshFile.UPPER_BODY),
        (Window, AircraftMeshFile.WINDOW),
        (StraightTetrisBlock, TetrisBlockMeshFile.STRAIGHT),
        (CornerTetrisBlock, TetrisBlockMeshFile.CORNER),
    ],
)
def test_part_names_its_own_mesh_file(
    part_type: type[AircraftPart | TetrisBlock], mesh_file_name: str
) -> None:
    """
    Each concrete aircraft part and tetris block names the existing surface mesh of its
    own shape.
    """
    assert type(part_type.mesh_file) is MeshFile
    assert part_type.mesh_file.name == mesh_file_name
    assert part_type.mesh_file.is_file()


def test_every_concrete_part_names_a_mesh_file() -> None:
    """
    No concrete aircraft part or tetris block is left without a mesh file.
    """
    part_types = concrete_subclasses(AircraftPart) + concrete_subclasses(TetrisBlock)

    assert {part_type.mesh_file for part_type in part_types} == set(MeshFile)


@pytest.mark.parametrize("abstract_type", [AircraftPart, TetrisBlock])
def test_abstract_part_has_no_mesh_file(
    abstract_type: type[AircraftPart | TetrisBlock],
) -> None:
    """
    The classes of every aircraft part and of every tetris block have no mesh of
    their own.
    """
    with pytest.raises(MeshFileOfAbstractPart):
        abstract_type.mesh_file


# %% Units


@dataclass(kw_only=True)
class ToyPartSize:
    """
    The sizes a part of the toy aircraft or a tetris block can have.
    """

    largest_extent: float = 0.5
    """
    The longest a part is along any axis, in metres; a mesh in millimetres exceeds it.
    """

    smallest_extent: float = 0.005
    """
    The shortest a part is along any axis, in metres.
    """


@pytest.mark.parametrize("mesh_file", list(MeshFile), ids=lambda path: path.name)
def test_mesh_is_in_metres(mesh_file: MeshFile) -> None:
    """
    Every mesh has the size of a toy part when its coordinates are read as metres.
    """
    toy_part_size = ToyPartSize()
    extents = Mesh.from_file(str(mesh_file)).mesh.extents

    assert extents.max() <= toy_part_size.largest_extent
    assert extents.min() >= toy_part_size.smallest_extent
