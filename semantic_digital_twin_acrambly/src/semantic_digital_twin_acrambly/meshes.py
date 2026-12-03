"""
The mesh files of the ACRAMbly objects, in the resources of the distribution, and the
classes that name one.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from pathlib import Path

from krrood.patterns.classproperty import classproperty
from krrood.patterns.path_enumeration import PathEnumeration
from semantic_digital_twin.world_description.geometry import Mesh

# %% mesh files


class MeshFile(PathEnumeration):
    """
    The surface mesh of each aircraft part and tetris block, in metres.
    """

    _ignore_ = ["meshes_directory"]
    # This module lies in src/semantic_digital_twin_acrambly, two levels below the
    # root of the distribution that holds the resources.
    meshes_directory = Path(__file__).resolve().parents[2] / "resources" / "meshes"

    BOTTOM_WING = meshes_directory / "aircraft" / "BottomWing.stl"
    """
    The mesh of the bottom wing.
    """

    CHASSIS = meshes_directory / "aircraft" / "Chassis.stl"
    """
    The mesh of the chassis.
    """

    FRONT_WHEEL = meshes_directory / "aircraft" / "FrontWheel.stl"
    """
    The mesh of the front wheel.
    """

    MOTOR_GRILL = meshes_directory / "aircraft" / "MotorGrill.stl"
    """
    The mesh of the motor grill.
    """

    PROPELLER = meshes_directory / "aircraft" / "Propeller.stl"
    """
    The mesh of the propeller.
    """

    REAR_WHEEL_LEFT = meshes_directory / "aircraft" / "RearWheelLeft.stl"
    """
    The mesh of the left rear wheel.
    """

    REAR_WHEEL_RIGHT = meshes_directory / "aircraft" / "RearWheelRight.stl"
    """
    The mesh of the right rear wheel.
    """

    REAR_WING = meshes_directory / "aircraft" / "RearWing.stl"
    """
    The mesh of the rear wing.
    """

    TOP_WING = meshes_directory / "aircraft" / "TopWing.stl"
    """
    The mesh of the top wing.
    """

    UNDER_BODY = meshes_directory / "aircraft" / "UnderBody.stl"
    """
    The mesh of the under body.
    """

    UPPER_BODY = meshes_directory / "aircraft" / "UpperBody.stl"
    """
    The mesh of the upper body.
    """

    WINDOW = meshes_directory / "aircraft" / "Window.stl"
    """
    The mesh of the window.
    """

    STRAIGHT_TETRIS_BLOCK = (
        meshes_directory / "tetris_block" / "child_cube_0_colored.stl"
    )
    """
    The mesh of the straight tetris block, centred on its bounding box.
    """

    CORNER_TETRIS_BLOCK = meshes_directory / "tetris_block" / "child_cube_2_colored.stl"
    """
    The mesh of the corner tetris block, centred on its bounding box.
    """

    @property
    def shape(self) -> Mesh:
        """
        The mesh of this file, as a shape at the origin of its own frame.
        """
        return Mesh.from_file(str(self))


# %% classes with a mesh


@dataclass(eq=False, kw_only=True)
class HasMeshFile(ABC):
    """
    A mixin for the semantic annotations of objects whose shape is one mesh file.
    """

    @classproperty
    @abstractmethod
    def mesh_file(cls) -> MeshFile:
        """
        The surface mesh of the shape of the object, in its own frame.
        """
        ...
