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

# %% mesh directories


class MeshDirectory(PathEnumeration):
    """
    The directories holding the meshes of one kind of object.
    """

    AIRCRAFT = Path(__file__).resolve().parents[2] / "resources" / "meshes" / "aircraft"
    """
    The meshes of the aircraft parts.
    """

    TETRIS_BLOCK = (
        Path(__file__).resolve().parents[2] / "resources" / "meshes" / "tetris_block"
    )
    """
    The meshes of the tetris blocks.
    """


# %% mesh files


class MeshFile(PathEnumeration):
    """
    The surface mesh of each aircraft part and tetris block, in metres.
    """

    BOTTOM_WING = MeshDirectory.AIRCRAFT / "BottomWing.stl"
    """
    The mesh of the bottom wing.
    """

    CHASSIS = MeshDirectory.AIRCRAFT / "Chassis.stl"
    """
    The mesh of the chassis.
    """

    FRONT_WHEEL = MeshDirectory.AIRCRAFT / "FrontWheel.stl"
    """
    The mesh of the front wheel.
    """

    MOTOR_GRILL = MeshDirectory.AIRCRAFT / "MotorGrill.stl"
    """
    The mesh of the motor grill.
    """

    PROPELLER = MeshDirectory.AIRCRAFT / "Propeller.stl"
    """
    The mesh of the propeller.
    """

    REAR_WHEEL_LEFT = MeshDirectory.AIRCRAFT / "RearWheelLeft.stl"
    """
    The mesh of the left rear wheel.
    """

    REAR_WHEEL_RIGHT = MeshDirectory.AIRCRAFT / "RearWheelRight.stl"
    """
    The mesh of the right rear wheel.
    """

    REAR_WING = MeshDirectory.AIRCRAFT / "RearWing.stl"
    """
    The mesh of the rear wing.
    """

    TOP_WING = MeshDirectory.AIRCRAFT / "TopWing.stl"
    """
    The mesh of the top wing.
    """

    UNDER_BODY = MeshDirectory.AIRCRAFT / "UnderBody.stl"
    """
    The mesh of the under body.
    """

    UPPER_BODY = MeshDirectory.AIRCRAFT / "UpperBody.stl"
    """
    The mesh of the upper body.
    """

    WINDOW = MeshDirectory.AIRCRAFT / "Window.stl"
    """
    The mesh of the window.
    """

    STRAIGHT_TETRIS_BLOCK = MeshDirectory.TETRIS_BLOCK / "child_cube_0_colored.stl"
    """
    The mesh of the straight tetris block, centred on its bounding box.
    """

    CORNER_TETRIS_BLOCK = MeshDirectory.TETRIS_BLOCK / "child_cube_2_colored.stl"
    """
    The mesh of the corner tetris block, centred on its bounding box.
    """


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
