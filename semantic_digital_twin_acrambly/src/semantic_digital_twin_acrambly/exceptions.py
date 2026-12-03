"""
Errors of the semantic annotations of the ACRAMbly objects.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood.exceptions import DataclassException
from typing_extensions import TYPE_CHECKING

if TYPE_CHECKING:
    from semantic_digital_twin.world_description.world_entity import (
        SemanticAnnotation,
    )

# %% meshes


@dataclass(kw_only=True)
class MeshFileOfAbstractPart(DataclassException):
    """
    Raised when the mesh file is read from a class that stands for several kinds of
    part, each with a shape of its own.
    """

    part_type: type[SemanticAnnotation]
    """
    The class the mesh file was read from.
    """

    def error_message(self) -> str:
        return (
            f"{self.part_type.__name__} stands for several kinds of part and has no "
            f"mesh file of its own."
        )

    def suggest_correction(self) -> str:
        return (
            f"read the mesh file of a concrete subclass of {self.part_type.__name__}."
        )
