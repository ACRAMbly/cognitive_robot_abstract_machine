"""
Analysis engines that run on scripted observations.
"""

from __future__ import annotations

# %% Imports

from dataclasses import dataclass, field

from robokudo.analysis_engine import AnalysisEngineInterface
from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.foundation_pose import ObjectClassMesh
from robokudo.annotators.mesh_shape import MeshShapeAnnotator
from robokudo.annotators.world_updating import WorldUpdatingAnnotator
from robokudo.idioms import pipeline_init
from robokudo.pipeline import Pipeline
from semantic_digital_twin.world_description.geometry import Mesh
from typing_extensions import TYPE_CHECKING

from robokudo_acrambly.synthetic_observations.camera_interface import (
    SyntheticCameraConfig,
    SyntheticObservationInterface,
)
from robokudo_acrambly.synthetic_observations.playback import Clock, SystemClock

if TYPE_CHECKING:
    from robokudo_acrambly.synthetic_observations.scenario import Scenario


# %% Synthetic observation engine


@dataclass(kw_only=True)
class SyntheticObservationEngine(AnalysisEngineInterface):
    """
    An analysis engine whose pipeline reads each pass of a scenario into its CAS, gives
    the object hypotheses of the pass the meshes of their part classes, and puts them
    into the world.
    """

    scenario: Scenario
    """
    The scenario the pipeline reads.
    """

    clock: Clock = field(default_factory=SystemClock)
    """
    The time the capture times of the passes are compared against.
    """

    def implementation(self) -> Pipeline:
        camera_config = SyntheticCameraConfig(scenario=self.scenario)
        pipeline = Pipeline(self.name())
        pipeline.add_children(
            [
                pipeline_init(),
                CollectionReaderAnnotator(
                    descriptor=CollectionReaderAnnotator.Descriptor(
                        camera_config=camera_config,
                        camera_interface=SyntheticObservationInterface(
                            camera_config=camera_config, clock=self.clock
                        ),
                    )
                ),
                MeshShapeAnnotator(
                    class_meshes=[
                        ObjectClassMesh(
                            class_name=part.label,
                            shape=Mesh.from_file(str(part.part_type.mesh_file)),
                        )
                        for part in self.scenario.parts
                    ]
                ),
                WorldUpdatingAnnotator(),
            ]
        )
        return pipeline
