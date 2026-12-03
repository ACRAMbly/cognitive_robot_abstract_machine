"""
What RoboKudo's collection reader puts into the CAS from a synthetic observation
interface.
"""

from __future__ import annotations

# %% Imports

from dataclasses import dataclass, replace

import numpy
import pytest
from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix
from py_trees.common import Status
from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.descriptors.camera_configs.components import (
    StaticCameraTransformComponent,
)
from robokudo.pipeline import Pipeline
from robokudo.types.annotation import Classification, PoseAnnotation
from robokudo.types.scene import ObjectHypothesis
from semantic_digital_twin.robots.robot_parts import Camera

from robokudo_acrambly.descriptors.analysis_engines import synthetic_aircraft
from robokudo_acrambly.synthetic_observations.camera_interface import (
    SyntheticCameraConfig,
    SyntheticObservationInterface,
)
from robokudo_acrambly.synthetic_observations.scenario import Scenario

from .dataset.clocks import SteppedClock


# %% Reader fixture


@dataclass(kw_only=True)
class SyntheticReaderPipeline:
    """
    A pipeline whose collection reader reads a scenario on a controlled clock.
    """

    scenario: Scenario
    """
    The scenario the reader reads.
    """

    reader: CollectionReaderAnnotator
    """
    The reader of the pipeline.
    """

    pipeline: Pipeline
    """
    The pipeline owning the CAS.
    """

    start: int
    """
    When the observation sequence starts, in nanoseconds since the Unix epoch.
    """

    def read_pass(self, *, pass_index: int) -> None:
        """
        Let the reader read every pass up to and including ``pass_index``.
        """
        for _ in range(pass_index + 1):
            assert self.reader.update() == Status.SUCCESS


@pytest.fixture
def synthetic_reader(
    clock: SteppedClock, world_T_camera: HomogeneousTransformationMatrix
) -> SyntheticReaderPipeline:
    """
    A reader of the aircraft scenario, with its camera at ``world_T_camera``, whose
    sequence has started at the time of ``clock``.
    """
    scenario = replace(
        synthetic_aircraft.AnalysisEngine().scenario, world_T_camera=world_T_camera
    )
    camera_config = SyntheticCameraConfig(scenario=scenario)
    camera_interface = SyntheticObservationInterface(
        camera_config=camera_config, clock=clock
    )
    camera_interface.has_new_data()
    reader = CollectionReaderAnnotator(
        CollectionReaderAnnotator.Descriptor(
            camera_config=camera_config, camera_interface=camera_interface
        )
    )
    return SyntheticReaderPipeline(
        scenario=scenario,
        reader=reader,
        pipeline=Pipeline(children=[reader]),
        start=clock.now,
    )


def object_hypotheses(*, pipeline: Pipeline) -> list[ObjectHypothesis]:
    """
    :return: The object hypotheses in the CAS of ``pipeline``.
    """
    return pipeline.cas.filter_annotations_by_type(ObjectHypothesis)


# %% Object hypotheses


@pytest.mark.parametrize("pass_index", [0, 37])
def test_each_part_gets_one_hypothesis_with_its_label_and_scripted_pose(
    synthetic_reader: SyntheticReaderPipeline, clock: SteppedClock, pass_index: int
) -> None:
    scenario = synthetic_reader.scenario
    elapsed = scenario.schedule.elapsed_at(pass_index=pass_index)
    clock.now = synthetic_reader.start + scenario.schedule.capture_offset_nanoseconds(
        pass_index=pass_index
    )
    synthetic_reader.read_pass(pass_index=pass_index)

    hypotheses = object_hypotheses(pipeline=synthetic_reader.pipeline)
    assert [hypothesis.class_label for hypothesis in hypotheses] == [
        part.label for part in scenario.parts
    ]
    for hypothesis, part in zip(hypotheses, scenario.parts):
        classification, pose_annotation = hypothesis.annotations
        assert type(classification) is Classification
        assert classification.confidence == 1.0
        assert type(pose_annotation) is PoseAnnotation
        expected_pose = part.path.pose_at(elapsed=elapsed)
        assert pose_annotation.translation == pytest.approx(
            expected_pose.position.to_np()[:3].tolist()
        )
        assert pose_annotation.rotation == pytest.approx(
            expected_pose.quaternion.to_np().tolist()
        )


def test_hypotheses_name_the_interface_as_their_source(
    synthetic_reader: SyntheticReaderPipeline,
) -> None:
    synthetic_reader.read_pass(pass_index=0)
    for hypothesis in object_hypotheses(pipeline=synthetic_reader.pipeline):
        assert {annotation.source for annotation in hypothesis.annotations} == {
            SyntheticObservationInterface.__name__
        }


# %% Camera observation


def test_camera_observation_carries_the_scheduled_capture_time(
    synthetic_reader: SyntheticReaderPipeline, clock: SteppedClock
) -> None:
    clock.now = synthetic_reader.start + 60_000_000_000
    synthetic_reader.read_pass(pass_index=37)
    observation = synthetic_reader.pipeline.cas.camera_observation
    assert observation.timestamp_nanoseconds == synthetic_reader.start + 3_700_000_000


def test_camera_observation_has_the_scenario_camera_at_its_world_pose(
    synthetic_reader: SyntheticReaderPipeline,
) -> None:
    synthetic_reader.read_pass(pass_index=0)
    observation = synthetic_reader.pipeline.cas.camera_observation
    world = synthetic_reader.pipeline.world
    assert observation.world_T_camera.reference_frame is world.root
    assert numpy.allclose(
        observation.world_T_camera.to_np(),
        synthetic_reader.scenario.world_T_camera.to_np(),
    )
    assert observation.effective_camera_model is synthetic_reader.scenario.camera_model
    assert observation.camera.root.name.name == synthetic_reader.scenario.camera_frame


def test_reading_passes_adds_the_camera_once_below_the_world_root(
    synthetic_reader: SyntheticReaderPipeline, clock: SteppedClock
) -> None:
    world = synthetic_reader.pipeline.world
    clock.now = synthetic_reader.start + 60_000_000_000
    synthetic_reader.read_pass(pass_index=2)
    [camera] = world.get_semantic_annotations_by_type(Camera)
    assert camera.root.name.name == synthetic_reader.scenario.camera_frame
    assert camera.root.parent_kinematic_structure_entity is world.root
    assert numpy.allclose(
        camera.root.global_transform.to_np(),
        synthetic_reader.scenario.world_T_camera.to_np(),
    )


def test_world_without_root_gets_the_default_world_frame_as_root(
    synthetic_reader: SyntheticReaderPipeline,
) -> None:
    synthetic_reader.read_pass(pass_index=0)
    world = synthetic_reader.pipeline.world
    assert world.root.name.name == StaticCameraTransformComponent.static_world_frame


# %% Waiting and the end of the sequence


def test_reader_waits_for_the_next_capture_time(
    synthetic_reader: SyntheticReaderPipeline,
) -> None:
    synthetic_reader.read_pass(pass_index=0)
    first_cas = synthetic_reader.pipeline.cas
    assert synthetic_reader.reader.update() == Status.RUNNING
    assert synthetic_reader.pipeline.cas is first_cas


def test_reader_waits_after_the_last_pass(
    synthetic_reader: SyntheticReaderPipeline, clock: SteppedClock
) -> None:
    clock.now = synthetic_reader.start + 60_000_000_000
    synthetic_reader.read_pass(
        pass_index=synthetic_reader.scenario.schedule.pass_count - 1
    )
    last_cas = synthetic_reader.pipeline.cas
    assert synthetic_reader.reader.update() == Status.RUNNING
    assert synthetic_reader.pipeline.cas is last_cas
