"""
What each pass of a synthetic analysis engine leaves in a world another process serves.
"""

from __future__ import annotations

# %% Imports

from collections.abc import Callable, Iterator
from dataclasses import dataclass, replace
from datetime import timedelta
from types import ModuleType

import numpy
import pytest
from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix
from rclpy.node import Node
from robokudo.perception_beliefs import ObjectMatcher
from robokudo.process import RoboKudo
from semantic_digital_twin.semantic_annotations.mixins import IsPerceivable
from semantic_digital_twin.world_description.geometry import Mesh
from semantic_digital_twin.world_description.world_entity import Body

from robokudo_acrambly.descriptors.analysis_engines import (
    synthetic_aircraft,
    synthetic_tetris,
)
from robokudo_acrambly.synthetic_observations.scenario import Scenario, ScenarioPart
from semantic_digital_twin_acrambly.semantic_annotations import TetrisBlock

from ..robokudo_test._perception_world import SharedWorld, wait_until
from .dataset.clocks import SteppedClock


# %% Engines under test


@dataclass(kw_only=True)
class SyntheticEngineCase:
    """
    A synthetic analysis engine and the semantic class each part of its scenario gets in
    the world.
    """

    engine_module: ModuleType
    """
    The module of the analysis engine.
    """

    annotation_class_of: Callable[[ScenarioPart], type[IsPerceivable]]
    """
    The semantic class the world gives a part of the scenario.
    """


@dataclass(kw_only=True)
class SyntheticEngineInSharedWorld:
    """
    A RoboKudo running a synthetic engine on a stepped clock, joined to a world another
    process serves.
    """

    robokudo: RoboKudo
    """
    The RoboKudo running the engine.
    """

    scenario: Scenario
    """
    The scenario the engine reads.
    """

    clock: SteppedClock
    """
    The clock the engine compares the capture times against.
    """

    start: int
    """
    When the observation sequence starts, in nanoseconds since the Unix epoch.
    """

    shared_world: SharedWorld
    """
    The world the other process serves.
    """

    passes_run: int = 0
    """
    How many passes the engine has run.
    """

    def run_passes(self, *, last_pass_index: int) -> None:
        """
        Run every pass not run yet, up to and including ``last_pass_index``, each at its
        capture time.
        """
        for pass_index in range(self.passes_run, last_pass_index + 1):
            elapsed = self.scenario.schedule.elapsed_at(pass_index=pass_index)
            self.clock.now = self.start + int(
                numpy.timedelta64(elapsed, "ns").astype(numpy.int64)
            )
            self.robokudo.tick_tree()
            self.passes_run += 1

    def served_object_of(self, *, part: ScenarioPart) -> IsPerceivable:
        """
        :return: The perceivable object of the served world classified as ``part``.
        """
        [served_object] = [
            annotation
            for annotation in self.served_objects()
            if annotation.class_label == part.label
        ]
        return served_object

    def served_objects(self) -> list[IsPerceivable]:
        """
        :return: The perceivable objects of the served world.
        """
        return self.shared_world.world.get_semantic_annotations_by_type(IsPerceivable)

    def world_T_part(
        self, *, part: ScenarioPart, pass_index: int
    ) -> HomogeneousTransformationMatrix:
        """
        :return: The scripted pose of ``part`` at the pass ``pass_index``, relative to
            the world root.
        """
        camera_T_part = part.path.pose_at(
            elapsed=self.scenario.schedule.elapsed_at(pass_index=pass_index)
        )
        return HomogeneousTransformationMatrix(
            data=self.scenario.world_T_camera.to_np() @ camera_T_part.to_np()
        )

    def holds_parts_where_seen_at(self, *, pass_index: int) -> bool:
        """
        :return: Whether the visual centre of every part's object in the served world is
            at the scripted position of the part at the pass ``pass_index``.
        """
        return all(
            numpy.allclose(
                ObjectMatcher.visual_center(
                    body=self.served_object_of(part=part).root
                ).to_np()[:3],
                self.world_T_part(part=part, pass_index=pass_index).position.to_np()[
                    :3
                ],
            )
            for part in self.scenario.parts
        )

    def holds_one_object_per_part(self) -> bool:
        """
        :return: Whether the served world holds exactly one perceivable object per part
            of the scenario.
        """
        return sorted(
            annotation.class_label for annotation in self.served_objects()
        ) == (sorted(part.label for part in self.scenario.parts))


@pytest.fixture(
    params=[
        SyntheticEngineCase(
            engine_module=synthetic_tetris,
            annotation_class_of=lambda part: TetrisBlock,
        ),
        SyntheticEngineCase(
            engine_module=synthetic_aircraft,
            annotation_class_of=lambda part: part.part_type,
        ),
    ],
    ids=["tetris", "aircraft"],
)
def engine_case(request: pytest.FixtureRequest) -> SyntheticEngineCase:
    """
    Each synthetic analysis engine.
    """
    return request.param


@pytest.fixture
def engine_in_shared_world(
    engine_case: SyntheticEngineCase,
    node: Node,
    shared_world: SharedWorld,
    clock: SteppedClock,
    world_T_camera: HomogeneousTransformationMatrix,
) -> Iterator[SyntheticEngineInSharedWorld]:
    """
    The engine of ``engine_case``, with its camera at ``world_T_camera``, run by a
    RoboKudo that joined ``shared_world``, before its first pass.
    """
    default_engine = engine_case.engine_module.AnalysisEngine()
    scenario = replace(default_engine.scenario, world_T_camera=world_T_camera)
    robokudo = RoboKudo(
        node=node,
        analysis_engine=engine_case.engine_module.AnalysisEngine(
            scenario=scenario, clock=clock
        ),
        world_discovery_timeout=timedelta(seconds=10),
    )
    robokudo.start(include_gui=False)
    yield SyntheticEngineInSharedWorld(
        robokudo=robokudo,
        scenario=scenario,
        clock=clock,
        start=clock.now,
        shared_world=shared_world,
    )
    robokudo.close()


@pytest.fixture
def later_pass_index() -> int:
    """
    A pass long enough after the first that every part has moved.
    """
    return 10


@pytest.fixture
def synchronization_timeout() -> timedelta:
    """
    How long the meshes of every part take at most to reach the served world.
    """
    return timedelta(seconds=30)


# %% Camera


def test_camera_frame_is_at_the_scenario_camera_pose(
    engine_in_shared_world: SyntheticEngineInSharedWorld,
    synchronization_timeout: timedelta,
) -> None:
    engine_in_shared_world.run_passes(last_pass_index=0)
    served_world = engine_in_shared_world.shared_world.world
    scenario = engine_in_shared_world.scenario

    def camera_body() -> list[Body]:
        return [
            body
            for body in served_world.bodies
            if body.name.name == scenario.camera_frame
        ]

    assert wait_until(lambda: len(camera_body()) == 1, synchronization_timeout)
    [body] = camera_body()
    assert numpy.allclose(
        body.global_transform.to_np(), scenario.world_T_camera.to_np()
    )


# %% Objects


def test_world_holds_one_object_per_part_still_after_a_later_pass(
    engine_in_shared_world: SyntheticEngineInSharedWorld,
    synchronization_timeout: timedelta,
    later_pass_index: int,
) -> None:
    engine_in_shared_world.run_passes(last_pass_index=0)
    assert wait_until(
        engine_in_shared_world.holds_one_object_per_part, synchronization_timeout
    )

    engine_in_shared_world.run_passes(last_pass_index=later_pass_index)
    assert wait_until(
        lambda: engine_in_shared_world.holds_parts_where_seen_at(
            pass_index=later_pass_index
        ),
        synchronization_timeout,
    )
    assert engine_in_shared_world.holds_one_object_per_part()


def test_objects_are_of_the_semantic_class_of_their_part(
    engine_case: SyntheticEngineCase,
    engine_in_shared_world: SyntheticEngineInSharedWorld,
    synchronization_timeout: timedelta,
) -> None:
    engine_in_shared_world.run_passes(last_pass_index=0)
    assert wait_until(
        engine_in_shared_world.holds_one_object_per_part, synchronization_timeout
    )
    for part in engine_in_shared_world.scenario.parts:
        served_object = engine_in_shared_world.served_object_of(part=part)
        assert type(served_object) is engine_case.annotation_class_of(part)


def test_objects_are_shown_and_collide_with_the_mesh_of_their_class(
    engine_in_shared_world: SyntheticEngineInSharedWorld,
    synchronization_timeout: timedelta,
) -> None:
    engine_in_shared_world.run_passes(last_pass_index=0)
    assert wait_until(
        engine_in_shared_world.holds_one_object_per_part, synchronization_timeout
    )
    for part in engine_in_shared_world.scenario.parts:
        body = engine_in_shared_world.served_object_of(part=part).root
        class_mesh = Mesh.from_file(str(part.part_type.mesh_file)).mesh
        for shapes in [body.visual.shapes, body.collision.shapes]:
            [shape] = shapes
            assert isinstance(shape, Mesh)
            assert numpy.allclose(shape.mesh.vertices, class_mesh.vertices)
            assert numpy.array_equal(shape.mesh.faces, class_mesh.faces)


def test_objects_enter_the_world_at_their_scripted_pose_seen_from_the_camera(
    engine_in_shared_world: SyntheticEngineInSharedWorld,
    synchronization_timeout: timedelta,
) -> None:
    engine_in_shared_world.run_passes(last_pass_index=0)
    assert wait_until(
        engine_in_shared_world.holds_one_object_per_part, synchronization_timeout
    )
    for part in engine_in_shared_world.scenario.parts:
        body = engine_in_shared_world.served_object_of(part=part).root
        assert numpy.allclose(
            body.global_transform.to_np(),
            engine_in_shared_world.world_T_part(part=part, pass_index=0).to_np(),
        )


def test_objects_follow_the_scripted_path_in_a_later_pass(
    engine_in_shared_world: SyntheticEngineInSharedWorld,
    synchronization_timeout: timedelta,
    later_pass_index: int,
) -> None:
    engine_in_shared_world.run_passes(last_pass_index=later_pass_index)
    assert wait_until(
        lambda: engine_in_shared_world.holds_parts_where_seen_at(
            pass_index=later_pass_index
        ),
        synchronization_timeout,
    )
