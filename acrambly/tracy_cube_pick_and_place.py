"""
Minimal Tracy single-cube pick-and-place demo built on the Coraplex statechart API.

Connects to a running Giskard stack by default (or draws the scene in RViz
kinematically) so perception can plug in either via a pose query or the shared world.
"""

from __future__ import annotations

import argparse
import threading
from dataclasses import dataclass, field
from enum import StrEnum

import rclpy
from typing_extensions import TYPE_CHECKING

from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.executors import (
    KinematicallySimulatedPlanExecutor,
    RealRobotPlanExecutor,
)
from coraplex.robot_plans.actions.composite.transporting import PickAndPlaceAction
from coraplex.robot_plans.actions.core.pick_up import PickUpAction
from coraplex.robot_plans.actions.core.placing import PlaceAction
from coraplex.robot_plans.actions.core.robot_body import ParkArmsAction
from coraplex.robot_plans.plan_transformations import (
    CloseFingersToObjectWidth,
    DetectWithRoboKudo,
)
from cramph.composites import Sequence
from cramph.context import StatechartContext
from cramph.statechart import Statechart
from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix, Pose
from rclpy.executors import MultiThreadedExecutor
from semantic_digital_twin.adapters.ros.tf_publisher import TFPublisher
from semantic_digital_twin.adapters.ros.visualization.viz_marker import (
    VizMarkerPublisher,
)
from semantic_digital_twin.adapters.ros.world_fetcher import join_shared_world
from semantic_digital_twin.adapters.urdf import URDFParser
from semantic_digital_twin.datastructures.definitions import StaticJointState
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.robots.tracy import Tracy
from semantic_digital_twin.semantic_annotations.semantic_annotations import GelatinBox
from semantic_digital_twin.world_description.connections import Connection6DoF
from semantic_digital_twin.world_description.geometry import Box, Color, Scale
from semantic_digital_twin.world_description.shape_collection import ShapeCollection
from semantic_digital_twin.world_description.world_entity import Body

if TYPE_CHECKING:
    from rclpy.node import Node

    from coraplex.plans.executors import PlanExecutor
    from semantic_digital_twin.robots.robot_parts import Arm
    from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
    from semantic_digital_twin.world import World

# %% configuration


class ExecutionMode(StrEnum):
    """
    How the demo connects to Tracy and executes the pick-and-place statechart.
    """

    REAL_ROBOT = "real"
    """
    Run through a separately started Giskard stack and real Robotiq grippers.
    """

    GISKARD_STANDALONE = "giskard_standalone"
    """
    Run through a separately started standalone Giskard simulation without grippers.
    """

    RVIZ_KINEMATIC = "rviz"
    """
    Run locally with kinematic simulation and publish the scene to RViz.
    """


class ArmSide(StrEnum):
    """
    Which of Tracy's two arms carries out the pick-and-place motion.
    """

    LEFT = "left"
    """
    Use Tracy's left arm.
    """

    RIGHT = "right"
    """
    Use Tracy's right arm.
    """


# %% scene and perception entry point


@dataclass(kw_only=True)
class CubePickAndPlaceScene:
    """
    Minimal single-cube pick-and-place scene on Tracy's mounting table.
    """

    cube_name: str = "demo_cube"
    """
    Body name assigned to the dummy cube spawned when no perception object exists yet.
    """

    cube_edge_length: float = 0.05
    """
    Edge length of the cube in metres, narrower than Tracy's 85 mm gripper opening.
    """

    start_x: float = 0.70
    """
    Dummy cube x-coordinate in the world frame in metres.
    """

    start_y: float = 0.20
    """
    Dummy cube y-coordinate in the world frame in metres.
    """

    goal_x: float = 0.70
    """
    Target placement x-coordinate in the world frame in metres.
    """

    goal_y: float = -0.10
    """
    Target placement y-coordinate in the world frame in metres.
    """

    arm_side: ArmSide = ArmSide.LEFT
    """
    Tracy arm used to pick up and place the cube.
    """

    def select_arm(self, *, tracy: Tracy) -> Arm:
        """
        :param tracy: Semantic annotation of the Tracy robot in the active world.
        :return: The selected arm on ``tracy``.
        """
        if self.arm_side is ArmSide.LEFT:
            return tracy.left_arm
        return tracy.right_arm

    def resolve_cube(self, *, world: World, tracy: Tracy) -> IsGraspable:
        """
        Provide the graspable cube annotation to pick up.

        .. note::
            Perception integration point: replace or extend this method. Either pass a
            perceived pose into the cube spawn, or look up an :class:`IsGraspable`
            entity already synced into ``world`` via :func:`join_shared_world`.

        :param world: The shared or local world model.
        :param tracy: Semantic annotation of Tracy, providing the table height.
        :return: Any :class:`IsGraspable` semantic annotation representing the cube.
        """
        # Perception hook: overwrite start_x/start_y (Option 1), or read an
        # IsGraspable synced into world via WorldSynchronizer (Option 2).
        return self._spawn_dummy_cube(world=world, tracy=tracy)

    def _spawn_dummy_cube(self, *, world: World, tracy: Tracy) -> IsGraspable:
        """
        Add a graspable dummy cube at the configured start coordinates on the table.

        :param world: World receiving the cube body, connection, and annotation.
        :param tracy: Semantic annotation of Tracy, providing the table top height.
        :return: A :class:`GelatinBox` annotation wrapping the cube body.
        """
        scale = Scale(
            x=self.cube_edge_length,
            y=self.cube_edge_length,
            z=self.cube_edge_length,
        )
        cube_body = Body(
            name=PrefixedName(name=self.cube_name),
            collision=ShapeCollection(shapes=[Box(scale=scale)]),
            visual=ShapeCollection(
                shapes=[
                    Box(
                        scale=scale,
                        color=Color.from_rgba(red=0.1, green=0.6, blue=0.9),
                    )
                ]
            ),
        )
        start_z = tracy.table.top_z + self.cube_edge_length / 2.0
        # GelatinBox is used only because it mixes in IsGraspable for PickUpAction / PlaceAction.
        cube_annotation = GelatinBox(root=cube_body)
        with world.modify_world():
            world.add_kinematic_structure_entity(kinematic_structure_entity=cube_body)
            world.add_semantic_annotations(semantic_annotations=[cube_annotation])
            world.add_connection(
                connection=Connection6DoF.create_with_dofs(
                    world=world,
                    parent=world.root,
                    child=cube_body,
                    name=PrefixedName(name=f"{self.cube_name}_connection"),
                    parent_T_connection_expression=HomogeneousTransformationMatrix.from_xyz_rpy(
                        x=self.start_x, y=self.start_y, z=start_z
                    ),
                )
            )
        return cube_annotation

    def target_pose(self, *, world: World, tracy: Tracy) -> Pose:
        """
        :param world: World whose root frame anchors the placement pose.
        :param tracy: Semantic annotation of Tracy, providing the table top height.
        :return: Placement pose resting on the table at :attr:`goal_x`, :attr:`goal_y`.
        """
        return Pose.from_xyz_rpy(
            x=self.goal_x,
            y=self.goal_y,
            z=tracy.table.top_z + self.cube_edge_length / 2.0,
            reference_frame=world.root,
        )

    def build_statechart(
        self, *, context: StatechartContext, cube: IsGraspable
    ) -> Statechart:
        """
        Build the minimal park, pick-and-place, and park statechart.

        :param context: Statechart execution context holding the world and robot access.
        :param cube: Graspable cube annotation returned by :meth:`resolve_cube`.
        :return: Compiled-ready Coraplex :class:`Statechart`.
        """
        tracy = context.require_extension(extension_type=RobotAccess).robot
        arm = self.select_arm(tracy=tracy)
        goal_pose = self.target_pose(world=context.world, tracy=tracy)
        plan = Sequence(
            nodes=[
                ParkArmsAction(arms=tracy.all_arms),
                PickAndPlaceAction(
                    pick_up=PickUpAction.from_above(graspable=cube, arm=arm),
                    place=PlaceAction(arm=arm, graspable=cube, goal_pose=goal_pose),
                ),
                ParkArmsAction(arms=tracy.all_arms),
            ]
        )
        statechart = Statechart(context=context)
        statechart.add_node(node=plan)
        return statechart


# %% demo runner


@dataclass(kw_only=True)
class CubePickAndPlaceDemo:
    """
    Connects to Tracy's world, resolves the cube, and executes the pick-and-place plan.
    """

    mode: ExecutionMode = ExecutionMode.REAL_ROBOT
    """
    Execution backend used to run the statechart.
    """

    scene: CubePickAndPlaceScene = field(default_factory=CubePickAndPlaceScene)
    """
    Scene configuration and statechart builder for the single-cube task.
    """

    node_name: str = "tracy_cube_pick_and_place"
    """
    Name of the ROS2 node created by this demo.
    """

    world_fetch_timeout_seconds: float = 300.0
    """
    Timeout in seconds when waiting for the shared world service from Giskard.
    """

    collision_avoidance: bool = False
    """
    Whether the plan executor enables collision avoidance.
    """

    def _start_ros_node(self) -> tuple[Node, MultiThreadedExecutor]:
        """
        :return: Initialized ROS2 node and its background multi-threaded executor.
        """
        rclpy.init()
        node = rclpy.create_node(self.node_name)
        ros_executor = MultiThreadedExecutor()
        ros_executor.add_node(node)
        threading.Thread(
            target=ros_executor.spin, daemon=True, name="rclpy-executor"
        ).start()
        return node, ros_executor

    def _connect_world(self, *, node: Node) -> World:
        """
        Fetch the synchronized shared world from Giskard or build a local RViz world.

        :param node: Active ROS2 node used for world synchronization or visualization.
        :return: Populated :class:`World` containing Tracy.
        """
        if self.mode is not ExecutionMode.RVIZ_KINEMATIC:
            # Giskard is started separately; join_shared_world fetches its world and
            # attaches a WorldSynchronizer so external perception updates stay in sync.
            return join_shared_world(
                node=node, timeout_seconds=self.world_fetch_timeout_seconds
            )
        world = URDFParser.from_file(file_path=Tracy.get_ros_file_path()).create_world()
        tracy = Tracy.from_world(world=world)
        for arm in tracy.all_arms:
            arm.get_joint_state_by_type(state_type=StaticJointState.PARK).apply_to(
                world=world
            )
        TFPublisher(node=node, _world=world)
        VizMarkerPublisher(_world=world, node=node)
        world.notify_state_change()
        return world

    def _create_executor(
        self, *, context: StatechartContext, node: Node
    ) -> PlanExecutor:
        """
        :param context: Statechart context bound to the active world and Tracy.
        :param node: ROS2 node used by the executor.
        :return: Configured plan executor matching :attr:`mode`.
        """
        if self.mode is ExecutionMode.RVIZ_KINEMATIC:
            return KinematicallySimulatedPlanExecutor(context=context, ros_node=node)
        if self.mode is ExecutionMode.GISKARD_STANDALONE:
            return RealRobotPlanExecutor(
                context=context,
                ros_node=node,
                collision_avoidance=self.collision_avoidance,
                plan_adaptations=[CloseFingersToObjectWidth(), DetectWithRoboKudo()],
            )
        return RealRobotPlanExecutor(
            context=context,
            ros_node=node,
            collision_avoidance=self.collision_avoidance,
        )

    def run(self) -> None:
        """
        Execute the single-cube pick-and-place demo and clean up ROS resources.
        """
        node, ros_executor = self._start_ros_node()
        plan_executor: PlanExecutor | None = None
        try:
            world = self._connect_world(node=node)
            [tracy] = world.get_semantic_annotations_by_type(
                semantic_annotation_type=Tracy
            )
            cube = self.scene.resolve_cube(world=world, tracy=tracy)
            context = StatechartContext.with_extensions(
                world=world, extensions=[RobotAccess(robot=tracy)]
            )
            plan_executor = self._create_executor(context=context, node=node)
            statechart = self.scene.build_statechart(context=context, cube=cube)
            plan_executor.compile(statechart=statechart)
            plan_executor.execute()
        finally:
            if plan_executor is not None:
                plan_executor.close()
            ros_executor.shutdown()
            node.destroy_node()
            rclpy.shutdown()


# %% entry point


def parse_demo_arguments() -> CubePickAndPlaceDemo:
    """
    :return: Demo runner configured from command-line flags.
    """
    parser = argparse.ArgumentParser(
        description="Minimal Tracy single-cube pick-and-place demo."
    )
    parser.add_argument(
        "--mode",
        type=ExecutionMode,
        choices=list(ExecutionMode),
        default=ExecutionMode.REAL_ROBOT,
        help="Execution backend (real, giskard_standalone, or rviz).",
    )
    parser.add_argument(
        "--arm",
        type=ArmSide,
        choices=list(ArmSide),
        default=ArmSide.LEFT,
        help="Tracy arm to use (left or right).",
    )
    arguments = parser.parse_args()
    return CubePickAndPlaceDemo(
        mode=arguments.mode,
        scene=CubePickAndPlaceScene(arm_side=arguments.arm),
    )


if __name__ == "__main__":
    parse_demo_arguments().run()
