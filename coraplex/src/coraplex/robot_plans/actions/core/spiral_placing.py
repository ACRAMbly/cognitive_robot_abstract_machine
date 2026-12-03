"""
Putting down a held object with a spiral so a peg finds its hole, optionally guided by
the wrist force-torque sensor.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

import numpy as np
from scipy.spatial.transform import Rotation

from coraplex.robot_plans.actions.core.placing import PlaceAction
from cramph.composites import (
    CancelledWhenTrue,
    MonitoredCompositeNode,
    Parallel,
    Sequence,
)
from cramph.data_types import ObservationStateValue
from cramph.exceptions import PlanCancelled
from cramph.node import (
    FailsOnObservingFalse,
    NodeArtifacts,
    StatechartNode,
    SucceedsOnObservingTrue,
)
from giskardpy.motion_statechart.ros2_nodes.force_torque_monitor import (
    ForceTorqueNode,
)
from krrood.patterns.field_metadata import JSONMetadata
from krrood.symbolic_math.symbolic_math import (
    Scalar,
    logic_and,
    logic_not,
    trinary_if_cases,
    trinary_logic_or,
)
from krrood_spatial_math.spatial_types import Pose
from semantic_digital_twin.datastructures.definitions import GripperState
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate


# %% force monitors


@dataclass(eq=False, repr=False, kw_only=True)
class TaredForceNode(ForceTorqueNode):
    """
    Reads how much the measured force changed since a zero taken in free air.

    The zero is the mean of the first :attr:`tare_samples` readings after this node
    starts, which removes the sensor bias and the weight of the held part, or the zero
    of :attr:`zero_source` when given, so a monitor started while the part already
    presses on something still measures against free air.

    Every reading is the mean of the last :attr:`average_readings` ones (one per tick),
    because the UR10e's built-in sensor has a precision of only about ±5 N: zeroing
    removes its offset, not this noise.
    """

    tare_samples: int = 20
    """
    Number of readings averaged into the zero.
    """

    average_readings: int = 5
    """
    Number of the latest readings averaged into each force value.
    """

    zero_source: TaredForceNode | None = None
    """
    The node whose zero to use instead of taking one, or None to take one.
    """

    _samples: list = field(default_factory=list, init=False, repr=False)
    _recent: deque = field(default_factory=deque, init=False, repr=False)
    _zero: np.ndarray | None = field(default=None, init=False, repr=False)

    def on_start(self) -> None:
        super().on_start()
        self._samples = []
        self._recent = deque(maxlen=max(1, self.average_readings))
        self._zero = None

    def zero(self) -> np.ndarray | None:
        """
        :return: The force in free air, or None while it is still being measured.
        """
        if self.zero_source is not None:
            return self.zero_source.zero()
        return self._zero

    def force_change(self) -> float | None:
        """
        :return: The magnitude of the force change since the zero, in newtons, or None
            while there is no zero yet.
        """
        if not self.has_msg():
            return None
        force = self.force_as_np()
        if self.zero_source is None and self._zero is None:
            self._samples.append(force)
            if len(self._samples) >= self.tare_samples:
                self._zero = np.mean(self._samples, axis=0)
        self._recent.append(force)
        zero = self.zero()
        if zero is None:
            return None
        return float(np.linalg.norm(np.mean(self._recent, axis=0) - zero))


@dataclass(eq=False, repr=False, kw_only=True)
class ForceAboveMonitor(TaredForceNode):
    """
    Observes True while the force change exceeds :attr:`threshold`.
    """

    threshold: float
    """
    Force change in newtons.
    """

    def on_tick(self) -> ObservationStateValue | None:
        super().on_tick()
        change = self.force_change()
        if change is None:
            return ObservationStateValue.UNKNOWN
        if change > self.threshold:
            return ObservationStateValue.TRUE
        return ObservationStateValue.FALSE


@dataclass(eq=False, repr=False, kw_only=True)
class HoleFoundMonitor(TaredForceNode):
    """
    Observes True once the peg slipped into the hole: after pressing on the surface
    with more than :attr:`contact_threshold`, the force dropped by at least
    :attr:`hole_drop` below the highest force seen while pressing.

    An absolute drop, not a fraction of the peak: a small peak would otherwise make a
    drop that is inside the sensor's noise count as the hole.
    """

    contact_threshold: float = 10.0
    hole_drop: float = 8.0

    found: bool = field(default=False, init=False, repr=False)
    """
    Whether it observed True, read by :class:`SetInsertionGoal`.
    """

    _peak: float = field(default=0.0, init=False, repr=False)

    def on_start(self) -> None:
        super().on_start()
        self._peak = 0.0
        self.found = False

    def on_tick(self) -> ObservationStateValue | None:
        super().on_tick()
        change = self.force_change()
        if change is None:
            return ObservationStateValue.UNKNOWN
        self._peak = max(self._peak, change)
        if (
            self._peak > self.contact_threshold
            and change < self._peak - self.hole_drop
        ):
            self.found = True
            return ObservationStateValue.TRUE
        return ObservationStateValue.FALSE


# %% plan structure


@dataclass(repr=False, eq=False, kw_only=True)
class EndedWhenTrue(MonitoredCompositeNode):
    """
    Runs the monitored node until it succeeds or the monitor observes True, whichever
    comes first, and counts either as success. Its owner ends it, which interrupts the
    monitored node.

    Unlike :class:`~cramph.composites.StoppedWhenTrue`, the monitor firing is an
    expected way to finish, not a failure.
    """

    def wire_monitor(self) -> None:
        return None

    @property
    def inherent_fail_condition(self) -> Scalar:
        return logic_and(
            self.monitored_node.is_failed_or_interrupted,
            logic_not(self.monitor.last_observed_true),
        )

    def build_artifacts(self) -> NodeArtifacts:
        return NodeArtifacts(
            observation=trinary_if_cases(
                cases=[
                    (
                        trinary_logic_or(
                            self.monitor.last_observed_true,
                            self.monitored_node.is_succeeded,
                        ),
                        Scalar.const_true(),
                    )
                ],
                else_result=Scalar.const_trinary_unknown(),
            )
        )


@dataclass(eq=False, repr=False, kw_only=True)
class StartSearchHere(SucceedsOnObservingTrue, StatechartNode):
    """
    Sets the spiral of :attr:`place` around where the probe stopped.
    """

    place: SpiralPlaceAction

    def on_start(self) -> None:
        super().on_start()
        self.place.set_search_spiral_from_tool()

    def on_tick(self) -> ObservationStateValue | None:
        return ObservationStateValue.TRUE


@dataclass(eq=False, repr=False, kw_only=True)
class SetInsertionGoal(SucceedsOnObservingTrue, FailsOnObservingFalse, StatechartNode):
    """
    Sets where :attr:`place` pushes the part down to, and fails if the spiral ended
    without finding the hole.
    """

    place: SpiralPlaceAction
    hole_found: HoleFoundMonitor

    _ok: bool = field(default=False, init=False, repr=False)

    def on_start(self) -> None:
        super().on_start()
        self._ok = self.place.set_insertion_goal(hole_found=self.hole_found.found)

    def on_tick(self) -> ObservationStateValue | None:
        return ObservationStateValue.TRUE if self._ok else ObservationStateValue.FALSE


# %% the action


@dataclass(eq=False, repr=False, kw_only=True)
class SpiralPlaceAction(PlaceAction):
    """
    Puts down :attr:`graspable` like :class:`PlaceAction`, with a spiral instead of the
    straight move onto the goal. Spirals are in the world's horizontal plane around the
    goal, keeping the goal's orientation.

    Without force feedback (simulation): the tool center point starts
    :attr:`spiral_radius` off-centre and :attr:`spiral_height` above the goal and
    circles inwards while descending, ending on the goal.

    With :attr:`use_force_feedback` (real robot), measured against free air above the
    goal, every value averaged over the last :attr:`average_readings` readings, and
    every threshold about twice the sensor's precision of about ±5 N:

    1. probe: move slowly straight down onto the goal; if it gets there without
       touching anything, the peg is aligned and goes straight in;
    2. on contact (force change above :attr:`contact_threshold`): search with a spiral
       growing out to :attr:`spiral_radius`, at the contact height pressed
       :attr:`press_depth` further down;
    3. once the force drops by :attr:`hole_drop` (the peg slipped into the hole), push
       straight down from
       there to the goal's height; if the spiral ends without that, the place fails
       with the part still held;
    4. throughout, a force change above :attr:`force_limit` cancels the plan, part
       still held.
    """

    spiral_radius: float = 0.008
    """
    Radius of the outermost turn, in metres.
    """

    spiral_turns: float = 2.0
    """
    Number of full turns of the spiral.
    """

    spiral_height: float = 0.015
    """
    Without force feedback, how far above the goal the spiral starts, in metres.
    """

    spiral_waypoints: int = 16
    """
    Number of tool center point goals the spiral is made of.
    """

    spiral_cruise_linear_velocity: float | None = 0.02
    """
    Speed of the tool center point along the spiral and the final push, in m/s.
    """

    use_force_feedback: bool = False
    """
    Whether the wrist force-torque sensor guides the insertion. Leave it off in
    simulation, where no sensor publishes.
    """

    force_torque_topic: str | None = None
    """
    The WrenchStamped topic of the wrist sensor; None picks
    ``/<left|right>_arm/force_torque_sensor_broadcaster/wrench`` from :attr:`arm`.
    """

    probe_cruise_linear_velocity: float = 0.01
    """
    Speed of the probing move down, in m/s; slow, so contact is caught early.
    """

    press_depth: float = 0.001
    """
    How far below the contact height the search spiral presses, in metres.
    """

    contact_threshold: float = 10.0
    """
    Force change in newtons that counts as touching the surface; about twice the
    sensor's precision, so noise alone does not count as contact.
    """

    hole_drop: float = 8.0
    """
    The peg is in the hole once the force drops by this many newtons below the highest
    force seen while pressing.
    """

    force_limit: float = 30.0
    """
    Force change in newtons at which the plan is cancelled, with room above the
    pressing force. Check on the robot that the parts take it without damage.
    """

    average_readings: int = 5
    """
    Number of the latest force readings averaged into each value the monitors use.
    """

    aligned_tolerance: float = 0.002
    """
    A probe that stops within this distance above the goal, in metres, counts as
    having reached it.
    """

    _spiral_goals: list[Pose] | None = field(
        default=None,
        init=False,
        repr=False,
        metadata=JSONMetadata(serialize=True).as_dict(),
    )
    """
    The tool frame goals along the spiral.
    """

    _insertion_goal: Pose | None = field(
        default=None,
        init=False,
        repr=False,
        metadata=JSONMetadata(serialize=True).as_dict(),
    )
    """
    The goal of the probe and of the final push.
    """

    _world_T_goal: np.ndarray | None = field(default=None, init=False, repr=False)
    """
    The tool frame goal of the release in the world frame, known once this place
    starts.
    """

    _aligned: bool = field(default=False, init=False, repr=False)
    """
    Whether the probe reached the goal without touching anything.
    """

    # %% structure

    def create_steps(self) -> list[StatechartNode]:
        steps = super().create_steps()
        reference_frame = self.goal_pose.reference_frame
        self._spiral_goals = [
            self.create_variable_pose(
                name=f"spiral_{index}", reference_frame=reference_frame
            )
            for index in range(self.spiral_waypoints)
        ]
        self._insertion_goal = self.create_variable_pose(
            name="insertion", reference_frame=reference_frame
        )
        spiral = [
            self.tool_center_point_goal(
                target=goal,
                arm=self.arm,
                cruise_linear_velocity=self.spiral_cruise_linear_velocity,
            )
            for goal in self._spiral_goals
        ]
        # PlaceAction's steps: above the target, onto it, open while holding it there,
        # reattach, retract.
        above_target, onto_target, *release = steps

        if not self.use_force_feedback:
            return [above_target, *spiral, onto_target, *release]

        topic = self._force_torque_topic()
        force_limit = ForceAboveMonitor(
            topic_name=topic,
            threshold=self.force_limit,
            average_readings=self.average_readings,
        )
        contact = ForceAboveMonitor(
            topic_name=topic,
            threshold=self.contact_threshold,
            average_readings=self.average_readings,
            zero_source=force_limit,
        )
        hole_found = HoleFoundMonitor(
            topic_name=topic,
            contact_threshold=self.contact_threshold,
            hole_drop=self.hole_drop,
            average_readings=self.average_readings,
            zero_source=force_limit,
        )
        probe = self.tool_center_point_goal(
            target=self._insertion_goal,
            arm=self.arm,
            cruise_linear_velocity=self.probe_cruise_linear_velocity,
        )
        push_down = self.tool_center_point_goal(
            target=self._insertion_goal,
            arm=self.arm,
            cruise_linear_velocity=self.spiral_cruise_linear_velocity,
        )
        guarded_insertion = CancelledWhenTrue(
            monitor=force_limit,
            monitored_node=Sequence(
                nodes=[
                    EndedWhenTrue(monitor=contact, monitored_node=probe),
                    StartSearchHere(place=self),
                    EndedWhenTrue(
                        monitor=hole_found, monitored_node=Sequence(nodes=spiral)
                    ),
                    SetInsertionGoal(place=self, hole_found=hole_found),
                    push_down,
                ]
            ),
            exception=PlanCancelled(monitor=force_limit),
        )
        # PlaceAction opens the gripper while holding the goal; hold where the part
        # actually went in instead.
        open_in_place = Parallel(
            nodes=[
                self.gripper_goal_type.create_gripper_goal(
                    configuration=self.arm.end_effector.default_configuration(
                        GripperState.OPEN,
                        finger_velocity=self.max_release_opening_velocity,
                    )
                ),
                self.tool_center_point_goal(target=self._insertion_goal, arm=self.arm),
            ]
        )
        return [above_target, guarded_insertion, open_in_place, *release[1:]]

    def _force_torque_topic(self) -> str:
        if self.force_torque_topic is not None:
            return self.force_torque_topic
        side = "right" if "right" in str(self.arm.name).lower() else "left"
        return f"/{side}_arm/force_torque_sensor_broadcaster/wrench"

    @property
    def variable_poses(self) -> list[Pose]:
        extra = [*(self._spiral_goals or [])]
        if self._insertion_goal is not None:
            extra.append(self._insertion_goal)
        return [*super().variable_poses, *extra]

    # %% goals set at run time

    def on_start(self) -> None:
        """
        Differs from :meth:`PlaceAction.on_start` in also setting the spiral and
        insertion goals around the release goal.
        """
        super().on_start()
        end_effector = self.arm.end_effector
        grasp = GraspCandidate(
            self.graspable,
            end_effector.body_T_grasp(
                body=self.graspable.root,
                tool_P_grasp=end_effector.tool_P_grasp_when_closed,
            ),
        )
        place_sequence = self.grasp_pose_sequence(
            reference_T_grasp=grasp.moved_to(self.goal_pose),
            end_effector=end_effector,
            grasp_candidate=grasp,
        )
        self._world_T_goal = np.asarray(
            self.world.transform(place_sequence.grasp, self.world.root).to_np(),
            dtype=float,
        )
        self._aligned = False
        goal = self._world_T_goal[:3, 3]
        for spiral_goal, offset in zip(self._spiral_goals, self.converging_offsets()):
            self._set_world_goal(spiral_goal, goal + offset)
        self._set_world_goal(self._insertion_goal, goal)

    def set_search_spiral_from_tool(self) -> None:
        """
        Called once the probe stopped: aligned if it got to the goal, otherwise sets the
        search spiral around where it touched, pressed a little further down.
        """
        tool = self._tool_position()
        goal = self._world_T_goal[:3, 3]
        self._aligned = tool[2] - goal[2] < self.aligned_tolerance
        if self._aligned:
            # Nothing to search: every spiral goal is the goal, reached already.
            for spiral_goal in self._spiral_goals:
                self._set_world_goal(spiral_goal, goal)
            return
        centre = np.array([goal[0], goal[1], tool[2] - self.press_depth])
        for spiral_goal, offset in zip(self._spiral_goals, self.search_offsets()):
            self._set_world_goal(spiral_goal, centre + offset)

    def set_insertion_goal(self, *, hole_found: bool) -> bool:
        """
        :param hole_found: Whether the force showed the peg slip into the hole.
        :return: Whether there is somewhere to push down to: the goal if the probe was
            aligned, straight below the tool if the hole was found, nowhere otherwise.
        """
        goal = self._world_T_goal[:3, 3]
        if self._aligned:
            self._set_world_goal(self._insertion_goal, goal)
            return True
        if not hole_found:
            return False
        tool = self._tool_position()
        self._set_world_goal(self._insertion_goal, np.array([tool[0], tool[1], goal[2]]))
        return True

    def _tool_position(self) -> np.ndarray:
        return np.asarray(
            self.arm.end_effector.tool_frame.global_pose.to_np(), dtype=float
        )[:3, 3]

    def _set_world_goal(self, goal: Pose, position: np.ndarray) -> None:
        qx, qy, qz, qw = Rotation.from_matrix(self._world_T_goal[:3, :3]).as_quat()
        x, y, z = (float(v) for v in position)
        self.set_variable_pose(
            variable_pose=goal,
            value=Pose.from_xyz_quaternion(
                pos_x=x, pos_y=y, pos_z=z,
                quat_x=qx, quat_y=qy, quat_z=qz, quat_w=qw,
                reference_frame=self.world.root,
            ),
        )

    # %% spiral shapes

    def converging_offsets(self) -> list[np.ndarray]:
        """
        :return: Offsets from the goal of a spiral circling inwards while descending,
            from the outermost and highest point to the last one before the goal.
        """
        offsets = []
        for index in range(self.spiral_waypoints):
            progress = index / self.spiral_waypoints
            radius = self.spiral_radius * (1.0 - progress)
            angle = 2.0 * np.pi * self.spiral_turns * progress
            offsets.append(
                np.array(
                    [
                        radius * np.cos(angle),
                        radius * np.sin(angle),
                        self.spiral_height * (1.0 - progress),
                    ]
                )
            )
        return offsets

    def search_offsets(self) -> list[np.ndarray]:
        """
        :return: Offsets of a flat spiral growing from the centre out to
            :attr:`spiral_radius`, the nearest positions searched first.
        """
        offsets = []
        for index in range(1, self.spiral_waypoints + 1):
            progress = index / self.spiral_waypoints
            radius = self.spiral_radius * progress
            angle = 2.0 * np.pi * self.spiral_turns * progress
            offsets.append(
                np.array([radius * np.cos(angle), radius * np.sin(angle), 0.0])
            )
        return offsets