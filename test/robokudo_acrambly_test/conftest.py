# %% Shared perception fixtures

"""
Reuse RoboKudo's ROS lifecycle, annotator state and shared world fixtures, and share a
controlled clock and a camera pose.
"""

from __future__ import annotations

import math

import pytest
from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix

from ..robokudo_test.conftest import (
    annotator_output_buffer,
    isolate_blackboard,
    node,
    other_process_node,
    ros_default,
    shared_world,
)
from .dataset.clocks import SteppedClock


# %% Controlled time


@pytest.fixture
def clock() -> SteppedClock:
    """
    A clock at a fixed time.
    """
    return SteppedClock()


# %% Camera placement


@pytest.fixture
def world_T_camera() -> HomogeneousTransformationMatrix:
    """
    A camera pose away from the world root, shifted along and turned about every axis.
    """
    return HomogeneousTransformationMatrix.from_xyz_rpy(
        x=0.4,
        y=-0.3,
        z=1.2,
        roll=-math.radians(100.0),
        pitch=math.radians(5.0),
        yaw=-math.radians(80.0),
    )
