"""Python price of an OMPL path under the clearance example's objective (#362).

`path_cost` recomputes what `MultiOptimizationObjective(PathLength x 1, MaximizeMinClearance x w)`
gives a path, in OMPL 2.0.3's own order of operations (1.7.0's too):

    C = sum over motions i of [ d(x_{i-1}, x_i) + w * m_i ]
    m_i = min over j in 1..nd_i of clearance(interp(x_{i-1}, x_i, j / nd_i)), nd_i = ceil(d / LVS)
    clearance(x) = min(D, min over reported pairs of (distance - the pair's validity margin))

`x_0` is never priced (`MinimaxObjective::motionCost` skips `s1`). The clearance is
`StateCollisionValidator::clearance` (tesseract_planning `integ/ompl-362`): a CLOSEST test on the
group's active links with every margin raised by D. Nothing binds the C++ cost, so the price is
checked against it by a threshold flip (`ompl_cost_distribution.check_price_cross_check`).
"""

from __future__ import annotations

import importlib
import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from tesseract_robotics.collision import (
    ContactManagerConfig,
    ContactRequest,
    ContactResultMap,
    ContactResultVector,
    ContactTestType,
)
from tesseract_robotics.planning import Robot

example = importlib.import_module(
    "tesseract_robotics.examples.freespace_clearance_objective_example"
)

MANIPULATOR = "manipulator"
# The example's obstacles; a pair naming none of them is a robot or fixed-scene pair.
CUBE_LINKS = frozenset(f"cube_{i}" for i in range(len(example.CUBES)))
# OMPL's `MultiOptimizationObjective` weight of the length term.
LENGTH_WEIGHT = 1.0


class PathTooShortError(ValueError):
    """A path with fewer than two states has no motion to price."""


@dataclass(frozen=True)
class PathPrice:
    """A path's cost under the example's objective, and what made it.

    Attributes:
        length_rad: Joint-space length, the length term (rad).
        motions: Motion count, states - 1.
        mean_clearance_m: Mean of the per-motion minimum clearances m_i (m).
        min_clearance_m: Smallest m_i (m).
        saturated_share: Share of motions whose m_i is D: nothing within reach.
        non_cube_share: Share of motions whose m_i comes from a pair naming no cube.
        cost: C = L + w * sum(m_i) (rad).
    """

    length_rad: float
    motions: int
    mean_clearance_m: float
    min_clearance_m: float
    saturated_share: float
    non_cube_share: float
    cost: float


def _distance(a: Sequence[float], b: Sequence[float]) -> float:
    """`RealVectorStateSpace::distance`, summed in its order."""
    total = 0.0
    for x, y in zip(a, b, strict=True):
        diff = x - y
        total += diff * diff
    return math.sqrt(total)


def _extent(limits: np.ndarray) -> float:
    """`RealVectorStateSpace::getMaximumExtent` over the group's joint limits."""
    total = 0.0
    for low, high in limits:
        d = float(high) - float(low)
        total += d * d
    return math.sqrt(total)


def path_cost(
    robot: Robot,
    positions: Sequence[np.ndarray],
    *,
    clearance_distance_m: float,
    weight: float,
    margin_m: float,
    lvs_rad: float,
) -> PathPrice:
    """Price `positions` as the example's objective does.

    Args:
        robot: The robot whose environment holds the scene the path was planned in.
        positions: The path's joint states, start first.
        clearance_distance_m: D, the validator's clearance reach (m).
        weight: w, the clearance term's weight (rad/m).
        margin_m: The OMPL profile's default contact margin (m).
        lvs_rad: The profile's `longest_valid_segment_length` (rad).

    Raises:
        PathTooShortError: fewer than two states.
    """
    if len(positions) < 2:
        raise PathTooShortError(f"{len(positions)} states: no motion to price")
    env = robot.env
    group = env.getJointGroup(MANIPULATOR)
    link_ids = list(group.getActiveLinkIds())
    manager = env.getDiscreteContactManager()
    manager.setActiveCollisionObjects(link_ids)
    config = ContactManagerConfig()
    config.default_margin = margin_m
    manager.applyContactManagerConfig(config)
    validity_margin = manager.getCollisionMarginData()
    clearance_margin = manager.getCollisionMarginData()
    clearance_margin.incrementMargins(clearance_distance_m)
    manager.setCollisionMarginData(clearance_margin)
    request = ContactRequest(ContactTestType.CLOSEST)
    # OMPL: longestValidSegment_ = maxExtent * (length / maxExtent), as `processLongestValidSegment`
    # sets the fraction.
    extent = _extent(np.asarray(group.getLimits().joint_limits))
    segment = extent * (lvs_rad / extent)

    def clearance(state: list[float]) -> tuple[float, bool]:
        """The validator's clearance at `state`, and whether a cube pair set it."""
        transforms = group.calcFwdKin(np.asarray(state))
        manager.setCollisionObjectsTransform(link_ids, [transforms[link] for link in link_ids])
        contacts = ContactResultMap()
        manager.contactTest(contacts, request)
        flat = ContactResultVector()
        contacts.flattenMoveResults(flat)
        distance = clearance_distance_m
        cube = False
        for index in range(len(flat)):
            contact = flat[index]
            a, b = (str(link) for link in contact.link_ids)
            beyond = contact.distance - validity_margin.getCollisionMargin(a, b)
            if beyond < distance:
                distance = beyond
                cube = a in CUBE_LINKS or b in CUBE_LINKS
        return distance, cube

    states = [[float(v) for v in p] for p in positions]
    cost = 0.0  # Multi's initialCost: identityCost
    length = 0.0
    minima: list[float] = []
    non_cube = 0
    for s1, s2 in zip(states[:-1], states[1:]):
        d = _distance(s1, s2)
        nd = math.ceil(d / segment)
        worst, worst_cube = math.inf, False  # MaximizeMinClearance's identityCost
        for j in range(1, nd):
            t = float(j) / float(nd)
            value, by_cube = clearance([a + (b - a) * t for a, b in zip(s1, s2)])
            if worst > value:
                worst, worst_cube = value, by_cube
        value, by_cube = clearance(s2)
        if worst > value:
            worst, worst_cube = value, by_cube
        motion = 0.0 + LENGTH_WEIGHT * d  # Multi.motionCost from identityCost, components in order
        motion = motion + weight * worst
        cost = cost + motion  # base combineCosts
        length += d
        minima.append(worst)
        if worst < clearance_distance_m and not worst_cube:
            non_cube += 1
    motions = len(minima)
    return PathPrice(
        length_rad=length,
        motions=motions,
        mean_clearance_m=sum(minima) / motions,
        min_clearance_m=min(minima),
        saturated_share=sum(m >= clearance_distance_m for m in minima) / motions,
        non_cube_share=non_cube / motions,
        cost=cost + 0.0,  # terminalCost: identityCost
    )
