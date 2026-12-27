"""TrajOpt move profile for a hard start at a rail's travel limit."""

from collections.abc import Sequence

import numpy as np

from tesseract_robotics.common import JointId
from tesseract_robotics.motion_planners_trajopt import TrajOptDefaultMoveProfile

# SCO seeds a bound at a 1 mm inset. JointPosEqConstraint reports weight * error²,
# so a 0.1 mm rail error must reach the solver's default cnt_tolerance of 1e-4.
RAIL_WEIGHT = 1e4


class UnknownRailError(KeyError):
    """The requested rail is absent from the example's manipulator group."""


def rail_start_profile(
    joint_names: Sequence[str | JointId], rail: str
) -> TrajOptDefaultMoveProfile:
    """Scale only the named rail's equality in the initial state."""
    if rail not in joint_names:
        raise UnknownRailError(f"Unknown rail joint {rail!r}")
    move = TrajOptDefaultMoveProfile()
    weights = np.full(len(joint_names), move.joint_constraint_config.coeff.item())
    weights[joint_names.index(rail)] = RAIL_WEIGHT
    move.joint_constraint_config.coeff = weights
    return move
