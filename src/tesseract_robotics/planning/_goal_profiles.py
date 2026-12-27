"""Identify the planner responsible for the final motion and its native move settings."""

from __future__ import annotations

from typing import Final

import numpy as np

from tesseract_robotics.command_language import Profile
from tesseract_robotics.motion_planners_descartes import (
    DescartesDefaultMoveProfileD,
    DescartesDefaultMoveProfileF,
    DescartesMoveProfileD,
    DescartesMoveProfileF,
)
from tesseract_robotics.motion_planners_ompl import OMPLMoveProfile, OMPLRealVectorMoveProfile
from tesseract_robotics.motion_planners_trajopt import TrajOptDefaultMoveProfile, TrajOptMoveProfile
from tesseract_robotics.motion_planners_trajopt_ifopt import (
    TrajOptIfoptDefaultMoveProfile,
    TrajOptIfoptMoveProfile,
)
from tesseract_robotics.planning.errors import GoalConfigurationError
from tesseract_robotics.task_composer import TaskComposerNodeInfo

type OptimizerProfile = TrajOptDefaultMoveProfile | TrajOptIfoptDefaultMoveProfile
type DescartesProfile = DescartesDefaultMoveProfileD | DescartesDefaultMoveProfileF
type GoalProfile = OptimizerProfile | DescartesProfile | OMPLRealVectorMoveProfile

_MOVE_KEYS: Final = {
    "TrajOptMotionPlannerTaskFactory": TrajOptMoveProfile.createKey(),
    "TrajOptIfoptMotionPlannerTaskFactory": TrajOptIfoptMoveProfile.createKey(),
    "OMPLMotionPlannerTaskFactory": OMPLMoveProfile.createKey(),
    "DescartesFMotionPlannerTaskFactory": DescartesMoveProfileF.createKey(),
    "DescartesDMotionPlannerTaskFactory": DescartesMoveProfileD.createKey(),
}


def single_move_family(planners: list[tuple[str, str, str]]) -> tuple[str, int] | None:
    """Resolve a sole non-seed family without guessing which graph branch will run."""
    families = {(ns, kind) for _, ns, kind in planners if kind != "SimpleMotionPlannerTaskFactory"}
    if len(families) != 1:
        return None
    ns, kind = next(iter(families))
    return (ns, _MOVE_KEYS[kind]) if kind in _MOVE_KEYS else None


def goal_planner(
    planners: list[tuple[str, str, str]], infos: list[TaskComposerNodeInfo]
) -> tuple[str, int, tuple[int, str] | None]:
    """Use the built namespace and factory of a planner that actually ran."""
    ran = {(info.name, info.ns) for info in infos if info.status_code == 1}
    active = {
        (ns, kind)
        for path, ns, kind in planners
        if (path.rsplit("/", 1)[-1], ns) in ran and kind != "SimpleMotionPlannerTaskFactory"
    }
    # The shipped hybrid graphs use OMPL or Descartes to seed the optimizer.
    optimizers = {(ns, kind) for ns, kind in active if kind.startswith("TrajOpt")}
    if any(kind not in _MOVE_KEYS for _, kind in active):
        raise GoalConfigurationError(f"Unknown motion planner in {sorted(active)}")
    final = optimizers or active
    if len(final) != 1:
        raise GoalConfigurationError(
            f"Cannot determine the final motion planner in {sorted(active)}"
        )
    ns, kind = next(iter(final))
    seeds = {
        (_MOVE_KEYS[factory], namespace)
        for namespace, factory in active - final
        if factory.startswith("Descartes")
    }
    return ns, _MOVE_KEYS[kind], next(iter(seeds)) if len(seeds) == 1 else None


def same_goal_profile(saved: GoalProfile, current: GoalProfile) -> bool:
    """Compare hard bounds and active axes even when native equality rounds them away."""
    if type(saved) is not type(current) or saved != current:
        return False
    if isinstance(saved, TrajOptDefaultMoveProfile | TrajOptIfoptDefaultMoveProfile) and isinstance(
        current, TrajOptDefaultMoveProfile | TrajOptIfoptDefaultMoveProfile
    ):
        return all(
            before.enabled == after.enabled
            and before.use_tolerance_override == after.use_tolerance_override
            and np.array_equal(before.lower_tolerance, after.lower_tolerance)
            and np.array_equal(before.upper_tolerance, after.upper_tolerance)
            and np.array_equal(before.coeff, after.coeff)
            for before, after in (
                (saved.joint_constraint_config, current.joint_constraint_config),
                (saved.cartesian_constraint_config, current.cartesian_constraint_config),
            )
        )
    if isinstance(
        saved, DescartesDefaultMoveProfileD | DescartesDefaultMoveProfileF
    ) and isinstance(current, DescartesDefaultMoveProfileD | DescartesDefaultMoveProfileF):
        return (
            saved.target_pose_fixed == current.target_pose_fixed
            and np.array_equal(saved.target_pose_sample_axis, current.target_pose_sample_axis)
            and saved.target_pose_sample_resolution == current.target_pose_sample_resolution
            and saved.target_pose_sample_min == current.target_pose_sample_min
            and saved.target_pose_sample_max == current.target_pose_sample_max
        )
    return True


def capture_profile(profile: Profile) -> GoalProfile:
    """Dictionary entries are shared. Save the settings that can change goal semantics."""
    if isinstance(profile, TrajOptDefaultMoveProfile):
        snapshot = TrajOptDefaultMoveProfile()
        snapshot.joint_constraint_config = profile.joint_constraint_config
        snapshot.cartesian_constraint_config = profile.cartesian_constraint_config
        snapshot.joint_cost_config = profile.joint_cost_config
        snapshot.cartesian_cost_config = profile.cartesian_cost_config
        return snapshot
    if isinstance(profile, TrajOptIfoptDefaultMoveProfile):
        ifopt = TrajOptIfoptDefaultMoveProfile()
        ifopt.joint_constraint_config = profile.joint_constraint_config
        ifopt.cartesian_constraint_config = profile.cartesian_constraint_config
        ifopt.joint_cost_config = profile.joint_cost_config
        ifopt.cartesian_cost_config = profile.cartesian_cost_config
        return ifopt
    if isinstance(profile, DescartesDefaultMoveProfileD | DescartesDefaultMoveProfileF):
        sample = type(profile)()
        for field, value in vars(type(profile)).items():
            if isinstance(value, property):
                setattr(sample, field, getattr(profile, field))
        return sample
    if isinstance(profile, OMPLRealVectorMoveProfile):
        # OMPL's solver and collision settings do not change the requested goal.
        return profile
    raise GoalConfigurationError(f"Unsupported move profile {type(profile).__name__}")
