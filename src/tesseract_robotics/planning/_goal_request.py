"""Inputs a trajectory alone cannot recover, retained only for an explicit goal check."""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import dataclass, field

from tesseract_robotics.command_language import CompositeInstruction, ProfileDictionary, moveFilter
from tesseract_robotics.common import Isometry3d, ManipulatorInfo
from tesseract_robotics.environment import Environment
from tesseract_robotics.motion_planners_trajopt import (
    TrajOptCompositeProfile,
    TrajOptDefaultMoveProfile,
    TrajOptMoveProfile,
)
from tesseract_robotics.planning._goal_profiles import (
    GoalProfile,
    capture_profile,
    goal_planner,
    same_goal_profile,
    single_move_family,
)
from tesseract_robotics.planning._tcp_offset import resolve_tcp_offset
from tesseract_robotics.planning.errors import GoalConfigurationError
from tesseract_robotics.planning.profile_types import PlannerLayout
from tesseract_robotics.planning.profiles.names import STANDARD_PROFILE_NAMES
from tesseract_robotics.scene_graph import SceneGraph
from tesseract_robotics.task_composer import TaskComposerNodeInfo


def _settings(
    profiles: ProfileDictionary, ns: str, key: int, name: str, descartes: tuple[int, str] | None
) -> GoalProfile:
    if profiles.hasProfile(key, ns, name):
        return capture_profile(profiles.getProfile(key, ns, name))
    # A composite-only dictionary or a Descartes-only CartesianPipeline leaves
    # the whole SCO move family at its native TrajOptMotionPlanner::createProblem
    # settings. A missing name within a configured family is ambiguous.
    entries = profiles.getAllProfileEntries()
    if (
        key == TrajOptMoveProfile.createKey()
        and name in STANDARD_PROFILE_NAMES
        and (
            profiles.hasProfileEntry(TrajOptCompositeProfile.createKey(), ns)
            or (descartes is not None and profiles.hasProfile(*descartes, name))
        )
        and not any(key in family for family in entries.values())
    ):
        return TrajOptDefaultMoveProfile()
    raise GoalConfigurationError(f"Unknown move profile {ns}/{name}")


def _profile_names(original: CompositeInstruction, ns: str) -> Iterator[tuple[int, str]]:
    """Resolve each named move setting once, retaining its first move for diagnostics."""
    seen: set[str] = set()
    for index, item in enumerate(original.flatten(moveFilter), 1):
        name = item.asMoveInstruction().getProfile(ns)
        if name not in seen:
            seen.add(name)
            yield index, name


def check_move_profile_names(
    original: CompositeInstruction,
    profiles: ProfileDictionary,
    planners: list[tuple[str, str, str]],
) -> None:
    """An infeasible solve must not hide a misspelled move profile."""
    family = single_move_family(planners)
    if family is None:
        # A hybrid's applicable settings depend on which planners actually ran.
        return
    ns, key = family
    for index, name in _profile_names(original, ns):
        if not profiles.hasProfile(key, ns, name):
            try:
                # Apply the same composite-only TrajOpt rule as a successful run.
                _settings(profiles, ns, key, name, None)
            except GoalConfigurationError as error:
                raise GoalConfigurationError(f"move {index}: {error}") from error


@dataclass(slots=True)
class PlanningScene:
    """Keep the live graph for identity and one independent state per plan or batch."""

    source: SceneGraph
    environment: Environment
    _tools: dict[tuple[str, ...], Isometry3d] = field(default_factory=dict)

    @classmethod
    def capture(cls, live: Environment) -> PlanningScene:
        # setState can move an external work frame without advancing the revision.
        return cls(live.getSceneGraph(), live.clone())

    def tool_offset(self, info: ManipulatorInfo) -> Isometry3d:
        """Resolve a named calibration once per effective frame in this submission."""
        requested = info.tcp_offset
        if isinstance(requested, Isometry3d):
            return requested
        # clone() retains live lookup callbacks. A callback can examine all five fields.
        key = (
            info.manipulator,
            info.manipulator_ik_solver,
            info.working_frame.name(),
            info.tcp_frame.name(),
            requested.name(),
        )
        if key not in self._tools:
            self._tools[key], _ = resolve_tcp_offset(self.environment, info)
        return self._tools[key]

    def for_check(self, live: Environment) -> PlanningScene:
        if (
            live.getSceneGraph() is not self.source
            or live.getRevision() != self.environment.getRevision()
        ):
            raise GoalConfigurationError("The planning scene has changed")
        return self


@dataclass(frozen=True)
class GoalRequest:
    original: CompositeInstruction
    scene: PlanningScene
    namespace: str
    profiles: dict[str, GoalProfile]
    descartes: tuple[int, str] | None

    @classmethod
    def capture(
        cls,
        original: CompositeInstruction,
        scene: PlanningScene,
        profiles: ProfileDictionary,
        infos: list[TaskComposerNodeInfo],
        layout: PlannerLayout,
    ) -> GoalRequest:
        ns, key, descartes = goal_planner(layout, infos)
        saved = {}
        for index, name in _profile_names(original, ns):
            try:
                saved[name] = _settings(profiles, ns, key, name, descartes)
            except GoalConfigurationError as error:
                raise GoalConfigurationError(f"move {index}: {error}") from error
        return cls(original, scene, ns, saved, descartes)

    def profile(self, name: str, explicit: ProfileDictionary | None) -> GoalProfile:
        profile = self.profiles.get(name)
        if profile is None:
            raise GoalConfigurationError(f"Unknown move profile {self.namespace}/{name}")
        if explicit is not None:
            key = profile.getKey()
            current = _settings(explicit, self.namespace, key, name, self.descartes)
            if not same_goal_profile(profile, current):
                raise GoalConfigurationError(
                    f"Profile {self.namespace}/{name} differs from the run"
                )
        return profile
