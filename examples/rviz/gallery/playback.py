"""Sample a multi-environment demonstration without changing the planner's state."""

from dataclasses import dataclass
from math import isfinite
from typing import NewType

import numpy as np
from scenes import Scene
from tesseract_robotics.environment import Environment
from tesseract_robotics.state_solver import SceneState
from tesseract_robotics.viewer import Trajectory
from tesseract_robotics.viewer.errors import StaleSceneError, TrajectoryShapeError

Seconds = NewType("Seconds", float)


class InvalidPlaybackTime(Exception):
    """The requested time lies outside the planned motion."""


@dataclass
class Phase:
    start: Seconds
    env: Environment
    path: Trajectory


@dataclass
class Timeline:
    """Each phase owns its kinematic tree. All phases share the visible geometry."""

    scene: Scene
    phases: list[Phase]
    duration: Seconds

    @classmethod
    def build(cls, scene: Scene) -> "Timeline":
        links = set(scene.env.getState().link_transforms)
        phases: list[Phase] = []
        start = Seconds(0)
        for recording in scene.phases:
            if set(recording.env.getState().link_transforms) != links:
                raise StaleSceneError("phase and displayed environment have different links")
            source = recording.trajectory
            path = source if isinstance(source, Trajectory) else Trajectory.from_composite(source)
            if not np.isfinite(path.times_s).all() or not np.isfinite(path.positions).all():
                raise TrajectoryShapeError("nonfinite joint position or playback time")
            if path.times_s[0] < 0 or len(set(path.joint_names)) != len(path.joint_names):
                raise TrajectoryShapeError("negative start time or duplicate joint name")
            phases.append(Phase(start, recording.env, path))
            start = Seconds(start + path.duration_s)
        return cls(scene, phases, start)

    def state_at(self, at: Seconds) -> SceneState:
        return self.sample(at)[1]

    def sample(self, at: Seconds) -> tuple[Environment, SceneState]:
        """At a shared instant, use the new attachment and its first waypoint."""
        if not 0 <= at <= self.duration or not isfinite(at):
            raise InvalidPlaybackTime(f"{at} s outside [0, {self.duration}] s")
        for phase in reversed(self.phases):
            if at >= phase.start:
                path = phase.path
                state = phase.env.getState(list(path.joint_names), path.sample(at - phase.start))
                return phase.env, state
        return self.scene.env, self.scene.env.getState()
