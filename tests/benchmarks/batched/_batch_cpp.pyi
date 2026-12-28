"""Benchmark-only C++ controls. Each timer stops before transferring its outputs to Python."""

from collections.abc import Sequence

import numpy as np
from numpy.typing import NDArray

from tesseract_robotics.collision import (
    ContactArrays,
    ContactRequest,
    ContactResultMap,
    ContactResultVector,
    ContactTestEach,
    ContinuousContactManager,
    DiscreteContactManager,
)
from tesseract_robotics.common import Isometry3d
from tesseract_robotics.environment import Environment
from tesseract_robotics.kinematics import KinematicGroup
from tesseract_robotics.task_composer import (
    TaskComposerContext,
    TaskComposerExecutor,
    TaskComposerNode,
)

type Matrix = NDArray[np.float64]

def forward(group: KinematicGroup, joints: Matrix, /) -> tuple[int, Matrix]: ...
def jacobian(group: KinematicGroup, joints: Matrix, /) -> tuple[int, Matrix]: ...
def inverse(
    group: KinematicGroup, poses: Matrix, seed: Matrix, /
) -> tuple[int, Matrix, NDArray[np.int64]]: ...
def inverse_seeded(
    group: KinematicGroup, poses: Matrix, seeds: Matrix, /
) -> tuple[int, Matrix, NDArray[np.int64]]: ...
def jacobian_at(group: KinematicGroup, joints: Matrix, point: Matrix, /) -> tuple[int, Matrix]: ...
def relative(group: KinematicGroup, joints: Matrix, /) -> tuple[int, Matrix]: ...
def relative_at(group: KinematicGroup, joints: Matrix, point: Matrix, /) -> tuple[int, Matrix]: ...
def environment_fk(
    env: Environment, group: KinematicGroup, joints: Matrix, /
) -> tuple[int, Matrix]: ...
def volumes(jacobians: Matrix, /) -> tuple[int, Matrix]: ...
def points(fixed: Isometry3d, xyz: Matrix, /) -> tuple[int, Matrix]: ...
def directions(fixed: Isometry3d, xyz: Matrix, /) -> tuple[int, Matrix]: ...
def compose(fixed: Isometry3d, poses: Matrix, /) -> tuple[int, Matrix]: ...
def precompose(fixed: Isometry3d, poses: Matrix, /) -> tuple[int, Matrix]: ...
def directions_each(poses: Matrix, xyz: Matrix, /) -> tuple[int, Matrix]: ...
def residual(poses: Matrix, /) -> tuple[int, Matrix]: ...
def determinant(poses: Matrix, /) -> tuple[int, Matrix]: ...
def norm(xyz: Matrix, /) -> tuple[int, Matrix]: ...

type Hits = tuple[int, ContactArrays, NDArray[np.int64]]

def update_discrete(
    manager: DiscreteContactManager, ids: Sequence[str], poses: Matrix, /
) -> int: ...
def update_continuous(
    manager: ContinuousContactManager, ids: Sequence[str], poses: Matrix, /
) -> int: ...
def pack_vector(results: ContactResultVector, /) -> tuple[int, ContactArrays]: ...
def pack_map(results: ContactResultMap, /) -> tuple[int, ContactArrays]: ...
def discrete(
    manager: DiscreteContactManager,
    ids: Sequence[str],
    poses: Matrix,
    request: ContactRequest,
    workers: int,
    full: bool,
    /,
) -> Hits: ...
def retained(
    handle: ContactTestEach,
    ids: Sequence[str],
    poses: Matrix,
    request: ContactRequest,
    full: bool,
    /,
) -> Hits: ...
def sweeps(
    manager: ContinuousContactManager,
    ids: Sequence[str],
    starts: Matrix,
    ends: Matrix,
    request: ContactRequest,
    workers: int,
    /,
) -> Hits: ...
def joint_contacts(
    env: Environment,
    manager: DiscreteContactManager,
    names: Sequence[str],
    q: Matrix,
    request: ContactRequest,
    workers: int,
    /,
) -> Hits: ...
def execute(
    executor: TaskComposerExecutor,
    tasks: list[TaskComposerNode],
    contexts: list[TaskComposerContext],
    /,
) -> tuple[int, list[TaskComposerContext]]: ...
def sample_discrete(
    radius_m: float, low: Matrix, high: Matrix, dims: NDArray[np.int32], /
) -> tuple[int, Matrix]: ...
def sample_lazy(
    radius_m: float, low: Matrix, high: Matrix, dims: NDArray[np.int32], /
) -> tuple[int, Matrix]: ...
