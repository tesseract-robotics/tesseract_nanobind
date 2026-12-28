"""Discrete states, independent sweeps and the high-level joint-space query."""

from collections.abc import Callable, Iterator
from functools import partial
from itertools import pairwise

import _batch_cpp as cpp
import numpy as np
from numpy.typing import NDArray

from tesseract_robotics import get_tesseract_support_path
from tesseract_robotics.collision import (
    ContactArrays,
    ContactManagersPluginFactory,
    ContactRequest,
    ContactResultMap,
    ContactTestEach,
    ContactTestType,
    ContinuousContactManager,
    DiscreteContactManager,
)
from tesseract_robotics.common import GeneralResourceLocator, Isometry3d
from tesseract_robotics.geometry import Sphere
from tesseract_robotics.planning.collision import _canonical_contacts

from ..plan_each_cases import BLOCKED, CLEAR, make_scene
from .timing import Calls, Case, PoseStack, Sample, wall_time

type Manager = DiscreteContactManager | ContinuousContactManager
type Offsets = NDArray[np.int64]
type TrackPoses = np.ndarray[tuple[int, int, int, int], np.dtype[np.float64]]
STATES = 256  # Four times the 64-row serial cutoff, with eight work chunks per worker.
WORKERS = (1, 4)
TRACKS = 8
IDS = [f"probe_{i}" for i in range(TRACKS)]
PROBE_RADIUS_M = 0.05
FIXTURE_RADIUS_M = 0.10
HEIGHT_M = 0.125  # Offset the tracks to avoid coincident sphere centres.
PITCH_M = 1.0  # More than a pair of diameters, so only same-track pairs can touch.
TRAVEL_M = 0.35
SEED = 560
FIELDS = (
    "distance",
    "normal",
    "nearest_points",
    "nearest_points_local",
    "transform",
    "type_id",
    "shape_id",
    "subshape_id",
    "single_contact_point",
    "cc_time",
    "cc_type",
    "cc_transform",
    "link_index",
)


def _tracks(manager: Manager) -> None:
    for i, probe in enumerate(IDS):
        fixture = f"fixture_{i}"
        for name, radius in ((probe, PROBE_RADIUS_M), (fixture, FIXTURE_RADIUS_M)):
            if not manager.addCollisionObject(name, i, [Sphere(radius)], [Isometry3d()]):
                raise AssertionError(f"Could not add {name} to the contact benchmark")
            pose = np.eye(4)
            pose[1, 3] = i * PITCH_M
            manager.setCollisionObjectsTransform(name, Isometry3d(pose))
    manager.setActiveCollisionObjects(IDS)
    manager.setDefaultCollisionMargin(0.0)


def _poses(rng: np.random.Generator) -> TrackPoses:
    poses = np.tile(np.eye(4), (STATES, TRACKS, 1, 1))
    poses[:, :, 0, 3] = rng.uniform(-TRAVEL_M, TRAVEL_M, (STATES, TRACKS))
    poses[:, :, 1, 3] = np.arange(TRACKS) * PITCH_M
    poses[:, :, 2, 3] = HEIGHT_M
    return poses


def _equal(left: ContactArrays, right: ContactArrays) -> None:
    assert left.links == right.links
    for field in FIELDS:
        np.testing.assert_array_equal(getattr(left, field), getattr(right, field), err_msg=field)


def _updates(manager: Manager, poses: PoseStack, native: Callable[[], int]) -> Calls:
    def scalar() -> None:
        for name, pose in zip(IDS, poses, strict=True):
            manager.setCollisionObjectsTransform(name, Isometry3d(pose))

    batch = partial(manager.setCollisionObjectsTransform, IDS, poses)
    prior = poses.copy()
    prior[:, 0, 3] -= TRAVEL_M

    def moved(call: Sample) -> Sample:
        # Start each interval from the same distinct poses so no path can time a no-op.
        def sample() -> int:
            manager.setCollisionObjectsTransform(IDS, prior)
            return call()

        return sample

    calls = (moved(wall_time(scalar)), moved(wall_time(batch)), moved(native))
    for call in calls:
        call()
        for name, pose in zip(IDS, poses, strict=True):
            np.testing.assert_array_equal(manager.getCollisionObjectsTransform(name).matrix, pose)
    return calls


def _queries(
    loop: Callable[[], list[ContactArrays]],
    batch: Callable[[], tuple[ContactArrays, Offsets]],
    native: Callable[[], tuple[int, ContactArrays, Offsets]],
) -> Calls:
    """Check all columns against C++ and recover each input row against the scalar manager."""
    hits, offsets = batch()
    _, expected, bounds = native()
    _equal(hits, expected)
    np.testing.assert_array_equal(offsets, bounds)
    rows = loop()
    np.testing.assert_array_equal(offsets, np.cumsum([0, *(len(row.distance) for row in rows)]))
    assert 0 < offsets[-1] < len(rows) * TRACKS
    names = [link.name() for link in hits.links]
    for row, (start, stop) in zip(rows, pairwise(offsets.tolist()), strict=True):
        reference = _canonical_contacts(row, [link.name() for link in row.links])
        assert _canonical_contacts(hits, names, start, stop) == reference
    return wall_time(loop), wall_time(batch), lambda: native()[0]


def _joints(workers: int) -> Calls:
    robot = make_scene()
    q = np.linspace(CLEAR[0][0].positions, BLOCKED[1].positions, STATES)
    names = robot.get_joint_names("manipulator")
    manager = robot.env.getDiscreteContactManager()
    request = ContactRequest(ContactTestType.ALL)
    links = manager.getCollisionObjects()

    def prepared() -> tuple[ContactArrays, Offsets]:
        transforms = robot.env.link_transforms_batch(names, q, links)
        return manager.contactTest_each(links, transforms, request, threads=workers)

    batch = partial(robot.contacts_each, q, joint_names=names, threads=workers)
    native = partial(cpp.joint_contacts, robot.env, manager, names, q, request, workers)

    def loop() -> object:
        return tuple(robot.contacts(row, names) for row in q)

    _, hits, offsets = native()
    packed, bounds = prepared()
    _equal(hits, packed)
    np.testing.assert_array_equal(offsets, bounds)
    labels = [link.name() for link in hits.links]
    reference = tuple(
        _canonical_contacts(hits, labels, i, j) for i, j in pairwise(offsets.tolist())
    )
    assert not reference[0] and reference[-1]
    assert batch() == loop() == reference
    return wall_time(loop), wall_time(batch), wall_time(prepared), lambda: native()[0]


def contacts() -> Iterator[tuple[int, Case]]:
    config = get_tesseract_support_path() / "urdf" / "contact_manager_plugins.yaml"
    factory = ContactManagersPluginFactory(config, GeneralResourceLocator())
    discrete = factory.createDiscreteContactManager(
        factory.getDefaultDiscreteContactManagerPlugin()
    )
    continuous = factory.createContinuousContactManager(
        factory.getDefaultContinuousContactManagerPlugin()
    )
    _tracks(discrete)
    _tracks(continuous)
    rng = np.random.default_rng(SEED)
    starts, ends = _poses(rng), _poses(rng)
    request = ContactRequest(ContactTestType.ALL)

    def states() -> list[ContactArrays]:
        rows = []
        for poses in starts:
            discrete.setCollisionObjectsTransform(IDS, poses)
            results = ContactResultMap()
            discrete.contactTest(results, request)
            rows.append(results.to_arrays())
        return rows

    def sweeps() -> list[ContactArrays]:
        rows = []
        for start, end in zip(starts, ends, strict=True):
            continuous.setCollisionObjectsTransform(
                IDS, [Isometry3d(p) for p in start], [Isometry3d(p) for p in end]
            )
            results = ContactResultMap()
            continuous.contactTest(results, request)
            rows.append(results.to_arrays())
        return rows

    yield (
        TRACKS,
        (
            "DiscreteContactManager.setCollisionObjectsTransform",
            _updates(discrete, starts[0], partial(cpp.update_discrete, discrete, IDS, starts[0])),
        ),
    )
    yield (
        TRACKS,
        (
            "ContinuousContactManager.setCollisionObjectsTransform",
            _updates(
                continuous, starts[0], partial(cpp.update_continuous, continuous, IDS, starts[0])
            ),
        ),
    )

    # Pool genuine hits from the same scene. Both conversions preserve container order.
    pooled = ContactResultMap()
    for poses in starts:
        discrete.setCollisionObjectsTransform(IDS, poses)
        results = ContactResultMap()
        discrete.contactTest(results, request)
        for key, values in results:
            pooled.addContactResult(key, values)
    vector = pooled.flattenCopyResults()
    assert len(vector) > 0
    _equal(vector.to_arrays(), pooled.to_arrays())
    _equal(cpp.pack_vector(vector)[1], vector.to_arrays())
    _equal(cpp.pack_map(pooled)[1], pooled.to_arrays())
    yield (
        len(vector),
        (
            "ContactResultMap.to_arrays",
            (wall_time(pooled.to_arrays), lambda: cpp.pack_map(pooled)[0]),
        ),
    )
    yield (
        len(vector),
        (
            "ContactResultVector.to_arrays",
            (wall_time(vector.to_arrays), lambda: cpp.pack_vector(vector)[0]),
        ),
    )

    for workers in WORKERS:
        worker_label = "1 worker" if workers == 1 else f"{workers} workers"
        handle = ContactTestEach(discrete, threads=workers)
        for full in (False, True):
            label = f"{worker_label}, {'full' if full else 'compact'}"
            yield (
                STATES,
                (
                    f"DiscreteContactManager.contactTest_each · {label}",
                    _queries(
                        states,
                        partial(
                            discrete.contactTest_each,
                            IDS,
                            starts,
                            request,
                            threads=workers,
                            full=full,
                        ),
                        partial(cpp.discrete, discrete, IDS, starts, request, workers, full),
                    ),
                ),
            )
            yield (
                STATES,
                (
                    f"ContactTestEach.run · {label}",
                    _queries(
                        states,
                        partial(handle.run, IDS, starts, request, full=full),
                        partial(cpp.retained, handle, IDS, starts, request, full),
                    ),
                ),
            )
        yield (
            STATES,
            (
                f"ContinuousContactManager.contactTest_each · {worker_label}",
                _queries(
                    sweeps,
                    partial(
                        continuous.contactTest_each, IDS, starts, ends, request, threads=workers
                    ),
                    partial(cpp.sweeps, continuous, IDS, starts, ends, request, workers),
                ),
            ),
        )
        yield STATES, (f"Robot.contacts_each · {worker_label}", _joints(workers))
