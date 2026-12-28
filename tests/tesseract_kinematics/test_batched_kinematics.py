"""Batched FK, Jacobian and IK: each row is bitwise the single-sample call."""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_support_path
from tesseract_robotics.common import Isometry3d, NotRotationError
from tesseract_robotics.environment import Environment
from tesseract_robotics.kinematics import KinGroupIKInput

from ..tesseract_support_resource_locator import TesseractSupportResourceLocator

SAMPLES = 40
LINKS = ["tool0", "link_4", "base_link"]
WORKING_FRAME = "base_link"
TIP = "tool0"


@pytest.fixture(scope="module")
def env():
    environment = Environment()
    locator = TesseractSupportResourceLocator()
    urdf = Path(get_tesseract_support_path()) / "urdf"
    assert environment.init(urdf / "abb_irb2400.urdf", urdf / "abb_irb2400.srdf", locator)
    yield environment


@pytest.fixture(scope="module")
def group(env):
    return env.getKinematicGroup("manipulator")


@pytest.fixture(scope="module")
def qs(group):
    limits = group.getLimits().joint_limits
    rng = np.random.default_rng(469)
    # Inside the limits by 10 %: the IK round trip must not land on a limit.
    span = limits[:, 1] - limits[:, 0]
    return rng.uniform(
        limits[:, 0] + 0.1 * span, limits[:, 1] - 0.1 * span, size=(SAMPLES, group.numJoints())
    )


def test_fwd_kin_each_is_the_loop(group, qs):
    stack = group.calcFwdKin_each(qs, LINKS)
    assert stack.shape == (SAMPLES, len(LINKS), 4, 4)
    assert stack.dtype == np.float64
    for m, q in enumerate(qs):
        poses = group.calcFwdKin(q)
        for k, link in enumerate(LINKS):
            np.testing.assert_array_equal(stack[m, k], poses[link].matrix)


def test_fwd_kin_each_no_rows(group):
    assert group.calcFwdKin_each(np.empty((0, group.numJoints())), LINKS).shape == (
        0,
        len(LINKS),
        4,
        4,
    )


def test_fwd_kin_each_refuses_wrong_joint_count(group):
    with pytest.raises(ValueError, match="joint values"):
        group.calcFwdKin_each(np.zeros((3, group.numJoints() + 1)), LINKS)


def test_fwd_kin_each_refuses_unknown_link(group, qs):
    with pytest.raises(KeyError, match="no_such_link"):
        group.calcFwdKin_each(qs, ["tool0", "no_such_link"])


@pytest.mark.parametrize(
    "args",
    [
        (TIP,),
        (TIP, np.array([0.01, -0.02, 0.1])),
        ("link_2", TIP),
        ("link_2", TIP, np.array([0.01, -0.02, 0.1])),
    ],
    ids=["link", "link_point", "base_link", "base_link_point"],
)
def test_jacobian_each_is_the_loop(group, qs, args):
    stack = group.calcJacobian_each(qs, *args)
    assert stack.shape == (SAMPLES, 6, group.numJoints())
    for m, q in enumerate(qs):
        np.testing.assert_array_equal(stack[m], group.calcJacobian(q, *args))


def test_jacobian_each_refuses_wrong_joint_count(group):
    with pytest.raises(ValueError, match="joint values"):
        group.calcJacobian_each(np.zeros((2, group.numJoints() - 1)), TIP)


def test_jacobian_each_refuses_unknown_link(group, qs):
    with pytest.raises(KeyError, match="no_such_link"):
        group.calcJacobian_each(qs, "no_such_link", TIP)


def _loop_inv_kin(group, poses, seeds):
    return [
        group.calcInvKin(KinGroupIKInput(Isometry3d(pose), WORKING_FRAME, TIP), seed)
        for pose, seed in zip(poses, seeds, strict=True)
    ]


def _assert_csr_is(solutions, offsets, expected):
    assert offsets.shape == (len(expected) + 1,)
    assert offsets[0] == 0
    assert offsets[-1] == solutions.shape[0]
    for i, row in enumerate(expected):
        got = solutions[offsets[i] : offsets[i + 1]]
        assert got.shape[0] == len(row)
        for a, b in zip(got, row, strict=True):
            np.testing.assert_array_equal(a, b)


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("joint", [0, 5], ids=["base", "wrist"])
def test_inv_kin_rigid_tip_targets(group, qs, reverse, joint):
    seed = qs[0]
    fk = group.calcFwdKin(seed)
    link = KinGroupIKInput(fk["link_6"], WORKING_FRAME, "link_6")
    tool = KinGroupIKInput(fk[TIP], WORKING_FRAME, TIP)
    # The base moves the shared origin. The wrist changes only orientation.
    changed = seed.copy()
    changed[joint] = qs[1, joint]
    other = KinGroupIKInput(group.calcFwdKin(changed)[TIP], WORKING_FRAME, TIP)

    assert not np.array_equal(tool.pose.matrix, other.pose.matrix)
    assert len(group.calcInvKin(link, seed)) > 0
    assert len(group.calcInvKin(other, seed)) > 0
    assert len(group.calcInvKin([tool, link] if reverse else [link, tool], seed)) > 0
    assert len(group.calcInvKin([other, link] if reverse else [link, other], seed)) == 0


def test_inv_kin_each_one_seed_is_the_loop(group, qs):
    poses = group.calcFwdKin_each(qs, [TIP])[:, 0]
    seed = np.zeros(group.numJoints())
    solutions, offsets = group.calcInvKin_each(poses, WORKING_FRAME, TIP, seed)
    assert solutions.shape[1] == group.numJoints()
    _assert_csr_is(solutions, offsets, _loop_inv_kin(group, poses, [seed] * len(poses)))
    assert np.all(np.diff(offsets) > 0)  # every pose came from FK: reachable


def test_inv_kin_each_seed_per_pose_is_the_loop(group, qs):
    poses = group.calcFwdKin_each(qs, [TIP])[:, 0]
    solutions, offsets = group.calcInvKin_each(poses, WORKING_FRAME, TIP, qs)
    _assert_csr_is(solutions, offsets, _loop_inv_kin(group, poses, qs))


def test_inv_kin_each_unreachable_pose_has_no_solutions(group, qs):
    poses = group.calcFwdKin_each(qs[:3], [TIP])[:, 0].copy()
    poses[1, :3, 3] = [50.0, 0.0, 0.0]  # 50 m from the base: out of reach
    solutions, offsets = group.calcInvKin_each(
        poses, WORKING_FRAME, TIP, np.zeros(group.numJoints())
    )
    assert offsets[2] == offsets[1]
    assert offsets[1] > 0 and offsets[3] > offsets[2]
    assert solutions.shape[0] == offsets[-1]


def test_inv_kin_each_refuses_non_rigid_pose(group, qs):
    poses = group.calcFwdKin_each(qs[:3], [TIP])[:, 0].copy()
    poses[2, 0, 0] = 2.0
    with pytest.raises(NotRotationError, match=r"tip_link_poses\[2\]"):
        group.calcInvKin_each(poses, WORKING_FRAME, TIP, np.zeros(group.numJoints()))


def test_inv_kin_each_refuses_seed_count(group, qs):
    poses = group.calcFwdKin_each(qs[:3], [TIP])[:, 0]
    with pytest.raises(ValueError, match="seeds"):
        group.calcInvKin_each(poses, WORKING_FRAME, TIP, qs[:2])


def test_inv_kin_each_refuses_seed_length(group, qs):
    poses = group.calcFwdKin_each(qs[:3], [TIP])[:, 0]
    with pytest.raises(ValueError, match="joint values"):
        group.calcInvKin_each(poses, WORKING_FRAME, TIP, np.zeros(group.numJoints() + 1))


# The user guide splits rows across threads on one group; every call releases the GIL, so the
# chunks run concurrently in the same solver. Each must still be bitwise the serial result.
THREADS = 4


@pytest.mark.parametrize("op", ["fwd_kin", "jacobian", "inv_kin"])
def test_each_from_threads_on_one_group_is_serial(group, qs, op):
    poses = group.calcFwdKin_each(qs, [TIP])[:, 0]
    seed = np.zeros(group.numJoints())
    calls = {
        "fwd_kin": (lambda chunk: group.calcFwdKin_each(chunk, LINKS), qs),
        "jacobian": (lambda chunk: group.calcJacobian_each(chunk, "link_2", TIP), qs),
        "inv_kin": (lambda chunk: group.calcInvKin_each(chunk, WORKING_FRAME, TIP, seed)[0], poses),
    }
    call, rows = calls[op]
    rows = np.repeat(rows, 25, axis=0)  # 1000 rows: chunks long enough to overlap
    serial = call(rows)
    with ThreadPoolExecutor(THREADS) as pool:
        threaded = np.concatenate(list(pool.map(call, np.array_split(rows, THREADS))))
    np.testing.assert_array_equal(threaded, serial)
