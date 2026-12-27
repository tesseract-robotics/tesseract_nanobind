"""tesseract_kinematics Python bindings"""

from collections.abc import Mapping, Sequence
import os
from typing import Annotated, overload

import numpy
from numpy.typing import NDArray

import tesseract_robotics.common
import tesseract_robotics.scene_graph
import tesseract_robotics.state_solver


class URParameters:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, d1: float, a2: float, a3: float, d4: float, d5: float, d6: float) -> None: ...

    @property
    def d1(self) -> float: ...

    @d1.setter
    def d1(self, arg: float, /) -> None: ...

    @property
    def a2(self) -> float: ...

    @a2.setter
    def a2(self, arg: float, /) -> None: ...

    @property
    def a3(self) -> float: ...

    @a3.setter
    def a3(self, arg: float, /) -> None: ...

    @property
    def d4(self) -> float: ...

    @d4.setter
    def d4(self, arg: float, /) -> None: ...

    @property
    def d5(self) -> float: ...

    @d5.setter
    def d5(self, arg: float, /) -> None: ...

    @property
    def d6(self) -> float: ...

    @d6.setter
    def d6(self, arg: float, /) -> None: ...

UR10Parameters: URParameters = ...

UR5Parameters: URParameters = ...

UR3Parameters: URParameters = ...

UR10eParameters: URParameters = ...

UR5eParameters: URParameters = ...

UR3eParameters: URParameters = ...

class KinGroupIKInput:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, pose: tesseract_robotics.common.Isometry3d, working_frame: tesseract_robotics.common.LinkId | str, tip_link_id: tesseract_robotics.common.LinkId | str) -> None: ...

    @property
    def pose(self) -> tesseract_robotics.common.Isometry3d: ...

    @pose.setter
    def pose(self, arg: tesseract_robotics.common.Isometry3d, /) -> None: ...

    @property
    def working_frame(self) -> tesseract_robotics.common.LinkId: ...

    @working_frame.setter
    def working_frame(self, arg: tesseract_robotics.common.LinkId | str, /) -> None: ...

    @property
    def tip_link_id(self) -> tesseract_robotics.common.LinkId: ...

    @tip_link_id.setter
    def tip_link_id(self, arg: tesseract_robotics.common.LinkId | str, /) -> None: ...

class KinGroupIKInputs:
    def __init__(self) -> None: ...

    def __len__(self) -> int: ...

    def __getitem__(self, arg: int, /) -> KinGroupIKInput: ...

    def append(self, arg: KinGroupIKInput, /) -> None: ...

    def clear(self) -> None: ...

class ForwardKinematics:
    def calcFwdKin(self, joint_angles: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> dict[str, tesseract_robotics.common.Isometry3d]: ...

    def calcJacobian(self, joint_angles: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], link_id: tesseract_robotics.common.LinkId | str) -> Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='F')]: ...

    def getBaseLinkId(self) -> tesseract_robotics.common.LinkId: ...

    def getJointIds(self) -> list[tesseract_robotics.common.JointId]: ...

    def getTipLinkIds(self) -> list[tesseract_robotics.common.LinkId]: ...

    def numJoints(self) -> int: ...

    def getSolverName(self) -> str: ...

    def clone(self) -> ForwardKinematics:
        """An independent copy; it keeps this object alive (gh-72)."""

class InverseKinematics:
    def calcInvKin(self, tip_link_poses: Mapping[tesseract_robotics.common.LinkId, tesseract_robotics.common.Isometry3d] | Mapping[str, tesseract_robotics.common.Isometry3d], seed: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> list[Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]]: ...

    def getJointIds(self) -> list[tesseract_robotics.common.JointId]: ...

    def numJoints(self) -> int: ...

    def getBaseLinkId(self) -> tesseract_robotics.common.LinkId: ...

    def getWorkingFrame(self) -> tesseract_robotics.common.LinkId: ...

    def getTipLinkIds(self) -> list[tesseract_robotics.common.LinkId]: ...

    def getSolverName(self) -> str: ...

    def clone(self) -> InverseKinematics:
        """An independent copy; it keeps this object alive (gh-72)."""

class JointGroup:
    def __init__(self, name: str, joint_ids: Sequence[tesseract_robotics.common.JointId | str], scene_graph: tesseract_robotics.scene_graph.SceneGraph, scene_state: tesseract_robotics.state_solver.SceneState) -> None: ...

    def calcFwdKin(self, joint_angles: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> dict[str, tesseract_robotics.common.Isometry3d]: ...

    @overload
    def calcJacobian(self, joint_angles: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], link_id: tesseract_robotics.common.LinkId | str) -> Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='F')]: ...

    @overload
    def calcJacobian(self, joint_angles: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], link_id: tesseract_robotics.common.LinkId | str, link_point: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='F')]: ...

    @overload
    def calcJacobian(self, joint_angles: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], base_link_id: tesseract_robotics.common.LinkId | str, link_id: tesseract_robotics.common.LinkId | str) -> Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='F')]: ...

    @overload
    def calcJacobian(self, joint_angles: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], base_link_id: tesseract_robotics.common.LinkId | str, link_id: tesseract_robotics.common.LinkId | str, link_point: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='F')]: ...

    def getJointIds(self) -> list[tesseract_robotics.common.JointId]: ...

    def getLinkIds(self) -> list[tesseract_robotics.common.LinkId]: ...

    def getActiveLinkIds(self) -> list[tesseract_robotics.common.LinkId]: ...

    def getStaticLinkIds(self) -> list[tesseract_robotics.common.LinkId]: ...

    def isActiveLinkId(self, link_id: tesseract_robotics.common.LinkId | str) -> bool: ...

    def hasLinkId(self, link_id: tesseract_robotics.common.LinkId | str) -> bool: ...

    def getLimits(self) -> tesseract_robotics.common.KinematicLimits: ...

    def setLimits(self, limits: tesseract_robotics.common.KinematicLimits) -> None: ...

    def getRedundancyCapableJointIndices(self) -> list[int]: ...

    def numJoints(self) -> int: ...

    def getBaseLinkId(self) -> tesseract_robotics.common.LinkId: ...

    def getName(self) -> str: ...

    def checkJoints(self, vec: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> bool: ...

    def calcFwdKin_each(self, joint_angles: Annotated[NDArray[numpy.float64], dict(shape=(None, None), writable=False)] | Sequence[Sequence[float]], link_ids: Sequence[tesseract_robotics.common.LinkId | str], *, threads: int | None = None) -> Annotated[NDArray[numpy.float64], dict(shape=(None, None, 4, 4), order='C')]:
        """
        Forward kinematics at each row of joint_angles: the poses of link_ids, stacked.

        Entry [m, k] is bitwise calcFwdKin(joint_angles[m])[link_ids[k]].matrix. Releases the GIL
        while computing.

        Args:
            joint_angles: (M, N) float64, one configuration per row in group joint order.
            link_ids: The L links to report (LinkId or str).
            threads: Maximum workers, 1 to 1024. None (default) uses all usable CPUs.

        Returns:
            (M, L, 4, 4) float64 poses in the group's base frame (translation in m).

        Raises:
            ValueError: N is not the group's joint count.
            KeyError: a link is not in the group.
        """

    @overload
    def calcJacobian_each(self, joint_angles: Annotated[NDArray[numpy.float64], dict(shape=(None, None), writable=False)] | Sequence[Sequence[float]], link_id: tesseract_robotics.common.LinkId | str, *, threads: int | None = None) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 6, None), order='C')]: ...

    @overload
    def calcJacobian_each(self, joint_angles: Annotated[NDArray[numpy.float64], dict(shape=(None, None), writable=False)] | Sequence[Sequence[float]], link_id: tesseract_robotics.common.LinkId | str, link_point: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], *, threads: int | None = None) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 6, None), order='C')]: ...

    @overload
    def calcJacobian_each(self, joint_angles: Annotated[NDArray[numpy.float64], dict(shape=(None, None), writable=False)] | Sequence[Sequence[float]], base_link_id: tesseract_robotics.common.LinkId | str, link_id: tesseract_robotics.common.LinkId | str, *, threads: int | None = None) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 6, None), order='C')]: ...

    @overload
    def calcJacobian_each(self, joint_angles: Annotated[NDArray[numpy.float64], dict(shape=(None, None), writable=False)] | Sequence[Sequence[float]], base_link_id: tesseract_robotics.common.LinkId | str, link_id: tesseract_robotics.common.LinkId | str, link_point: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], *, threads: int | None = None) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 6, None), order='C')]:
        """
        Jacobian at each row of joint_angles, stacked.

        Row m is bitwise calcJacobian(joint_angles[m], ...) with the same trailing arguments, for
        each of its four forms: (link_id), (link_id, link_point), (base_link_id, link_id) and
        (base_link_id, link_id, link_point). Releases the GIL while computing.

        Args:
            joint_angles: (M, N) float64, one configuration per row in group joint order.
            threads: Maximum workers, 1 to 1024. None (default) uses all usable CPUs.

        Returns:
            (M, 6, N) float64 jacobians, linear rows 0-2 over angular rows 3-5.

        Raises:
            ValueError: N is not the group's joint count.
            KeyError: a link is not in the group.
        """

class KinematicGroup(JointGroup):
    def __init__(self, name: str, joint_ids: Sequence[tesseract_robotics.common.JointId | str], inv_kin: InverseKinematics, scene_graph: tesseract_robotics.scene_graph.SceneGraph, scene_state: tesseract_robotics.state_solver.SceneState) -> None: ...

    @overload
    def calcInvKin(self, tip_link_poses: KinGroupIKInputs, seed: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> list[Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]]: ...

    @overload
    def calcInvKin(self, tip_link_pose: KinGroupIKInput, seed: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> list[Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]]: ...

    @overload
    def calcInvKin(self, tip_link_poses: Sequence[KinGroupIKInput], seed: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> list[Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]]: ...

    def getAllValidWorkingFrames(self) -> list[tesseract_robotics.common.LinkId]: ...

    def getAllPossibleTipLinkIds(self) -> list[tesseract_robotics.common.LinkId]: ...

    def getInverseKinematics(self) -> InverseKinematics: ...

    @overload
    def calcInvKin_each(self, tip_link_poses: Annotated[NDArray[numpy.float64], dict(shape=(None, 4, 4), order='C', writable=False)], working_frame: tesseract_robotics.common.LinkId | str, tip_link_id: tesseract_robotics.common.LinkId | str, seed: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], *, threads: int | None = None) -> tuple[Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='C')], Annotated[NDArray[numpy.int64], dict(shape=(None,), order='C')]]: ...

    @overload
    def calcInvKin_each(self, tip_link_poses: Annotated[NDArray[numpy.float64], dict(shape=(None, 4, 4), order='C', writable=False)], working_frame: tesseract_robotics.common.LinkId | str, tip_link_id: tesseract_robotics.common.LinkId | str, seed: Annotated[NDArray[numpy.float64], dict(shape=(None, None), writable=False)] | Sequence[Sequence[float]], *, threads: int | None = None) -> tuple[Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='C')], Annotated[NDArray[numpy.int64], dict(shape=(None,), order='C')]]:
        """
        Inverse kinematics of each pose of a stack, all solutions in one array.

        Pose i's solutions are rows offsets[i]:offsets[i + 1] of solutions, in the order and with
        the values calcInvKin(KinGroupIKInput(Isometry3d(tip_link_poses[i]), working_frame,
        tip_link_id), seed) returns them; a pose with none has offsets[i] == offsets[i + 1].
        np.split(solutions, offsets[1:-1]) gives the per-pose list. Releases the GIL while solving.

        Args:
            tip_link_poses: (M, 4, 4) float64 target poses of tip_link_id in working_frame
                (translation in m). A C-contiguous float64 array is read in place; any other layout
                or dtype is converted first.
            working_frame: The frame the poses are given in (LinkId or str).
            tip_link_id: The link the poses place (LinkId or str).
            seed: (N,) seed for every pose, or (M, N) one seed per pose.
            threads: Maximum workers, 1 to 1024. None (default) uses all usable CPUs.

        Returns:
            (solutions, offsets): the (S, N) solutions in group joint order and the (M + 1,) int64
            offsets, offsets[0] == 0 and offsets[M] == S.

        Raises:
            NotRotationError: tip_link_poses[i] is not a rigid transform, as Isometry3d(matrix)
                refuses it; the message names i. Nothing is solved.
            ValueError: a seed's length is not the group's joint count, or (M, N) seeds have a row
                count other than M.
        """

class KinematicsPluginFactory:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, config_path: os.PathLike, locator: tesseract_robotics.common.ResourceLocator) -> None: ...

    @overload
    def __init__(self, config: str, locator: tesseract_robotics.common.ResourceLocator) -> None: ...

    def addSearchPath(self, path: str) -> None: ...

    def getSearchPaths(self) -> list[str]: ...

    def addSearchLibrary(self, library_name: str) -> None: ...

    def getSearchLibraries(self) -> list[str]: ...

    def addFwdKinPlugin(self, group_name: str, solver_name: str, plugin_info: tesseract_robotics.common.PluginInfo) -> None: ...

    def getFwdKinPlugins(self) -> dict[str, tesseract_robotics.common.PluginInfoContainer]: ...

    def removeFwdKinPlugin(self, group_name: str, solver_name: str) -> None:
        """
        Remove a forward kinematics solver from a group.

        Raises:
            KeyError: the group or the solver is unknown.
            KinematicsPluginRemovalError: it is the group's last solver.
        """

    def setDefaultFwdKinPlugin(self, group_name: str, solver_name: str) -> None:
        """
        Set a group's default forward kinematics solver.

        Raises:
            KeyError: the group or the solver is unknown.
        """

    def getDefaultFwdKinPlugin(self, group_name: str) -> str: ...

    def addInvKinPlugin(self, group_name: str, solver_name: str, plugin_info: tesseract_robotics.common.PluginInfo) -> None: ...

    def getInvKinPlugins(self) -> dict[str, tesseract_robotics.common.PluginInfoContainer]: ...

    def removeInvKinPlugin(self, group_name: str, solver_name: str) -> None:
        """
        Remove an inverse kinematics solver from a group.

        Raises:
            KeyError: the group or the solver is unknown.
            KinematicsPluginRemovalError: it is the group's last solver.
        """

    def setDefaultInvKinPlugin(self, group_name: str, solver_name: str) -> None:
        """
        Set a group's default inverse kinematics solver.

        Raises:
            KeyError: the group or the solver is unknown.
        """

    def getDefaultInvKinPlugin(self, group_name: str) -> str: ...

    @overload
    def createFwdKin(self, group_name: str, solver_name: str, scene_graph: tesseract_robotics.scene_graph.SceneGraph, scene_state: tesseract_robotics.state_solver.SceneState) -> ForwardKinematics: ...

    @overload
    def createFwdKin(self, solver_name: str, plugin_info: tesseract_robotics.common.PluginInfo, scene_graph: tesseract_robotics.scene_graph.SceneGraph, scene_state: tesseract_robotics.state_solver.SceneState) -> ForwardKinematics: ...

    @overload
    def createInvKin(self, group_name: str, solver_name: str, scene_graph: tesseract_robotics.scene_graph.SceneGraph, scene_state: tesseract_robotics.state_solver.SceneState) -> InverseKinematics: ...

    @overload
    def createInvKin(self, solver_name: str, plugin_info: tesseract_robotics.common.PluginInfo, scene_graph: tesseract_robotics.scene_graph.SceneGraph, scene_state: tesseract_robotics.state_solver.SceneState) -> InverseKinematics: ...

    def saveConfig(self, file_path: str | os.PathLike) -> None: ...

    def getConfig(self) -> str:
        """The factory configuration as a YAML document string."""

class KinematicsPluginRemovalError(RuntimeError):
    """
    Refused to remove a group's last kinematics solver: tesseract 0.35.0 then reads and writes through an erased map iterator (kinematics_plugin_factory.cpp:150-154, tesseract-robotics/tesseract#1381).
    """

class EmptyJacobianError(ValueError):
    """A jacobian with no rows or no columns: it has no singular values."""

class NonFiniteJacobianError(ValueError):
    """
    A jacobian with a NaN or infinite entry: its SVD reads rank 0, which is the answer for a singularity.
    """

def getRedundantSolutions(sol: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], limits: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), writable=False)] | Sequence[Sequence[float]], redundancy_capable_joints: Sequence[int]) -> list[Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]]:
    """
    Get redundant solutions for a joint configuration by adding +/- 2*pi to redundancy capable joints
    """

@overload
def numericalJacobian(change_base: tesseract_robotics.common.Isometry3d, kin: ForwardKinematics, joint_values: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], link_id: tesseract_robotics.common.LinkId | str, link_point: Annotated[NDArray[numpy.float64], dict(shape=(3), writable=False)] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='F')]:
    """
    Finite-difference Jacobian of a tip link (step 1e-8 rad per joint, utils.cpp:44).

    Raises:
        ValueError: joint_values does not have kin.numJoints() entries.
        KeyError: link_id is not a tip link of kin.
    """

@overload
def numericalJacobian(change_base: tesseract_robotics.common.Isometry3d, joint_group: JointGroup, joint_values: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], link_id: tesseract_robotics.common.LinkId | str, link_point: Annotated[NDArray[numpy.float64], dict(shape=(3), writable=False)] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='F')]:
    """
    Finite-difference Jacobian of a link of joint_group (step 1e-8 rad per joint, utils.cpp:80).

    Raises:
        ValueError: joint_values does not have joint_group.numJoints() entries.
        KeyError: link_id is not a link of joint_group.
    """

@overload
def numericalJacobian(joint_group: JointGroup, joint_values: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], base_link_id: tesseract_robotics.common.LinkId | str, base_link_offset: tesseract_robotics.common.Isometry3d, link_id: tesseract_robotics.common.LinkId | str, link_offset: tesseract_robotics.common.Isometry3d) -> Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='F')]:
    """
    Finite-difference Jacobian of link_id relative to base_link_id, in the base link frame.

    Raises:
        ValueError: joint_values does not have joint_group.numJoints() entries.
        KeyError: base_link_id or link_id is not a link of joint_group.
    """

def isNearSingularity(jacobian: Annotated[NDArray[numpy.float64], dict(shape=(None, None), writable=False)] | Sequence[Sequence[float]], threshold: float = 0.01) -> bool:
    """
    True when the smallest singular value of jacobian is below threshold.

    Raises:
        EmptyJacobianError: jacobian has no rows or no columns.
        NonFiniteJacobianError: jacobian has a NaN or infinite entry.
    """

class ManipulabilityEllipsoid:
    def __init__(self) -> None: ...

    @property
    def eigen_values(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

    @property
    def measure(self) -> float: ...

    @property
    def condition(self) -> float: ...

    @property
    def volume(self) -> float: ...

    def __repr__(self) -> str: ...

class Manipulability:
    def __init__(self) -> None: ...

    @property
    def m(self) -> ManipulabilityEllipsoid: ...

    @property
    def m_linear(self) -> ManipulabilityEllipsoid: ...

    @property
    def m_angular(self) -> ManipulabilityEllipsoid: ...

    @property
    def f(self) -> ManipulabilityEllipsoid: ...

    @property
    def f_linear(self) -> ManipulabilityEllipsoid: ...

    @property
    def f_angular(self) -> ManipulabilityEllipsoid: ...

    def __repr__(self) -> str: ...

def calcManipulability(jacobian: Annotated[NDArray[numpy.float64], dict(shape=(6, None), writable=False)] | Sequence[Sequence[float]]) -> Manipulability:
    """
    Manipulability and force ellipsoids of a 6-row jacobian.

    When an ellipsoid's smallest eigenvalue is ~0 (a singular jacobian), its measure and condition
    are the largest double (sys.float_info.max), as upstream returns them (utils.cpp:256-261).

    Raises:
        EmptyJacobianError: jacobian has no columns.
        NonFiniteJacobianError: jacobian has a NaN or infinite entry.
    """

def calcManipulabilityVolume(jacobian: Annotated[NDArray[numpy.float64], dict(shape=(6, None), writable=False)] | Sequence[Sequence[float]]) -> float:
    """
    Yoshikawa manipulability of a 6-row jacobian: the product of its singular values.

    Bitwise calcManipulability(jacobian).m.volume, from one SVD instead of three and without the
    six ellipsoids. Exactly 0.0 below full numerical row rank, so for every n < 6.

    Args:
        jacobian: (6, n) jacobian, linear rows 0-2 over angular rows 3-5.

    Returns:
        The volume of the velocity ellipsoid. Its unit mixes m/rad and rad/rad.

    Raises:
        EmptyJacobianError: jacobian has no columns.
        NonFiniteJacobianError: jacobian has a NaN or infinite entry.
    """

def calcManipulabilityVolume_each(jacobians: Annotated[NDArray[numpy.float64], dict(shape=(None, 6, None), order='C', writable=False)], *, threads: int | None = None) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
    """
    Yoshikawa manipulability of each jacobian of a stack.

    Row i is bitwise calcManipulabilityVolume(jacobians[i]). Releases the GIL.

    Args:
        jacobians: (M, 6, n) stack. A C-contiguous float64 array is read in place; any other
            layout or dtype is converted first.
        threads: Maximum workers, 1 to 1024. None (default) uses all usable CPUs.

    Returns:
        The (M,) volumes.

    Raises:
        EmptyJacobianError: n is 0.
        NonFiniteJacobianError: a jacobian has a NaN or infinite entry; the message names its index.
    """

def harmonizeTowardZero(qs: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')], redundancy_capable_joints: Sequence[int]) -> None:
    """
    Wrap qs[i] into [-pi, pi) in place for each i in redundancy_capable_joints.

    Raises:
        IndexError: an index is outside qs; qs is left unchanged.
    """

def harmonizeTowardMedian(qs: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')], redundancy_capable_joints: Sequence[int], position_limits: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), writable=False)] | Sequence[Sequence[float]]) -> None:
    """
    Wrap qs[i] into [median - pi, median + pi) in place, median the midpoint of row i of position_limits.

    Raises:
        IndexError: an index is outside qs or position_limits; qs is left unchanged.
    """

def isValid(qs: Sequence[float]) -> bool:
    """True when all six values are finite."""

class PositionerSampleResolution:
    """
    A positioner joint's sample resolution, optionally with its own sampled range (by default the joint's limits).
    """

    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, name: str, value: float, min: float | None = None, max: float | None = None) -> None: ...

    @property
    def name(self) -> str:
        """Joint name"""

    @name.setter
    def name(self, arg: str, /) -> None: ...

    @property
    def value(self) -> float:
        """Sample resolution"""

    @value.setter
    def value(self, arg: float, /) -> None: ...

    @property
    def min(self) -> float | None:
        """Lower bound; None: the joint's lower limit"""

    @min.setter
    def min(self, arg: float | None, /) -> None: ...

    @property
    def max(self) -> float | None:
        """Upper bound; None: the joint's upper limit"""

    @max.setter
    def max(self, arg: float | None, /) -> None: ...

def gatherJointLimits(scene_graph: tesseract_robotics.scene_graph.SceneGraph, joint_ids: Sequence[tesseract_robotics.common.JointId | str]) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')]:
    """
    The joints' position limits as an (N, 2) array [lower, upper]; a continuous joint reports [-pi, pi].

    Raises:
        RuntimeError: a joint is not in scene_graph, or a non-continuous joint has no limits.
    """

def buildSampleGrid(range: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')] | Sequence[Sequence[float]], resolution: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float]) -> list[Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]]:
    """
    Per joint i, ceil((range[i, 1] - range[i, 0]) / resolution[i]) + 1 evenly spaced samples over range[i] (one array per joint, not their product).

    Raises:
        RuntimeError: sizes disagree, a bound is non-finite or inverted, a resolution is not finite and > 0, or a joint would need more than 10 million samples.
    """

def computeChainReachUpperBound(scene_graph: tesseract_robotics.scene_graph.SceneGraph, base_link_id: tesseract_robotics.common.LinkId | str, tip_link_id: tesseract_robotics.common.LinkId | str) -> float:
    """
    An upper bound, in metres, on the base-to-tip distance over every joint configuration: the sum of the joint origin offsets along the path plus each prismatic joint's largest |limit|.

    Raises:
        RuntimeError: a link is missing, no path joins them, or a joint on it has unbounded translation.
    """

def checkKinematics(manip: KinematicGroup, tol: float = 0.001) -> bool:
    """
    Round-trip self-check: FK then IK for every working frame and tip link of manip.

    False when an IK solution's translation or angle distance from the FK pose exceeds tol
    (validate.cpp:38-175). True also when IK found no solution at all: only failed solutions
    make it False.
    """
