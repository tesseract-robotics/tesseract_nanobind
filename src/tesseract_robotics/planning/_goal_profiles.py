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
from tesseract_robotics.planning.profile_types import PlannerLayout
from tesseract_robotics.task_composer import TaskComposerNodeInfo, TaskComposerNodeType

type OptimizerProfile = TrajOptDefaultMoveProfile | TrajOptIfoptDefaultMoveProfile
type DescartesProfile = DescartesMoveProfileD | DescartesMoveProfileF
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


type _Family = tuple[str, str]


def _executed_planners(
    planners: list[tuple[str, str, str]], nodes: dict[str, TaskComposerNodeInfo]
) -> dict[str, set[_Family]]:
    """Match configured paths to actual tasks, excluding unexecuted sibling branches."""
    configured: dict[tuple[str, str], list[tuple[str, str]]] = {}
    for path, ns, kind in planners:
        if kind != "SimpleMotionPlannerTaskFactory":
            configured.setdefault((path.rsplit("/", 1)[-1], ns), []).append((path, kind))

    executed: dict[str, set[_Family]] = {}
    for info in nodes.values():
        candidates = configured.get((info.name, info.ns))
        if not candidates or info.status_code != 1 or info.type != TaskComposerNodeType.TASK:
            continue
        path = info.name
        parent = nodes.get(info.parent_uuid)
        while parent is not None and parent.type != TaskComposerNodeType.TASK:
            path = f"{parent.name}/{path}"
            parent = nodes.get(parent.parent_uuid)
        # A task owning a subgraph assigns its segment names at run time.
        # There only the planner's own name and namespace survive discovery.
        matches = {
            (info.ns, kind)
            for candidate, kind in candidates
            if parent is not None or candidate == path
        }
        if matches:
            executed[info.uuid] = matches
    return executed


def _predecessors(
    writers: set[str], nodes: dict[str, TaskComposerNodeInfo]
) -> dict[str, TaskComposerNodeInfo]:
    """Strict predecessors of the writers in this run of one graph."""
    before: dict[str, TaskComposerNodeInfo] = {}
    pending = list(writers)
    while pending:
        for uid in nodes[pending.pop()].inbound_edges:
            if uid in nodes and uid not in before:
                before[uid] = nodes[uid]
                pending.append(uid)
    return before


def _writes(node: TaskComposerNodeInfo, key: str, layout: PlannerLayout) -> bool:
    """Compare keys in the parent's storage, including native RemapTask outputs."""
    if node.uuid in layout.graph_outputs:
        return key in layout.graph_outputs[node.uuid]
    outputs = node.output_port_mappings.data()
    destinations = outputs.get("storage_keys")
    if isinstance(destinations, list) and key in destinations:
        return True
    return outputs.get("program") == key


def _remap_source(
    writer: TaskComposerNodeInfo,
    key: str,
    occupied: bool,
    before: dict[str, TaskComposerNodeInfo],
    layout: PlannerLayout,
) -> str:
    """Undo an unambiguous storage copy or move, respecting native insertion semantics."""
    inputs = writer.input_port_mappings.multiple("storage_keys")
    outputs = writer.output_port_mappings.multiple("storage_keys")
    copy = layout.remap_copies.get(writer.uuid)
    if (
        copy is None
        or len(inputs) != len(outputs)
        or len(set(inputs)) != len(inputs)
        or outputs.count(key) != 1
        or set(inputs).intersection(outputs)
    ):
        raise GoalConfigurationError(f"Ambiguous program remapping for {key!r} in {writer.name}")
    if not copy:
        # A previous move can have vacated a previously written destination.
        for previous in before.values():
            sources = previous.input_port_mappings.data().get("storage_keys")
            if (
                isinstance(sources, list)
                and key in sources
                and not layout.remap_copies.get(previous.uuid)
            ):
                raise GoalConfigurationError(f"Ambiguous moved program destination {key!r}")
        if occupied:
            return key
    return inputs[outputs.index(key)]


def _program_planners(
    nodes: dict[str, TaskComposerNodeInfo],
    executed: dict[str, set[_Family]],
    layout: PlannerLayout,
) -> tuple[set[_Family], set[_Family]]:
    """Trace the returned program back to its planners, including any seed."""
    children: dict[str, dict[str, TaskComposerNodeInfo]] = {}
    for info in nodes.values():
        children.setdefault(info.parent_uuid, {})[info.uuid] = info
    used: set[_Family] = set()

    def producers(
        node: TaskComposerNodeInfo, destination: str | None = None
    ) -> tuple[set[_Family], str | None]:
        """Return the planner family and the parent key supplying its input or seed."""
        incoming = node.input_port_mappings.data().get("program")
        input_key = incoming if isinstance(incoming, str) else None
        if node.uuid in executed:
            used.update(executed[node.uuid])
            return executed[node.uuid], input_key

        scope = children.get(node.uuid, {})
        key = node.output_port_mappings.data().get("program")
        if destination is not None and node.uuid in layout.graph_outputs:
            local = layout.graph_outputs[node.uuid][destination]
            if len(local) != 1:
                raise GoalConfigurationError(
                    f"Ambiguous graph output {destination!r} in {node.name}"
                )
            key = next(iter(local))
        if node.type == TaskComposerNodeType.TASK or isinstance(key, list):
            # A raster task builds a graph at run time, with one output per segment.
            # Its independently planned segments must agree on the final settings.
            return {family for child in scope.values() for family in producers(child)[0]}, input_key

        final: set[_Family] = set()
        while scope and isinstance(key, str):
            # Storage is local to the graph. A later task can write an unrelated
            # key, and a timing or formatting step can rewrite the same program.
            writers = {
                uid
                for uid, child in scope.items()
                if _writes(child, key, layout)
                and (child.status_code == 1 or child.type == TaskComposerNodeType.GRAPH)
            }
            if not writers:
                break
            before = _predecessors(writers, scope)
            last = writers - before.keys()
            if len(last) != 1:
                raise GoalConfigurationError(
                    f"Cannot determine the final motion planner for program {key!r}"
                )
            writer = scope[next(iter(last))]
            if writer.type == TaskComposerNodeType.TASK and writer.output_port_mappings.contains(
                "storage_keys"
            ):
                occupied = len(writers) > 1 or key in layout.graph_inputs.get(node.uuid, {})
                key = _remap_source(writer, key, occupied, before, layout)
                scope = before
                continue
            source, key = producers(writer, key)
            if not final:
                final = source
            scope = before
        # A graph may just forward one of several inputs. Resume from the key
        # actually consumed, even when another port is literally named "program".
        if isinstance(key, str) and node.uuid in layout.graph_inputs:
            sources = layout.graph_inputs[node.uuid].get(key, set())
            if len(sources) != 1:
                raise GoalConfigurationError(f"Ambiguous graph input {key!r} in {node.name}")
            return final, next(iter(sources))
        return final, input_key

    returned = {
        family
        for info in nodes.values()
        if info.parent_uuid not in nodes
        for family in producers(info)[0]
    }
    return returned, used - returned


def goal_planner(
    layout: PlannerLayout, infos: list[TaskComposerNodeInfo]
) -> tuple[str, int, tuple[int, str] | None]:
    """Use the built namespace and factory of the planner that produced the motion."""
    nodes = {info.uuid: info for info in infos}
    executed = _executed_planners(layout.planners, nodes)
    active = {family for families in executed.values() for family in families}
    if any(kind not in _MOVE_KEYS for _, kind in active):
        raise GoalConfigurationError(f"Unknown motion planner in {sorted(active)}")
    final, seeds = (
        _program_planners(nodes, executed, layout) if len(active) > 1 else (active, set())
    )
    if len(final) != 1:
        raise GoalConfigurationError(
            f"Cannot determine the final motion planner in {sorted(active)}"
        )
    ns, kind = next(iter(final))
    descartes = {
        (_MOVE_KEYS[factory], namespace)
        for namespace, factory in seeds
        if factory.startswith("Descartes")
    }
    return ns, _MOVE_KEYS[kind], next(iter(descartes)) if len(descartes) == 1 else None


def same_goal_profile(saved: GoalProfile, current: GoalProfile) -> bool:
    """Compare hard bounds and active axes even when native equality rounds them away."""
    if isinstance(saved, DescartesMoveProfileD | DescartesMoveProfileF) and not isinstance(
        saved, DescartesDefaultMoveProfileD | DescartesDefaultMoveProfileF
    ):
        # Python hooks have no native settings to compare.
        return saved is current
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
    # A configured subclass can require constructor arguments and inherits the native fields.
    for concrete in (DescartesDefaultMoveProfileD, DescartesDefaultMoveProfileF):
        if isinstance(profile, concrete):
            sample = concrete()
            for field, value in vars(concrete).items():
                if isinstance(value, property):
                    setattr(sample, field, getattr(profile, field))
            return sample
    if isinstance(profile, DescartesMoveProfileD | DescartesMoveProfileF):
        # Custom samplers must still satisfy the original waypoint bounds.
        return profile
    if isinstance(profile, OMPLRealVectorMoveProfile):
        # OMPL's solver and collision settings do not change the requested goal.
        return profile
    raise GoalConfigurationError(f"Unsupported move profile {type(profile).__name__}")
