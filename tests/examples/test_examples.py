"""Tests that run the example scripts to verify API coverage.

Markers:
  - @pytest.mark.viewer: Viewer examples
  - @pytest.mark.planning: Motion planning examples
  - @pytest.mark.basic: Basic examples (collision, kinematics, scene_graph)
  - @pytest.mark.lowlevel: Low-level API examples
"""

import importlib
import math
import sys
from types import SimpleNamespace

import numpy as np
import pytest

import tesseract_robotics.examples
from tesseract_robotics.examples import online_planning_scene
from tesseract_robotics.examples.lowlevel.example_support import (
    PipelineResult,
    trajectory_states,
)
from tesseract_robotics.examples.pythonic_api_example import FACTORY_YAW_RAD
from tesseract_robotics.planning import Robot
from tesseract_robotics.planning.composer import PlanningResult, TrajectoryPoint

from ..planning_validity import (
    CARTESIAN_ORIENTATION_TOL_RAD,
    CARTESIAN_POSITION_TOL_M,
    JointGoal,
    assert_trajectory_valid,
)

# End joints of the freespace examples (rad), as in their C++ originals.
FREESPACE_GOAL = JointGoal.build([0.4, 0.2762, 0.0, -1.3348, 0.0, 1.4959, 0.0])
# End joints of both online planning examples: the robot's run down the cell (m and rad).
ONLINE_GOAL = JointGoal.build(list(online_planning_scene.TARGET_JOINTS))
# Per discrete manager: is the box-box gap distance exact at the margin-0.1 boundary?
BOX_BOX_GAP_EXACT_AT_MARGIN = {
    "BulletDiscreteBVHManager": True,
    "BulletDiscreteSimpleManager": True,
    "FCLDiscreteBVHManager": True,
    # off by about 5e-11 m; which side of 0.1 it lands on is not guaranteed across platforms
    "CoalDiscreteBVHManager": False,
}
# [m] Analytic depth of the unit box at (0.2, 0.1) inside the 2 m hull: the shortest way out is
# along x, 1.0 + 0.5 - 0.2. Every manager reports it since Bullet's EPA patch (tesseract 2e9775bb);
# Bullet reported 1.2663 before.
HULL_PENETRATION_M = 1.3

# === Viewer Examples ===


@pytest.mark.viewer
def test_shapes_viewer():
    results = importlib.import_module("tesseract_robotics.examples.shapes_viewer").run()
    assert results["env"].isInitialized()


@pytest.mark.viewer
def test_material_mesh_viewer():
    module = importlib.import_module("tesseract_robotics.examples.tesseract_material_mesh_viewer")
    results = module.run()
    assert results["env"].isInitialized()


@pytest.mark.viewer
@pytest.mark.planning
def test_abb_irb2400_viewer():
    results = importlib.import_module("tesseract_robotics.examples.abb_irb2400_viewer").run()
    assert results["env"].isInitialized()
    assert results["trajectory"].size() > 0


# === High-Level API Examples ===


# Both collision examples query one scene with Bullet: measured identical distances.
COLLISION_PORT_PARITY_TOL_M = 1e-9
# OPW is closed form: the FK of each IK solution meets the target to double precision
# (measured 4e-12 m), so a loose bound still separates a right solution from a wrong one.
OPW_IK_TOL = 1e-9
# Joint positions of the pythonic example's program ends: the all-zero configuration [rad].
PYTHONIC_HOME = JointGoal.build([0.0] * 6)


def _rotation_angle(a, b) -> float:
    relative = np.asarray(a.linear).T @ np.asarray(b.linear)
    return float(np.arccos(np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0)))


# The package re-exports each example's run() under the module's name, so the module itself
# is fetched by import_module.
collision_example = importlib.import_module(
    "tesseract_robotics.examples.tesseract_collision_example"
)


def _assert_collision_sweep(sweep) -> None:
    """The sweep of joint_1 starts clear of the sphere and runs link_4 through it at zero."""
    ex = collision_example
    assert len(sweep) == ex.SWEEP_LAST_STEP - ex.SWEEP_FIRST_STEP
    assert sweep[0]["contacts"] == [], "the first step, -25 deg, is clear of the sphere"
    for step in sweep:
        for link_a, link_b, distance in step["contacts"]:
            assert "sphere_link" in (str(link_a), str(link_b))
            assert distance <= ex.COLLISION_MARGIN_M
    (at_zero,) = [step for step in sweep if step["joint_1_rad"] == 0.0]
    penetrating = {str(b) for a, b, d in at_zero["contacts"] if d < 0} | {
        str(a) for a, b, d in at_zero["contacts"] if d < 0
    }
    assert "link_4" in penetrating


@pytest.mark.basic
def test_collision_example():
    _assert_collision_sweep(tesseract_robotics.examples.tesseract_collision_example()["sweep"])


@pytest.mark.basic
def test_kinematics_example():
    outcome = tesseract_robotics.examples.tesseract_kinematics_example()
    robot, target = outcome["robot"], outcome["target_pose"]
    (solution,) = outcome["ik_solutions"]
    reached = robot.fk("manipulator", solution, tip_link="tool0")
    gap = np.linalg.norm(np.asarray(reached.translation) - np.asarray(target.translation))
    assert gap <= CARTESIAN_POSITION_TOL_M
    assert _rotation_angle(reached, target) <= CARTESIAN_ORIENTATION_TOL_RAD
    # The seed's own FK is not the target: IK had to move.
    seed_gap = np.asarray(outcome["tool0_pose"].translation) - np.asarray(target.translation)
    assert np.linalg.norm(seed_gap) > CARTESIAN_POSITION_TOL_M


@pytest.mark.basic
def test_kinematics_plugins_example():
    result = tesseract_robotics.examples.kinematics_plugins_example()

    assert result["fwd_kin_plugins"] == {"manipulator": ["KDLFwdKinChain"]}
    assert result["inv_kin_plugins"] == {"manipulator": ["KDLInvKinChainLMA", "KDLInvKinChainNR"]}
    assert result["default_inv_kin_plugin"] == "KDLInvKinChainLMA"
    # upstream runFwdKinIIWATest: tool0 at q = 0 is the identity rotation at z = 1.306 m
    np.testing.assert_allclose(result["target_translation"], [0.0, 0.0, 1.306])

    # LMA -> NR switch: each solver reproduces the target under FK, by its own convergence test
    assert list(result["ik"]) == ["KDLInvKinChainLMA", "KDLInvKinChainNR"]
    for solver_name, ik in result["ik"].items():
        assert ik["solver_name"] == solver_name
        assert ik["num_solutions"] == 1
        assert ik["criterion"] < ik["bound"], solver_name

    assert result["created_by_plugin_info"] == ("KDLFwdKinChain", "KDLInvKinChainNR")

    # upstream PluginFactorAPIUnit: add "default", make it the default, remove it,
    # and the default falls back to the first remaining solver
    for kind, original in [
        ("fwd", ["KDLFwdKinChain"]),
        ("inv", ["KDLInvKinChainLMA", "KDLInvKinChainNR"]),
    ]:
        edits = result[f"{kind}_plugin_edits"]
        assert edits["after_add"] == sorted([*original, "default"])
        assert edits["default_after_set"] == "default"
        assert edits["after_remove"] == original
        assert edits["default_after_remove"] == original[0]

    assert result["config_round_trip_equal"]

    group = result["kinematic_group"]
    assert group["num_solutions"] == 1
    assert group["criterion"] < group["bound"]


# condition = (s_max / s_min)**2 rounds twice; the ratio of the reported eigenvalues s**2 rounds
# three times (each square, then the quotient). Five roundings of half an ulp: 2.5 eps, so 3 eps.
CONDITION_RTOL = 3 * np.finfo(np.float64).eps


@pytest.mark.basic
def test_kinematics_analysis_example():
    ex = importlib.import_module("tesseract_robotics.examples.kinematics_analysis_example")

    result = tesseract_robotics.examples.kinematics_analysis_example()

    # analytic vs numerical Jacobians, upstream runJacobianIIWATest / runKinGroupJacobianIIWATest cases
    jac = result["jacobian"]
    assert jac["fwd_kin_cases"] == 10
    assert jac["group_cases"] == 594
    assert jac["max_error"] < ex.JACOBIAN_TOL
    assert jac["max_error_relative_base"] < 2 * ex.JACOBIAN_TOL

    assert result["twist"]["residual"] <= result["twist"]["bound"]

    upstream, zero = result["singularity"]["upstream"], result["singularity"]["zero"]
    assert upstream["rank"] == 6
    assert upstream["sigma_min"] >= ex.SINGULARITY_THRESHOLD
    assert not upstream["near_singularity"]
    # joint_a1, a5, a7 collinear on the base z-axis at q = 0: three identical columns
    assert zero["identical_columns"]
    assert zero["rank"] == 5
    assert zero["sigma_min"] < ex.SINGULARITY_THRESHOLD
    assert zero["near_singularity"]

    for name, ellipsoid in result["manipulability"]["upstream"].items():
        # Upstream takes both from the SVD of J (tesseract#1396): condition is measure squared, bit
        # for bit; the eigenvalue ratio rounds differently, so it agrees only to rounding.
        assert ellipsoid["condition"] == ellipsoid["measure"] * ellipsoid["measure"], name
        ratio = ellipsoid["max_eigen_value"] / ellipsoid["min_eigen_value"]
        assert ellipsoid["condition"] == pytest.approx(ratio, rel=CONDITION_RTOL, abs=0), name
        assert ellipsoid["measure"] == np.sqrt(ellipsoid["condition"]), name
        assert ellipsoid["volume_residual"] <= ex.VOLUME_RTOL, name
    singular = result["manipulability"]["zero"]["m"]
    assert singular["min_eigen_value"] == 0.0
    assert singular["measure"] == singular["condition"] == sys.float_info.max
    assert singular["volume"] == 0.0
    # calcManipulabilityVolume(_each) return m.volume itself, at the regular and the singular q
    volumes = result["manipulability"]["volume"]
    assert volumes["upstream"] == result["manipulability"]["upstream"]["m"]["volume"] > 0.0
    assert volumes["zero"] == 0.0
    assert volumes["each"] == [volumes["upstream"], volumes["zero"]]
    assert result["manipulability"]["repr"].startswith("Manipulability(m=ManipulabilityEllipsoid(")
    default_manip, default_ellipsoid = result["manipulability"]["default_repr"]
    assert default_manip.startswith("Manipulability(m=ManipulabilityEllipsoid(")
    assert default_ellipsoid.startswith("ManipulabilityEllipsoid(eigen_values=")

    for name, error in result["harmonize"].items():
        assert error <= ex.HARMONIZE_TOL, name

    assert result["is_valid"] == (True, False)
    assert result["check_kinematics"]

    limits = result["limits"]
    assert limits["shapes_after_resize"] == [(7, 2)] * 4
    assert limits["equal_to_group_limits"]
    assert limits["within"] == (True, False)
    assert limits["enforced_is_upper_bound"]
    assert limits["input_unchanged"]

    # upstream TesseractCommonUnit calcTransformError / applyTolerances / *_Toleranced cases
    assert all(result["transform_error"].values())
    assert result["apply_tolerances"] == [-1.0, 0.0, 0.0, 1.0]
    diff = result["error_diff"]
    assert diff["inside_band"] <= ex.ERROR_DIFF_ATOL
    assert diff["above_band_vs_raw"] <= ex.ERROR_DIFF_ATOL
    assert abs(diff["band_edge"] - 0.15) <= ex.ERROR_DIFF_ATOL
    assert diff["dynamic_inside_band"] <= ex.ERROR_DIFF_ATOL
    assert diff["dynamic_above_band_vs_raw"] <= ex.ERROR_DIFF_ATOL
    assert abs(diff["dynamic_band_edge"] - 0.15) <= ex.DYNAMIC_BAND_EDGE_ATOL


@pytest.mark.basic
def test_state_solver_example():
    result = tesseract_robotics.examples.state_solver_example()

    assert result["floating_joint_names"] == ["joint_a1"]
    assert result["scene_graph_edits_succeeded"]
    assert result["active_joint_names"] == [f"joint_a{i}" for i in range(2, 8)]

    # upstream runSetFloatingJointStateTest: x = 1.25, then y = 1.5, then z = 1.5
    steps = result["floating_steps"]
    expected = [[1.25, 0.0, 0.0], [1.25, 1.5, 0.0], [1.25, 1.5, 1.5]]
    assert [step["origin"] for step in steps] == expected
    for step in steps:
        assert step["agrees_with_kdl"], step["origin"]
        assert step["link_1_at_origin"], step["origin"]
        assert step["floating_value_read_back"], step["origin"]  # SceneState.floating_joints, #232

    # every native overload, each checked against a KDL solver on the same scene graph
    assert result["state_overloads"] == {
        "setState(values, floating)": True,
        "setState(dict, floating)": True,
        "setState(names, values, floating)": True,
        "setState(floating)": True,
        "getState(values, floating)": True,
        "getState(dict, floating)": True,
        "getState(names, values, floating)": True,
        "getState(floating)": True,
        "getLinkTransforms()": True,
        "getLinkTransforms(names, values, floating)": True,
    }
    assert result["jacobian"] == {"overloads_identical": True, "agrees_with_kdl": True}

    insert = result["insert_scene_graph"]
    assert insert["inserted"] == {
        "attach_subgraph_joint": True,
        "prefix_attach_subgraph_joint": True,
    }
    assert insert["prefixed_links"] == ["prefix_subgraph_base_link", "prefix_subgraph_link_1"]
    assert insert["floating_joint_names"] == ["joint_a1", "prefix_attach_subgraph_joint"]
    assert insert["agrees_with_kdl"]
    assert insert["root_is_parent_times_origin"]
    assert insert["child_is_root_times_fixed_origin"]
    assert insert["floating_value_moves_root"]


@pytest.mark.basic
def test_contact_managers_example():
    ex = importlib.import_module("tesseract_robotics.examples.contact_managers_example")

    result = tesseract_robotics.examples.contact_managers_example()

    # contact_manager_plugins.yaml
    assert result["discrete_plugins"] == [
        "BulletDiscreteBVHManager",
        "BulletDiscreteSimpleManager",
        "CoalDiscreteBVHManager",
        "FCLDiscreteBVHManager",
    ]
    assert result["continuous_plugins"] == [
        "BulletCastBVHManager",
        "BulletCastSimpleManager",
        "CoalCastBVHManager",
    ]
    assert result["defaults"] == ("BulletDiscreteBVHManager", "BulletCastBVHManager")
    assert result["created_by_plugin_info"] == (
        "BulletDiscreteSimpleManager",
        "BulletCastSimpleManager",
    )

    # box_box_example on every discrete manager: the pair set and the analytic depth agree
    assert result["hull_vertex_count"] == 8
    assert list(result["box_box"]) == result["discrete_plugins"]
    assert ex.BOX_GAP > ex.MARGIN
    for name, box_box in result["box_box"].items():
        assert box_box["manager_name"] == name
        assert box_box["penetrating_pairs"] == [("box_link", "second_box_link")], name
        depth = box_box["penetration_distance"]
        assert abs(depth - -HULL_PENETRATION_M) <= ex.BOX_BOX_TOL, (name, depth)
        gap = box_box["gap_distance_at_margin_0_25"]
        assert abs(gap - ex.BOX_GAP) <= ex.BOX_BOX_TOL, name
        if BOX_BOX_GAP_EXACT_AT_MARGIN[name]:
            # x = 1.6: the gap is 0.1 m plus one ulp, so margin 0.1 reports nothing
            assert box_box["gap_pairs_at_margin_0_1"] == [], name
            assert gap > ex.MARGIN, name
        else:
            assert box_box["gap_pairs_at_margin_0_1"] in ([], [("box_link", "second_box_link")]), (
                name
            )

    # CollisionMarginData / CollisionMarginPairData arithmetic -> predicted contact at the gap pose
    margins = result["margins"]
    assert margins["unrelated_pair_1_7"] == {"max": 1.7, "max_box_link": 0.1, "contact": False}
    assert margins["box_pair_0_25"] == {"max": 0.25, "max_box_link": 0.25, "contact": True}
    assert margins["pair_only"] == {"max": 0.25, "max_box_link": 0.25, "contact": True}
    for case in ["incremented", "scaled", "modify_applied"]:
        assert margins[case]["contact"], case
        assert abs(margins[case]["box_pair_margin"] - 0.25) <= ex.MARGIN_ARITHMETIC_TOL, case
    assert margins["modify_applied"]["max"] == 1.7
    assert margins["replace_applied"] == {"max": 0.25, "max_box_link": 0.25, "contact": True}
    pair = margins["pair_data"]
    for case in ["incremented", "scaled"]:
        assert abs(pair[case] - 0.25) <= ex.MARGIN_ARITHMETIC_TOL, case
    assert pair["max_box_link"] == 0.1
    assert pair["max_unrelated_link"] is None
    assert pair["modify_applied_pairs"] == [
        ("also_not_box_link", "not_box_link"),
        ("box_link", "second_box_link"),
    ]
    assert pair["replace_applied_pairs"] == [("also_not_box_link", "not_box_link")]

    # upstream PluginFactorAPIUnit on the YAML factory
    edits = result["plugin_edits"]
    for kind in ["discrete", "continuous"]:
        assert edits[kind]["default_after_set"] == f"Test{kind.capitalize()}Manager", kind
        # a manager created by plugin name carries that name
        assert edits[kind]["created_name"] == edits[kind]["default_after_set"], kind
        assert edits[kind]["after_remove"] == result[f"{kind}_plugins"], kind
        # the removed default falls back to the first remaining plugin by name
        assert edits[kind]["default_after_remove"] == result[f"{kind}_plugins"][0], kind
    assert result["config_round_trip_equal"]
    assert result["cleared_search"] == {"paths": [], "libraries": []}

    # upstream TestGetAllowedCollisions
    acm = result["acm"]
    assert acm["from_dict_equal"]
    assert sorted(acm["allowed_deduplicated"]) == sorted(
        ["link1", "link2", "link3", "link4", "cause_duplicate"]
    )
    assert len(acm["allowed_with_duplicates"]) == 6
    assert acm["ordered_pair"] == ("link3", "link4")
    assert acm["after_remove_link1"] == [
        ("dummy", "dummy"),
        ("link10", "link11"),
        ("link3", "link4"),
    ]
    # one "link=<a> link=<b> reason=<r>" line per remaining entry
    acm_lines = acm["str_after_remove"].splitlines()
    assert len(acm_lines) == 3
    assert "link=link10 link=link11 reason=test" in acm_lines
    assert not any(line.startswith("link=link1 ") for line in acm_lines)

    # Python ContactResultValidator and ContactResultMap
    validator = result["validator"]
    assert validator["direct_call"] == {"dropped_pair": False, "kept_pair": True}
    assert validator["pairs_without"] == [
        ("box_link", "second_box_link"),
        ("box_link", "thin_box_link"),
        ("second_box_link", "thin_box_link"),
    ]
    assert validator["pairs_with"] == [
        ("box_link", "second_box_link"),
        ("second_box_link", "thin_box_link"),
    ]
    assert validator["seen"] == validator["pairs_without"]
    result_map = result["result_map"]
    assert result_map["iterated_keys"] == validator["pairs_without"]
    assert result_map["at_matches_container"]
    assert result_map["after_filter"] == [("box_link", "thin_box_link")]
    assert result_map["counts"] == {
        "start": 3,
        "add_result": 4,
        "add_vector": 6,
        "set_result": 1,
        "set_vector": 2,
    }

    # upstream collision_box_box_cast_unit, through each cast overload
    for overload, cast in result["continuous"].items():
        assert cast["stationary_contacts"] == 0, overload
        assert abs(cast["distance"] - (-0.2475)) <= ex.BOX_BOX_TOL, overload
        np.testing.assert_allclose(cast["cc_time"], [-1.0, 0.25], atol=ex.BOX_BOX_TOL)
        assert cast["cc_type"] == ["CCType_None", "CCType_Between"], overload
        np.testing.assert_allclose(
            cast["swept_start_point"], [-1.275, -0.625, 0.0], atol=ex.BOX_BOX_TOL
        )
        np.testing.assert_allclose(
            cast["swept_end_point"], [2.525, 3.175, 0.0], atol=ex.BOX_BOX_TOL
        )
        assert cast["subshape_id"] == result["continuous"]["names"]["subshape_id"], overload
    assert list(result["continuous"]) == ["name", "names", "maps"]

    env = result["environment"]
    assert env["validator_matches_scene_graph"]
    assert env["adjacent_allowed"] and not env["distant_allowed"]
    assert env["by_name"] == ("FCLDiscreteBVHManager", "BulletCastSimpleManager")
    assert env["commands"] == ("BulletDiscreteSimpleManager", "BulletCastSimpleManager")
    assert env["active_after_commands"] == env["commands"]
    assert env["applied"] == (True, True)


@pytest.mark.basic
def test_trajectory_collision_example():
    ex = importlib.import_module("tesseract_robotics.examples.trajectory_collision_example")

    result = tesseract_robotics.examples.trajectory_collision_example()

    # boxbot: unit boxes 0.1 m in collision (tesseract_environment_utils.cpp:112-175)
    state = result["state"]
    for kind in ["discrete", "continuous", "fcl"]:
        assert state[kind]["pairs"] == [("boxbot_link", "test_box_link")], kind
        # the analytic depth on every manager, Bullet's since its EPA patch (it read -0.0577)
        assert abs(state[kind]["distance"] - (-ex.PENETRATION)) <= ex.BOX_BOX_TOL, kind
        assert state[kind]["pairs_with_boxbot_disabled"] == [], kind
    assert state["segment_pairs"] == [("boxbot_link", "test_box_link")]

    # checkTrajectory LVS_CONTINUOUS rebuilt from checkTrajectorySegment + addInterpolatedCollisionResults
    lvs = result["lvs"]
    assert lvs["steps_equal"] == [True, True, True, True]
    # upstream checkTrajectoryUnit, LVS_CONTINUOUS / ALL (tesseract_environment_unit.cpp:5486-5501)
    assert lvs["pairs_per_step"] == [2, 2, 3, 2]
    assert lvs["rebuilt_pairs_per_step"] == lvs["pairs_per_step"]
    assert lvs["contact_count"] == 288
    assert lvs["rebuilt_contact_count"] == 288
    assert lvs["contacts_per_step"][1] == 80
    assert lvs["most_collisions_step"] == (2, 118)
    assert lvs["rebuilt_contacts_per_step"] == lvs["contacts_per_step"]

    traj = result["joint_trajectory"]
    assert traj["equal_by_constructor"]
    assert traj["description"] == ex.TRAJECTORY_DESCRIPTION
    assert traj["uuid_round_trip"]
    assert traj["len"] == 2
    assert traj["positions"] == [[0.0, 0.0], [1.0, 1.0]]
    assert traj["states_match_iteration"]
    assert traj["after_setitem"] == [0.5, 0.5]
    assert traj["getitem_is_copy"]
    assert traj["cleared"] == (0, True)

    # AddTrajectoryLinkCommand: collision count per Method (add_trajectory_link_command.h:52-73)
    links = result["trajectory_link"]
    assert links["active_links_with_collision"] == [f"link_{i}" for i in range(1, 8)]
    assert links["collisions"] == {
        "PER_STATE_OBJECTS": 14,
        "PER_STATE_CONVEX_HULL": 2,
        "GLOBAL_PER_LINK_CONVEX_HULL": 7,
        "GLOBAL_CONVEX_HULL": 1,
    }
    assert links["collisions"] == links["expected_collisions"]
    for method, getters in links["getters"].items():
        assert getters == {
            "link_name": "traj_link",
            "parent_link_name": "base_link",
            "trajectory_equal": True,
            "replace_allowed": method != "PER_STATE_OBJECTS",
            "method": method,
            "applied": True,
        }, method


@pytest.mark.basic
def test_convex_decomposition_example():
    ex = importlib.import_module("tesseract_robotics.examples.convex_decomposition_example")

    result = tesseract_robotics.examples.convex_decomposition_example()

    # the CLI defaults are VHACDParameters' defaults (convex_decomposition_vhacd.h:41-59)
    assert result["parameters"] == {
        "max_convex_hulls": 64,
        "resolution": 400000,
        "minimum_volume_percent_error_allowed": 1.0,
        "max_recursion_depth": 10,
        "shrinkwrap": True,
        "fill_mode": "FLOOD_FILL",
        "max_num_vertices_per_ch": 64,
        "async_ACD": True,
        "min_edge_length": 2,
        "find_best_plane": False,
    }
    # every option given on the command line reaches its field
    assert result["parameters_from_argv"] == {
        "max_convex_hulls": 8,
        "resolution": 1000,
        "minimum_volume_percent_error_allowed": 2.0,
        "max_recursion_depth": 4,
        "shrinkwrap": False,
        "fill_mode": "RAYCAST_FILL",
        "max_num_vertices_per_ch": 16,
        "async_ACD": True,
        "min_edge_length": 3,
        "find_best_plane": True,
    }
    # upstream's notifier ranges reject out-of-range values
    for argv in [["-n", "33"], ["-n", "0"], ["-e", "11"], ["-v", "3"], ["-r", "0"], ["-l", "0"]]:
        with pytest.raises(SystemExit):
            ex.parse_args(argv)

    seat = result["seat"]
    assert 0 < seat["num_hulls"] <= seat["max_convex_hulls"]
    assert seat["all_convex"]
    assert seat["files_written"] == seat["num_hulls"]
    assert seat["reloaded_matches"]
    assert result["default_constructor_equal"]

    # each FillMode gives its own decomposition, each convex
    modes = result["fill_modes"]
    assert list(modes) == ["FLOOD_FILL", "SURFACE_ONLY", "RAYCAST_FILL"]
    assert all(mode["all_convex"] for mode in modes.values())
    assert result["fill_modes_differ"]

    # reported, not asserted equal: the decomposition shipped with tesseract support
    assert result["shipped"]["num_hulls"] == 10


@pytest.mark.basic
def test_mesh_roundtrip_example():
    result = tesseract_robotics.examples.mesh_roundtrip_example()

    # box_2m.ply from bytes: the default triangulates its 6 quads into 12 triangles; a ConvexMesh
    # with triangulate=False keeps the 6 quads (tesseract_geometry_unit.cpp:800-811)
    assert result["bytes"] == {
        "url": "box_2m.ply",
        "Mesh": [(12, 8)],
        "ConvexMesh": [(6, 8)],
    }

    # tesseract_material_mesh.glb with every flag on (LoadMeshWithMaterialGltf2Unit, :816-889)
    counts = [(34, 68), (15, 17), (15, 17), (2, 4)]
    flags = result["flags"]
    for source in ("path", "resource"):
        assert flags[source] == {"Mesh": counts, "ConvexMesh": counts}
    assert flags["normals"] == [68, 17, 17, 4]
    assert flags["textures"] == [0, 0, 0, 1]
    assert flags["texture_bytes"] == 38212
    assert flags["uvs"] == 4
    assert flags["unflagged"] == {"normals": False, "textures": False}

    # the textured quad rebuilt through each full constructor, with and without face_count:
    # == compares type, UUID, counts and scale (polygon_mesh.cpp:111-120), ConvexMesh also
    # its creation method (convex_mesh.cpp:80-86)
    rebuilt = result["constructors"]
    assert list(rebuilt) == ["Mesh", "PolygonMesh", "ConvexMesh"]
    for name, parts in rebuilt.items():
        assert parts["counts"] == [(2, 4), (2, 4)], name
        assert parts["parts_kept"] == [True, True], name
        assert parts["equal_before_uuid"] is False, name
        assert parts["equal_after_uuid"] is True, name
    assert rebuilt["PolygonMesh"]["type"] == "POLYGON_MESH"
    assert result["creation_method"] == {
        "loaded": "DEFAULT",
        "set": "CONVERTED",
        "equal_before_set": True,
        "equal_after_set": False,
    }

    # writeMeshToFile writes positions only; the reload joins identical vertices
    # (mesh_parser.h:372), so its vertex count is the number of distinct positions
    assert result["roundtrip"] == {
        "box_2m.ply": {
            "source": (12, 8),
            "reloaded": (12, 8),
            "distinct": 8,
            "within_ply_precision": True,
        },
        "tesseract_material_mesh.glb[0]": {
            "source": (34, 68),
            "reloaded": (34, 34),
            "distinct": 34,
            "within_ply_precision": True,
        },
    }

    # apply_points / apply_directions are tf * p and rotation * n, bit for bit
    assert result["transform"] == {"points": True, "directions": True}

    # 8 box corners 2 m apart plus the default Point() at the origin: 9 one-centimetre voxels
    assert result["point_cloud"] == {"points": 9, "default_point": (0.0, 0.0, 0.0), "leaves": 9}


@pytest.mark.basic
def test_scene_graph_example():
    result = tesseract_robotics.examples.scene_graph_example()

    # high-level part: lbr_iiwa_14_r820.urdf has 10 links and 9 joints
    assert result["success"]
    assert result["link_count"] == 10
    assert result["joint_count"] == 9

    # low-level part: upstream's five-link test graph (tesseract_scene_graph_unit.cpp:40-93)
    built = result["built"]
    # operator<<(JointType) (tesseract_scene_graph_joint_unit.cpp:201-221)
    assert built["joint_types"] == {
        "FIXED": "Fixed",
        "PLANAR": "Planar",
        "FLOATING": "Floating",
        "REVOLUTE": "Revolute",
        "PRISMATIC": "Prismatic",
        "CONTINUOUS": "Continuous",
        "UNKNOWN": "Unknown",
    }
    # runTest (tesseract_scene_graph_unit.cpp:95-140)
    assert built["adjacent"] == ["link_4"]
    assert built["inv_adjacent"] == ["link_2"]
    assert built["children"] == ["link_3", "link_4", "link_5"]
    assert built["joint_children"] == ["link_5"]
    assert built["adjacency_map"] == {
        "link_2": "link_2",
        "link_3": "link_3",
        "link_4": "link_3",
        "link_5": "link_2",
    }
    # build_scene_graph_example.cpp: tree, disconnected link, removed, then a cycle
    assert built["graph_checks"] == {
        "acyclic": True,
        "tree": True,
        "tree_with_link_6": False,
        "tree_after_remove": True,
        "acyclic_with_joint_5": True,
        "tree_with_joint_5": False,
    }
    assert built["shortest_path"] == (
        "Links:\n  link_1\n  link_2\n  link_3\n  link_4\n"
        "Joints:\n  joint_1\n  joint_2\n  joint_3\n"
        "Active Joints:\n  joint_2\n"
    )
    # operator<< of the joint value types (joint.cpp:49-198); limits from createTestSceneGraph,
    # the rest from tesseract_scene_graph_joint_unit.cpp
    assert built["joint_values"] == {
        "joint_2.limits": "lower=-1 upper=1 effort=0 velocity=2 acceleration=3 jerk=6",
        "joint_4.limits": "lower=-1 upper=1 effort=0 velocity=2 acceleration=3 jerk=4",
        "dynamics": "damping=10 friction=5",
        "safety": "soft_upper_limit=1 soft_lower_limit=2 k_position=3 k_velocity=4",
        "calibration": "reference_position=1 rising=2 falling=3",
        "mimic": "joint_id=joint_name offset=1 multiplier=2",
    }
    # the ACM is replaced, and the graph keeps the matrix object (graph.cpp:746-749)
    assert built["acm"] == {
        "initial_entries": 4,
        "link_1_link_2_before": True,
        "link_1_link_2_after": False,
        "link_3_link_4_after": True,
        "entries_after": 1,
        "later_edit_seen": True,
    }
    # Link.visible / collision_enabled are the flags SceneGraph get/set (graph.cpp:417-432)
    assert built["link_flags"] == {
        "defaults": (True, True),
        "link_5_after_graph_set": (False, False),
        "link_6_from_link": (False, False),
    }


@pytest.mark.basic
def test_environment_commands_example():
    ex = importlib.import_module("tesseract_robotics.examples.environment_commands_example")

    result = tesseract_robotics.examples.environment_commands_example()

    # every GeneralResourceLocator constructor resolves the URDF to the same file
    assert result["locators"] == {
        "paths_same_file": True,
        "environment_variables_same_file": True,
        "unresolved_before_load": True,
        "load_set_variable": True,
        "load_unset_variable": False,
        "resolved_after_load": True,
        "add_path": True,
        "fixture_resolved": True,
    }

    # getInitCommands (environment.cpp:116-133): no calibration and no margins in abb_irb2400.srdf
    assert result["init_history"] == [
        "ADD_SCENE_GRAPH",
        "ADD_CONTACT_MANAGERS_PLUGIN_INFO",
        "ADD_KINEMATICS_INFORMATION",
    ]
    assert result["urdf_only_history"] == ["ADD_SCENE_GRAPH"]

    # upstream's calibration fixture (tesseract_srdf_unit.cpp:672-690): one ChangeJointOrigin per joint
    calibration = result["calibration"]
    assert calibration["joints"] == ex.CALIBRATED_POSITIONS
    assert calibration["rotations_identity"]
    assert calibration["history"] == result["init_history"] + ["CHANGE_JOINT_ORIGIN"] * 2
    assert calibration["calibrated_joints"] == ["joint_1", "joint_2"]
    assert calibration["origins_applied"]
    assert calibration["empty_before_insert"]
    assert calibration["insert_copies"]
    assert calibration["insert_overrides"] == {
        "joint_1": [1.0, 2.0, 3.0],
        "joint_2": [1.0, 2.0, 3.0],
    }
    assert calibration["empty_after_clear"]

    # SRDFModel.contact_managers_plugin_info read from contact_manager_plugins.yaml
    assert result["contact_managers_plugin_info"] == {
        "search_libraries": [
            "tesseract_collision_bullet_factories",
            "tesseract_collision_fcl_factories",
            "tesseract_collision_coal_coal_factories",
        ],
        "discrete_default": "BulletDiscreteBVHManager",
        "discrete_plugins": {
            "BulletDiscreteBVHManager": "BulletDiscreteBVHManagerFactory",
            "BulletDiscreteSimpleManager": "BulletDiscreteSimpleManagerFactory",
            "FCLDiscreteBVHManager": "FCLDiscreteBVHManagerFactory",
            "CoalDiscreteBVHManager": "CoalDiscreteBVHManagerFactory",
        },
        "continuous_default": "BulletCastBVHManager",
        "continuous_plugins": {
            "BulletCastBVHManager": "BulletCastBVHManagerFactory",
            "BulletCastSimpleManager": "BulletCastSimpleManagerFactory",
            "CoalCastBVHManager": "CoalCastBVHManagerFactory",
        },
        "equals_environment_info": True,
    }

    commands = result["commands"]
    assert commands["plugin_info_empty_before"]
    assert commands["manager_before"] is None
    assert commands["plugin_info_applied"]
    assert commands["command_round_trips"]
    assert commands["environment_info_equal"]
    assert commands["manager_after"] == "BulletDiscreteBVHManager"
    assert commands["batch_applied"]
    assert commands["batch_origins_applied"]
    # one COMMAND_APPLIED event per applyCommand / applyCommands call, carrying the whole history
    assert commands["events"] == [
        (2, ["ADD_SCENE_GRAPH", "ADD_CONTACT_MANAGERS_PLUGIN_INFO"]),
        (
            4,
            [
                "ADD_SCENE_GRAPH",
                "ADD_CONTACT_MANAGERS_PLUGIN_INFO",
                "CHANGE_JOINT_ORIGIN",
                "CHANGE_JOINT_ORIGIN",
            ],
        ),
    ]
    assert commands["events_match_history"]

    # init(commands): same history, but timestamps differ, so env != replay (environment.cpp:393-413)
    replay = result["replay"]
    assert replay == {
        "initialized": True,
        "histories_equal": True,
        "revisions_equal": True,
        "states_equal": True,
        "timestamps_differ": True,
        "replay_equals_env": False,
        "clone_equals_env": True,
        "clone_after_command_equals_env": False,
    }

    assert result["bytes_resource"] == {
        "url": ex.FIXTURE_URL,
        "is_file": False,
        "contents_equal": True,
        "constructors_equal": True,
        "contents_are_fixture": True,
        # a parent locator resolves a relative url as a sibling of the resource's own url
        "sibling_resolved": True,
        "without_parent_resolves": False,
        "without_parent_equal": False,
    }


@pytest.mark.basic
def test_environment_state_example():
    ex = importlib.import_module("tesseract_robotics.examples.environment_state_example")

    result = tesseract_robotics.examples.environment_state_example()

    # upstream getEnvironment: revision 3 after init; a command moves the revision, not the init revision
    assert result["revisions"] == {"after_init": (3, 3), "after_replace_joint": (4, 3)}
    assert result["active_joint_names"] == [f"joint_a{i}" for i in range(2, 8)]
    assert result["floating_after_replace"] == {"joint_a1": [1.25, 0.0, 0.0]}
    assert result["floating_by_name_equal"]

    # upstream runSetFloatingJointStateTest origins, one setState overload each; the last
    # overload moves back to the first origin
    steps = result["floating_steps"]
    assert [step["overload"] for step in steps] == [
        "setState(floating)",
        "setState(dict, floating)",
        "setState(names, values, floating)",
    ]
    assert [step["origin"] for step in steps] == [
        [1.25, 1.5, 0.0],
        [1.25, 1.5, 1.5],
        [1.25, 0.0, 0.0],
    ]
    for step in steps:
        assert step["joints_read_back"], step["overload"]
        assert step["floating_read_back"], step["overload"]
        assert step["link_1_at_origin"], step["overload"]
    assert result["get_state"] == {
        "getState(floating)": True,
        "getState(dict, floating)": True,
        "getState(names, values, floating)": True,
        "current_state_unchanged": True,
    }
    assert result["link_transforms"] == {
        "getLinkTransforms()": True,
        "getLinkTransforms(names, values)": True,
        "getLinkTransforms(names, values, floating)": True,
    }
    # joint_a2 = 0.785398, joint_a3 = -0.785398, read back in the order asked for
    assert result["current_joint_values"] == [-0.785398, 0.785398]
    assert result["link_names_by_joint"] == {
        "active": ["link_5", "link_6", "link_7", "tool0"],
        "static": ["base", "base_link", "link_1", "link_2", "link_3", "link_4"],
    }
    assert result["joint_group"] == {
        "joint_names": [f"joint_a{i}" for i in range(2, 8)],
        "tool0_matches_environment": True,
    }

    # lbr_iiwa_14_r820.urdf joint_a2; acceleration and jerk are the URDF parser's defaults
    assert result["joint_limits"] == {
        "lower": -2.0942,
        "upper": 2.0942,
        "velocity": 1.4834,
        "acceleration": 0.5 * 1.4834,
        "jerk": 1000.0,
    }
    assert result["link_flags"] == {"before": (True, True), "after_commands": (False, False)}
    assert result["state_timestamps_equal"]

    # upstream EnvFindTCPUnit + the SRDF group_tcps (lbr_iiwa_14_r820.srdf:36-44)
    tcp = result["tcp"]
    assert tcp["explicit"] == [0.0, 0.0, 0.1]
    assert tcp["laser_translation"] == [1.0, 0.1, 1.0]
    assert tcp["laser_rotation_error"] <= ex.TCP_ROTATION_TOL
    assert tcp["welder"] == [
        [1.0, 0.0, 0.0, 0.1],
        [0.0, 1.0, 0.0, 1.0],
        [0.0, 0.0, 1.0, 0.2],
        [0.0, 0.0, 0.0, 1.0],
    ]
    assert tcp["unresolved_before_callback"] == "Could not find tcp by name laser_callback'!"
    assert tcp["callback"] == [0.0, 0.0, 0.1]
    assert tcp["link_name"].startswith("The tcp offset name 'tool0' should not be an existing link")
    assert tcp["unknown"] == "Could not find tcp by name unknown'!"

    # upstream TesseractCommonUnit ManipulatorInfo
    assert result["manipulator_info"] == {
        "default_empty": True,
        "combined": {
            "manipulator": "manipulator",
            "manipulator_ik_solver": "OPWInvKin",
            "working_frame": "base_link",
            "tcp_frame": "tool0",
            "tcp_offset": [0.0, 0.0, 0.25],
        },
        "combined_empty": False,
        "one_field_missing_empty": [True, True, True],
    }


@pytest.mark.basic
def test_plugin_configuration_example():
    result = tesseract_robotics.examples.plugin_configuration_example()

    # contact_manager_plugins.yaml, built as Bullet, FCL and Coal parts merged with insert
    contact = result["contact_managers"]
    assert contact["empty"] == {"new": True, "part": False, "merged": False, "cleared": True}
    assert contact["merged"] == {
        "search_paths": ["/usr/local/lib"],
        "search_libraries": [
            "tesseract_collision_bullet_factories",
            "tesseract_collision_fcl_factories",
            "tesseract_collision_coal_coal_factories",
        ],
        "discrete_default": "BulletDiscreteBVHManager",
        "discrete_plugins": {
            "BulletDiscreteBVHManager": "BulletDiscreteBVHManagerFactory",
            "BulletDiscreteSimpleManager": "BulletDiscreteSimpleManagerFactory",
            "CoalDiscreteBVHManager": "CoalDiscreteBVHManagerFactory",
            "FCLDiscreteBVHManager": "FCLDiscreteBVHManagerFactory",
        },
        "continuous_default": "BulletCastBVHManager",
        "continuous_plugins": {
            "BulletCastBVHManager": "BulletCastBVHManagerFactory",
            "BulletCastSimpleManager": "BulletCastSimpleManagerFactory",
            "CoalCastBVHManager": "CoalCastBVHManagerFactory",
        },
    }
    # wheels strip search_paths from the shipped YAML, so compare the rest
    assert contact["matches_shipped_except_search_paths"]
    # applied to a URDF-only environment: every manager is created by name
    assert contact["managers_before"] == {"discrete": None, "continuous": None}
    assert contact["applied"]
    assert contact["environment_info_equal"]
    assert contact["created"] == {
        "BulletDiscreteBVHManager": "BulletDiscreteBVHManager",
        "BulletDiscreteSimpleManager": "BulletDiscreteSimpleManager",
        "FCLDiscreteBVHManager": "FCLDiscreteBVHManager",
        "CoalDiscreteBVHManager": "CoalDiscreteBVHManager",
        "BulletCastBVHManager": "BulletCastBVHManager",
        "BulletCastSimpleManager": "BulletCastSimpleManager",
        "CoalCastBVHManager": "CoalCastBVHManager",
    }

    # upstream ProfilePluginInfoUnit fixture (tesseract_common_unit.cpp:1268-1298)
    profiles = result["profiles"]
    assert profiles["empty"] == {"new": True, "part": False, "merged": False, "cleared": True}
    assert profiles["merged"] == {
        "search_paths": ["/usr/local/lib"],
        "search_libraries": ["tesseract_collision"],
        "plugin_infos": {"manipulator": {"KDLFwdKin": "Profile", "KDLInvKin": "Profile"}},
    }
    assert profiles["equals_single_build"]

    # config/task_composer_plugins.yaml: the executor block, and two of its task entries
    task_composer = result["task_composer"]
    assert task_composer["empty"] == {"new": True, "part": False, "merged": False, "cleared": True}
    assert task_composer["merged"] == {
        "search_paths": ["/usr/local/lib"],
        "search_libraries": [
            "tesseract_task_composer_factories",
            "tesseract_task_composer_planning_factories",
            "tesseract_task_composer_taskflow_factories",
        ],
        "executor_default": "TaskflowExecutor",
        "executor_plugins": {
            "TaskflowExecutor": ("TaskflowTaskComposerExecutorFactory", "threads: 5")
        },
        "task_plugins": {
            "FreespacePipeline": "PipelineTaskFactory",
            "TrajOptPipeline": "PipelineTaskFactory",
        },
    }

    # TaskComposerPluginFactory introspection of the shipped config
    factory = result["factory"]
    assert factory["default_executor"] == "TaskflowExecutor"
    assert factory["mirrored_tasks_match"]
    assert factory["configured_classes_available"]
    assert factory["pipelines_are_configured"]
    assert factory["num_pipelines"] > 0


GEOMETRY_SHOWCASE_LINKS = (
    "box_link",
    "sphere_link",
    "cylinder_link",
    "capsule_link",
    "cone_link",
    "mesh_link",
    "convex_mesh_link",
    "loaded_mesh_link",
    "loaded_convex_link",
)


@pytest.mark.basic
def test_geometry_showcase_example():
    robot = tesseract_robotics.examples.geometry_showcase_example()["robot"]
    assert set(GEOMETRY_SHOWCASE_LINKS) <= set(robot.get_link_names())


@pytest.mark.basic
def test_pointcloud_octree_collision_example():
    # The shipped sample.ply lives in the source tree (docs/assets/) — it
    # isn't bundled with the wheel — so pass the repo-root path explicitly
    # rather than relying on the example's source-checkout default.
    from pathlib import Path

    repo_root = Path(__file__).resolve().parents[2]
    cloud = repo_root / "docs" / "assets" / "sample.ply"
    outcome = tesseract_robotics.examples.pointcloud_octree_collision_example(cloud)
    assert outcome["colliding_contacts"] > 0
    assert outcome["aware_contacts"] == 0


@pytest.mark.basic
@pytest.mark.parametrize("resolution", [0.02, 0.01], ids=["cli-default", "documented-fine"])
def test_pointcloud_octree_fine_resolutions_plan(resolution):
    """More voxels, more QP rows: OSQP needs ~19k / ~42k iterations here, past its default 8192."""
    from pathlib import Path

    cloud = Path(__file__).resolve().parents[2] / "docs" / "assets" / "sample.ply"
    module = importlib.import_module(
        "tesseract_robotics.examples.pointcloud_octree_collision_example"
    )
    assert module.run(cloud, resolution=resolution)["aware_contacts"] == 0


@pytest.mark.basic
def test_sdf_collision_example():
    # Self-contained: the example generates its own URDF/SRDF/contact-manager YAML
    # into a temp dir, so there is no support-data dependency to thread through.
    outcome = tesseract_robotics.examples.sdf_collision_example()
    assert outcome["field"].isDiscretized()
    assert outcome["proxy"].calcNumSubShapes() > 0


@pytest.mark.ompl
@pytest.mark.planning
def test_freespace_ompl_example():
    outcome = tesseract_robotics.examples.freespace_ompl_example()
    assert_trajectory_valid(outcome["robot"], outcome["result"], FREESPACE_GOAL)


@pytest.mark.planning
def test_basic_cartesian_example():
    outcome = tesseract_robotics.examples.basic_cartesian_example()
    assert_trajectory_valid(outcome["robot"], outcome["result"])


@pytest.mark.planning
def test_glass_upright_example():
    outcome = tesseract_robotics.examples.glass_upright_example()
    assert_trajectory_valid(outcome["robot"], outcome["result"], FREESPACE_GOAL)


@pytest.mark.planning
def test_pick_and_place_example():
    outcome = tesseract_robotics.examples.pick_and_place_example()
    # The pick ends with the tool at the part, by design: its contact is the goal, not a fault,
    # so only the place phase, planned with the part attached, is collision-checked.
    assert_trajectory_valid(
        Robot.build(outcome["pick_env"]), outcome["pick_result"], check_collision=False
    )
    assert_trajectory_valid(outcome["robot"], outcome["place_result"])


@pytest.mark.planning
def test_car_seat_example():
    outcome = tesseract_robotics.examples.car_seat_example()
    # The pick ends with the tool at the part, by design: its contact is the goal, not a fault,
    # so only the place phase, planned with the part attached, is collision-checked.
    assert_trajectory_valid(
        Robot.build(outcome["pick_env"]), outcome["pick_result"], check_collision=False
    )
    assert_trajectory_valid(outcome["robot"], outcome["place_result"])


@pytest.mark.planning
def test_car_seat_ifopt_example():
    # The puzzle's ifopt run has no end-to-end test: it peaks at 3.2 GiB until the conda
    # package ships tesseract_planning#787.
    outcome = tesseract_robotics.examples.car_seat_example(pipeline="TrajOptIfoptPipeline")
    # The pick ends with the tool at the part, by design: its contact is the goal, not a fault,
    # so only the place phase, planned with the part attached, is collision-checked.
    assert_trajectory_valid(
        Robot.build(outcome["pick_env"]), outcome["pick_result"], check_collision=False
    )
    assert_trajectory_valid(outcome["robot"], outcome["place_result"])


@pytest.mark.planning
def test_puzzle_piece_auxillary_axes_example():
    outcome = tesseract_robotics.examples.puzzle_piece_auxillary_axes_example()
    assert_trajectory_valid(outcome["robot"], outcome["result"], group="manipulator_aux")


@pytest.mark.planning
def test_raster_example():
    outcome = tesseract_robotics.examples.raster_example()
    assert_trajectory_valid(outcome["robot"], outcome["result"])


@pytest.mark.planning
def test_online_planning_example():
    outcome = tesseract_robotics.examples.online_planning_example()
    assert len(outcome["trajectories"]) == ONLINE_ITERATIONS
    for tick, result in zip(outcome["ticks"], outcome["trajectories"], strict=True):
        # The person stood elsewhere for each plan: validate against where it stood then.
        online_planning_scene.move_person(outcome["robot"].env, tick)
        assert_trajectory_valid(outcome["robot"], result, ONLINE_GOAL)
    # The arm, checked against the person, bends around it: start and target hold it at zero,
    # so any arm motion is avoidance. Measured: 0.35 rad of joint_2 in the tick 19 and 29 plans.
    arm_motion_rad = max(
        np.abs(np.array([point.positions for point in result.trajectory])[:, 2:]).max()
        for result in outcome["trajectories"]
    )
    assert arm_motion_rad > ONLINE_ARM_MOTION_RAD


# Least arm motion, off the arm's zero start and target joints, that run()'s plans must show
# [rad]: the arm takes part in avoiding the person, not the gantry alone.
ONLINE_ARM_MOTION_RAD = 0.1

# run()'s default replanning cycles of online_planning_example, and of the SQP example: the
# run's laps of the person's walk.
ONLINE_ITERATIONS = 5
SQP_REPLANS = online_planning_scene.ticks_per_run()


@pytest.mark.planning
def test_online_planning_sqp_example():
    outcome = tesseract_robotics.examples.online_planning_sqp_example()
    assert len(outcome["trajectories"]) == 1 + SQP_REPLANS
    robot, names = outcome["robot"], outcome["joint_names"]
    final = outcome["plans"][-1]
    online_planning_scene.move_person(robot.env, outcome["ticks"][-1])
    result = PlanningResult(
        successful=True, trajectory=[TrajectoryPoint(list(names), row) for row in final]
    )
    # A few SQP steps per tick do not promise hard feasibility: the plan may sit inside the 0.1 m
    # margin. Limits and the goal are checked here; that every tick keeps the margin is
    # test_online_planning_sqp_example's.
    assert_trajectory_valid(robot, result, ONLINE_GOAL, check_collision=False)
    # As in the task composer variant, any arm motion is avoidance. Measured: 0.43 rad of
    # joint_2 at the ticks the person reaches the near end.
    arm_motion_rad = np.abs(np.asarray(outcome["plans"])[:, :, 2:]).max()
    assert arm_motion_rad > ONLINE_ARM_MOTION_RAD


@pytest.mark.planning
def test_freespace_hybrid_example():
    outcome = tesseract_robotics.examples.freespace_hybrid_example()
    assert_trajectory_valid(outcome["robot"], outcome["result"], FREESPACE_GOAL)


@pytest.mark.planning
def test_freespace_hybrid_ifopt_example():
    outcome = tesseract_robotics.examples.freespace_hybrid_example(use_ifopt=True)
    assert_trajectory_valid(outcome["robot"], outcome["result"], FREESPACE_GOAL)


@pytest.mark.ompl
@pytest.mark.planning
def test_freespace_clearance_objective_example_reports_reasons():
    """The example's `run()`, as shipped, passes its own checks whatever the runner's speed.

    `run()` raises unless each case's OMPL solve ends for the reason it is built to end on, and
    checks its other claims (objective use, clearances) itself. It runs in a fresh process with
    its defaults. `default` has no exit but the cap and `convergence` fires at its tenth solve, so
    neither depends on the stream. `threshold` takes its threshold from the first cost the planner
    judges, one double above it: the loop ends at the first solution, before the deadline, on any
    draw.
    """
    from tests.tesseract_motion_planners.ompl_helpers import run_child

    cases = run_child(
        __name__, "_child_clearance_run", timeout_s=_seed_report().SEED_CHILD_TIMEOUT_S
    )
    for name, tokens in REASONS_AS_BUILT.items():
        assert _reasons(*cases[name]["termination"]) == _reasons(*tokens), name
    threshold = cases["threshold"]
    assert threshold["deadline_reached"] == [False]
    assert threshold["first_path_cost_rad"] > 0
    assert threshold["cost_threshold_rad"] == math.nextafter(
        threshold["first_path_cost_rad"], math.inf
    )


def _child_clearance_run() -> dict:
    """The example's `run()` with its defaults in this (fresh) process; each case's report."""
    from tesseract_robotics.motion_planners_ompl import toString

    cases = _clearance_example().run()
    report = {
        name: {
            "termination": [toString(r) for r in cases[name]["termination"]],
            "deadline_reached": cases[name]["deadline_reached"],
        }
        for name in REASONS_AS_BUILT
    }
    for key in ("first_path_cost_rad", "cost_threshold_rad"):
        report["threshold"][key] = cases["threshold"][key]
    return report


# The first-path tests' solution count: the loop stops after the first solution, so the reason says
# whether the planner's strict test held for that path (OBJECTIVE_SATISFIED) or not (MAX_SOLUTIONS).
FIRST_SOLUTION = 1


def _child_first_path(exact: bool, num_planners: int) -> dict:
    """The `threshold` case's first path, judged at its own cost (`exact`) or one double above.

    Returns the reason tokens, the objective's verdicts, and whether `first_path_cost_rad` raised
    `FirstPathNotPricedError` before the planner judged any cost.
    """
    from tesseract_robotics.motion_planners_ompl import toString

    ex = _clearance_example()
    unpriced: list[bool] = []

    class AtTheCost(ex.FirstPathThreshold):
        def __init__(self, si):
            super().__init__(si)
            with pytest.raises(ex.FirstPathNotPricedError):
                self.first_path_cost_rad  # noqa: B018  (the property raises)
            unpriced.append(True)

        def threshold_for(self, first_cost_rad):
            return first_cost_rad if exact else super().threshold_for(first_cost_rad)

    composer = ex.TaskComposer.from_config()
    composer.warmup([ex.PIPELINE])
    profile = ex.LengthAndClearanceProfile(None)
    profile.objective_class = AtTheCost
    case = ex.run_case(
        f"first path, exact={exact}",
        profile,
        ex.PLANNING_TIME_S,
        composer=composer,
        num_planners=num_planners,
        max_solutions=FIRST_SOLUTION,
    )
    return {
        "termination": [toString(r) for r in case["termination"]],
        "verdicts": profile.objective.verdicts,
        "unpriced_raised": unpriced == [True],
    }


def _first_path(exact: bool, num_planners: int) -> dict:
    from tests.tesseract_motion_planners.ompl_helpers import run_child

    return run_child(
        __name__,
        "_child_first_path",
        exact,
        num_planners,
        timeout_s=_seed_report().SEED_CHILD_TIMEOUT_S,
    )


@pytest.mark.ompl
@pytest.mark.planning
def test_first_path_threshold_is_met_one_double_above_the_path():
    """One double above the first path's own cost, the planner's strict test holds for it.

    With the example's planners: OMPL 2 judges each path they file, and the first one counts.
    """
    judged = _first_path(exact=False, num_planners=_clearance_example().NUM_PLANNERS)
    assert judged["unpriced_raised"]
    assert judged["termination"] == ["OBJECTIVE_SATISFIED"]
    cost, verdict = judged["verdicts"][0]
    assert cost > 0
    assert verdict is True


@pytest.mark.ompl
@pytest.mark.planning
def test_first_path_threshold_at_the_paths_own_cost_is_not_met():
    """At the first path's own cost the strict test fails: the threshold must sit above it.

    One planner: a second one may file a cheaper path, which meets the threshold.
    """
    judged = _first_path(exact=True, num_planners=1)
    assert judged["termination"] == ["MAX_SOLUTIONS"]
    # One path, so one cost, however often OMPL asks about it.
    ((cost, verdict),) = {tuple(judgement) for judgement in judged["verdicts"]}
    assert cost > 0
    assert verdict is False


def _seed_report():
    """`scripts/ompl_seed_report.py`: whether the seed reaches the planner, its child bounds.

    Imported on use: it imports the clearance example, whose bindings the default env lacks.
    """
    from tests.tesseract_motion_planners.ompl_helpers import REPO_ROOT

    scripts = str(REPO_ROOT / "scripts")
    if scripts not in sys.path:
        sys.path.insert(0, scripts)
    return importlib.import_module("ompl_seed_report")


def _clearance_example():
    return importlib.import_module(
        "tesseract_robotics.examples.freespace_clearance_objective_example"
    )


def _reasons(*tokens):
    from tesseract_robotics.motion_planners_ompl import terminationReasonFromString

    return [terminationReasonFromString(token) for token in tokens]


# Each case's reason when it ends as it is built to; canned, nothing is planned.
REASONS_AS_BUILT = {
    "default": ("TIME_LIMIT",),
    "threshold": ("OBJECTIVE_SATISFIED",),
    "convergence": ("COST_CONVERGED",),
}
# m: a canned closest approach clear of the cube.
CANNED_CLEARANCE_M = 0.03


# rad: a canned first path's cost, as the planner would judge it.
CANNED_FIRST_PATH_COST_RAD = 3.0


class _JudgedStandIn:
    """The `threshold` case's objective after a canned plan: its verdicts and its threshold."""

    def __init__(self, verdicts, cost_threshold_rad):
        self.verdicts = verdicts
        self.cost_threshold_rad = cost_threshold_rad

    def threshold_for(self, first_cost_rad):
        return math.nextafter(first_cost_rad, math.inf)

    @property
    def first_path_cost_rad(self):
        return self.verdicts[0][0]

    def getCostThreshold(self):
        return SimpleNamespace(value=lambda: self.cost_threshold_rad)


def _judged_once():
    cost = CANNED_FIRST_PATH_COST_RAD
    return _JudgedStandIn([(cost, True)], math.nextafter(cost, math.inf))


def _canned_run(monkeypatch, reasons, planned_order=None, judged=_judged_once, **run_kwargs):
    """`run()` on canned cases: `reasons` per case name, no planning and no clearance scan.

    Each (name, planners) planned is appended to `planned_order`; the `threshold` profile's
    objective is `judged()`.
    """
    ex = _clearance_example()
    planned_order = [] if planned_order is None else planned_order

    def planned(name, ompl_profile, _planning_time_s, *, composer, num_planners):
        planned_order.append((name, num_planners))
        if isinstance(ompl_profile, ex.LengthAndClearanceProfile):
            ompl_profile.objective_calls += 1
            ompl_profile.objective = judged()
        return {"robot": None, "result": None, "termination": _reasons(*reasons[name])}

    clearance = ex.Clearance(
        cube="cube_0",
        link="link_7",
        distance_m=CANNED_CLEARANCE_M,
        robot_point_m=np.zeros(3),
        cube_point_m=np.zeros(3),
    )
    monkeypatch.setattr(ex, "run_case", planned)
    monkeypatch.setattr(ex, "closest_approaches", lambda _robot, _result: [clearance])
    # The stand-in is the `threshold` case's objective: `run()` accepts it as a FirstPathThreshold.
    monkeypatch.setattr(ex, "FirstPathThreshold", _JudgedStandIn)
    return ex.run(composer=SimpleNamespace(warmup=lambda _pipelines: None), **run_kwargs)


@pytest.mark.ompl
def test_clearance_run_plans_every_case_with_the_same_planners(monkeypatch):
    """No case is seeded or reordered: `_cases()` order, `NUM_PLANNERS` each."""
    ex = _clearance_example()
    planned_order: list = []
    cases = _canned_run(monkeypatch, REASONS_AS_BUILT, planned_order)
    assert planned_order == [
        ("default", ex.NUM_PLANNERS),
        ("threshold", ex.NUM_PLANNERS),
        ("convergence", ex.NUM_PLANNERS),
    ]
    assert cases["threshold"]["first_path_cost_rad"] == CANNED_FIRST_PATH_COST_RAD
    assert cases["threshold"]["cost_threshold_rad"] == math.nextafter(
        CANNED_FIRST_PATH_COST_RAD, math.inf
    )


@pytest.mark.ompl
def test_clearance_run_races_only_when_asked(monkeypatch):
    """`cost_threshold=COST_THRESHOLD` runs the fixed-threshold race; a miss raises its named error.

    Canned: the race's miss is `TIME_LIMIT` on the `threshold` case; nothing is planned.
    """
    ex = _clearance_example()
    missed = {**REASONS_AS_BUILT, "threshold": ("TIME_LIMIT",)}
    with pytest.raises(ex.TerminationReasonError, match="threshold case ended on \\[TIME_LIMIT\\]"):
        _canned_run(monkeypatch, missed, cost_threshold=ex.COST_THRESHOLD)


@pytest.mark.ompl
@pytest.mark.parametrize(
    "judged",
    [
        pytest.param(
            lambda: _JudgedStandIn(
                [(CANNED_FIRST_PATH_COST_RAD, True), (CANNED_FIRST_PATH_COST_RAD + 1.0, True)],
                math.nextafter(CANNED_FIRST_PATH_COST_RAD + 1.0, math.inf),
            ),
            id="threshold from the second cost",
        ),
        pytest.param(
            lambda: _JudgedStandIn([(CANNED_FIRST_PATH_COST_RAD, True)], math.inf),
            id="threshold not from the first cost",
        ),
        pytest.param(lambda: _JudgedStandIn([], math.inf), id="no cost judged"),
    ],
)
def test_clearance_run_refuses_a_threshold_not_from_the_first_path(monkeypatch, judged):
    ex = _clearance_example()
    with pytest.raises(ex.ThresholdNotFromFirstPathError):
        _canned_run(monkeypatch, REASONS_AS_BUILT, judged=judged)


@pytest.mark.ompl
def test_clearance_run_accepts_every_path_its_planners_file(monkeypatch):
    """OMPL 2 judges each path a planner files, then the cheapest: only the first sets the threshold."""
    first = CANNED_FIRST_PATH_COST_RAD

    def judged():
        return _JudgedStandIn(
            [(first, True), (first + 1.0, False), (first, True)], math.nextafter(first, math.inf)
        )

    cases = _canned_run(monkeypatch, REASONS_AS_BUILT, judged=judged)
    assert cases["threshold"]["first_path_cost_rad"] == first


@pytest.mark.ompl
def test_clearance_run_passes_when_each_case_ends_as_built(monkeypatch):
    cases = _canned_run(monkeypatch, REASONS_AS_BUILT)
    for name, tokens in REASONS_AS_BUILT.items():
        assert cases[name]["termination"] == _reasons(*tokens)


@pytest.mark.parametrize(
    ("case", "tokens"),
    [
        pytest.param("default", ("OBJECTIVE_SATISFIED",), id="default ended before the cap"),
        pytest.param("threshold", ("TIME_LIMIT",), id="threshold missed, cap ended it"),
        pytest.param("threshold", ("COST_CONVERGED",), id="threshold case converged"),
        pytest.param("convergence", ("TIME_LIMIT",), id="convergence never fired"),
        pytest.param("threshold", ("OBJECTIVE_SATISFIED", "TIME_LIMIT"), id="a second segment"),
    ],
)
@pytest.mark.ompl
def test_clearance_run_refuses_a_case_ending_on_another_reason(monkeypatch, case, tokens):
    """`run()` judges the reasons its plans report: canned, nothing planned and no clock read."""
    ex = _clearance_example()
    reasons = {**REASONS_AS_BUILT, case: tokens}
    with pytest.raises(ex.TerminationReasonError) as refused:
        _canned_run(monkeypatch, reasons)
    message = str(refused.value)
    assert case in message
    for token in (*tokens, *REASONS_AS_BUILT[case]):
        assert token in message


@pytest.mark.ompl
@pytest.mark.parametrize("count", [0, 2])
def test_clearance_node_lookup_needs_exactly_one_info(count):
    from tesseract_robotics.planning.composer import PlanningResult

    ex = _clearance_example()
    info = SimpleNamespace(name=ex.OMPL_NODE)
    with pytest.raises(ex.NodeInfoMissingError):
        ex.node_info(PlanningResult(successful=True, task_infos=[info] * count), ex.OMPL_NODE)


@pytest.mark.ompl
def test_clearance_scan_names_a_cube_out_of_reach():
    """A path that stays at the start pose never comes within reach of the far cubes.

    The cubes sit at joint_a1 -0.85 ... 0.85; parked at -1.2 rad the arm is beyond the report
    distance of the far side's, so the scan has no closest approach for them. Nothing is planned.
    """
    ex = _clearance_example()
    robot, _program = ex._scene()
    parked = [SimpleNamespace(positions=ex.JOINT_START)] * 2
    with pytest.raises(ex.CubeOutOfReachError, match=f"cube_{len(ex.CUBES) - 1}"):
        ex.closest_approaches(robot, parked)


@pytest.mark.ompl
def test_freespace_clearance_objective_cases_share_the_ompl_margin():
    """Every case's OMPL profile checks states at the profile helpers' collision margin.

    The cases may differ only in how the optimize loop ends: a Python profile starts with no
    margin, and without the helpers' margin its paths may touch the cubes. Only `threshold`
    prices clearance, so only it reaches past the margin.
    """
    ex = importlib.import_module(
        "tesseract_robotics.examples.freespace_clearance_objective_example"
    )
    from tesseract_robotics.planning.profiles import OMPL_DEFAULT_NAMESPACE

    def planned_profile(ompl_profile):
        profiles = ex._profiles(
            ex.PLANNING_TIME_S, ompl_profile, num_planners=ex.NUM_PLANNERS, sqp_callback=None
        )
        (by_name,) = profiles.getAllProfileEntries()[OMPL_DEFAULT_NAMESPACE].values()
        return by_name[ex.PROFILE]

    profiles = {name: planned_profile(ompl_profile) for name, ompl_profile in ex._cases()}

    assert set(profiles) == {"default", "threshold", "convergence"}
    margins = {p.contact_manager_config.default_margin for p in profiles.values()}
    assert margins == {profiles["default"].contact_manager_config.default_margin}
    assert None not in margins
    assert [name for name, p in profiles.items() if p.clearance_distance > 0] == ["threshold"]


@pytest.mark.planning
def test_chain_example():
    outcome = tesseract_robotics.examples.chain_example()
    assert_trajectory_valid(outcome["robot"], outcome["result"])


# === Low-Level API Examples ===


def _lowlevel_result(outcome) -> PipelineResult:
    """A low-level example's output program as a result `assert_trajectory_valid` takes."""
    program = outcome["trajectory"]
    return PipelineResult(outcome["success"], "", program, trajectory_states(program))


@pytest.mark.lowlevel
@pytest.mark.basic
def test_lowlevel_collision_example():
    low = tesseract_robotics.examples.tesseract_collision_c_api_example()["sweep"]
    _assert_collision_sweep(low)
    high = tesseract_robotics.examples.tesseract_collision_example()["sweep"]
    for low_step, high_step in zip(low, high, strict=True):
        assert low_step["joint_1_rad"] == high_step["joint_1_rad"]
        low_contacts = {(str(a), str(b)): d for a, b, d in low_step["contacts"]}
        high_contacts = {(str(a), str(b)): d for a, b, d in high_step["contacts"]}
        assert low_contacts.keys() == high_contacts.keys()
        for pair, distance in low_contacts.items():
            assert abs(distance - high_contacts[pair]) <= COLLISION_PORT_PARITY_TOL_M


@pytest.mark.lowlevel
@pytest.mark.basic
def test_lowlevel_kinematics_example():
    outcome = tesseract_robotics.examples.tesseract_kinematics_c_api_example()
    assert outcome["solutions"], "OPW found no IK solution"
    for reached in outcome["solution_tool0"]:
        np.testing.assert_allclose(reached, outcome["target"], rtol=0, atol=OPW_IK_TOL)


@pytest.mark.lowlevel
@pytest.mark.basic
def test_lowlevel_scene_graph_example():
    outcome = tesseract_robotics.examples.scene_graph_c_api_example()
    assert outcome["joint_a4_parent"] == "base_link"
    moved = outcome["env"].getSceneGraph().getJoint("moved_link_joint")
    assert (moved.parent_link_id, moved.child_link_id) == ("link_1", "link_4")
    # The traversal from the root reaches every link of the edited graph.
    assert outcome["tree_links"] == set(outcome["env"].getLinkIds())


@pytest.mark.ompl
@pytest.mark.lowlevel
@pytest.mark.planning
def test_lowlevel_freespace_ompl_example():
    tesseract_robotics.examples.freespace_ompl_c_api_example()


@pytest.mark.lowlevel
@pytest.mark.planning
def test_lowlevel_basic_cartesian_example():
    tesseract_robotics.examples.basic_cartesian_c_api_example()


@pytest.mark.lowlevel
@pytest.mark.planning
def test_lowlevel_glass_upright_example():
    tesseract_robotics.examples.glass_upright_c_api_example()


@pytest.mark.lowlevel
@pytest.mark.planning
def test_lowlevel_puzzle_piece_example():
    outcome = tesseract_robotics.examples.puzzle_piece_c_api_example()
    assert_trajectory_valid(Robot.build(outcome["env"]), outcome["result"])


@pytest.mark.lowlevel
@pytest.mark.planning
def test_lowlevel_pick_and_place_example():
    tesseract_robotics.examples.pick_and_place_c_api_example()


@pytest.mark.lowlevel
@pytest.mark.planning
def test_lowlevel_car_seat_example():
    tesseract_robotics.examples.car_seat_c_api_example()


@pytest.mark.lowlevel
@pytest.mark.planning
def test_lowlevel_puzzle_piece_auxillary_axes_example():
    outcome = tesseract_robotics.examples.puzzle_piece_auxillary_axes_c_api_example()
    assert_trajectory_valid(Robot.build(outcome["env"]), outcome["result"], group="manipulator_aux")


@pytest.mark.planning
def test_pythonic_api_example():
    outcome = tesseract_robotics.examples.pythonic_api_example()
    assert_trajectory_valid(outcome["robot"], outcome["result"], PYTHONIC_HOME)
    # One pose two ways: a quarter turn about z as a quaternion, and rotation_z of the
    # rounded FACTORY_YAW_RAD; they differ by the rounding alone.
    built, factored = outcome["from_quaternion"], outcome["from_factories"]
    np.testing.assert_allclose(built.translation, factored.translation, rtol=0, atol=0)
    assert _rotation_angle(built, factored) == pytest.approx(
        np.pi / 2 - FACTORY_YAW_RAD, abs=OPW_IK_TOL
    )


@pytest.mark.lowlevel
@pytest.mark.planning
def test_lowlevel_planning_composer_example():
    outcome = tesseract_robotics.examples.tesseract_planning_composer_c_api_example()
    assert_trajectory_valid(Robot.build(outcome["env"]), _lowlevel_result(outcome))


@pytest.mark.lowlevel
@pytest.mark.planning
def test_lowlevel_planning_lowlevel_example():
    outcome = tesseract_robotics.examples.tesseract_planning_lowlevel_c_api_example()
    assert_trajectory_valid(Robot.build(outcome["env"]), _lowlevel_result(outcome))


@pytest.mark.lowlevel
@pytest.mark.planning
def test_lowlevel_descartes_raster_example():
    outcome = tesseract_robotics.examples.descartes_raster_c_api_example()
    assert_trajectory_valid(Robot.build(outcome["env"]), _lowlevel_result(outcome))


@pytest.mark.lowlevel
@pytest.mark.planning
def test_lowlevel_trajopt_ifopt_example():
    outcome = tesseract_robotics.examples.tesseract_planning_lowlevel_trajopt_ifopt_example()
    assert_trajectory_valid(Robot.build(outcome["env"]), _lowlevel_result(outcome))


# OMPL seeds whose TrajOptIfopt trajectory TOTG could not parameterize ("Negative path
# velocity"); the example now uses ISP, which accepted all of seeds 1-200 (#103). Each case
# replays its old failure deterministically, so a return to a fragile parameterization fails
# here.
SEEDS_THAT_BROKE_TOTG = (1, 9, 16, 22, 23, 30, 38)


@pytest.mark.ompl
@pytest.mark.lowlevel
@pytest.mark.planning
@pytest.mark.parametrize("seed", SEEDS_THAT_BROKE_TOTG)
def test_lowlevel_trajopt_ifopt_example_on_seeds_that_broke_totg(seed):
    from tesseract_robotics.motion_planners_ompl import RNG_setSeed

    RNG_setSeed(seed)
    outcome = tesseract_robotics.examples.tesseract_planning_lowlevel_trajopt_ifopt_example()
    assert_trajectory_valid(Robot.build(outcome["env"]), _lowlevel_result(outcome))


# OMPL seeds (of 1-100) whose TrajOpt-smoothed path touched the sphere and failed the
# pipeline's DiscreteContactCheckTask while the TrajOpt cost had no clearance margin; with
# the 5 mm cost margin each keeps 5.0-5.9 mm of clearance (#103). Each replays its old
# failure deterministically where the seed reaches OMPL (Linux, macOS).
SEEDS_THAT_GRAZED_THE_SPHERE = (39, 43, 96)


@pytest.mark.ompl
@pytest.mark.planning
@pytest.mark.parametrize("seed", SEEDS_THAT_GRAZED_THE_SPHERE)
def test_freespace_ompl_example_on_seeds_that_grazed_the_sphere(seed):
    from tesseract_robotics.motion_planners_ompl import RNG_setSeed

    RNG_setSeed(seed)
    tesseract_robotics.examples.freespace_ompl_example()


# Joint-space resolution of the clearance scan below. A step moves link_7 a few millimetres;
# the path passes the sphere tangentially, so the sampled minimum sits a small fraction of a
# millimetre above the true one, far inside the 2.5 mm between the assertion and the
# clearances measured (the seed 1-100 figures in the test were taken at this resolution).
CLEARANCE_SCAN_STEP_RAD = 0.005
# Contact reporting distance for the scan: 20x the cost margin, so the clearance is measured
# rather than clipped at the margin.
CLEARANCE_REPORT_DISTANCE_M = 0.1
# TrajOpt collision cost margin of C++ car_seat_example.cpp, TrajOptCollisionConfig(0.005, 50),
# which the planning factories follow; test_trajopt_collision_margins_match_cpp_car_seat pins it.
CAR_SEAT_COST_MARGIN_M = 0.005


def _min_distance_to(obstacle, env, joint_names, positions):
    """Minimum signed distance between any robot link and `obstacle` along a joint path."""
    from tesseract_robotics.collision import (
        ContactRequest,
        ContactResultMap,
        ContactResultVector,
        ContactTestType,
    )
    from tesseract_robotics.common import CollisionMarginData
    from tesseract_robotics.state_solver import OFKTStateSolver

    solver = OFKTStateSolver(env.getSceneGraph())
    manager = env.getDiscreteContactManager()
    manager.setActiveCollisionObjects(env.getActiveLinkIds())
    manager.setCollisionMarginData(CollisionMarginData(CLEARANCE_REPORT_DISTANCE_M))
    closest = np.inf
    for start, end in zip(positions[:-1], positions[1:]):
        steps = max(1, int(np.ceil(np.max(np.abs(end - start)) / CLEARANCE_SCAN_STEP_RAD)))
        for fraction in np.linspace(0.0, 1.0, steps + 1):
            solver.setState(joint_names, start + fraction * (end - start))
            manager.setCollisionObjectsTransform(solver.getState().link_transforms)
            contacts = ContactResultMap()
            manager.contactTest(contacts, ContactRequest(ContactTestType.ALL))
            flat = ContactResultVector()
            contacts.flattenMoveResults(flat)
            for index in range(len(flat)):
                if obstacle in list(flat[index].link_ids):
                    closest = min(closest, flat[index].distance)
    return closest


@pytest.mark.ompl
@pytest.mark.planning
def test_freespace_ompl_example_keeps_half_the_cost_margin_from_the_sphere():
    """The TrajOpt collision cost holds the freespace path off the sphere, whatever path OMPL found.

    With no cost margin the optimizer pulled the path onto the sphere: median clearance 0.17 mm
    over OMPL seeds 1-100, and the pipeline's contact check failed whenever the solver's residual
    came out negative. With the 5 mm margin the least clearance over those seeds was 4.98 mm; the
    cost is soft, so it may settle slightly inside its margin, and half the margin allows for
    that. The assertion needs no seed, so it holds where the seed does not reach OMPL (#103).
    """
    outcome = tesseract_robotics.examples.freespace_ompl_example()
    positions = [np.asarray(point.positions, dtype=float) for point in outcome["result"].trajectory]
    clearance = _min_distance_to(
        "sphere_attached", outcome["robot"].env, outcome["joint_names"], positions
    )
    assert clearance >= CAR_SEAT_COST_MARGIN_M / 2, f"{clearance * 1000:.3f} mm from the sphere"
