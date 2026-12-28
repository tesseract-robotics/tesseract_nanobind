"""The UPRIGHT profile matches the C++ glass_upright_example, value for value."""

import numpy as np
from scipy.spatial.transform import Rotation

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.examples.glass_upright_example import END_JOINTS_RAD, START_JOINTS_RAD
from tesseract_robotics.motion_planners_trajopt import TrajOptDefaultMoveProfile
from tesseract_robotics.planning import Robot
from tesseract_robotics.planning.profiles import create_trajopt_upright_profiles

from ..planning_validity import CARTESIAN_ORIENTATION_TOL_RAD

# C++ glass_upright_example.cpp: cartesian_constraint_config.coeff = Constant(6, 1) with
# coeff(0..2) = 0: position free, orientation held with unit weight.
CPP_CARTESIAN_COEFF = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0]


def test_upright_move_profile_matches_cpp_example():
    entries = create_trajopt_upright_profiles().getAllProfileEntries()
    # namespace -> profile type key -> profile name -> profile
    moves = [
        profile
        for by_type in entries.values()
        for by_name in by_type.values()
        for name, profile in by_name.items()
        if name == "UPRIGHT" and isinstance(profile, TrajOptDefaultMoveProfile)
    ]
    assert moves, "no UPRIGHT TrajOptDefaultMoveProfile registered"
    for move in moves:
        assert not move.joint_cost_config.enabled
        assert not move.cartesian_cost_config.enabled
        assert move.cartesian_constraint_config.enabled
        assert np.array_equal(move.cartesian_constraint_config.coeff, CPP_CARTESIAN_COEFF)


def test_glass_endpoints_rotate_about_base_z_with_equal_tilt():
    robot = Robot.from_tesseract_support(
        "lbr_iiwa_14_r820", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )
    start, end = (
        np.asarray(robot.fk("manipulator", joints, "tool0").linear)
        for joints in (START_JOINTS_RAD, END_JOINTS_RAD)
    )
    rotation_vector = Rotation.from_matrix(end @ start.T).as_rotvec()
    assert np.linalg.norm(rotation_vector - [0, 0, 0.8]) <= CARTESIAN_ORIENTATION_TOL_RAD
    assert np.arccos(start[:, 2] @ end[:, 2]) > CARTESIAN_ORIENTATION_TOL_RAD
    # The IIWA's nonzero pitch joints turn about +Y, -Y and +Y respectively.
    tilt = np.pi - (0.2762 + 1.3348 + 1.4959)
    for rotation in (start, end):
        assert abs(np.arccos(-rotation[2, 2]) - tilt) <= CARTESIAN_ORIENTATION_TOL_RAD
