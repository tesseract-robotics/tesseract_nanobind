"""
Car Seat Example - Complex Multi-Step Pick & Place with Dynamic Mesh Objects

This example demonstrates advanced Tesseract motion planning for automotive
manufacturing: picking car seats from a staging area and placing them in a
vehicle body. It showcases dynamic scene modification, mesh handling, and
multi-phase planning workflows.

**PIPELINE OVERVIEW**
1. LOAD ENVIRONMENT: 8-DOF robot (linear carriage + 7-axis arm), workcell
2. ADD SEATS: Dynamic mesh loading - visual (DAE) + collision (10 convex STLs per seat)
3. PICK PHASE: Plan freespace motion Home -> Pick1 (above seat_1)
4. ATTACH: Reparent seat_1 from world to end_effector (MoveLinkCommand)
5. PLACE PHASE: Plan transport motion Pick1 -> Place1 with attached object

**KEY CONCEPTS DEMONSTRATED**
1. Dynamic Scene Graph Modification:
   - AddLinkCommand: add objects at runtime
   - MoveLinkCommand: reparent links (attach/detach objects)
   - ModifyAllowedCollisionsCommand: update collision rules

2. Mesh Decomposition for Collision:
   - Visual: single DAE mesh for rendering (high detail)
   - Collision: 10 convex hulls per seat for efficient GJK/EPA collision
   - makeConvexMesh(): converts triangle mesh to convex representation

3. Multi-Phase Planning:
   - Sequential planning phases with environment modifications between
   - Collision checking includes attached geometry after attachment

4. 8-DOF System:
   - carriage_rail: linear prismatic joint (extends workspace)
   - joint_s, l, e, u, r, b, t: 7-DOF arm (Motoman-style naming)

**ROBOT CONFIGURATION (from C++)**
Joint positions defined in getPredefinedPosition():
- Home: all zeros (robot at origin)
- Pick1: carriage=2.22m, arm configured for downward reach at seat_1
- Pick2/Pick3: similar configurations for seats 2 and 3
- Place1: carriage=4.15m (far end), arm oriented for vehicle mounting

**TRAJOPT SETTINGS (from C++)**
Collision constraint: margin=0, buffer=0.005m, coeff=10
Collision cost: margin=0.005m, buffer=0.01m, coeff=50
Solver: PIQP, max_iter=200, min_approx_improve=1e-3

**C++ SOURCE**
tesseract_planning/tesseract_examples/src/car_seat_example.cpp
Author: Levi Armstrong, Southwest Research Institute, July 2019

**RELATED EXAMPLES**
- pick_and_place_example.py: simpler pick-and-place workflow
- glass_upright_example.py: orientation-constrained motion
- lowlevel/car_seat_c_api_example.py: low-level API version with detailed comments
"""

import sys

import numpy as np

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.collision import CollisionEvaluatorType, makeConvexMesh
from tesseract_robotics.command_language import ProfileDictionary
from tesseract_robotics.common import (
    AllowedCollisionMatrix,
    GeneralResourceLocator,
    Isometry3d,
)
from tesseract_robotics.environment import (
    AddLinkCommand,
    ModifyAllowedCollisionsCommand,
    ModifyAllowedCollisionsType,
    MoveLinkCommand,
)
from tesseract_robotics.examples.failures import require_success
from tesseract_robotics.examples.rail_start import rail_start_profile
from tesseract_robotics.geometry import createMeshFromResource
from tesseract_robotics.motion_planners_trajopt import (
    TrajOptDefaultCompositeProfile,
    TrajOptDefaultMoveProfile,
    TrajOptPIQPSolverProfile,
)
from tesseract_robotics.motion_planners_trajopt_ifopt import (
    TrajOptIfoptDefaultCompositeProfile,
    TrajOptIfoptDefaultMoveProfile,
    TrajOptIfoptPIQPSolverProfile,
)
from tesseract_robotics.planning import MotionProgram, Robot, StateTarget, TaskComposer
from tesseract_robotics.planning.profiles import (
    TRAJOPT_IFOPT_DEFAULT_NAMESPACE,
    create_freespace_pipeline_profiles,
)
from tesseract_robotics.scene_graph import (
    Collision,
    Joint,
    JointType,
    Link,
    Visual,
)
from tesseract_robotics.trajopt_ifopt import TrajOptCollisionConfig

# Predefined joint positions from C++ getPredefinedPosition()
# (car_seat_example.cpp: Pick1 at 165-174, Place1 at 198-206, Home from 207)
# All values in radians except carriage_rail (meters)
# Joint order varies - use dict keys for order-independent access
POSITIONS = {
    # Home: all joints at zero (robot at origin, arm extended)
    "Home": {
        "carriage_rail": 0.0,
        "joint_b": 0.0,
        "joint_e": 0.0,
        "joint_l": 0.0,
        "joint_r": 0.0,
        "joint_s": 0.0,
        "joint_t": 0.0,
        "joint_u": 0.0,
    },
    # Pick1: carriage at 2.22m, arm reaching down to seat_1 at (0.5, 2.15, 0.45)
    # joint_s=-3.14 (~-pi): shoulder fully rotated for downward reach
    "Pick1": {
        "carriage_rail": 2.22,
        "joint_b": 0.39,
        "joint_e": 0.0,
        "joint_l": 0.5,
        "joint_r": 0.0,
        "joint_s": -3.14,
        "joint_t": -0.29,
        "joint_u": -1.45,
    },
    # Place1: carriage at 4.15m (far end of rail), arm oriented for vehicle mounting
    "Place1": {
        "carriage_rail": 4.15466,
        "joint_b": 0.537218,
        "joint_e": 0.0189056,
        "joint_l": 0.801223,
        "joint_r": 0.0580309,
        "joint_s": -0.0481182,
        "joint_t": -0.325783,
        "joint_u": -1.2813,
    },
}


TRAJOPT_NS = "TrajOptMotionPlannerTask"

# Collision constraint and cost of the composite profile (car_seat_example.cpp:319-329;
# the TrajOptIfopt branch repeats them at 287-298). Margins and buffers [m], coefficients [-].
CONSTRAINT_MARGIN_M = 0.0
CONSTRAINT_COEFF = 10
CONSTRAINT_BUFFER_M = 0.005
COST_MARGIN_M = 0.005
COST_COEFF = 50
COST_BUFFER_M = 0.01
# Longest valid segment of the LVS_CONTINUOUS collision checks [m] (cpp:322, 328).
LVS_LENGTH_M = 0.1
# SQP loop limits (cpp:338-340; the TrajOptIfopt branch at 307-309): iterations [-],
# minimum approximate improvement and minimum trust-box size [cost units, m].
SOLVER_MAX_ITER = 200
SOLVER_MIN_APPROX_IMPROVE = 1e-3
SOLVER_MIN_TRUST_BOX_SIZE = 1e-3
# Seats: how many, the first one's position and the pitch along x [m] (cpp:135:
# `(0.5 + i, 2.15, 0.45)`), and how many convex collision hulls each has.
SEAT_COUNT = 3
SEAT_FIRST_XYZ_M = (0.5, 2.15, 0.45)
SEAT_PITCH_M = 1.0
SEAT_HULL_COUNT = 10
# Seat yaw: exactly pi, so the rotation block is diag(-1, -1, 1). The C++ example rotates by
# the literal 3.14159 (cpp:134), a rounded pi.
SEAT_YAW_FLIP = -1.0


def create_car_seat_profiles():
    """Create TrajOpt profiles for car seat motion planning.

    Matches C++ car_seat_example.cpp profile settings exactly:
    - collision_constraint: margin=0, coeff=10, LVS_CONTINUOUS, LVS=0.1, buffer=0.005
    - collision_cost: margin=0.005, coeff=50, LVS_CONTINUOUS, LVS=0.1, buffer=0.01
    - solver: PIQP, max_iter=200, min_approx_improve=1e-3, min_trust_box_size=1e-3

    Returns:
        ProfileDictionary with TrajOpt profiles for FREESPACE motions.
    """
    profiles = ProfileDictionary()

    # === Composite Profile (collision config) ===
    composite = TrajOptDefaultCompositeProfile()

    # Collision constraint: margin=0, coeff=10
    composite.collision_constraint_config = TrajOptCollisionConfig(
        CONSTRAINT_MARGIN_M, CONSTRAINT_COEFF
    )
    composite.collision_constraint_config.collision_check_config.type = (
        CollisionEvaluatorType.LVS_CONTINUOUS
    )
    composite.collision_constraint_config.collision_check_config.longest_valid_segment_length = (
        LVS_LENGTH_M
    )
    composite.collision_constraint_config.collision_margin_buffer = CONSTRAINT_BUFFER_M

    # Collision cost: margin=0.005, coeff=50
    composite.collision_cost_config = TrajOptCollisionConfig(COST_MARGIN_M, COST_COEFF)
    composite.collision_cost_config.collision_check_config.type = (
        CollisionEvaluatorType.LVS_CONTINUOUS
    )
    composite.collision_cost_config.collision_check_config.longest_valid_segment_length = (
        LVS_LENGTH_M
    )
    composite.collision_cost_config.collision_margin_buffer = COST_BUFFER_M

    # === Plan/Move Profile ===
    plan = TrajOptDefaultMoveProfile()
    plan.cartesian_cost_config.enabled = False
    plan.cartesian_constraint_config.enabled = True
    plan.joint_cost_config.enabled = False
    plan.joint_constraint_config.enabled = True

    # === Solver Profile (PIQP) ===
    solver = TrajOptPIQPSolverProfile()
    solver.opt_params.max_iter = SOLVER_MAX_ITER
    solver.opt_params.min_approx_improve = SOLVER_MIN_APPROX_IMPROVE
    solver.opt_params.min_trust_box_size = SOLVER_MIN_TRUST_BOX_SIZE

    for name in ["DEFAULT", "FREESPACE"]:
        profiles.addProfile(TRAJOPT_NS, name, composite)
        profiles.addProfile(TRAJOPT_NS, name, plan)
        profiles.addProfile(TRAJOPT_NS, name, solver)

    return profiles


def create_car_seat_ifopt_profiles():
    """Create TrajOptIfopt profiles for `TrajOptIfoptPipeline`.

    From the `if (ifopt_)` branch of the C++ example: the same collision, move and
    solver settings as `create_car_seat_profiles`, on the TrajOptIfopt profile types.

    Returns:
        ProfileDictionary with TrajOptIfopt profiles for FREESPACE motions.
    """
    profiles = ProfileDictionary()

    composite = TrajOptIfoptDefaultCompositeProfile()

    # Collision constraint: margin=0, coeff=10
    composite.collision_constraint_config = TrajOptCollisionConfig(
        CONSTRAINT_MARGIN_M, CONSTRAINT_COEFF
    )
    composite.collision_constraint_config.collision_check_config.type = (
        CollisionEvaluatorType.LVS_CONTINUOUS
    )
    composite.collision_constraint_config.collision_check_config.longest_valid_segment_length = (
        LVS_LENGTH_M
    )
    composite.collision_constraint_config.collision_margin_buffer = CONSTRAINT_BUFFER_M

    # Collision cost: margin=0.005, coeff=50
    composite.collision_cost_config = TrajOptCollisionConfig(COST_MARGIN_M, COST_COEFF)
    composite.collision_cost_config.collision_check_config.type = (
        CollisionEvaluatorType.LVS_CONTINUOUS
    )
    composite.collision_cost_config.collision_check_config.longest_valid_segment_length = (
        LVS_LENGTH_M
    )
    composite.collision_cost_config.collision_margin_buffer = COST_BUFFER_M

    move = TrajOptIfoptDefaultMoveProfile()
    move.cartesian_cost_config.enabled = False
    move.cartesian_constraint_config.enabled = True
    move.joint_cost_config.enabled = False
    move.joint_constraint_config.enabled = True

    solver = TrajOptIfoptPIQPSolverProfile()
    solver.opt_params.max_iter = SOLVER_MAX_ITER
    solver.opt_params.min_approx_improve = SOLVER_MIN_APPROX_IMPROVE
    solver.opt_params.min_trust_box_size = SOLVER_MIN_TRUST_BOX_SIZE

    # C++ names its composite "FREESPACE"; MotionProgram's composite is "DEFAULT".
    for name in ["DEFAULT", "FREESPACE"]:
        profiles.addProfile(TRAJOPT_IFOPT_DEFAULT_NAMESPACE, name, composite)
        profiles.addProfile(TRAJOPT_IFOPT_DEFAULT_NAMESPACE, name, move)
        profiles.addProfile(TRAJOPT_IFOPT_DEFAULT_NAMESPACE, name, solver)

    return profiles


def get_position_vector(joint_names, pos_dict):
    """Get joint position vector from a position dictionary."""
    return np.array([pos_dict[name] for name in joint_names])


def add_seats(robot):
    """Create and add 3 seat links with visual and collision meshes.

    From C++ addSeats(): creates seats at positions (0.5+i, 2.15, 0.45)
    for i=0,1,2, each rotated 180deg around Z (facing robot).

    Mesh decomposition rationale:
    - Visual: single seat.dae for rendering (high polygon, materials)
    - Collision: 10 pre-decomposed convex hulls for efficient GJK/EPA
    - Complex concave geometry cannot use GJK directly
    """
    locator = robot.locator
    visual_resource = locator.locateResource(
        "package://tesseract/support/meshes/car_seat/visual/seat.dae"
    )

    for i in range(SEAT_COUNT):
        seat_name = f"seat_{i + 1}"
        link = Link(seat_name)

        # Visual mesh - use createMeshFromResource to preserve resource/material info
        visual = Visual()
        visual.origin = Isometry3d.Identity()
        visual_meshes = createMeshFromResource(visual_resource)
        if visual_meshes:
            visual.geometry = visual_meshes[0]
        link.addVisual(visual)

        # Collision meshes (10 convex hulls)
        for m in range(1, SEAT_HULL_COUNT + 1):
            collision_url = f"package://tesseract/support/meshes/car_seat/collision/seat_{m}.stl"
            collision_resource = locator.locateResource(collision_url)
            for mesh in createMeshFromResource(collision_resource):
                collision = Collision()
                collision.origin = visual.origin
                collision.geometry = makeConvexMesh(mesh)
                link.addCollision(collision)

        # Fixed joint to world (rotated 180deg around Z, positioned along X)
        joint = Joint(f"joint_seat_{i + 1}")
        joint.parent_link_id = "world"
        joint.child_link_id = seat_name
        joint.type = JointType.FIXED
        transform = np.eye(4)
        transform[0, 0] = transform[1, 1] = SEAT_YAW_FLIP  # 180deg Z rotation
        seat_x, seat_y, seat_z = SEAT_FIRST_XYZ_M
        transform[:3, 3] = [seat_x + i * SEAT_PITCH_M, seat_y, seat_z]
        joint.parent_to_joint_origin_transform = Isometry3d(transform)

        if not robot.env.applyCommand(AddLinkCommand(link, joint)):
            raise RuntimeError(f"Failed to add {seat_name}")

    # Add allowed collisions between seats and end_effector for pick/approach
    # At the pick position, end_effector is very close to the seat
    # Without this, collision checking will reject the goal state
    acm = AllowedCollisionMatrix()
    for i in range(SEAT_COUNT):
        seat_name = f"seat_{i + 1}"
        acm.addAllowedCollision(seat_name, "end_effector", "Adjacent")

    robot.env.applyCommand(ModifyAllowedCollisionsCommand(acm, ModifyAllowedCollisionsType.ADD))
    print("Added 3 seats to environment")


def attach_seat(robot, seat_name="seat_1"):
    """Attach seat to end effector using MoveLinkCommand.

    This demonstrates dynamic scene graph modification during planning:
    1. Get current world transforms for end_effector and seat
    2. Compute relative transform (seat in end_effector frame)
    3. MoveLinkCommand: reparent seat from world to end_effector
    4. Update allowed collision matrix (adjacent links don't collide)

    After this, the seat moves with the robot during transport and
    collision checking accounts for the attached geometry.
    """
    state = robot.env.getState()
    ee_tf = state.link_transforms["end_effector"]
    seat_tf = state.link_transforms[seat_name]

    # Create fixed joint: reparent seat from world to end_effector
    # Compute relative transform: T_ee_seat = T_world_ee^-1 * T_world_seat
    joint = Joint(f"joint_{seat_name}_robot")
    joint.parent_link_id = "end_effector"
    joint.child_link_id = seat_name
    joint.type = JointType.FIXED
    relative_tf = np.linalg.inv(ee_tf.matrix) @ seat_tf.matrix
    joint.parent_to_joint_origin_transform = Isometry3d(relative_tf)

    # MoveLinkCommand: changes parent of existing link in scene graph
    if not robot.env.applyCommand(MoveLinkCommand(joint)):
        raise RuntimeError(f"Failed to attach {seat_name}")

    # Update allowed collision matrix - adjacent links should not collide
    # "Adjacent" = expected contact (gripper-object), "Never" = disabled check
    acm = AllowedCollisionMatrix()
    acm.addAllowedCollision(seat_name, "end_effector", "Adjacent")
    for link in ["cell_logo", "fence", "link_b", "link_r", "link_t"]:
        acm.addAllowedCollision(seat_name, link, "Never")

    robot.env.applyCommand(ModifyAllowedCollisionsCommand(acm, ModifyAllowedCollisionsType.ADD))
    print(f"Attached {seat_name} to end effector")


def plan_motion(
    robot,
    composer,
    joint_names,
    start_pos,
    end_pos,
    phase_name,
    pipeline="TrajOptPipeline",
    profiles=None,
    *,
    start_profile: str = "FREESPACE",
):
    """Plan a motion from start to end position."""
    program = (
        MotionProgram("manipulator", tcp_frame="end_effector", working_frame="base_link")
        .set_joint_names(joint_names)
        .move_to(StateTarget(start_pos, names=joint_names, profile=start_profile))
        .move_to(StateTarget(end_pos, names=joint_names, profile="FREESPACE"))
    )

    print(f"\n=== {phase_name} ===")
    print(f"Planning with {pipeline}...")
    result = composer.plan(robot, program, pipeline=pipeline, profiles=profiles)

    require_success(result, phase_name)
    print(f"{phase_name} OK: {len(result)} waypoints")
    return result


def run(pipeline="TrajOptPipeline", num_planners=None, *, composer: TaskComposer | None = None):
    """Execute the car seat pick-and-place workflow.

    Workflow phases (from C++ CarSeatExample::run()):
    1. Load 8-DOF robot (carriage_rail + 7-axis arm)
    2. Add 3 seats to environment with mesh geometry
    3. PICK: Plan Home -> Pick1 (freespace motion)
    4. ATTACH: Reparent seat_1 to end_effector
    5. PLACE: Plan Pick1 -> Place1 (collision-aware transport)

    Args:
        pipeline: Planning pipeline ("TrajOptPipeline", "TrajOptIfoptPipeline" or
            "FreespacePipeline")
        num_planners: Number of parallel OMPL planners (for FreespacePipeline)

    Returns:
        dict: {pick_result, place_result, pick_env, robot, joint_names} for testing/viz
    """
    # === PHASE 0: LOAD ROBOT ===
    # car_seat_demo: 8-DOF system with linear carriage + 7-axis arm
    robot = Robot.from_urdf(
        "package://tesseract/support/urdf/car_seat_demo.urdf",
        "package://tesseract/support/urdf/car_seat_demo.srdf",
        GeneralResourceLocator(paths=[get_tesseract_resource_path()]),
    )
    print(f"Loaded robot: {robot.env.getName()}")

    # Get joint ordering from SRDF-defined "manipulator" group
    joint_group = robot.env.getJointGroup("manipulator")
    joint_names = list(joint_group.getJointIds())
    print(f"Joint names: {joint_names}")

    # === PHASE 1: ADD SEATS TO ENVIRONMENT ===
    # Low-level mesh loading: visual (DAE) + collision (10 convex STLs per seat)
    add_seats(robot)

    # Get position vectors in correct joint order (from SRDF group)
    home_pos = get_position_vector(joint_names, POSITIONS["Home"])
    pick_pos = get_position_vector(joint_names, POSITIONS["Pick1"])
    place_pos = get_position_vector(joint_names, POSITIONS["Place1"])

    robot.set_joints(POSITIONS["Home"])

    composer = composer or TaskComposer.from_config()

    # Create profiles based on pipeline type
    if "Freespace" in pipeline or "OMPL" in pipeline:
        profiles = create_freespace_pipeline_profiles(num_planners=num_planners)
    elif pipeline == "TrajOptIfoptPipeline":
        profiles = create_car_seat_ifopt_profiles()
    else:
        profiles = create_car_seat_profiles()

    home_profile = "FREESPACE"
    if pipeline == "TrajOptPipeline":
        home_profile = "HOME"
        profiles.addProfile(
            TRAJOPT_NS, home_profile, rail_start_profile(joint_names, "carriage_rail")
        )

    # --8<-- [start:multi_step]
    # === PHASE 2: PICK MOTION ===
    # Plan freespace motion from Home to Pick1 (above seat_1)
    pick_result = plan_motion(
        robot,
        composer,
        joint_names,
        home_pos,
        pick_pos,
        "PICK",
        pipeline,
        profiles,
        start_profile=home_profile,
    )

    # === PHASE 3: ATTACH SEAT ===
    # Update environment state to Pick1, then reparent seat_1 to end_effector
    print("\n=== ATTACH SEAT ===")
    robot.set_joints(POSITIONS["Pick1"])
    # Before the attach: the seat still rests on its conveyor here, for showing the pick.
    pick_env = robot.env.clone()
    attach_seat(robot, "seat_1")

    # === PHASE 4: PLACE MOTION ===
    # Plan transport motion Pick1 -> Place1 with attached seat
    # TrajOpt now includes seat_1 geometry in collision checking
    place_result = plan_motion(
        robot, composer, joint_names, pick_pos, place_pos, "PLACE", pipeline, profiles
    )
    # --8<-- [end:multi_step]

    return {
        "pick_result": pick_result,
        "place_result": place_result,
        "pick_env": pick_env,
        "robot": robot,
        "joint_names": joint_names,
    }


def main() -> int:
    results = run()

    from tesseract_robotics.viewer import TesseractViewer

    with TesseractViewer() as viewer:
        viewer.update_environment(results["robot"].env)
        viewer.update_trajectory(results["place_result"].raw_results)
        print(f"Viewer at {viewer.url}")
        input("Press Enter to exit...")

    print("\nDone!")
    return 0 if results["pick_result"].successful and results["place_result"].successful else 1


if __name__ == "__main__":
    sys.exit(main())
