"""Adapt the low-level examples' existing run() results to the gallery."""

from importlib import import_module

from scenes import Scene

from tesseract_robotics.environment import Environment, MoveLinkCommand
from tesseract_robotics.examples.lowlevel.example_support import EnvironmentInitError
from tesseract_robotics.viewer import RecordingPhase, Trajectory

# RViz starts each example at the corresponding standard workcell's camera.
VIEWS = {
    "basic_cartesian_c_api": "basic_cartesian",
    "car_seat_c_api": "car_seat",
    "descartes_raster_c_api": "raster",
    "freespace_ompl_c_api": "freespace_ompl",
    "glass_upright_c_api": "glass_upright",
    "pick_and_place_c_api": "pick_and_place",
    "puzzle_piece_auxillary_axes_c_api": "puzzle_piece_auxillary_axes",
    "puzzle_piece_c_api": "puzzle_piece_auxillary_axes",
    "scene_graph_c_api": "scene_graph",
    "tesseract_planning_composer_c_api": "abb_irb2400",
    "tesseract_planning_lowlevel_c_api": "abb_irb2400",
    "tesseract_planning_lowlevel_trajopt_ifopt": "abb_irb2400",
}

# Descartes returns geometric waypoints. Show ten per second for inspection.
DESCARTES_STEP_S = 0.1


def before_grasp(env: Environment) -> Environment:
    """Restore the cell before the one reparenting command in a two-phase example."""
    commands = env.getCommandHistory()
    grasps = [i for i, command in enumerate(commands) if isinstance(command, MoveLinkCommand)]
    if len(grasps) != 1:
        raise EnvironmentInitError(f"Expected one grasp, got {len(grasps)}")
    pick = Environment()
    if not pick.init(commands[: grasps[0]]):
        raise EnvironmentInitError("Could not replay the environment before grasping")
    return pick


def load_low_level(name: str) -> Scene:
    module = import_module(f"tesseract_robotics.examples.lowlevel.{name}_example")
    results = module.run()
    env = results["env"]
    if name == "scene_graph_c_api":
        return Scene(env, [])
    if name in {"car_seat_c_api", "pick_and_place_c_api"}:
        pick = results["pick_result"].raw_results
        place = results["place_result"].raw_results
        return Scene(
            env,
            [RecordingPhase(before_grasp(env), pick), RecordingPhase(env, place)],
            [pick, place],
        )
    if name == "descartes_raster_c_api":
        trajectory = Trajectory.from_composite(
            results["trajectory"], untimed_step_s=DESCARTES_STEP_S
        )
        # Draw this same timed copy in Viser. The source program has no clock.
        info = results["trajectory"].getManipulatorInfo()
        return Scene(
            env,
            [RecordingPhase(env, trajectory)],
            decorations=[lambda viewer: viewer.plot_trajectory(trajectory, info)],
        )
    if name in {"basic_cartesian_c_api", "glass_upright_c_api", "freespace_ompl_c_api"}:
        program = results["result"].raw_results
    else:
        program = results["trajectory"]
    # Both puzzle examples command straight lines in the moving part frame.
    plots = [] if name in {"puzzle_piece_c_api", "puzzle_piece_auxillary_axes_c_api"} else [program]
    return Scene(env, [RecordingPhase(env, program)], plots)
