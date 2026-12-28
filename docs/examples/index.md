# Examples

Explore **35 interactive 3D scenes** in your browser. Start with the
[laser cutting a rotating pipe](tcp-path.md), [mobile manipulation](mobile-manipulation.md)
or [12 low-level examples](#low-level-examples). Select a poster, then press
**Play** to orbit, scrub or change the speed. Static scenes have an **Open** button.

Run any example as a Python module. The top-level examples also install console scripts.

```bash
tesseract_car_seat_example                              # an installed console script
python -m tesseract_robotics.examples.car_seat_example  # the same, as a module
```

Run as a script, an example plans, opens the [viewer](../user-guide/viewer.md) and prints its URL.
Its `run()` function plans without the viewer and returns the results; the tests call that. A
plan that fails raises `PlanningFailedError` or `TimeParameterizationFailedError`
(`tesseract_robotics.examples.failures`) and the script exits non-zero.

## Planning

Cartesian toolpaths, orientation constraints, attach-and-place and multi-step programs.

<div class="grid cards" markdown>

--8<-- "docs/demos/cards/car_seat_example.md"

--8<-- "docs/demos/cards/pipe_cut_example.md"

--8<-- "docs/demos/cards/diff_drive_mobile_manipulator_example.md"

--8<-- "docs/demos/cards/pick_and_place_example.md"

--8<-- "docs/demos/cards/raster_example.md"

--8<-- "docs/demos/cards/puzzle_piece_auxillary_axes_example.md"

--8<-- "docs/demos/cards/chain_example.md"

--8<-- "docs/demos/cards/glass_upright_example.md"

--8<-- "docs/demos/cards/basic_cartesian_example.md"

</div>

## Sampling-based and hybrid

OMPL alone, and OMPL followed by TrajOpt.

<div class="grid cards" markdown>

--8<-- "docs/demos/cards/freespace_ompl_example.md"

--8<-- "docs/demos/cards/freespace_hybrid_example.md"

--8<-- "docs/demos/cards/freespace_clearance_objective_example.md"

</div>

## Online planning

Replanning while the world changes.

<div class="grid cards" markdown>

--8<-- "docs/demos/cards/online_planning_example.md"

--8<-- "docs/demos/cards/online_planning_sqp_example.md"

--8<-- "docs/demos/cards/python_constraints_example.md"

</div>

## Collision and scenes

Point clouds, signed distance fields, workcells, scene graphs and geometry.

<div class="grid cards" markdown>

--8<-- "docs/demos/cards/pointcloud_octree_collision_example.md"

--8<-- "docs/demos/cards/sdf_collision_example.md"

--8<-- "docs/demos/cards/twc_workcell_positioner_viewer.md"

--8<-- "docs/demos/cards/abb_irb2400_viewer.md"

--8<-- "docs/demos/cards/scene_graph_example.md"

--8<-- "docs/demos/cards/geometry_showcase_example.md"

--8<-- "docs/demos/cards/shapes_viewer.md"

--8<-- "docs/demos/cards/tesseract_material_mesh_viewer.md"

</div>

## Every example

The console script is the module name with a `tesseract_` prefix (kept when the module already
has it). The page column links the walkthrough.

| Module | Console script | Page | What it shows |
| --- | --- | --- | --- |
| [`basic_cartesian_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/basic_cartesian_example.py) | `tesseract_basic_cartesian_example` | [Planning](planning.md) | Cartesian path with TrajOpt |
| [`glass_upright_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/glass_upright_example.py) | `tesseract_glass_upright_example` | [Planning](planning.md) | Linear move with an orientation constraint |
| [`pick_and_place_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/pick_and_place_example.py) | `tesseract_pick_and_place_example` | [Planning](planning.md) | Pick, attach, place |
| [`raster_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/raster_example.py) | `tesseract_raster_example` | [Planning](planning.md) | Raster toolpath with freespace transitions |
| [`car_seat_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/car_seat_example.py) | `tesseract_car_seat_example` | [Planning](planning.md) | Multi-step program on a rail-mounted robot |
| [`chain_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/chain_example.py) | `tesseract_chain_example` | [Planning](planning.md) | Descartes raster refined with TrajOpt |
| [`puzzle_piece_auxillary_axes_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/puzzle_piece_auxillary_axes_example.py) | `tesseract_puzzle_piece_auxillary_axes_example` | [Planning](planning.md) | 9-DOF Cartesian toolpath: a 7-DOF arm and a 2-DOF positioner |
| [`abb_irb2400_viewer`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/abb_irb2400_viewer.py) | `tesseract_abb_irb2400_viewer` | [Planning](planning.md) | A planned move and its TCP path in the viewer |
| [`pythonic_api_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/pythonic_api_example.py) | `tesseract_pythonic_api_example` | [Low-level examples](#low-level-examples) | The low-level examples' steps through `tesseract_robotics.planning` |
| [`freespace_ompl_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/freespace_ompl_example.py) | `tesseract_freespace_ompl_example` | [OMPL](ompl.md) | OMPL freespace motion |
| [`freespace_hybrid_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/freespace_hybrid_example.py) | `tesseract_freespace_hybrid_example` | [OMPL](ompl.md) | OMPL, then TrajOpt |
| [`freespace_clearance_objective_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/freespace_clearance_objective_example.py) | `tesseract_freespace_clearance_objective_example` | [OMPL](ompl.md) | OMPL objective written in Python; a cost threshold ends the optimize loop |
| [`online_planning_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/online_planning_example.py) | `tesseract_online_planning_example` | [Online planning](online-planning.md) | Task composer replanning around a walking person |
| [`online_planning_sqp_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/online_planning_sqp_example.py) | `tesseract_online_planning_sqp_example` | [Online planning](online-planning.md) | Low-level SQP replanning, warm-started each tick; `--sliders` to move the person yourself |
| [`python_constraints_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/python_constraints_example.py) | `tesseract_python_constraints_example` | [Python constraints](python-constraints.md) | Seven constraints written in Python, in a live loop, scripted or driven by sliders |
| [`diff_drive_mobile_manipulator_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/diff_drive_mobile_manipulator_example.py) | `tesseract_diff_drive_mobile_manipulator_example` | [Mobile manipulation](mobile-manipulation.md) | Kinodynamic TrajOpt for an arm on a differential-drive base, seeded along an OMPL path around a crate: no-slip, wheel speed and acceleration rules |
| [`tesseract_kinematics_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/tesseract_kinematics_example.py) | `tesseract_kinematics_example` | [Basics](basic.md) | FK and IK with a kinematic group |
| [`tesseract_collision_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/tesseract_collision_example.py) | `tesseract_collision_example` | [Basics](basic.md) | Discrete collision check |
| [`scene_graph_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/scene_graph_example.py) | `tesseract_scene_graph_example` | [Basics](basic.md) | Build and query a scene graph |
| [`geometry_showcase_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/geometry_showcase_example.py) | `tesseract_geometry_showcase_example` | [Basics](basic.md) | Every geometry type |
| [`pointcloud_octree_collision_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/pointcloud_octree_collision_example.py) | `tesseract_pointcloud_octree_collision_example` | [Basics](basic.md) | Point cloud to octree to collision-aware TrajOpt |
| [`kinematics_plugins_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/kinematics_plugins_example.py) | `tesseract_kinematics_plugins_example` | [Kinematics](kinematics.md) | Kinematics plugin factory: solvers, configs |
| [`kinematics_analysis_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/kinematics_analysis_example.py) | `tesseract_kinematics_analysis_example` | [Kinematics](kinematics.md) | Jacobians, twists, manipulability, limits |
| [`pipe_cut_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/pipe_cut_example.py) | `tesseract_pipe_cut_example` | [Laser cutting](tcp-path.md) | Cut five holes with an ABB arm and a rotary positioner. Compare feed in the cell and pipe frames. |
| [`state_solver_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/state_solver_example.py) | `tesseract_state_solver_example` | [Kinematics](kinematics.md) | State solver: floating joints, Jacobians |
| [`contact_managers_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/contact_managers_example.py) | `tesseract_contact_managers_example` | [Collision](collision.md) | Contact managers, margins, ACM, cast manager |
| [`trajectory_collision_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/trajectory_collision_example.py) | `tesseract_trajectory_collision_example` | [Collision](collision.md) | Trajectory checks, LVS, rebuilt from their parts |
| [`collision_backends_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/collision_backends_example.py) | `tesseract_collision_backends_example` | [Collision](collision.md) | One TrajOpt plan per backend: Bullet, FCL, Coal |
| [`convex_decomposition_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/convex_decomposition_example.py) | `tesseract_convex_decomposition_example` | [Collision](collision.md) | Convex decomposition options and fill modes |
| [`sdf_collision_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/sdf_collision_example.py) | `tesseract_sdf_collision_example` | [Collision](collision.md) | A probe swept through a signed distance field |
| [`environment_commands_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/environment_commands_example.py) | `tesseract_environment_commands_example` | [Environment](environment.md) | Commands, history, replay, calibration |
| [`environment_state_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/environment_state_example.py) | `tesseract_environment_state_example` | [Environment](environment.md) | State, floating joints, TCPs, manipulator info |
| [`plugin_configuration_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/plugin_configuration_example.py) | `tesseract_plugin_configuration_example` | [Environment](environment.md) | Contact manager and task composer plugin configuration |
| [`mesh_roundtrip_example`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/mesh_roundtrip_example.py) | `tesseract_mesh_roundtrip_example` | [Geometry](geometry.md) | Meshes from bytes, materials, round trips |
| [`shapes_viewer`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/shapes_viewer.py) | `tesseract_shapes_viewer` | [Geometry](geometry.md) | Primitive shapes in the viewer |
| [`tesseract_material_mesh_viewer`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/tesseract_material_mesh_viewer.py) | `tesseract_material_mesh_viewer` | [Geometry](geometry.md) | Materials and textures |
| [`twc_workcell_positioner_viewer`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/twc_workcell_positioner_viewer.py) | `tesseract_twc_workcell_positioner_viewer` | [Viewer](../user-guide/viewer.md) | Industrial workcell with a positioner (needs `git submodule update --init`) |

## Low-level examples

`tesseract_robotics.examples.lowlevel` uses the C++ bindings directly. These
[recordings](low-level.md) show each program's own result. Follow the source
links to see the individual planning steps behind the high-level API.

<div class="grid cards" markdown>

--8<-- "docs/demos/cards/pick_and_place_c_api_example.md"

--8<-- "docs/demos/cards/car_seat_c_api_example.md"

--8<-- "docs/demos/cards/freespace_ompl_c_api_example.md"

--8<-- "docs/demos/cards/basic_cartesian_c_api_example.md"

--8<-- "docs/demos/cards/glass_upright_c_api_example.md"

--8<-- "docs/demos/cards/descartes_raster_c_api_example.md"

--8<-- "docs/demos/cards/puzzle_piece_c_api_example.md"

--8<-- "docs/demos/cards/puzzle_piece_auxillary_axes_c_api_example.md"

--8<-- "docs/demos/cards/tesseract_planning_composer_c_api_example.md"

--8<-- "docs/demos/cards/tesseract_planning_lowlevel_c_api_example.md"

--8<-- "docs/demos/cards/tesseract_planning_lowlevel_trajopt_ifopt_example.md"

--8<-- "docs/demos/cards/scene_graph_c_api_example.md"

</div>

### C++ counterparts

The ports use the parameters from the C++ examples. Run them as Python modules.

```bash
python -m tesseract_robotics.examples.lowlevel.freespace_ompl_c_api_example
```

| Example | C++ original | Description |
|---------|--------------|-------------|
| `freespace_ompl_c_api_example.py` | `freespace_ompl_example.cpp` | `OMPLPipeline` around a sphere |
| `basic_cartesian_c_api_example.py` | `basic_cartesian_example.cpp` | TrajOpt Cartesian path past an octomap (`ifopt=True` for TrajOptIfopt) |
| `glass_upright_c_api_example.py` | `glass_upright_example.cpp` | Orientation-held linear move |
| `puzzle_piece_c_api_example.py` | `puzzle_piece_example.cpp` | Toolpath from CSV |
| `puzzle_piece_auxillary_axes_c_api_example.py` | `puzzle_piece_auxillary_axes_example.cpp` | 9-DOF toolpath with a positioner |
| `pick_and_place_c_api_example.py` | `pick_and_place_example.cpp` | Pick, attach, place |
| `car_seat_c_api_example.py` | `car_seat_example.cpp` | Seat meshes, attach, multi-phase planning |
| `descartes_raster_c_api_example.py` | `motion_planners/examples/raster_example.cpp` | Descartes then TrajOpt, no task composer |
| `tesseract_planning_composer_c_api_example.py` | — | The task composer steps, one by one |
| `tesseract_planning_lowlevel_c_api_example.py` | — | Planners without the task composer |
| `tesseract_planning_lowlevel_trajopt_ifopt_example.py` | — | OMPL followed by TrajOpt-Ifopt and PIQP |
| `scene_graph_c_api_example.py` | `scene_graph_example.cpp` | Move a joint and reattach a link |
| `tesseract_collision_c_api_example.py` | `bullet_discrete_simple_example.cpp` | Discrete contacts in the terminal |
| `tesseract_kinematics_c_api_example.py` | `kinematics_example.cpp` | Forward and inverse kinematics in the terminal |

`pythonic_api_example.py` (console module `tesseract_robotics.examples.pythonic_api_example`)
shows the same steps through `tesseract_robotics.planning`.

## ROS 2 and RViz

[Open a workcell, drag a target or export a recording](rviz.md) with
`pixi run rviz pick_and_place`.
