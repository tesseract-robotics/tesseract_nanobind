# Low-level examples

These 12 examples use the Python bindings to the C++ classes directly. Open a
recording to orbit the workcell and scrub the motion. Each player downloads
its scene only when you open it.

To change a parameter and plan again, run the module under the recording.
The [gallery](index.md#low-level-examples) links to the Python source and
lists the corresponding C++ examples.

## Pick and place

Watch the KUKA descend the last 15 cm to the box. At grasp, `MoveLinkCommand`
attaches the box to the flange. The next plan carries both to the shelf.

--8<-- "docs/demos/players/pick_and_place_c_api_example.html"

```bash
python -m tesseract_robotics.examples.lowlevel.pick_and_place_c_api_example
```

## Car seat on a rail

The rail adds an eighth axis to the seven-joint arm. Watch the carriage slide as
the arm lifts the first seat from the conveyor and turns it through the door.

--8<-- "docs/demos/players/car_seat_c_api_example.html"

```bash
python -m tesseract_robotics.examples.lowlevel.car_seat_c_api_example
```

## OMPL around a sphere

The two goal configurations differ only at the base joint. Scrub the middle
of the motion to see which other joints RRTConnect uses to clear the sphere.

--8<-- "docs/demos/players/freespace_ompl_c_api_example.html"

```bash
python -m tesseract_robotics.examples.lowlevel.freespace_ompl_c_api_example
```

## Cartesian motion

The arm moves freely to the start of the straight pass, follows the Cartesian
segment beside a cube of occupied voxels, then returns home. The example uses
TrajOpt by default. Call `run(ifopt=True)` to switch to TrajOpt-Ifopt.

--8<-- "docs/demos/players/basic_cartesian_c_api_example.html"

```bash
python -m tesseract_robotics.examples.lowlevel.basic_cartesian_c_api_example
```

## Keep a glass upright

Follow the colored tool axes. The `UPRIGHT` profile constrains all three
orientation components and leaves the position free, as if the tool held a glass.

--8<-- "docs/demos/players/glass_upright_c_api_example.html"

```bash
python -m tesseract_robotics.examples.lowlevel.glass_upright_c_api_example
```

## Descartes raster

Descartes looks for a sequence of joint solutions across three passes. TrajOpt
then smooths that path. The result has no timestamps, so the player advances
ten waypoints per second for inspection.

--8<-- "docs/demos/players/descartes_raster_c_api_example.html"

```bash
python -m tesseract_robotics.examples.lowlevel.descartes_raster_c_api_example
```

## Puzzle contour

The grinder follows `puzzle_bent.csv`. Each surface normal sets the tool
axis. The tool can spin about that axis while the tip follows the contour.

--8<-- "docs/demos/players/puzzle_piece_c_api_example.html"

```bash
python -m tesseract_robotics.examples.lowlevel.puzzle_piece_c_api_example
```

## Nine-axis contour

Compare the part with the [seven-axis example](#puzzle-contour). Here the
positioner has two more joints. The target stays fixed in the part frame while
both the part and the tool can move in the room.

--8<-- "docs/demos/players/puzzle_piece_auxillary_axes_c_api_example.html"

```bash
python -m tesseract_robotics.examples.lowlevel.puzzle_piece_auxillary_axes_c_api_example
```

## Task Composer

The ABB IRB 2400 travels between two Cartesian targets. The example loads
`FreespacePipeline` from YAML, passes it the environment and motion program,
and reads the trajectory from the executor's output.

--8<-- "docs/demos/players/tesseract_planning_composer_c_api_example.html"

```bash
python -m tesseract_robotics.examples.lowlevel.tesseract_planning_composer_c_api_example
```

## Direct planning

Here Python calls OMPL, sends its path to TrajOpt, then assigns waypoint
times with `TimeOptimalTrajectoryGeneration`. Inspect the result of each step
in the example source.

--8<-- "docs/demos/players/tesseract_planning_lowlevel_c_api_example.html"

```bash
python -m tesseract_robotics.examples.lowlevel.tesseract_planning_lowlevel_c_api_example
```

## TrajOpt-Ifopt

OMPL supplies the initial path. `TrajOptIfoptMotionPlanner` refines it by
solving a sequence of quadratic programs with PIQP. The line shows the
resulting tool path.

--8<-- "docs/demos/players/tesseract_planning_lowlevel_trajopt_ifopt_example.html"

```bash
python -m tesseract_robotics.examples.lowlevel.tesseract_planning_lowlevel_trajopt_ifopt_example
```

## Scene graph

Orbit the KUKA to inspect the two branches. The first exercise moves
`joint_a4` to `base_link`. The player shows the second exercise, in which
`link_4` attaches to `link_1` with a new transform. This is a static scene.

--8<-- "docs/demos/players/scene_graph_c_api_example.html"

```bash
python -m tesseract_robotics.examples.lowlevel.scene_graph_c_api_example
```
