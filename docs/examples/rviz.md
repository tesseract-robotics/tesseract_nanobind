# Motion planning in RViz 2

Watch a KUKA iiwa reach for the gold box, lift it and slide it onto the shelf.
From a checkout with [Pixi](https://pixi.sh/) installed, run one command.

```bash
pixi run rviz pick_and_place
```

=== "Pick and place"

    ![The KUKA follows the cyan approach, lifts the box and carries it to the shelf along the orange path](../assets/rviz/pick-and-place.gif){ width="800" }

=== "On Apple silicon"

    [![Stock RViz 2 on macOS with the arm, box, shelf and both tool paths visible](../assets/rviz/pick-and-place-mac.png){ loading=lazy }](../assets/rviz/pick-and-place-mac.png)

The **cyan line** shows the approach. At grasp, Tesseract attaches the box to the
tool. The **orange line** shows the carry. Orbit with the left mouse button, zoom
with the wheel and toggle **Tool path** to see the clearance at the shelf.

Pixi installs ROS 2 Jazzy and stock RViz in the isolated `examples/rviz` workspace
on first use. The Tesseract wheel and the browser viewer stay ROS-free. Each demo
plans once, then loops until you close the window.

## Drag the tool to plan

```bash
pixi run rviz abb_irb2400 --interactive
```

=== "Move a target"

    ![The blue handle moves down, then the ABB follows the newly planned path](../assets/rviz/drag-to-plan.gif){ loading=lazy width="800" }

=== "Add a fixture"

    [![An ABB preview in RViz after a second client added an orange box and changed the starting joints](../assets/rviz/abb-fixture.png){ loading=lazy }](../assets/rviz/abb-fixture.png)

Select **Interact**, drag the blue arrow down and release it. Tesseract solves
inverse kinematics and plans from the simulated start. The arm plays the result
once. Drag again to compare a different target from the same start.

This mode uses the **ABB IRB 2400**. Changing its start or fixtures clears the
path and discards any pending result. The preview sends no controller commands.

## Try another cell

=== "Car seat"

    ```bash
    pixi run rviz car_seat --speed 2
    ```

    ![A rail-mounted robot lifts a seat from the conveyor and inserts it through a car door](../assets/rviz/car-seat.gif){ loading=lazy width="800" }

    Watch the rail and arm coordinate to clear the door opening.

=== "Contact probe"

    ```bash
    pixi run rviz sdf_collision --contacts
    ```

    ![A probe enters and leaves the field as the closest contact and signed distance appear and clear](../assets/rviz/closest-contact.gif){ loading=lazy width="800" }

    The label shows the closest reported pair at the displayed joint state.
    Negative millimetres indicate overlap. The model's collision margin controls
    when contacts appear. This discrete query cannot certify the motion between samples.

=== "Find a demo"

    ```bash
    pixi run rviz --list
    pixi run rviz pick_and_place --at 6.85
    pixi run rviz raster --speed 0.5
    pixi run rviz diff_drive_mobile_manipulator
    ```

    Choose from **34 views** covering 22 standard scenes and
    [12 low-level examples](low-level.md). The [laser cutter](tcp-path.md) runs
    in the browser. `--at` holds a pose in seconds. Static scenes stay still.
    The untimed Descartes raster displays ten waypoints per second.

    The workcell with a positioner also needs its model submodule.

    ```bash
    git submodule update --init -- ws/src/tesseract_ros_workcell
    pixi run rviz twc_workcell_positioner
    ```

    RViz draws solid-colour meshes. Browser-specific decorations and textures
    stay in the [browser examples](index.md). The gallery uses the released
    wheel, which predates the [pipe-cutting demo](kinematics.md).

## Share a recording

Play a plan in stock RViz without installing Tesseract.
[Download the ABB IRB 2400 recording](../assets/rviz/abb-demo.zip), unzip it
and use `abb-demo` in place of `pick-demo` in the replay commands below.

To share your own example, export it to a new directory without opening a window.

```bash
pixi run rviz pick_and_place --export pick-demo
```

Send the **whole folder**. It contains the MCAP recording, the camera and displays
in `gallery.rviz`, and the meshes under `share/`. On a machine with ROS 2 Jazzy,
RViz and the rosbag2 MCAP plugin, open two ROS-enabled terminals beside the folder.

In the first terminal, make the meshes discoverable and open RViz.

```bash
export AMENT_PREFIX_PATH="$PWD/pick-demo:$AMENT_PREFIX_PATH"
rviz2 -d pick-demo/gallery.rviz --ros-args -p use_sim_time:=true
```

In the second, play the recorded transforms, joint states and markers.

```bash
ros2 bag play pick-demo --clock --loop
```

## Connect your own node

Live previews use local discovery on domain `85` by default. Set `ROS_DOMAIN_ID`
or pass `--domain` to select another domain. Set the fixed frame to `world`.
Use **Reliable** and **Transient Local** for the scene and tool path so late
subscribers receive both.

| Read from the gallery | Message | Contents |
| --- | --- | --- |
| `/tf` | `tf2_msgs/TFMessage` | World poses of `tesseract/<link>` frames |
| `/tesseract/joint_states` | `sensor_msgs/JointState` | Simulated joint positions |
| `/tesseract/scene` | `visualization_msgs/MarkerArray` | Workcell meshes local to the viewer host |
| `/tesseract/path` | `visualization_msgs/MarkerArray` | Tool paths supplied by the example |
| `/tesseract/contacts` | `visualization_msgs/MarkerArray` | Closest pair when `--contacts` is enabled |
| `/tesseract/preview` | `trajectory_msgs/JointTrajectory` | Successful interactive plans |

The interactive ABB cell also accepts these inputs. Use metres, radians and
unit quaternions in `x, y, z, w` order.

| Publish to the ABB cell | Message | Effect |
| --- | --- | --- |
| `/tesseract/goal` | `geometry_msgs/PoseStamped` | Plan to a tool pose in `world` |
| `/tesseract/start` | `sensor_msgs/JointState` | Replace all six starting positions by joint name |
| `/tesseract/obstacles` | `visualization_msgs/MarkerArray` | Replace fixtures with `ADD` cubes in `world` using unique namespace and ID pairs. An empty array clears them. |

The macOS screenshot comes from the native Apple silicon run. The animations
capture the RViz viewport on a private Linux display at presentation speed.
