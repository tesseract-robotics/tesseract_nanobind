# Request a preview from C++ on Ubuntu 24.04

Install [Pixi](https://pixi.sh/) and use two fresh shells with no active ROS overlays.
Start both in `examples/ros2_preview` on the same host. Reserve localhost domain 78
for this test. In the first shell run the server and remap all three endpoints.

```bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=78 pixi run preview --ros-args \
  -r __ns:=/cell -r joint_states:=encoders -r preview/plan:=query -r preview/trajectory:=display
```

In the second shell create a separate Pixi workspace outside the checkout.
Copy only the ROS interfaces and client sources. A fresh directory keeps the
planner and Python application off the client import path.

```bash
client_dir="$(mktemp -d)" &&
cp -R interfaces client/CMakeLists.txt client/capture.cpp client/pixi.toml "$client_dir/" &&
(
  cd "$client_dir" &&
  pixi run build &&
  pixi run python -c 'from importlib.util import find_spec; assert all(find_spec(m) is None for m in ("preview", "demo", "abb", "tesseract_robotics"))' &&
  pixi run ldd build/capture &&
  pixi run capture --ros-args -r __ns:=/cell -r joint_states:=encoders \
    -r preview/plan:=query -r preview/trajectory:=display -p trials:=100
) &&
pixi run verify "$client_dir/results" 100
```

The only Tesseract names in `ldd` should be generated `libtesseract_preview_msgs__*`
libraries. The client checks for one publisher and zero subscribers on
`/cell/display`. It publishes a 20 Hz simulated encoder on `/cell/encoders`, then
alternates two independently permuted six-axis goals on `/cell/query`. The action
feedback subscription keeps early snapshots by UUID while waiting for the
goal handle. The bounded history holds four UUIDs. Overflow stops the capture.
Feedback from another goal cannot satisfy this request. The client rejects
missing or duplicate matching snapshots. Before saving a result, it checks that
the confirmation comes from its encoder stream and follows both the start and
the server's goal acceptance in ROS time. The acceptance stamp belongs to the
live action exchange and is absent from the saved result.
Each row of `results.tsv` records the accepted UUID and steady nanoseconds from send
to terminal response, including the first request. The matching CDR file contains
the ROS result. The client stops on first failure. Use a fresh output directory
with `-p output:=repeat` for another capture and pass that directory to the verifier.

The separate [verifier](../verify_cpp.py) runs in the server workspace and
extracts both native plans. It checks every joint name, timestamp, position,
velocity and acceleration. A display warning is reported separately and leaves
all motion checks in place. Run `pixi run test --testmon-noselect` there for the
failure and recovery cases. Stop the server with Ctrl+C when finished.

To exercise feedback races separately, run the following command from the
example directory in the second shell. A scripted peer on localhost domain 83
delays acknowledgments, sends unrelated feedback, and checks that missing or
duplicate matching feedback prevents capture. The peer uses the Python server
workspace and launches the isolated C++ binary.

```bash
pixi run test-feedback "$client_dir/build/capture"
```

## Measured from the client

The server and client used separate Pixi 0.87.0 environments in one Ubuntu
24.04.5 x86-64 container emulated on ARM64. The test used Python 3.12.16,
RoboStack Jazzy, `rclcpp_action` 28.1.22, `rmw_cyclonedds_cpp` 2.2.4 and the
public 0.36.0.1 wheels on the server. No display subscribed.

| Attempts | Verified | Failures | p50 ms | p95 ms | p99 ms | Maximum ms |
|---:|---:|---:|---:|---:|---:|---:|
| 100 | 100 | 0 | 49.70 | 51.00 | 54.12 | 206.05 |

The maximum was the first request to a newly started server. The timer includes
transport and the wait for post-solve confirmation. It excludes offline verification.
All 100 goal IDs were distinct. Each result matched 11 timestamps and 198 values
(11 points × 6 axes × position, velocity and acceleration). The simulated encoder
period is 50 ms. These measurements do not establish a real-time latency bound.

Two development failures explain the checks in the client. On Debian 13 x86-64
the initial goal-handle feedback callback lost a snapshot at attempt 31 of 100.
Listening for the feedback UUID before sending the goal yielded two complete runs
of 100. On Ubuntu, renaming the display to `screens` exposed a hard-coded lookup
before the first goal. Resolving the display name through ROS remapping yielded
two verified results out of two with that name.
