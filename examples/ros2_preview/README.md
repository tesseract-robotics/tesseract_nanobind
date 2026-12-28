# Tesseract joint preview on ROS 2 Jazzy

A ROS action plans one move for the ABB IRB 2400 against a fresh encoder snapshot. The client receives the measured starting state and the complete trajectory. Tesseract RViz can display a copy. Nothing here sends a command to a controller.

## Try it locally

Use [Pixi](https://pixi.sh/) from this directory. The server and its dependencies are separate from the main Tesseract environment.

```bash
pixi run demo
```

The first invocation installs the environment and builds one ROS interface. The demo starts a separate server, simulates a 20 Hz encoder and compares the action result and the visualization copy with native Tesseract output. The encoder and goal use different column orders. A private namespace and localhost discovery isolate the experiment. No ROS system installation, GUI or physical arm is required. The initial Pixi install needs network access.

Follow the [independent C++ client exercise](client/README.md) to build a Jazzy consumer without Tesseract or the Python server in its environment. It uses a separate workspace, remaps all three endpoints and leaves the display disconnected. A separate verifier reads the captured results and checks every joint and timestamp against native plans.

```bash
pixi run demo --trials 100
pixi run test --testmon-noselect
pixi run typecheck
pixi run lint
```

The benchmark alternates two six-joint targets. It verifies one warm-up and excludes it from latency statistics. Latency starts when the client sends the goal and ends when it receives the terminal response. It includes a new encoder sample after computation. It excludes later display comparison and reference planning. The 1.375351585 s motion duration is simulated trajectory time.

## Use it on a ROS graph

Run the server in a namespace and remap the measured state topic. Use a test domain, one trusted publisher and the same ROS clock on both ends. The standalone server uses the caller's domain. The demo and tests use their own local domains.

```bash
pixi run preview --ros-args -r __ns:=/cell -r joint_states:=encoders
```

| Endpoint in this namespace | Type | Contract |
|---|---|---|
| `/cell/encoders` | `sensor_msgs/msg/JointState` | Sensor QoS, all six named positions in radians in one stamped sample. Optional velocity and effort arrays must be complete and finite. |
| `/cell/preview/plan` | `tesseract_preview_msgs/action/PreviewJointMotion` | Submit each axis once, in any order, with `positions_rad` and a positive `timeout`. The ROS goal ID correlates feedback, cancellation and result. |
| `/cell/preview/trajectory` | `trajectory_msgs/msg/JointTrajectory` | Reliable, volatile display copy. Configure the **Legacy Joint Trajectory** topic in the Tesseract RViz display. Connect before sending a goal to see it. |

The [action definition](interfaces/action/PreviewJointMotion.action) is the entire ROS-specific wire API. Its directory is a standard ROS interface package. Other ROS clients need that package generated in their own workspace. The [Python demo](demo.py) uses the planner for reference calculations. External consumers should use the action result as the authoritative answer. The display copy carries no goal ID and has no delivery acknowledgement from RViz.

A successful result has ROS status `SUCCEEDED`, empty `failure`, the original measured `start` and a nonempty `trajectory`. The trajectory header dates the post-solve confirmation. Elapsed point times start at zero. If the optional display publisher throws, the client retains the full trajectory and receives a diagnostic in `message`. The interface cannot detect a lost visualization subscriber.

| Outcome | What the client should expect |
|---|---|
| Rejected | Another request owns the worker, a previous solve is draining, or shutdown has begun. No deferred request queue. |
| Aborted | `failure` identifies the reason, `message` provides details and the trajectory is empty. Causes include invalid input, loss of a coherent state, timeout, planner errors, endpoint mismatch and unrepresentable timing. |
| Cancelled | An accepted cancellation takes precedence over pending validation. The result trajectory stays empty and the server publishes no display copy. A blocking C++ call may still need to finish before the next goal. |
| Lost server or transport | Use a separate client deadline. The server budget runs on its own steady clock from admission. It cannot guarantee delivery to a disconnected client. |

## Assumptions and limits

- The model is the fixed `abb_irb2400` support fixture, group `manipulator`, tool `tool0`, working frame `base_link`. No moving fixtures, grippers, tool changes or independently edited scenes. The server rejects a group missing an active axis or containing a non-revolute axis.
- Samples must have positive ROS timestamps. The 500 ms example budget applies to ROS sample age and steady time since the last new measurement. Observed deviations above 0.0001 rad from the starting pose invalidate the solve. The same tolerance bounds each requested endpoint. Configure and justify these values for another cell.
- Dedicate the encoder topic to one trusted publisher throughout each goal. The server requires one discovered endpoint when processing a sample and checks it again before solving and publishing. Observed changes in subscription matches also break tracking. Jazzy's Python subscription supplies no per-sample writer ID. These checks cannot prove the source of a queued sample or establish the physical history between samples.
- The output is a checked preview of sampled positions with available derivatives. No continuous collision, joint dynamics, controller interpolation or execution guarantee is made.
- This example installs [the released planner](https://pypi.org/project/tesseract-robotics-nanobind/0.36.0.1/) and [matching support data](https://pypi.org/project/tesseract-robotics-nanobind-support/0.36.0.1/) from PyPI, Python 3.12 and RoboStack Jazzy with Cyclone DDS. The server manifest targets macOS ARM64 and Linux x86-64 or ARM64 with glibc 2.39. ROS interface generation stays in the example's Pixi environment.

Read [the verification notes](CONTRACT.md) for what would disprove the claims, how to run the checks and measured round trips.

This is a local reference application. It has no ROS distribution release or hardware qualification.
