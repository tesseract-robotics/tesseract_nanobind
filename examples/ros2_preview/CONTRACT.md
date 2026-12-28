# How to check a joint preview

A client can verify the response using its request, the measured starting pose and a reference motion. The example uses one fixed ABB IRB 2400 scene. It makes no claim about changing geometry or physical execution.

## What to try to break

| Failure introduced | Observable requirement |
|---|---|
| Cycle the encoder columns and reverse the goal columns | The same named joints reach the same target. Match derivatives to those columns too. |
| Supply duplicate names, an incomplete vector, an invalid angle or a nonfinite measurement | The node must reject the input before planning or invalidate the pending answer. It must never fill an omitted axis. |
| Change the observed pose and return it to the start, interrupt the stream, change the discovered publisher endpoint or reset ROS time | The previous solution must never escape. A new measurement and a new request can start a fresh solve. |
| Expire or cancel a goal during a blocking solve | Expect an empty failed or cancelled result and no display copy. Reject overlap until the worker drains. A fresh request must produce only its own trajectory. |
| Remove the display subscriber or make publishing throw | The caller still receives the checked motion. A failed display publication is described in the reply. |
| Return two valid encoder samples sent before the goal | Both live clients must reject the earlier confirmation even when the goal ID, feedback and trajectory agree. |
| Change a point, omit a derivative, swap columns or encode a duration with a billion extra nanoseconds and one fewer second | The receiver must reject the result. It checks both duration fields against the rounded native time. |

### Two clocks

Use ROS time to date an observation relative to the solve. Use a steady clock to bound silence and the server's time budget. A pause in simulation must never extend the budget. The node records the original sample, keeps observing while the worker plans and requires a subsequent sample stamped after the completed solve. A replay cannot extend the steady deadline.

The encoder and server must use the same ROS clock. Both live clients check that the confirmation follows the measured start and the server's goal acceptance. Only the server observes solve completion. A ROS clock jump callback or a backward step in the locally sampled clock invalidates tracking. A delayed packet alone cannot reset the ordering check.

### Encoder publisher

Use one trusted writer on a dedicated topic. The server checks the discovered endpoint when it processes a sample and again before planning and publication. A visible change breaks tracking. The subscription's cumulative match count can also expose a second writer that connected and disconnected between graph queries. The [queued confirmation test](tests/test_encoder_match.py) exercises that case.

On Jazzy, `rclpy` supplies timestamps and sequence number fields with a sample. It omits the DDS writer ID. Discovery and match events are asynchronous. A sample can arrive before a change becomes observable, and best-effort delivery can lose samples. A deployment requiring proof of the sender of each sample is outside this example's scope.

### Cancellation and shutdown

A single executor serializes callbacks and commits the terminal status. An accepted cancellation before commitment prevents publication, even after the numerical solve has returned. It cannot interrupt an arbitrary native call. On shutdown the node stops accepting requests, lets pending result callbacks run briefly and waits for the worker. Use an independent client deadline for a hung process or lost connection.

## Reproduce the Python measurement

From the example directory run the following commands with [Pixi](https://pixi.sh/).

```bash
pixi run test --testmon-noselect
pixi run demo --trials 100
```

[The client](demo.py) starts a separate server, simulates a 20 Hz encoder and compares the authoritative result with the display copy and native `toJointTrajectory` output. It plans its reference paths before timing. A goal-specific observation must agree with the feedback and the first point. Every point is compared in named joint order, including available derivatives and elapsed time rounded to nanoseconds.

The following measurements used the public 0.36.0.1 planner and support wheels, Python 3.12.16 and ROS 2 Jazzy with Cyclone DDS. Each run checked one warm-up, then alternated 100 requests. The timer spans goal submission through terminal reply, including the wait for post-solve confirmation. It excludes later display and reference checks.

| Host and rclpy | Verified | Failures | p50 ms | p95 ms | p99 ms | Maximum ms |
|---|---:|---:|---:|---:|---:|---:|
| macOS 15.3.2 ARM64, 7.1.11 | 100/100 | 0 | 49.73 | 54.07 | 54.49 | 55.53 |
| Ubuntu 24.04.5 x86-64, 7.1.12, emulated container on ARM64 | 100/100 | 0 | 49.20 | 53.78 | 54.66 | 54.68 |

In this fixture the two directions each contained 11 states over 1.375351585 s of motion. Count and duration come from the reference solution. Neither is a protocol constant. The measurements describe a local experiment on a single machine. They do not predict real-time performance or controller behavior.

## Reproduce the independent ROS consumer check

Follow the [C++ client exercise](client/README.md) to send both goals from a separate Ubuntu workspace. The client uses only ROS dependencies and the generated interface. It checks action UUIDs and the encoder samples before writing the serialized results. The verifier runs separately with the native planner. This measurement includes the first request to a newly started server and has no display subscriber.
