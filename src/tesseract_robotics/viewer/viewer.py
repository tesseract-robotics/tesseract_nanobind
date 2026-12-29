"""Browser viewer for a tesseract environment, backed by viser."""

from __future__ import annotations

import asyncio
import concurrent.futures
import threading
import time
import weakref
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from functools import partial
from types import TracebackType

import numpy as np
import viser
from loguru import logger
from numpy.typing import ArrayLike, NDArray

from tesseract_robotics.command_language import CompositeInstruction
from tesseract_robotics.common import ManipulatorInfo
from tesseract_robotics.environment import Environment

from .errors import (
    NoEnvironmentError,
    NoTrajectoryError,
    RecordingFpsError,
    StaleSceneError,
    ViewerCloseTimeoutError,
    ViewerPortInUseError,
    ViserLoopTimeoutError,
)
from .floor import FLOOR_CELL_M, FLOOR_SECTION_M, FLOOR_SHADOW_OPACITY, Floor
from .geometry import visual_to_trimesh
from .poses import isometry_to_pose, link_poses, pose_matrix
from .tcp_path import tcp_path
from .trajectory import Trajectory

# Loopback by default: the viewer has no auth, so exposing it is an explicit choice.
DEFAULT_HOST = "127.0.0.1"
# The old viewer's port, so documented URLs stay valid.
DEFAULT_PORT = 8000
# serve_forever() wake-up interval [s]; only bounds Ctrl-C latency.
SERVE_POLL_S = 1.0
# Player tick [s]: 30 Hz, a smooth browser frame rate without flooding the websocket.
PLAYBACK_DT_S = 1.0 / 30.0
# Time slider resolution [s]: 10 ms, finer than a 30 Hz frame.
TIME_SLIDER_STEP_S = 0.01
# Playback speed: 1x real time, adjustable in 10 % steps.
DEFAULT_SPEED = 1.0
SPEED_STEP = 0.1
# Slider upper bound before any trajectory [s]; viser needs max > min.
EMPTY_TIME_MAX_S = 1.0
# How long close() waits for the player [s]: many ticks, so only a wedged pose update trips it.
PLAYER_JOIN_TIMEOUT_S = 5.0
# How long a tick waits for viser's event loop to start its slider write [s]: 30 ticks, so only a
# wedged loop trips it, and well inside PLAYER_JOIN_TIMEOUT_S.
VISER_LOOP_TIMEOUT_S = 1.0
# Default TCP axes length for plot_trajectory [m]; the old viewer's default.
PLOT_AXES_LENGTH_M = 0.1
# Default TCP path colour for plot_trajectory, 8-bit RGB: orange, visible on the dark theme.
PLOT_COLOR_RGB = (255, 170, 0)
# TCP triad axis radius per unit axis length [-]: slim enough that triads don't merge.
PLOT_AXES_RADIUS_RATIO = 0.05
# TCP path line thickness [m]: 2 mm, visible at robot scale.
PLOT_PATH_THICKNESS_M = 0.002
# Recording rate [Hz]: the player's own 30 Hz, so a recording moves as the live view does.
RECORD_FPS_HZ = 30.0
# Waypoint spacing plot_trajectory gives a program without times [s]: the plot draws the
# path, not its timing, so any positive step draws the same geometry.
PLOT_UNTIMED_STEP_S = 1.0


@dataclass(frozen=True)
class RecordingPhase:
    """One stretch of a recording: `trajectory`, posed by `env`.

    `env` has the same links as the viewer's scene, but may differ in how they connect:
    a part fixed in the cell during a pick and carried by the tool during a place.
    """

    env: Environment
    trajectory: CompositeInstruction | Trajectory


class TesseractViewer:
    """A tesseract environment in the browser, served from construction until `close()`.

    Each link is a viser frame `/links/<link>` posed from tesseract's own scene state;
    its visuals hang under it. Custom markers go through `server.scene`.

    Example:
        ```python
        with TesseractViewer() as viewer:
            viewer.update_environment(env)
            print(viewer.url)
            input("Press Enter to exit...")
        ```
    """

    def __init__(self, host: str = DEFAULT_HOST, port: int = DEFAULT_PORT) -> None:
        """Start serving.

        A viewer that is garbage-collected, or still open at interpreter exit, stops
        its player and releases its port; `close()` does so deterministically.

        Args:
            host: Interface to bind.
            port: TCP port to bind; 0 lets the OS pick a free one (see `url`).

        Raises:
            ViewerPortInUseError: `port` is taken.
        """
        self._host = host
        self._server = viser.ViserServer(host=host, port=port, verbose=False)
        # viser silently moves to the next free port; a documented URL must not lie.
        if port != 0 and self._server.get_port() != port:
            self._server.stop()
            raise ViewerPortInUseError(
                f"port {port} on {host} is in use: stop what holds it, or pass "
                "TesseractViewer(port=...) with another port"
            )
        self._closed = False
        self._env: Environment | None = None
        self._link_frames: dict[str, viser.FrameHandle] = {}
        self._visual_handles: list[viser.GlbHandle] = []
        self._plot_handles: list[viser.SceneNodeHandle] = []
        self._trajectory: Trajectory | None = None
        self._t_s = 0.0
        # Re-entrant: a player tick holds it across show_time(), which takes it again.
        self._pose_lock = threading.RLock()

        gui = self._server.gui
        # The docs' demo players' look: dark, without viser's logo.
        gui.configure_theme(dark_mode=True, show_logo=False)
        with gui.add_folder("Playback"):
            self._gui_play = gui.add_checkbox("Play", True)
            self._gui_time = gui.add_slider(
                "Time [s]", 0.0, EMPTY_TIME_MAX_S, TIME_SLIDER_STEP_S, 0.0, disabled=True
            )
            self._gui_speed = gui.add_number("Speed", DEFAULT_SPEED, min=0.0, step=SPEED_STEP)
            self._gui_loop = gui.add_checkbox("Loop", True)
        # Weakly: viser's threads keep the server, and so its callbacks, alive.
        self._gui_time.on_update(_weak_callback(self._on_time_dragged))

        self._stop_player = threading.Event()
        # Player iterations, ticked or not, so a caller can wait for the player to move on.
        self._ticks = 0
        self._ticked = threading.Condition()
        # The thread holds the viewer only weakly, so an unreferenced viewer can be collected
        # and its finalizer can stop the server.
        self._player = threading.Thread(
            target=_play, args=(weakref.ref(self), self._stop_player),
            name="tesseract-viewer-player", daemon=True,
        )  # fmt: skip
        self._finalizer = weakref.finalize(self, _release, self._server, self._stop_player)
        self._player.start()

    @property
    def server(self) -> viser.ViserServer:
        """The viser server, for markers and GUI beyond what this class draws."""
        return self._server

    @property
    def url(self) -> str:
        """Address to open in a browser."""
        return f"http://{self._host}:{self._server.get_port()}"

    def update_environment(self, env: Environment) -> None:
        """Replace the scene with `env`'s links and visuals at its current state.

        A floor grid (`/floor`) is laid under the scene's footprint at its current state.

        The current trajectory stays when `env` has all its joints, so a re-pushed
        environment keeps playing; otherwise it is dropped with a warning.

        Args:
            env: Environment to draw; kept for later pose updates.

        Raises:
            UnsupportedGeometryError: a visual has no mesh form; the current scene stays.
        """
        # Converted before anything changes, and off the lock: playback runs on meanwhile.
        scene_graph = env.getSceneGraph()
        link_visuals = {
            link_name: [
                (isometry_to_pose(visual.origin), visual_to_trimesh(visual, link_name))
                for visual in scene_graph.getLink(link_name).visual
            ]
            for link_name in (lid.name() for lid in env.getLinkIds())
        }
        world = {
            name: pose_matrix(pose)
            for name, pose in link_poses(env, [], np.empty(0, dtype=np.float64)).items()
        }
        floor = Floor.under(
            (world[link_name] @ pose_matrix(pose), mesh)
            for link_name, visuals in link_visuals.items()
            for pose, meshes in visuals
            for mesh in meshes
        )
        with self._pose_lock:
            self._clear_scene()
            self._env = env
            for link_name, visuals in link_visuals.items():
                frame_name = f"/links/{link_name}"
                self._link_frames[link_name] = self._server.scene.add_frame(
                    frame_name, show_axes=False
                )
                for i, ((position, wxyz), meshes) in enumerate(visuals):
                    for j, mesh in enumerate(meshes):
                        self._visual_handles.append(
                            self._server.scene.add_mesh_trimesh(
                                f"{frame_name}/visual_{i}_{j}", mesh, position=position, wxyz=wxyz
                            )
                        )
            self._server.scene.add_grid(
                "/floor",
                width=floor.size_m,
                height=floor.size_m,
                plane="xy",
                cell_size=FLOOR_CELL_M,
                section_size=FLOOR_SECTION_M,
                position=(*floor.center_m, floor.z_m),
                shadow_opacity=FLOOR_SHADOW_OPACITY,
            )
            traj = self._trajectory
            if traj is not None and not set(traj.joint_names) <= {
                jid.name() for jid in env.getJointIds()
            }:
                logger.warning(
                    f"dropping the trajectory: the new environment lacks some of "
                    f"{list(traj.joint_names)}"
                )
                self._clear_trajectory()
            self._pose_links(
                [jid.name() for jid in env.getActiveJointIds()],
                np.asarray(env.getCurrentJointValues(), dtype=np.float64),
            )

    def update_joint_positions(self, joint_names: Sequence[str], q: ArrayLike) -> None:
        """Show the environment with the named joints at `q`; stops playback.

        Args:
            joint_names: Joints to set; others keep the environment's current values.
            q: Value per joint.

        Raises:
            NoEnvironmentError: no environment yet.
            UnknownJointError: a name is not a joint of the environment.
            StaleSceneError: the environment gained or lost links; push it again.
        """
        with self._pose_lock:
            self._pose_links(joint_names, np.asarray(q, dtype=np.float64))
            self._gui_play.value = False

    def update_trajectory(
        self,
        trajectory: CompositeInstruction | Trajectory,
        *,
        untimed_step_s: float | None = None,
    ) -> None:
        """Animate `trajectory` from its start; loops while `Loop` is on.

        Args:
            trajectory: Planned program or joint trajectory.
            untimed_step_s: For a program without waypoint times, the time between
                waypoints [s]; see `Trajectory.from_composite`.

        Raises:
            NoEnvironmentError: no environment yet.
            UntimedTrajectoryError: the program has no times and `untimed_step_s` is `None`.
            UnknownJointError: the trajectory names a joint the environment lacks.
            StaleSceneError: the environment gained or lost links; push it again.
        """
        traj = (
            trajectory
            if isinstance(trajectory, Trajectory)
            else Trajectory.from_composite(trajectory, untimed_step_s=untimed_step_s)
        )
        with self._pose_lock:
            # Posing first validates: a bad trajectory raises before anything changes.
            self._pose_links(traj.joint_names, traj.sample(0.0))
            self._trajectory = traj
            self._gui_time.max = max(traj.duration_s, TIME_SLIDER_STEP_S)
            self._gui_time.disabled = False
            self._t_s = 0.0
            self._gui_time.value = 0.0
            self._gui_play.value = True

    def show_time(self, t_s: float) -> None:
        """Pose the scene at `t_s` along the current trajectory.

        Args:
            t_s: Trajectory time [s], clamped to the trajectory.

        Raises:
            NoTrajectoryError: no trajectory loaded.
            StaleSceneError: the environment gained or lost links; push it again.
        """
        with self._pose_lock:
            traj = self._trajectory
            if traj is None:
                raise NoTrajectoryError("call update_trajectory() first")
            self._pose_links(traj.joint_names, traj.sample(t_s))

    def plot_trajectory(
        self,
        trajectory: CompositeInstruction | Trajectory,
        manip_info: ManipulatorInfo,
        *,
        axes_length: float = PLOT_AXES_LENGTH_M,
        color: tuple[int, int, int] = PLOT_COLOR_RGB,
    ) -> None:
        """Draw the TCP path `trajectory` commands, with an axes triad per waypoint.

        See `tcp_path` for how each move type is drawn. Nothing is drawn if it raises.
        Plots belong to the scene: `update_environment` clears them. A program without
        waypoint times is drawn too: the plot shows the path, not its timing.

        Args:
            trajectory: Planned program or joint trajectory.
            manip_info: Group (`manipulator`), TCP (`tcp_frame`, `tcp_offset`), `working_frame`.
            axes_length: Triad axis length [m].
            color: Path colour, 8-bit RGB.

        Raises:
            UnknownJointError: the group has a joint the trajectory lacks.
            NamedTcpOffsetError: `tcp_offset` is a link name.
            UnsupportedMoveTypeError: a move is neither `LINEAR` nor `FREESPACE`.
            MovingWorkingFrameError: a `LINEAR` move's working frame moves with the group.
        """
        traj = (
            trajectory
            if isinstance(trajectory, Trajectory)
            else Trajectory.from_composite(trajectory, untimed_step_s=PLOT_UNTIMED_STEP_S)
        )
        with self._pose_lock:
            path = tcp_path(self._require_env(), traj, manip_info)
            n = len(self._plot_handles) // 2
            self._plot_handles.append(
                self._server.scene.add_line_segments(
                    f"/plot/{n}/path", path.segments, color, thickness=PLOT_PATH_THICKNESS_M
                )
            )
            self._plot_handles.append(
                self._server.scene.add_batched_axes(
                    f"/plot/{n}/axes",
                    path.wxyzs,
                    path.positions,
                    axes_length=axes_length,
                    axes_radius=axes_length * PLOT_AXES_RADIUS_RATIO,
                )
            )

    def record(self, phases: Sequence[RecordingPhase], *, fps: float = RECORD_FPS_HZ) -> bytes:
        """Record `phases` in order as `.viser` file content, for viser's static client.

        The scene as it stands (environment, `plot_trajectory`, `server.scene` additions)
        becomes the recording's start, so add those first. Playback waits meanwhile, and
        the live scene returns to its environment and poses afterwards, also when a
        phase fails.

        Args:
            phases: What to play; empty records the scene as it stands, with no timeline.
            fps: Frames per second [Hz].

        Returns:
            The file's bytes.

        Raises:
            RecordingFpsError: `fps` is not positive.
            NoEnvironmentError: no environment yet.
            UnknownJointError: a trajectory names a joint its phase's environment lacks.
            StaleSceneError: a phase's environment has other links than the scene.
        """
        if not fps > 0.0:
            raise RecordingFpsError(f"fps must be positive, got {fps}")
        trajectories = [
            phase.trajectory
            if isinstance(phase.trajectory, Trajectory)
            else Trajectory.from_composite(phase.trajectory)
            for phase in phases
        ]
        dt_s = 1.0 / fps
        with self._pose_lock:
            live_env = self._require_env()
            # Copies: viser updates a frame's pose arrays in place.
            live_poses = {
                name: (frame.position.copy(), frame.wxyz.copy())
                for name, frame in self._link_frames.items()
            }
            serializer = self._server.get_scene_serializer()
            try:
                clock_s = 0.0
                for phase, traj in zip(phases, trajectories, strict=True):
                    self._env = phase.env
                    # One frame between phases, so the next one's start is seen.
                    start_s = clock_s + dt_s if clock_s > 0.0 else clock_s
                    times_s = np.append(np.arange(0.0, traj.duration_s, dt_s), traj.duration_s)
                    for t_s in times_s:
                        at_s = start_s + float(t_s)
                        serializer.insert_sleep(at_s - clock_s)
                        clock_s = at_s
                        self._pose_links(traj.joint_names, traj.sample(float(t_s)))
            finally:
                try:
                    # Also on failure: an unserialized recording stays registered with viser.
                    # First, so the restore below is not recorded as a frame.
                    data = serializer.serialize()
                finally:
                    self._env = live_env
                    for name, (position, wxyz) in live_poses.items():
                        self._link_frames[name].position = position
                        self._link_frames[name].wxyz = wxyz
            return data

    def close(self) -> None:
        """Stop the player, stop serving and release the port. Idempotent.

        Raises:
            ViewerCloseTimeoutError: the player did not exit within `PLAYER_JOIN_TIMEOUT_S`.
        """
        if self._closed:
            return
        self._closed = True
        self._finalizer.detach()
        self._stop_player.set()
        self._player.join(PLAYER_JOIN_TIMEOUT_S)
        if self._player.is_alive():
            self._server.stop()
            raise ViewerCloseTimeoutError(
                f"player thread still running {PLAYER_JOIN_TIMEOUT_S} s after close()"
            )
        # A push on another thread (a GUI callback) finishes before the server goes.
        with self._pose_lock:
            self._server.stop()

    def serve_forever(self) -> None:
        """Block until Ctrl-C, then `close()`. Ctrl-C is the way out, so it returns normally."""
        try:
            while True:
                time.sleep(SERVE_POLL_S)
        except KeyboardInterrupt:
            logger.info("interrupted: closing the viewer")
        finally:
            self.close()

    def __enter__(self) -> TesseractViewer:
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        tb: TracebackType | None,
    ) -> None:
        if exc is None:
            self.close()
            return
        # An exception is already on its way out: a close() failure must not replace it.
        try:
            self.close()
        except ViewerCloseTimeoutError as close_error:
            logger.error(
                f"close() failed while handling {exc_type.__name__ if exc_type else exc}: {close_error}"
            )
            exc.add_note(f"and closing the viewer then failed: {close_error}")

    def _require_env(self) -> Environment:
        if self._env is None:
            raise NoEnvironmentError("call update_environment() first")
        return self._env

    def _pose_links(self, joint_names: Sequence[str], q: NDArray[np.float64]) -> None:
        with self._pose_lock:
            poses = link_poses(self._require_env(), joint_names, q)
            if poses.keys() != self._link_frames.keys():
                added = sorted(poses.keys() - self._link_frames.keys())
                removed = sorted(self._link_frames.keys() - poses.keys())
                raise StaleSceneError(
                    f"environment links changed (added {added}, removed {removed}): "
                    "call update_environment() again"
                )
            with self._server.atomic():
                for link_name, (position, wxyz) in poses.items():
                    frame = self._link_frames[link_name]
                    frame.position = position
                    frame.wxyz = wxyz

    def _on_time_dragged(self, event: viser.GuiEvent) -> None:
        # The player sets the slider too; only a browser drag pauses and scrubs.
        if event.client is None:
            return
        with self._pose_lock:
            # A drag already in flight when update_environment() dropped the trajectory.
            if self._trajectory is None:
                return
            self._gui_play.value = False
            self._t_s = self._gui_time.value
            self.show_time(self._t_s)

    def _play_once(self) -> None:
        """One player iteration: a tick if the pose lock frees up within a frame."""
        try:
            # Timed: a long push holds the lock, and close() must still be able to stop this.
            if not self._pose_lock.acquire(timeout=PLAYBACK_DT_S):
                return
            try:
                self._tick()
            except Exception:
                # No caller to raise to, e.g. the environment changed behind the viewer.
                # Pause so it logs once; Play or update_trajectory() try again.
                logger.exception("playback paused: this tick failed")
                self._gui_play.value = False
            finally:
                self._pose_lock.release()
        finally:
            with self._ticked:
                self._ticks += 1
                self._ticked.notify_all()

    def wait_player_iterations(self, count: int, timeout_s: float) -> bool:
        """Block until the player has run `count` more iterations (ticked or skipped).

        Args:
            count: Iterations to wait for.
            timeout_s: Longest wait [s].

        Returns:
            Whether the player got there within `timeout_s`.
        """
        with self._ticked:
            target = self._ticks + count
            return self._ticked.wait_for(lambda: self._ticks >= target, timeout_s)

    def _tick(self) -> None:
        # Under the pose lock: a pause from another thread cannot interleave with a frame.
        traj = self._trajectory
        if traj is None or not self._gui_play.value:
            return
        step_s = PLAYBACK_DT_S * self._gui_speed.value
        t_s = self._t_s + step_s
        at_end = False
        if t_s > traj.duration_s:
            if self._gui_loop.value:
                # Show the start on each wrap. Only a loop shorter than a frame
                # needs a remainder, otherwise every tick would land at zero.
                if step_s <= traj.duration_s or self._t_s >= traj.duration_s:
                    t_s = 0.0
                else:
                    t_s %= traj.duration_s
                    if t_s == self._t_s:  # Whole loops per tick would freeze the display.
                        t_s = traj.duration_s
            else:
                t_s = traj.duration_s
                at_end = True
        loop = self._server.get_event_loop()
        if not _call_on_loop(loop, partial(self._advance_slider, self._t_s, t_s)):
            return
        if at_end:
            self._gui_play.value = False
        self._t_s = t_s
        self.show_time(t_s)

    def _advance_slider(self, from_s: float, to_s: float) -> bool:
        # On viser's event loop, which writes a browser drag to the slider and then hands its
        # callback to a thread that waits on the pose lock and reads the slider back. A slider
        # off `from_s` holds such a drag: writing it here would lose the drag.
        if self._gui_time.value != from_s:
            return False
        self._gui_time.value = to_s
        return True

    def _clear_trajectory(self) -> None:
        self._trajectory = None
        self._t_s = 0.0
        self._gui_time.value = 0.0
        self._gui_time.max = EMPTY_TIME_MAX_S
        self._gui_time.disabled = True

    def _clear_scene(self) -> None:
        for handle in self._visual_handles:
            handle.remove()
        for frame in self._link_frames.values():
            frame.remove()
        for plot in self._plot_handles:
            plot.remove()
        self._visual_handles.clear()
        self._link_frames.clear()
        self._plot_handles.clear()


def _play(viewer_ref: weakref.ref[TesseractViewer], stop: threading.Event) -> None:
    """The player thread: one iteration per frame until `stop`, or the viewer is collected."""
    while not stop.wait(PLAYBACK_DT_S):
        viewer = viewer_ref()
        if viewer is None:
            return
        viewer._play_once()
        del viewer


def _weak_callback(
    method: Callable[[viser.GuiEvent], None],
) -> Callable[[viser.GuiEvent], None]:
    """`method` as a GUI callback that does not keep its viewer alive."""
    ref = weakref.WeakMethod(method)

    def call(event: viser.GuiEvent) -> None:
        bound = ref()
        if bound is not None:
            bound(event)

    return call


def _release(server: viser.ViserServer, stop: threading.Event) -> None:
    """Finalizer of an unclosed viewer: stop its player and release its port."""
    stop.set()
    server.stop()


def _call_on_loop[T](loop: asyncio.AbstractEventLoop, call: Callable[[], T]) -> T:
    """Run `call` on `loop` from another thread and return its result.

    Args:
        loop: A running event loop on another thread.
        call: What to run there; short, as it holds up the loop.

    Returns:
        What `call` returned; what it raised is raised here.

    Raises:
        ViserLoopTimeoutError: `loop` did not start `call` within `VISER_LOOP_TIMEOUT_S`;
            `call` then never runs.
    """
    future: concurrent.futures.Future[T] = concurrent.futures.Future()

    def run() -> None:
        # False once the caller gave up: the call must not run late.
        if not future.set_running_or_notify_cancel():
            return
        try:
            future.set_result(call())
        except Exception as error:
            future.set_exception(error)

    loop.call_soon_threadsafe(run)
    try:
        return future.result(VISER_LOOP_TIMEOUT_S)
    except TimeoutError:
        # cancel() fails once run() has started: then it finishes, short, and its result stands.
        if future.cancel():
            raise ViserLoopTimeoutError(
                f"viser's event loop did not start a slider write within {VISER_LOOP_TIMEOUT_S} s"
            ) from None
        return future.result()
