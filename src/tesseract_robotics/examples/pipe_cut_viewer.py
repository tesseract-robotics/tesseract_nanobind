"""Show the cut path on the material in the cell or pipe frame."""

from __future__ import annotations

import math
from typing import Literal, NamedTuple, get_args

import numpy as np
import viser
from numpy.typing import NDArray

from tesseract_robotics.common import Isometry3d
from tesseract_robotics.environment import Environment
from tesseract_robotics.examples.pipe_cut_geometry import CENTRES, CYAN, TUBE_RADIUS, hardware, tube
from tesseract_robotics.time_parameterization import RelativeTCPKinematics
from tesseract_robotics.viewer import TesseractViewer, Trajectory
from tesseract_robotics.viewer.errors import StaleSceneError
from tesseract_robotics.viewer.poses import isometry_to_pose

View = Literal["Follow", "Cell", "Laser", "Pipe", "Detail"]
MM_PER_M = 1000
# Draw the cut a line radius above the stock so it stays visible on oblique views.
TRACE_WIDTH_M = 0.002
# A short amber tail distinguishes the moving front from the dark trail.
GLOW_S = 0.18
COLD = np.array([33, 39, 51])
HOT = np.array([255, 157, 41])


class Cut(NamedTuple):
    """Waypoint indices for two independent ignitions and a single closed rim."""

    pierce: int
    off: int
    lead: int
    rim: int
    end: int


def speeds(
    path: Trajectory, cuts: tuple[Cut, ...], kin: RelativeTCPKinematics
) -> NDArray[np.float64]:
    """Estimate speed along the actual seven-axis path at the timer's timestamps."""
    # --8<-- [start:speeds]
    q_dot = np.gradient(path.positions, path.times_s, axis=0)
    # Each contour and transfer starts and ends at rest. A centred difference
    # across a boundary would mix samples from two distinct moves.
    q_dot[[0, -1]] = 0
    for cut in cuts:
        q_dot[cut.pierce : cut.lead + 1] = 0
        q_dot[cut.end] = 0
    return np.array(
        [
            np.linalg.norm((kin.calcJacobian(np.asarray(q)) @ dq)[:3])
            for q, dq in zip(path.positions, q_dot, strict=True)
        ]
    )
    # --8<-- [end:speeds]


class CutViewer(TesseractViewer):
    """Use one playback clock for the robot, chuck, beam and material removal."""

    def load(
        self,
        env: Environment,
        path: Trajectory,
        cuts: tuple[Cut, ...],
        *,
        initial_view: View = "Follow",
    ) -> None:
        """Draw the cell and evaluate both reference frames at the same waypoints."""
        scene = self.server.scene
        self.cell = scene.add_frame("/links", show_axes=False)
        self.update_environment(env)
        self.env, self.path, self.cuts = env, path, cuts
        self.origin = env.getState().link_transforms["pipe"]
        self.laser = hardware(scene, self.origin.translation)
        self.slugs = tube(scene)

        # --8<-- [start:frames]
        offset = Isometry3d.Identity()
        cell = RelativeTCPKinematics.build(env, path.joint_names, "base_link", "focus", offset)
        pipe = RelativeTCPKinematics.build(env, path.joint_names, "pipe", "focus", offset)
        self.cell_speed, self.pipe_speed = speeds(path, cuts, cell), speeds(path, cuts, pipe)
        self.points = np.array(
            [pipe.calcPose(np.asarray(q)).translation for q in path.positions], dtype=np.float32
        )
        # --8<-- [end:frames]
        self.pipe = pipe
        self.pierce_mark = scene.add_icosphere(
            "/links/pipe/pierce",
            radius=0.002,
            scale=(1, 1, 0.25),
            color=(18, 24, 31),
            cast_shadow=False,
            visible=False,
        )
        self.trace = scene.add_line_segments(
            "/links/pipe/trace",
            points=self.points[None, :2],
            colors=COLD,
            thickness=TRACE_WIDTH_M,
            visible=False,
        )
        # The close-up holds still throughout each hole, then indexes along the pipe.
        self.tracking_times = [path.times_s[i] for cut in cuts for i in (cut.pierce, cut.end)]
        self.tracking_times.append(path.duration_s)
        self.tracking_centres = [y for centre in CENTRES for y in (centre, centre)] + [CENTRES[0]]
        floor = scene.get_handle_by_name("/floor")
        if not isinstance(floor, viser.GridHandle):
            raise StaleSceneError("Missing cell floor")
        floor.cell_color, floor.section_color = (47, 57, 65), (73, 84, 98)
        floor.fade_distance = 4.0
        floor.plane_color, floor.plane_opacity = (27, 34, 41), 0.85
        self.floor = floor
        self.floor_origin = floor.position.copy()
        self.context: list[viser.SceneNodeHandle] = [floor]
        for link in env.getLinkIds():
            if link.name() not in ("focus", "pipe"):
                node = scene.get_handle_by_name("/links/" + link.name())
                if node is None:
                    raise StaleSceneError(f"Missing visual frame for {link.name()}")
                self.context.append(node)

        gui = self.server.gui
        gui.configure_theme(
            dark_mode=True, show_logo=False, show_share_button=False, brand_color=CYAN
        )
        gui.set_panel_label("Tube cutting   /   ABB IRB 2400")
        self.view: viser.GuiDropdownHandle[View] = gui.add_dropdown(
            "View", get_args(View), initial_value=initial_view
        )
        self.metrics = gui.add_html("")
        if initial_view == "Follow":
            gui.main_panel.minimize()
        self.at_s = 0.0
        self.view.on_update(self._change_view)
        self._camera()
        self.seek(0.0)

    def _camera(self) -> None:
        """Keep the focus and workpiece visible as the arm moves along the tube."""
        centre = self.origin.translation
        for item in self.context:
            item.visible = self.view.value not in ("Pipe", "Detail")
        if self.view.value == "Follow":
            eye = np.array([2.83, -1.02, 1.72])
            target = np.array([0.60, 0.075, 0.70])
        elif self.view.value == "Cell":
            eye = np.array([2.57, -1.02, 1.67])
            target = np.array([0.60, 0.08, 0.83])
        elif self.view.value == "Detail":
            eye = centre + [0.176, -0.084, 0.330]
            target = centre + [0, 0.014, 0.115]
        elif self.view.value == "Pipe":
            eye = centre + [0.56, -0.07, 0.96]
            target = centre + [0, 0.04, 0.11]
        else:
            eye = centre + [0.82, -0.35, 0.68]
            target = centre + [0, 0.04, 0.12]
        camera = self.server.initial_camera
        camera.position, camera.look_at, camera.up = eye, target, (0, 0, 1)
        camera.fov = math.radians(44)
        for client in self.server.get_clients().values():
            client.camera.position, client.camera.look_at = eye, target
            client.camera.up_direction = (0, 0, 1)
            client.camera.fov = camera.fov

    def _change_view(self, event: viser.GuiEvent[viser.GuiDropdownHandle[View]]) -> None:
        """Switch frames at the current time, including while playback is paused."""
        self._camera()
        self._decorate(self.at_s)

    def seek(self, t_s: float) -> None:
        """Pose a single frame with playback stopped, e.g. for a recording."""
        self.update_joint_positions(self.path.joint_names, self.path.sample(t_s))
        self._decorate(t_s)

    def show_time(self, t_s: float) -> None:
        """Update the workpiece on every playback tick and slider drag."""
        with self.server.atomic():
            super().show_time(t_s)
            self._decorate(t_s)

    def _trace(self, cut: Cut, t_s: float, q: NDArray[np.float64]) -> None:
        """End the visible trace at the interpolated focus, even between waypoints."""
        past = slice(cut.lead, int(np.searchsorted(self.path.times_s, t_s)))
        tip = self.pipe.calcPose(q).translation
        line: NDArray[np.float64] = np.vstack((self.points[past], tip), dtype=np.float64)
        line[:, [0, 2]] *= 1 + TRACE_WIDTH_M / (2 * TUBE_RADIUS)
        age = t_s - np.append(self.path.times_s[past], t_s)
        heat = np.maximum(0, 1 - age / GLOW_S)
        colours = (COLD + heat[:, None] * (HOT - COLD)).astype(np.uint8)
        self.trace.points = np.stack((line[:-1], line[1:]), axis=1).astype(np.float32)
        self.trace.colors = np.stack((colours[:-1], colours[1:]), axis=1)

    def _decorate(self, t_s: float) -> None:
        self.at_s = t_s
        times = self.path.times_s
        index = int(np.searchsorted(times, t_s, side="right")) - 1
        q = self.path.sample(t_s)
        with self.server.atomic():
            # Reconstruct each state from trajectory time, including on a backward seek.
            completed = 0
            phase = "LASER OFF"
            beam = mark = trace = False
            for cut, slug in zip(self.cuts, self.slugs, strict=True):
                slug.visible = index < cut.end
                completed += int(not slug.visible)
                if cut.pierce <= index < cut.end:
                    self.pierce_mark.position = self.points[cut.pierce]
                    mark = True
                    beam = index < cut.off or index >= cut.lead
                    trace = t_s > times[cut.lead]
                    if index < cut.off:
                        phase = "PIERCE"
                    elif index < cut.lead:
                        phase = "BEAM OFF"
                    else:
                        phase = "LEAD-IN" if index < cut.rim else "CUT"
                    if trace:
                        self._trace(cut, t_s, q)
            self.laser.visible = beam
            self.trace.visible = trace
            self.pierce_mark.visible = mark
            fixed = float(np.interp(t_s, times, self.cell_speed) * MM_PER_M)
            relative = float(np.interp(t_s, times, self.pipe_speed) * MM_PER_M)
            self.metrics.content = (
                "<div style='padding:10px 12px;font-variant-numeric:tabular-nums'>"
                f"<strong style='color:#39ddd4'>{phase}</strong> &nbsp; {completed} / {len(self.cuts)} holes"
                f"<div style='margin-top:7px'>Cell &nbsp; {fixed:.1f} mm/s &nbsp; · &nbsp; "
                f"Pipe &nbsp; <b>{relative:.1f} mm/s</b></div></div>"
            )
            # One change of basis for every link leaves the pipe at its initial pose.
            frame = Isometry3d.Identity()
            centre = np.interp(t_s, self.tracking_times, self.tracking_centres)
            # Follow halfway between the fixed base and the current hole. Moving
            # the entire scene preserves the viewer's own orbit and zoom.
            shift = -centre / 2 if self.view.value == "Follow" else 0.0
            self.floor.position = self.floor_origin + [0, shift, 0]
            if self.view.value == "Follow":
                frame.pretranslate([0, shift, 0])
            elif self.view.value in ("Pipe", "Detail"):
                state = self.env.getState(self.path.joint_names, q)
                frame = self.origin * state.link_transforms["pipe"].inverse()
                if self.view.value == "Detail":
                    frame.pretranslate([0, -centre, 0])
            self.cell.position, self.cell.wxyz = isometry_to_pose(frame)
