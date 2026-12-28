"""Open stock RViz with the gallery camera and keep its assets alive until exit."""

from collections.abc import Iterator
from contextlib import contextmanager
from math import atan2, dist, hypot, pi, tan
from pathlib import Path
from subprocess import Popen
from typing import Final

import yaml
from manifest import Camera, Entry

from .contacts import CONTACTS
from .wire import TARGET

TEMPLATE: Final = Path(__file__).with_name("gallery.rviz")
# Ogre's stock Orbit camera has a 45 degree vertical field of view.
ORBIT_FOV_RAD: Final = pi / 4
# Allow time for RViz to shut down its Qt and middleware threads.
CLOSE_TIMEOUT_S: Final = 5
# Look through the front posts, keeping the tool and the shelf opening in view.
PICK_CAMERA: Final = Camera((2.25, -0.15, 1.85), (0.0, 0.32, 1.13), 0.69)
# A side view shows the probe travel and leaves space above for the signed distance.
SDF_CAMERA: Final = Camera((0.25, 1.52, 0.38), (0.13, 0.0, 0.07), 0.65)


class MissingView(Exception):
    """The example has no reviewed camera."""


def config(
    entry: Entry, directory: Path, *, contacts: bool = False, interactive: bool = False
) -> Path:
    cameras = {"pick_and_place_example": PICK_CAMERA, "sdf_collision_example": SDF_CAMERA}
    camera = cameras.get(entry.module, entry.camera)
    if camera is None:
        raise MissingView(entry.module)
    x, y, z = (p - f for p, f in zip(camera.position_m, camera.look_at_m, strict=True))
    distance = dist(camera.position_m, camera.look_at_m)
    settings = yaml.safe_load(TEMPLATE.read_text())
    if contacts:
        settings["Visualization Manager"]["Displays"].append(
            {
                "Class": "rviz_default_plugins/MarkerArray",
                "Name": "Closest contact",
                "Enabled": True,
                "Topic": {"Value": CONTACTS, "Depth": 1},
            }
        )
    if interactive:
        settings["Visualization Manager"]["Displays"].append(
            {
                "Class": "rviz_default_plugins/InteractiveMarkers",
                "Name": "Drag tool to plan",
                "Enabled": True,
                "Interactive Markers Namespace": TARGET,
            }
        )
    view = settings["Visualization Manager"]["Views"]["Current"]
    view["Distance"] = distance * tan(camera.fov_rad / 2) / tan(ORBIT_FOV_RAD / 2)
    view["Focal Point"] = dict(zip("XYZ", camera.look_at_m, strict=True))
    view["Pitch"] = atan2(z, hypot(x, y))
    view["Yaw"] = atan2(y, x)
    output = directory / "gallery.rviz"
    output.write_text(yaml.safe_dump(settings, sort_keys=False))
    return output


@contextmanager
def window(
    entry: Entry, directory: Path, *, contacts: bool = False, interactive: bool = False
) -> Iterator[Popen[bytes]]:
    title = f"Tesseract   /   {entry.title}     —     RViz 2"
    view = config(entry, directory, contacts=contacts, interactive=interactive)
    process = Popen(["rviz2", "-d", str(view), "-t", title])
    try:
        yield process
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=CLOSE_TIMEOUT_S)
