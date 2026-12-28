"""Plan the same scenes the browser recordings use."""

from manifest import Entry, load_manifest
from scenes import SCENES, Scene
from tesseract_robotics.planning import TaskComposer

EXAMPLES = {
    entry.module.removesuffix("_example").removesuffix("_viewer"): entry
    for entry in load_manifest()
    if entry.module in SCENES
}


def load_scene(name: str) -> Scene:
    """Run the selected planner once. Replays use the same result."""
    entry: Entry = EXAMPLES[name]
    return SCENES[entry.module](TaskComposer.from_config())
