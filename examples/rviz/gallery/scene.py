"""Plan the same scenes the browser recordings use."""

from dataclasses import replace

from lowlevel_scenes import VIEWS, load_low_level
from manifest import Entry, load_manifest
from scenes import SCENES, Scene
from tesseract_robotics.planning import TaskComposer

EXAMPLES = {
    entry.module.removesuffix("_example").removesuffix("_viewer"): entry
    for entry in load_manifest()
    if entry.module in SCENES
}
EXAMPLES.update(
    {
        name: replace(EXAMPLES[view], title=f"{EXAMPLES[view].title} / {name}")
        for name, view in VIEWS.items()
    }
)


def load_scene(name: str) -> Scene:
    """Run the selected planner once. Replays use the same result."""
    entry: Entry = EXAMPLES[name]
    if name in VIEWS:
        return load_low_level(name)
    return SCENES[entry.module](TaskComposer.from_config())
