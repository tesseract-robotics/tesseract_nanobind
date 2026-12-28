"""Run a Tesseract example once and play it in a local RViz 2 window."""

import argparse
from math import isfinite
from os import environ
from pathlib import Path
from tempfile import TemporaryDirectory

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.utilities import try_shutdown

from .bag import export
from .interactive import interactive
from .live import Display
from .planning import abb_cell
from .playback import Seconds, Timeline
from .scene import EXAMPLES, load_scene
from .view import window

# Separate from the preview action's test domains and the default ROS domain.
GALLERY_DOMAIN = 85


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, prog="pixi run rviz")
    parser.add_argument("example", nargs="?", choices=sorted(EXAMPLES), metavar="EXAMPLE")
    parser.add_argument("--list", action="store_true", help="list available examples and exit")
    parser.add_argument(
        "--interactive", action="store_true", help="drag the ABB IRB 2400 tool to plan a preview"
    )
    parser.add_argument(
        "--contacts",
        action="store_true",
        help="show the closest contact inside the model's collision margin",
    )
    parser.add_argument(
        "--export",
        type=Path,
        metavar="DIR",
        help="write a portable MCAP folder without opening RViz",
    )
    parser.add_argument("--at", type=float, help="hold at this many seconds from the start")
    parser.add_argument("--speed", type=float, default=1.0, help="playback speed multiplier")
    parser.add_argument(
        "--domain",
        type=int,
        default=environ.get("ROS_DOMAIN_ID", GALLERY_DOMAIN),
        help="ROS domain for both processes (default 85 or ROS_DOMAIN_ID)",
    )
    args = parser.parse_args()
    if args.list:
        print("\n".join(sorted(EXAMPLES)))
        return
    if not args.example:
        parser.error("choose an example, e.g. pick_and_place, or use --list")
    if args.export and (args.at is not None or args.speed != 1.0):
        parser.error("--export records the entire plan at its original speed")
    if args.interactive and (
        args.example != "abb_irb2400" or args.at is not None or args.export or args.speed != 1.0
    ):
        parser.error("use abb_irb2400 --interactive without --export, --at or --speed")
    environ["ROS_DOMAIN_ID"] = str(args.domain)
    if not isfinite(args.speed) or args.speed <= 0:
        parser.error("--speed must be finite and positive")
    print(f"Preparing {EXAMPLES[args.example].title}…", flush=True)
    timeline = Timeline.build(abb_cell() if args.interactive else load_scene(args.example))
    if args.export:
        destination = Path(environ["INIT_CWD"]) / args.export
        export(timeline, EXAMPLES[args.example], destination, contacts=args.contacts)
        print(f"Recorded {timeline.duration:.3f} s of motion in {destination}")
        return
    at = None if args.at is None else Seconds(args.at)
    if at is not None and not 0 <= at <= timeline.duration:
        parser.error(f"--at must be in [0, {timeline.duration}] s")
    rclpy.init(args=[])
    try:
        node = rclpy.create_node("tesseract_gallery")
        try:
            with TemporaryDirectory(prefix="tesseract-rviz-") as tmp:
                folder = Path(tmp)
                display = Display(node, timeline, folder, contacts=args.contacts)
                with window(
                    EXAMPLES[args.example],
                    folder,
                    contacts=args.contacts,
                    interactive=args.interactive,
                ) as rviz:
                    if args.interactive:
                        with interactive(display) as ui:
                            for _ in display.frames(rviz):
                                display.publish(ui.step())
                    else:
                        display.run(rviz, at, args.speed)
        finally:
            node.destroy_node()
    except (KeyboardInterrupt, ExternalShutdownException):
        return
    finally:
        try_shutdown()


if __name__ == "__main__":
    main()
