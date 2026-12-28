"""Run one experiment on the editable build with pixi run bench-batched --output timings.csv."""

import argparse
from collections.abc import Iterator
from pathlib import Path

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.planning import Robot

from .contacts import contacts
from .distance_fields import distance_fields
from .kinematics import MILLION, ROWS, TIP, configurations, kinematics, million
from .planning import planning
from .results import PATHS, Table, paired_change, save
from .timing import ROUNDS, Case, Observations, measure
from .transforms import transforms

SECTIONS = ("kinematics", "transforms", "distance-fields", "contacts", "planning", "million")
# Single input, short trajectory, moderate batch and the test_batched_api reference size.
SIZES = (1, 16, 128, ROWS)
NS_PER_SECOND = 1_000_000_000


def cases(section: str, robot: Robot) -> Iterator[tuple[int, Case]]:
    group = robot.env.getKinematicGroup("manipulator")
    match section:
        case "kinematics":
            qs = configurations(group)
            for size in SIZES:
                for case in kinematics(robot, qs[:size]):
                    yield size, case
        case "transforms":
            poses = group.calcFwdKin_each(configurations(group), [TIP])[:, 0]
            for case in transforms(poses):
                yield len(poses), case
        case "distance-fields":
            yield from distance_fields()
        case "contacts":
            yield from contacts()
        case "planning":
            yield from planning()
        case "million":
            for case in million(robot):
                yield MILLION, case


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--section", choices=SECTIONS, help="Run just one section")
    parser.add_argument("--output", type=Path, help="Write all paired rounds as CSV")
    parser.add_argument(
        "--rounds", type=int, default=ROUNDS, help=f"Rounds per case (default {ROUNDS})"
    )
    args = parser.parse_args()
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    robot = Robot.from_tesseract_support("abb_irb2400", locator)
    table: Table = {}
    for section in (args.section,) if args.section else SECTIONS:
        for count, (operation, calls) in cases(section, robot):
            records: Observations = []
            times = measure(count, *calls, repeats=args.rounds, records=records)
            table[section, operation, count] = records
            labels = PATHS[len(calls)]
            elapsed = "  ".join(
                f"{label} {ns * count / NS_PER_SECOND:.7f}s"
                for label, ns in zip(labels, times, strict=True)
            )
            change, low, high = paired_change([r[-2] for r in records], [r[-1] for r in records])
            print(
                f"{operation} ({count})  {elapsed}  {labels[-2]} vs C++ "
                f"{change:+.1f}% [{low:+.1f}, {high:+.1f}]",
                flush=True,
            )
    if args.output:
        save(args.output, table)


if __name__ == "__main__":
    main()
