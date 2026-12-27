"""Check a complete C++ capture against independent native ABB plans."""

import argparse
import logging
from pathlib import Path
from uuid import UUID

import numpy as np
from rclpy.constants import S_TO_NS
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from tesseract_preview_msgs.action import PreviewJointMotion as Motion
from tesseract_robotics.common import JointState as NativeState

from demo import GOALS, NAMES, START, ABBRadians, PreviewMismatch, check_path, reference

NS_PER_MS = S_TO_NS // 1_000


def captures(directory: Path, trials: int) -> list[tuple[Path, int]]:
    """Pair every ROS goal ID with exactly one recorded result and round trip in ns."""
    rows = (directory / "results.tsv").read_text().splitlines()
    if trials < len(GOALS) or len(rows) != trials:
        raise PreviewMismatch(f"Expected {trials} results covering both directions")
    files = {path.stem: path for path in directory.glob("*.cdr")}
    records: list[tuple[Path, int]] = []
    seen: set[UUID] = set()
    for row in rows:
        try:
            uid, elapsed = row.split("\t")
            goal_id, latency_ns = UUID(uid), int(elapsed)
        except ValueError as exc:
            raise PreviewMismatch(f"Malformed capture record {row!r}") from exc
        if goal_id in seen or uid not in files or latency_ns <= 0:
            raise PreviewMismatch(f"Unmatched or invalid capture record {row!r}")
        seen.add(goal_id)
        records.append((files.pop(uid), latency_ns))
    if files:
        raise PreviewMismatch(f"Unexpected result files {list(files)}")
    return records


def verify_result(data: bytes, goal: ABBRadians, native: list[NativeState]) -> None:
    result = deserialize_message(data, Motion.Result)
    start = result.start
    path = result.trajectory
    if result.failure:
        raise PreviewMismatch(f"{result.failure} {result.message}")
    if result.message:
        logging.getLogger(__name__).warning("Preview diagnostic. %s", result.message)
    if sorted(start.name) != NAMES or len(start.position) != len(NAMES):
        raise PreviewMismatch("Incomplete encoder pose")
    if dict(zip(start.name, start.position, strict=True)) != dict(zip(NAMES, START, strict=True)):
        raise PreviewMismatch("Unexpected encoder pose")
    start_ns = Time.from_msg(start.header.stamp).nanoseconds
    confirmed_ns = Time.from_msg(path.header.stamp).nanoseconds
    if not 0 < start_ns < confirmed_ns:
        raise PreviewMismatch("Missing later confirmation")
    check_path(path, goal, native)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("trials", type=int)
    args = parser.parse_args()
    records = captures(args.directory, args.trials)
    plans = {goal: reference(goal) for goal in GOALS}
    latency_ns: list[int] = []
    for i, (path, elapsed) in enumerate(records):
        goal = GOALS[i % len(GOALS)]
        verify_result(path.read_bytes(), goal, plans[goal])
        latency_ns.append(elapsed)
    print(f"{len(records)}/{args.trials} verified, 0 failures")
    print("Points per direction", [len(path) for path in plans.values()])
    print(
        "Round trip ms (p50, p95, p99, max)",
        np.percentile(latency_ns, [50, 95, 99, 100]) / NS_PER_MS,
    )


if __name__ == "__main__":
    main()
