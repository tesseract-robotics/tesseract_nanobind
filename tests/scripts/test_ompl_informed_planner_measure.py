"""scripts/ompl_informed_planner_measure.py: canned rows and canned children, no planning (#362)."""

import json
import platform
import sys
from dataclasses import asdict, fields
from pathlib import Path

import pytest

from tesseract_robotics.collision import CollisionEvaluatorType
from tesseract_robotics.motion_planners_ompl import OMPLSolverConfig
from tesseract_robotics.motion_planners_ompl.termination import (
    TerminationReasonMissingError,
)

REPO = Path(__file__).resolve().parents[2]
SCRIPTS = REPO / "scripts"
sys.path.insert(0, str(SCRIPTS))

import ompl_box_scene as box_scene  # noqa: E402
import ompl_informed_planner_measure as measure  # noqa: E402

pytestmark = pytest.mark.ompl

CANNED_STDOUT = "printed before the hang"
CANNED_STDERR = "failed in the canned child"
CANNED_EXIT_CODE = 3
# s: longer than the bound below, so only the bound can end the child.
CANNED_SLEEP_S = 600
# s: 10 x interpreter startup (0.25 to 0.5 s here); the canned child prints right after it.
CANNED_TIMEOUT_S = 5

CANNED_SUCCESS = (
    "Found valid solution (termination: TIME_LIMIT deadline_reached=true, "
    "FIRST_SOLUTION deadline_reached=false)"
)
CANNED_FAILURE = "Failed to find valid solution: termination: TIME_LIMIT deadline_reached=true"
# A 3-4-5 step: the polyline length is exactly 5 rad.
CANNED_POSITIONS = ([0.0, 0.0], [3.0, 4.0])
CANNED_LENGTH_RAD = 5.0
CANNED_ELAPSED_S = 5.012
CANNED_HEADER = measure.MeasureHeader(
    label=measure.LABEL,
    python="3.12.0",
    platform="Canned arm64",
    uptime="up 1 day, load averages: 1.00 2.00 3.00",
    git_head="abc1234+dirty",
    seeds=(1, 2),
    planner_count=2,
)


def _row(planner="BIT*", seed=1, **overrides) -> measure.MeasureRow:
    values = {
        "planner": planner,
        "seed": seed,
        "successful": True,
        "reason": "TIME_LIMIT, FIRST_SOLUTION",
        "deadline_reached": "true, false",
        "final_cost_rad": CANNED_LENGTH_RAD,
        "elapsed_s": CANNED_ELAPSED_S,
        "message": CANNED_SUCCESS,
    }
    return measure.MeasureRow(**{**values, **overrides})


def test_row_schema():
    assert [f.name for f in fields(measure.MeasureRow)] == [
        "planner",
        "seed",
        "successful",
        "reason",
        "deadline_reached",
        "final_cost_rad",
        "elapsed_s",
        "message",
    ]
    row = _row()
    assert measure.MeasureRow(**json.loads(json.dumps(asdict(row)))) == row
    assert {name for name, _ in measure.COLUMNS} <= set(asdict(row))


def test_the_planners_are_the_briefs_four():
    assert list(measure.PLANNERS) == ["RRTConnect", "BIT*", "AIT*", "EIT*"]
    assert list(measure.MEASURE_SEEDS) == [1, 2, 3, 4, 5]


def test_table_writer_headers_the_run_and_marks_missing_values():
    rows = [
        _row(),
        _row(
            "EIT*",
            2,
            successful=False,
            reason=None,
            deadline_reached=None,
            final_cost_rad=None,
            message=CANNED_FAILURE,
        ),
    ]
    table = measure.to_markdown(rows, CANNED_HEADER)
    lines = table.splitlines()

    assert "Python-timed, one run, load recorded" in lines[0]
    for text in ("3.12.0", "Canned arm64", "abc1234+dirty"):
        assert text in lines[0]
    assert "Seeds [1, 2], 2 planners" in lines[1]
    assert "load averages: 1.00 2.00 3.00" in lines[2]
    assert lines[4] == (
        "| planner | seed | reason | deadline reached | final cost (rad) | elapsed (s) | message |"
    )
    assert lines[6] == "| BIT* | 1 | TIME_LIMIT, FIRST_SOLUTION | true, false | 5.000 | 5.012 | - |"
    assert lines[7] == f"| EIT* | 2 | - | - | - | 5.012 | {CANNED_FAILURE} |"


def test_json_writer_holds_header_and_rows():
    parsed = json.loads(measure.to_json([_row()], CANNED_HEADER))
    assert parsed["header"]["git_head"] == "abc1234+dirty"
    assert parsed["header"]["seeds"] == [1, 2]
    assert parsed["header"]["planner_count"] == 2
    assert parsed["rows"] == [asdict(_row())]


def test_make_row_reads_the_reasons_from_the_message():
    row = measure.make_row(
        "BIT*",
        1,
        successful=True,
        message=CANNED_SUCCESS,
        elapsed_s=CANNED_ELAPSED_S,
        positions=CANNED_POSITIONS,
    )
    assert row.reason == "TIME_LIMIT, FIRST_SOLUTION"
    assert row.deadline_reached == "true, false"
    assert row.final_cost_rad == pytest.approx(CANNED_LENGTH_RAD)
    assert row.elapsed_s == CANNED_ELAPSED_S


def test_a_failed_solve_has_no_reason_and_no_cost():
    row = measure.make_row(
        "AIT*",
        1,
        successful=False,
        message=CANNED_FAILURE,
        elapsed_s=CANNED_ELAPSED_S,
        positions=(),
    )
    assert row.reason is None
    assert row.deadline_reached is None
    assert row.final_cost_rad is None
    assert row.message == CANNED_FAILURE


def test_a_successful_message_without_a_reason_raises():
    with pytest.raises(TerminationReasonMissingError):
        measure.make_row(
            "AIT*",
            1,
            successful=True,
            message="Found valid solution",
            elapsed_s=CANNED_ELAPSED_S,
            positions=CANNED_POSITIONS,
        )


def test_an_unknown_planner_raises():
    with pytest.raises(measure.UnknownPlannerError):
        measure.run_planner("RRT*", 1)


def _child(monkeypatch, tmp_path, source):
    """Make `measure.measure` run `source` as its child, a real process that plans nothing."""
    script = tmp_path / "child.py"
    script.write_text(source, encoding="utf-8")
    monkeypatch.setattr(measure, "__file__", str(script))


def test_a_hung_child_raises_with_what_it_printed(monkeypatch, tmp_path):
    _child(
        monkeypatch,
        tmp_path,
        "import sys, time\n"
        f"print({CANNED_STDOUT!r})\n"
        f"sys.stderr.write({CANNED_STDERR!r})\n"
        f"time.sleep({CANNED_SLEEP_S})\n",
    )
    with pytest.raises(measure.MeasureHungError) as hung:
        measure.measure([2], ["BIT*"], timeout_s=CANNED_TIMEOUT_S)
    assert isinstance(hung.value, measure.MeasureRunError)
    assert CANNED_STDOUT in hung.value.stdout
    assert CANNED_STDERR in hung.value.stderr
    assert CANNED_STDOUT in str(hung.value)
    assert CANNED_STDERR in str(hung.value)
    assert "BIT* seed 2" in str(hung.value)


def test_a_failed_child_raises_with_its_stderr(monkeypatch, tmp_path):
    _child(
        monkeypatch,
        tmp_path,
        f"import sys\nsys.stderr.write({CANNED_STDERR!r})\nsys.exit({CANNED_EXIT_CODE})\n",
    )
    with pytest.raises(measure.MeasureRunError) as failed:
        measure.measure([2], ["EIT*"])
    assert not isinstance(failed.value, measure.MeasureHungError)
    assert CANNED_STDERR in str(failed.value)
    assert f"exited {CANNED_EXIT_CODE}" in str(failed.value)


def test_a_child_without_a_row_raises(monkeypatch, tmp_path):
    _child(monkeypatch, tmp_path, "print('not a row')\n")
    with pytest.raises(measure.MeasureOutputError) as bad:
        measure.measure([2], ["EIT*"])
    assert "not a row" in bad.value.stdout


def test_the_parent_collects_each_childs_row(monkeypatch, tmp_path):
    """One child per (planner, seed), in seed-major order; the child's last line is the row."""
    _child(
        monkeypatch,
        tmp_path,
        "import json, sys\n"
        "print('noise from a C++ logger')\n"
        "args = sys.argv\n"
        "seed = int(args[args.index('--seed') + 1])\n"
        "planner = args[args.index('--planner') + 1]\n"
        "print(json.dumps({'planner': planner, 'seed': seed, 'successful': True,\n"
        f"  'reason': 'TIME_LIMIT', 'deadline_reached': 'true',\n"
        f"  'final_cost_rad': {CANNED_LENGTH_RAD},\n"
        f"  'elapsed_s': {CANNED_ELAPSED_S}, 'message': 'canned'}}))\n",
    )
    rows = measure.measure([1, 2], ["BIT*", "AIT*"])
    assert [(r.seed, r.planner) for r in rows] == [
        (1, "BIT*"),
        (1, "AIT*"),
        (2, "BIT*"),
        (2, "AIT*"),
    ]


def test_a_failure_message_reaches_the_table_truncated_and_json_keeps_it_whole():
    long_message = "Failed: " + "x" * (measure.MESSAGE_MAX_CHARS * 2) + " | tail"
    row = _row(
        successful=False,
        reason=None,
        deadline_reached=None,
        final_cost_rad=None,
        message=long_message,
    )
    cell = measure.to_markdown([row], CANNED_HEADER).splitlines()[-1].split(" | ")[-1]
    assert len(cell.removesuffix(" |")) == measure.MESSAGE_MAX_CHARS
    assert cell.startswith("Failed: xxx")
    assert json.loads(measure.to_json([row], CANNED_HEADER))["rows"][0]["message"] == long_message


def test_a_pipe_in_a_message_does_not_split_the_table_row():
    row = _row(
        successful=False, reason=None, deadline_reached=None, final_cost_rad=None, message="a | b"
    )
    line = measure.to_markdown([row], CANNED_HEADER).splitlines()[-1]
    assert line.endswith(r"| a \| b |")


@pytest.mark.parametrize(
    ("planner", "configurator_type"),
    [
        ("RRTConnect", "RRTConnect"),
        ("BIT*", "BITstar"),
        ("AIT*", "AITstar"),
        ("EIT*", "EITstar"),
    ],
)
def test_the_profile_is_the_briefs(planner, configurator_type):
    profile = measure._profile(planner)
    config = profile.solver_config
    assert [c.getType().name for c in config.planners] == [configurator_type]
    assert config.planning_time == 5.0
    assert config.optimize is True
    assert config.max_solutions == OMPLSolverConfig().max_solutions
    assert profile.contact_manager_config.default_margin == 0.025
    assert profile.collision_check_config.longest_valid_segment_length == 0.1
    assert profile.collision_check_config.type == CollisionEvaluatorType.LVS_DISCRETE


def test_the_box_scene_is_the_briefs():
    assert box_scene.BOX_EDGES_M == (0.4, 0.001, 0.4)
    assert box_scene.BOX_CENTER_M == (0.5, 0.0, 0.55)
    assert box_scene.BOX_JOINT_START.tolist() == [-0.5, 0.5, 0.0, -1.3348, 0.0, 1.4959, 0.0]
    assert box_scene.BOX_JOINT_END.tolist() == [0.5, 0.5, 0.0, -1.3348, 0.0, 1.4959, 0.0]
    assert box_scene.ROBOT_NAME == "lbr_iiwa_14_r820"


def test_the_box_scene_builds_and_holds_the_box():
    env, joint_names = box_scene.build_scene()
    assert len(joint_names) == len(box_scene.BOX_JOINT_START)
    assert env.getSceneGraph().getLink(box_scene.BOX_LINK_NAME) is not None


def test_the_request_holds_start_and_goal():
    env, joint_names = box_scene.build_scene()
    request = box_scene.build_request(env, joint_names, measure._profile("BIT*"))
    assert request.instructions.size() == 2


def test_the_script_does_not_import_the_tests():
    source = Path(measure.__file__).read_text(encoding="utf-8")
    assert "tests." not in source.replace("tests/", "")


def test_header_fields(monkeypatch):
    monkeypatch.setattr(measure, "_commit", lambda: "deadbee")
    monkeypatch.setattr(measure, "_host_output", lambda command: "up 2 days, load averages: 9")
    header = measure.make_header([1, 2, 3], list(measure.PLANNERS))
    assert header.label == "Python-timed, one run, load recorded"
    assert header.python == platform.python_version()
    assert header.platform == f"{platform.system()} {platform.machine()}"
    assert header.uptime == "up 2 days, load averages: 9"
    assert header.git_head == "deadbee"
    assert header.seeds == (1, 2, 3)
    assert header.planner_count == 4
