"""scripts/ompl_docs_figures.py: pure helpers and the page's figure list, no planning (#362)."""

import re
import sys
from dataclasses import asdict
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]
SCRIPTS = REPO / "scripts"
sys.path.insert(0, str(SCRIPTS))

import ompl_docs_figures as figures  # noqa: E402

pytestmark = pytest.mark.ompl

PAGE = REPO / "docs" / "examples" / "ompl.md"
# The page's image references into the figure directory: `![...](../assets/ompl/<name>.png)`.
FIGURE_REFERENCE = re.compile(r"\]\(\.\./assets/ompl/([^)]+)\)")
PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"
# rad: a 3-4-5 step in two joints, so its joint-space length is exactly 5.
STEP_START = (0.0, 0.0)
STEP_END = (3.0, 4.0)
# rad: densify step; the larger joint moves 4 rad, so 4 / 0.5 = 8 sub-steps, 9 samples.
DENSIFY_STEP_RAD = 0.5
DENSIFY_SAMPLES = 9
# m: an axis-aligned cube posed with no rotation.
EDGE_M = 0.2
CENTRE_M = (1.0, -2.0, 0.5)
NO_ROTATION_RAD = (0.0, 0.0, 0.0)
# rad: 45 degrees of yaw widens a cube's top-view outline to edge x sqrt(2).
YAW_45_RAD = (0.0, 0.0, np.pi / 4.0)
# Exact arithmetic up to float round-off on unit-scale values.
ROUND_OFF = 1e-12
STRIP_COUNT = 10
# The search's targets: the edges of the doubling (1, 2, a power of two and its neighbours) and
# the bound itself.
SEARCH_BOUND = 100
SEARCH_TARGETS = (1, 2, 3, 7, 8, 9, 63, 64, 65, SEARCH_BOUND)
# Rungs and the counts the early-ending runs land on in the canned ladder.
CANNED_RUNGS = (1, 2, 3, 10, 20)
CANNED_LANDINGS = {
    "threshold": 3,
    "convergence": 10,
    figures.FIRST_SOLUTION_RUN: 1,
    figures.SOLVER_THRESHOLD_RUN: 3,
}
# A loop holding one path over several rungs: rungs 10 and 20 hold the same path.
SHARED_RUNGS = (10, 20)
OFF_LADDER = 0.5


def test_page_references_exactly_the_figures_the_script_writes():
    referenced = set(FIGURE_REFERENCE.findall(PAGE.read_text()))
    assert referenced == set(figures.FIGURES)


def test_every_figure_is_a_committed_png():
    for name in figures.FIGURES:
        path = figures.FIGURE_DIR / name
        assert path.suffix == ".png"
        assert path.read_bytes()[: len(PNG_SIGNATURE)] == PNG_SIGNATURE, name


def test_densify_bounds_the_step_and_spans_the_path():
    samples, fraction = figures.densify(np.array([STEP_START, STEP_END]), DENSIFY_STEP_RAD)
    assert len(samples) == DENSIFY_SAMPLES
    assert np.max(np.abs(np.diff(samples, axis=0))) <= DENSIFY_STEP_RAD + ROUND_OFF
    np.testing.assert_allclose(samples[[0, -1]], [STEP_START, STEP_END])
    assert fraction[0] == 0.0 and fraction[-1] == 1.0
    assert np.all(np.diff(fraction) > 0)


def test_penetration_span_is_the_first_and_last_negative_sample():
    fraction = [0.0, 0.25, 0.5, 0.75, 1.0]
    assert figures.penetration_span(fraction, [0.1, -0.01, 0.2, -0.02, 0.1]) == (0.25, 0.75)
    with pytest.raises(ValueError, match="no sample"):
        figures.penetration_span(fraction, [0.1] * len(fraction))


def test_cube_corners_follow_the_pose():
    corners = figures.cube_corners_m(EDGE_M, CENTRE_M, NO_ROTATION_RAD)
    assert corners.shape == (8, 3)
    np.testing.assert_allclose(corners.mean(axis=0), CENTRE_M, atol=ROUND_OFF)
    np.testing.assert_allclose(np.ptp(corners, axis=0), [EDGE_M] * 3, atol=ROUND_OFF)
    yawed = figures.cube_corners_m(EDGE_M, CENTRE_M, YAW_45_RAD)
    assert np.ptp(yawed[:, 0]) == pytest.approx(EDGE_M * np.sqrt(2.0), abs=ROUND_OFF)


def test_projected_outline_of_an_axis_aligned_cube_is_its_square():
    corners = figures.cube_corners_m(EDGE_M, CENTRE_M, NO_ROTATION_RAD)
    outline = figures.projected_outline(corners, (0, 1))
    assert len(outline) == 4
    np.testing.assert_allclose(np.ptp(outline, axis=0), [EDGE_M, EDGE_M], atol=ROUND_OFF)


def test_strip_offsets_are_centred_and_bounded():
    assert figures.strip_offsets(1).tolist() == [0.0]
    offsets = figures.strip_offsets(STRIP_COUNT)
    assert offsets.mean() == pytest.approx(0.0)
    assert np.ptp(offsets) == pytest.approx(figures.STRIP_SPREAD)


@pytest.mark.parametrize("target", SEARCH_TARGETS)
def test_first_true_finds_the_threshold_count_evaluating_each_count_once(target):
    evaluated = []

    def satisfied(k):
        evaluated.append(k)
        return k >= target

    assert figures.first_true(satisfied, SEARCH_BOUND) == target
    assert len(evaluated) == len(set(evaluated))


def test_first_true_raises_past_its_bound():
    with pytest.raises(figures.SearchBoundError):
        figures.first_true(lambda k: False, SEARCH_BOUND)


def test_run_names_parse_and_unknown_names_raise():
    for name in figures.FIXED_RUNS:
        assert figures.parse_run(name) == (name, None)
    for prefix in (figures.LADDER_PREFIX, figures.SEARCH_PREFIX):
        assert figures.parse_run(figures.counted_name(prefix, 12)) == (prefix, 12)
    for name in ("ladder_0", "ladder_x", "search_", "solutions_3", "cap"):
        with pytest.raises(figures.UnknownRunError):
            figures.parse_run(name)


def _record(name, positions, termination="MAX_SOLUTIONS"):
    return figures.RunRecord(
        name=name,
        termination=termination,
        ompl_elapsed_s=0.0,
        ompl_positions=[list(p) for p in positions],
        cost_rad=0.0,
        length_rad=0.0,
        ompl_trace=None,
        final_trace=None,
    )


def _canned_records():
    # Rung k holds the one-state path [(k, k)]; each early-ending run holds its landing rung's.
    records = {}
    for k in CANNED_RUNGS:
        name = figures.counted_name(figures.LADDER_PREFIX, k)
        records[name] = _record(name, [(k, k)])
    for name, k in CANNED_LANDINGS.items():
        records[name] = _record(name, [(k, k)])
    return records


def test_ladder_is_sorted_by_solution_count():
    assert [k for k, _ in figures.ladder(_canned_records())] == list(CANNED_RUNGS)


def test_ladder_consistency_names_the_rung_each_run_landed_on():
    landed = figures.check_ladder_consistency(_canned_records())
    assert landed == {name: (k,) for name, k in CANNED_LANDINGS.items()}


def test_ladder_consistency_names_every_rung_holding_the_same_path():
    records = _canned_records()
    shared = [(SHARED_RUNGS[0], SHARED_RUNGS[0])]
    for k in SHARED_RUNGS:
        name = figures.counted_name(figures.LADDER_PREFIX, k)
        records[name] = _record(name, shared)
    records["convergence"] = _record("convergence", shared, "COST_CONVERGED")
    assert figures.check_ladder_consistency(records)["convergence"] == SHARED_RUNGS


def test_ladder_consistency_refuses_a_run_off_the_ladder():
    records = _canned_records()
    records["threshold"] = _record("threshold", [(OFF_LADDER, OFF_LADDER)], "OBJECTIVE_SATISFIED")
    with pytest.raises(figures.LadderInconsistentError, match="threshold"):
        figures.check_ladder_consistency(records)


def test_missing_measurement_names_the_command(tmp_path):
    with pytest.raises(figures.MeasurementMissingError, match="pixi run ompl-docs-figures"):
        figures.load_measurement(tmp_path / "runs.json")
    with pytest.raises(figures.MeasurementMissingError, match="pixi run ompl-seed-report"):
        figures.load_seed_rows(tmp_path / "rows.json")


def test_record_round_trips_through_json():
    trace = figures.PathTrace(
        fraction=[0.0, 1.0], tcp_m=[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]], cube_distance_m=[0.1, 0.2]
    )
    record = figures.RunRecord(
        name="threshold",
        termination="OBJECTIVE_SATISFIED",
        ompl_elapsed_s=0.5,
        ompl_positions=[[0.0], [1.0]],
        cost_rad=3.4,
        length_rad=3.6,
        ompl_trace=trace,
        final_trace=None,
    )
    assert figures.record_from_json(asdict(record)) == record
