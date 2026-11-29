"""scripts/ompl_first_path_probe.py: the row checks, flags and child failures of the probe (#362).

The row checks run on synthetic rows; timing is never asserted. One test plans (`planning`):
it searches `PROBE_SEEDS` for a first path that misses `COST_THRESHOLD` and checks that the
threshold case improves on it.
"""

import json
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "scripts"))

import ompl_first_path_probe as probe  # noqa: E402

pytestmark = pytest.mark.ompl

LIMIT = probe.example.COST_THRESHOLD
MARGIN = probe.example.OMPL_CONTACT_MARGIN_M
# rad: a cost apart from the threshold, on either side of it
COST_OFFSET = 0.05
CHEAP = LIMIT - COST_OFFSET
DEAR = LIMIT + COST_OFFSET
# rad: a path length; under the negative clearance weight a path's cost is below its length, so a
# path longer than the threshold can still meet it.
LENGTH = LIMIT + 0.2
STATES = 300
CHILD_EXIT_CODE = 3
CHILD_STDERR = "planning failed in the child"
CHILD_STDOUT = "printed before the hang"
# s: longer than `CHILD_TIMEOUT_S`, so only the bound can end the child.
CHILD_HANG_SLEEP_S = 600
# s: from spawn, so it must cover the child's interpreter start before its print. Measured here:
# 0.02 to 0.03 s warm at load 54 on 10 cores, 0.25 to 0.5 s cold. A cold start on a loaded CI
# runner is unmeasured, so 60 x the cold figure: 30. Only a hang case waits this long.
CHILD_TIMEOUT_S = 30


def _row(mode, cost=CHEAP, length=LENGTH, states=STATES, margin=MARGIN):
    return {
        "seed": 1,
        "mode": mode,
        "termination": "FIRST_SOLUTION",
        "ompl_s": 0.1,
        "ompl_len": length,
        "ompl_states": states,
        "cost": cost,
        "margin": margin,
    }


def _threshold(**fields):
    return _row(probe.THRESHOLD_MODE, **fields)


def _first(**fields):
    return _row(probe.FIRST_PATH_MODE, **fields)


@pytest.mark.parametrize(
    ("threshold", "first"),
    [
        pytest.param(_threshold(), _first(), id="first path meets the threshold and comes back"),
        # The threshold path is another path (shorter): only a first path that misses may differ.
        pytest.param(
            _threshold(length=LENGTH - COST_OFFSET),
            _first(cost=DEAR),
            id="first path misses, cheaper one kept",
        ),
        pytest.param(
            _threshold(length=LENGTH - COST_OFFSET),
            _first(cost=LIMIT),
            id="first path exactly at it misses",
        ),
    ],
)
def test_check_pair_passes(threshold, first):
    probe.check_pair(threshold, first, paired=True)


@pytest.mark.parametrize(
    "threshold",
    [
        pytest.param(_threshold(cost=DEAR), id="over the threshold"),
        pytest.param(_threshold(cost=LIMIT), id="exactly at the threshold: the test is strict"),
    ],
)
def test_check_pair_refuses_a_threshold_path_that_does_not_meet_it(threshold):
    with pytest.raises(probe.ThresholdNotMetError, match="does not cost less than"):
        probe.check_pair(threshold, _first(cost=DEAR), paired=True)


def test_check_pair_judges_cost_not_length():
    """Both paths are longer than the threshold; their costs are below it."""
    probe.check_pair(_threshold(length=LENGTH), _first(length=LENGTH), paired=True)


@pytest.mark.parametrize(
    "threshold",
    [
        pytest.param(_threshold(length=LENGTH + COST_OFFSET), id="other length"),
        pytest.param(_threshold(states=STATES + 1), id="other state count"),
    ],
)
def test_check_pair_refuses_another_path_when_the_first_met_the_threshold(threshold):
    with pytest.raises(probe.FirstPathMismatchError):
        probe.check_pair(threshold, _first(), paired=True)


def test_check_pair_compares_paths_only_where_the_seed_pairs_the_runs():
    """Unpaired, the two children plan unrelated paths: only each row's own checks hold."""
    probe.check_pair(_threshold(states=STATES + 1), _first(), paired=False)
    with pytest.raises(probe.ThresholdNotMetError):
        probe.check_pair(_threshold(cost=DEAR), _first(), paired=False)


@pytest.mark.parametrize(
    ("threshold", "first"),
    [
        pytest.param(_threshold(margin=None), _first(), id="threshold row"),
        pytest.param(_threshold(), _first(margin=None), id="first-path row"),
    ],
)
def test_check_pair_refuses_a_row_without_a_margin(threshold, first):
    with pytest.raises(probe.MarginMissingError):
        probe.check_pair(threshold, first, paired=True)


def test_check_pair_refuses_a_row_lacking_the_margin_field():
    first = _first()
    del first["margin"]
    with pytest.raises(probe.MarginMissingError):
        probe.check_pair(_threshold(), first, paired=True)


@pytest.mark.parametrize(
    ("threshold", "first"),
    [
        pytest.param(_threshold(margin=2 * MARGIN), _first(), id="threshold row"),
        pytest.param(_threshold(), _first(margin=0.0), id="first-path row"),
    ],
)
def test_check_pair_refuses_a_margin_other_than_the_examples(threshold, first):
    with pytest.raises(probe.MarginMismatchError):
        probe.check_pair(threshold, first, paired=True)


def test_check_pair_reads_the_margin_before_the_paths():
    """A path planned at another margin says nothing about the rules, whatever its length."""
    with pytest.raises(probe.MarginMismatchError):
        probe.check_pair(_threshold(cost=DEAR, margin=0.0), _first(), paired=True)


@pytest.mark.parametrize(
    "argv",
    [
        pytest.param(["--seed", "1"], id="seed only"),
        pytest.param(["--mode", probe.FIRST_PATH_MODE], id="mode only"),
    ],
)
def test_seed_and_mode_are_given_together(monkeypatch, capsys, argv):
    def planned(*_):
        pytest.fail("a bad flag combination must stop before planning")

    monkeypatch.setattr(probe, "probe", planned)
    monkeypatch.setattr(probe, "probe_in_subprocess", planned)
    with pytest.raises(SystemExit) as exit_info:
        probe.main(argv)
    assert exit_info.value.code == 2  # argparse's exit code for a usage error
    assert "--seed and --mode" in capsys.readouterr().err


def test_seed_and_mode_plan_that_row_only(monkeypatch, capsys):
    monkeypatch.setattr(probe, "probe", lambda seed, mode: {"seed": seed, "mode": mode})
    probe.main(["--seed", "4", "--mode", probe.THRESHOLD_MODE])
    assert json.loads(capsys.readouterr().out) == {"seed": 4, "mode": probe.THRESHOLD_MODE}


def test_no_flags_sweep_every_seed_in_both_modes(monkeypatch, capsys):
    monkeypatch.setattr(
        probe, "probe_in_subprocess", lambda seed, mode: {**_row(mode), "seed": seed}
    )
    probe.main([])
    rows = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert [(row["seed"], row["mode"]) for row in rows] == [
        (seed, mode)
        for seed in probe.PROBE_SEEDS
        for mode in (probe.THRESHOLD_MODE, probe.FIRST_PATH_MODE)
    ]


@pytest.mark.parametrize("paired", [True, False])
def test_no_flags_pair_the_paths_where_the_seed_reaches_the_planner(monkeypatch, capsys, paired):
    """A first path that met the threshold, then another path: refused only where runs pair."""
    rows = {probe.THRESHOLD_MODE: _threshold(states=STATES + 1), probe.FIRST_PATH_MODE: _first()}
    monkeypatch.setattr(probe, "probe_in_subprocess", lambda _seed, mode: rows[mode])
    monkeypatch.setattr(probe.example, "OMPL_SEED_REACHES_PLANNER", paired)
    if paired:
        with pytest.raises(probe.FirstPathMismatchError):
            probe.main([])
    else:
        probe.main([])


def _child(monkeypatch, tmp_path, source):
    """Make `probe_in_subprocess` run `source` as its child, a real process that plans nothing."""
    script = tmp_path / "child.py"
    script.write_text(source, encoding="utf-8")
    monkeypatch.setattr(probe, "__file__", str(script))


def test_a_failed_child_raises_with_its_stderr(monkeypatch, tmp_path):
    _child(
        monkeypatch,
        tmp_path,
        f"import sys\nsys.stderr.write({CHILD_STDERR!r})\nsys.exit({CHILD_EXIT_CODE})\n",
    )
    with pytest.raises(probe.ProbeRunError) as error:
        probe.probe_in_subprocess(2, probe.FIRST_PATH_MODE)
    message = str(error.value)
    assert CHILD_STDERR in message
    assert str(CHILD_EXIT_CODE) in message
    assert "seed 2" in message
    assert probe.FIRST_PATH_MODE in message


def test_a_child_returns_its_last_line_as_the_row(monkeypatch, tmp_path):
    _child(monkeypatch, tmp_path, "print('a plugin chatters')\nprint('{\"seed\": 2}')\n")
    assert probe.probe_in_subprocess(2, probe.THRESHOLD_MODE) == {"seed": 2}


def test_a_hung_child_raises_with_what_it_printed(monkeypatch, tmp_path):
    """The print is unflushed; `CHILD_HANG_SLEEP_S` is longer than the bound that ends the child."""
    _child(
        monkeypatch,
        tmp_path,
        "import sys, time\n"
        f"print({CHILD_STDOUT!r})\n"
        f"sys.stderr.write({CHILD_STDERR!r})\n"
        f"time.sleep({CHILD_HANG_SLEEP_S})\n",
    )
    with pytest.raises(probe.ProbeHungError) as hung:
        probe.probe_in_subprocess(2, probe.FIRST_PATH_MODE, timeout_s=CHILD_TIMEOUT_S)
    assert isinstance(hung.value, probe.ProbeRunError)
    assert CHILD_STDOUT in hung.value.stdout
    assert CHILD_STDERR in hung.value.stderr
    message = str(hung.value)
    assert CHILD_STDOUT in message
    assert CHILD_STDERR in message
    assert "seed 2" in message
    assert probe.FIRST_PATH_MODE in message


@pytest.mark.planning
def test_threshold_improves_on_a_first_path_that_misses_it():
    """One planner: the first `PROBE_SEEDS` seed whose first path costs at least the threshold.

    Searched, not pinned: no seed's stream is assumed. Everywhere, the threshold case reports
    `OBJECTIVE_SATISFIED` on a path costing less than the threshold. Where the seed reaches the
    planner, the two children replay one stream, so the threshold path must also differ from the
    first path: the loop improved on it.
    """
    first_costs = {}
    for seed in probe.PROBE_SEEDS:
        first = probe.probe_in_subprocess(seed, probe.FIRST_PATH_MODE)
        first_costs[seed] = first["cost"]
        if first["cost"] >= LIMIT:
            break
    else:
        pytest.fail(f"no first path costs at least {LIMIT} rad: {first_costs}")

    threshold = probe.probe_in_subprocess(seed, probe.THRESHOLD_MODE)

    assert threshold["termination"] == "OBJECTIVE_SATISFIED", threshold
    assert threshold["cost"] < LIMIT, threshold
    if probe.example.OMPL_SEED_REACHES_PLANNER:
        same_path = all(threshold[f] == first[f] for f in probe.COMPARED_FIELDS)
        assert not same_path, (threshold, first)
