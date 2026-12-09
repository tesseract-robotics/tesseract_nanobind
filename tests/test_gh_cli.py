"""The gh CLI helper's retry policy, on a faked `gh`: no network, no sleeping."""

import importlib.util
import subprocess
import sys
from pathlib import Path

import pytest

_SCRIPT = Path(__file__).parent.parent / "scripts" / "gh_cli.py"
_spec = importlib.util.spec_from_file_location("gh_cli", _SCRIPT)
assert _spec is not None and _spec.loader is not None
gh_cli = importlib.util.module_from_spec(_spec)
sys.modules["gh_cli"] = gh_cli
_spec.loader.exec_module(gh_cli)

# stderr lines as gh prints them for the failures it meets on hosted runners.
BAD_GATEWAY = "gh: Server Error (HTTP 502)\n"
SECONDARY_RATE_LIMIT = (
    "gh: You have exceeded a secondary rate limit. Please wait a few minutes"
    " before you try again. (HTTP 403)\n"
)
CONNECTION_RESET = (
    'Get "https://api.github.com/repos/org/project/actions/runs/1/jobs":'
    " read tcp 10.1.0.4:50422->140.82.112.6:443: read: connection reset by peer\n"
)
NOT_FOUND = "gh: Not Found (HTTP 404)\n"

# The retry contract, spelled out rather than read back from the module, so a policy that
# stops retrying cannot pass by also changing what the tests expect.
ATTEMPTS = 4
BACKOFF_S = [60.0, 120.0, 240.0]


class FakeGh:
    """Stands in for `subprocess.run`: fails with the scripted outcomes, then succeeds."""

    def __init__(self, failures: list[tuple[int, str]], stdout: str = '{"ok": true}\n') -> None:
        self.failures = list(failures)
        self.stdout = stdout
        self.calls: list[tuple[str, ...]] = []

    def __call__(self, args, **kwargs) -> subprocess.CompletedProcess[str]:
        self.calls.append(tuple(args))
        if self.failures:
            returncode, stderr = self.failures.pop(0)
            return subprocess.CompletedProcess(args, returncode, "", stderr)
        return subprocess.CompletedProcess(args, 0, self.stdout, "")


@pytest.fixture
def sleeps() -> list[float]:
    return []


def run(fake: FakeGh, sleeps: list[float], monkeypatch: pytest.MonkeyPatch) -> str:
    monkeypatch.setattr(gh_cli.subprocess, "run", fake)
    return gh_cli.run_gh("api", "repos/org/project", sleep=sleeps.append)


@pytest.mark.parametrize("stderr", [BAD_GATEWAY, SECONDARY_RATE_LIMIT, CONNECTION_RESET])
def test_transient_failures_are_retried_with_backoff(stderr, sleeps, monkeypatch):
    fake = FakeGh([(1, stderr)] * (ATTEMPTS - 1))
    assert run(fake, sleeps, monkeypatch) == '{"ok": true}'
    assert len(fake.calls) == ATTEMPTS
    assert fake.calls[0] == ("gh", "api", "repos/org/project")
    assert sleeps == BACKOFF_S


def test_first_success_does_not_sleep(sleeps, monkeypatch):
    fake = FakeGh([])
    assert run(fake, sleeps, monkeypatch) == '{"ok": true}'
    assert len(fake.calls) == 1
    assert sleeps == []


def test_retries_are_bounded_and_keep_the_stderr(sleeps, monkeypatch):
    fake = FakeGh([(1, BAD_GATEWAY)] * (ATTEMPTS + 1))
    with pytest.raises(gh_cli.GhRetriesExhaustedError) as caught:
        run(fake, sleeps, monkeypatch)
    assert len(fake.calls) == ATTEMPTS
    assert sleeps == BACKOFF_S
    assert caught.value.attempts == ATTEMPTS
    assert caught.value.stderr == BAD_GATEWAY.strip()
    assert "HTTP 502" in str(caught.value)
    assert "gh api repos/org/project" in str(caught.value)


def test_permanent_failure_raises_at_once_with_the_stderr(sleeps, monkeypatch):
    fake = FakeGh([(1, NOT_FOUND)])
    with pytest.raises(gh_cli.GhCommandError) as caught:
        run(fake, sleeps, monkeypatch)
    assert not isinstance(caught.value, gh_cli.GhRetriesExhaustedError)
    assert len(fake.calls) == 1
    assert sleeps == []
    assert caught.value.returncode == 1
    assert caught.value.stderr == NOT_FOUND.strip()
    assert "Not Found (HTTP 404)" in str(caught.value)


def test_authentication_failure_is_not_retried(sleeps, monkeypatch):
    # gh exits 4 when it holds no usable token; no wait makes one appear.
    fake = FakeGh([(4, "gh: To use GitHub CLI in a GitHub Actions workflow, set GH_TOKEN.\n")])
    with pytest.raises(gh_cli.GhCommandError, match="GH_TOKEN"):
        run(fake, sleeps, monkeypatch)
    assert len(fake.calls) == 1


def test_primary_rate_limit_is_not_retried(sleeps, monkeypatch):
    # The primary limit resets on the hour; the retry budget cannot outlast it.
    fake = FakeGh([(1, "gh: API rate limit exceeded for installation ID 1. (HTTP 403)\n")])
    with pytest.raises(gh_cli.GhCommandError, match="API rate limit exceeded"):
        run(fake, sleeps, monkeypatch)
    assert len(fake.calls) == 1


@pytest.mark.parametrize(
    ("returncode", "stderr", "transient"),
    [
        (1, "gh: Server Error (HTTP 500)", True),
        (1, "error fetching artifacts: HTTP 503: Service Unavailable", True),
        (1, "gh: Too Many Requests (HTTP 429)", True),
        (1, SECONDARY_RATE_LIMIT, True),
        (1, CONNECTION_RESET, True),
        (1, 'Get "https://api.github.com/": net/http: TLS handshake timeout', True),
        (1, 'Get "https://api.github.com/": dial tcp 140.82.112.6:443: i/o timeout', True),
        (1, 'Get "https://api.github.com/": unexpected EOF', True),
        (1, 'Post "https://api.github.com/graphql": EOF', True),
        (1, 'Get "https://api.github.com/": EOF\nexit status 1', True),
        (
            1,
            'Get "https://api.github.com/": dial tcp 140.82.112.6:443: connect: connection refused',
            True,
        ),
        (1, 'Get "https://api.github.com/": http2: client connection lost', True),
        (1, 'Get "https://api.github.com/": stream error: stream ID 3; INTERNAL_ERROR', True),
        (
            1,
            'Get "https://api.github.com/": net/http: request canceled'
            " (Client.Timeout exceeded while awaiting headers)",
            True,
        ),
        (1, 'Get "https://api.github.com/": context deadline exceeded', True),
        (1, "gh: invalid key: EOFMARK", False),
        (1, "gh: API rate limit exceeded for installation ID 1. (HTTP 403)", False),
        (1, "gh: API rate limit exceeded for installation ID 1. (HTTP 429)", False),
        (1, NOT_FOUND, False),
        (1, "gh: Bad credentials (HTTP 401)", False),
        (4, "gh: Server Error (HTTP 502)", False),
        (-9, "", False),
    ],
)
def test_transient_classification(returncode, stderr, transient):
    assert gh_cli.is_transient(returncode, stderr) is transient
