"""Run the GitHub CLI, retrying transient GitHub failures a bounded number of times.

Kept outside `wheel_cache.NATIVE_INPUTS` on purpose: how API calls are retried does not change
the built native stack, so tuning it must not invalidate every platform's cached install.
"""

import re
import subprocess
import sys
import time
from collections.abc import Callable

# Total gh invocations per call, first try included.
GH_ATTEMPTS = 4
# Seconds before the first retry; each later retry waits twice as long (60 + 120 + 240 = 420 s at
# most). 60 s because GitHub asks clients that hit a secondary rate limit to wait at least a
# minute; 420 s fits well inside the wheel build jobs' 180 min timeout.
GH_RETRY_BASE_DELAY_S = 60.0

# gh exits 1 for any failed request; other codes (4: no usable token, 2: cancelled, negative:
# killed by a signal) are never transient.
_GH_REQUEST_FAILED = 1

# stderr of a request GitHub may answer on the next try: a server error (`gh api` prints
# "(HTTP 502)", `gh run download` "HTTP 502:"), a secondary rate limit or HTTP 429, or a
# dropped or timed-out connection (Go's net/http errors, a bare `: EOF` ending a line among
# them). `_PRIMARY_RATE_LIMIT` overrides a match.
_TRANSIENT_STDERR = re.compile(
    r"HTTP (?:5\d\d|429)\b"
    r"|secondary rate limit"
    r"|connection reset by peer"
    r"|connection refused"
    r"|http2: client connection lost"
    r"|stream error"
    r"|TLS handshake timeout"
    r"|i/o timeout"
    r"|Client\.Timeout exceeded"
    r"|context deadline exceeded"
    r"|unexpected EOF"
    r"|: EOF$",
    re.IGNORECASE | re.MULTILINE,
)

# The primary rate limit, sent as HTTP 403 or 429 ("API rate limit exceeded for ..."), resets on
# the hour, past the retry budget: never transient, whatever status it came with.
_PRIMARY_RATE_LIMIT = re.compile(r"API rate limit exceeded", re.IGNORECASE)


class GhCommandError(RuntimeError):
    """gh failed with an error retrying cannot fix; carries gh's stderr."""

    def __init__(
        self, command: tuple[str, ...], returncode: int, stderr: str, attempts: int
    ) -> None:
        self.command = command
        self.returncode = returncode
        self.stderr = stderr
        self.attempts = attempts
        tries = "1 attempt" if attempts == 1 else f"{attempts} attempts"
        super().__init__(
            f"`{' '.join(command)}` exited {returncode} after {tries}:\n{stderr or '(no stderr)'}"
        )


class GhRetriesExhaustedError(GhCommandError):
    """gh failed transiently on every one of its `GH_ATTEMPTS` attempts."""


def is_transient(returncode: int, stderr: str) -> bool:
    """Whether a failed gh call may succeed if repeated.

    Args:
        returncode: gh's exit code.
        stderr: gh's standard error.

    Returns:
        True for a failed request whose stderr names a server error, a secondary rate limit
        or a dropped connection; False for the primary rate limit.
    """
    return (
        returncode == _GH_REQUEST_FAILED
        and _TRANSIENT_STDERR.search(stderr) is not None
        and _PRIMARY_RATE_LIMIT.search(stderr) is None
    )


def run_gh(*args: str, sleep: Callable[[float], None] | None = None) -> str:
    """Run `gh *args` and return its stripped stdout, retrying transient failures.

    Args:
        *args: gh arguments, e.g. `"api", "repos/org/project"`.
        sleep: Waits the given seconds between attempts; tests inject a recorder. None means
            `time.sleep`, looked up per call.

    Returns:
        gh's standard output, stripped.

    Raises:
        GhRetriesExhaustedError: Every attempt failed transiently.
        GhCommandError: gh failed with a non-transient error.
    """
    command = ("gh", *args)
    for attempt in range(1, GH_ATTEMPTS + 1):
        result = subprocess.run(command, capture_output=True, text=True)
        if result.returncode == 0:
            return result.stdout.strip()
        stderr = result.stderr.strip()
        if not is_transient(result.returncode, stderr):
            raise GhCommandError(command, result.returncode, stderr, attempt)
        if attempt == GH_ATTEMPTS:
            raise GhRetriesExhaustedError(command, result.returncode, stderr, attempt)
        delay = GH_RETRY_BASE_DELAY_S * 2 ** (attempt - 1)
        print(
            f"`{' '.join(command)}` failed transiently (attempt {attempt}/{GH_ATTEMPTS}),"
            f" retrying in {delay:.0f} s:\n{stderr}",
            file=sys.stderr,
        )
        (time.sleep if sleep is None else sleep)(delay)
    raise AssertionError("unreachable: the last attempt returns or raises")
