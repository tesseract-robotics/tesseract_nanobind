"""A `ProfileDictionary` holding Python profiles is collectable, and exits clean (#530).

The dictionary holds each profile as a `shared_ptr`. One made from a Python object owns a reference
the cyclic GC could not see, so a profile that reaches the dictionary (through an attribute, or
through its class's module globals) closed a cycle that was never collected, and nanobind reported
it as leaked at exit. `tests/trajopt_sqp/test_python_set_cycle_collection.py` checks the SQP types.
"""

from __future__ import annotations

import gc
import subprocess
import sys
import weakref

from tesseract_robotics.command_language import Profile, ProfileDictionary

# seconds: a child imports one module and exits in about a second. A hang must fail the test, not
# the session, and 60 s leaves room for a loaded runner.
CHILD_TIMEOUT_S = 60.0
NS = "ns"

_COMMON = """\
import gc
from tesseract_robotics.command_language import Profile, ProfileDictionary

class Mine(Profile):
    def describe(self):  # its __globals__ reach `profiles`, which closes the cycle
        return "mine"

profiles = ProfileDictionary()
"""


def _run_child(body: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, "-c", _COMMON + body],
        capture_output=True,
        text=True,
        check=False,
        timeout=CHILD_TIMEOUT_S,
    )


class _Mine(Profile):
    owner: ProfileDictionary | None = None
    tag = ""


def test_alive_at_exit_prints_nothing() -> None:
    proc = _run_child('profiles.addProfile("ns", "mine", Mine())\n')
    assert proc.returncode == 0, proc.stderr
    assert proc.stderr == "", proc.stderr


def test_unreachable_cycle_is_collected() -> None:
    profiles = ProfileDictionary()
    profile = _Mine()
    profile.owner = profiles
    profiles.addProfile(NS, "mine", profile)
    alive = weakref.ref(profile)
    del profile, profiles
    gc.collect()
    assert alive() is None, "the dictionary/profile cycle survived gc.collect()"


def test_unreachable_cycle_through_several_names_is_collected() -> None:
    """One `addProfile` call with n names holds one Python reference, not n."""
    profiles = ProfileDictionary()
    profile = _Mine()
    profile.owner = profiles
    profiles.addProfile(NS, ["a", "b", "c"], profile)
    profiles.addProfile(NS, "again", profile)
    alive = weakref.ref(profile)
    del profile, profiles
    gc.collect()
    assert alive() is None, "the dictionary/profile cycle survived gc.collect()"


def test_held_profile_survives_collection() -> None:
    """Under n names: reporting more than the one reference would let the GC clear it."""
    profiles = ProfileDictionary()
    profile = _Mine()
    profile.tag = "kept"
    key = profile.getKey()
    profiles.addProfile(NS, ["a", "b", "c"], profile)
    del profile  # the dictionary holds the only reference
    gc.collect()

    held = profiles.getProfile(key, NS, "a")
    assert isinstance(held, _Mine)
    assert held.tag == "kept"


def test_profile_finalizer_may_use_the_dictionary() -> None:
    """A dropped profile's `__del__` runs outside the dictionary's lock.

    Upstream destroys the dropped profiles with its mutex held. A finalizer that read the
    dictionary, or ran a collection that traversed it, then waited for its own thread.
    """
    proc = _run_child("""\
class Reading(Profile):
    def __del__(self):
        gc.collect()
        seen.append(profiles.hasProfile(key, "ns", "mine"))

seen = []
key = Mine().getKey()
profiles.addProfile("ns", "mine", Reading())
profiles.addProfile("ns", "mine", Reading())  # replaces the first
profiles.removeProfile(key, "ns", "mine")
profiles.addProfile("ns", "mine", Reading())
profiles.removeProfileEntry(key, "ns")
profiles.addProfile("ns", "mine", Reading())
profiles.clear()
assert seen == [True, False, False, False], seen
""")
    assert proc.returncode == 0, proc.stderr
    assert proc.stderr == "", proc.stderr
