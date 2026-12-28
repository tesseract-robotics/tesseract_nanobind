"""The upstream sources this wheel's C++ stack was built from.

The wheels build against integration branches on the jf--- forks: upstream `master` plus the open
upstream pull requests listed here and the changes `dependencies.rosinstall` describes that have
none yet, so a release does not wait on upstream review. `dependencies.rosinstall` pins the same SHAs; `tests/test_build_identity.py` checks that
the two agree.
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class UpstreamSource:
    """One upstream repository as built: the integration branch head and what it carries."""

    repository: str
    fork: str
    sha: str
    base_master_sha: str  # upstream master the branch was cut from
    carried_pull_requests: tuple[int, ...]  # open upstream PRs merged into the branch


UPSTREAM_SOURCES: tuple[UpstreamSource, ...] = (
    UpstreamSource(
        repository="tesseract-robotics/tesseract",
        fork="jf---/tesseract",
        sha="1dbf56d87f59989f697b577163cb2cafea75408a",
        base_master_sha="bbc10639",
        carried_pull_requests=(1456, 1457, 1458, 1459, 1467, 1468),
    ),
    UpstreamSource(
        repository="tesseract-robotics/tesseract_planning",
        fork="jf---/tesseract_planning",
        sha="68244175e3727df1e2cade2ee019cd17a8cd5ce1",
        base_master_sha="e3fb9aa4",
        carried_pull_requests=(830, 835, 844, 849, 850, 851, 852, 856, 859, 862, 863),
    ),
    UpstreamSource(
        repository="tesseract-robotics/trajopt",
        fork="jf---/trajopt",
        sha="8967784c92b477267675db4d502bc5b67b665b0a",
        base_master_sha="12f9ce0f",
        carried_pull_requests=(632, 638),  # #638 is stacked on #632
    ),
)
