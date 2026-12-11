"""The upstream sources this wheel's C++ stack was built from.

0.36.0.0rc1 builds against `nanobind-0.36` integration branches on the jf--- forks: upstream
`master` plus the open upstream pull requests listed here, so a release does not wait on upstream
review. `dependencies.rosinstall` pins the same SHAs; `tests/test_build_identity.py` checks that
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
        sha="30b5024d9647699e357a08f129fb73f77d7526e3",
        base_master_sha="e5c79c0c",
        carried_pull_requests=(1408, 1421, 1430),
    ),
    UpstreamSource(
        repository="tesseract-robotics/tesseract_planning",
        fork="jf---/tesseract_planning",
        sha="67d0bb162723f616812235d6743da1a42ecbfe46",
        base_master_sha="a6483823",
        carried_pull_requests=(789, 792, 794, 830, 844),
    ),
    UpstreamSource(
        repository="tesseract-robotics/trajopt",
        fork="jf---/trajopt",
        sha="569b5a184254a0e63d53337b651e7759a9583884",
        base_master_sha="963baf7d",
        carried_pull_requests=(628, 629, 632, 638),  # #638 is stacked on #632
    ),
)
