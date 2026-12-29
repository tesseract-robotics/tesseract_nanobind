"""The upstream sources this wheel's C++ stack was built from.

The selected branches carry upstream changes on top of the original base.
A carried PR may have merged since the base was selected. The native PR ledger
explains what to retain when updating the branches. See dependencies.rosinstall
for the full list of sources, including Coal and its Tesseract plugin.
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class UpstreamSource:
    """One upstream repository as built: the integration branch head and what it carries."""

    repository: str
    fork: str
    sha: str
    base_master_sha: str  # upstream master the branch was cut from
    carried_pull_requests: tuple[int, ...]  # PRs applied on top of the base


UPSTREAM_SOURCES: tuple[UpstreamSource, ...] = (
    UpstreamSource(
        repository="tesseract-robotics/tesseract",
        fork="jf---/tesseract",
        sha="4fe3e3688d8930e7d6ed03a40b9ee2425039b08c",
        base_master_sha="bbc10639",
        carried_pull_requests=(1456, 1457, 1458, 1459, 1467, 1468),
    ),
    UpstreamSource(
        repository="tesseract-robotics/tesseract_planning",
        fork="jf---/tesseract_planning",
        sha="7c945d2a608c26389630183c10f9d0794b8f0523",
        base_master_sha="e3fb9aa4",
        carried_pull_requests=(797, 830, 835, 844, 849, 850, 851, 852, 856, 859, 862, 863),
    ),
    UpstreamSource(
        repository="tesseract-robotics/trajopt",
        fork="jf---/trajopt",
        sha="616566d9c4691e67e28b0de20f1a8c7f1c05aed9",
        base_master_sha="12f9ce0f",
        carried_pull_requests=(632, 638, 654, 655, 663),
    ),
)
