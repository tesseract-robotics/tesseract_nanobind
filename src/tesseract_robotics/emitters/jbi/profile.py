"""`JbiProfile`: Motoman JBI motion-parameter bundle, frozen, built via factory.

`linear_speed_mms` is `MOVL ... V=<mm/s>`; `joint_speed_percent` is
`MOVJ ... VJ=<percent>`. The tool number is not a motion parameter: it follows
each move's `tcp_frame` through the frame binding (`jbi_frames`).
"""

from __future__ import annotations

from dataclasses import dataclass

from ..core.errors import InvalidProfileError
from ..core.precision import require_positive_at_precision

#: INFORM speeds in percent (MOVJ) and mm/s (MOVL).
VJ_DECIMALS = 2
V_DECIMALS = 1
_PERCENT_MAX = 100.0


@dataclass(frozen=True)
class JbiProfile:
    """Motion parameters for JBI emission. Build via `JbiProfile.build`."""

    linear_speed_mms: float = 100.0
    joint_speed_percent: float = 50.0

    @classmethod
    def build(
        cls,
        *,
        linear_speed_mms: float = 100.0,
        joint_speed_percent: float = 50.0,
    ) -> JbiProfile:
        """Validate and construct.

        Raises:
            InvalidProfileError: a speed is non-finite, out of range or rounds to zero.
        """
        return cls(linear_speed_mms=linear_speed_mms, joint_speed_percent=joint_speed_percent)

    def __post_init__(self) -> None:
        require_positive_at_precision("linear_speed_mms", self.linear_speed_mms, V_DECIMALS)
        require_positive_at_precision("joint_speed_percent", self.joint_speed_percent, VJ_DECIMALS)
        if self.joint_speed_percent > _PERCENT_MAX:
            raise InvalidProfileError(
                f"joint_speed_percent must be <= {_PERCENT_MAX}, got {self.joint_speed_percent}"
            )
