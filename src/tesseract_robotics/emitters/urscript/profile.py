"""`UrScriptProfile` — URScript motion-parameter bundle, frozen, built via factory.

`linear_speed_ms` / `linear_accel_mss` → the `v` / `a` of `movel`;
`joint_speed_rads` / `joint_accel_radss` → the `v` / `a` of `movej`;
`blend_radius_m` → the `r` blend radius of `movel` (0 ⇒ exact stop).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..core.errors import InvalidProfileError
from ..core.precision import require_positive_at_precision

#: Decimal places for URScript motion parameters.
PARAM_DECIMALS = 6

#: UR e-Series defaults (conservative, safe for a cold cell).
_DEFAULT_LINEAR_SPEED_MS = 0.25
_DEFAULT_LINEAR_ACCEL_MSS = 1.2
_DEFAULT_JOINT_SPEED_RADS = 1.05
_DEFAULT_JOINT_ACCEL_RADSS = 1.4
_DEFAULT_BLEND_RADIUS_M = 0.0


@dataclass(frozen=True)
class UrScriptProfile:
    """Motion parameters for URScript emission. Build via `UrScriptProfile.build`."""

    linear_speed_ms: float = _DEFAULT_LINEAR_SPEED_MS
    linear_accel_mss: float = _DEFAULT_LINEAR_ACCEL_MSS
    joint_speed_rads: float = _DEFAULT_JOINT_SPEED_RADS
    joint_accel_radss: float = _DEFAULT_JOINT_ACCEL_RADSS
    blend_radius_m: float = _DEFAULT_BLEND_RADIUS_M

    @classmethod
    def build(
        cls,
        *,
        linear_speed_ms: float = _DEFAULT_LINEAR_SPEED_MS,
        linear_accel_mss: float = _DEFAULT_LINEAR_ACCEL_MSS,
        joint_speed_rads: float = _DEFAULT_JOINT_SPEED_RADS,
        joint_accel_radss: float = _DEFAULT_JOINT_ACCEL_RADSS,
        blend_radius_m: float = _DEFAULT_BLEND_RADIUS_M,
    ) -> UrScriptProfile:
        """Validate and construct.

        Speeds and accelerations must remain positive at controller precision.
        The blend radius must be finite and non-negative (0 means exact stop).

        Raises:
            InvalidProfileError: a value is out of range.
        """
        return cls(
            linear_speed_ms=linear_speed_ms,
            linear_accel_mss=linear_accel_mss,
            joint_speed_rads=joint_speed_rads,
            joint_accel_radss=joint_accel_radss,
            blend_radius_m=blend_radius_m,
        )

    def __post_init__(self) -> None:
        positive = {
            "linear_speed_ms": self.linear_speed_ms,
            "linear_accel_mss": self.linear_accel_mss,
            "joint_speed_rads": self.joint_speed_rads,
            "joint_accel_radss": self.joint_accel_radss,
        }
        for label, value in positive.items():
            require_positive_at_precision(label, value, PARAM_DECIMALS)
        if not (math.isfinite(self.blend_radius_m) and self.blend_radius_m >= 0.0):
            raise InvalidProfileError(
                f"blend_radius_m must be finite and >= 0; got {self.blend_radius_m}"
            )
