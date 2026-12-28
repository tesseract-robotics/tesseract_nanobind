"""Motion parameters must remain positive at the controller's precision."""

import pytest

from tesseract_robotics.emitters.core.errors import InvalidProfileError
from tesseract_robotics.emitters.jbi.profile import JbiProfile
from tesseract_robotics.emitters.urscript.profile import UrScriptProfile


@pytest.mark.parametrize(
    "profile, field, below, above",
    [
        (JbiProfile, "joint_speed_percent", 0.004, 0.006),
        (JbiProfile, "linear_speed_mms", 0.04, 0.06),
        (UrScriptProfile, "linear_speed_ms", 1e-7, 6e-7),
        (UrScriptProfile, "joint_speed_rads", 4e-7, 6e-7),
        (UrScriptProfile, "linear_accel_mss", 4e-7, 6e-7),
        (UrScriptProfile, "joint_accel_radss", 4e-7, 6e-7),
    ],
)
def test_rejects_positive_parameters_rounding_to_zero(
    profile: type[JbiProfile | UrScriptProfile], field: str, below: float, above: float
) -> None:
    profile.build(**{field: above})
    with pytest.raises(InvalidProfileError, match=field):
        profile.build(**{field: below})
    with pytest.raises(InvalidProfileError, match=field):
        profile(**{field: below})
