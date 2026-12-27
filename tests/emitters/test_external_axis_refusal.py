"""Six-axis backends must not drop separate external axes in an already lowered program."""

from collections.abc import Callable, Sequence
from dataclasses import replace

import numpy as np
import pytest

from tesseract_robotics.emitters.core import (
    Event,
    ExternalAxisError,
    ExternalAxisKind,
    ExternalAxisLayout,
    ExternalAxisSpec,
    ExternalAxisValue,
    lower,
)
from tests.emitters.jbi import test_backend as jbi
from tests.emitters.krl import test_backend as krl
from tests.emitters.ls import test_backend as ls
from tests.emitters.ls.spike import P1, SEED1_DEG
from tests.emitters.programs import JOINT_NAMES, cart_move, composite, joint_instruction
from tests.emitters.urscript import test_backend as ur


@pytest.mark.parametrize(
    "run", [krl._run, ls._run, jbi._run, ur._run], ids=["krl", "ls", "jbi", "ur"]
)
def test_coordinated_joint_move_refused(run: Callable[[Sequence[Event]], str]) -> None:
    track = ExternalAxisSpec.build("track", ExternalAxisKind.LINEAR)
    layout = ExternalAxisLayout.build(JOINT_NAMES, [track])
    move = joint_instruction([0.25, *np.zeros(6)], layout.joint_names[::-1])
    ir = lower(composite(move), external_axes=layout)
    with pytest.raises(ExternalAxisError):
        run(ir.events)


@pytest.mark.parametrize("run", [krl._run, ls._run, ur._run], ids=["krl", "ls", "ur"])
def test_coordinated_cartesian_event_refused(run: Callable[[Sequence[Event]], str]) -> None:
    event = cart_move(P1, seed_deg=SEED1_DEG)
    rotary = ExternalAxisValue(0.35, ExternalAxisKind.ROTARY)
    with pytest.raises(ExternalAxisError):
        run([replace(event, external_axes=(rotary,))])
