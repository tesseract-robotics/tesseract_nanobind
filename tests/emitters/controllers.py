"""Public emitters with the test cell's frames, profile and calibration."""

from functools import partial

from tesseract_robotics import emitters as e
from tests.emitters.jbi import spike as jbi
from tests.emitters.krl import spike as krl
from tests.emitters.ls import spike as ls
from tests.emitters.programs import IRB2400_POSTURE
from tests.emitters.urscript import spike as ur

EMIT: dict[str, partial[e.EmittedProgram]] = {
    "rapid": partial(
        e.emit_rapid,
        profiles={"DEFAULT": e.RapidProfile.build()},
        frames=e.rapid_frames(work_objects={"base_link": "wobj0"}, tools={"tool0": "tool0"}),
        posture=IRB2400_POSTURE,
    ),
    "krl": partial(
        e.emit_krl,
        profiles={"DEFAULT": e.KrlProfile.build()},
        frames=krl.FRAMES,
        program_name="TEST",
    ),
    "ls": partial(
        e.emit_ls,
        profiles={"DEFAULT": e.LsProfile.build()},
        frames=ls.FRAMES,
        config=ls.posture_config,
        program_name="TEST",
    ),
    "jbi": partial(
        e.emit_jbi,
        profiles={"DEFAULT": e.JbiProfile.build()},
        frames=jbi.FRAMES,
        calibration=jbi.CALIBRATION,
        program_name="TEST",
    ),
    "urscript": partial(
        e.emit_urscript,
        profiles={"DEFAULT": e.UrScriptProfile.build()},
        frames=ur.FRAMES,
        program_name="TEST",
    ),
}
