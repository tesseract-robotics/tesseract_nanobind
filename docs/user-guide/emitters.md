# Program emitters

`tesseract_robotics.emitters` turns an authored
`CompositeInstruction` into controller-native robot programs for five
dialects: ABB RAPID, KUKA KRL, Fanuc TP (LS), Yaskawa INFORM (JBI) and
Universal Robots URScript.

Use `MotionProgram.to_composite_instruction()` as in the KRL example below.
All five formats accept `JointWaypoint` moves, waits, timers and digital or
analog outputs. The robot configuration table below lists which
`CartesianWaypoint` moves each format accepts.

The default `plan_freespace` TrajOpt pipeline puts timed `StateWaypoint`
samples in `result.raw_results`. All five emitters raise
`UnsupportedInstructionError` with the one-based move number across nested
programs. No partial program is returned. Exporting the authored targets
does not reproduce the planned path, timing or blending.

Each move's frames resolve through a caller-supplied binding. The emitter
computes required configuration bits from the waypoint's seed joints or
raises a named error. Unit conversion, precision, identifiers and comment
text follow one rule set per dialect, cited from the vendor manuals below.

## Architecture

```mermaid
flowchart LR
    CI[CompositeInstruction] -->|lower| IR[ProgramIR<br/>frame-tagged events]
    IR -->|drive| BE{{ProgramBackend}}
    FB[FrameBinding] -.-> BE
    PS[PostureSolver / config resolver] -.-> BE
    BE --> RB[RapidBackend]
    BE --> KB[KrlBackend]
    BE --> LB[LsBackend]
    BE --> JB[JbiBackend]
    BE --> UB[UrScriptBackend]
    RB & KB & LB & JB & UB --> OUT[EmittedProgram]
```

Solid arrows are the pipeline every emit runs; dotted arrows are caller-supplied
inputs (the frame binding is required, the configuration source is required as
soon as a dialect needs one).

- `core/`: the brand-independent spine. `lower()` is the single walk of the
  composite; it combines each move's `ManipulatorInfo` with its parents'
  (as tesseract does) and emits frozen, typed events. `CartesianMove.target`
  is a `FramedPose` (pose plus the `MoveFrames` it is expressed in); every
  `JointMove` carries its `MoveFrames` too. `EmitIdentity` gives
  content-addressed reproducibility, `ProgramBackend` / `drive()` dispatch the
  events, `core.dsl` is the shared DSL skeleton, `core.precision` the display
  policy, `core.naming` the identifier validator, `core.posture` the arm
  posture solver.
- `rapid/`, `krl/`, `ls/`, `jbi/`, `urscript/`: one backend per dialect. Each
  owns a validated profile (`*Profile.build`), a frame-binding factory
  (`rapid_frames`, `krl_frames`, `ls_frames`, `jbi_frames`, `ur_frames`), pure
  target formatters, a hand-authoring DSL that specializes `core.dsl`, and a
  backend that drives that DSL from the IR.

### The DSL skeleton (`core.dsl`)

- `Writer`: an indented code buffer and a context manager. While its `with`
  block is open it is the active writer of its brand in the current context
  (one `contextvars.ContextVar` per writer class). Every emit opens its own
  writer, so an emit never touches a program the caller is building with the
  DSL, and threads or asyncio tasks never share a buffer.
- `Command`: the base of every statement; it writes itself into the active
  writer on construction, so `MoveL(...)` / `Ptp(...)` read like the target
  language. With no writer open, it raises `NoActiveWriterError`.
- `Block`: a `<opening> ... <closing>` indented `with` scope (RAPID `Module` /
  `Proc` / `While` / `For`, KRL `Def`, URScript `def`).

The RAPID writer also enforces the RAPID module grammar (3HAC050946, RAPID
kernel): `MODULE` only at top level, `PROC` only directly inside it, statements
only inside a routine, `PERS` only at module level, `VAR` / `CONST` at module
level or before a routine's first statement, every declaration with its data
type. A violation raises `ProgramStructureError`. Declarations are objects
carrying their typed name (`Robtarget(...).name`, `Speed(...).name`).

## Frames

A Cartesian waypoint is the pose of `tcp_frame` (composed with `tcp_offset`) in
`working_frame`. Each dialect resolves those names through a binding the caller
builds, and raises `UnboundFrameError` for a name it does not bind:

| dialect | binding | working frame becomes | TCP frame becomes |
|---|---|---|---|
| RAPID | `rapid_frames(work_objects=, tools=)` | `\WObj:=<wobjdata>` per move | `<tooldata>` argument per move |
| KRL | `krl_frames(bases=, tools=)` | `$BASE = BASE_DATA[i]` / `$NULLFRAME` on change | `$TOOL = TOOL_DATA[i]` / `$NULLFRAME` on change |
| LS | `ls_frames(user_frames=, tools=)` | `UFRAME_NUM=` on change, `UF :` in `/POS` | `UTOOL_NUM=` on change, `UT :` in `/POS` |
| JBI | `jbi_frames(tools=)` | (joint pulses only) | `///TOOL` of the position table |
| URScript | `ur_frames(features=, tcps=)` | target transformed into the base frame exactly | `set_tcp(p[...])` on change |

A non-identity `tcp_offset` raises `TcpOffsetError` on dialects that select a
stored tool by handle (it must already be part of that tool); URScript composes
it with the bound TCP pose exactly. A `tcp_offset` naming a link raises at
lowering: the emitter has no environment to resolve it. A `SetToolInstruction`
raises `UnsupportedInstructionError` in every dialect: the tool follows each
move's `tcp_frame`, and a separate tool index would contradict it.

## Robot configuration

A six-axis arm reaches most poses in up to eight configurations. The emitter
takes the configuration from the waypoint's seed joints (never as the target:
the seed is an IK hint) and from an arm-posture source:

- `OpwPostureSolver(OpwParameters)` computes the three geometric posture bits
  (wrist centre in front of axis 1, wrist centre in front of the lower arm,
  axis 5 positive) in closed form from tesseract's OPW kinematics parameters.
  A test checks it against tesseract forward kinematics of the IRB 2400 for
  200 random configurations. A seed exactly on a boundary raises
  `SingularPostureError`.

| dialect | what it needs | source |
|---|---|---|
| RAPID | confdata `[cf1, cf4, cf6, cfx]` on every robtarget | `cf1/cf4/cf6 = floor(q / 90 deg)` of axes 1/4/6; `cfx` from the posture bits by the manual's table (3HAC050917, `confdata`) |
| KRL `LIN` | nothing | KSS 8.3 §9.10: Status and Turn "are ignored for CP motions" |
| KRL `PTP` to a frame | Status and Turn | raises `MissingConfigurationError`: Status bit 2 depends on the A5 tilt relative to the A4 zero position, not on the plan's joint values alone; plan the move as a joint waypoint |
| LS | `CONFIG : 'F/N U/D T/B, t1, t4, t6'` | letters from the caller's `FanucConfigResolver`; turn numbers from the seed by the manual's table (`0: -179 to 179`, `1: 180 to 539`, `-1: -539 to -180`) |
| JBI Cartesian | `///RCONF`, a coordinate frame | not emitted: raises `UnsupportedInstructionError`; JBI programs are joint moves |
| URScript `movel` | nothing | the linear path fixes the configuration continuously |
| URScript FREESPACE Cartesian | IK branch | `get_inverse_kin(p, qnear=<seed>)`: "the solution closest to qnear is returned" |

Without seed joints, or without the posture solver / resolver a dialect needs,
the move raises `MissingConfigurationError`.

!!! note "Joint moves are joint-interpolated"
    A tesseract joint waypoint becomes the dialect's joint move (`MoveAbsJ`,
    `PTP`, `J`, `MOVJ`, `movej`) whatever its `MoveInstructionType`. Use a
    supported `LINEAR` Cartesian waypoint for a straight TCP path.

## Units and precision

The IR is strictly SI; backends convert only through `core.units`. Display
precision is one policy (`core.precision`), derived from a 1 µm resolution at
the TCP, an order of magnitude below industrial-arm repeatability:

| field | unit | decimals | why |
|---|---|---|---|
| positions | mm | 3 | 1 µm |
| positions (URScript) | m | 6 | 1 µm |
| angles, joints | deg | 4 | 5e-5 deg half-step: 2.6 µm at 3 m reach |
| angles, joints (URScript) | rad | 6 | 5e-7 rad half-step: 1.5 µm at 3 m |
| quaternion components (RAPID) | – | 9 | ~1e-9 rad, norm within 2e-9 of 1 |
| encoder pulses (JBI) | pulse | integer | `zero + round(q * pulses_per_rad)` from `JbiPulseCalibration` |

Quaternions are scalar-last `[qx, qy, qz, qw]` at every Python surface (RAPID
`Tooldata` / `Workobject` take `Pose`s in metres); RAPID prints scalar-first.
KUKA ABC is intrinsic ZYX and Fanuc WPR fixed-angle XYZ; both extractions are
exact on both gimbal-lock branches (B or P = ±90 deg).

## Identifiers and text

Names are validated, never mangled (`IdentifierError` names the rule broken):

| dialect | rule | source |
|---|---|---|
| RAPID | letter, then letters/digits/`_`; at most 32; not a reserved word (case-insensitive) | 3HAC050946 §2.3–2.4 |
| KRL | letter or `_`, then letters/digits/`_`; at most 24; not a keyword | KSS 8.3 §11.3.2 |
| LS | upper-case letter, then upper-case letters/digits/`_`; at most 36 (input is upper-cased) | TP program-name field |
| JBI | letter, then letters/digits/`_`; at most 32 | Motoman `//NAME` |
| URScript | letter or `_`, then letters/digits/`_`; not a keyword | URScript grammar |

RAPID defaults to `MODULE main_program` and writes `main_program.mod` regardless
of the composite's description. Pass distinct `module_name=` values when saving
multiple modules in one directory.

The other dialects use the composite's description (or `program` if empty).
Pass `program_name=` if the description is an invalid identifier.

Comments never contain a line break (`UnemittableTextError`); Fanuc remarks
also reject `;`, INFORM comments are at most 32 characters. RAPID `TPWrite`
strings double `"` and `\` and are at most 80 characters once escaped.

Named signals (`SetDigitalInstruction("do_torch", ...)`) are RAPID-only; the
other dialects number their IO and raise `UnsupportedInstructionError` rather
than map a name to a number. Analog outputs: RAPID `SetAO`, KRL `$ANOUT[i]`,
LS `AO[i]`, JBI `AOUT AO#(1..40)` within ±14 V, URScript
`set_standard_analog_out(0..1, level in [0, 1])`.

## Controller order

For a plain six-axis arm, the default order is exactly `joint_1`, `joint_2`,
`joint_3`, `joint_4`, `joint_5`, `joint_6`. For other names or assignments,
pass the names of physical axes 1–6 to any of the five emitters, for example
`joint_order=("waist", "shoulder", "elbow", "roll", "pitch", "yaw")`.
Use that same order for JBI calibration. Supply ratios and zero pulses as
ordered sequences. Mappings, sets and boolean entries raise
`core.InvalidCalibrationError`. Every joint target and every supplied
Cartesian seed must pair one value with each name exactly once. Their column
order can vary, including on the first move.

!!! warning "Migrating positional targets"
    Check the physical axis assignment before replaying an existing program.
    If your cell calls axis 1 `joint_6` and axis 6 `joint_1`, pass
    `joint_order=("joint_6", "joint_2", "joint_3", "joint_4", "joint_5", "joint_1")`.
    Without that mapping, the value named `joint_1` goes to axis 1 even if
    it was stored last. For coordinated RAPID, put the physical arm order
    in `ExternalAxisLayout` instead.

All emitters check arm positions, external positions and seed values before
deriving posture or converting units. `core.NonFiniteAxisValueError` reports
the one-based `move_index`, original `joint_name`, `field` and `value`.
Seed velocity, acceleration and effort may be empty. When supplied, each must
have one finite value per joint. A wrong length or nonfinite seed time raises
`core.InvalidSeedFieldError`. Only seed positions determine posture.
Overflow in degrees, millimetres or JBI pulses raises `core.InvalidDeclarationError`.

## External axes

RAPID also accepts `external_axes=ExternalAxisLayout.build(arm_names, specs)`
in place of `joint_order`. Use an empty sequence of specs for a plain arm.
Up to six specs assign `eax` slots in order. LINEAR values convert from metres
to millimetres and ROTARY values from radians to degrees. Coordinated Cartesian
targets raise because a `CartesianWaypoint` stores no external-axis target.
The other formats accept only the six arm joints.

## Example: KUKA KRL

```python
import numpy as np
from tesseract_robotics.emitters.krl import KrlNullFrame, KrlProfile, emit_krl, krl_frames
from tesseract_robotics.planning import CartesianTarget, JointTarget, MotionProgram, Pose

joint_names = [f"joint_{i}" for i in range(1, 7)]
program = MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link", profile="weld")
program.move_to(JointTarget(np.deg2rad([0, -20, 30, 0, 50, 0]), profile="approach"))
program.linear_to(CartesianTarget(Pose.from_xyz_rpy([0.6, -0.1, 0.8], [np.pi, 0, 0]), profile="weld"))
program.set_joint_names(joint_names)
composite = program.to_composite_instruction(joint_names=joint_names)

profiles = {"approach": KrlProfile.build(), "weld": KrlProfile.build(cp_speed_mms=100.0)}
frames = krl_frames(bases={"base_link": KrlNullFrame.NULLFRAME}, tools={"tool0": 1})
result = emit_krl(composite, profiles, frames=frames, joint_order=joint_names, program_name="WELD_01")
result.write_to("out")  # writes out/WELD_01.src
print(result.text)
```

```krl
DEF WELD_01()
  ; generated by tesseract_robotics.emitters <version>
  ; ir-digest: sha256:...
  ; profiles-digest: sha256:...
  ; DO NOT EDIT - regenerate from the planning pipeline
  $TOOL = TOOL_DATA[1]
  BAS(#VEL_PTP, 100)
  PTP {A1 0.0000,A2 -20.0000,A3 30.0000,A4 0.0000,A5 50.0000,A6 0.0000}
  $BASE = $NULLFRAME
  $VEL.CP = 0.100000
  LIN {X 600.000,Y -100.000,Z 800.000,A 0.0000,B 0.0000,C 180.0000}
END
```

## Example: ABB RAPID

```python
from tesseract_robotics.emitters import OpwParameters, OpwPostureSolver
from tesseract_robotics.emitters.rapid import RapidProfile, emit_rapid, rapid_frames
from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator, JointState
from tesseract_robotics.planning import Robot

# Continue the KRL example. Seed the authored Cartesian target for RAPID confdata.
locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
robot = Robot.from_tesseract_support("abb_irb2400", locator)
weld = composite[1].asMoveInstruction().getWaypoint().asCartesianWaypoint()
weld.setSeed(JointState(joint_names, robot.ik("manipulator", weld.getTransform(), "tool0")))

# OPW parameters of the IRB 2400, as in tesseract_support's abb_irb2400_plugins.yaml.
irb2400 = OpwPostureSolver(OpwParameters.build(
    a1=0.100, a2=-0.135, b=0.0, c1=0.615, c2=0.705, c3=0.755, c4=0.085,
    offsets=[0, 0, -1.57079632679, 0, 0, 0], sign_corrections=[1, 1, 1, 1, 1, 1],
))
result = emit_rapid(
    composite,
    {"approach": RapidProfile.build(), "weld": RapidProfile.build(speed="v100", zone="fine")},
    frames=rapid_frames(work_objects={"base_link": "wobj0"}, tools={"tool0": "tool0"}),
    posture=irb2400,
    module_name="WELD_01",
)
```

```rapid
MODULE WELD_01
    ! generated by tesseract_robotics.emitters <version>
    ! ir-digest: sha256:...
    ! profiles-digest: sha256:...
    ! DO NOT EDIT - regenerate from the planning pipeline
    PROC main()
        MoveAbsJ [[0.0000, -20.0000, 30.0000, 0.0000, 50.0000, 0.0000], [9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]], v200, z10, tool0;
        MoveL [[600.000, -100.000, 800.000],[0.000000000, 1.000000000, 0.000000000, 0.000000000],[-1, 0, 1, 0],[9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]], v100, fine, tool0 \WObj:=wobj0;
    ENDPROC
ENDMODULE
```

`[-1, 0, 1, 0]` is the weld target's confdata, computed from its seed: the
quadrants of axes 1, 4 and 6, and `cfx` from the posture bits.

## Example: Universal Robots URScript

The same program as a URScript `def`. A feature is the working frame's pose in
the robot base and a TCP is its pose in the output flange; here the working
frame is the base and the TCP is the flange, so both are the identity. `movel`
takes the pose as position (m) and rotation vector (rad).

```python
from tesseract_robotics.emitters.urscript import UrScriptProfile, emit_urscript, ur_frames

result = emit_urscript(
    composite,
    {"approach": UrScriptProfile.build(), "weld": UrScriptProfile.build(linear_speed_ms=0.1)},
    frames=ur_frames(features={"base_link": Pose()}, tcps={"tool0": Pose()}),
    program_name="WELD_01",
)
```

```urscript
def WELD_01():
  # generated by tesseract_robotics.emitters <version>
  # ir-digest: sha256:...
  # profiles-digest: sha256:...
  # DO NOT EDIT - regenerate from the planning pipeline
  set_tcp(p[0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000])
  movej([0.000000, -0.349066, 0.523599, 0.000000, 0.872665, 0.000000], a=1.400000, v=1.050000, t=0, r=0)
  movel(p[0.600000, -0.100000, 0.800000, 3.141593, 0.000000, 0.000000], a=1.200000, v=0.100000, t=0, r=0.000000)
end
```

## Example: Fanuc LS

The same program as a TP program: the `/MN` logic and the `/POS` table. The
`CONFIG` letters come from the resolver the caller passes, the turn numbers
from the seed.

```python
from tesseract_robotics.emitters.ls import FanucArmConfig, LsProfile, emit_ls, ls_frames


def fanuc_config(joints):
    # FLIP/UP/FRONT are defined per robot model. This mapping from the OPW posture bits is
    # illustrative: check it against the controller before running a program.
    posture = irb2400.posture(joints)
    return FanucArmConfig(
        flip=not posture.axis5_positive,
        up=posture.wrist_in_front_of_lower_arm,
        front=posture.wrist_in_front_of_axis1,
    )


result = emit_ls(
    composite,
    {"approach": LsProfile.build(), "weld": LsProfile.build(linear_speed_mms=100.0)},
    frames=ls_frames(user_frames={"base_link": 0}, tools={"tool0": 1}),
    config=fanuc_config,
    program_name="WELD_01",
)
```

```ls
/PROG  WELD_01
/ATTR
OWNER		= MNEDITOR;
COMMENT		= "tesseract emitters";
PROG_SIZE	= 0;
CREATE		= DATE 31-12-14  TIME 12:00:00;
MODIFIED	= DATE 31-12-14  TIME 12:00:00;
FILE_NAME	= WELD_01;
VERSION		= 0;
LINE_COUNT	= 8;
MEMORY_SIZE	= 0;
PROTECT		= READ_WRITE;
TCD:  STACK_SIZE	= 0,
      TASK_PRIORITY	= 50,
      TIME_SLICE	= 0,
      BUSY_LAMP_OFF	= 0,
      ABORT_REQUEST	= 0,
      PAUSE_REQUEST	= 0;
DEFAULT_GROUP	= 1,*,*,*,*,*,*;
CONTROL_CODE	= 00000000 00000000;
/MN
   1:! generated by tesseract_robotics.emitters <version> ;
   2:! ir-digest: sha256:... ;
   3:! profiles-digest: sha256:... ;
   4:! DO NOT EDIT - regenerate from the planning pipeline ;
   5:UFRAME_NUM=0 ;
   6:UTOOL_NUM=1 ;
   7:J P[1] 100% FINE ;
   8:L P[2] 100mm/sec FINE ;
/POS
P[1]{
   GP1:
	UF : 0, UT : 1,
	J1 = 0.0000 deg, J2 = -20.0000 deg, J3 = 30.0000 deg,
	J4 = 0.0000 deg, J5 = 50.0000 deg, J6 = 0.0000 deg
};
P[2]{
   GP1:
	UF : 0, UT : 1,		CONFIG : 'N U T, 0, 0, 0',
	X = 600.000 mm, Y = -100.000 mm, Z = 800.000 mm,
	W = 180.0000 deg, P = 0.0000 deg, R = 0.0000 deg
};
/END
```

## Example: Yaskawa INFORM (JBI)

INFORM positions are joint pulses, so the weld target goes in as the joint
solution of its pose, and the calibration that turns radians into pulses is an
argument.

```python
from tesseract_robotics.emitters.jbi import JbiProfile, JbiPulseCalibration, emit_jbi, jbi_frames

joint_program = MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link", profile="weld")
joint_program.move_to(JointTarget(np.deg2rad([0, -20, 30, 0, 50, 0]), profile="approach"))
joint_program.move_to(JointTarget(weld.getSeed().position, profile="weld"))
joint_program.set_joint_names(joint_names)

result = emit_jbi(
    joint_program.to_composite_instruction(joint_names=joint_names),
    {"approach": JbiProfile.build(), "weld": JbiProfile.build(joint_speed_percent=25.0)},
    frames=jbi_frames(tools={"tool0": 1}),
    # Pulses per radian and the pulse count at joint angle 0 are the robot's calibration data;
    # these values are placeholders.
    calibration=JbiPulseCalibration.build(pulses_per_rad=[10000.0] * 6, zero_pulses=[0] * 6),
    program_name="WELD_01",
)
```

```jbi
/JOB
//NAME WELD_01
//POS
///NPOS 2,0,0,0,0,0
///TOOL 1
///POSTYPE PULSE
///PULSE
C00000=0,-3491,5236,0,8727,0
C00001=-1651,-1880,9485,0,8103,29764
//INST
///DATE 2000/01/01 00:00
///COMM tesseract emitters
///ATTR SC,RW
///GROUP1 RB1
NOP
MOVJ C00000 VJ=50.00
MOVJ C00001 VJ=25.00
END
```

## Determinism and identity

The same program and settings give byte-identical output. Every
`EmittedProgram` carries an `EmitIdentity`: the installed distribution version
(an uninstalled package raises `PackageNotFoundError` rather than print a
placeholder) and SHA-256 digests of the canonical IR and of the emit settings
(profiles, frame binding, posture solver or resolver). RAPID, KRL, LS and
URScript embed it as header comments; JBI does not, because its lines exceed
INFORM's 32-character comment limit. There are no timestamps in the body.

## Evidence

| claim | test |
|---|---|
| emitted RAPID is grammatical | `tests/emitters/rapid/rapid_grammar.py` re-parses the full-DSL and zigzag modules |
| robtargets parse back to pose, quaternion and seed confdata | `tests/emitters/rapid/test_zigzag_square.py` |
| OPW posture equals forward-kinematics geometry | `tests/emitters/core/test_posture.py` |
| quadrant boundaries and the cfx table | `tests/emitters/rapid/test_confdata.py` |
| KRL ABC / LS WPR rebuild the input rotation, gimbal branches included | `tests/emitters/{krl,ls}/test_targets.py`, `test_parse_back.py` |
| JBI pulse rows invert to the input angles within half a pulse | `tests/emitters/jbi/test_parse_back.py` |
| URScript poses, `set_tcp`, `qnear` parse back | `tests/emitters/urscript/test_parse_back.py` |
| an emit leaves a caller's open DSL program and other threads untouched | `tests/emitters/core/test_dsl.py` |
| the programs shown on this page are what the emitters write | `tests/docs/test_emitters_page_outputs.py` |

!!! warning "Under verification"
    The LS program-name rule (36 characters) and the KRL keyword list are not
    taken from a manual page that states them in full. The KRL keyword list is
    KRL's statement, declaration and motion vocabulary; a controller may
    reserve more.

## Supported dialects

| brand | entry point | output |
|---|---|---|
| ABB | `emitters.rapid.emit_rapid` | RAPID `.mod` |
| KUKA KRC4 | `emitters.krl.emit_krl` | KRL `.src` |
| Fanuc | `emitters.ls.emit_ls` | TP ASCII `.ls` |
| Yaskawa Motoman | `emitters.jbi.emit_jbi` | INFORM `.jbi` (joint moves) |
| Universal Robots | `emitters.urscript.emit_urscript` | `.script` |
