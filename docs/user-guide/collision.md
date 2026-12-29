# Collision checking

<!-- snippet: ambient
from pathlib import Path

from tesseract_robotics.common import Isometry3d
from tesseract_robotics.geometry import (
    Box, createDiscreteSignedDistanceField, createMeshFromPath, writeSignedDistanceFieldVDB,
)
from tests.docs.doc_assets import enter_scratch_dir, write_stl

enter_scratch_dir()
write_stl(Path("model.stl"))
start_joints = np.zeros(6)
end_joints = np.full(6, 0.2)
shapes = [Box(0.1, 0.1, 0.1)]
shape_poses = [Isometry3d.Identity()]
pose = Isometry3d.Identity()
mesh = createMeshFromPath("model.stl")[0]
verts = np.random.default_rng(0).uniform(-0.2, 0.2, size=(200, 3))
Path("scan.vdb").write_bytes(
    writeSignedDistanceFieldVDB(
        createDiscreteSignedDistanceField(
            lambda p: float(np.linalg.norm(p)) - 0.3,
            np.full(3, -1.0), np.full(3, 1.0), np.array([17, 17, 17], dtype=np.int32),
        )
    )
)
-->

A collision check answers one question about the environment: which pairs of links are closer
than a threshold, and how close are they? Planners ask it thousands of times per plan; you ask
it directly to validate a state or a trajectory, to measure clearance, or to test a new
obstacle. The checks run in **contact managers**, collision worlds that Bullet, FCL and Coal
implement and the environment keeps in sync with its scene.

## Check one state

`Robot.contacts` returns every pair of collision shapes in contact, or closer than the collision
margin, as a tuple of `Contact`. An empty tuple means the state is free.

```python
from tesseract_robotics.planning import Robot, box, create_obstacle
import numpy as np

locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])  # the tesseract-robotics-nanobind-support wheel
robot = Robot.from_tesseract_support("abb_irb2400", locator)
joint_names = [f"joint_{i + 1}" for i in range(6)]
joints = np.array([0.5, -0.5, 0.5, 0.0, 0.5, 0.0])

# An obstacle at the flange gives the check something to find
create_obstacle(robot, "box", box(0.3, 0.3, 0.3), robot.fk("manipulator", joints, "tool0"))

for contact in robot.contacts(joints, joint_names):
    print(f"{contact.link_a} <-> {contact.link_b}: distance = {contact.distance:.4f} m")

robot.contacts()                    # the environment's current state
robot.contacts({"joint_1": 0.2})    # by name; the other joints keep their current value
```

The call never moves the environment. It holds one contact manager between calls and rebuilds it
when the scene or the active manager changes, so an added, moved or removed link, a changed
allowed collision and a changed margin all show up in the next call.

The answer has one form on every backend:

- `link_a < link_b`, and contacts are sorted by link pair, then by shape. A link with several
  collision shapes gives one `Contact` per pair of shapes.
- `distance` is signed, negative when the shapes overlap. `point_a` and `point_b` are the nearest
  points on the two links and `normal` points from `link_a` towards `link_b`, all in the world
  frame. Where no direction exists, at coincident sphere centres for example, `normal` is what the
  backend reports: zero, or an arbitrary unit vector.
- A pair of links that no joint moves is not checked: two overlapping fixtures give no contact.

Bullet and FCL answer one state the same to the last bit, whatever was asked before. Coal's
answers can differ in the last digits, so compare its distances with a tolerance. Where several
directions out of an overlap are equally deep, Coal can also give another of them as `normal` for
the same state.

Bad input raises a named error from `tesseract_robotics.planning.errors` instead of an answer that
reads as collision-free:

| Input | Raises |
|---|---|
| A NaN or infinite joint value, given or already in the environment | `NonFiniteJointValueError` |
| Values that are not real numbers (strings, `None`, `bool`, complex) | `JointValueTypeError` |
| Values and names of different lengths | `JointCountMismatchError` |
| A sequence of values without names | `JointNamesRequiredError` |
| Names next to a mapping | `AmbiguousJointNamesError` |
| Names that are not a sequence of `str` or `JointId` | `JointNamesTypeError` |
| A joint that is not an active joint of the environment | `JointNotFoundError` |
| The same joint twice | `DuplicateJointError` |
| An environment without a scene | `UninitializedEnvironmentError` |
| An SRDF that configures no contact managers | `NoContactManagerError` |

A finite value outside a joint's limits is legal: the check answers for that pose.

!!! warning "Edits from another thread"
    Calls to `contacts` and `contacts_each` on one `Robot` share a lock. Guard environment edits
    and queries with a common lock when using them from different threads.

### Check independent joint states

```python
rows = robot.contacts_each([[0.0], [0.2], [0.0]], joint_names=["joint_1"])
for sample, contacts in enumerate(rows):
    print(sample, len(contacts))
```

Each input row has its own tuple of contacts, including free and repeated configurations. A
zero-row batch returns `()`. The columns follow `joint_names`, in radians for rotary joints and
metres for linear joints. Omitted joints stay at their current positions. Only the supplied
configurations are checked. Use `threads=` to cap workers in the collision stage.

### Check a coupled gripper

`Robot.get_state()` reports a URDF `<mimic>` follower separately from its leader. Changing the
leader alone leaves the follower at its stored position. Supply both measured positions or use
the URDF relation `follow = multiplier * drive + offset` to compute the follower.

On a parallel gripper, the pads start at x = ±50 mm and both slides point along +x.
The right slide `follow` declares `<mimic joint="drive" multiplier="-1" offset="0"/>`.
The pads and a workpiece at x = 10 mm are spheres of radius 10 mm.
Start with `gripper.set_joints({"drive": 0.005, "follow": -0.005})` (metres), then
check a drive position of 25 mm at zero collision margin.

| Query | Right pad centre | Result |
|---|---|---|
| `gripper.contacts({"drive": 0.025})` | 45 mm | `()` (15 mm clear) |
| `gripper.contacts({"drive": 0.025, "follow": -0.025})` | 25 mm | `right_pad` and `workpiece` overlap by 5 mm |

Both queries leave the stored positions unchanged. To close the gripper in the scene, pass
both values to `set_joints`. For `contacts_each`, include both columns in every row.

### With a contact manager

For many joint states, use [`contactTest_each`](batched.md#contact-queries) to check a stack of
world poses and get contacts grouped by configuration. For repeated batches on the same scene,
[`ContactTestEach.run`](batched.md#keeping-the-workers-contacttesteach) reuses the workers and
manager clones. To check motion between states, see [Check a trajectory](#check-a-trajectory).

Drive a manager yourself for its full API: contact test types, validators, results as arrays. Give
it the link poses of the state to check, and run a test. A manager is a clone: it keeps the poses it
was last given and the geometry the environment had when you took it, so take a new one after the
scene changes.
[`tesseract_collision_example.py`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/tesseract_collision_example.py)
is the same pattern as a script.

```python
from tesseract_robotics.collision import (
    ContactRequest,
    ContactResultMap,
    ContactResultVector,
    ContactTestType,
)

# Update state, then sync the manager with the new link transforms
robot.set_joints(joints, joint_names=joint_names)
state = robot.env.getState()

manager = robot.env.getDiscreteContactManager()
manager.setActiveCollisionObjects(robot.env.getActiveLinkIds())
manager.setCollisionObjectsTransform(state.link_transforms)

# contactTest() populates the ContactResultMap passed in (returns None)
contacts = ContactResultMap()
manager.contactTest(contacts, ContactRequest(ContactTestType.ALL))

print(f"Collision-free: {contacts.size() == 0}")

# Flatten to a vector for iteration
results = ContactResultVector()
contacts.flattenMoveResults(results)
for i in range(len(results)):
    r = results[i]
    print(f"{r.link_ids[0]} <-> {r.link_ids[1]}: distance = {r.distance:.4f} m")
```

A discrete or continuous manager with no registered collision objects adds no contacts
to the supplied `ContactResultMap`. Use a fresh map for each query. The [batched
calls](batched.md#contact-queries) preserve the number of input rows even for an empty scene.

### Holding a `ContactResultVector` element

`results[i]` is a reference into the vector, not a copy: `results[i].distance = d` changes
`results`. A reference must not outlive the storage it points at, so while Python holds one,
the calls that can reallocate or free the elements (`append`, `clear`, and
`ContactResultMap.flattenMoveResults(results)`) raise `ContactResultHeldError`, a
`BufferError`, and change nothing. `bytearray` refuses to resize under an exported buffer the
same way.

```python
import copy

from tesseract_robotics.collision import ContactResultHeldError

r = results[0]
try:
    results.clear()               # r is still held
except ContactResultHeldError:
    pass

kept = copy.copy(results[0])      # an independent ContactResult
del r                             # release the reference
results.clear()                   # now allowed; kept is unaffected
```

A loop variable counts as a reference: after `for i in range(len(results)): r = results[i]`,
`del r` before reusing `results`.

### Which body is which: the two slots

A `ContactResult` describes two bodies, and every two-item field (`nearest_points`,
`nearest_points_local`, `transform`, `shape_id`, `subshape_id`, `type_id`, `cc_time`, `cc_type`,
`cc_transform`, `cc_supports`) keeps them in the same slots as `link_ids`: entry `k` belongs to `link_ids[k]`.
`normal` points from `link_ids[0]` towards `link_ids[1]`, the direction that moves `link_ids[1]`
out of contact.

Which body lands in slot 0 is the contact manager's choice, and the bindings do not reorder it.
It is not alphabetical. `FCLDiscreteBVHManager` puts the link with the lower `LinkId`, the map key's
`first()`, in slot 0, whatever was added or checked before; ids compare by a hash of the name, so
the order is fixed but looks arbitrary. In a two-object test, Bullet's default
`BulletDiscreteBVHManager` put the object added last in slot 0 and `BulletDiscreteSimpleManager`
the object added first; renaming the objects or cloning the manager changed neither; Coal's
`CoalDiscreteBVHManager` put the object added first in slot 0 (added last before its links became
active at the add). For a cast
of a moving object against a static one, Bullet's cast managers and `CoalCastBVHManager` put the
moving object in slot 1.
Treat all of this as observed, not promised: find each body by its id, as below.

### Reading every result as arrays

`to_arrays()` on a `ContactResultMap` or `ContactResultVector` returns a `ContactArrays`: one
numpy array per field, row `r` for result `r` of `flattenCopyResults()`, filled in one pass in
C++. For a few dozen contacts it is tens of times faster than reading the fields in a Python
loop, and the arrays are copies: they stay valid after `clear()`.

```python
contacts = ContactResultMap()
manager.contactTest(contacts, ContactRequest(ContactTestType.ALL))
arrays = contacts.to_arrays()

# Witness point on the obstacle and the normal pointing away from it, for every contact with it:
# find the obstacle's slot in each row by id, never assume it
is_box = np.array([link.name() == "box" for link in arrays.links], dtype=bool)
rows, slots = np.nonzero(is_box[arrays.link_index])
points_on_box = arrays.nearest_points[rows, slots]          # (m, 3), world frame, metres
sign = np.where(slots == 0, 1.0, -1.0)[:, None]
away_from_box = sign * arrays.normal[rows]                  # unit vectors
```

## Distance, margin and penetration

`ContactResult.distance` is the signed distance between the two objects' nearest points, in
metres: positive when they are apart, negative when they penetrate. A manager reports a pair
only when that distance is below its **margin**, the contact threshold. With a margin of 0 it
reports touching and penetrating pairs; with a margin of 0.1 it also reports every pair closer
than 10 cm, which is what a planner needs to push the robot away before it touches anything.

<figure markdown>
![Left, a grey square with a dashed rounded outline 100 mm outside it and three circles: red overlapping the square (d = −30 mm), orange inside the outline (d = +35 mm), blue outside it (no contact). Right, reported distance against true distance: a diagonal of filled dots from −60 to 100 mm, open dots beyond 100 mm marked as not reported.](../assets/figures/collision_distance.svg#only-light)
![Left, a grey square with a dashed rounded outline 100 mm outside it and three circles: red overlapping the square (d = −30 mm), orange inside the outline (d = +35 mm), blue outside it (no contact). Right, reported distance against true distance: a diagonal of filled dots from −60 to 100 mm, open dots beyond 100 mm marked as not reported.](../assets/figures/collision_distance-dark.svg#only-dark)
<figcaption markdown="span">`ContactResult.distance` is the signed distance, and the margin only decides what is reported. A 0.1 m sphere is swept past a 0.2 m cube against Bullet's default discrete manager with `setDefaultCollisionMargin(0.1)`: every reported distance equals the analytic signed distance (penetration negative), and beyond the 100 mm margin the test returns no contact at all. Left: three states in the z = 0 section with the nearest points the manager returned; the dashed outline is the margin around the cube. Reproduce: `pixi run docs-figures collision_distance`.</figcaption>
</figure>

The manager's default margin applies to every pair; a pair override takes precedence:

```python
from tesseract_robotics.common import CollisionMarginData

# Default margin for all pairs (applied to the contact manager)
manager.setCollisionMarginData(CollisionMarginData(0.02))  # 2cm

# Or set the default margin directly
manager.setDefaultCollisionMargin(0.02)

# Per-pair override (link-a, link-b, margin)
manager.setCollisionMarginPair("link_6", "obstacle", 0.05)
```

A planner's collision term has its own margin, set in its profile (see
[Collision in planning](#collision-in-planning)); the manager's margin is what a direct check
such as the one above uses.

## Discrete, continuous and LVS checks

A **discrete** check tests one state. A **cast** constructs a sweep from two link poses.
On a rotating arm the link can travel outside that sweep. **An empty cast can therefore
miss a collision between its endpoints.**

A cast can also report contact when the joint path is clear. The chord of a revolute swing
can pass through a fixture on the inside of the arc. Report the contact as cast evidence
and use independent geometry along the joint path to establish an intersection.

| Evaluator | What the manager checks | What can escape the check |
| --- | --- | --- |
| `DISCRETE` | supplied states | motion between states |
| `LVS_DISCRETE` | supplied and interpolated states | motion between samples |
| `CONTINUOUS` | one cast per trajectory segment | motion outside the endpoint sweep |
| `LVS_CONTINUOUS` | one cast per interpolated segment | motion outside each shorter sweep |

Both LVS modes subdivide in **joint space**. `longest_valid_segment_length` limits the
norm of a joint increment. For revolute joints this is in radians. A group with prismatic
and revolute axes combines metres and radians, so the value gives no direct bound on tool
travel. The cube below translates in a straight line. The [sphere on a rotating arm](#when-a-cast-misses-a-rotating-link)
follows an arc.

<figure markdown>
![Four top-view panels of a cube path crossing a thin grey wall. DISCRETE: three green squares, none on the wall. LVS_DISCRETE 25 cm: five green squares that jump over the wall. LVS_DISCRETE 2.5 cm: a dense row of squares, the ones on the wall red. LVS_CONTINUOUS 25 cm: four swept hulls, the one crossing the wall red.](../assets/figures/continuous_collision.svg#only-light)
![Four top-view panels of a cube path crossing a thin grey wall. DISCRETE: three green squares, none on the wall. LVS_DISCRETE 25 cm: five green squares that jump over the wall. LVS_DISCRETE 2.5 cm: a dense row of squares, the ones on the wall red. LVS_CONTINUOUS 25 cm: four swept hulls, the one crossing the wall red.](../assets/figures/continuous_collision-dark.svg#only-dark)
<figcaption markdown="span">Discrete checks see only the states they are given. A 0.1 m cube on an x-y gantry crosses a 3 cm wall in one trajectory step; `checkTrajectory` runs on the same three states with each evaluator. DISCRETE checks the waypoints and misses the wall; LVS_DISCRETE with a 25 cm segment length interpolates 5 states and still misses it; at 2.5 cm, 5 of its 38 states hit. LVS_CONTINUOUS casts the cube between the same 25 cm sub-states and catches the wall in the sweep that crosses it. Green: checked and clear; red: in contact. Reproduce: `pixi run docs-figures continuous_collision`.</figcaption>
</figure>

The task composer's contact check task and TrajOpt's collision terms both take a
`CollisionCheckConfig` with this type and segment length:

```python
from tesseract_robotics.trajopt_ifopt import TrajOptCollisionConfig
from tesseract_robotics.collision import CollisionEvaluatorType

# TrajOptCollisionConfig(margin, coeff)
config = TrajOptCollisionConfig(0.025, 20.0)  # 2.5cm margin, coeff=20
config.collision_margin_buffer = 0.005  # Additional buffer beyond margin
config.collision_check_config.type = CollisionEvaluatorType.LVS_DISCRETE
config.collision_check_config.longest_valid_segment_length = 0.05  # joint-space norm
```

### When a cast misses a rotating link

Swing a sphere of radius 20 mm about the z axis from −0.045 to +0.045 rad. At zero
angle its centre is at `(L, 0, 0)` on a lever of length `L`. Put a second 20 mm sphere
at `(L + 0.040 + g, 0, 0)` in metres. Both endpoints are clear in every row below.
At zero angle the signed gap is `g`. The endpoint hull
follows the centre chord, which lies `L × (1 − cos(0.045))` inside the arc at its midpoint.
Adding this distance to `g` gives the hull gap. Negative values mean overlap.

| Lever (m) | Arc gap (mm) | Hull gap (mm) | Cast at 0.1 rad | Casts at 0.005 rad |
| ---: | ---: | ---: | --- | --- |
| 0.25 | −0.500 | −0.247 | contact | contact |
| 1 | −0.500 | +0.512 | none | contact |
| 2 | −0.500 | +1.525 | none | contact |
| 1 | −1.500 | −0.488 | contact | contact |
| 1 | +0.500 | +1.512 | none | none |

These are `checkTrajectory` observations with `LVS_CONTINUOUS` and zero margin on
macOS arm64. Both Bullet cast managers and Coal agreed. At 0.1 rad the entire swing fits
in one cast. At 0.005 rad the midpoint is the boundary between casts 9 and 10. All four discrete
managers, including FCL, found the midpoint overlaps. FCL has no cast manager.
The [regression test](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/tests/tesseract_environment/test_revolute_arc.py)
checks this geometry independently of a planner.

**When is clearance established?** For this sphere and a fixed obstacle, the maximum
distance from the centre arc to its chord over a turn of `Δθ` up to π radians is
`L × (1 − cos(Δθ / 2))`. A lower bound on chord clearance must exceed that deviation
to prove positive clearance by this test. An empty zero-margin cast alone gives no such
bound. For articulated motion, bound the relative motion of both bodies under the actual
interpolation, including numerical uncertainty. Without that bound an empty result is
**inconclusive** about continuous clearance, even when a finer check also finds nothing.

## Contact managers

The environment builds its managers from the contact manager plugins its SRDF names. The
example robots use the configuration below; `getDiscreteContactManager()` and
`getContinuousContactManager()` return a copy of the default one, synchronised with the
environment's current state.

| Kind | Plugin | Default |
| --- | --- | --- |
| discrete | `BulletDiscreteBVHManager` | yes |
| discrete | `BulletDiscreteSimpleManager` | |
| discrete | `FCLDiscreteBVHManager` | |
| discrete | `CoalDiscreteBVHManager` | |
| continuous | `BulletCastBVHManager` | yes |
| continuous | `BulletCastSimpleManager` | |
| continuous | `CoalCastBVHManager` | |

[Contact managers](../examples/collision.md#contact-managers) builds them from the plugin
factory and switches between them.

A plugin whose factory cannot be found creates nothing: `createDiscreteContactManager` and
`createContinuousContactManager` return `None`. A factory that is found but whose create throws,
for example on a plugin config its schema rejects, raises `ContactManagerCreationError` (a
`RuntimeError`); the message names the manager, the factory class and the original error.

**Active links.** A manager checks a pair only if at least one of its links is active. An empty
active list, which is what a fresh manager has, makes every link active; once
`setActiveCollisionObjects` names links, the others are static, and two static links are never
checked against each other. Every manager keeps this contract (Coal since its `ff666966` pin;
before, a link added to a fresh Coal manager stayed static). `tests/tesseract_collision/test_active_default.py`
checks it on each one.

### Choosing a backend

Activate a manager by name, and every planner, contact check task and `checkTrajectory` caller
that takes its manager from the environment runs on it. The discrete and the continuous manager
switch independently:

```python
assert env.setActiveDiscreteContactManager("CoalDiscreteBVHManager")
assert env.setActiveContinuousContactManager("CoalCastBVHManager")
assert env.getDiscreteContactManager().getName() == "CoalDiscreteBVHManager"

# A name the plugin config lacks returns False and leaves the active manager as it was.
assert not env.setActiveDiscreteContactManager("NoSuchContactManager")
assert env.getDiscreteContactManager().getName() == "CoalDiscreteBVHManager"

# Back to the defaults.
assert env.setActiveDiscreteContactManager("BulletDiscreteBVHManager")
assert env.setActiveContinuousContactManager("BulletCastBVHManager")
```

- **Which manager a check reads:** the `DISCRETE` and `LVS_DISCRETE` evaluators read the active
  discrete manager, `CONTINUOUS` and `LVS_CONTINUOUS` the active continuous one. FCL has no
  continuous manager, so with `FCLDiscreteBVHManager` active the continuous evaluators still run
  on the active continuous manager, Bullet's unless you switch it.
- **What keeps the choice:** `clone()` does. A replay of the command history does not, unless the
  switch was a [`SetActive*ContactManagerCommand`](../api/environment.md).
- **Your own robot:** the managers an environment can activate are the ones its plugin config
  names. The shipped robots' config names all seven; a robot with its own config lists the
  backends it wants, and `default:` picks the one that starts active:

```yaml
contact_manager_plugins:
  search_libraries:
    - tesseract_collision_bullet_factories
    - tesseract_collision_coal_coal_factories
  discrete_plugins:
    default: CoalDiscreteBVHManager
    plugins:
      BulletDiscreteBVHManager:
        class: BulletDiscreteBVHManagerFactory
      CoalDiscreteBVHManager:
        class: CoalDiscreteBVHManagerFactory
  continuous_plugins:
    default: CoalCastBVHManager
    plugins:
      BulletCastBVHManager:
        class: BulletCastBVHManagerFactory
      CoalCastBVHManager:
        class: CoalCastBVHManagerFactory
```

On primitives and convex shapes the backends report the same pairs, and the same distances to
within the errors below. They differ in:

| | Bullet | FCL | Coal |
| --- | --- | --- | --- |
| Continuous manager | yes | no | yes |
| Geometry beyond primitives and convex shapes | see [Collision geometry](#collision-geometry) | see there | see there |
| Object in slot 0 ([the two slots](#which-body-is-which-the-two-slots)) | BVH: added last; Simple: added first | the lower `LinkId` | added first |
| [Narrowphase counters](#counting-narrowphase-tests) | counts | does not count | counts |
| Worst distance error, a cylinder above a box | 1.7e-9 m | 1.5e-10 m | 1.4e-11 m |
| Worst distance error, the same above an octree of boxes | 4.4e-7 m, always too far | 4.6e-12 m | 1.3e-11 m |
| A 0.1 m gap between two boxes | exact | exact | about 5e-11 m short, and about 4e-11 m apart between two queries of one manager (warm start) |
| Contact time and local point of a cast | support vertices of the swept hull | no cast | support vertices with a shape-specific time estimate |
| Two links that both move within one cast | each link's own swept hull, tested without time | no cast | one link swept relative to the other |

The distance errors are the worst of 240 poses, 0.05 to 0.4 m apart;
`tests/tesseract_collision/test_distance_accuracy.py` bounds them for each backend.

What follows from the last three rows, all measured on macOS arm64:

- **A pair exactly at the margin.** Do not rely on it: at a 0.1 m gap and a 0.1 m margin Bullet
  and FCL report nothing, and Coal reported the pair.
- **Contact time and point of a cast.** Two backends can agree on the gap and
  disagree on the instant of contact. The choice of support point matters on
  a nearly parallel face. For a rotating link, inspect both local supports in
  `cc_supports` when interpreting a TrajOpt gradient. The nearest point alone
  can give the wrong sign for the change in clearance.
- **Two moving links in one cast.** Either backend can report a contact on a motion that is
  clear at every sampled state; neither hides a real one in these cases. Bullet does when two
  links pass through the same space at different moments: an IRB2400 lowering a stick past its
  own wrist with 9 cm to spare is reported as the stick inside the wrist, so a Descartes edge
  check of type `CONTINUOUS` finds no plan on Bullet and a valid one on Coal. Coal does when one
  link turns far relative to the other: on a wrist flip with the stick 3.5 cm clear, Coal
  reports a contact and Bullet none. `LVS_CONTINUOUS` splits the motion into short casts and
  plans on all three.

A plan depends on the backend through these differences.
[One plan per backend](../examples/collision.md#one-plan-per-backend) plans the same TrajOpt
problem on each. With `DISCRETE` planning, FCL's path differs from Bullet's by at most
1.2e-3 rad and Coal's by 5.3e-8 rad. The subsequent `LVS_DISCRETE` and `LVS_CONTINUOUS`
checks at 0.01 rad reported no contacts.

On speed, measured on one Apple M1 Max with small scenes: Coal's managers answer the same
queries 1.3 to 3.1 times faster than Bullet's BVH managers, and a TrajOpt plan takes 0.37
(`DISCRETE`) to 0.61 (`CONTINUOUS`) of Bullet's time. FCL is 2.5 to 6.5 times slower than
Bullet except on two overlapping triangle meshes.
[Collision backend benchmarks](../developer/collision-backend-benchmarks.md) has the tables,
how far they repeat on a loaded machine, what they do not show, and the command that reruns
them.

### Request options

```python
from tesseract_robotics.collision import (
    ContactRequest,
    ContactResultMap,
    ContactTestType,
)

# Get discrete manager
manager = robot.env.getDiscreteContactManager()

# Configure request
request = ContactRequest(ContactTestType.ALL)  # or .FIRST, .CLOSEST, .LIMITED
request.calculate_distance = True
request.calculate_penetration = True

# Sync manager with current state
manager.setActiveCollisionObjects(robot.env.getActiveLinkIds())
manager.setCollisionObjectsTransform(robot.env.getState().link_transforms)
manager.setDefaultCollisionMargin(0.05)  # 5cm margin

# contactTest populates `contacts` in-place
contacts = ContactResultMap()
manager.contactTest(contacts, request)

# Iterate pairs via flattened vector (simplest idiom)
from tesseract_robotics.collision import ContactResultVector
results = ContactResultVector()
contacts.flattenMoveResults(results)
for i in range(len(results)):
    r = results[i]
    print(f"{r.link_ids[0]} <-> {r.link_ids[1]}: {r.distance:.4f}m")
```

`ContactTestType.FIRST` stops at the first accepted contact. Which pair appears first can
depend on the manager's history. `CLOSEST` keeps the closest contact per link pair and
`ALL` keeps every accepted contact.

On the current Bullet, FCL and Coal discrete managers, `LIMITED` keeps at most one contact
per link pair, even with `contact_limit=2`. Several pairs can each contribute a row to the
same configuration. This also applies to [batched queries](batched.md#contact-queries).

### Continuous checks

Cast each active link between two poses with the three-argument or two-mapping
`setCollisionObjectsTransform`. The manager only sees the supplied poses. It cannot
reconstruct the [joint arc](#when-a-cast-misses-a-rotating-link) from them.

```python
from tesseract_robotics.collision import (
    ContactRequest,
    ContactResultMap,
    ContactTestType,
)

# Resolve link transforms at the two endpoints
joint_names = robot.get_joint_names("manipulator")
start_transforms = robot.env.getState(joint_names, start_joints).link_transforms
end_transforms = robot.env.getState(joint_names, end_joints).link_transforms

# Get continuous manager
manager = robot.env.getContinuousContactManager()
manager.setActiveCollisionObjects(robot.env.getActiveLinkIds())

# Set start and end poses per link
for link_name, pose_start in start_transforms.items():
    pose_end = end_transforms[link_name]
    manager.setCollisionObjectsTransform(link_name, pose_start, pose_end)

# Check the endpoint cast
contacts = ContactResultMap()
manager.contactTest(contacts, ContactRequest(ContactTestType.ALL))
```

Each continuous `ContactResult` locates a contact on the cast. `cc_time[i]` is in `[0, 1]` for a cast link `i` and `-1` for a static one. `cc_type[i]` is a `ContinuousCollisionType`: `CCType_Time0`, `CCType_Time1`, `CCType_Between`, or `CCType_None` for a link that was not cast.

For a rotating link, a different corner can touch the supporting plane at
each end of a cast. Use `contact.cc_supports[i]` to inspect both. The entry
is `None` if the backend supplied no pair. Otherwise it is a snapshot that
survives `contact.clear()`.

```python
for contact in contacts.flattenCopyResults():
    for link, pair in zip(contact.link_ids, contact.cc_supports, strict=True):
        if pair is not None:
            print(link, pair.start_time, pair.start_local)
            print(link, pair.end_time, pair.end_local)
```

The two points are in metres in the link frame at the corresponding pose.
The times are fractions of the enclosing segment. For example, the middle
of three equal casts spans `1/3` to `2/3`. The two points can have different
lever arms even if there is only one reported contact.

For several candidate motions, [`ContinuousContactManager.contactTest_each`](batched.md#independent-sweeps)
checks just the supplied start and end pairs. Use `link_index` to identify the moving body in
each returned row. The batch orders the two slots by link name.

### Counting narrowphase tests

`narrowphaseStats()` returns the calling thread's totals of the tests its contact queries ran, as
a read-only `NarrowphaseStats`. `leaf_tests` counts narrowphase calls on one mesh triangle
against one convex shape, `primitive_tests` calls on two shapes neither of which is a triangle,
and `box_tests` bounding-volume tests. The Bullet and Coal managers count; FCL does not.
`box_tests` counts different tests in each engine, so compare it only within one engine.

```python
from tesseract_robotics.collision import narrowphaseStats, resetNarrowphaseStats

resetNarrowphaseStats()
manager.contactTest(contacts, request)
stats = narrowphaseStats()
print(stats.leaf_tests, stats.primitive_tests, stats.box_tests)
```

The totals are thread-local and never reset on their own. A query counts on the thread that runs
it, and `resetNarrowphaseStats()` zeroes only the calling thread's totals.

## Check a trajectory

`checkTrajectory` (from `environment`) applies the configured evaluator to a joint trajectory.
By default the first detected contact stops the check. Set `config.exit_condition` to
`CollisionCheckExitType.ALL` to continue through the remaining segments. Python returns the
C++ `contacts` out-parameter as the second element of the tuple, a list of `ContactResultMap`s.
Report the manager, evaluator and resolution with a negative result.

```python
import numpy as np

from tesseract_robotics.collision import CollisionCheckConfig, CollisionEvaluatorType
from tesseract_robotics.environment import checkTrajectory

traj = np.linspace(start_joints, end_joints, 10)  # (steps, joints), one row per step

config = CollisionCheckConfig()
config.type = CollisionEvaluatorType.LVS_CONTINUOUS
config.longest_valid_segment_length = 0.01  # rad for this all-revolute group

cast = env.getContinuousContactManager()
# By joint group...
results, contacts = checkTrajectory(cast, env.getJointGroup("manipulator"), traj, config)
# ...or by state solver + joint names (same order as the trajectory columns)
names = env.getGroupJointIds("manipulator")
results, contacts = checkTrajectory(cast, env.getStateSolver(), names, traj, config)

print(f"{cast.getName()} {config.type.name} at most {config.longest_valid_segment_length:g} rad")
if results:  # ContactTrajectoryResults is truthy when any step collided
    print(results.condensedSummary())
    worst = results.worstStep()  # ContactTrajectoryStepResults: .step, .substeps, .state0/.state1
else:
    print("No contacts reported on these casts. Continuous clearance remains inconclusive.")
```

Every overload accepts either a `DiscreteContactManager` or a `ContinuousContactManager`. The GIL is released while the trajectory is checked.

To check one state or one segment instead of a whole trajectory, use `checkTrajectoryState` or
`checkTrajectorySegment`; both return a `ContactResultMap`. See
[Single-state collision checks](../api/environment.md#single-state-collision-checks).

### Find contacts between waypoints

Both ends of this swing are clear. A stop sits at the flange's halfway pose.
Use `Robot.contacts_along` with these points or with `result.trajectory` from a plan.

```python
import numpy as np

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.planning import Robot, TrajectoryPoint, create_obstacle, sphere
from tesseract_robotics.planning.collision import Metres
from tesseract_robotics.planning.path_contacts import Radians

locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
robot = Robot.from_tesseract_support("abb_irb2400", locator)
names = robot.get_joint_names("manipulator")
middle = robot.fk("manipulator", np.zeros(6), "tool0")
create_obstacle(robot, "stop", sphere(0.03), middle)
path = [TrajectoryPoint(names, np.array([q, 0, 0, 0, 0, 0])) for q in (-0.25, 0.25)]
assert all(not robot.contacts(p.as_dict()) for p in path)

report = robot.contacts_along(
    path, max_revolute_step=Radians(0.01), max_prismatic_step=Metres(0.005),
    margin=Metres(0.0),
)
print(report.manager, report.evaluator.name, report.subdivisions)
if report.contacts:
    hit = min(report.contacts, key=lambda h: h.contact.distance)
    c = hit.contact
    print(hit.segment, hit.begin, hit.end, c.link_a, c.link_b, c.distance)
else:
    print("No contact reported. Clearance remains unproven.")
```

Name every active joint once per point, in any order. Fewer than two points raise
`TrajectoryTooShortError`. Only linear interpolation of the supplied joint positions
and continuous casts are supported. Angles stay unwrapped. The margin replaces all
scene margins for this call.

Each entry in `subdivisions` counts equal casts covering one original segment.
Each joint travels at most its step limit per cast. Segment 0 joins points 0 and 1, and
`begin` and `end` are fractions of that segment. The signed distance and world-frame
witnesses use metres. Each link's `cast_a` or `cast_b` is local to the cast
(`None` for an uncast link). These parameters can differ and give no physical
time of impact. [A rotating link can leave the sweep](#when-a-cast-misses-a-rotating-link).

## Allowed collision matrix

Skip collision checks for adjacent or always-safe pairs. The ACM lives on the scene graph and is owned by the environment:

```python
# Fetch the ACM (mutable via scene graph commands on the environment)
acm = robot.env.getAllowedCollisionMatrix()

# Query whether a pair is allowed
if acm.isCollisionAllowed(("link_1", "link_2")):
    print("link_1 and link_2 are whitelisted")
```

To add entries, issue a scene graph command through the environment (see `car_seat_example.py` for the canonical pattern):

```python
from tesseract_robotics.common import AllowedCollisionMatrix
from tesseract_robotics.environment import (
    ModifyAllowedCollisionsCommand, ModifyAllowedCollisionsType,
)

additions = AllowedCollisionMatrix()
additions.addAllowedCollision("gripper", "workpiece", "Attached")
robot.env.applyCommand(
    ModifyAllowedCollisionsCommand(additions, ModifyAllowedCollisionsType.ADD)
)
```

Adjacent links already defined in the SRDF are added automatically when the environment is loaded.

## Batch updates

Adding, removing, enabling or moving many objects one call at a time pays a broadphase update
per call. The batch calls apply one update per batch where the backend supports it, and behave
as the single calls in order:

```python
from tesseract_robotics.collision import CollisionObjectSpec

specs = [CollisionObjectSpec(name, 0, shapes, shape_poses) for name in ("a", "b", "c")]
assert manager.addCollisionObjects(specs)  # a repeated id: the last entry decides

manager.setCollisionObjectsEnabled(["b"], False)     # or a dict: {"b": False, "c": True}
manager.setCollisionObjectsTransform(["a", "c"], {name: pose for name in "abc"})  # ids, then a map
pose = manager.getCollisionObjectsTransform("a")
manager.removeCollisionObjects(["a", "c"])
```

An id the manager does not hold is reported, never silently dropped: `removeCollisionObjects`
and `setCollisionObjectsEnabled` return `False` (the ids that are present are still applied),
and `getCollisionObjectsTransform` or a transform map that lacks an id raises `IndexError`.

To set `K` objects at one configuration, pass a `(K, 4, 4)` float64 array directly.
`Environment.link_transforms_batch` returns `(M, K, 4, 4)` for `M` configurations. Pass one
slice `T[m]` to the setter or the whole stack to [`contactTest_each`](batched.md#contact-queries).

```python
import numpy as np

poses = np.tile(np.eye(4), (3, 1, 1))  # (K, 4, 4): row k is the world pose of ids[k], metres
poses[:, 0, 3] = [0.0, 0.5, 3.0]
manager.setCollisionObjectsTransform(["a", "b", "c"], poses)
```

It sets what the `(ids, list[Isometry3d])` overload sets, at about the cost of the native call.
Every row is checked as `Isometry3d(matrix)` checks it before any object moves: a row that is not
a rigid transform raises `NotRotationError` naming its index, and `len(ids) != K` raises
`TransformCountMismatchError` (a `ValueError`). As with the list overload, an id the manager does
not hold is skipped without an error. A stack that is not C-contiguous float64 is converted first;
another shape matches no overload (`TypeError`). The GIL is released while the transforms are set.

## Implicit signed-distance shapes

`collideImplicitSDF` finds the contacts between two shapes given as signed-distance callbacks:
a multi-start search inside each shape's bounding box. `makeImplicitSDFShape` builds one from a
box, sphere, cylinder, cone, capsule or `SignedDistanceField` at a world pose; other geometry
gives a shape whose `isValid()` is `False`. A shape's `distance` and `gradient` may also be
Python callables:

```python
import numpy as np
from tesseract_robotics.collision import (
    ImplicitSDFCollisionConfig, ImplicitSDFShape, collideImplicitSDF, makeImplicitSDFShape,
)
from tesseract_robotics.geometry import Sphere

ball = ImplicitSDFShape()
ball.distance = lambda p: float(np.linalg.norm(p) - 0.5)   # negative inside
ball.gradient = lambda p: p / np.linalg.norm(p)
ball.aabb = (np.full(3, -0.5), np.full(3, 0.5))             # (min, max), world frame

config = ImplicitSDFCollisionConfig()
config.contact_margin = 0.5
other = makeImplicitSDFShape(Sphere(0.3), pose)            # pose: Isometry3d
contacts = collideImplicitSDF(ball, other, config)          # list[ImplicitSDFContact]
```

`collideImplicitSDF` releases the GIL; a Python callback takes it back for each evaluation, so
Python shapes are correct but slow.

## Collision in planning

For a full sweep, use `CollisionCheckProgramType.ALL`. In a continuous check,
`ALL_EXCEPT_START` removes the first **interval**. With two poses and one cast,
that leaves no coverage. If no checks remain, `contactCheckProgram` raises
`NoCollisionCheckError`, a subclass of `RuntimeError`. The low-level
`checkTrajectory` keeps the native range semantics, so an empty contact list
alone cannot establish coverage. `START_ONLY` and
`END_ONLY` request individual states.

TrajOpt can exclude a fixed state from an optimization row because the solver
cannot move it. Check fixed endpoints explicitly when validating a returned path.
When two features of the same pair are in range, the closest eligible feature
must still reach the row. A zero default coefficient disables every pair without
a positive override.

Planners check collisions themselves; you configure them through profiles, not through the
contact manager. TrajOpt's collision term is a `TrajOptCollisionConfig` (margin, coefficient,
evaluator type) in its composite profile; OMPL validates sampled states and motions with the
collision check config of its profile; `TrajOptPipeline`, `FreespacePipeline` and the Descartes
pipelines finish with a discrete contact check task over the result. The stock profiles are built in
[`planning/profiles/trajopt.py`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/planning/profiles/trajopt.py);
[Costs vs constraints](planning.md#costs-vs-constraints-soft-vs-hard) shows when to make
collision a cost and when a constraint.

## Collision geometry

Every geometry type except a bare `PolygonMesh` works on every discrete contact manager: the
primitives (`Sphere`, `Box`, `Cylinder`, `Capsule`, `Cone`), `Plane`, `Mesh`, `ConvexMesh`,
`CompoundMesh`, `SignedDistanceField` and `Octree` of every sub-shape type. A manager that cannot
handle a geometry raises; none accepts one and then never reports a contact with it. Check the
table before you give a cast manager a `SignedDistanceField` (Bullet's refuse one), or a `Plane`
or concave mesh on a link it sweeps.

A cast manager's cell reads *swept / static*: the geometry on the link that moves, then on a
link that stays put while another one sweeps past it.

| Geometry | `BulletDiscreteBVHManager` | `BulletDiscreteSimpleManager` | `FCLDiscreteBVHManager` | `CoalDiscreteBVHManager` | `BulletCastBVHManager` | `BulletCastSimpleManager` | `CoalCastBVHManager` |
|---|---|---|---|---|---|---|---|
| Sphere | yes | yes | yes | yes | yes / yes | yes / yes | yes / yes |
| Box | yes | yes | yes | yes | yes / yes | yes / yes | yes / yes |
| Cylinder | yes | yes | yes | yes | yes / yes | yes / yes | yes / yes |
| Capsule | yes | yes | yes | yes | yes / yes | yes / yes | yes / yes |
| Cone | yes | yes | yes | yes | yes / yes | yes / yes | yes / yes |
| Plane | yes | yes | yes | yes | sweep raises / yes | sweep raises / yes | sweep raises / yes |
| Mesh | yes | yes | yes | yes | yes / yes | yes / yes | sweep raises / yes |
| ConvexMesh | yes | yes | yes | yes | yes / yes | yes / yes | yes / yes |
| PolygonMesh | add raises | add raises | add raises | add raises | add raises / add raises | add raises / add raises | add raises / add raises |
| CompoundMesh of ConvexMesh | yes | yes | yes | yes | yes / yes | yes / yes | yes / yes |
| CompoundMesh of Mesh | yes | yes | yes | yes | yes / yes | yes / yes | sweep raises / yes |
| SignedDistanceField | yes | yes | yes | yes | add raises / add raises | add raises / add raises | sweep raises / yes |
| Octree, BOX | yes | yes | yes | yes | yes / yes | yes / yes | yes / yes |
| Octree, SPHERE_INSIDE | yes | yes | yes | yes | yes / yes | yes / yes | yes / yes |
| Octree, SPHERE_OUTSIDE | yes | yes | yes | yes | yes / yes | yes / yes | yes / yes |

| Cell | What the manager does |
|---|---|
| yes | Reports the contact: the penetration depth when the shapes overlap, the separation when it is inside the margin, nothing beyond it. |
| add raises | `addCollisionObject` raises `RuntimeError`: Bullet's cast managers take convex shapes only, and every manager refuses geometry it has no shape for, naming the link. |
| sweep raises | `setCollisionObjectsTransformCast` on the link raises `RuntimeError` naming it: Bullet cannot sweep a plane, and Coal sweeps convex shapes, compounds of convex shapes and octrees only. On Coal such a link can still be active: it collides at its one pose until a sweep is set. |

A *PolygonMesh* here is the base class built directly; `Mesh` and `ConvexMesh` are the types to
use. A `Plane(a, b, c, d)` is the infinite two-sided sheet a·x + b·y + c·z = d on every manager: a
shape on either side is separated by its gap, and a shape crossing it penetrates by the smaller of
the two depths that would clear it. A plane against another plane or a signed distance field has
no contact to report: `contactTest` raises `RuntimeError` naming both links (Bullet always, FCL
at a margin above zero for two planes and always for a field).
Coal refuses two field cases the table does not show: a field with a non-uniform scale
(`addCollisionObject` raises `ValueError`), and a field paired with a plane, mesh or octree
(`contactTest` raises `RuntimeError`). The table comes from
`tests/tesseract_collision/test_geometry_types_backends.py`, which checks every cell against an
analytic distance and keeps this table equal to its own.

A triangle mesh is a surface, so the depth of a mesh contact is that of one triangle pair, not of
the enclosed volume: two overlapping meshes of a 0.25 m sphere, 0.2 m apart, report −0.028 m on
Bullet, −0.112 m on FCL and −0.135 m on Coal (macOS arm64). A shape entirely inside a mesh touches
no triangle and is not in contact.

A `Mesh` keeps its triangles; a `ConvexMesh` is a convex hull, which
fills a concave part's hollows, so a concave part needs several hulls ([convex decomposition](../examples/collision.md#convex-decomposition)).

!!! tip "Convex hulls"
    For complex meshes, use `makeConvexMesh` to build a convex hull:

    ```python
    from tesseract_robotics.collision import makeConvexMesh

    convex = makeConvexMesh(mesh)
    ```

    To load a convex mesh directly from a file, use the planning helper:

    ```python
    from tesseract_robotics.planning import convex_mesh_from_file

    convex = convex_mesh_from_file("model.stl")  # your own mesh file
    ```

## Point clouds as obstacles

Sensor-derived obstacles — depth-camera scans, LiDAR, fused mapping output —
go through a `geometry.Octree`. Each occupied voxel becomes a
sub-shape the discrete contact manager checks against the robot, so
planners and collision queries treat the cloud like any other
geometry.

**1. Build the octree and attach it as a link.** 

Load your points into a `PointCloud`, pass it through `createOctree`, and wrap
the result in `geometry.Octree`. Then hand the geometry to
`create_obstacle()`.

```python
import numpy as np
from tesseract_robotics.planning import Pose, create_obstacle
from tesseract_robotics.geometry import (
    Octree, OctreeSubType, PointCloud, createOctree,
)

# verts: (N, 3) float64 ndarray — pulled from your loader of choice
pc = PointCloud()
for x, y, z in verts:
    pc.addPoint(float(x), float(y), float(z))

# resolution = leaf edge length in metres; smaller = finer = more sub-shapes
octree = Octree(createOctree(pc, resolution=0.02, prune=True, binary=True),
                OctreeSubType.BOX, pruned=True, binary_octree=True)

create_obstacle(
    robot,
    name="scan",
    geometry=octree,
    transform=Pose.from_xyz(1.3, 0.3, 0.0),
)
```

`OctreeSubType` picks the per-leaf primitive — `BOX` is the cheap default,
`SPHERE_INSIDE`/`SPHERE_OUTSIDE` use inscribed/circumscribed spheres if you
need rounder swept volumes.

**2. Margins.** The discrete contact manager applies a margin to every pair
(see [Contact Margins](#distance-margin-and-penetration)). For an octree obstacle the
defaults work fine — set a single value on the manager:

```python
manager = robot.env.getDiscreteContactManager()
manager.setActiveCollisionObjects(robot.env.getActiveLinkIds())
manager.setCollisionMarginData(CollisionMarginData(0.02))  # 2 cm safety buffer
```

TrajOpt-based planners route around the cloud out of the box —
`create_trajopt_default_profiles()` enables both the collision cost
(`coeff=50`) and the collision constraint (`coeff=10`) against every
geometry in the env, including the octree. No octree-specific tuning
needed.

!!! tip "Choosing a resolution"
    The leaf size is the dominant cost knob — halving it roughly 8×s the
    sub-shape count. A 1–2 cm leaf is a typical starting point for
    depth-camera scans of a tabletop workspace; coarsen aggressively for
    full-room scans. At sub-centimetre resolutions TrajOpt can saturate
    its iteration budget; coarsen until the planner converges.

For a full collision-aware vs. collision-disabled comparison with a viewer
walkthrough, see the
[Point cloud → Octree](../examples/basic.md#point-cloud-octree-example) example.

## Signed distance fields as obstacles

A `geometry.SignedDistanceField` stores the distance to a surface —
negative inside, positive outside — sampled on a regular grid, rather than
storing the surface itself. Two reasons to reach for one over a mesh or an
octree:

- **Concave shapes work.** A `ConvexMesh` cannot represent a pocket or a bore,
  and the full `Mesh` path that can is the slowest option. An SDF handles
  concavity natively.
- **It is already your native format.** Fused mapping output (nvblox, VDB
  ESDFs, TSDF integration) *is* a distance field. Feeding it in directly avoids
  meshing it first and then throwing the distance information away.

!!! warning "Requires a config without Bullet's cast managers"
    An SDF is concave, so Bullet's cast managers reject it — and an
    `Environment` populates *every* manager its contact-manager plugin config
    declares. Against the stock config, which declares them, merely adding an
    SDF link fails with `RuntimeError: I can only collision check convex shapes
    and compound shapes made of convex shapes`.

    The fix is configuration, not code: point the SRDF at a
    `contact_manager_plugins.yaml` with no `continuous_plugins` block, or with
    `CoalCastBVHManager` as the only one (step 2 below). Without a cast manager
    there is no continuous checking; with Coal's, a static field is checked
    against swept convex shapes, and a field on a moving link is refused.

The snippets below are loaded directly from
[`sdf_collision_example.py`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/sdf_collision_example.py),
so they are the code that actually runs — see [Runnable example](#runnable-example)
at the end of the section.

**1. Build the field.**

Write the distance function and sample it onto a grid with
`createDiscreteSignedDistanceField`. Pass `batched=True` to receive all `(N, 3)`
sample points in one call and return `N` distances — one Python call instead of
`dimensions.prod()`, and the natural shape for a numpy or GPU evaluator. The
obstacle here is a ball with a cylindrical bore — concave, so no convex hull
applies:

```python title="sdf_collision_example.py"
--8<-- "src/tesseract_robotics/examples/sdf_collision_example.py:build_field"
```

`dimensions` is the sample count per axis, so the voxel size is
`(domain_max - domain_min) / (dimensions - 1)`. The sampling happens once,
during this call: the returned geometry holds no reference back to your
callable, so nothing takes the GIL during collision checking.

A field baked offline loads the same way — `readSignedDistanceFieldVDB`
(OpenVDB) and `readSignedDistanceFieldNVDB` (NanoVDB) take the raw file bytes:

```python
from pathlib import Path
from tesseract_robotics.geometry import readSignedDistanceFieldVDB

field = readSignedDistanceFieldVDB(Path("scan.vdb").read_bytes())
```

**2. Configure the environment without Bullet's cast managers.**

Write a `contact_manager_plugins.yaml` that omits the `continuous_plugins`
block. `hasContinuousContactManagerPlugins()` is then false, the `Environment`
never builds a cast manager, and concave geometry stops being rejected:

```yaml title="contact_manager_plugins.yaml"
--8<-- "src/tesseract_robotics/examples/sdf_collision_example.py:contact_manager_yaml"
```

To keep continuous checking, declare `CoalCastBVHManager` as the only cast
manager instead. It checks the static field against swept convex links, and
refuses a field on a link that moves:

```yaml title="contact_manager_plugins.yaml"
contact_manager_plugins:
  search_libraries:
    - tesseract_collision_bullet_factories
    - tesseract_collision_fcl_factories
    - tesseract_collision_coal_coal_factories
  discrete_plugins:
    default: BulletDiscreteBVHManager
    plugins:
      BulletDiscreteBVHManager:
        class: BulletDiscreteBVHManagerFactory
      FCLDiscreteBVHManager:
        class: FCLDiscreteBVHManagerFactory
      CoalDiscreteBVHManager:
        class: CoalDiscreteBVHManagerFactory
  continuous_plugins:
    default: CoalCastBVHManager
    plugins:
      CoalCastBVHManager:
        class: CoalCastBVHManagerFactory
```

Point the SRDF at it, exactly as the stock scenes do:

```xml
<contact_managers_plugin_config filename="package://my_cell/config/contact_manager_plugins.yaml"/>
```

**3. Attach the field.**

Load the robot with that SRDF and add the field. `create_obstacle()` works here
too, but it always attaches a `Visual` as well — and a field has no surface, so
the viewer logs an "unsupported visual geometry" warning for it. Splitting the
components keeps the field collision-only, which is what it actually is:

```python title="sdf_collision_example.py"
--8<-- "src/tesseract_robotics/examples/sdf_collision_example.py:attach"
```

**4. Check contacts.**

From here nothing is SDF-specific — same manager, same margin, same
`contactTest`:

```python title="sdf_collision_example.py"
--8<-- "src/tesseract_robotics/examples/sdf_collision_example.py:sweep"
```

SDFs honour the margin band like any other geometry: contacts are reported at
positive distance up to the margin, which is what TrajOpt's collision cost needs
to push links apart *before* they touch. Sweeping a 0.05 m probe along `+x`
against the field above gives `+0.09`, `+0.05`, `+0.02`, `0.0000`, then negative
once it penetrates, and no contact at all once the gap exceeds the 0.1 m margin —
matching the analytic surface-to-surface gap to four decimals.
`BulletDiscreteSimpleManager` and `FCLDiscreteBVHManager` report the same values.

!!! warning "Deep penetration depth is approximate"
    Reported distance is exact in the margin band and at shallow penetration —
    the values above match the analytic gap to four decimals — but deep inside
    the solid it is bounded by the probe sampling. Against a plain sphere field
    of radius 0.25, a 0.05 probe centred at the origin reports `-0.13` where the
    true depth is `-0.30`. That is fine for planning, which only needs the
    gradient near the surface, but do not read deep penetration values as exact.

!!! tip "Choosing a resolution"
    Same trade as an octree leaf size, and the same 8× scaling: `dimensions` of
    65 per axis is 275k samples, 129 is 2.1M. Between samples the field is
    trilinearly interpolated, so resolution bounds the geometric error — size it
    against the smallest feature you need represented (the bore above needs
    several samples across its 0.16 m diameter), not against your margin.

!!! note "Not the Gazebo SDF"
    Unrelated to the "SDF" Simulation Description Format. This geometry also
    replaces the old `SDFMesh`, which despite the name was a mesh, not a field.

### Runnable example

The snippets above come from
[`sdf_collision_example.py`](https://github.com/tesseract-robotics/tesseract_nanobind/blob/main/src/tesseract_robotics/examples/sdf_collision_example.py),
which runs the whole thing end to end — the concave field, the VDB round trip,
the discrete-only environment, the swept distance profile, the rejection you get
without the YAML, and a `TesseractViewer` animation (a field has no surface, so
it draws the zero level set as a voxel shell):

```bash
tesseract_sdf_collision_example
# or
pixi run python -m tesseract_robotics.examples.sdf_collision_example
```

## What goes wrong

| Symptom | Cause | Fix |
| --- | --- | --- |
| No contact, though the robot visibly touches the obstacle | the manager still holds the poses it was created with, or the link is not active | `setCollisionObjectsTransform(state.link_transforms)` after every state change; `setActiveCollisionObjects(env.getActiveLinkIds())` |
| Contacts between neighbouring links in every state | the SRDF's allowed collision matrix lacks the pair | add the pair to the SRDF or with `ModifyAllowedCollisionsCommand` |
| A contact with `distance > 0` | the margin is above zero: the pair is near, not touching | treat `distance < 0` as collision, or set the margin to 0 |
| A trajectory check misses an obstacle | samples can straddle it and a rotating link can leave the endpoint cast | inspect intermediate states and refine the joint-space step. For a clearance claim, [bound the motion between checks](#when-a-cast-misses-a-rotating-link) |
| An obstacle added to the environment is never reported | the manager was fetched before the obstacle was added | fetch the manager again after changing the environment |

To see what a manager reports in one state:

```python
from tesseract_robotics.collision import (
    ContactRequest,
    ContactResultMap,
    ContactResultVector,
    ContactTestType,
)

def debug_collision(robot, joints, joint_names):
    """Print detailed collision info."""
    robot.set_joints(joints, joint_names=joint_names)
    state = robot.env.getState()

    manager = robot.env.getDiscreteContactManager()
    manager.setActiveCollisionObjects(robot.env.getActiveLinkIds())
    manager.setCollisionObjectsTransform(state.link_transforms)

    contacts = ContactResultMap()
    manager.contactTest(contacts, ContactRequest(ContactTestType.ALL))

    if contacts.size() == 0:
        print("No collisions detected")
        return

    results = ContactResultVector()
    contacts.flattenMoveResults(results)
    print(f"Found {len(results)} contact(s):")
    for i in range(len(results)):
        r = results[i]
        print(f"\n  Contact {i + 1}:")
        print(f"    Links: {r.link_ids[0]} <-> {r.link_ids[1]}")
        print(f"    Distance: {r.distance:.4f} m")
        print(f"    Normal: {r.normal}")
        if r.distance < 0:
            print(f"    PENETRATION: {-r.distance:.4f} m")
```

## Next steps

- [Motion planning](planning.md): collision as a cost or a constraint.
- [Low-level SQP](low-level-sqp.md): collision constraints in a replanning loop.
- [Collision examples](../examples/collision.md): contact managers, trajectory checks, convex decomposition.
