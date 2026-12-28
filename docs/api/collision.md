# tesseract_robotics.collision

<!-- snippet: ambient
from pathlib import Path

from tests.docs.doc_assets import enter_scratch_dir, write_stl

enter_scratch_dir()
write_stl(Path("model.stl"))
from tesseract_robotics.collision import ContactRequest, ContactTestType

link_transforms = env.getState().link_transforms
link_transforms_start = link_transforms
link_transforms_end = link_transforms
request = ContactRequest(ContactTestType.ALL)
-->

Collision detection managers and contact queries.

## Contact Managers

### DiscreteContactManager

Use `contactTest` for one configuration or [`contactTest_each`](../user-guide/batched.md#contact-queries)
for a stack of world poses with shape `(M, K, 4, 4)`. For repeated batches,
[`ContactTestEach.run`](../user-guide/batched.md#keeping-the-workers-contacttesteach) reuses
the workers and manager clones. These calls check the supplied configurations.

```python
from tesseract_robotics.collision import ContactResultMap, DiscreteContactManager

# Get from environment
manager = env.getDiscreteContactManager()

# Clone for thread safety
my_manager = manager.clone()

# Set collision objects state
my_manager.setCollisionObjectsTransform(link_transforms)
# or K poses as one (K, 4, 4) float64 array, row k for link_ids[k] (both manager types);
# each row is checked as Isometry3d(matrix) checks it (NotRotationError names the row)
link_ids = list(link_transforms)
poses = np.stack([link_transforms[link_id].matrix for link_id in link_ids])
my_manager.setCollisionObjectsTransform(link_ids, poses)

# Run collision check — fills ContactResultMap
result_map = ContactResultMap()
my_manager.contactTest(result_map, request)
```

### ContinuousContactManager

Casts each moving object between its start and end poses. A rotating link can move
[outside this sweep](../user-guide/collision.md#when-a-cast-misses-a-rotating-link).
For a sequence of joint states use [`checkTrajectory`](../user-guide/collision.md#check-a-trajectory)
with a continuous manager.

```python
from tesseract_robotics.collision import ContactResultMap, ContinuousContactManager

# Get from environment
manager = env.getContinuousContactManager()

# Clone for thread safety
my_manager = manager.clone()

# Moving objects: start and end transforms (dict/dict, name + 2 poses, or names + 2 pose lists).
# Static objects take the single-pose overloads.
my_manager.setCollisionObjectsTransform(
    link_transforms_start,
    link_transforms_end
)

# Run continuous collision check
result_map = ContactResultMap()
my_manager.contactTest(result_map, request)
```

For independent edges, [`contactTest_each(ids, starts, ends, request)`](../user-guide/batched.md#independent-sweeps)
checks each pair of rows and returns full contact arrays with one slice per sweep.

### ContactManagersPluginFactory

Loads contact manager plugins (Bullet, FCL) from a YAML config and creates managers.

```python
from pathlib import Path

from tesseract_robotics import get_tesseract_support_path
from tesseract_robotics.collision import ContactManagersPluginFactory

config = get_tesseract_support_path() / "urdf" / "contact_manager_plugins.yaml"
factory = ContactManagersPluginFactory(config, locator)

plugins = factory.getDiscreteContactManagerPlugins()  # dict[str, PluginInfo]
factory.addDiscreteContactManagerPlugin("MyBullet", plugins["BulletDiscreteBVHManager"])
factory.setDefaultDiscreteContactManagerPlugin("MyBullet")
manager = factory.createDiscreteContactManager("MyBullet")   # by registered name
manager = factory.createDiscreteContactManager("adhoc", plugins["BulletDiscreteBVHManager"])

print(factory.getConfig())                 # the config as a YAML string
factory.saveConfig(Path("cm.yaml"))        # OSError if the file cannot be written
```

The continuous methods mirror the discrete ones. `remove…Plugin` and
`setDefault…Plugin` raise `KeyError` for an unknown name; `create…ContactManager(name)`
returns `None` for one. A manager keeps its factory alive: its code lives in a
plugin library the factory loaded, so dropping the factory first is safe.

## Inspect candidate pairs

Use `getCollisionObjectPairs` to see which link pairs a filter leaves for
testing. Supply disjoint lists of active and static links. This pairs each
active link with the other active links and with each static link. Only a
geometric query such as `contactTest` can tell you whether a pair touches.

```python
from tesseract_robotics.collision import getCollisionObjectPairs, isContactAllowed, isLinkActive
from tesseract_robotics.common import ACMContactAllowedValidator, AllowedCollisionMatrix

allowed = AllowedCollisionMatrix()
allowed.addAllowedCollision("tool", "part", "grasp")
validator = ACMContactAllowedValidator(allowed)
pairs = getCollisionObjectPairs(["tool"], ["part", "table"], validator)
assert [pair.orderedNameView() for pair in pairs] == [("table", "tool")]
assert isContactAllowed("part", "tool", validator)
assert not isContactAllowed(pairs[0], validator)
```

An allowed contact is excluded from checking. A link always allows contact
with itself. An empty activity filter accepts every link, while an empty
list of active candidates supplies no links to pair.

```python
assert isLinkActive(set(), "tool")
assert getCollisionObjectPairs([], ["part", "table"]) == []
```

## Contact Request

Configure what contacts to find.

```python
from tesseract_robotics.collision import (
    ContactRequest, ContactTestType
)

request = ContactRequest()
request.type = ContactTestType.ALL  # find all contacts

# Alternatively
request.type = ContactTestType.FIRST    # stop at first contact
request.type = ContactTestType.CLOSEST  # closest contact per link pair
request.type = ContactTestType.LIMITED  # per-pair behavior described below
```

| ContactTestType | Description |
|-----------------|-------------|
| `FIRST` | Stop at first contact found |
| `CLOSEST` | Return the closest contact per link pair |
| `ALL` | Return all accepted contacts |
| `LIMITED` | Current discrete managers retain at most one contact per link pair, even for larger `contact_limit` values. See [Request options](../user-guide/collision.md#request-options). |

### Validating contacts

`ContactRequest.is_valid` takes a `ContactResultValidator`: each contact the
manager finds is passed to it, and a `False` return drops that contact. Subclass
it and implement `__call__`. `None` (the default) disables validation.

```python
from tesseract_robotics.collision import ContactResultValidator


class IgnoreGripper(ContactResultValidator):
    def __call__(self, result):
        return "gripper" not in result.link_ids


request.is_valid = IgnoreGripper()   # the request keeps the validator alive
manager.contactTest(result_map, request)
```

`contactTest` releases the GIL; the validator takes it again for each call, so a
contact test with a Python validator also runs from a worker thread. An exception
raised in `__call__` propagates out of `contactTest`. The `result` argument is a
copy, so keeping it beyond the call is safe.

## Contact Results

`ContactResult`, `ContactResultMap`, `ContactRequest`, `ContactManagerConfig` and
`CollisionCheckConfig` compare by value (`==`, with the C++ tolerances) and are unhashable.
Two `ContactRequest`s are equal only while they hold the same `is_valid` validator object.

### ContactResult

Single contact between two objects.

```python
from tesseract_robotics.collision import ContactResult, ContactResultVector

# ContactResultMap maps a link pair to its contacts.
# Flatten it to iterate individual contacts.
result_vector = ContactResultVector()
result_map.flattenMoveResults(result_vector)   # or flattenCopyResults()

for contact in result_vector:
    print(f"Contact: {contact.link_ids[0]} <-> {contact.link_ids[1]}")
    print(f"  Distance: {contact.distance}")
    print(f"  Point A: {contact.nearest_points[0]}")
    print(f"  Point B: {contact.nearest_points[1]}")
    print(f"  Normal: {contact.normal}")
```

| Attribute | Type | Description |
|-----------|------|-------------|
| `distance` | `float` | Signed distance (negative = penetration) |
| `link_ids` | `list[LinkId]` (2) | Colliding links (`str(link_id)` is the link name) |
| `type_id` | `list[int]` (2) | Collision object type ids |
| `shape_id` | `list[int]` (2) | Shape index within each link (`-1` if unset) |
| `subshape_id` | `list[int]` (2) | Sub-shape index within each shape (`-1` if unset) |
| `nearest_points` | `list[np.ndarray]` (2) | Nearest points, world frame |
| `nearest_points_local` | `list[np.ndarray]` (2) | Nearest points, each link's frame |
| `transform` | `list[Isometry3d]` (2) | Link transforms at the contact |
| `normal` | `np.ndarray` | Unit contact normal, world frame, from `link_ids[0]` towards `link_ids[1]` |
| `cc_time` | `list[float]` (2) | Continuous collision times (`-1` if not continuous) |
| `cc_type` | `list[ContinuousCollisionType]` (2) | Continuous collision type per link |
| `cc_transform` | `list[Isometry3d]` (2) | Cast object's end transform, per link |

The pair fields hold exactly two items, one per link. Assigning a list of any
other length raises `TypeError`. Every read returns a new list, so
`contact.link_ids[0] = "x"` changes only that copy; assign the whole list instead.

Entry `k` of every pair field describes the same body, `link_ids[k]`, and `normal` points from
`link_ids[0]` towards `link_ids[1]` (moving `link_ids[1]` along it separates the pair). Which body
is slot 0 is the contact manager's choice and not alphabetical. FCL takes the `ContactResultMap` key's
`first()`; on the other backends it is not that either, and it changes with the order the objects
were added, their names and the build. Find a body by `link_ids`, never by slot.

### ContactResultMap

Map from a `LinkIdPair`, in the order the manager reported the two links (`at` also takes a
`(str, str)` tuple in that order), to a `ContactResultVector`. `count()` is the number of contacts,
`size()` / `len()` the number of pairs that have at least one.

```python
from tesseract_robotics.collision import ContactResultMap
from tesseract_robotics.planning import Pose, box, create_obstacle

# A box around the robot's base gives the manager something to report
create_obstacle(robot, "obstacle", box(0.6, 0.6, 0.6), Pose.from_xyz(0.0, 0.0, 0.0))
manager = env.getDiscreteContactManager()
manager.setCollisionObjectsTransform(env.getState().link_transforms)

result_map = ContactResultMap()
manager.contactTest(result_map, request)

print(f"{result_map.size()} contact pairs, {result_map.count()} contacts")
print(result_map.getSummary())

# Read: every value is a copy, never a view into the map
for pair, contacts in result_map:                  # (LinkIdPair, ContactResultVector) pairs
    print(pair.first(), pair.second(), len(contacts))
pair, _ = next(iter(result_map))
contacts = result_map.at((str(pair.first()), str(pair.second())))  # KeyError if absent
as_dict = result_map.getContainer()                # dict[LinkIdPair, ContactResultVector]

# Drop every contact that involves the gripper (the vector is live only during the call)
def drop_gripper(key, contacts):
    if "gripper" in (str(key.first()), str(key.second())):
        contacts.clear()

result_map.filter(drop_gripper)
```

Building a map: `addContactResult(key, result)` appends, `setContactResult(key, result)`
replaces the pair's results; both also take a `ContactResultVector`, and both return
a copy of the last result stored. A key whose names are out of order raises
`UnorderedLinkPairError`, and an empty vector raises `EmptyContactResultsError`
(both subclass `ValueError`; upstream only asserts these).
`clear()` empties every vector but keeps the keys, so iteration still yields them
with empty vectors until `shrinkToFit()` removes them. Iteration walks a snapshot,
so changing the map inside the loop is safe. `addInterpolatedCollisionResults`
merges a sub-segment's results, setting `cc_time` / `cc_type` for the active
links, with an optional `filter` callback.

### ContactResultVector

Flat list of `ContactResult`. Use this for iteration.

```python
from tesseract_robotics.collision import ContactResultVector

all_contacts = ContactResultVector()
result_map.flattenMoveResults(all_contacts)   # or flattenCopyResults to keep map data

for contact in all_contacts:
    print(contact.distance, contact.link_ids)
```

### ContactArrays

`ContactResultMap.to_arrays()` and `ContactResultVector.to_arrays()` read every result into
numpy arrays in one call. Row `r` is result `r` of `flattenCopyResults()` (of the vector's own
order), so `arrays.<field>[r]` is `results[r].<field>` for every `ContactResult` field except
`link_ids`, which becomes `links` (the distinct links, in order of first appearance) and
`link_index`. Every array is a new C-contiguous copy that owns its buffer: it stays valid after
`clear()`, and writing to it does not change the results.

```python
from tesseract_robotics.collision import ContactArrays, ContactResultMap

result_map = ContactResultMap()
manager.contactTest(result_map, request)
arrays: ContactArrays = result_map.to_arrays()

n = len(arrays.distance)
assert arrays.nearest_points.shape == (n, 2, 3)
for r in range(n):
    a, b = (arrays.links[i] for i in arrays.link_index[r])   # link_ids of result r
    print(a, b, arrays.distance[r], arrays.normal[r])         # normal points from a towards b
```

| Attribute | dtype, shape | Description |
|-----------|--------------|-------------|
| `distance` | `float64 (n,)` | Signed distance, m (negative = penetration) |
| `normal` | `float64 (n, 3)` | Unit normal, world frame, from slot 0 towards slot 1 |
| `nearest_points` | `float64 (n, 2, 3)` | `[r, k]`: nearest point of slot `k`, world frame, m |
| `nearest_points_local` | `float64 (n, 2, 3)` | `[r, k]`: the same point in slot `k`'s frame |
| `transform` | `float64 (n, 2, 4, 4)` | `[r, k]`: world pose of slot `k` (a cast's start pose) |
| `type_id`, `shape_id`, `subshape_id` | `int32 (n, 2)` | As on `ContactResult`, per slot (`int` in C++) |
| `single_contact_point` | `bool (n,)` | One contact point given: `nearest_points[r, 0] == nearest_points[r, 1]` |
| `cc_time` | `float64 (n, 2)` | Contact time along slot `k`'s cast, 0 to 1; `-1` if not cast |
| `cc_type` | `uint8 (n, 2)` | `ContinuousCollisionType` value of slot `k` (the enum's own `uint8`) |
| `cc_transform` | `float64 (n, 2, 4, 4)` | `[r, k]`: end pose of slot `k`'s cast |
| `link_index` | `int32 (n, 2)` | `links[link_index[r, k]]` is `link_ids[k]` of result `r` |
| `links` | `tuple[LinkId, ...]` | Distinct links, first appearance row by row, slot 0 before slot 1 |

Column `k` of every two-slot array describes `links[link_index[r, k]]`, as on `ContactResult`.

## Configuration

### CollisionCheckConfig

Configure collision checking behavior.

```python
from tesseract_robotics.collision import CollisionCheckConfig

config = CollisionCheckConfig()
config.contact_request = request
config.longest_valid_segment_length = 0.01  # joint-space step for the two LVS modes
```

### ContactManagerConfig

Configure contact manager settings.

```python
from tesseract_robotics.collision import ContactManagerConfig
from tesseract_robotics.common import CollisionMarginPairOverrideType

config = ContactManagerConfig()
config.default_margin = 0.025
config.pair_margin_data.setCollisionMargin("link_a", "link_b", 0.05)
config.pair_margin_override_type = CollisionMarginPairOverrideType.REPLACE

manager.applyContactManagerConfig(config)  # manager: a discrete or continuous contact manager
```

## Scale mesh vertices

`scaleVertices` returns a new `(N, 3)` float64 array. The input stays
unchanged. With two arguments the center is the arithmetic mean of the
vertices. This differs from the center of mass of a solid. Use three
arguments to keep a particular point fixed, such as a tool mount.

```python
import numpy as np
from tesseract_robotics.collision import scaleVertices

vertices_m = np.array([[1., 2., 3.], [5., 6., 7.]])
scale = np.array([2., 0.5, 3.])
mount_m = vertices_m[0]
about_mean = scaleVertices(vertices_m, scale)
about_mount = scaleVertices(vertices_m, mount_m, scale)
np.testing.assert_array_equal(about_mean, [[-1., 3., -1.], [7., 5., 11.]])
np.testing.assert_array_equal(about_mount, [[1., 2., 3.], [9., 4., 15.]])
```

Use CPU arrays. Vertex strides must be whole float64 elements. Copy a packed
record field with `.copy()` first if its byte stride is not a multiple of eight.
Specify the center and vertices in the same frame and units. Scale factors
are dimensionless. An empty array has no mean, so it requires an explicit
center. An undefined mean or nonfinite coordinates raise
`InvalidVertexScalingError`.

## Convex Mesh Generation

Generate convex hulls for collision. `makeConvexMesh` turns a `Mesh` into a `ConvexMesh`;
`createConvexHull` works on a raw point set (Bullet's convex hull computer).

```python
import numpy as np
from tesseract_robotics.collision import ConvexHullError, createConvexHull, makeConvexMesh

from tesseract_robotics.geometry import createMeshFromPath

mesh = createMeshFromPath("model.stl")[0]  # a geometry.Mesh
convex = makeConvexMesh(mesh)

points = [np.array([x, y, z]) for x in (0.0, 1.0) for y in (0.0, 1.0) for z in (0.0, 1.0)]
n_faces, vertices, faces = createConvexHull(points)
# faces is flat: [count, i0, ..., i{count-1}] per face, indexing into vertices.

# shrink > 0 moves every face inwards by that many metres; shrink_clamp > 0 caps it at
# shrink_clamp * (smallest face distance from the hull centre).
n_faces, vertices, faces = createConvexHull(points, shrink=0.1)
```

A shrink that cannot be applied (larger than the hull, unclamped) raises `ConvexHullError`
(a `RuntimeError`). An empty point set is not an error: it gives 0 faces.

### Convex decomposition (V-HACD)

`ConvexDecompositionVHACD` splits a triangle mesh into convex hulls, for meshes too concave
for a single hull. `ConvexDecomposition` is its abstract base (no constructor).

```python
from tesseract_robotics.collision import ConvexDecompositionVHACD, FillMode, VHACDParameters

params = VHACDParameters()           # header defaults: 64 hulls, 400000 voxels, FLOOD_FILL
params.max_convex_hulls = 16
params.fill_mode = FillMode.SURFACE_ONLY

# vertices: list of 3-vectors; faces: flat int32 array of [3, i0, i1, i2] per triangle
vertices = [np.array(v) for v in ((0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1))]
faces = np.array([3, 0, 2, 1, 3, 0, 1, 3, 3, 0, 3, 2, 3, 1, 2, 3], dtype=np.int32)
hulls = ConvexDecompositionVHACD(params).compute(vertices, faces, verbose=False)  # list[ConvexMesh]
```

`compute` releases the GIL, so it can run in a worker thread. `faces` is checked first:
a face that is not a triangle raises `NonTriangleFaceError`, and a count running past the end
or an index outside `vertices` raises `MalformedFacesError` (both `ValueError`). Upstream reads
`faces` unchecked. `verbose=True` (the default, as upstream) prints the parameters and progress
to stdout.

## Collision Evaluator Types

Used with trajectory optimization.

```python
from tesseract_robotics.collision import CollisionEvaluatorType

CollisionEvaluatorType.DISCRETE           # single config
CollisionEvaluatorType.LVS_DISCRETE       # interpolated discrete
CollisionEvaluatorType.LVS_CONTINUOUS     # one cast per interpolated segment
CollisionEvaluatorType.CONTINUOUS         # one cast per supplied segment
```

## Usage Example

```python
from tesseract_robotics.collision import (
    ContactRequest, ContactTestType, ContactResultMap, ContactResultVector
)

# Setup
manager = env.getDiscreteContactManager().clone()
request = ContactRequest()
request.type = ContactTestType.ALL

# Set state
env.setState({"joint_1": 0.0, "joint_2": 0.0})
state = env.getState()
manager.setCollisionObjectsTransform(state.link_transforms)

# Check collision
results = ContactResultMap()
manager.contactTest(results, request)

# Process results
if not results.empty():
    contacts = ContactResultVector()
    results.flattenMoveResults(contacts)
    for c in contacts:
        if c.distance < 0:
            print(f"Penetration: {c.link_ids} depth={-c.distance:.4f}")
```

## Reference

::: tesseract_robotics.collision
