"""Coal's contact managers through the (K, 4, 4) transform-stack overload and
`to_arrays()`.

Coal's managers reach Python as `DiscreteContactManager` / `ContinuousContactManager`: no Coal
class is bound, so both bindings dispatch to Coal's overrides through the base class. This file
runs the public tests of both features (test_batch_collision_objects.py,
test_contact_result_arrays.py) on `CoalDiscreteBVHManager` and `CoalCastBVHManager`, from a
plugin factory whose YAML names Coal's factory library only (the binding's `CoalFactoriesAnchor`
supplies its path). The public test functions are called through their modules, so pytest does not
collect them a second time here.
"""

import gc

import numpy as np
import pytest

from tesseract_robotics.collision import ContactManagersPluginFactory, ContactTestType
from tesseract_robotics.common import GeneralResourceLocator, Isometry3d

from . import test_batch_collision_objects as batch
from . import test_contact_result_arrays as arrays_tests

COAL_DISCRETE = "CoalDiscreteBVHManager"
COAL_CAST = "CoalCastBVHManager"
COAL_YAML = f"""\
contact_manager_plugins:
  search_libraries:
    - tesseract_collision_coal_coal_factories
  discrete_plugins:
    default: {COAL_DISCRETE}
    plugins:
      {COAL_DISCRETE}:
        class: CoalDiscreteBVHManagerFactory
  continuous_plugins:
    default: {COAL_CAST}
    plugins:
      {COAL_CAST}:
        class: CoalCastBVHManagerFactory
"""

COAL_MANAGERS = {
    "CoalDiscreteBVH": lambda f: f.createDiscreteContactManager(COAL_DISCRETE),
    "CoalCastBVH": lambda f: f.createContinuousContactManager(COAL_CAST),
}


@pytest.fixture
def factory():
    plugin_factory = ContactManagersPluginFactory(COAL_YAML, GeneralResourceLocator())
    yield plugin_factory
    del plugin_factory
    gc.collect()


@pytest.fixture(params=list(COAL_MANAGERS), ids=list(COAL_MANAGERS))
def make_manager(request, factory):
    """Fresh Coal managers of one kind; the plugin factory outlives them."""
    managers = []

    def make():
        manager = COAL_MANAGERS[request.param](factory)
        assert manager is not None, f"{request.param}: the Coal factory did not load"
        managers.append(manager)
        return manager

    yield make
    managers.clear()
    gc.collect()


# --------------------------------------------------------------------------- #
# setCollisionObjectsTransform(ids, (K, 4, 4))
# --------------------------------------------------------------------------- #
def test_stack_transform_equals_list_overload(make_manager):
    """Bit-identical poses and the same contact pairs as the (ids, list[Isometry3d]) overload.

    The public test also compares the two managers' distances bit for bit. Coal's distances depend
    on query history: the plugin warm-starts GJK/EPA per pair from a cache (coal_utils.cpp), and
    the same scene repeatedly queried reports distances that differ by ~4e-11 m, list overload
    only. The overload's contract is the poses the manager holds, so those are compared exactly.
    """
    stack = batch._rigid_stack()
    from_stack = make_manager()
    assert from_stack.addCollisionObjects(batch._specs())
    from_list = make_manager()
    assert from_list.addCollisionObjects(batch._specs())

    assert from_stack.setCollisionObjectsTransform(list(batch.NAMES), stack) is None
    from_list.setCollisionObjectsTransform(list(batch.NAMES), [Isometry3d(m) for m in stack])

    np.testing.assert_array_equal(batch._poses(from_stack), batch._poses(from_list))
    np.testing.assert_allclose(batch._poses(from_stack), stack, atol=1e-12)
    stack_pairs = [(a, b) for a, b, _ in batch._contacts_in_place(from_stack)]
    assert stack_pairs, "the boxes at x = 0 and 0.5 must touch"
    assert stack_pairs == [(a, b) for a, b, _ in batch._contacts_in_place(from_list)]


def test_stack_transform_takes_link_ids(make_manager):
    batch.test_stack_transform_takes_link_ids(make_manager)


def test_ndarray_dispatches_to_stack_overload_and_list_to_list_overload(make_manager):
    batch.test_ndarray_dispatches_to_stack_overload_and_list_to_list_overload(make_manager)


def test_stack_count_mismatch_is_a_value_error_naming_both_counts(make_manager):
    batch.test_stack_count_mismatch_is_a_value_error_naming_both_counts(make_manager)


@pytest.mark.parametrize("shape", [(3, 3, 3), (3, 4, 3), (3, 16), (4, 4)])
def test_stack_wrong_shape_matches_no_overload(make_manager, shape):
    batch.test_stack_wrong_shape_matches_no_overload(make_manager, shape)


@pytest.mark.parametrize("layout", ["fortran_slices", "strided", "float32"])
def test_stack_other_layouts_are_converted(make_manager, layout):
    batch.test_stack_other_layouts_are_converted(make_manager, layout)


@pytest.mark.parametrize(
    ("defect", "match"),
    [
        ("bottom_row", "bottom row"),
        ("not_orthonormal", "not orthonormal"),
        ("non_finite", "not finite"),
    ],
)
@pytest.mark.parametrize("row", [0, 2])
def test_stack_non_rigid_row_raises_naming_it_and_moves_nothing(make_manager, defect, match, row):
    batch.test_stack_non_rigid_row_raises_naming_it_and_moves_nothing(
        make_manager, defect, match, row
    )


def test_stack_unknown_id_behaves_like_list_overload(make_manager):
    batch.test_stack_unknown_id_behaves_like_list_overload(make_manager)


def test_stack_empty(make_manager):
    batch.test_stack_empty(make_manager)


# --------------------------------------------------------------------------- #
# to_arrays()
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize(
    "test_type", [ContactTestType.CLOSEST, ContactTestType.ALL], ids=["CLOSEST", "ALL"]
)
def test_discrete_map_arrays_equal_field_loop(factory, test_type):
    arrays_tests.test_discrete_map_arrays_equal_field_loop(factory, COAL_DISCRETE, test_type)


def test_cast_map_arrays_equal_field_loop(factory):
    arrays_tests.test_cast_map_arrays_equal_field_loop(factory, COAL_CAST)


def test_vector_arrays_equal_map_arrays(factory):
    arrays_tests.test_vector_arrays_equal_map_arrays(factory, COAL_DISCRETE)


@pytest.mark.parametrize(
    "sphere_first", [True, False], ids=["sphere_added_first", "box_added_first"]
)
@pytest.mark.parametrize(
    "box_x",
    [arrays_tests.SLOT_BOX_X_SEPARATED_M, arrays_tests.SLOT_BOX_X_PENETRATING_M],
    ids=["apart", "penetrating"],
)
def test_slot_k_fields_belong_to_link_ids_k(factory, box_x, sphere_first):
    arrays_tests.test_slot_k_fields_belong_to_link_ids_k(
        factory, COAL_DISCRETE, box_x, sphere_first
    )


@pytest.mark.parametrize(
    "sphere_first", [True, False], ids=["sphere_added_first", "box_added_first"]
)
@pytest.mark.parametrize(
    "box_x",
    [arrays_tests.SLOT_BOX_X_SEPARATED_M, arrays_tests.SLOT_BOX_X_PENETRATING_M],
    ids=["apart", "penetrating"],
)
def test_coal_discrete_puts_the_object_added_last_in_slot_0(factory, box_x, sphere_first):
    """Observed, as the user guide states it: the order BulletDiscreteBVHManager has too."""
    a = arrays_tests._two_body_result(factory, COAL_DISCRETE, box_x, sphere_first)
    added_last = "box" if sphere_first else "sphere"
    assert a.links[a.link_index[0, 0]].name() == added_last


@pytest.mark.parametrize(
    "static_first", [True, False], ids=["static_added_first", "cast_added_first"]
)
@pytest.mark.parametrize("cast_name", ["a_mover", "z_mover"])
def test_coal_cast_object_is_slot_1(factory, cast_name, static_first):
    """Coal's cast manager puts the cast object of a cast-vs-static pair in slot 1, as Bullet's do."""
    arrays_tests.test_bullet_cast_object_is_slot_1(factory, COAL_CAST, cast_name, static_first)
