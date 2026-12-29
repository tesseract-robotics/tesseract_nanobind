/**
 * @file collision.cpp
 * @brief nanobind bindings for tesseract_collision
 */

#include "tesseract_nb.h"
#include "collision_defaults.h"
#include "python_gc.h"
#include "transform_stack.h"
#include "scale_vertices.h"
#include "contact_arrays.h"
#include "contact_test_each.h"
#include <nanobind/stl/map.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/unordered_map.h>
#include <nanobind/stl/unordered_set.h>

// tesseract_collision core
#include <tesseract/collision/common.h>
#include <tesseract/collision/types.h>
#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/collision/contact_managers_plugin_factory.h>
#include <tesseract/collision/contact_result_validator.h>
#include <tesseract/collision/implicit_sdf_collision_solver.h>
#include <tesseract/collision/narrowphase_stats.h>

// tesseract_common for types
#include <tesseract/common/allowed_collision_matrix.h>
#include <tesseract/common/contact_allowed_validator.h>
#include <tesseract/common/collision_margin_data.h>
#include <tesseract/common/resource_locator.h>
#include <cerrno>
#include <limits>
#include <optional>
#include <thread>
#include <filesystem>
#include <fstream>
#include <tesseract/common/types.h>
#include <tesseract/common/plugin_info.h>
#include <yaml-cpp/yaml.h>

// tesseract_geometry for collision objects
#include <tesseract/geometry/geometry.h>
#include <tesseract/geometry/impl/mesh.h>
#include <tesseract/geometry/impl/convex_mesh.h>

// bullet convex hull utils
#include <tesseract/collision/bullet/convex_hull_utils.h>

// V-HACD convex decomposition. convex_decomposition_vhacd.h defines ENABLE_VHACD_IMPLEMENTATION
// before including VHACD.h, which compiles the whole single-header V-HACD implementation into this
// TU. Including VHACD.h first (implementation disabled) makes the guarded second include a no-op, so
// VHACD:: resolves to the one copy in libtesseract_collision_vhacd_convex_decomposition.
#include <tesseract/collision/vhacd/VHACD.h>
#include <tesseract/collision/convex_decomposition.h>
#include <tesseract/collision/vhacd/convex_decomposition_vhacd.h>

// Plugin anchors: the factory libraries are linked into this module, so the wheel repair tools
// bundle them; the anchors register the bundled copies with the plugin loader at import
#include <tesseract/collision/bullet/bullet_factories.h>
#include <tesseract/collision/fcl/fcl_factories.h>
#include <tesseract/collision/coal/coal_factories.h>
#include <boost_plugin_loader/utils.h>
// VHACD_GOOGOL_SIZE is defined only inside VHACD.h's implementation section: if it is set here, this
// TU compiled a second V-HACD copy (an ODR and size hazard, not a link error). Fails the build on
// every platform, Windows included, where the nm test cannot look.
#ifdef VHACD_GOOGOL_SIZE
#error "V-HACD implementation compiled into the binding: include VHACD.h before convex_decomposition_vhacd.h"
#endif

namespace tc = tesseract::collision;
namespace tcommon = tesseract::common;
namespace tg = tesseract::geometry;

// The set converter accepts any iterable. The vector converter excludes exact
// strings but still splits subclasses. A single link name is never a collection.
template <size_t Count>
struct LinkCollections {
    static void precall(PyObject** args, size_t, nb::detail::cleanup_list*) {
        for (size_t i = 0; i < Count; ++i)
            if (PyUnicode_Check(args[i]) || PyBytes_Check(args[i]))
                throw nb::type_error(Count == 1 ? "isLinkActive: expected a set of links, got a single name"
                                              : "getCollisionObjectPairs: expected link lists, got a single name");
    }

    static void postcall(PyObject**, size_t, PyObject*) {}
};

// Disable type caster for ContactResultVector so we can bind it as a class
NB_MAKE_OPAQUE(tc::ContactResultVector);

namespace {

using CRM = tc::ContactResultMap;

// The batch collision-object calls, identical on DiscreteContactManager and
// ContinuousContactManager. Each is upstream's "observably equivalent to the single calls in
// order": an id the manager does not hold is skipped and reported by a False return
// (remove / enable), or raises IndexError (std::out_of_range: get transform, transform from a
// map that lacks an id). The GIL is held, as for the single-object siblings.
template <class Class>
void bind_batch_collision_objects(Class& cls) {
    using M = typename Class::Type;
    cls.def("addCollisionObjects",
            [](M& self, const std::vector<tc::CollisionObjectSpec>& objects) {
                for (const auto& object : objects)
                    require_non_null(object.shapes, "addCollisionObjects", "objects[].shapes", "a Geometry");
                return self.addCollisionObjects(objects);
            },
            "objects"_a,
            "Add the objects in order, as repeated addCollisionObject calls; a repeated id: the last "
            "entry decides. False if any failed; the rest are still added.")
        .def("removeCollisionObjects",
             [](M& self, const std::vector<tcommon::LinkId>& ids) { return self.removeCollisionObjects(ids); },
             "ids"_a, "Remove the objects; False if any id was absent (the present ones are still removed).")
        .def("setCollisionObjectsEnabled",
             [](M& self, const std::unordered_map<tcommon::LinkId, bool>& enabled) {
                 return self.setCollisionObjectsEnabled(enabled);
             },
             "enabled"_a, "Enable (True) or disable (False) each id; False if any id was absent.")
        .def("setCollisionObjectsEnabled",
             [](M& self, const std::vector<tcommon::LinkId>& ids, bool enabled) {
                 return self.setCollisionObjectsEnabled(ids, enabled);
             },
             "ids"_a, "enabled"_a, "Enable or disable every id; False if any id was absent.")
        .def("getCollisionObjectsTransform",
             [](const M& self, const tcommon::LinkId& id) { return self.getCollisionObjectsTransform(id); },
             "id"_a, "The object's world transform; raises IndexError for an id the manager does not hold.")
        .def("setCollisionObjectsTransform",
             [](M& self, const std::vector<tcommon::LinkId>& ids, const tcommon::LinkIdTransformMap& state) {
                 self.setCollisionObjectsTransform(ids, state);
             },
             "ids"_a, "state"_a,
             "Set each id's transform from `state`; raises IndexError if `state` lacks an id.")
        .def("setCollisionObjectsTransform",
             [](M& self, const std::unordered_set<tcommon::LinkId>& ids, const tcommon::LinkIdTransformMap& state) {
                 self.setCollisionObjectsTransform(ids, state);
             },
             "ids"_a, "state"_a,
             "Set each id's transform from `state`; raises IndexError if `state` lacks an id.");
}

// setCollisionObjectsTransform(ids, transforms) for a (K, 4, 4) stack. With the GIL held: the
// count, then every transform by Isometry3d(matrix)'s rule, so nothing moves when any is refused.
// Without it: upstream's (ids, poses) overload, as the (ids, list[Isometry3d]) binding calls it,
// so a backend's own batch (FCL's broad-phase update) and the skip of an unknown id are the same.
template <class M>
void set_transform_stack(M& self, const std::vector<tcommon::LinkId>& ids, const TransformStackIn& transforms) {
    const std::size_t count = transforms.shape(0);
    if (ids.size() != count)
        throw TransformCountMismatchError("setCollisionObjectsTransform(ids, transforms): " +
                                          std::to_string(ids.size()) + " ids but " + std::to_string(count) +
                                          " transforms");
    tcommon::VectorIsometry3d poses;
    poses.reserve(count);
    for (std::size_t i = 0; i < count; ++i)
        poses.push_back(stack_isometry(transforms, i, "setCollisionObjectsTransform(ids, transforms): transforms"));
    nb::gil_scoped_release release;
    self.setCollisionObjectsTransform(ids, poses);
}

constexpr const char* SET_TRANSFORM_STACK_DOC =
    "Set the world transform of each id from a stack of homogeneous matrices.\n\n"
    "Equivalent to the (ids, list[Isometry3d]) overload with Isometry3d(transforms[k]) for each k,\n"
    "without building those objects. An id the manager does not hold is skipped, with no error.\n"
    "Every transform is checked before any object moves; the GIL is released while they are set.\n\n"
    "Args:\n"
    "    ids: K object ids (LinkId or str).\n"
    "    transforms: (K, 4, 4) float64 array, row k the world pose of ids[k] (translation in m).\n"
    "        A C-contiguous float64 array is read in place; any other layout or dtype is converted\n"
    "        first. Another shape matches no overload (TypeError).\n\n"
    "Raises:\n"
    "    TransformCountMismatchError: len(ids) != K.\n"
    "    NotRotationError: transforms[k] is not a rigid transform, as Isometry3d(matrix) refuses\n"
    "        it (bottom row other than [0, 0, 0, 1], a non-finite entry, or a rotation block with\n"
    "        max|RᵀR − I| above EIGEN_DEFAULT_PREC); the message names k.";

// Eigen::AlignedBox3d has no Python form: ImplicitSDFShape.aabb is a (min, max) tuple.
using AabbCorners = std::tuple<Eigen::Vector3d, Eigen::Vector3d>;

// ContactResultMap mutator precondition that upstream only assert()s (types.cpp), so a release
// build would call back() on an empty vector. The key needs no check: LinkIdPair is canonical.
struct EmptyContactResultsError : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};

// createConvexHull returns n < 0 when Bullet cannot apply the requested shrink
// (btConvexHullInternal::shrink -> shiftFace); upstream only logs it.
struct ConvexHullError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// ConvexDecompositionVHACD::compute walks `faces` without bounds checks (an out-of-bounds read on a
// count that runs past the end or an index past `vertices`) and throws a bare runtime_error for a
// non-triangle face. The binding checks both before calling it.
struct MalformedFacesError : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};
struct NonTriangleFaceError : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};

void check_triangle_faces(const tcommon::VectorVector3d& vertices, const Eigen::VectorXi& faces) {
    const Eigen::Index n = faces.size();
    const auto n_vertices = static_cast<long long>(vertices.size());
    for (Eigen::Index i = 0; i < n;) {
        const int count = faces(i);
        if (count != 3)
            throw NonTriangleFaceError("faces[" + std::to_string(i) + "] = " + std::to_string(count) +
                                       ": V-HACD decomposes triangle meshes only (count 3)");
        if (i + count >= n)
            throw MalformedFacesError("faces[" + std::to_string(i) + "] = " + std::to_string(count) +
                                      " runs past the end of faces (size " + std::to_string(n) + ")");
        for (Eigen::Index k = i + 1; k <= i + count; ++k)
            if (faces(k) < 0 || faces(k) >= n_vertices)
                throw MalformedFacesError("faces[" + std::to_string(k) + "] = " + std::to_string(faces(k)) +
                                          " is not a vertex index (" + std::to_string(n_vertices) + " vertices)");
        i += count + 1;
    }
}

// ContactResultVector.__getitem__ returns a reference into the vector (so `v[i].x = y` writes
// through). A call that may reallocate or destroy the elements while Python still holds one
// would leave it pointing at freed memory (#395), so it raises this instead, as bytearray
// raises BufferError when it would resize under an exported buffer.
struct ContactResultHeldError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// Raise ContactResultHeldError if Python holds a reference to any element of `v`. nb::find
// looks up a live Python instance of ContactResult at the element's address without creating
// one; a held `v[i]` is registered there until it is collected. O(len(v)).
void check_no_held_element(const tc::ContactResultVector& v, const char* caller) {
    for (std::size_t i = 0; i < v.size(); ++i)
        if (nb::find(v[i]).is_valid())
            throw ContactResultHeldError(std::string(caller) + ": element " + std::to_string(i) +
                                         " of the ContactResultVector is still held by Python; "
                                         "delete the reference first, or hold copy.copy(v[i])");
}

// Upstream's index parameters are `long`, 32 bits on Windows: a larger Python int would be
// truncated silently. std::overflow_error reaches Python as OverflowError.
long to_long(Py_ssize_t value, const char* name) {
    if (value < std::numeric_limits<long>::min() || value > std::numeric_limits<long>::max())
        throw std::overflow_error(std::string(name) + " = " + std::to_string(value) + " does not fit a C long");
    return static_cast<long>(value);
}

void check_nonempty(const CRM::MappedType& results) {
    if (results.empty())
        throw EmptyContactResultsError("ContactResultMap: results must hold at least one ContactResult");
}

// Wrap a Python callable as FilterFn. The callback gets a copy of the pair's vector, which is
// copied back into the map when it returns: clearing or appending to it edits the map, and a
// callback that keeps the vector keeps its own copy, never a reference into the map (which a
// later insert or shrinkToFit would free). Upstream calls the filter on the calling thread,
// which holds the GIL (neither binding that takes a filter releases it).
using PyFilterFn = nb::typed<nb::callable, void(CRM::KeyType, tc::ContactResultVector)>;

CRM::FilterFn to_filter_fn(const std::optional<PyFilterFn>& maybe_fn) {
    if (!maybe_fn) return nullptr;
    nb::callable fn = *maybe_fn;
    return [fn](CRM::PairType& pair) {
        nb::object results = nb::cast(pair.second, nb::rv_policy::copy);
        fn(nb::cast(pair.first), results);
        pair.second = nb::cast<const tc::ContactResultVector&>(results);
    };
}

// Python subclasses implement __call__(result) -> bool. The ContactResult argument is copied
// (nanobind's default for const& arguments), so a validator that keeps a reference cannot dangle.
// contactTest_each's workers call it without the GIL; the ticket inside NB_OVERRIDE_PURE_NAME
// takes it. Its method cache is safe to probe from any thread: nanobind 3.1 (src/trampoline.cpp)
// reads an immutable per-type table through an acquire load (trampoline_probe) and publishes a
// replacement with a release store under the GIL (trampoline_publish). nanobind 2.12 read its
// per-instance cache with plain loads while the first call filled it, a race two workers making
// a fresh validator's first calls hit (test_a_fresh_python_validator_first_called_from_*).
class PyContactResultValidator : public tc::ContactResultValidator {
public:
    NB_TRAMPOLINE(tc::ContactResultValidator);

    bool operator()(const tc::ContactResult& result) const override {
        NB_OVERRIDE_PURE_NAME("__call__", operator(), result);
    }
};

// ========== ContactRequest: cyclic GC support (gh-530, python_gc.h) ==========
// Reports the validator only while this request alone holds its control block: copies of a request
// (a CollisionCheckConfig's) share it. The count cannot rise during a collection, since every
// binding that runs on a request without the GIL first copies it with the GIL held (contact_test
// below, checkTrajectoryState and checkTrajectorySegment in environment.cpp).
int contact_request_traverse(PyObject* self, visitproc visit, void* arg) {
    Py_VISIT(Py_TYPE(self));  // heap type
    if (const auto* request = tesseract_nb::owned_instance<tc::ContactRequest>(self)) {
        PyObject* validator = tesseract_nb::exclusive_python_owner(request->is_valid);
        Py_VISIT(validator);
    }
    return 0;
}

int contact_request_clear(PyObject* self) {
    if (auto* request = tesseract_nb::owned_instance<tc::ContactRequest>(self)) {
        // the member is null before the validator's __del__ can read it
        std::shared_ptr<const tc::ContactResultValidator> dropped;
        dropped.swap(request->is_valid);
    }
    return 0;
}

PyType_Slot contact_request_slots[] = {
    { Py_tp_traverse, (void*)contact_request_traverse },
    { Py_tp_clear, (void*)contact_request_clear },
    { 0, nullptr },
};

// contactTest without the GIL, on a copy of the request (see contact_request_traverse)
template <class Manager>
void contact_test(Manager& manager, tc::ContactResultMap& collisions, const tc::ContactRequest& request) {
    tc::ContactRequest held = request;
    // Bullet and Coal cache the last request. Replace it even without a pair,
    // but do not retain an unused Python validator that can own this manager.
    if (held.is_valid && manager.getCollisionObjects().size() < 2)
        held.is_valid.reset();
    nb::gil_scoped_release release;
    manager.contactTest(collisions, held);
}

// The thread count of contactTest_each and ContactTestEach, checked with the GIL held.
std::size_t checked_threads(long threads, const char* name) {
    if (threads < 1 || threads > contact_test_each::THREADS_MAX)
        throw contact_test_each::ThreadCountError(std::string(name) + ": threads must be 1 to " +
                                                  std::to_string(contact_test_each::THREADS_MAX) + ", got " +
                                                  std::to_string(threads));
    return static_cast<std::size_t>(threads);
}

// A Python contact validator can change any later pose, even with one worker. Keep the
// isometries we validate, so the engine never has to read the caller's array again.
tcommon::VectorIsometry3d checked_batch(const std::vector<tcommon::LinkId>& ids,
                                       const contact_test_each::TransformBatchIn& transforms,
                                       const char* name, const char* field = "transforms") {
    const std::size_t configurations = transforms.shape(0);
    const std::size_t k_count = transforms.shape(1);
    if (ids.size() != k_count)
        throw TransformCountMismatchError(std::string(name) + ": " + std::to_string(ids.size()) + " ids but " +
                                          std::to_string(k_count) + " transforms per configuration");
    tcommon::VectorIsometry3d poses(configurations * k_count);
    for (std::size_t m = 0; m < configurations; ++m)
        for (std::size_t k = 0; k < k_count; ++k) {
            const std::size_t index = k_count * m + k;
            auto& matrix = poses[index].matrix();
            matrix = Eigen::Map<const RowMajor4d>(transforms.data() + 16 * index);
            if (const auto defect = rigid_transform_defect(matrix))
                raise_not_rotation(std::string(name) + ": " + field + "[" + std::to_string(m) + ", " +
                                   std::to_string(k) + "]: " + *defect);
        }
    return poses;
}

// One batch on `engine` (contact_test_each.h), the one path of contactTest_each and
// ContactTestEach.run: copies the request with the GIL held (see contact_request_traverse), runs
// the batch without it, and hands the buffers to numpy with it again.
template <class Engine>
std::pair<contact_arrays::ContactArrays, contact_test_each::Offsets> run_batch(
    Engine& engine, const std::vector<tcommon::LinkId>& ids, typename Engine::Transforms transforms,
    std::size_t configurations, const tc::ContactRequest& request, bool full) {
    const tc::ContactRequest held = request;
    std::optional<contact_test_each::Collected> collected;
    {
        nb::gil_scoped_release release;
        collected.emplace(engine.run(ids, transforms, configurations, held,
                                     full ? contact_arrays::RowFields::FULL : contact_arrays::RowFields::LEAN));
    }
    return { std::move(collected->buffers).wrap(std::move(collected->links)),
             contact_arrays::own<contact_test_each::Offsets>(std::move(collected->offsets), { configurations + 1 }) };
}

// DiscreteContactManager.contactTest_each: an engine for this call alone, min(threads, M) lanes on
// the process-wide executor (no thread started per call; its clones are this call's).
std::pair<contact_arrays::ContactArrays, contact_test_each::Offsets> contact_test_each_binding(
    const tc::DiscreteContactManager& self, const std::vector<tcommon::LinkId>& ids,
    const contact_test_each::TransformBatchIn& transforms, const tc::ContactRequest& request, long threads,
    bool full) {
    const std::size_t workers = checked_threads(threads, "contactTest_each");
    const auto poses = checked_batch(ids, transforms, "contactTest_each(ids, transforms)");
    contact_test_each::Engine engine(self, (std::min)(workers, (std::max)(transforms.shape(0), std::size_t{ 1 })),
                                     contact_test_each::RETAINED_ROWS_PER_WORKER, contact_test_each::Engine::Pool::SHARED);
    return run_batch(engine, ids, { poses.data() }, transforms.shape(0), request, full);
}

// Each pair is a complete cast. Always return both body slots' start poses and cast fields.
std::pair<contact_arrays::ContactArrays, contact_test_each::Offsets> sweep_test_each_binding(
    const tc::ContinuousContactManager& self, const std::vector<tcommon::LinkId>& ids,
    const contact_test_each::TransformBatchIn& starts, const contact_test_each::TransformBatchIn& ends,
    const tc::ContactRequest& request, long threads) {
    const std::size_t workers = checked_threads(threads, "contactTest_each");
    const std::size_t sweeps = starts.shape(0);
    if (sweeps != ends.shape(0))
        throw TransformCountMismatchError("contactTest_each: " + std::to_string(sweeps) + " starts but " +
                                          std::to_string(ends.shape(0)) + " ends");
    const auto checked_starts = checked_batch(ids, starts, "contactTest_each(ids, starts, ends)", "starts");
    const auto checked_ends = checked_batch(ids, ends, "contactTest_each(ids, starts, ends)", "ends");
    using contact_test_each::SweepEngine;
    SweepEngine engine(self, (std::min)(workers, (std::max)(sweeps, std::size_t{ 1 })),
                       contact_test_each::RETAINED_ROWS_PER_WORKER, SweepEngine::Pool::SHARED);
    return run_batch(engine, ids, { checked_starts.data(), checked_ends.data() }, sweeps, request, true);
}

}  // namespace

NB_MODULE(collision, m) {
    boost_plugin_loader::addSymbolLibraryToSearchLibrariesEnv(tc::BulletFactoriesAnchor(), "TESSERACT_CONTACT_MANAGERS_PLUGINS");
    boost_plugin_loader::addSymbolLibraryToSearchLibrariesEnv(tc::FCLFactoriesAnchor(), "TESSERACT_CONTACT_MANAGERS_PLUGINS");
    boost_plugin_loader::addSymbolLibraryToSearchLibrariesEnv(tc::tesseract_collision_coal::CoalFactoriesAnchor(),
                                                              "TESSERACT_CONTACT_MANAGERS_PLUGINS");

    // Import geometry module for tesseract::geometry::{Geometry,Mesh,ConvexMesh} (else stubs quote the
    // C++ name). It imports tesseract_common in turn, which covers Isometry3d, ACM and CollisionMarginData.
    nb::module_::import_("tesseract_robotics.geometry");
    m.doc() = "tesseract_collision Python bindings";
    register_python_error_translator();  // ContactResultValidator trampoline

    // LinkId / JointId / LinkIdPair are registered in tesseract_common
    nb::module_::import_("tesseract_robotics.common._common");

    // ========== Collision pairs and filters (common.h) ==========
    m.def("getCollisionObjectPairs", &tc::getCollisionObjectPairs,
          "active_links"_a, "static_links"_a, "validator"_a = nb::none(),
          nb::call_policy<LinkCollections<2>>(),
          "Return active-active and active-static candidates, excluding pairs allowed by the validator. "
          "An empty active list yields no pairs. No geometry is tested.");
    m.def("isLinkActive", &tc::isLinkActive, "active"_a, "id"_a,
          nb::call_policy<LinkCollections<1>>(),
          "Return True if the active set is empty or contains the link.");

    using ValidatorPtr = tcommon::ContactAllowedValidator::ConstPtr;
    m.def("isContactAllowed",
          nb::overload_cast<const tcommon::LinkIdPair&, const ValidatorPtr&, bool>(&tc::isContactAllowed),
          "pair"_a, "validator"_a = nb::none(), "verbose"_a = false,
          nb::sig("def isContactAllowed(pair: tesseract_robotics.common.LinkIdPair | "
                  "tuple[tesseract_robotics.common.LinkId | str, tesseract_robotics.common.LinkId | str], "
                  "validator: tesseract_robotics.common.ContactAllowedValidator | None = None, "
                  "verbose: bool = False) -> bool"),
          "Return True for self-contact or when the validator allows the pair.");
    m.def("isContactAllowed",
          nb::overload_cast<const tcommon::LinkId&, const tcommon::LinkId&, const ValidatorPtr&, bool>(
              &tc::isContactAllowed),
          "id1"_a, "id2"_a, "validator"_a = nb::none(), "verbose"_a = false,
          "Return True for self-contact or when the validator allows the pair.");

    // ========== Enums ==========
    nb::enum_<tc::ContinuousCollisionType>(m, "ContinuousCollisionType")
        .value("CCType_None", tc::ContinuousCollisionType::CCType_None)
        .value("CCType_Time0", tc::ContinuousCollisionType::CCType_Time0)
        .value("CCType_Time1", tc::ContinuousCollisionType::CCType_Time1)
        .value("CCType_Between", tc::ContinuousCollisionType::CCType_Between);

    nb::enum_<tc::ContactTestType>(m, "ContactTestType")
        .value("FIRST", tc::ContactTestType::FIRST)
        .value("CLOSEST", tc::ContactTestType::CLOSEST)
        .value("ALL", tc::ContactTestType::ALL)
        .value("LIMITED", tc::ContactTestType::LIMITED);

    nb::enum_<tc::CollisionEvaluatorType>(m, "CollisionEvaluatorType")
        .value("NONE", tc::CollisionEvaluatorType::NONE)
        .value("DISCRETE", tc::CollisionEvaluatorType::DISCRETE)
        .value("LVS_DISCRETE", tc::CollisionEvaluatorType::LVS_DISCRETE)
        .value("CONTINUOUS", tc::CollisionEvaluatorType::CONTINUOUS)
        .value("LVS_CONTINUOUS", tc::CollisionEvaluatorType::LVS_CONTINUOUS);

    nb::enum_<tc::CollisionCheckProgramType>(m, "CollisionCheckProgramType")
        .value("ALL", tc::CollisionCheckProgramType::ALL)
        .value("ALL_EXCEPT_START", tc::CollisionCheckProgramType::ALL_EXCEPT_START)
        .value("ALL_EXCEPT_END", tc::CollisionCheckProgramType::ALL_EXCEPT_END)
        .value("START_ONLY", tc::CollisionCheckProgramType::START_ONLY)
        .value("END_ONLY", tc::CollisionCheckProgramType::END_ONLY)
        .value("INTERMEDIATE_ONLY", tc::CollisionCheckProgramType::INTERMEDIATE_ONLY);

    nb::enum_<tc::ACMOverrideType>(m, "ACMOverrideType")
        .value("NONE", tc::ACMOverrideType::NONE)
        .value("ASSIGN", tc::ACMOverrideType::ASSIGN)
        .value("AND", tc::ACMOverrideType::AND)
        .value("OR", tc::ACMOverrideType::OR);

    nb::enum_<tc::CollisionCheckExitType>(m, "CollisionCheckExitType")
        .value("FIRST", tc::CollisionCheckExitType::FIRST)
        .value("ONE_PER_STEP", tc::CollisionCheckExitType::ONE_PER_STEP)
        .value("ALL", tc::CollisionCheckExitType::ALL);

    // The points refer to the same link frame at two different poses. They
    // are backend results, so Python never constructs an uninitialized pair.
    nb::class_<tc::CastSupportPoints>(m, "CastSupportPoints",
        "Support points at the two ends of a cast. Times are fractions of the enclosing segment.")
        // A plain Eigen member still exports writable NumPy storage through
        // def_ro. Const maps retain the snapshot and expose read-only views.
        .def_prop_ro("start_local", [](const tc::CastSupportPoints& pair) {
            return Eigen::Map<const Eigen::Vector3d>(pair.start_local.data());
        }, "Point in the link frame at start_time, in m.")
        .def_prop_ro("end_local", [](const tc::CastSupportPoints& pair) {
            return Eigen::Map<const Eigen::Vector3d>(pair.end_local.data());
        }, "Point in the link frame at end_time, in m.")
        .def_ro("start_time", &tc::CastSupportPoints::start_time, "Start fraction of the cast interval.")
        .def_ro("end_time", &tc::CastSupportPoints::end_time, "End fraction of the cast interval.")
        .def("__eq__", &tc::CastSupportPoints::operator==, TNB_EQ_ATTRS)
        .attr("__hash__") = nb::none();

    // ========== ContactResult ==========
    // Pair fields are std::array<T, 2>: nanobind's array caster raises TypeError on any other length.
    // operator== (types.cpp): almostEqualRelativeAndAbs on the scalars and points, isApprox on
    // the transforms; the binding inherits those tolerances.
    // Slot semantics (upstream types.h, bullet_utils.cpp addDiscreteSingleResult /
    // addCastSingleResult, fcl_utils.cpp): every two-slot field's entry k is filled from the same
    // collision object as link_ids[k]; normal = -m_normalWorldOnB points from slot 0 to slot 1.
    // Slot 0 is the first object of the backend's broadphase pair, which the binding cannot fix.
    auto contact_result = nb::class_<tc::ContactResult>(m, "ContactResult",
        "One contact between two links. Entry k of every two-slot field (link_ids, type_id, shape_id,\n"
        "subshape_id, nearest_points, nearest_points_local, transform, cc_time, cc_type, cc_transform, cc_supports)\n"
        "describes the same body, link_ids[k]; normal points from link_ids[0] towards link_ids[1].\n\n"
        "Which body is slot 0 is chosen by the contact manager and not alphabetical. FCL takes the\n"
        "ContactResultMap key's first(); elsewhere it can change with insertion order, object names and\n"
        "the build. Resolve a body by link_ids, never by slot.")
        .def(nb::init<>())
        .def_rw("distance", &tc::ContactResult::distance,
                "Signed distance between nearest_points[0] and nearest_points[1], in m: negative when the "
                "links penetrate.")
        .def_rw("type_id", &tc::ContactResult::type_id,
                "[k]: the type id (the mask id given to addCollisionObject) of link_ids[k].")
        .def_rw("link_ids", &tc::ContactResult::link_ids,
                "The two links in contact. Entry k of every two-slot field describes link_ids[k]. Which link "
                "is first is the contact manager's choice (see the class docstring); never rely on it.")
        .def_rw("shape_id", &tc::ContactResult::shape_id,
                "[k]: index of the shape of link_ids[k] in contact (a link can have several).")
        .def_rw("subshape_id", &tc::ContactResult::subshape_id,
                "[k]: sub-shape of link_ids[k] in contact (mesh triangle, octree box); -1 for none.")
        .def_rw("nearest_points", &tc::ContactResult::nearest_points,
                "[k]: the point of link_ids[k] nearest the other link, world frame, in m.")
        .def_rw("nearest_points_local", &tc::ContactResult::nearest_points_local,
                "[k]: nearest_points[k] in the frame of link_ids[k] (transform[k] is its world pose), in m.")
        .def_rw("transform", &tc::ContactResult::transform,
                "[k]: world pose of link_ids[k] (for a cast, its start pose).")
        .def_rw("normal", &tc::ContactResult::normal,
                "Unit vector, world frame: points from link_ids[0] towards link_ids[1], the direction to move "
                "link_ids[1] to separate the links.")
        .def_rw("cc_time", &tc::ContactResult::cc_time,
                "[k]: where along its cast link_ids[k] is in contact, 0 at its start pose and 1 at its end "
                "pose; -1 when link_ids[k] was not cast.")
        .def_rw("cc_type", &tc::ContactResult::cc_type,
                "[k]: the ContinuousCollisionType of link_ids[k]; CCType_None when it was not cast.")
        .def_rw("cc_transform", &tc::ContactResult::cc_transform,
                "[k]: world end pose of the cast of link_ids[k] (identity when it was not cast). The pose at "
                "contact interpolates transform[k] and cc_transform[k] at cc_time[k].")
        // clear() destroys the optional values in place. Copy the pair so
        // saved supports remain valid after the manager reuses a result.
        .def_prop_ro("cc_supports", [](const tc::ContactResult& r) { return r.cc_supports; },
                     "[k]: snapshot of the two cast supports for link_ids[k], or None without a pair.")
        .def_rw("single_contact_point", &tc::ContactResult::single_contact_point,
                "True when the checker gave one contact point, so nearest_points[0] == nearest_points[1].")
        .def("clear", &tc::ContactResult::clear);
    bind_value_equality(contact_result);
    bind_copy(contact_result);  // copy.copy(v[i]): a copy that does not pin v (#395)

    contact_arrays::bind(m);

    // ========== ContactResultVector ==========
    // ContactResultVector uses Eigen aligned_allocator, so we need to bind manually.
    // Elements are references into the vector (write-through); the mutators that may reallocate
    // or destroy them refuse while one is held (ContactResultHeldError, #395).
    nb::exception<ContactResultHeldError>(m, "ContactResultHeldError", PyExc_BufferError)
        .attr("__doc__") = "A ContactResultVector call would reallocate or destroy its elements while Python "
                           "holds a reference to one (`x = v[i]`).";

    nb::class_<tc::ContactResultVector>(m, "ContactResultVector",
        "List of ContactResult. `v[i]` is a reference into the vector: `v[i].distance = d` writes "
        "through. While Python holds such a reference, `append`, `clear` and "
        "`ContactResultMap.flattenMoveResults(v)` raise ContactResultHeldError and leave `v` unchanged; "
        "delete the reference, or hold a copy (`copy.copy(v[i])`), first.")
        .def(nb::init<>())
        .def("__len__", [](const tc::ContactResultVector& v) { return v.size(); })
        .def("__getitem__", [](tc::ContactResultVector& v, Py_ssize_t i) -> tc::ContactResult& {
            const auto n = static_cast<Py_ssize_t>(v.size());
            const Py_ssize_t j = i < 0 ? i + n : i;
            if (j < 0 || j >= n)
                throw nb::index_error(("index " + std::to_string(i) + " out of range for size " +
                                       std::to_string(v.size())).c_str());
            return v[static_cast<std::size_t>(j)];
        }, "index"_a, nb::rv_policy::reference_internal,
           "Reference to the element at the index (write-through), kept valid by refusing reallocation while it is held.")
        .def("append", [](tc::ContactResultVector& v, const tc::ContactResult& item) {
            check_no_held_element(v, "append");
            v.push_back(item);
        }, "item"_a, "Append a copy of `item`; raises ContactResultHeldError while an element is held.")
        .def("clear", [](tc::ContactResultVector& v) {
            check_no_held_element(v, "clear");
            v.clear();
        }, "Remove every element; raises ContactResultHeldError while an element is held.")
        // Reads only: a held element does not block it.
        .def("to_arrays", [](const tc::ContactResultVector& v) { return contact_arrays::to_arrays(v); },
             contact_arrays::TO_ARRAYS_DOC);

    // ========== ContactResultMap ==========
    nb::exception<TransformCountMismatchError>(m, "TransformCountMismatchError", PyExc_ValueError)
        .attr("__doc__") = "setCollisionObjectsTransform(ids, transforms) got a different number of ids "
                           "than (K, 4, 4) transforms, or contactTest_each(ids, transforms) than (M, K, 4, 4) "
                           "transforms have per configuration, or the start and end batches differ in size.";
    nb::exception<contact_test_each::ThreadCountError>(m, "ThreadCountError", PyExc_ValueError)
        .attr("__doc__") = "contactTest_each or ContactTestEach got threads outside 1 to 1024, or "
                           "ContactTestEach found no usable CPU count to default to.";
    nb::exception<contact_test_each::UnregisteredCollisionObjectError>(m, "UnregisteredCollisionObjectError", PyExc_KeyError)
        .attr("__doc__") = "A batch requested pose updates on a manager with no registered collision objects.";
    nb::exception<EmptyContactResultsError>(m, "EmptyContactResultsError", PyExc_ValueError)
        .attr("__doc__") = "A ContactResultMap vector overload got an empty ContactResultVector.";

    // Every value handed to Python is a copy (the filter callback's vector is copied back), so
    // Python never holds a reference into the map that a later insert or shrinkToFit invalidates.
    auto contact_result_map = nb::class_<CRM>(m, "ContactResultMap")
        .def(nb::init<>())
        .def("count", &CRM::count)
        .def("size", &CRM::size)
        .def("empty", &CRM::empty)
        .def("clear", &CRM::clear)
        .def("release", &CRM::release)
        .def("getSummary", &CRM::getSummary)
        .def("flattenCopyResults", [](const CRM& self) {
            tc::ContactResultVector v;
            self.flattenCopyResults(v);
            return v;
        })
        .def("to_arrays", [](const CRM& self) { return contact_arrays::to_arrays(self); },
             contact_arrays::TO_ARRAYS_DOC)
        .def("flattenMoveResults", [](CRM& self, tc::ContactResultVector& v) {
            check_no_held_element(v, "flattenMoveResults");  // clears and refills v
            self.flattenMoveResults(v);
        }, "results"_a,
           "Move every result into `results` (cleared first); raises ContactResultHeldError, before "
           "moving anything, while an element of `results` is held.")
        .def("__len__", &CRM::size)
        .def("at", [](const CRM& self, const CRM::KeyType& key) -> tc::ContactResultVector {
            const auto& container = self.getContainer();
            auto it = container.find(key);
            if (it == container.end())
                throw nb::key_error(("ContactResultMap has no key ('" + key.first().name() + "', '" + key.second().name() + "')").c_str());
            return it->second;
        }, "key"_a, "Copy of the results stored under `key`; raises KeyError when it is absent.")
        .def("getContainer", [](const CRM& self) { return self.getContainer(); },
             "Copy of the underlying map, keyed by LinkIdPair.")
        .def("__iter__", [](const CRM& self) {
            // Snapshot: iterating a copy keeps a shrinkToFit()/release() inside the loop safe.
            nb::list items;
            for (const auto& pair : self)
                items.append(nb::make_tuple(pair.first, nb::cast(pair.second, nb::rv_policy::copy)));
            return nb::typed<nb::iterator, std::pair<CRM::KeyType, tc::ContactResultVector>>(nb::iter(items));
        }, "Iterate over (key, ContactResultVector) pairs, like C++ begin()/end(); a dict iterates keys only. "
           "Keys kept by clear() are included with empty vectors.")
        // Mutators. The returned ContactResult is a copy: the C++ reference points into a vector
        // that the next insert may reallocate.
        .def("addContactResult", [](CRM& self, const CRM::KeyType& key, tc::ContactResult result) {
            return tc::ContactResult(self.addContactResult(key, std::move(result)));
        }, "key"_a, "result"_a)
        .def("addContactResult", [](CRM& self, const CRM::KeyType& key, const CRM::MappedType& results) {
            check_nonempty(results);
            return tc::ContactResult(self.addContactResult(key, results));
        }, "key"_a, "results"_a)
        .def("setContactResult", [](CRM& self, const CRM::KeyType& key, tc::ContactResult result) {
            return tc::ContactResult(self.setContactResult(key, std::move(result)));
        }, "key"_a, "result"_a)
        .def("setContactResult", [](CRM& self, const CRM::KeyType& key, const CRM::MappedType& results) {
            check_nonempty(results);
            return tc::ContactResult(self.setContactResult(key, results));
        }, "key"_a, "results"_a)
        .def("shrinkToFit", &CRM::shrinkToFit)
        .def("filter", [](CRM& self, const PyFilterFn& fn) { self.filter(to_filter_fn(fn)); }, "fn"_a,
             "Call `fn(key, results)` for every pair; what `results` holds when `fn` returns replaces the "
             "pair's results (clear it to drop them). `results` is a copy: one kept past the call no "
             "longer edits the map.")
        .def("addInterpolatedCollisionResults",
             [](CRM& self, CRM& sub_segment_results, Py_ssize_t sub_segment_index, Py_ssize_t sub_segment_last_index,
                const std::unordered_set<tcommon::LinkId>& active_link_ids, double segment_dt, bool discrete,
                const std::optional<PyFilterFn>& filter) {
                 self.addInterpolatedCollisionResults(sub_segment_results,
                                                      to_long(sub_segment_index, "sub_segment_index"),
                                                      to_long(sub_segment_last_index, "sub_segment_last_index"),
                                                      active_link_ids, segment_dt, discrete, to_filter_fn(filter));
             },
             "sub_segment_results"_a, "sub_segment_index"_a, "sub_segment_last_index"_a, "active_link_ids"_a,
             "segment_dt"_a, "discrete"_a, "filter"_a = nb::none());
    bind_value_equality(contact_result_map);

    // ========== ContactTrajectory{Substep,Step,}Results ==========
    // Returned by tesseract_environment.checkTrajectory. The std::stringstream summaries are
    // exposed as str.
    nb::class_<tc::ContactTrajectorySubstepResults>(m, "ContactTrajectorySubstepResults")
        .def(nb::init<>())
        .def(nb::init<int, const Eigen::VectorXd&, const Eigen::VectorXd&>(),
             "substep"_a, "start_state"_a, "end_state"_a)
        .def(nb::init<int, const Eigen::VectorXd&>(), "substep"_a, "state"_a)
        .def("__bool__", [](const tc::ContactTrajectorySubstepResults& self) { return static_cast<bool>(self); })
        .def("addContact", &tc::ContactTrajectorySubstepResults::addContact,
             "substep_number"_a, "start_substate"_a, "end_substate"_a, "new_contacts"_a)
        .def("numContacts", &tc::ContactTrajectorySubstepResults::numContacts)
        .def("worstCollision", &tc::ContactTrajectorySubstepResults::worstCollision)
        .def_rw("contacts", &tc::ContactTrajectorySubstepResults::contacts)
        .def_rw("substep", &tc::ContactTrajectorySubstepResults::substep)
        .def_rw("state0", &tc::ContactTrajectorySubstepResults::state0)
        .def_rw("state1", &tc::ContactTrajectorySubstepResults::state1);

    nb::class_<tc::ContactTrajectoryStepResults>(m, "ContactTrajectoryStepResults")
        .def(nb::init<>())
        .def(nb::init<int, const Eigen::VectorXd&, const Eigen::VectorXd&, int>(),
             "step_number"_a, "start_state"_a, "end_state"_a, "num_substeps"_a)
        .def(nb::init<int, const Eigen::VectorXd&>(), "step_number"_a, "state"_a)
        .def("__bool__", [](const tc::ContactTrajectoryStepResults& self) { return static_cast<bool>(self); })
        .def("addContact", &tc::ContactTrajectoryStepResults::addContact,
             "step_number"_a, "substep_number"_a, "num_substeps"_a, "start_state"_a, "end_state"_a,
             "start_substate"_a, "end_substate"_a, "contacts"_a)
        .def("resize", &tc::ContactTrajectoryStepResults::resize, "num_substeps"_a)
        .def("numSubsteps", &tc::ContactTrajectoryStepResults::numSubsteps)
        .def("numContacts", &tc::ContactTrajectoryStepResults::numContacts)
        .def("worstSubstep", &tc::ContactTrajectoryStepResults::worstSubstep)
        .def("worstCollision", &tc::ContactTrajectoryStepResults::worstCollision)
        .def("mostCollisionsSubstep", &tc::ContactTrajectoryStepResults::mostCollisionsSubstep)
        .def_rw("substeps", &tc::ContactTrajectoryStepResults::substeps)
        .def_rw("step", &tc::ContactTrajectoryStepResults::step)
        .def_rw("state0", &tc::ContactTrajectoryStepResults::state0)
        .def_rw("state1", &tc::ContactTrajectoryStepResults::state1)
        .def_rw("total_substeps", &tc::ContactTrajectoryStepResults::total_substeps);

    nb::class_<tc::ContactTrajectoryResults>(m, "ContactTrajectoryResults")
        .def(nb::init<>())
        .def(nb::init<std::vector<tcommon::JointId>>(), "j_ids"_a)
        .def(nb::init<std::vector<tcommon::JointId>, int>(), "j_ids"_a, "num_steps"_a)
        .def("__bool__", [](const tc::ContactTrajectoryResults& self) { return static_cast<bool>(self); })
        .def("addContact", &tc::ContactTrajectoryResults::addContact,
             "step_number"_a, "substep_number"_a, "num_substeps"_a, "start_state"_a, "end_state"_a,
             "start_substate"_a, "end_substate"_a, "contacts"_a)
        .def("resize", &tc::ContactTrajectoryResults::resize, "num_steps"_a)
        .def("numSteps", &tc::ContactTrajectoryResults::numSteps)
        .def("numContacts", &tc::ContactTrajectoryResults::numContacts)
        .def("worstStep", &tc::ContactTrajectoryResults::worstStep)
        .def("worstCollision", &tc::ContactTrajectoryResults::worstCollision)
        .def("mostCollisionsStep", &tc::ContactTrajectoryResults::mostCollisionsStep)
        .def("trajectoryCollisionResultsTable",
             [](const tc::ContactTrajectoryResults& self) { return self.trajectoryCollisionResultsTable().str(); })
        .def("collisionFrequencyPerLink",
             [](const tc::ContactTrajectoryResults& self) { return self.collisionFrequencyPerLink().str(); })
        .def("condensedSummary",
             [](const tc::ContactTrajectoryResults& self) { return self.condensedSummary().str(); })
        .def_rw("steps", &tc::ContactTrajectoryResults::steps)
        .def_rw("joint_ids", &tc::ContactTrajectoryResults::joint_ids, nb::rv_policy::copy)
        .def_rw("total_steps", &tc::ContactTrajectoryResults::total_steps);

    // ========== ContactResultValidator ==========
    nb::class_<tc::ContactResultValidator, PyContactResultValidator>(
        m, "ContactResultValidator",
        "Approves or rejects contact results: subclass and implement `__call__(result) -> bool`.")
        .def(nb::init<>())
        .def("__call__", &tc::ContactResultValidator::operator(), "result"_a);

    // ========== ContactRequest ==========
    // operator== compares is_valid by pointer: equal only while both hold the same validator.
    auto contact_request = nb::class_<tc::ContactRequest>(m, "ContactRequest", nb::type_slots(contact_request_slots))
        .def(nb::init<>())
        .def(nb::init<tc::ContactTestType>(), "type"_a)
        .def_rw("type", &tc::ContactRequest::type)
        .def_rw("calculate_penetration", &tc::ContactRequest::calculate_penetration)
        .def_rw("calculate_distance", &tc::ContactRequest::calculate_distance)
        .def_rw("contact_limit", &tc::ContactRequest::contact_limit)
        .def_prop_rw("is_valid",
            [](const tc::ContactRequest& self) -> std::optional<std::shared_ptr<const tc::ContactResultValidator>> {
                if (!self.is_valid) return std::nullopt;
                return self.is_valid;
            },
            [](tc::ContactRequest& self, std::shared_ptr<const tc::ContactResultValidator> v) {
                self.is_valid = std::move(v);
            },
            nb::for_setter(nb::arg("value").none()),
            "Validator called on each contact; return False to reject it. None disables validation.");
    bind_value_equality(contact_request);

    // ========== ContactManagerConfig ==========
    auto contact_manager_config = nb::class_<tc::ContactManagerConfig>(m, "ContactManagerConfig")
        .def(nb::init<>())
        .def(nb::init<double>(), "default_margin"_a)
        .def_prop_rw("default_margin",
            [](const tc::ContactManagerConfig& c) -> std::optional<double> { return c.default_margin; },
            [](tc::ContactManagerConfig& c, double v) { c.default_margin = v; })
        .def_rw("pair_margin_override_type", &tc::ContactManagerConfig::pair_margin_override_type)
        .def_rw("pair_margin_data", &tc::ContactManagerConfig::pair_margin_data)
        .def_rw("acm", &tc::ContactManagerConfig::acm)
        .def_rw("acm_override_type", &tc::ContactManagerConfig::acm_override_type)
        .def_rw("modify_object_enabled", &tc::ContactManagerConfig::modify_object_enabled, nb::rv_policy::copy)
        .def("incrementMargins", &tc::ContactManagerConfig::incrementMargins, "increment"_a)
        .def("scaleMargins", &tc::ContactManagerConfig::scaleMargins, "scale"_a)
        .def("validate", &tc::ContactManagerConfig::validate);
    bind_value_equality(contact_manager_config);

    // ========== CollisionCheckConfig ==========
    auto collision_check_config = nb::class_<tc::CollisionCheckConfig>(m, "CollisionCheckConfig")
        .def(nb::init<>())
        .def(nb::init<tc::ContactRequest, tc::CollisionEvaluatorType, double, tc::CollisionCheckProgramType,
                      tc::CollisionCheckExitType>(),
             "contact_request"_a = tc::ContactRequest(),
             "type"_a = tc::CollisionEvaluatorType::DISCRETE,
             "longest_valid_segment_length"_a = LONGEST_VALID_SEGMENT_LENGTH_DEFAULT,
             "check_program_mode"_a = tc::CollisionCheckProgramType::ALL,
             "exit_condition"_a = tc::CollisionCheckExitType::FIRST)
        .def_rw("contact_request", &tc::CollisionCheckConfig::contact_request)
        .def_rw("type", &tc::CollisionCheckConfig::type)
        .def_rw("longest_valid_segment_length", &tc::CollisionCheckConfig::longest_valid_segment_length)
        .def_rw("check_program_mode", &tc::CollisionCheckConfig::check_program_mode)
        .def_rw("exit_condition", &tc::CollisionCheckConfig::exit_condition);
    bind_value_equality(collision_check_config);

    // ========== CollisionObjectSpec ==========
    // One object of a batch add (types.h). `shapes` holds Geometry, never None (as addCollisionObject).
    nb::class_<tc::CollisionObjectSpec>(m, "CollisionObjectSpec",
        "A single collision object's definition, for addCollisionObjects.")
        .def(nb::init<>())
        .def("__init__",
             [](tc::CollisionObjectSpec* self, tcommon::LinkId id, int mask_id,
                const std::vector<std::shared_ptr<const tg::Geometry>>& shapes,
                tcommon::VectorIsometry3d shape_poses, bool enabled) {
                 new (self) tc::CollisionObjectSpec{
                     std::move(id), mask_id,
                     require_non_null(shapes, "CollisionObjectSpec", "shapes", "a Geometry"),
                     std::move(shape_poses), enabled};
             },
             "id"_a, "mask_id"_a, "shapes"_a, "shape_poses"_a, "enabled"_a = true)
        .def_rw("id", &tc::CollisionObjectSpec::id)
        .def_rw("mask_id", &tc::CollisionObjectSpec::mask_id)
        .def_rw("shapes", &tc::CollisionObjectSpec::shapes)
        .def_rw("shape_poses", &tc::CollisionObjectSpec::shape_poses)
        .def_rw("enabled", &tc::CollisionObjectSpec::enabled);

    // ========== DiscreteContactManager (abstract, expose key methods) ==========
    nb::class_<tc::DiscreteContactManager> discrete_contact_manager(m, "DiscreteContactManager");
    discrete_contact_manager
        .def("getName", &tc::DiscreteContactManager::getName)
        .def("hasCollisionObject", &tc::DiscreteContactManager::hasCollisionObject, "name"_a)
        .def("removeCollisionObject", &tc::DiscreteContactManager::removeCollisionObject, "name"_a)
        .def("enableCollisionObject", &tc::DiscreteContactManager::enableCollisionObject, "name"_a)
        .def("disableCollisionObject", &tc::DiscreteContactManager::disableCollisionObject, "name"_a)
        .def("isCollisionObjectEnabled", &tc::DiscreteContactManager::isCollisionObjectEnabled, "name"_a)
        .def("setCollisionObjectsTransform",
             [](tc::DiscreteContactManager& self, const tcommon::LinkId& id, const Eigen::Isometry3d& pose) {
                 self.setCollisionObjectsTransform(id, pose);
             }, "id"_a, "pose"_a)
        // Before the (ids, list[Isometry3d]) overload: nanobind tries overloads in order.
        .def("setCollisionObjectsTransform", &set_transform_stack<tc::DiscreteContactManager>, "ids"_a,
             "transforms"_a, SET_TRANSFORM_STACK_DOC)
        .def("setCollisionObjectsTransform",
             [](tc::DiscreteContactManager& self, const std::vector<tcommon::LinkId>& ids,
                const tcommon::VectorIsometry3d& poses) {
                 self.setCollisionObjectsTransform(ids, poses);
             }, "ids"_a, "poses"_a)
        // One map overload only: a second (std::map) one converts the same dicts and is never reached (gh-241)
        .def("setCollisionObjectsTransform",
             [](tc::DiscreteContactManager& self, const tcommon::LinkIdTransformMap& transforms) {
                 self.setCollisionObjectsTransform(transforms);
             }, "transforms"_a, nb::call_guard<nb::gil_scoped_release>())
        .def("getCollisionObjects", &tc::DiscreteContactManager::getCollisionObjects)
        .def("setActiveCollisionObjects",
             [](tc::DiscreteContactManager& self, const std::vector<tcommon::LinkId>& ids) {
                 self.setActiveCollisionObjects(ids);
             }, "ids"_a)
        .def("getActiveCollisionObjects", &tc::DiscreteContactManager::getActiveCollisionObjects)
        .def("setDefaultCollisionMargin", &tc::DiscreteContactManager::setDefaultCollisionMargin,
             "default_collision_margin"_a)
        .def("setCollisionMarginPair", &tc::DiscreteContactManager::setCollisionMarginPair,
             "name1"_a, "name2"_a, "collision_margin"_a)
        .def("setCollisionMarginData", &tc::DiscreteContactManager::setCollisionMarginData,
             "collision_margin_data"_a)
        .def("setCollisionMarginPairData", &tc::DiscreteContactManager::setCollisionMarginPairData,
             "pair_margin_data"_a,
             "override_type"_a = tcommon::CollisionMarginPairOverrideType::REPLACE)
        .def("incrementCollisionMargin", &tc::DiscreteContactManager::incrementCollisionMargin, "increment"_a)
        .def("setContactAllowedValidator", &tc::DiscreteContactManager::setContactAllowedValidator, "validator"_a)
        .def("getContactAllowedValidator", &tc::DiscreteContactManager::getContactAllowedValidator)
        .def("applyContactManagerConfig", &tc::DiscreteContactManager::applyContactManagerConfig, "config"_a)
        .def("getCollisionMarginData", &tc::DiscreteContactManager::getCollisionMarginData)
        .def("addCollisionObject",
             [](tc::DiscreteContactManager& self, const tcommon::LinkId& name, int mask_id,
                const std::vector<std::shared_ptr<const tg::Geometry>>& shapes,
                const tcommon::VectorIsometry3d& shape_poses, bool enabled) {
                 return self.addCollisionObject(
                     name, mask_id, require_non_null(shapes, "addCollisionObject", "shapes", "a Geometry"),
                     shape_poses, enabled);
             }, "name"_a, "mask_id"_a, "shapes"_a, "shape_poses"_a, "enabled"_a = true)
        .def("getCollisionObjectGeometries", &tc::DiscreteContactManager::getCollisionObjectGeometries, "name"_a)
        .def("getCollisionObjectGeometriesTransforms", &tc::DiscreteContactManager::getCollisionObjectGeometriesTransforms, "name"_a)
        // Release the GIL during the (broad+narrowphase) collision query so a
        // background worker thread can sweep a whole trajectory without blocking
        // the Python UI thread — mirrors the motion planners' solve() guards.
        .def("contactTest", &contact_test<tc::DiscreteContactManager>, "collisions"_a, "request"_a)
        .def("contactTest_each", &contact_test_each_binding, "ids"_a, "transforms"_a, "request"_a,
             nb::kw_only(), "threads"_a = 1, "full"_a = false, contact_test_each::CONTACT_TEST_EACH_DOC)
        .def("clone", [](const tc::DiscreteContactManager& self) { return self.clone(); },
             // gh-72: a clone runs the plugin library's code (its vtable lives there), so it keeps
             // the original, and through it whatever owns that library, alive.
             nb::keep_alive<0, 1>(), "An independent copy; it keeps this object alive (gh-72).");
    // After the single-object overloads: nanobind tries overloads in order, and a dict converts to
    // the batch (ids, state) overload's id set.
    bind_batch_collision_objects(discrete_contact_manager);

    // ========== ContactTestEach: contactTest_each with its workers and clones kept ==========
    // No tp_traverse / tp_clear (ContactRequest has them): the engine holds no Python object. Its
    // one reference, to the manager, is nanobind's keep_alive, which no slot can visit. A Python
    // object reachable from it (a validator) sits in the manager, which has no traverse either. A
    // validator that closes over the handle makes a cycle (handle -> manager -> validator ->
    // handle) that the collector cannot break; a traverse slot here could not break it either,
    // since the handle -> manager edge is keep_alive's. Such a cycle leaks; do not close over it.
    nb::class_<contact_test_each::Engine> contact_test_each_class(m, "ContactTestEach",
                                                                   contact_test_each::CONTACT_TEST_EACH_CLASS_DOC);
    contact_test_each_class
        .def("__init__",
             [](contact_test_each::Engine* self, const tc::DiscreteContactManager& manager,
                std::optional<long> threads, std::size_t retained_rows) {
                 // usable_cpus() is 0 where it is unknown: refused, not guessed; above THREADS_MAX
                 // (a machine with more CPUs than the cap) the default is the cap
                 const long usable = (std::min)(static_cast<long>(contact_test_each::usable_cpus()),
                                                contact_test_each::THREADS_MAX);
                 if (!threads && usable < 1)
                     throw contact_test_each::ThreadCountError(
                         "ContactTestEach: the usable CPU count is unknown; pass threads");
                 new (self) contact_test_each::Engine(
                     manager, checked_threads(threads.value_or(usable), "ContactTestEach"), retained_rows);
             },
             "manager"_a, nb::kw_only(), "threads"_a = nb::none(),
             "retained_rows"_a = contact_test_each::RETAINED_ROWS_PER_WORKER, nb::keep_alive<1, 2>())
        .def_prop_ro("threads", &contact_test_each::Engine::threads, "Worker threads of this handle.")
        .def_prop_ro("retained_rows", &contact_test_each::Engine::retained_rows,
                     "Rows a worker may hold in one call and keep reserved for the next.")
        .def("run",
             [](contact_test_each::Engine& self, const std::vector<tcommon::LinkId>& ids,
                const contact_test_each::TransformBatchIn& transforms, const tc::ContactRequest& request, bool full) {
                 const auto poses = checked_batch(ids, transforms, "ContactTestEach.run(ids, transforms)");
                 return run_batch(self, ids, { poses.data() }, transforms.shape(0), request, full);
             },
             "ids"_a, "transforms"_a, "request"_a, nb::kw_only(), "full"_a = false,
             contact_test_each::CONTACT_TEST_EACH_RUN_DOC)
        .def("_stats",
             [](const contact_test_each::Engine& self) {
                 // stats() waits for a running call, whose Python validator may need the GIL
                 contact_test_each::Stats stats;
                 bool pool_started = false;
                 {
                     nb::gil_scoped_release release;
                     stats = self.stats();
                     pool_started = self.pool_started();
                 }
                 nb::dict out;
                 out["clones_built"] = stats.clones_built;
                 out["clones_live"] = stats.clones_live;
                 out["scratch_growths"] = stats.scratch_growths;
                 out["workers_used"] = stats.workers_used;
                 out["pool_started"] = pool_started;
                 out["clone_ns"] = stats.clone_ns;
                 out["tests_ns"] = stats.tests_ns;
                 out["collect_ns"] = stats.collect_ns;
                 out["lane_finish_ns"] = stats.lane_finish_ns;
                 out["lane_busy_ns"] = stats.lane_busy_ns;
                 return out;
             },
             "Counters for the tests and the benchmark: clones built over the handle's life and live\n"
             "now; in the last run(), the growths of per-lane buffers, the lanes that ran a\n"
             "configuration, and per such lane the end of its last test and its time inside its chunks\n"
             "(lane_finish_ns, lane_busy_ns, from the start of the call); whether the handle's pool has\n"
             "started; the wall time of the last run()'s clones, built before its lanes start\n"
             "(clone_ns, 0 when it built none), of its contact tests and of its numbering and row\n"
             "copy (tests_ns, collect_ns).")
        .def("_set_schedule",
             [](contact_test_each::Engine& self, bool guided, std::size_t chunk) {
                 nb::gil_scoped_release release;  // waits for a running call, as _stats
                 self.set_schedule(guided ? contact_test_each::Schedule::GUIDED : contact_test_each::Schedule::DYNAMIC,
                                   chunk);
             },
             "guided"_a, "chunk"_a,
             "The claim policy of later run() calls, for the benchmark: `chunk` configurations per\n"
             "claim (dynamic), or max(chunk, remaining / (2 * threads)) (guided). The result does\n"
             "not depend on it.");
    contact_test_each_class.attr("chunk") = contact_test_each::CHUNK_CONFIGURATIONS;
    contact_test_each_class.attr("inline_below") = contact_test_each::INLINE_BELOW_CONFIGURATIONS;

    // ========== ContinuousContactManager (abstract, expose key methods) ==========
    // The three cast (start+end pose) overloads, each registered under two names below.
    auto cast_name = [](tc::ContinuousContactManager& self, const tcommon::LinkId& id,
                        const Eigen::Isometry3d& pose1, const Eigen::Isometry3d& pose2) {
        self.setCollisionObjectsTransform(id, pose1, pose2);
    };
    auto cast_names = [](tc::ContinuousContactManager& self, const std::vector<tcommon::LinkId>& ids,
                         const tcommon::VectorIsometry3d& pose1, const tcommon::VectorIsometry3d& pose2) {
        self.setCollisionObjectsTransform(ids, pose1, pose2);
    };
    auto cast_maps = [](tc::ContinuousContactManager& self, const tcommon::LinkIdTransformMap& pose1,
                        const tcommon::LinkIdTransformMap& pose2) {
        self.setCollisionObjectsTransform(pose1, pose2);
    };
    nb::class_<tc::ContinuousContactManager> continuous_contact_manager(m, "ContinuousContactManager");
    continuous_contact_manager
        .def("getName", &tc::ContinuousContactManager::getName)
        .def("hasCollisionObject", &tc::ContinuousContactManager::hasCollisionObject, "name"_a)
        .def("removeCollisionObject", &tc::ContinuousContactManager::removeCollisionObject, "name"_a)
        .def("enableCollisionObject", &tc::ContinuousContactManager::enableCollisionObject, "name"_a)
        .def("disableCollisionObject", &tc::ContinuousContactManager::disableCollisionObject, "name"_a)
        .def("isCollisionObjectEnabled", &tc::ContinuousContactManager::isCollisionObjectEnabled, "name"_a)
        .def("addCollisionObject",
             [](tc::ContinuousContactManager& self, const tcommon::LinkId& name, int mask_id,
                const std::vector<std::shared_ptr<const tg::Geometry>>& shapes,
                const tcommon::VectorIsometry3d& shape_poses, bool enabled) {
                 return self.addCollisionObject(
                     name, mask_id, require_non_null(shapes, "addCollisionObject", "shapes", "a Geometry"),
                     shape_poses, enabled);
             }, "name"_a, "mask_id"_a, "shapes"_a, "shape_poses"_a, "enabled"_a = true)
        .def("getCollisionObjectGeometries", &tc::ContinuousContactManager::getCollisionObjectGeometries, "name"_a)
        .def("getCollisionObjectGeometriesTransforms",
             &tc::ContinuousContactManager::getCollisionObjectGeometriesTransforms, "name"_a)
        // Static (single-pose) object transforms
        .def("setCollisionObjectsTransform",
             [](tc::ContinuousContactManager& self, const tcommon::LinkId& id, const Eigen::Isometry3d& pose) {
                 self.setCollisionObjectsTransform(id, pose);
             }, "id"_a, "pose"_a)
        // Before the (ids, list[Isometry3d]) overload: nanobind tries overloads in order.
        .def("setCollisionObjectsTransform", &set_transform_stack<tc::ContinuousContactManager>, "ids"_a,
             "transforms"_a, SET_TRANSFORM_STACK_DOC)
        .def("setCollisionObjectsTransform",
             [](tc::ContinuousContactManager& self, const std::vector<tcommon::LinkId>& ids,
                const tcommon::VectorIsometry3d& poses) {
                 self.setCollisionObjectsTransform(ids, poses);
             }, "ids"_a, "poses"_a)
        .def("setCollisionObjectsTransform",
             [](tc::ContinuousContactManager& self, const std::unordered_map<tcommon::LinkId, Eigen::Isometry3d>& transforms) {
                 const tcommon::LinkIdTransformMap tm(transforms.begin(), transforms.end());
                 self.setCollisionObjectsTransform(tm);
             }, "transforms"_a, nb::call_guard<nb::gil_scoped_release>())
        // Cast (moving, start+end pose) overloads, under the native name and under the Python-only
        // setCollisionObjectsTransformCast, which stays until its removal is approved separately.
        .def("setCollisionObjectsTransform", cast_name, "id"_a, "pose1"_a, "pose2"_a)
        .def("setCollisionObjectsTransform", cast_names, "ids"_a, "pose1"_a, "pose2"_a)
        .def("setCollisionObjectsTransform", cast_maps, "pose1"_a, "pose2"_a)
        .def("setCollisionObjectsTransform",
             [](tc::ContinuousContactManager& self, const std::vector<tcommon::LinkId>& ids,
                const tcommon::LinkIdTransformMap& state0, const tcommon::LinkIdTransformMap& state1) {
                 self.setCollisionObjectsTransform(ids, state0, state1);
             },
             "ids"_a, "state0"_a, "state1"_a,
             "Cast each id from `state0` to `state1`; raises IndexError, moving nothing, if either map lacks an id. "
             "An id both maps have and the manager does not hold is skipped, with no error.")
        .def("setCollisionObjectsTransform",
             [](tc::ContinuousContactManager& self, const std::unordered_set<tcommon::LinkId>& ids,
                const tcommon::LinkIdTransformMap& state0, const tcommon::LinkIdTransformMap& state1) {
                 self.setCollisionObjectsTransform(ids, state0, state1);
             },
             "ids"_a, "state0"_a, "state1"_a,
             "Cast each id from `state0` to `state1`; raises IndexError, moving nothing, if either map lacks an id. "
             "An id both maps have and the manager does not hold is skipped, with no error.")
        .def("setCollisionObjectsTransformCast", cast_name, "id"_a, "pose1"_a, "pose2"_a)
        .def("setCollisionObjectsTransformCast", cast_names, "ids"_a, "pose1"_a, "pose2"_a)
        .def("setCollisionObjectsTransformCast", cast_maps, "pose1"_a, "pose2"_a)
        .def("getCollisionObjects", &tc::ContinuousContactManager::getCollisionObjects)
        .def("setActiveCollisionObjects",
             [](tc::ContinuousContactManager& self, const std::vector<tcommon::LinkId>& ids) {
                 self.setActiveCollisionObjects(ids);
             }, "ids"_a)
        .def("getActiveCollisionObjects", &tc::ContinuousContactManager::getActiveCollisionObjects)
        .def("setCollisionMarginData", &tc::ContinuousContactManager::setCollisionMarginData,
             "collision_margin_data"_a)
        .def("getCollisionMarginData", &tc::ContinuousContactManager::getCollisionMarginData)
        .def("setDefaultCollisionMargin", &tc::ContinuousContactManager::setDefaultCollisionMargin,
             "default_collision_margin"_a)
        .def("setCollisionMarginPair", &tc::ContinuousContactManager::setCollisionMarginPair,
             "name1"_a, "name2"_a, "collision_margin"_a)
        .def("setCollisionMarginPairData", &tc::ContinuousContactManager::setCollisionMarginPairData,
             "pair_margin_data"_a,
             "override_type"_a = tcommon::CollisionMarginPairOverrideType::REPLACE)
        .def("incrementCollisionMargin", &tc::ContinuousContactManager::incrementCollisionMargin, "increment"_a)
        .def("setContactAllowedValidator", &tc::ContinuousContactManager::setContactAllowedValidator, "validator"_a)
        .def("getContactAllowedValidator", &tc::ContinuousContactManager::getContactAllowedValidator)
        .def("applyContactManagerConfig", &tc::ContinuousContactManager::applyContactManagerConfig, "config"_a)
        .def("contactTest", &contact_test<tc::ContinuousContactManager>, "collisions"_a, "request"_a)  // GIL released (see discrete contactTest above)
        .def("contactTest_each", &sweep_test_each_binding, "ids"_a, "starts"_a, "ends"_a, "request"_a,
             nb::kw_only(), "threads"_a = 1, contact_test_each::SWEEP_TEST_EACH_DOC)
        .def("clone", [](const tc::ContinuousContactManager& self) { return self.clone(); },
             // gh-72: a clone runs the plugin library's code (its vtable lives there), so it keeps
             // the original, and through it whatever owns that library, alive.
             nb::keep_alive<0, 1>(), "An independent copy; it keeps this object alive (gh-72).");
    // After the cast (pose1, pose2) overloads: a (dict, dict) call is the cast map overload.
    bind_batch_collision_objects(continuous_contact_manager);

    // ========== Narrowphase counters (narrowphase_stats.h) ==========
    // Thread-local totals that both engines' narrowphase sites increment; each call reads or resets
    // the calling thread's totals only. Value reads: the GIL is held (never released for a getter).
    nb::class_<tc::NarrowphaseStats>(m, "NarrowphaseStats",
                                     "Narrowphase totals on one thread since its last resetNarrowphaseStats().")
        .def_ro("leaf_tests", &tc::NarrowphaseStats::leaf_tests,
                "Narrowphase calls on one primitive (or its cast hull) against one mesh triangle.")
        .def_ro("primitive_tests", &tc::NarrowphaseStats::primitive_tests,
                "Narrowphase calls on two primitives, no triangle.")
        .def_ro("box_tests", &tc::NarrowphaseStats::box_tests,
                "Bounding-volume tests inside mesh hierarchies; counted per engine, not comparable across "
                "engines.");
    m.def("narrowphaseStats", &tc::narrowphaseStats,
          "A copy of the calling thread's narrowphase totals since its last resetNarrowphaseStats().");
    m.def("resetNarrowphaseStats", &tc::resetNarrowphaseStats,
          "Zero the calling thread's narrowphase totals; other threads' totals are unchanged.");

    // ========== Implicit SDF collision solver (implicit_sdf_collision_solver.h) ==========
    // `distance` / `gradient` may be Python callables; nanobind takes the GIL to call them, so
    // collideImplicitSDF releases it like contactTest. It solves on copies: Python can assign a
    // shape's members during the call, from a callback or another thread, which would destroy the
    // closures the solver is calling. The copies are made with the GIL held and declared before the
    // release, so they die after it is re-acquired (copying or dropping a Python callable needs it).
    nb::class_<tc::ImplicitSDFShape>(m, "ImplicitSDFShape",
        "Callback representation of a signed-distance shape in world coordinates.")
        .def(nb::init<>())
        .def_rw("distance", &tc::ImplicitSDFShape::distance,
                "Signed distance at a world point (negative inside)")
        .def_rw("gradient", &tc::ImplicitSDFShape::gradient, "Gradient of `distance` at a world point")
        .def_prop_rw(
            "aabb",
            [](const tc::ImplicitSDFShape& self) { return AabbCorners(self.aabb.min(), self.aabb.max()); },
            [](tc::ImplicitSDFShape& self, const AabbCorners& corners) {
                self.aabb = Eigen::AlignedBox3d(std::get<0>(corners), std::get<1>(corners));
            },
            "World axis-aligned bounds of the region searched for contacts, as (min, max)")
        .def("isValid", &tc::ImplicitSDFShape::isValid, "Whether the shape has all data the solver needs");

    nb::class_<tc::ImplicitSDFCollisionConfig>(m, "ImplicitSDFCollisionConfig",
        "Settings of the multi-start implicit SDF collision solver.")
        .def(nb::init<>())
        .def_rw("initial_sample_count", &tc::ImplicitSDFCollisionConfig::initial_sample_count)
        .def_rw("max_iterations", &tc::ImplicitSDFCollisionConfig::max_iterations)
        .def_rw("max_contacts", &tc::ImplicitSDFCollisionConfig::max_contacts)
        .def_rw("contact_margin", &tc::ImplicitSDFCollisionConfig::contact_margin)
        .def_rw("minimum_step", &tc::ImplicitSDFCollisionConfig::minimum_step)
        .def_rw("duplicate_tolerance", &tc::ImplicitSDFCollisionConfig::duplicate_tolerance);

    nb::class_<tc::ImplicitSDFContact>(m, "ImplicitSDFContact", "A contact between two implicit shapes.")
        .def(nb::init<>())
        .def_rw("distance", &tc::ImplicitSDFContact::distance)
        .def_rw("point", &tc::ImplicitSDFContact::point)
        .def_rw("normal", &tc::ImplicitSDFContact::normal)
        .def_rw("nearest_points", &tc::ImplicitSDFContact::nearest_points);

    m.def("collideImplicitSDF",
          [](const tc::ImplicitSDFShape& shape0, const tc::ImplicitSDFShape& shape1,
             const tc::ImplicitSDFCollisionConfig& config) {
              const tc::ImplicitSDFShape solved0 = shape0;
              const tc::ImplicitSDFShape solved1 = shape1;
              const tc::ImplicitSDFCollisionConfig solved_config = config;
              nb::gil_scoped_release release;
              return tc::collideImplicitSDF(solved0, solved1, solved_config);
          },
          "shape0"_a, "shape1"_a, "config"_a = tc::ImplicitSDFCollisionConfig{},
          "Contacts between two implicit shapes, within config.contact_margin.");
    // Upstream's SDF closures keep a reference to the geometry, which Python owns. Wrapping both
    // callables makes every copy hold it, also one taken out of the shape (`d = shape.distance`).
    // The last copy may die without the GIL: nanobind's shared_ptr deleter takes it to drop the
    // Python reference. An invalid shape's empty callables stay empty, so isValid() stays False.
    m.def("makeImplicitSDFShape",
          [](const std::shared_ptr<const tg::Geometry>& geometry, const Eigen::Isometry3d& pose) {
              tc::ImplicitSDFShape shape = tc::makeImplicitSDFShape(*geometry, pose);
              if (shape.distance) {
                  shape.distance = [geometry, inner = std::move(shape.distance)](const Eigen::Vector3d& point) {
                      return inner(point);
                  };
              }
              if (shape.gradient) {
                  shape.gradient = [geometry, inner = std::move(shape.gradient)](const Eigen::Vector3d& point) {
                      return inner(point);
                  };
              }
              return shape;
          },
          "geometry"_a, "pose"_a,
          "World-coordinate implicit shape of a box, sphere, cylinder, cone, capsule or SDF geometry; "
          "an invalid shape (isValid() False) for other geometry. The shape's callables keep the geometry alive.");

    // ========== ContactManagersPluginFactory ==========
    nb::exception<tc::ContactManagerCreationError>(m, "ContactManagerCreationError", PyExc_RuntimeError)
        .attr("__doc__") = "A configured contact manager factory was found but its create threw (including "
                           "validation of the plugin config against the factory's schema). The message names "
                           "the manager, the factory class and the original error. A factory that cannot be "
                           "found is not this error: creation returns None.";

    // Note: PluginLoader copy/move ctors aren't exported from library - cannot use nb::class_.
    // Use a wrapper struct with shared_ptr to avoid needing copy/move semantics.
    struct ContactManagersPluginFactoryWrapper {
        std::shared_ptr<tc::ContactManagersPluginFactory> ptr;

        ContactManagersPluginFactoryWrapper() : ptr(std::make_shared<tc::ContactManagersPluginFactory>()) {}
        // StrictPath (tesseract_nb.h): a `str` is always YAML content, never a path
        ContactManagersPluginFactoryWrapper(const tesseract_nb::StrictPath& config_path, const tcommon::ResourceLocator& locator)
            : ptr((require_located_file(config_path.value, locator),
                   std::make_shared<tc::ContactManagersPluginFactory>(config_path.value, locator))) {}
        ContactManagersPluginFactoryWrapper(const std::string& config, const tcommon::ResourceLocator& locator)
            : ptr(std::make_shared<tc::ContactManagersPluginFactory>(config, locator)) {}

        void addSearchPath(const std::string& path) { ptr->addSearchPath(path); }
        std::vector<std::string> getSearchPaths() const { return ptr->getSearchPaths(); }
        void clearSearchPaths() { ptr->clearSearchPaths(); }
        void addSearchLibrary(const std::string& lib) { ptr->addSearchLibrary(lib); }
        std::vector<std::string> getSearchLibraries() const { return ptr->getSearchLibraries(); }
        void clearSearchLibraries() { ptr->clearSearchLibraries(); }

        void addDiscreteContactManagerPlugin(const std::string& name, tcommon::PluginInfo info) {
            ptr->addDiscreteContactManagerPlugin(name, std::move(info));
        }
        tcommon::PluginInfoMap getDiscreteContactManagerPlugins() const { return ptr->getDiscreteContactManagerPlugins(); }
        // Upstream throws std::runtime_error for an unknown name; a name lookup that misses is a KeyError here.
        void removeDiscreteContactManagerPlugin(const std::string& name) {
            require_plugin(ptr->getDiscreteContactManagerPlugins(), "discrete", name);
            ptr->removeDiscreteContactManagerPlugin(name);
        }
        void setDefaultDiscreteContactManagerPlugin(const std::string& name) {
            require_plugin(ptr->getDiscreteContactManagerPlugins(), "discrete", name);
            ptr->setDefaultDiscreteContactManagerPlugin(name);
        }
        bool hasDiscreteContactManagerPlugins() const { return ptr->hasDiscreteContactManagerPlugins(); }
        std::string getDefaultDiscreteContactManagerPlugin() const { return ptr->getDefaultDiscreteContactManagerPlugin(); }

        void addContinuousContactManagerPlugin(const std::string& name, tcommon::PluginInfo info) {
            ptr->addContinuousContactManagerPlugin(name, std::move(info));
        }
        tcommon::PluginInfoMap getContinuousContactManagerPlugins() const { return ptr->getContinuousContactManagerPlugins(); }
        void removeContinuousContactManagerPlugin(const std::string& name) {
            require_plugin(ptr->getContinuousContactManagerPlugins(), "continuous", name);
            ptr->removeContinuousContactManagerPlugin(name);
        }
        void setDefaultContinuousContactManagerPlugin(const std::string& name) {
            require_plugin(ptr->getContinuousContactManagerPlugins(), "continuous", name);
            ptr->setDefaultContinuousContactManagerPlugin(name);
        }
        bool hasContinuousContactManagerPlugins() const { return ptr->hasContinuousContactManagerPlugins(); }
        std::string getDefaultContinuousContactManagerPlugin() const { return ptr->getDefaultContinuousContactManagerPlugin(); }

        std::unique_ptr<tc::DiscreteContactManager> createDiscreteContactManager(const std::string& name) const {
            return ptr->createDiscreteContactManager(name);
        }
        std::unique_ptr<tc::DiscreteContactManager>
        createDiscreteContactManager(const std::string& name, const tcommon::PluginInfo& info) const {
            return ptr->createDiscreteContactManager(name, info);
        }
        std::unique_ptr<tc::ContinuousContactManager> createContinuousContactManager(const std::string& name) const {
            return ptr->createContinuousContactManager(name);
        }
        std::unique_ptr<tc::ContinuousContactManager>
        createContinuousContactManager(const std::string& name, const tcommon::PluginInfo& info) const {
            return ptr->createContinuousContactManager(name, info);
        }

        // Same YAML as upstream saveConfig, which ignores a failed ofstream; here a failed open or
        // write raises OSError (FileNotFoundError for a missing directory).
        void saveConfig(const std::filesystem::path& file_path) const {
            errno = 0;
            std::ofstream fout(file_path);
            if (fout) fout << ptr->getConfig();
            if (fout) fout.close();
            if (!fout) {
                PyErr_SetFromErrnoWithFilename(PyExc_OSError, file_path.string().c_str());
                throw nb::python_error();
            }
        }
        // YAML::Node has no caster: the YAML document as str, like PluginInfo.config.
        std::string getConfig() const {
            YAML::Emitter out;
            out << ptr->getConfig();
            return out.c_str();
        }

    private:
        static void require_plugin(const tcommon::PluginInfoMap& plugins, const char* kind, const std::string& name) {
            if (plugins.find(name) == plugins.end())
                throw nb::key_error(("no " + std::string(kind) + " contact manager plugin '" + name + "'").c_str());
        }
    };

    using W = ContactManagersPluginFactoryWrapper;
    nb::class_<ContactManagersPluginFactoryWrapper>(m, "ContactManagersPluginFactory")
        .def(nb::init<>())
        .def(nb::init<const tesseract_nb::StrictPath&, const tcommon::ResourceLocator&>(), "config_path"_a, "locator"_a)
        .def(nb::init<const std::string&, const tcommon::ResourceLocator&>(), "config"_a, "locator"_a)
        .def("addSearchPath", &W::addSearchPath, "path"_a)
        .def("getSearchPaths", &W::getSearchPaths)
        .def("clearSearchPaths", &W::clearSearchPaths)
        .def("addSearchLibrary", &W::addSearchLibrary, "library_name"_a)
        .def("getSearchLibraries", &W::getSearchLibraries)
        .def("clearSearchLibraries", &W::clearSearchLibraries)
        .def("addDiscreteContactManagerPlugin", &W::addDiscreteContactManagerPlugin, "name"_a, "plugin_info"_a)
        .def("getDiscreteContactManagerPlugins", &W::getDiscreteContactManagerPlugins)
        .def("removeDiscreteContactManagerPlugin", &W::removeDiscreteContactManagerPlugin, "name"_a)
        .def("setDefaultDiscreteContactManagerPlugin", &W::setDefaultDiscreteContactManagerPlugin, "name"_a)
        .def("hasDiscreteContactManagerPlugins", &W::hasDiscreteContactManagerPlugins)
        .def("getDefaultDiscreteContactManagerPlugin", &W::getDefaultDiscreteContactManagerPlugin)
        .def("addContinuousContactManagerPlugin", &W::addContinuousContactManagerPlugin, "name"_a, "plugin_info"_a)
        .def("getContinuousContactManagerPlugins", &W::getContinuousContactManagerPlugins)
        .def("removeContinuousContactManagerPlugin", &W::removeContinuousContactManagerPlugin, "name"_a)
        .def("setDefaultContinuousContactManagerPlugin", &W::setDefaultContinuousContactManagerPlugin, "name"_a)
        .def("hasContinuousContactManagerPlugins", &W::hasContinuousContactManagerPlugins)
        .def("getDefaultContinuousContactManagerPlugin", &W::getDefaultContinuousContactManagerPlugin)
        // Managers run code from plugin libraries the factory's PluginLoader owns: keep the
        // factory alive as long as a manager lives (gh-72).
        .def("createDiscreteContactManager",
             nb::overload_cast<const std::string&>(&W::createDiscreteContactManager, nb::const_),
             "name"_a, nb::keep_alive<0, 1>())
        .def("createDiscreteContactManager",
             nb::overload_cast<const std::string&, const tcommon::PluginInfo&>(&W::createDiscreteContactManager,
                                                                              nb::const_),
             "name"_a, "plugin_info"_a, nb::keep_alive<0, 1>())
        .def("createContinuousContactManager",
             nb::overload_cast<const std::string&>(&W::createContinuousContactManager, nb::const_),
             "name"_a, nb::keep_alive<0, 1>())
        .def("createContinuousContactManager",
             nb::overload_cast<const std::string&, const tcommon::PluginInfo&>(&W::createContinuousContactManager,
                                                                              nb::const_),
             "name"_a, "plugin_info"_a, nb::keep_alive<0, 1>())
        .def("saveConfig", &W::saveConfig, "file_path"_a)
        .def("getConfig", &W::getConfig, "The factory configuration as a YAML document string.");

    // ========== Vertex scaling ==========
    nb::exception<InvalidVertexScalingError>(m, "InvalidVertexScalingError", PyExc_ValueError)
        .attr("__doc__") = "A centroid needs at least one vertex. Scaling inputs and results must be finite.";

    m.def(
        "scaleVertices",
        [](const VertexArray& vertices, const AxisValues& scale) {
            return scaled_vertices(vertices, nullptr, read_xyz(scale));
        },
        nb::arg("vertices").noconvert(), "scale"_a,
        "Scale (N, 3) float64 vertices in metres about their centroid, the arithmetic mean of the rows. "
        "The three dimensionless scale factors act along the vertex frame's axes and may be zero or negative. "
        "Strides must be whole elements. Return an independent C-contiguous float64 array of the same shape "
        "in the same frame, leaving all inputs unchanged. Raises InvalidVertexScalingError for an empty "
        "array or a non-finite input or result.");

    m.def(
        "scaleVertices",
        [](const VertexArray& vertices, const AxisValues& center, const AxisValues& scale) {
            const Eigen::Vector3d origin = read_xyz(center);
            return scaled_vertices(vertices, &origin, read_xyz(scale));
        },
        nb::arg("vertices").noconvert(), "center"_a, "scale"_a,
        "Scale (N, 3) float64 vertices about center, both in metres in the same frame. The three "
        "dimensionless scale factors act along that frame's axes and may be zero or negative. "
        "Strides must be whole elements. Empty (0, 3) arrays are valid. Return an independent C-contiguous float64 array "
        "of the same shape in the same frame, leaving all inputs unchanged. Raises InvalidVertexScalingError "
        "for a non-finite input or result.");

    // ========== Convex hulls ==========
    m.def(
        "makeConvexMesh",
        [](const tg::Mesh& mesh) { return tc::makeConvexMesh(mesh); }, "mesh"_a,
        "Create a ConvexMesh from a Mesh using bullet's convex hull algorithm.");

    nb::exception<ConvexHullError>(m, "ConvexHullError", PyExc_RuntimeError)
        .attr("__doc__") = "createConvexHull failed: Bullet could not apply the requested shrink.";

    // Out-param rule: (vertices, faces) are returned with the result n (face count).
    m.def(
        "createConvexHull",
        [](const tcommon::VectorVector3d& input, double shrink, double shrink_clamp) {
            tcommon::VectorVector3d vertices;
            Eigen::VectorXi faces;
            const int n = tc::createConvexHull(vertices, faces, input, shrink, shrink_clamp);
            if (n < 0)
                throw ConvexHullError("createConvexHull: Bullet convex hull computation failed (returned " +
                                      std::to_string(n) + ") for " + std::to_string(input.size()) +
                                      " input points with shrink=" + std::to_string(shrink) +
                                      ", shrink_clamp=" + std::to_string(shrink_clamp));
            return std::make_tuple(n, std::move(vertices), std::move(faces));
        },
        "input"_a, "shrink"_a = -1.0, "shrink_clamp"_a = -1.0,
        "Convex hull of a point set (Bullet). Returns (n_faces, vertices, faces); faces is a flat array of "
        "[count, i0, i1, ...] per face. shrink > 0 moves each face inwards by that amount; shrink_clamp > 0 "
        "caps it at shrink_clamp times the hull's inner radius. Raises ConvexHullError when the shrink "
        "cannot be applied.");

    // ========== Convex decomposition (V-HACD) ==========
    nb::exception<MalformedFacesError>(m, "MalformedFacesError", PyExc_ValueError)
        .attr("__doc__") = "A faces array has a count running past its end or an index outside the vertices.";
    nb::exception<NonTriangleFaceError>(m, "NonTriangleFaceError", PyExc_ValueError)
        .attr("__doc__") = "ConvexDecomposition.compute got a face that is not a triangle (count != 3).";

    nb::enum_<VHACD::FillMode>(m, "FillMode")
        .value("FLOOD_FILL", VHACD::FillMode::FLOOD_FILL)
        .value("SURFACE_ONLY", VHACD::FillMode::SURFACE_ONLY)
        .value("RAYCAST_FILL", VHACD::FillMode::RAYCAST_FILL);

    nb::class_<tc::VHACDParameters>(m, "VHACDParameters")
        .def(nb::init<>())
        .def_rw("max_convex_hulls", &tc::VHACDParameters::max_convex_hulls)
        .def_rw("resolution", &tc::VHACDParameters::resolution)
        .def_rw("minimum_volume_percent_error_allowed", &tc::VHACDParameters::minimum_volume_percent_error_allowed)
        .def_rw("max_recursion_depth", &tc::VHACDParameters::max_recursion_depth)
        .def_rw("shrinkwrap", &tc::VHACDParameters::shrinkwrap)
        .def_rw("fill_mode", &tc::VHACDParameters::fill_mode)
        .def_rw("max_num_vertices_per_ch", &tc::VHACDParameters::max_num_vertices_per_ch)
        .def_rw("async_ACD", &tc::VHACDParameters::async_ACD)
        .def_rw("min_edge_length", &tc::VHACDParameters::min_edge_length)
        .def_rw("find_best_plane", &tc::VHACDParameters::find_best_plane)
        .def("print", &tc::VHACDParameters::print, "Print the parameters to stdout.");

    // Abstract: no constructor. compute dispatches virtually to the concrete class. The GIL is
    // released only around the native call: arguments are converted and checked before it, the
    // ConvexMesh results converted after it.
    nb::class_<tc::ConvexDecomposition>(m, "ConvexDecomposition")
        .def(
            "compute",
            [](const tc::ConvexDecomposition& self, const tcommon::VectorVector3d& vertices,
               const Eigen::VectorXi& faces, bool verbose) {
                check_triangle_faces(vertices, faces);
                nb::gil_scoped_release release;
                return self.compute(vertices, faces, verbose);
            },
            "vertices"_a, "faces"_a, "verbose"_a = true,
            "Split a triangle mesh into convex hulls. faces is a flat array of [3, i0, i1, i2] per triangle. "
            "Raises NonTriangleFaceError for any other count, MalformedFacesError for a count running past "
            "the end or an index outside vertices.");

    nb::class_<tc::ConvexDecompositionVHACD, tc::ConvexDecomposition>(m, "ConvexDecompositionVHACD")
        .def(nb::init<>())
        .def(nb::init<const tc::VHACDParameters&>(), "params"_a);
}
