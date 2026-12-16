/**
 * @file command_language.cpp
 * @brief nanobind bindings for tesseract_command_language
 */

#include "tesseract_nb.h"
#include "python_gc.h"
#include <algorithm>
#include <limits>
#include <typeindex>
#include <boost/core/demangle.hpp>
#include <nanobind/stl/map.h>
#include <nanobind/stl/unique_ptr.h>
#include <nanobind/stl/set.h>
#include <nanobind/stl/function.h>

// tesseract_command_language - concrete types
#include <tesseract/command_language/joint_waypoint.h>
#include <tesseract/command_language/cartesian_waypoint.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/wait_instruction.h>
#include <tesseract/command_language/timer_instruction.h>
#include <tesseract/command_language/set_analog_instruction.h>
#include <tesseract/command_language/set_digital_instruction.h>
#include <tesseract/command_language/set_tool_instruction.h>
#include <tesseract/command_language/instruction_type.h>
#include <tesseract/common/profile.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/command_language/constants.h>
#include <tesseract/command_language/utils.h>

// tesseract_command_language - Poly types
#include <tesseract/command_language/poly/waypoint_poly.h>
#include <tesseract/command_language/poly/cartesian_waypoint_poly.h>
#include <tesseract/command_language/poly/joint_waypoint_poly.h>
#include <tesseract/command_language/poly/state_waypoint_poly.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/poly/instruction_poly.h>

// tesseract_common
#include <tesseract/common/manipulator_info.h>
#include <tesseract/common/joint_state.h>

namespace tp = tesseract::command_language;
namespace tc = tesseract::common;

// list.__getitem__/__delitem__ index: negative counts from the end; out of range raises IndexError.
static std::size_t normalize_index(Py_ssize_t i, std::size_t size) {
    const auto n = static_cast<Py_ssize_t>(size);
    const Py_ssize_t j = i < 0 ? i + n : i;
    if (j < 0 || j >= n)
        throw std::out_of_range("index " + std::to_string(i) + " out of range for size " + std::to_string(size));
    return static_cast<std::size_t>(j);
}

// list.insert index: negative counts from the end; out of range clamps to either end.
static std::size_t insert_index(Py_ssize_t i, std::size_t size) {
    const auto n = static_cast<Py_ssize_t>(size);
    const Py_ssize_t j = i < 0 ? i + n : i;
    return static_cast<std::size_t>(std::clamp<Py_ssize_t>(j, 0, n));
}

// A Poly's as*() asked for an alternative it does not hold. Upstream's as<T>() throws a bare
// std::runtime_error (with a stack trace in its message); the bindings check first.
struct PolyTypeError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// "tesseract::command_language::WaitInstruction" -> "WaitInstruction".
static std::string short_type_name(const std::type_index& type) {
    const std::string name = boost::core::demangle(type.name());
    const auto colon = name.rfind("::");
    return colon == std::string::npos ? name : name.substr(colon + 2);
}

// poly.as<T>() by reference, or PolyTypeError naming what the poly does hold.
template <typename T, typename Poly>
T& checked_as(Poly& poly, const char* caller) {
    if (poly.isNull())
        throw PolyTypeError(std::string(caller) + ": the poly is null, not a " + short_type_name(typeid(T)));
    if (poly.getType() != typeid(T))
        throw PolyTypeError(std::string(caller) + ": the poly holds a " + short_type_name(poly.getType()) +
                            ", not a " + short_type_name(typeid(T)));
    return poly.template as<T>();
}

// CompositeInstruction hands Python references into its std::vector<InstructionPoly>: `c[i]`,
// front/back/at, iteration, flatten, getFirst/Last*. A call that relocates or destroys an element
// while Python holds such a reference would leave it pointing at moved or freed memory, so it
// raises this instead, as bytearray raises BufferError when it would resize under an exported
// buffer (ContactResultVector does the same, collision.cpp).
struct InstructionHeldError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

template <typename T>
static bool held(const T& object) {
    return nb::find(object).is_valid();
}

// Python holds the element itself, or (for a destroyed element) anything inside it. An
// InstructionPoly keeps its instruction on the heap (a unique_ptr), so relocating the element
// moves only that pointer: a view of the instruction (as*Instruction, getFirstMoveInstruction)
// or of a child composite's elements survives relocation and dies only with the element. Every
// reference into an instruction (getWaypoint, asCartesianWaypoint, ...) keeps the wrapper of
// the object it came from alive (reference_internal), so finding the instruction-level wrappers
// covers the whole chain.
static bool instruction_held(const tp::InstructionPoly& instruction, bool deep) {
    if (held(instruction)) return true;
    if (!deep || instruction.isNull()) return false;
    if (instruction.isMoveInstruction()) return held(instruction.as<tp::MoveInstructionPoly>());
    if (instruction.isCompositeInstruction()) {
        const auto& composite = instruction.as<tp::CompositeInstruction>();
        if (held(composite)) return true;
        return std::any_of(composite.begin(), composite.end(),
                           [](const tp::InstructionPoly& child) { return instruction_held(child, true); });
    }
    if (tp::isWaitInstruction(instruction)) return held(instruction.as<tp::WaitInstruction>());
    if (tp::isTimerInstruction(instruction)) return held(instruction.as<tp::TimerInstruction>());
    if (tp::isSetAnalogInstruction(instruction)) return held(instruction.as<tp::SetAnalogInstruction>());
    if (tp::isSetDigitalInstruction(instruction)) return held(instruction.as<tp::SetDigitalInstruction>());
    if (tp::isSetToolInstruction(instruction)) return held(instruction.as<tp::SetToolInstruction>());
    return false;
}

// Raise InstructionHeldError if Python holds a reference that a change to elements
// [first, last) invalidates: the elements themselves when they only move (`deep` false), or
// anything inside them when they are destroyed (`deep` true). O(elements checked).
static void check_not_held(const tp::CompositeInstruction& self, std::size_t first, std::size_t last, bool deep,
                           const char* caller) {
    for (std::size_t i = first; i < last; ++i)
        if (instruction_held(self[i], deep))
            throw InstructionHeldError(std::string("CompositeInstruction.") + caller + ": element " +
                                       std::to_string(i) + (deep ? ", or a reference into it," : "") +
                                       " is still held by Python and would be " + (deep ? "destroyed" : "moved") +
                                       "; delete the reference first, or hold a copy (copy.copy)");
}

// One more element at `index`: a reallocation moves every element, otherwise the ones from
// `index` on shift by one. Python list.insert semantics for the index.
static void insert_checked(tp::CompositeInstruction& self, Py_ssize_t index, tp::InstructionPoly instruction,
                           const char* caller) {
    const std::size_t at = insert_index(index, self.size());
    check_not_held(self, self.size() == self.capacity() ? 0 : at, self.size(), false, caller);
    self.insert(self.begin() + static_cast<std::ptrdiff_t>(at), std::move(instruction));
}

static void push_back_checked(tp::CompositeInstruction& self, tp::InstructionPoly instruction) {
    insert_checked(self, static_cast<Py_ssize_t>(self.size()), std::move(instruction), "push_back");
}

// Erase elements [first, last): they are destroyed, the ones after them shift down.
static void erase_checked(tp::CompositeInstruction& self, std::size_t first, std::size_t last, const char* caller) {
    check_not_held(self, first, last, true, caller);
    check_not_held(self, last, self.size(), false, caller);
    self.erase(self.begin() + static_cast<std::ptrdiff_t>(first), self.begin() + static_cast<std::ptrdiff_t>(last));
}

// CompositeInstruction.insert for one alternative of InstructionPoly (rule poly-alternative-overloads).
template <typename T>
auto composite_insert() {
    return [](tp::CompositeInstruction& self, Py_ssize_t index, const T& instruction) {
        insert_checked(self, index, tp::InstructionPoly(instruction), "insert");
    };
}

// CompositeInstruction.push_back for one alternative of InstructionPoly.
template <typename T>
auto composite_push_back() {
    return [](tp::CompositeInstruction& self, const T& instruction) {
        push_back_checked(self, tp::InstructionPoly(instruction));
    };
}

// Iterates a CompositeInstruction by index, re-reading its size at each step as a list
// iterator does, so a push_back in the loop body is seen and never leaves it on freed memory.
struct CompositeInstructionIterator {
    nb::object composite;
    std::size_t index = 0;
};

// UserDataVariant -> Python. AnyPoly is bound in tesseract_task_composer, which this module does not import.
static nb::object user_data_to_python(const std::string& key, const tp::CompositeInstruction::UserDataVariant& value) {
    return std::visit([&key](const auto& v) -> nb::object {
        using V = std::decay_t<decltype(v)>;
        if constexpr (std::is_same_v<V, std::monostate>)
            return nb::none();
        else if constexpr (std::is_same_v<V, tc::AnyPoly>)
            throw nb::type_error(("CompositeInstruction.getUserData: key '" + key +
                                  "' holds an AnyPoly, which has no Python form in tesseract_command_language")
                                     .c_str());
        else
            return nb::cast(v);
    }, value);
}

// Python -> UserDataVariant. bool before int (bool is an int subclass); an int takes the first of
// int, long, std::size_t that holds it; a float is stored as double.
static tp::CompositeInstruction::UserDataVariant user_data_from_python(const std::string& key, nb::handle value) {
    if (value.is_none()) return std::monostate{};
    if (nb::isinstance<nb::bool_>(value)) return nb::cast<bool>(value);
    if (nb::isinstance<nb::int_>(value)) {
        int i;
        long l;
        std::size_t s;
        if (nb::try_cast(value, i)) return i;
        if (nb::try_cast(value, l)) return l;
        if (nb::try_cast(value, s)) return s;
        throw nb::type_error(("CompositeInstruction.setUserData: int value for key '" + key +
                              "' does not fit int, long or size_t")
                                 .c_str());
    }
    if (nb::isinstance<nb::float_>(value)) return nb::cast<double>(value);
    if (nb::isinstance<nb::str>(value)) return nb::cast<std::string>(value);
    throw nb::type_error(("CompositeInstruction.setUserData: value for key '" + key + "' has unsupported type " +
                          nb::cast<std::string>(nb::type_name(value.type())) +
                          "; expected None, bool, int, float or str")
                             .c_str());
}

// The five UUID members every instruction declares; the UUID is its canonical string (#262).
template <typename Class>
void bind_uuid(Class& cls) {
    using T = typename Class::Type;
    cls.def("getUUID", &T::getUUID)
        .def("setUUID", &T::setUUID, "uuid"_a)
        .def("regenerateUUID", &T::regenerateUUID)
        .def("getParentUUID", &T::getParentUUID)
        .def("setParentUUID", &T::setParentUUID, "uuid"_a);
}

// ========== ProfileDictionary: cyclic GC support (gh-530, python_gc.h) ==========
namespace {
// ProfileDictionary keeps its profiles protected
struct ProfileDictionaryAccess : tc::ProfileDictionary {
    static const auto& profiles(const tc::ProfileDictionary& dictionary) {
        return dictionary.*(&ProfileDictionaryAccess::profiles_);
    }
};

// Runs change() on the dictionary and destroys the profiles it drops only after it returned.
// Upstream destroys them with its mutex held, where a Python profile's __del__ that reads the
// dictionary waits for its own thread. It also keeps the GC, which that __del__ can start, from
// traversing the map while upstream is changing it.
template <class Change>
void change_profiles(const tc::ProfileDictionary& dictionary, const Change& change) {
    const auto before = dictionary.getAllProfileEntries();
    change();
}

// Reads the map without its mutex: every writer is a binding that holds the GIL, as the GC does,
// and planners, which run without it, only read. A profile under n names is one control block
// with one Python reference, reported once.
//
// The use count is not consulted: a planner copies a profile's pointer while it runs, so the count
// can rise between two traversals of one collection. It is not needed either. The bindings make a
// new block for every addProfile call and never copy a dictionary, and the planners drop their
// copies before solve returns; until then a reference to the dictionary that the GC does not see
// keeps the dictionary, and the profiles it reports, reachable.
int profile_dictionary_traverse(PyObject* self, visitproc visit, void* arg) {
    Py_VISIT(Py_TYPE(self));  // heap type
    const auto* dictionary = tesseract_nb::owned_instance<tc::ProfileDictionary>(self);
    if (dictionary == nullptr)
        return 0;
    std::vector<const tesseract_nb::PyOwner*> reported;
    for (const auto& ns : ProfileDictionaryAccess::profiles(*dictionary))
        for (const auto& key : ns.second)
            for (const auto& name : key.second) {
                const auto* owner = tesseract_nb::python_owner(name.second);
                if (owner == nullptr || std::find(reported.begin(), reported.end(), owner) != reported.end())
                    continue;
                reported.push_back(owner);
                Py_VISIT(owner->o);
            }
    return 0;
}

int profile_dictionary_clear(PyObject* self) {
    if (auto* dictionary = tesseract_nb::owned_instance<tc::ProfileDictionary>(self))
        change_profiles(*dictionary, [&] { dictionary->clear(); });
    return 0;
}

PyType_Slot profile_dictionary_slots[] = {
    { Py_tp_traverse, (void*)profile_dictionary_traverse },
    { Py_tp_clear, (void*)profile_dictionary_clear },
    { 0, nullptr },
};
}  // namespace

NB_MODULE(command_language, m) {
    m.doc() = "tesseract_command_language Python bindings";

    // ManipulatorInfo is used as a default argument value below — its type
    // must be registered before this module's defs are created.
    nb::module_::import_("tesseract_robotics.common._common");

    // ========== JointWaypoint ==========
    auto joint_waypoint = nb::class_<tp::JointWaypoint>(m, "JointWaypoint")
        .def(nb::init<>())
        .def(nb::init<std::vector<tesseract::common::JointId>, const Eigen::VectorXd&, bool>(),
             "joint_ids"_a, "position"_a, "is_constrained"_a = true)
        .def(nb::init<std::vector<tesseract::common::JointId>, const Eigen::VectorXd&, const Eigen::VectorXd&, const Eigen::VectorXd&>(),
             "joint_ids"_a, "position"_a, "lower_tol"_a, "upper_tol"_a)
        .def("setJointIds", &tp::JointWaypoint::setJointIds, "ids"_a)
        .def("getJointIds", [](const tp::JointWaypoint& self) { return self.getJointIds(); })
        .def("setPosition", &tp::JointWaypoint::setPosition, "position"_a)
        .def("getPosition", [](const tp::JointWaypoint& self) -> Eigen::VectorXd { return self.getPosition(); })
        .def("setUpperTolerance", &tp::JointWaypoint::setUpperTolerance, "upper_tol"_a)
        .def("getUpperTolerance", [](const tp::JointWaypoint& self) -> Eigen::VectorXd { return self.getUpperTolerance(); })
        .def("setLowerTolerance", &tp::JointWaypoint::setLowerTolerance, "lower_tol"_a)
        .def("getLowerTolerance", [](const tp::JointWaypoint& self) -> Eigen::VectorXd { return self.getLowerTolerance(); })
        .def("setIsConstrained", &tp::JointWaypoint::setIsConstrained, "value"_a)
        .def("isConstrained", &tp::JointWaypoint::isConstrained)
        .def("setName", &tp::JointWaypoint::setName, "name"_a)
        .def("getName", &tp::JointWaypoint::getName)
        .def("print", &tp::JointWaypoint::print, "prefix"_a = "");
    bind_value_equality(joint_waypoint);
    bind_copy(joint_waypoint);

    // ========== CartesianWaypoint ==========
    auto cartesian_waypoint = nb::class_<tp::CartesianWaypoint>(m, "CartesianWaypoint")
        .def(nb::init<>())
        .def(nb::init<const Eigen::Isometry3d&>(), "transform"_a)
        .def(nb::init<const Eigen::Isometry3d&, const Eigen::VectorXd&, const Eigen::VectorXd&>(),
             "transform"_a, "lower_tol"_a, "upper_tol"_a)
        .def("setTransform", &tp::CartesianWaypoint::setTransform, "transform"_a)
        .def("getTransform", [](const tp::CartesianWaypoint& self) -> Eigen::Isometry3d { return self.getTransform(); })
        .def("setUpperTolerance", &tp::CartesianWaypoint::setUpperTolerance, "upper_tol"_a)
        .def("getUpperTolerance", [](const tp::CartesianWaypoint& self) -> Eigen::VectorXd { return self.getUpperTolerance(); })
        .def("setLowerTolerance", &tp::CartesianWaypoint::setLowerTolerance, "lower_tol"_a)
        .def("getLowerTolerance", [](const tp::CartesianWaypoint& self) -> Eigen::VectorXd { return self.getLowerTolerance(); })
        .def("setSeed", &tp::CartesianWaypoint::setSeed, "seed"_a)
        .def("getSeed", [](const tp::CartesianWaypoint& self) { return self.getSeed(); })
        .def("setName", &tp::CartesianWaypoint::setName, "name"_a)
        .def("getName", &tp::CartesianWaypoint::getName)
        .def("print", &tp::CartesianWaypoint::print, "prefix"_a = "");
    bind_value_equality(cartesian_waypoint);
    bind_copy(cartesian_waypoint);

    // ========== StateWaypoint ==========
    auto state_waypoint = nb::class_<tp::StateWaypoint>(m, "StateWaypoint")
        .def(nb::init<>())
        .def(nb::init<std::vector<tesseract::common::JointId>, const Eigen::Ref<const Eigen::VectorXd>&>(),
             "joint_ids"_a, "position"_a)
        .def(nb::init<const std::vector<tesseract::common::JointId>&, const Eigen::VectorXd&, const Eigen::VectorXd&,
                      const Eigen::VectorXd&, double>(),
             "joint_ids"_a, "position"_a, "velocity"_a, "acceleration"_a, "time"_a)
        .def("setJointIds", &tp::StateWaypoint::setJointIds, "ids"_a)
        .def("getJointIds", [](const tp::StateWaypoint& self) { return self.getJointIds(); })
        .def("setPosition", &tp::StateWaypoint::setPosition, "position"_a)
        .def("getPosition", [](const tp::StateWaypoint& self) -> Eigen::VectorXd { return self.getPosition(); })
        .def("setVelocity", &tp::StateWaypoint::setVelocity, "velocity"_a)
        .def("getVelocity", [](const tp::StateWaypoint& self) -> Eigen::VectorXd { return self.getVelocity(); })
        .def("setAcceleration", &tp::StateWaypoint::setAcceleration, "acceleration"_a)
        .def("getAcceleration", [](const tp::StateWaypoint& self) -> Eigen::VectorXd { return self.getAcceleration(); })
        .def("setEffort", &tp::StateWaypoint::setEffort, "effort"_a)
        .def("getEffort", [](const tp::StateWaypoint& self) -> Eigen::VectorXd { return self.getEffort(); })
        .def("setTime", &tp::StateWaypoint::setTime, "time"_a)
        .def("getTime", &tp::StateWaypoint::getTime)
        .def("setName", &tp::StateWaypoint::setName, "name"_a)
        .def("getName", &tp::StateWaypoint::getName)
        .def("print", &tp::StateWaypoint::print, "prefix"_a = "");
    bind_value_equality(state_waypoint);
    bind_copy(state_waypoint);

    // ========== Constants ==========
    m.attr("DEFAULT_PROFILE_KEY") = std::string(tp::DEFAULT_PROFILE_KEY);

    // ========== MoveInstructionType enum ==========
    nb::enum_<tp::MoveInstructionType>(m, "MoveInstructionType")
        .value("LINEAR", tp::MoveInstructionType::LINEAR)
        .value("FREESPACE", tp::MoveInstructionType::FREESPACE)
        .value("CIRCULAR", tp::MoveInstructionType::CIRCULAR);

    // ========== CompositeInstructionOrder enum ==========
    nb::enum_<tp::CompositeInstructionOrder>(m, "CompositeInstructionOrder")
        .value("ORDERED", tp::CompositeInstructionOrder::ORDERED)
        .value("UNORDERED", tp::CompositeInstructionOrder::UNORDERED)
        .value("ORDERED_AND_REVERABLE", tp::CompositeInstructionOrder::ORDERED_AND_REVERABLE);

    // ========== WaypointPoly ==========
    // Typed Polys are declared before WaypointPoly is completed below, so its ctors and casts can name them.
    auto waypoint_poly = nb::class_<tp::WaypointPoly>(m, "WaypointPoly");
    auto cartesian_waypoint_poly = nb::class_<tp::CartesianWaypointPoly>(m, "CartesianWaypointPoly");
    auto joint_waypoint_poly = nb::class_<tp::JointWaypointPoly>(m, "JointWaypointPoly");
    auto state_waypoint_poly = nb::class_<tp::StateWaypointPoly>(m, "StateWaypointPoly");

    // One ctor per alternative: the typed Polys (WaypointInterface) and the concrete waypoints
    // (Cartesian/Joint/StateWaypointInterface).
    waypoint_poly
        .def(nb::init<>())
        .def(nb::init<const tp::CartesianWaypointPoly&>(), "waypoint"_a)
        .def(nb::init<const tp::JointWaypointPoly&>(), "waypoint"_a)
        .def(nb::init<const tp::StateWaypointPoly&>(), "waypoint"_a)
        .def(nb::init<const tp::CartesianWaypoint&>(), "waypoint"_a)
        .def(nb::init<const tp::JointWaypoint&>(), "waypoint"_a)
        .def(nb::init<const tp::StateWaypoint&>(), "waypoint"_a)
        .def("setName", &tp::WaypointPoly::setName, "name"_a)
        .def("getName", &tp::WaypointPoly::getName)
        .def("print", &tp::WaypointPoly::print, "prefix"_a = "")
        .def("isCartesianWaypoint", &tp::WaypointPoly::isCartesianWaypoint)
        .def("isJointWaypoint", &tp::WaypointPoly::isJointWaypoint)
        .def("isStateWaypoint", &tp::WaypointPoly::isStateWaypoint)
        .def("isNull", &tp::WaypointPoly::isNull)
        // By reference; a poly holding another alternative raises PolyTypeError.
        .def("asCartesianWaypoint", [](tp::WaypointPoly& self) -> tp::CartesianWaypointPoly& {
            return checked_as<tp::CartesianWaypointPoly>(self, "WaypointPoly.asCartesianWaypoint");
        }, nb::rv_policy::reference_internal, "The stored CartesianWaypointPoly, by reference.")
        .def("asJointWaypoint", [](tp::WaypointPoly& self) -> tp::JointWaypointPoly& {
            return checked_as<tp::JointWaypointPoly>(self, "WaypointPoly.asJointWaypoint");
        }, nb::rv_policy::reference_internal, "The stored JointWaypointPoly, by reference.")
        .def("asStateWaypoint", [](tp::WaypointPoly& self) -> tp::StateWaypointPoly& {
            return checked_as<tp::StateWaypointPoly>(self, "WaypointPoly.asStateWaypoint");
        }, nb::rv_policy::reference_internal, "The stored StateWaypointPoly, by reference.");
    bind_value_equality(waypoint_poly);
    bind_copy(waypoint_poly);

    // ========== CartesianWaypointPoly ==========
    // Not a subclass of WaypointPoly: upstream's typed Polys are their own type-erased classes
    // (WaypointPoly holds one); the shared members are bound on each.
    cartesian_waypoint_poly
        .def(nb::init<>())
        .def(nb::init<tp::CartesianWaypoint>(), "waypoint"_a)
        .def("getTransform", [](const tp::CartesianWaypointPoly& self) -> Eigen::Isometry3d {
            return self.getTransform();
        })
        .def("setTransform", &tp::CartesianWaypointPoly::setTransform, "transform"_a)
        .def("hasSeed", &tp::CartesianWaypointPoly::hasSeed)
        .def("getSeed", [](const tp::CartesianWaypointPoly& self) { return self.getSeed(); })
        .def("clearSeed", &tp::CartesianWaypointPoly::clearSeed)
        .def("setSeed", &tp::CartesianWaypointPoly::setSeed, "seed"_a)
        .def("setUpperTolerance", &tp::CartesianWaypointPoly::setUpperTolerance, "upper_tol"_a)
        .def("getUpperTolerance", [](const tp::CartesianWaypointPoly& self) -> Eigen::VectorXd {
            return self.getUpperTolerance();
        })
        .def("setLowerTolerance", &tp::CartesianWaypointPoly::setLowerTolerance, "lower_tol"_a)
        .def("getLowerTolerance", [](const tp::CartesianWaypointPoly& self) -> Eigen::VectorXd {
            return self.getLowerTolerance();
        })
        .def("isToleranced", &tp::CartesianWaypointPoly::isToleranced)
        .def("asCartesianWaypoint", [](tp::CartesianWaypointPoly& self) -> tp::CartesianWaypoint& {
            return checked_as<tp::CartesianWaypoint>(self, "CartesianWaypointPoly.asCartesianWaypoint");
        }, nb::rv_policy::reference_internal, "The stored CartesianWaypoint, by reference.")
        // Re-expose WaypointPoly methods
        .def("setName", &tp::CartesianWaypointPoly::setName, "name"_a)
        .def("getName", &tp::CartesianWaypointPoly::getName)
        .def("print", &tp::CartesianWaypointPoly::print, "prefix"_a = "")
        .def("isNull", &tp::CartesianWaypointPoly::isNull);
    bind_value_equality(cartesian_waypoint_poly);
    bind_copy(cartesian_waypoint_poly);

    // ========== JointWaypointPoly ==========
    joint_waypoint_poly
        .def(nb::init<>())
        .def(nb::init<tp::JointWaypoint>(), "waypoint"_a)
        .def("getJointIds", [](const tp::JointWaypointPoly& self) { return self.getJointIds(); })
        .def("setJointIds", &tp::JointWaypointPoly::setJointIds, "ids"_a)
        .def("getPosition", [](const tp::JointWaypointPoly& self) -> Eigen::VectorXd {
            return self.getPosition();
        })
        .def("setPosition", &tp::JointWaypointPoly::setPosition, "position"_a)
        .def("isConstrained", &tp::JointWaypointPoly::isConstrained)
        .def("setIsConstrained", &tp::JointWaypointPoly::setIsConstrained, "value"_a)
        .def("setUpperTolerance", &tp::JointWaypointPoly::setUpperTolerance, "upper_tol"_a)
        .def("getUpperTolerance", [](const tp::JointWaypointPoly& self) -> Eigen::VectorXd {
            return self.getUpperTolerance();
        })
        .def("setLowerTolerance", &tp::JointWaypointPoly::setLowerTolerance, "lower_tol"_a)
        .def("getLowerTolerance", [](const tp::JointWaypointPoly& self) -> Eigen::VectorXd {
            return self.getLowerTolerance();
        })
        .def("isToleranced", &tp::JointWaypointPoly::isToleranced)
        .def("asJointWaypoint", [](tp::JointWaypointPoly& self) -> tp::JointWaypoint& {
            return checked_as<tp::JointWaypoint>(self, "JointWaypointPoly.asJointWaypoint");
        }, nb::rv_policy::reference_internal, "The stored JointWaypoint, by reference.")
        // Re-expose WaypointPoly methods
        .def("setName", &tp::JointWaypointPoly::setName, "name"_a)
        .def("getName", &tp::JointWaypointPoly::getName)
        .def("print", &tp::JointWaypointPoly::print, "prefix"_a = "")
        .def("isNull", &tp::JointWaypointPoly::isNull);
    bind_value_equality(joint_waypoint_poly);
    bind_copy(joint_waypoint_poly);

    // ========== StateWaypointPoly ==========
    state_waypoint_poly
        .def(nb::init<>())
        .def(nb::init<tp::StateWaypoint>(), "waypoint"_a)
        .def("getJointIds", [](const tp::StateWaypointPoly& self) { return self.getJointIds(); })
        .def("setJointIds", &tp::StateWaypointPoly::setJointIds, "ids"_a)
        .def("getPosition", [](const tp::StateWaypointPoly& self) -> Eigen::VectorXd {
            return self.getPosition();
        })
        .def("setPosition", &tp::StateWaypointPoly::setPosition, "position"_a)
        .def("getVelocity", [](const tp::StateWaypointPoly& self) -> Eigen::VectorXd {
            return self.getVelocity();
        })
        .def("setVelocity", &tp::StateWaypointPoly::setVelocity, "velocity"_a)
        .def("getAcceleration", [](const tp::StateWaypointPoly& self) -> Eigen::VectorXd {
            return self.getAcceleration();
        })
        .def("setAcceleration", &tp::StateWaypointPoly::setAcceleration, "acceleration"_a)
        .def("getEffort", [](const tp::StateWaypointPoly& self) -> Eigen::VectorXd {
            return self.getEffort();
        })
        .def("setEffort", &tp::StateWaypointPoly::setEffort, "effort"_a)
        .def("getTime", &tp::StateWaypointPoly::getTime)
        .def("setTime", &tp::StateWaypointPoly::setTime, "time"_a)
        // Re-expose WaypointPoly methods
        .def("setName", &tp::StateWaypointPoly::setName, "name"_a)
        .def("getName", &tp::StateWaypointPoly::getName)
        .def("print", &tp::StateWaypointPoly::print, "prefix"_a = "")
        .def("isNull", &tp::StateWaypointPoly::isNull)
        .def("asStateWaypoint", [](tp::StateWaypointPoly& self) -> tp::StateWaypoint& {
            return checked_as<tp::StateWaypoint>(self, "StateWaypointPoly.asStateWaypoint");
        }, nb::rv_policy::reference_internal, "The stored StateWaypoint, by reference.");
    bind_value_equality(state_waypoint_poly);
    bind_copy(state_waypoint_poly);

    // ========== InstructionPoly ==========
    auto instruction_poly = nb::class_<tp::InstructionPoly>(m, "InstructionPoly")
        .def(nb::init<>())
        .def(nb::init<const tp::MoveInstructionPoly&>(), "instruction"_a)
        .def(nb::init<const tp::MoveInstruction&>(), "instruction"_a)
        .def(nb::init<const tp::CompositeInstruction&>(), "instruction"_a)
        .def(nb::init<const tp::WaitInstruction&>(), "instruction"_a)
        .def(nb::init<const tp::TimerInstruction&>(), "instruction"_a)
        .def(nb::init<const tp::SetAnalogInstruction&>(), "instruction"_a)
        .def(nb::init<const tp::SetDigitalInstruction&>(), "instruction"_a)
        .def(nb::init<const tp::SetToolInstruction&>(), "instruction"_a)
        .def("getDescription", &tp::InstructionPoly::getDescription)
        .def("setDescription", &tp::InstructionPoly::setDescription, "description"_a)
        .def("print", &tp::InstructionPoly::print, "prefix"_a = "")
        .def("isCompositeInstruction", &tp::InstructionPoly::isCompositeInstruction)
        .def("isMoveInstruction", &tp::InstructionPoly::isMoveInstruction)
        .def("isWaitInstruction", &tp::isWaitInstruction)
        .def("isTimerInstruction", &tp::isTimerInstruction)
        .def("isSetAnalogInstruction", &tp::isSetAnalogInstruction)
        .def("isSetDigitalInstruction", &tp::isSetDigitalInstruction)
        .def("isSetToolInstruction", &tp::isSetToolInstruction)
        .def("isNull", &tp::InstructionPoly::isNull)
        // Views: each returns the instruction this poly holds, by reference, so
        // `prog[0].asMoveInstruction().setWaypoint(wp)` edits the program. A poly holding another
        // alternative raises PolyTypeError.
        .def("asMoveInstruction", [](tp::InstructionPoly& self) -> tp::MoveInstructionPoly& {
            return checked_as<tp::MoveInstructionPoly>(self, "InstructionPoly.asMoveInstruction");
        }, nb::rv_policy::reference_internal, "The stored MoveInstructionPoly, by reference.")
        .def("asCompositeInstruction", [](tp::InstructionPoly& self) -> tp::CompositeInstruction& {
            return checked_as<tp::CompositeInstruction>(self, "InstructionPoly.asCompositeInstruction");
        }, nb::rv_policy::reference_internal, "The stored CompositeInstruction, by reference.")
        .def("asWaitInstruction", [](tp::InstructionPoly& self) -> tp::WaitInstruction& {
            return checked_as<tp::WaitInstruction>(self, "InstructionPoly.asWaitInstruction");
        }, nb::rv_policy::reference_internal, "The stored WaitInstruction, by reference.")
        .def("asTimerInstruction", [](tp::InstructionPoly& self) -> tp::TimerInstruction& {
            return checked_as<tp::TimerInstruction>(self, "InstructionPoly.asTimerInstruction");
        }, nb::rv_policy::reference_internal, "The stored TimerInstruction, by reference.")
        .def("asSetAnalogInstruction", [](tp::InstructionPoly& self) -> tp::SetAnalogInstruction& {
            return checked_as<tp::SetAnalogInstruction>(self, "InstructionPoly.asSetAnalogInstruction");
        }, nb::rv_policy::reference_internal, "The stored SetAnalogInstruction, by reference.")
        .def("asSetDigitalInstruction", [](tp::InstructionPoly& self) -> tp::SetDigitalInstruction& {
            return checked_as<tp::SetDigitalInstruction>(self, "InstructionPoly.asSetDigitalInstruction");
        }, nb::rv_policy::reference_internal, "The stored SetDigitalInstruction, by reference.")
        .def("asSetToolInstruction", [](tp::InstructionPoly& self) -> tp::SetToolInstruction& {
            return checked_as<tp::SetToolInstruction>(self, "InstructionPoly.asSetToolInstruction");
        }, nb::rv_policy::reference_internal, "The stored SetToolInstruction, by reference.");
    bind_value_equality(instruction_poly);
    bind_copy(instruction_poly);
    bind_uuid(instruction_poly);

    // ========== MoveInstructionPoly ==========
    // Not a subclass of InstructionPoly: upstream's MoveInstructionPoly is its own type-erased class
    // (InstructionPoly holds one); the shared members are bound on each.
    auto move_instruction_poly = nb::class_<tp::MoveInstructionPoly>(m, "MoveInstructionPoly")
        .def(nb::init<>())
        .def(nb::init<const tp::MoveInstruction&>(), "instruction"_a)
        .def("getWaypoint", [](tp::MoveInstructionPoly& self) -> tp::WaypointPoly& {
            return self.getWaypoint();
        }, nb::rv_policy::reference_internal)
        .def("setWaypoint", [](tp::MoveInstructionPoly& self, const tp::CartesianWaypointPoly& wp) {
            self.getWaypoint() = wp;
        }, "waypoint"_a, "Set waypoint from CartesianWaypointPoly")
        .def("setWaypoint", [](tp::MoveInstructionPoly& self, const tp::JointWaypointPoly& wp) {
            self.getWaypoint() = wp;
        }, "waypoint"_a, "Set waypoint from JointWaypointPoly")
        .def("setWaypoint", [](tp::MoveInstructionPoly& self, const tp::StateWaypointPoly& wp) {
            self.getWaypoint() = wp;
        }, "waypoint"_a, "Set waypoint from StateWaypointPoly")
        .def("getMoveType", &tp::MoveInstructionPoly::getMoveType)
        .def("setMoveType", &tp::MoveInstructionPoly::setMoveType, "move_type"_a)
        .def("getProfile", &tp::MoveInstructionPoly::getProfile, "ns"_a = "")
        .def("setProfile", &tp::MoveInstructionPoly::setProfile, "profile"_a)
        .def("getPathProfile", &tp::MoveInstructionPoly::getPathProfile, "ns"_a = "")
        .def("setPathProfile", &tp::MoveInstructionPoly::setPathProfile, "profile"_a)
        .def("setProfileOverrides", &tp::MoveInstructionPoly::setProfileOverrides, "profile_overrides"_a)
        .def("getProfileOverrides", [](const tp::MoveInstructionPoly& self) -> tp::ProfileOverrides {
            return self.getProfileOverrides();
        }, "A copy of the namespace -> profile overrides.")
        .def("setPathProfileOverrides", &tp::MoveInstructionPoly::setPathProfileOverrides, "profile_overrides"_a)
        .def("getPathProfileOverrides", [](const tp::MoveInstructionPoly& self) -> tp::ProfileOverrides {
            return self.getPathProfileOverrides();
        }, "A copy of the namespace -> path profile overrides.")
        .def("createCartesianWaypoint", &tp::MoveInstructionPoly::createCartesianWaypoint)
        .def("createJointWaypoint", &tp::MoveInstructionPoly::createJointWaypoint)
        .def("createStateWaypoint", &tp::MoveInstructionPoly::createStateWaypoint)
        .def("createChild", &tp::MoveInstructionPoly::createChild,
             "A copy whose parent UUID is this instruction's UUID, with a new UUID of its own.")
        .def("isChild", &tp::MoveInstructionPoly::isChild, "True if the parent UUID is not nil.")
        .def("isLinear", &tp::MoveInstructionPoly::isLinear)
        .def("isFreespace", &tp::MoveInstructionPoly::isFreespace)
        .def("isCircular", &tp::MoveInstructionPoly::isCircular)
        .def("getManipulatorInfo", [](const tp::MoveInstructionPoly& self) {
            return self.getManipulatorInfo();
        })
        .def("setManipulatorInfo", &tp::MoveInstructionPoly::setManipulatorInfo, "info"_a)
        // Re-expose InstructionPoly-like methods
        .def("getDescription", &tp::MoveInstructionPoly::getDescription)
        .def("setDescription", &tp::MoveInstructionPoly::setDescription, "description"_a)
        .def("print", &tp::MoveInstructionPoly::print, "prefix"_a = "")
        .def("isNull", &tp::MoveInstructionPoly::isNull)
        .def("asMoveInstruction", [](tp::MoveInstructionPoly& self) -> tp::MoveInstruction& {
            return checked_as<tp::MoveInstruction>(self, "MoveInstructionPoly.asMoveInstruction");
        }, nb::rv_policy::reference_internal, "The stored MoveInstruction, by reference.");
    bind_value_equality(move_instruction_poly);
    bind_copy(move_instruction_poly);
    bind_uuid(move_instruction_poly);

    // ========== MoveInstruction ==========
    // The C++ ctors take a WaypointPoly; the per-type overloads name what callers pass
    // (rule poly-alternative-overloads). Without a path profile, C++ sets it to `profile`
    // for LINEAR/CIRCULAR moves and leaves it empty for FREESPACE.
    auto move_instruction = nb::class_<tp::MoveInstruction>(m, "MoveInstruction")
        .def(nb::init<tp::WaypointPoly, tp::MoveInstructionType, std::string, tc::ManipulatorInfo>(),
             "waypoint"_a, "type"_a, "profile"_a = std::string(tp::DEFAULT_PROFILE_KEY),
             "manipulator_info"_a = tc::ManipulatorInfo())
        .def(nb::init<tp::CartesianWaypointPoly, tp::MoveInstructionType, std::string, tc::ManipulatorInfo>(),
             "waypoint"_a, "type"_a, "profile"_a = std::string(tp::DEFAULT_PROFILE_KEY),
             "manipulator_info"_a = tc::ManipulatorInfo())
        .def(nb::init<tp::JointWaypointPoly, tp::MoveInstructionType, std::string, tc::ManipulatorInfo>(),
             "waypoint"_a, "type"_a, "profile"_a = std::string(tp::DEFAULT_PROFILE_KEY),
             "manipulator_info"_a = tc::ManipulatorInfo())
        .def(nb::init<tp::StateWaypointPoly, tp::MoveInstructionType, std::string, tc::ManipulatorInfo>(),
             "waypoint"_a, "type"_a, "profile"_a = std::string(tp::DEFAULT_PROFILE_KEY),
             "manipulator_info"_a = tc::ManipulatorInfo())
        .def(nb::init<tp::WaypointPoly, tp::MoveInstructionType, std::string, std::string, tc::ManipulatorInfo>(),
             "waypoint"_a, "type"_a, "profile"_a, "path_profile"_a, "manipulator_info"_a = tc::ManipulatorInfo())
        .def(nb::init<tp::CartesianWaypointPoly, tp::MoveInstructionType, std::string, std::string,
                      tc::ManipulatorInfo>(),
             "waypoint"_a, "type"_a, "profile"_a, "path_profile"_a, "manipulator_info"_a = tc::ManipulatorInfo())
        .def(nb::init<tp::JointWaypointPoly, tp::MoveInstructionType, std::string, std::string,
                      tc::ManipulatorInfo>(),
             "waypoint"_a, "type"_a, "profile"_a, "path_profile"_a, "manipulator_info"_a = tc::ManipulatorInfo())
        .def(nb::init<tp::StateWaypointPoly, tp::MoveInstructionType, std::string, std::string,
                      tc::ManipulatorInfo>(),
             "waypoint"_a, "type"_a, "profile"_a, "path_profile"_a, "manipulator_info"_a = tc::ManipulatorInfo())
        .def("getWaypoint", [](tp::MoveInstruction& self) -> tp::WaypointPoly& {
            return self.getWaypoint();
        }, nb::rv_policy::reference_internal)
        .def("setWaypoint", [](tp::MoveInstruction& self, const tp::CartesianWaypointPoly& wp) {
            self.getWaypoint() = wp;
        }, "waypoint"_a)
        .def("setWaypoint", [](tp::MoveInstruction& self, const tp::JointWaypointPoly& wp) {
            self.getWaypoint() = wp;
        }, "waypoint"_a)
        .def("setWaypoint", [](tp::MoveInstruction& self, const tp::StateWaypointPoly& wp) {
            self.getWaypoint() = wp;
        }, "waypoint"_a)
        .def("getMoveType", &tp::MoveInstruction::getMoveType)
        .def("setMoveType", &tp::MoveInstruction::setMoveType, "move_type"_a)
        .def("getProfile", &tp::MoveInstruction::getProfile, "ns"_a = "")
        .def("setProfile", &tp::MoveInstruction::setProfile, "profile"_a)
        .def("getPathProfile", &tp::MoveInstruction::getPathProfile, "ns"_a = "")
        .def("setPathProfile", &tp::MoveInstruction::setPathProfile, "profile"_a)
        .def("setProfileOverrides", &tp::MoveInstruction::setProfileOverrides, "profile_overrides"_a)
        .def("getProfileOverrides", [](const tp::MoveInstruction& self) -> tp::ProfileOverrides {
            return self.getProfileOverrides();
        }, "A copy of the namespace -> profile overrides.")
        .def("setPathProfileOverrides", &tp::MoveInstruction::setPathProfileOverrides, "profile_overrides"_a)
        .def("getPathProfileOverrides", [](const tp::MoveInstruction& self) -> tp::ProfileOverrides {
            return self.getPathProfileOverrides();
        }, "A copy of the namespace -> path profile overrides.")
        .def("createCartesianWaypoint", &tp::MoveInstruction::createCartesianWaypoint)
        .def("createJointWaypoint", &tp::MoveInstruction::createJointWaypoint)
        .def("createStateWaypoint", &tp::MoveInstruction::createStateWaypoint)
        .def("getManipulatorInfo", [](const tp::MoveInstruction& self) {
            return self.getManipulatorInfo();
        })
        .def("setManipulatorInfo", &tp::MoveInstruction::setManipulatorInfo, "info"_a)
        .def("print", &tp::MoveInstruction::print, "prefix"_a = "")
        .def("getDescription", &tp::MoveInstruction::getDescription)
        .def("setDescription", &tp::MoveInstruction::setDescription, "description"_a);
    bind_value_equality(move_instruction);
    bind_copy(move_instruction);
    bind_uuid(move_instruction);

    // ========== WaitInstructionType ==========
    nb::enum_<tp::WaitInstructionType>(m, "WaitInstructionType")
        .value("TIME", tp::WaitInstructionType::TIME)
        .value("DIGITAL_INPUT_HIGH", tp::WaitInstructionType::DIGITAL_INPUT_HIGH)
        .value("DIGITAL_INPUT_LOW", tp::WaitInstructionType::DIGITAL_INPUT_LOW)
        .value("DIGITAL_OUTPUT_HIGH", tp::WaitInstructionType::DIGITAL_OUTPUT_HIGH)
        .value("DIGITAL_OUTPUT_LOW", tp::WaitInstructionType::DIGITAL_OUTPUT_LOW);

    // ========== WaitInstruction ==========
    auto wait_instruction = nb::class_<tp::WaitInstruction>(m, "WaitInstruction")
        .def(nb::init<double>(), "time"_a, "Construct a TIME-mode wait of `time` seconds.")
        .def(nb::init<tp::WaitInstructionType, int>(), "type"_a, "io"_a,
             "Construct a digital-IO wait. `type` is one of the DIGITAL_* modes; `io` is the IO index.")
        .def("getWaitType", &tp::WaitInstruction::getWaitType)
        .def("setWaitType", &tp::WaitInstruction::setWaitType, "type"_a)
        .def("getWaitTime", &tp::WaitInstruction::getWaitTime)
        .def("setWaitTime", &tp::WaitInstruction::setWaitTime, "time"_a)
        .def("getWaitIO", &tp::WaitInstruction::getWaitIO)
        .def("setWaitIO", &tp::WaitInstruction::setWaitIO, "io"_a)
        .def("getDescription", &tp::WaitInstruction::getDescription)
        .def("setDescription", &tp::WaitInstruction::setDescription, "description"_a)
        .def("print", &tp::WaitInstruction::print, "prefix"_a = "");
    bind_value_equality(wait_instruction);
    bind_copy(wait_instruction);
    bind_uuid(wait_instruction);

    // ========== TimerInstructionType ==========
    nb::enum_<tp::TimerInstructionType>(m, "TimerInstructionType")
        .value("DIGITAL_OUTPUT_HIGH", tp::TimerInstructionType::DIGITAL_OUTPUT_HIGH)
        .value("DIGITAL_OUTPUT_LOW", tp::TimerInstructionType::DIGITAL_OUTPUT_LOW);

    // ========== TimerInstruction ==========
    auto timer_instruction = nb::class_<tp::TimerInstruction>(m, "TimerInstruction")
        .def(nb::init<tp::TimerInstructionType, double, int>(), "type"_a, "time"_a, "io"_a,
             "Construct a timer that, after `time` seconds, drives digital output `io` HIGH or LOW per `type`.")
        .def("getTimerType", &tp::TimerInstruction::getTimerType)
        .def("setTimerType", &tp::TimerInstruction::setTimerType, "type"_a)
        .def("getTimerTime", &tp::TimerInstruction::getTimerTime)
        .def("setTimerTime", &tp::TimerInstruction::setTimerTime, "time"_a)
        .def("getTimerIO", &tp::TimerInstruction::getTimerIO)
        .def("setTimerIO", &tp::TimerInstruction::setTimerIO, "io"_a)
        .def("getDescription", &tp::TimerInstruction::getDescription)
        .def("setDescription", &tp::TimerInstruction::setDescription, "description"_a)
        .def("print", &tp::TimerInstruction::print, "prefix"_a = "");
    bind_value_equality(timer_instruction);
    bind_copy(timer_instruction);
    bind_uuid(timer_instruction);

    // ========== SetAnalogInstruction ==========
    auto set_analog_instruction = nb::class_<tp::SetAnalogInstruction>(m, "SetAnalogInstruction")
        .def(nb::init<std::string, int, double>(), "key"_a, "index"_a, "value"_a,
             "Set analog channel identified by (key, index) to `value`.")
        .def("getKey", &tp::SetAnalogInstruction::getKey)
        .def("getIndex", &tp::SetAnalogInstruction::getIndex)
        .def("getValue", &tp::SetAnalogInstruction::getValue)
        .def("getDescription", &tp::SetAnalogInstruction::getDescription)
        .def("setDescription", &tp::SetAnalogInstruction::setDescription, "description"_a)
        .def("print", &tp::SetAnalogInstruction::print, "prefix"_a = "");
    bind_value_equality(set_analog_instruction);
    bind_copy(set_analog_instruction);
    bind_uuid(set_analog_instruction);

    // ========== SetDigitalInstruction ==========
    auto set_digital_instruction = nb::class_<tp::SetDigitalInstruction>(m, "SetDigitalInstruction")
        .def(nb::init<std::string, int, bool>(), "key"_a, "index"_a, "value"_a,
             "Set digital channel identified by (key, index) to `value`.")
        .def("getKey", &tp::SetDigitalInstruction::getKey)
        .def("getIndex", &tp::SetDigitalInstruction::getIndex)
        .def("getValue", &tp::SetDigitalInstruction::getValue)
        .def("getDescription", &tp::SetDigitalInstruction::getDescription)
        .def("setDescription", &tp::SetDigitalInstruction::setDescription, "description"_a)
        .def("print", &tp::SetDigitalInstruction::print, "prefix"_a = "");
    bind_value_equality(set_digital_instruction);
    bind_copy(set_digital_instruction);
    bind_uuid(set_digital_instruction);

    // ========== SetToolInstruction ==========
    auto set_tool_instruction = nb::class_<tp::SetToolInstruction>(m, "SetToolInstruction")
        .def(nb::init<int>(), "tool_id"_a, "Activate the tool with the given ID.")
        .def("getTool", &tp::SetToolInstruction::getTool)
        .def("getDescription", &tp::SetToolInstruction::getDescription)
        .def("setDescription", &tp::SetToolInstruction::setDescription, "description"_a)
        .def("print", &tp::SetToolInstruction::print, "prefix"_a = "");
    bind_value_equality(set_tool_instruction);
    bind_copy(set_tool_instruction);
    bind_uuid(set_tool_instruction);

    // ========== CompositeInstruction iterator ==========
    nb::class_<CompositeInstructionIterator>(m, "CompositeInstructionIterator")
        .def("__iter__", [](nb::handle self) { return nb::borrow(self); })
        .def("__next__", [](CompositeInstructionIterator& it) {
            auto& composite = nb::cast<tp::CompositeInstruction&>(it.composite);
            if (it.index >= composite.size()) throw nb::stop_iteration();
            return nb::cast(&composite[it.index++], nb::rv_policy::reference_internal, it.composite);
        }, nb::sig("def __next__(self) -> InstructionPoly"));

    nb::exception<PolyTypeError>(m, "PolyTypeError", PyExc_TypeError)
        .attr("__doc__") = "A Poly's as*() asked for an alternative it does not hold (or the Poly is null).";
    nb::exception<InstructionHeldError>(m, "InstructionHeldError", PyExc_BufferError)
        .attr("__doc__") = "A CompositeInstruction call would move or destroy an element while Python holds a "
                           "reference to it, or into it (`x = c[i]`, `c.getFirstMoveInstruction()`).";

    // ========== CompositeInstruction ==========
    auto composite_instruction = nb::class_<tp::CompositeInstruction>(m, "CompositeInstruction")
        .def(nb::init<>())
        .def(nb::init<std::string>(), "profile"_a)
        // Full C++ ctor — e.g. raster transition composites need order=UNORDERED
        .def(nb::init<std::string, tesseract::common::ManipulatorInfo, tp::CompositeInstructionOrder>(),
             "profile"_a, "manipulator_info"_a = tesseract::common::ManipulatorInfo(),
             "order"_a = tp::CompositeInstructionOrder::ORDERED)
        .def("getOrder", &tp::CompositeInstruction::getOrder)
        .def("getDescription", &tp::CompositeInstruction::getDescription)
        .def("setDescription", &tp::CompositeInstruction::setDescription, "description"_a)
        .def("print", &tp::CompositeInstruction::print, "prefix"_a = "")
        .def("getProfile", &tp::CompositeInstruction::getProfile, "ns"_a = "")
        .def("setProfile", &tp::CompositeInstruction::setProfile, "profile"_a)
        .def("setProfileOverrides", &tp::CompositeInstruction::setProfileOverrides, "profile_overrides"_a)
        .def("getProfileOverrides", [](const tp::CompositeInstruction& self) -> tp::ProfileOverrides {
            return self.getProfileOverrides();
        }, "A copy of the namespace -> profile overrides.")
        .def("getUserData", [](const tp::CompositeInstruction& self) {
            nb::dict out;
            for (const auto& [key, value] : self.getUserData())
                out[nb::cast(key)] = user_data_to_python(key, value);
            return out;
        }, nb::sig("def getUserData(self) -> dict[str, None | bool | int | float | str]"),
           "A copy of the user data.\n\n"
           "C++ int, long and size_t values all read back as int; float and double as float. An AnyPoly "
           "value raises TypeError: AnyPoly is bound in tesseract_task_composer.")
        .def("setUserData", [](tp::CompositeInstruction& self, const nb::dict& data) {
            tp::CompositeInstruction::UserData user_data;
            for (const auto& [key, value] : data) {
                if (!nb::isinstance<nb::str>(key))
                    throw nb::type_error("CompositeInstruction.setUserData: keys must be str");
                const auto k = nb::cast<std::string>(key);
                user_data[k] = user_data_from_python(k, value);
            }
            self.getUserData() = std::move(user_data);
        }, "data"_a, nb::sig("def setUserData(self, data: dict[str, None | bool | int | float | str]) -> None"),
           "Replace the user data.\n\n"
           "None is stored as std::monostate, bool as bool, float as double, str as std::string. An int is "
           "stored as the first of int, long and size_t that holds it, so a C++ size_t written as a small "
           "value reads back as int. Any other value raises TypeError and leaves the user data unchanged.")
        .def("getManipulatorInfo", [](const tp::CompositeInstruction& self) {
            return self.getManipulatorInfo();
        })
        .def("setManipulatorInfo", &tp::CompositeInstruction::setManipulatorInfo, "info"_a)
        .def("getInstructions", [](const tp::CompositeInstruction& self) { return self.getInstructions(); },
             "A copy of the instructions, as a list; index the composite (`c[i]`) for a reference.")
        .def("setInstructions", [](tp::CompositeInstruction& self, std::vector<tp::InstructionPoly> instructions) {
            check_not_held(self, 0, self.size(), true, "setInstructions");
            self.setInstructions(std::move(instructions));
        }, "instructions"_a, "Replace every instruction; raises InstructionHeldError while one is held.")
        // Per-type push_back overloads exist primarily for static type-checkers:
        // nb::implicitly_convertible<T, InstructionPoly> handles dispatch at runtime,
        // but stub generators emit each .def with its declared signature, so without
        // explicit overloads, a callsite like `composite.push_back(MoveInstructionPoly(...))`
        // would type-check as an error even though it works at runtime.
        .def("push_back", composite_push_back<tp::InstructionPoly>(), "instruction"_a,
             "Append a copy; raises InstructionHeldError, before appending, when the append would "
             "reallocate while an element is held.")
        .def("push_back", composite_push_back<tp::MoveInstructionPoly>(), "instruction"_a)
        .def("push_back", composite_push_back<tp::MoveInstruction>(), "instruction"_a)
        .def("push_back", composite_push_back<tp::CompositeInstruction>(), "instruction"_a)
        .def("push_back", composite_push_back<tp::WaitInstruction>(), "instruction"_a)
        .def("push_back", composite_push_back<tp::TimerInstruction>(), "instruction"_a)
        .def("push_back", composite_push_back<tp::SetAnalogInstruction>(), "instruction"_a)
        .def("push_back", composite_push_back<tp::SetDigitalInstruction>(), "instruction"_a)
        .def("push_back", composite_push_back<tp::SetToolInstruction>(), "instruction"_a)
        // list.insert form: the index becomes an iterator. One overload per alternative, as push_back.
        .def("insert", composite_insert<tp::InstructionPoly>(), "index"_a, "instruction"_a,
             "Insert a copy before `index` (list.insert semantics); raises InstructionHeldError while "
             "an element it would move is held.")
        .def("insert", composite_insert<tp::MoveInstructionPoly>(), "index"_a, "instruction"_a)
        .def("insert", composite_insert<tp::MoveInstruction>(), "index"_a, "instruction"_a)
        .def("insert", composite_insert<tp::CompositeInstruction>(), "index"_a, "instruction"_a)
        .def("insert", composite_insert<tp::WaitInstruction>(), "index"_a, "instruction"_a)
        .def("insert", composite_insert<tp::TimerInstruction>(), "index"_a, "instruction"_a)
        .def("insert", composite_insert<tp::SetAnalogInstruction>(), "index"_a, "instruction"_a)
        .def("insert", composite_insert<tp::SetDigitalInstruction>(), "index"_a, "instruction"_a)
        .def("insert", composite_insert<tp::SetToolInstruction>(), "index"_a, "instruction"_a)
        // erase, in its Python form.
        .def("__delitem__", [](tp::CompositeInstruction& self, Py_ssize_t i) {
            const std::size_t j = normalize_index(i, self.size());
            erase_checked(self, j, j + 1, "__delitem__");
        }, "index"_a,
           "Erase one element; raises InstructionHeldError while it, a reference into it, or an "
           "element after it is held.")
        .def("__delitem__", [](tp::CompositeInstruction& self, const nb::slice& slice) {
            const auto [start, stop, step, length] = slice.compute(self.size());
            if (length == 0) return;
            if (step == 1) {
                const auto first = static_cast<std::size_t>(start);
                erase_checked(self, first, first + length, "__delitem__");
                return;
            }
            // Check every erased element (deep) and every element that shifts, before erasing
            // anything; then erase from the back, so the indices still to erase stay valid.
            std::vector<std::size_t> indices;
            for (std::size_t k = 0; k < length; ++k)
                indices.push_back(static_cast<std::size_t>(start + static_cast<Py_ssize_t>(k) * step));
            std::sort(indices.begin(), indices.end());
            for (const std::size_t j : indices) check_not_held(self, j, j + 1, true, "__delitem__");
            check_not_held(self, indices.front(), self.size(), false, "__delitem__");
            for (auto it = indices.rbegin(); it != indices.rend(); ++it)
                self.erase(self.begin() + static_cast<std::ptrdiff_t>(*it));
        }, "slice"_a)
        .def("size", &tp::CompositeInstruction::size)
        .def("empty", &tp::CompositeInstruction::empty)
        .def("clear", [](tp::CompositeInstruction& self) {
            check_not_held(self, 0, self.size(), true, "clear");
            self.clear();
        }, "Remove every element; raises InstructionHeldError while one, or a reference into one, is held.")
        .def("max_size", &tp::CompositeInstruction::max_size)
        .def("reserve", [](tp::CompositeInstruction& self, std::size_t n) {
            if (n > self.capacity()) check_not_held(self, 0, self.size(), false, "reserve");
            self.reserve(n);
        }, "n"_a, "Grow the capacity to at least `n`; raises InstructionHeldError when that reallocates "
                  "while an element is held.")
        .def("capacity", &tp::CompositeInstruction::capacity)
        .def("shrink_to_fit", [](tp::CompositeInstruction& self) {
            if (self.capacity() != self.size()) check_not_held(self, 0, self.size(), false, "shrink_to_fit");
            self.shrink_to_fit();
        }, "Release unused capacity; raises InstructionHeldError when that may reallocate while an "
           "element is held.")
        // front/back/pop_back on an empty std::vector are undefined behaviour: check first.
        .def("front", [](tp::CompositeInstruction& self) -> tp::InstructionPoly& {
            if (self.empty()) throw std::out_of_range("CompositeInstruction.front: empty composite");
            return self.front();
        }, nb::rv_policy::reference_internal, "The first element, by reference.")
        .def("back", [](tp::CompositeInstruction& self) -> tp::InstructionPoly& {
            if (self.empty()) throw std::out_of_range("CompositeInstruction.back: empty composite");
            return self.back();
        }, nb::rv_policy::reference_internal, "The last element, by reference.")
        .def("at", nb::overload_cast<tp::CompositeInstruction::size_type>(&tp::CompositeInstruction::at),
             "n"_a, nb::rv_policy::reference_internal, "Element `n`, by reference; IndexError when out of range.")
        .def("pop_back", [](tp::CompositeInstruction& self) {
            if (self.empty()) throw std::out_of_range("CompositeInstruction.pop_back: empty composite");
            erase_checked(self, self.size() - 1, self.size(), "pop_back");
        }, "Remove the last element; raises InstructionHeldError while it, or a reference into it, is held.")
        // Traversal into child composites. Instructions come back by reference into this
        // composite, which they keep alive. A filter is called as filter(instruction, parent).
        .def("flatten", [](tp::CompositeInstruction& self, const tp::flattenFilterFn& filter) {
            const nb::handle parent = nb::find(&self);
            nb::typed<nb::list, tp::InstructionPoly> out;
            for (const auto& ref : self.flatten(filter))
                out.append(nb::cast(&ref.get(), nb::rv_policy::reference_internal, parent));
            return out;
        }, "filter"_a = nb::none(),
           "Every leaf instruction, descending into child composites, that `filter` accepts (all if None).")
        .def("getFirstMoveInstruction",
             nb::overload_cast<>(&tp::CompositeInstruction::getFirstMoveInstruction),
             nb::rv_policy::reference_internal, "The first move instruction, descending into children, or None.")
        .def("getLastMoveInstruction",
             nb::overload_cast<>(&tp::CompositeInstruction::getLastMoveInstruction),
             nb::rv_policy::reference_internal, "The last move instruction, descending into children, or None.")
        .def("getMoveInstructionCount", &tp::CompositeInstruction::getMoveInstructionCount)
        .def("getFirstInstruction",
             nb::overload_cast<const tp::locateFilterFn&, bool>(&tp::CompositeInstruction::getFirstInstruction),
             "locate_filter"_a = nb::none(), "process_child_composites"_a = true,
             nb::rv_policy::reference_internal, "The first instruction `locate_filter` accepts, or None.")
        .def("getLastInstruction",
             nb::overload_cast<const tp::locateFilterFn&, bool>(&tp::CompositeInstruction::getLastInstruction),
             "locate_filter"_a = nb::none(), "process_child_composites"_a = true,
             nb::rv_policy::reference_internal, "The last instruction `locate_filter` accepts, or None.")
        .def("getInstructionCount", &tp::CompositeInstruction::getInstructionCount,
             "locate_filter"_a = nb::none(), "process_child_composites"_a = true)
        .def("__len__", &tp::CompositeInstruction::size)
        .def("__getitem__", [](tp::CompositeInstruction& self, Py_ssize_t i) -> tp::InstructionPoly& {
            return self[normalize_index(i, self.size())];
        }, nb::rv_policy::reference_internal,
           "Element `i` (negative counts from the end), by reference: edits write through. While it is "
           "held, calls that would move or destroy it raise InstructionHeldError.")
        .def("__iter__", [](nb::handle self) {
            return CompositeInstructionIterator{ nb::borrow(self), 0 };
        }, nb::sig("def __iter__(self) -> collections.abc.Iterator[InstructionPoly]"),
           "Iterate the elements by reference, by index as a list iterator does.");
    bind_value_equality(composite_instruction);
    bind_copy(composite_instruction);
    bind_uuid(composite_instruction);

    m.def("moveFilter", &tp::moveFilter, "instruction"_a, "composite"_a,
          "Filter for flatten/getFirstInstruction/...: True for a move instruction.");

    // ========== Profile (base class) ==========
    nb::class_<tc::Profile>(m, "Profile")
        .def(nb::init<>())
        .def(nb::init<std::size_t>(), "key"_a)
        .def("getKey", &tc::Profile::getKey);

    // ========== ProfileDictionary ==========
    // Note: key is std::size_t (a type hash); Python gets it from the static X.createKey() (#273)
    // Every method that can drop a profile goes through change_profiles.
    nb::class_<tc::ProfileDictionary>(m, "ProfileDictionary", nb::type_slots(profile_dictionary_slots))
        .def(nb::init<>())
        .def("addProfile", [](tc::ProfileDictionary& self, const std::string& ns, const std::string& profile_name,
                              const tc::Profile::ConstPtr& profile) {
            change_profiles(self, [&] { self.addProfile(ns, profile_name, profile); });
        }, "ns"_a, "profile_name"_a, "profile"_a)
        .def("addProfile", [](tc::ProfileDictionary& self, const std::string& ns,
                              const std::vector<std::string>& profile_names, const tc::Profile::ConstPtr& profile) {
            change_profiles(self, [&] { self.addProfile(ns, profile_names, profile); });
        }, "ns"_a, "profile_names"_a, "profile"_a, "Add one profile under each of `profile_names`.")
        .def("hasProfile", &tc::ProfileDictionary::hasProfile, "key"_a, "ns"_a, "profile_name"_a)
        .def("getProfile", [](const tc::ProfileDictionary& self, std::size_t key, const std::string& ns, const std::string& profile_name) {
            return self.getProfile(key, ns, profile_name);
        }, "key"_a, "ns"_a, "profile_name"_a)
        .def("removeProfile", [](tc::ProfileDictionary& self, std::size_t key, const std::string& ns,
                                 const std::string& profile_name) {
            change_profiles(self, [&] { self.removeProfile(key, ns, profile_name); });
        }, "key"_a, "ns"_a, "profile_name"_a)
        .def("hasProfileEntry", &tc::ProfileDictionary::hasProfileEntry, "key"_a, "ns"_a)
        .def("removeProfileEntry", [](tc::ProfileDictionary& self, std::size_t key, const std::string& ns) {
            change_profiles(self, [&] { self.removeProfileEntry(key, ns); });
        }, "key"_a, "ns"_a)
        .def("getProfileEntry", &tc::ProfileDictionary::getProfileEntry, "key"_a, "ns"_a,
             "Profile name -> profile for `key` in `ns`. A copy of the map; the profiles are shared.")
        .def("getAllProfileEntries", &tc::ProfileDictionary::getAllProfileEntries,
             "ns -> key -> profile name -> profile. A copy of the maps; the profiles are shared.")
        .def("clear", [](tc::ProfileDictionary& self) { change_profiles(self, [&] { self.clear(); }); });

    // ========== utils.h ==========
    // WaypointPoly forms only: upstream deletes the template siblings so a typed waypoint is never
    // converted to a temporary WaypointPoly. No WaypointPoly implicit conversion is registered, so
    // the in-place functions edit the object Python passes (e.g. move.getWaypoint()).
    m.def("toJointTrajectory", nb::overload_cast<const tp::InstructionPoly&>(&tp::toJointTrajectory),
          "instruction"_a, "The joint states of every move instruction, descending into child composites.");
    m.def("toJointTrajectory", nb::overload_cast<const tp::CompositeInstruction&>(&tp::toJointTrajectory),
          "composite_instructions"_a,
          "The joint states of every move instruction, descending into child composites.");
    m.def("getJointPosition", [](const tp::WaypointPoly& waypoint) -> Eigen::VectorXd {
        return tp::getJointPosition(waypoint);
    }, "waypoint"_a, "The joint position of a joint or state waypoint; raises for a Cartesian waypoint.");
    m.def("getJointPosition", [](const std::vector<tesseract::common::JointId>& joint_ids, const tp::WaypointPoly& waypoint) {
        return tp::getJointPosition(joint_ids, waypoint);
    }, "joint_ids"_a, "waypoint"_a, "The joint position ordered by `joint_ids`.");
    m.def("getJointIds", [](const tp::WaypointPoly& waypoint) { return tp::getJointIds(waypoint); },
          "waypoint"_a, "The joint ids of a joint or state waypoint; raises for a Cartesian waypoint.");
    m.def("formatJointPosition", [](const std::vector<tesseract::common::JointId>& joint_ids, tp::WaypointPoly& waypoint) {
        return tp::formatJointPosition(joint_ids, waypoint);
    }, "joint_ids"_a, "waypoint"_a, "Reorder `waypoint` in place to `joint_ids`; True if it was reordered.");
    m.def("checkJointPositionFormat", &tp::checkJointPositionFormat, "joint_ids"_a, "waypoint"_a,
          "True if the waypoint's joints are ordered as `joint_ids`.");
    m.def("setJointPosition", [](tp::WaypointPoly& waypoint, const Eigen::Ref<const Eigen::VectorXd>& position) {
        return tp::setJointPosition(waypoint, position);
    }, "waypoint"_a, "position"_a, "Set the joint position in place; False for a Cartesian waypoint.");
    m.def("isWithinJointLimits", [](const tp::WaypointPoly& waypoint, const Eigen::Ref<const Eigen::MatrixX2d>& limits) {
        return tp::isWithinJointLimits(waypoint, limits);
    }, "waypoint"_a, "limits"_a, "`limits` is (n, 2): lower, upper. True for a Cartesian waypoint.");
    // The scalar default is the C++ one, std::numeric_limits<double>::max(), not float("inf").
    m.def("clampToJointLimits", [](tp::WaypointPoly& waypoint, const Eigen::Ref<const Eigen::MatrixX2d>& limits,
                                   double max_deviation) {
        return tp::clampToJointLimits(waypoint, limits, max_deviation);
    }, "waypoint"_a, "limits"_a, "max_deviation"_a = std::numeric_limits<double>::max(),
          "Clamp in place to `limits` ((n, 2): lower, upper) when every joint is within `max_deviation` of "
          "its limit; False otherwise.");
    m.def("clampToJointLimits", [](tp::WaypointPoly& waypoint, const Eigen::Ref<const Eigen::MatrixX2d>& limits,
                                   const Eigen::Ref<const Eigen::VectorXd>& max_deviation) {
        return tp::clampToJointLimits(waypoint, limits, max_deviation);
    }, "waypoint"_a, "limits"_a, "max_deviation"_a, "As above, with one maximum deviation per joint.");
    m.def("toDelimitedFile", [](const tp::CompositeInstruction& composite_instructions,
                                const std::filesystem::path& file_path, char separator) {
        return tp::toDelimitedFile(composite_instructions, file_path.string(), separator);
    }, "composite_instructions"_a, "file_path"_a, "separator"_a = ',',
          "Write the joint positions of every move instruction to `file_path`; True on success.");
    // validateSeedStructure: declared in utils.h, defined nowhere upstream (0.35.0), so not bound.
    m.def("makeTimeMonotonicallyIncreasing", &tp::makeTimeMonotonicallyIncreasing, "composite_instructions"_a,
          "A time that drops below the previous one starts a new segment appended after it; "
          "repeated times are left as they are; in place.");

    // Python-side convertibility: lets any API accepting an InstructionPoly
    // (push_back, setInstructions, function parameters) be called with a
    // MoveInstructionPoly or a CompositeInstruction directly. Pairs with
    // the InstructionPoly(nb::init<const SubType&>()) constructors bound
    // above. Must come after all three class bindings.
    nb::implicitly_convertible<tp::MoveInstructionPoly, tp::InstructionPoly>();
    nb::implicitly_convertible<tp::CompositeInstruction, tp::InstructionPoly>();
    nb::implicitly_convertible<tp::MoveInstructionPoly, tp::InstructionPoly>();
    nb::implicitly_convertible<tp::CompositeInstruction, tp::InstructionPoly>();
    nb::implicitly_convertible<tp::WaitInstruction, tp::InstructionPoly>();
    nb::implicitly_convertible<tp::TimerInstruction, tp::InstructionPoly>();
    nb::implicitly_convertible<tp::SetAnalogInstruction, tp::InstructionPoly>();
    nb::implicitly_convertible<tp::SetDigitalInstruction, tp::InstructionPoly>();
    nb::implicitly_convertible<tp::SetToolInstruction, tp::InstructionPoly>();
    nb::implicitly_convertible<tp::MoveInstruction, tp::InstructionPoly>();

}
