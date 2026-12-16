#pragma once
/**
 * @file python_gc.h
 * @brief What a tp_traverse slot needs to report the Python objects a bound C++ object holds.
 *
 * nanobind's shared_ptr caster gives each C++ shared_ptr it builds from a Python object a new
 * control block whose py_deleter owns one reference to that object (nanobind stl/shared_ptr.h).
 * A C++ object that stores such a pointer closes a cycle the cyclic GC cannot see; its type
 * reports the reference with tp_traverse and releases it with tp_clear
 * (docs/developer/binding-conventions.md).
 *
 * The GC traverses an object more than once per collection and must see the same references each
 * time. It holds the GIL throughout, so a slot may depend only on state that no thread changes
 * without the GIL.
 */

#include <memory>

#include <nanobind/nanobind.h>
#include <nanobind/stl/shared_ptr.h>

namespace tesseract_nb {

using PyOwner = nanobind::detail::py_deleter;

/// The deleter holding a Python reference in ptr's control block; null if C++ owns ptr outright.
template <class T>
const PyOwner* python_owner(const std::shared_ptr<T>& ptr) {
    return std::get_deleter<PyOwner>(ptr);
}

/**
 * The Python object whose reference ptr's control block holds, if that block is ptr's alone.
 *
 * For a slot's use only where no thread copies ptr without the GIL: a count that rises from 1
 * between two traversals of one collection would make the GC clear an object still in use. A
 * count that falls is harmless, the reference then goes unreported at worst.
 */
template <class T>
PyObject* exclusive_python_owner(const std::shared_ptr<T>& ptr) {
    const PyOwner* owner = python_owner(ptr);
    return owner != nullptr && ptr.use_count() == 1 ? owner->o : nullptr;
}

/**
 * The C++ object inside self, or null when self is not constructed or only refers to an object
 * that something else owns, whose references are then not self's to report.
 */
template <class T>
T* owned_instance(PyObject* self) {
    const auto [ready, destruct] = nanobind::inst_state(self);
    return ready && destruct ? nanobind::inst_ptr<T>(self) : nullptr;
}

}  // namespace tesseract_nb
