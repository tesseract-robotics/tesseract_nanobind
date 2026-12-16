/**
 * @file geometry.cpp
 * @brief nanobind bindings for tesseract_geometry
 */

#include "tesseract_nb.h"

// tesseract_geometry
#include <tesseract/geometry/geometry.h>
#include <tesseract/geometry/geometries.h>
#include <tesseract/geometry/impl/box.h>
#include <tesseract/geometry/impl/sphere.h>
#include <tesseract/geometry/impl/cylinder.h>
#include <tesseract/geometry/impl/capsule.h>
#include <tesseract/geometry/impl/cone.h>
#include <tesseract/geometry/impl/plane.h>
#include <tesseract/geometry/impl/polygon_mesh.h>
#include <tesseract/geometry/impl/mesh.h>
#include <tesseract/geometry/impl/convex_mesh.h>
#include <tesseract/geometry/impl/signed_distance_field.h>
#include <tesseract/geometry/impl/signed_distance_field_utils.h>
#include <tesseract/geometry/impl/compound_mesh.h>
#include <tesseract/geometry/impl/mesh_material.h>
#include <tesseract/geometry/impl/octree.h>
#include <tesseract/geometry/impl/octree_utils.h>
#include <tesseract/geometry/mesh_parser.h>
#include <tesseract/geometry/utils.h>
#include <tesseract/geometry/conversions.h>

// octomap
#include <octomap/OcTree.h>

// tesseract_common
#include <tesseract/common/types.h>
#include <tesseract/common/eigen_types.h>
#include <tesseract/common/resource_locator.h>

// boost::uuids::uuid <-> str, the spelling JointTrajectory.uuid uses
#include <boost/uuid/uuid_io.hpp>
#include <boost/uuid/string_generator.hpp>

namespace tg = tesseract::geometry;
namespace tc = tesseract::common;

// Disable type caster for this specific vector type so we can bind it as a class
NB_MAKE_OPAQUE(std::vector<std::shared_ptr<const tg::Geometry>>);

// The face_count mesh constructors store the count they are given, unchecked
// (polygon_mesh.cpp:59-81 @ 0.35.0); the binding refuses one that disagrees with the faces.
struct MeshFaceCountError : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};

namespace {

using MeshTextures = std::vector<std::shared_ptr<tg::MeshTexture>>;

// Counts faces the way the counting PolygonMesh constructor does (polygon_mesh.cpp:51-56 @ 0.35.0).
int count_faces(const Eigen::VectorXi& faces) {
    int count = 0;
    for (Eigen::Index i = 0; i < faces.size(); ++i) {
        ++count;
        i += faces(i);
    }
    return count;
}

void check_face_count(const char* cls, const Eigen::VectorXi& faces, int face_count) {
    const int counted = count_faces(faces);
    if (counted != face_count)
        throw MeshFaceCountError(std::string(cls) + ": face_count " + std::to_string(face_count) +
                                 " disagrees with faces, which describes " + std::to_string(counted));
}

template <typename T>
std::shared_ptr<const T> share(const std::optional<T>& value) {
    return value ? std::make_shared<const T>(*value) : nullptr;
}

// Both native constructors of a PolygonMesh subclass, with the C++ defaults: (vertices, faces, ...)
// and (vertices, faces, face_count, ...). Every optional pointer argument takes None for null.
// PolygonMesh itself also takes a trailing `type` (polygon_mesh.h:79, :107): Tail names its C++
// parameter types, tail_args its Python arguments.
template <typename T, typename... Tail, typename Class, typename... TailArgs>
Class bind_mesh_ctors(Class cls, const char* name, TailArgs... tail_args) {
    cls.def("__init__",
            [](T* self, const tc::VectorVector3d& vertices, const Eigen::VectorXi& faces, tc::Resource::Ptr resource,
               const Eigen::Vector3d& scale, std::optional<tc::VectorVector3d> normals,
               std::optional<tc::VectorVector4d> vertex_colors, tg::MeshMaterial::Ptr mesh_material,
               std::optional<MeshTextures> mesh_textures, Tail... tail) {
                new (self) T(std::make_shared<const tc::VectorVector3d>(vertices),
                             std::make_shared<const Eigen::VectorXi>(faces), std::move(resource), scale,
                             share(normals), share(vertex_colors), std::move(mesh_material), share(mesh_textures),
                             tail...);
            },
            "vertices"_a, "faces"_a, nb::arg("resource").none() = nb::none(), "scale"_a = Eigen::Vector3d::Ones(),
            nb::arg("normals").none() = nb::none(), nb::arg("vertex_colors").none() = nb::none(),
            nb::arg("mesh_material").none() = nb::none(), nb::arg("mesh_textures").none() = nb::none(), tail_args...);
    cls.def("__init__",
            [name](T* self, const tc::VectorVector3d& vertices, const Eigen::VectorXi& faces, int face_count,
                   tc::Resource::Ptr resource, const Eigen::Vector3d& scale, std::optional<tc::VectorVector3d> normals,
                   std::optional<tc::VectorVector4d> vertex_colors, tg::MeshMaterial::Ptr mesh_material,
                   std::optional<MeshTextures> mesh_textures, Tail... tail) {
                check_face_count(name, faces, face_count);
                new (self) T(std::make_shared<const tc::VectorVector3d>(vertices),
                             std::make_shared<const Eigen::VectorXi>(faces), face_count, std::move(resource), scale,
                             share(normals), share(vertex_colors), std::move(mesh_material), share(mesh_textures),
                             tail...);
            },
            "vertices"_a, "faces"_a, "face_count"_a, nb::arg("resource").none() = nb::none(),
            "scale"_a = Eigen::Vector3d::Ones(), nb::arg("normals").none() = nb::none(),
            nb::arg("vertex_colors").none() = nb::none(), nb::arg("mesh_material").none() = nb::none(),
            nb::arg("mesh_textures").none() = nb::none(), tail_args...);
    // The class's own operator== (Geometry's compares only type and UUID): polygon_mesh.cpp:111,
    // mesh.cpp:106, convex_mesh.cpp:80 (adds the creation method) @ 0.35.0.
    cls.def("__eq__", &T::operator==, TNB_EQ_ATTRS).def("__ne__", &T::operator!=, TNB_NE_ATTRS);
    return cls;
}

// One instance of createMeshFromPath<T> (mesh_parser.h:338) / createMeshFromResource<T>
// (mesh_parser.h:420). Same defaults as createMeshFromBytes below: triangulate=true, the rest false.
// The mesh loaders release the GIL: file IO plus assimp (and a convex hull or SDF). A Python
// Resource re-acquires it through its trampoline (scripts/nogil_entry_points.yaml).
template <typename T>
void def_create_mesh_from_path(nb::module_& m, const char* name, const char* doc) {
    m.def(name, [](const std::string& path, const Eigen::Vector3d& scale, bool triangulate, bool flatten,
                   bool normals, bool vertex_colors, bool material_and_texture) {
        return tg::createMeshFromPath<T>(path, scale, triangulate, flatten, normals, vertex_colors,
                                         material_and_texture);
    }, "path"_a, "scale"_a = Eigen::Vector3d::Ones(), "triangulate"_a = true, "flatten"_a = false,
       "normals"_a = false, "vertex_colors"_a = false, "material_and_texture"_a = false, nb::call_guard<nb::gil_scoped_release>(), doc);
}

template <typename T>
void def_create_mesh_from_resource(nb::module_& m, const char* name, const char* doc) {
    m.def(name, [](tc::Resource::Ptr resource, const Eigen::Vector3d& scale, bool triangulate, bool flatten,
                   bool normals, bool vertex_colors, bool material_and_texture) {
        return tg::createMeshFromResource<T>(resource, scale, triangulate, flatten, normals, vertex_colors,
                                             material_and_texture);
    }, "resource"_a, "scale"_a = Eigen::Vector3d::Ones(), "triangulate"_a = true, "flatten"_a = false,
       "normals"_a = false, "vertex_colors"_a = false, "material_and_texture"_a = false, nb::call_guard<nb::gil_scoped_release>(), doc);
}

// One instance of createMeshFromBytes<T> (mesh_parser.h:537). The flags keep upstream's defaults
// except triangulate, which defaults to true like its ...FromPath / ...FromResource siblings:
// upstream's own URDF parser always triangulates (urdf/src/mesh.cpp:84-88 @ 0.35.0).
// BytesResource copies the bytes (resource_locator.cpp:299-304), so the meshes outlive `data`.
template <typename T>
void def_create_mesh_from_bytes(nb::module_& m, const char* name, const char* doc) {
    m.def(name, [](const std::string& url, const nb::bytes& data, const Eigen::Vector3d& scale, bool triangulate,
                   bool flatten, bool normals, bool vertex_colors, bool material_and_texture) {
        return tg::createMeshFromBytes<T>(url, reinterpret_cast<const uint8_t*>(data.c_str()), data.size(), scale,
                                          triangulate, flatten, normals, vertex_colors, material_and_texture);
    }, "url"_a, "data"_a, "scale"_a = Eigen::Vector3d::Ones(), "triangulate"_a = true, "flatten"_a = false,
       "normals"_a = false, "vertex_colors"_a = false, "material_and_texture"_a = false, doc);
}

/**
 * @brief The (N, 3) sample-point matrix handed to a batched Python sampler.
 *
 * Row-major so the numpy view nanobind hands to Python is C-contiguous.
 */
using SamplePoints = Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>;

/** @brief Signature a batched Python sampler is cast to: (N, 3) float64 array -> (N,) float64 array */
using PyBatchedSampler = std::function<Eigen::VectorXd(const SamplePoints&)>;

/**
 * @brief Adapt a Python callable to tesseract's BatchedSignedDistanceFunction.
 *
 * Casting through a std::function lets nanobind own the GIL handling on both the call and the
 * (possibly off-main-thread) destruction of the captured callable, and gives us numpy arrays on
 * the Python side instead of a list of 3-vectors.
 */
tg::BatchedSignedDistanceFunction makeBatchedSampler(const nb::callable& fn) {
    auto py_fn = nb::cast<PyBatchedSampler>(fn);
    return [py_fn](const std::vector<Eigen::Vector3d>& points) -> std::vector<double> {
        const auto n = static_cast<Eigen::Index>(points.size());
        SamplePoints pts(n, 3);
        for (Eigen::Index i = 0; i < n; ++i)
            pts.row(i) = points[static_cast<std::size_t>(i)].transpose();

        const Eigen::VectorXd out = py_fn(pts);
        if (out.size() != n) {
            throw std::runtime_error("Batched signed distance function returned " + std::to_string(out.size()) +
                                     " distances for " + std::to_string(n) + " points");
        }
        return { out.data(), out.data() + n };
    };
}

/** @brief Adapt a per-point sampler to the batched signature so both paths share one code path */
tg::BatchedSignedDistanceFunction toBatched(tg::SignedDistanceFunction sdf) {
    return [sdf = std::move(sdf)](const std::vector<Eigen::Vector3d>& points) {
        std::vector<double> out;
        out.reserve(points.size());
        for (const Eigen::Vector3d& p : points)
            out.push_back(sdf(p));
        return out;
    };
}

/**
 * @brief Sample @p sampler onto a dense grid and return a field that holds only that grid.
 *
 * Upstream's createDiscreteSignedDistanceField pre-discretizes but still retains the sampler, which
 * from Python means the geometry keeps a reference to the user's callable forever. That reference is
 * a collection hazard: the callable reaches its __globals__, so a field stored in a module global is
 * part of an uncollectable cycle (nanobind instances have no tp_traverse), and it means collision
 * backends could re-enter Python. Rebuilding as a grid-backed field costs one copy of the samples and
 * leaves no Python in the geometry - which is what "discrete" should mean at this boundary.
 */
tg::SignedDistanceField::Ptr discretizeToGrid(const tg::BatchedSignedDistanceFunction& sampler,
                                              const Eigen::Vector3d& domain_min,
                                              const Eigen::Vector3d& domain_max,
                                              const Eigen::Vector3i& dimensions,
                                              const Eigen::Vector3d& scale) {
    const auto sampled = tg::createDiscreteSignedDistanceField(sampler, domain_min, domain_max, dimensions, scale);
    return std::make_shared<tg::SignedDistanceField>(
        Eigen::AlignedBox3d(domain_min, domain_max), dimensions, sampled->getDistances(), scale);
}

/**
 * @brief Run a VDB/NanoVDB writer with the GIL released and hand the result back as bytes.
 *
 * The release is scoped to the encode itself rather than applied with nb::call_guard, because the
 * guard would also cover construction of the returned nb::bytes - allocating a Python object with
 * the GIL released segfaults.
 *
 * The grid is materialized BEFORE the GIL is dropped, which is load-bearing rather than tidiness.
 * Both writers read getDistances(), and on a function-backed field that runs discretize(), which
 * takes a process-wide static mutex and then calls the Python sampler - re-entering the interpreter.
 * Doing that inside the released region is a lock-order inversion: this thread would hold the mutex
 * and block acquiring the GIL, while another Python thread holding the GIL blocks on the same mutex
 * (it is static, so *any* lazy field in the process contends for it) - a deadlock. Discretizing here
 * is idempotent and the encode needs the grid regardless, so the released region stays pure C++.
 */
template <typename Writer>
nb::bytes writeBytes(Writer&& writer, const tg::SignedDistanceField& sdf) {
    sdf.discretize();
    std::vector<std::uint8_t> data;
    {
        nb::gil_scoped_release nogil;
        data = writer(sdf);
    }
    return nb::bytes(data.data(), data.size());
}

}  // namespace

NB_MODULE(geometry, m) {
    m.doc() = "tesseract_geometry Python bindings";

    // Import common module for the Isometry3d type (else stubs quote the C++ name, which is compiler-specific)
    nb::module_::import_("tesseract_robotics.common._common");

    // GeometryType enum
    nb::enum_<tg::GeometryType>(m, "GeometryType")
        .value("UNINITIALIZED", tg::GeometryType::UNINITIALIZED)
        .value("SPHERE", tg::GeometryType::SPHERE)
        .value("CYLINDER", tg::GeometryType::CYLINDER)
        .value("CAPSULE", tg::GeometryType::CAPSULE)
        .value("CONE", tg::GeometryType::CONE)
        .value("BOX", tg::GeometryType::BOX)
        .value("PLANE", tg::GeometryType::PLANE)
        .value("MESH", tg::GeometryType::MESH)
        .value("CONVEX_MESH", tg::GeometryType::CONVEX_MESH)
        .value("SIGNED_DISTANCE_FIELD", tg::GeometryType::SIGNED_DISTANCE_FIELD)
        .value("OCTREE", tg::GeometryType::OCTREE)
        .value("POLYGON_MESH", tg::GeometryType::POLYGON_MESH)
        .value("COMPOUND_MESH", tg::GeometryType::COMPOUND_MESH);

    // Geometry base class (abstract)
    nb::class_<tg::Geometry>(m, "Geometry")
        .def("getType", &tg::Geometry::getType, "Get the geometry type")
        .def("clone", &tg::Geometry::clone, "Create a copy of this geometry")
        .def("getUUID", [](const tg::Geometry& self) { return boost::uuids::to_string(self.getUUID()); },
             "UUID as its canonical string")
        .def("setUUID", [](tg::Geometry& self, const std::string& s) {
                 try {
                     self.setUUID(boost::uuids::string_generator()(s));
                 } catch (const std::runtime_error&) {
                     throw std::invalid_argument("Geometry.setUUID: not a UUID string: '" + s + "'");
                 }
             }, "uuid"_a, "Set the UUID from its canonical string; a malformed string raises ValueError")
        .def("__eq__", &tg::Geometry::operator==, TNB_EQ_ATTRS)
        .def("__ne__", &tg::Geometry::operator!=, TNB_NE_ATTRS);

    // GeometriesConst - vector of const geometry shared_ptr
    using GeometriesConst = std::vector<std::shared_ptr<const tg::Geometry>>;
    nb::class_<GeometriesConst>(m, "GeometriesConst")
        .def(nb::init<>())
        .def("__len__", [](const GeometriesConst& v) { return v.size(); })
        .def("__getitem__", [](const GeometriesConst& v, size_t i) {
            if (i >= v.size()) throw nb::index_error();
            return v[i];
        }, nb::rv_policy::reference_internal)
        .def("append", [](GeometriesConst& v, std::shared_ptr<const tg::Geometry> item) {
            v.push_back(item);
        })
        .def("clear", [](GeometriesConst& v) { v.clear(); });

    // Box
    nb::class_<tg::Box, tg::Geometry>(m, "Box")
        .def(nb::init<double, double, double>(), "x"_a, "y"_a, "z"_a,
             "Create a box with dimensions x, y, z")
        .def(nb::init<>(), "Create a default box")
        .def("getX", &tg::Box::getX, "Get X dimension")
        .def("getY", &tg::Box::getY, "Get Y dimension")
        .def("getZ", &tg::Box::getZ, "Get Z dimension")
        .def("__eq__", &tg::Box::operator==, TNB_EQ_ATTRS)
        .def("__ne__", &tg::Box::operator!=, TNB_NE_ATTRS)
        .def("__repr__", [](const tg::Box& self) {
            return "Box(" + std::to_string(self.getX()) + ", " +
                   std::to_string(self.getY()) + ", " +
                   std::to_string(self.getZ()) + ")";
        });

    // Sphere
    nb::class_<tg::Sphere, tg::Geometry>(m, "Sphere")
        .def(nb::init<double>(), "r"_a, "Create a sphere with radius r")
        .def(nb::init<>(), "Create a default sphere")
        .def("getRadius", &tg::Sphere::getRadius, "Get the radius")
        .def("__eq__", &tg::Sphere::operator==, TNB_EQ_ATTRS)
        .def("__ne__", &tg::Sphere::operator!=, TNB_NE_ATTRS)
        .def("__repr__", [](const tg::Sphere& self) {
            return "Sphere(" + std::to_string(self.getRadius()) + ")";
        });

    // Cylinder
    nb::class_<tg::Cylinder, tg::Geometry>(m, "Cylinder")
        .def(nb::init<double, double>(), "r"_a, "l"_a,
             "Create a cylinder with radius r and length l")
        .def(nb::init<>(), "Create a default cylinder")
        .def("getRadius", &tg::Cylinder::getRadius, "Get the radius")
        .def("getLength", &tg::Cylinder::getLength, "Get the length")
        .def("__eq__", &tg::Cylinder::operator==, TNB_EQ_ATTRS)
        .def("__ne__", &tg::Cylinder::operator!=, TNB_NE_ATTRS)
        .def("__repr__", [](const tg::Cylinder& self) {
            return "Cylinder(r=" + std::to_string(self.getRadius()) +
                   ", l=" + std::to_string(self.getLength()) + ")";
        });

    // Capsule
    nb::class_<tg::Capsule, tg::Geometry>(m, "Capsule")
        .def(nb::init<double, double>(), "r"_a, "l"_a,
             "Create a capsule with radius r and length l")
        .def(nb::init<>(), "Create a default capsule")
        .def("getRadius", &tg::Capsule::getRadius, "Get the radius")
        .def("getLength", &tg::Capsule::getLength, "Get the length")
        .def("__eq__", &tg::Capsule::operator==, TNB_EQ_ATTRS)
        .def("__ne__", &tg::Capsule::operator!=, TNB_NE_ATTRS)
        .def("__repr__", [](const tg::Capsule& self) {
            return "Capsule(r=" + std::to_string(self.getRadius()) +
                   ", l=" + std::to_string(self.getLength()) + ")";
        });

    // Cone
    nb::class_<tg::Cone, tg::Geometry>(m, "Cone")
        .def(nb::init<double, double>(), "r"_a, "l"_a,
             "Create a cone with radius r and length l")
        .def(nb::init<>(), "Create a default cone")
        .def("getRadius", &tg::Cone::getRadius, "Get the radius")
        .def("getLength", &tg::Cone::getLength, "Get the length")
        .def("__eq__", &tg::Cone::operator==, TNB_EQ_ATTRS)
        .def("__ne__", &tg::Cone::operator!=, TNB_NE_ATTRS)
        .def("__repr__", [](const tg::Cone& self) {
            return "Cone(r=" + std::to_string(self.getRadius()) +
                   ", l=" + std::to_string(self.getLength()) + ")";
        });

    // Plane
    nb::class_<tg::Plane, tg::Geometry>(m, "Plane")
        .def(nb::init<double, double, double, double>(), "a"_a, "b"_a, "c"_a, "d"_a,
             "Create a plane with equation ax + by + cz + d = 0")
        .def(nb::init<>(), "Create a default plane")
        .def("getA", &tg::Plane::getA, "Get coefficient a")
        .def("getB", &tg::Plane::getB, "Get coefficient b")
        .def("getC", &tg::Plane::getC, "Get coefficient c")
        .def("getD", &tg::Plane::getD, "Get coefficient d")
        .def("__eq__", &tg::Plane::operator==, TNB_EQ_ATTRS)
        .def("__ne__", &tg::Plane::operator!=, TNB_NE_ATTRS)
        .def("__repr__", [](const tg::Plane& self) {
            return "Plane(" + std::to_string(self.getA()) + ", " +
                   std::to_string(self.getB()) + ", " +
                   std::to_string(self.getC()) + ", " +
                   std::to_string(self.getD()) + ")";
        });

    nb::enum_<tg::MeshMaterialAlphaMode>(m, "MeshMaterialAlphaMode",
                                         "How the alpha of the base color is read (glTF 2.0 material.alphaMode)")
        .value("OPAQUE", tg::MeshMaterialAlphaMode::OPAQUE, "Alpha is ignored")
        .value("MASK", tg::MeshMaterialAlphaMode::MASK, "Alpha below the cutoff is discarded, the rest is opaque")
        .value("BLEND", tg::MeshMaterialAlphaMode::BLEND, "Alpha blends the mesh with the background");

    // MeshMaterial - PBR material properties
    nb::class_<tg::MeshMaterial>(m, "MeshMaterial")
        .def(nb::init<>())
        .def(nb::init<const Eigen::Vector4d&, double, double, const Eigen::Vector4d&>(),
             "base_color_factor"_a, "metallic_factor"_a, "roughness_factor"_a, "emissive_factor"_a)
        .def("getBaseColorFactor", &tg::MeshMaterial::getBaseColorFactor, "Get base color (RGBA)")
        .def("getMetallicFactor", &tg::MeshMaterial::getMetallicFactor, "Get metallic factor (0-1)")
        .def("getRoughnessFactor", &tg::MeshMaterial::getRoughnessFactor, "Get roughness factor (0-1)")
        .def("getEmissiveFactor", &tg::MeshMaterial::getEmissiveFactor, "Get emissive factor (RGBA)")
        .def("getAlphaMode", &tg::MeshMaterial::getAlphaMode, "Get how the base color's alpha is read")
        .def("getAlphaCutoff", &tg::MeshMaterial::getAlphaCutoff, "Get the alpha cutoff, used in alpha mode MASK")
        .def("getDoubleSided", &tg::MeshMaterial::getDoubleSided, "Whether both sides of a face are rendered")
        .def("getEmissiveStrength", &tg::MeshMaterial::getEmissiveStrength, "Get the emissive factor's multiplier")
        .def("getNormalScale", &tg::MeshMaterial::getNormalScale, "Get the scale of the normal texture's X and Y")
        .def("getOcclusionStrength", &tg::MeshMaterial::getOcclusionStrength,
             "Get the occlusion texture's strength (0-1)")
        .def("setBaseColorFactor", &tg::MeshMaterial::setBaseColorFactor, "base_color_factor"_a,
             "Set base color (RGBA)")
        .def("setMetallicFactor", &tg::MeshMaterial::setMetallicFactor, "metallic_factor"_a,
             "Set metallic factor (0-1)")
        .def("setRoughnessFactor", &tg::MeshMaterial::setRoughnessFactor, "roughness_factor"_a,
             "Set roughness factor (0-1)")
        .def("setEmissiveFactor", &tg::MeshMaterial::setEmissiveFactor, "emissive_factor"_a,
             "Set emissive factor (RGBA)")
        .def("setAlphaMode", &tg::MeshMaterial::setAlphaMode, "alpha_mode"_a,
             "Set how the base color's alpha is read")
        .def("setAlphaCutoff", &tg::MeshMaterial::setAlphaCutoff, "alpha_cutoff"_a,
             "Set the alpha cutoff, used in alpha mode MASK")
        .def("setDoubleSided", &tg::MeshMaterial::setDoubleSided, "double_sided"_a,
             "Set whether both sides of a face are rendered")
        .def("setEmissiveStrength", &tg::MeshMaterial::setEmissiveStrength, "emissive_strength"_a,
             "Set the emissive factor's multiplier")
        .def("setNormalScale", &tg::MeshMaterial::setNormalScale, "normal_scale"_a,
             "Set the scale of the normal texture's X and Y")
        .def("setOcclusionStrength", &tg::MeshMaterial::setOcclusionStrength, "occlusion_strength"_a,
             "Set the occlusion texture's strength (0-1)")
        .def("__eq__", &tg::MeshMaterial::operator==, TNB_EQ_ATTRS)
        .def("__ne__", &tg::MeshMaterial::operator!=, TNB_NE_ATTRS);

    nb::enum_<tg::MeshTextureType>(m, "MeshTextureType", "The material slot a MeshTexture is applied to (glTF 2.0)")
        .value("BASE_COLOR", tg::MeshTextureType::BASE_COLOR)
        .value("METALLIC_ROUGHNESS", tg::MeshTextureType::METALLIC_ROUGHNESS)
        .value("NORMAL", tg::MeshTextureType::NORMAL)
        .value("OCCLUSION", tg::MeshTextureType::OCCLUSION)
        .value("EMISSIVE", tg::MeshTextureType::EMISSIVE);

    nb::enum_<tg::MeshTextureWrapMode>(m, "MeshTextureWrapMode",
                                       "Texture coordinates outside 0 to 1 (glTF 2.0 sampler.wrapS / wrapT)")
        .value("REPEAT", tg::MeshTextureWrapMode::REPEAT)
        .value("CLAMP_TO_EDGE", tg::MeshTextureWrapMode::CLAMP_TO_EDGE)
        .value("MIRRORED_REPEAT", tg::MeshTextureWrapMode::MIRRORED_REPEAT);

    nb::enum_<tg::MeshTextureFilter>(m, "MeshTextureFilter",
                                     "Texture filtering (glTF 2.0 sampler.magFilter / minFilter)")
        .value("DEFAULT", tg::MeshTextureFilter::DEFAULT, "Not given in the mesh file; the renderer chooses")
        .value("NEAREST", tg::MeshTextureFilter::NEAREST)
        .value("LINEAR", tg::MeshTextureFilter::LINEAR)
        .value("NEAREST_MIPMAP_NEAREST", tg::MeshTextureFilter::NEAREST_MIPMAP_NEAREST)
        .value("LINEAR_MIPMAP_NEAREST", tg::MeshTextureFilter::LINEAR_MIPMAP_NEAREST)
        .value("NEAREST_MIPMAP_LINEAR", tg::MeshTextureFilter::NEAREST_MIPMAP_LINEAR)
        .value("LINEAR_MIPMAP_LINEAR", tg::MeshTextureFilter::LINEAR_MIPMAP_LINEAR);

    // MeshTexture - texture with UV coordinates
    nb::class_<tg::MeshTexture>(m, "MeshTexture")
        // Neither argument takes None: upstream stores both unchecked (mesh_material.cpp), but a
        // texture without an image or UVs is never valid. texture_image must be a jpg or png (mesh_material.h).
        .def("__init__", [](tg::MeshTexture* self, tc::Resource::Ptr texture_image, const tc::VectorVector2d& uvs,
                            tg::MeshTextureType type, unsigned uv_channel) {
            new (self) tg::MeshTexture(std::move(texture_image), std::make_shared<const tc::VectorVector2d>(uvs), type,
                                       uv_channel);
        }, "texture_image"_a, "uvs"_a, "type"_a = tg::MeshTextureType::BASE_COLOR, "uv_channel"_a = 0U,
           "Create a texture from a jpg or png image resource and per-vertex UVs, for one material slot")
        .def("getType", &tg::MeshTexture::getType, "Get the material slot the texture is applied to")
        .def("getTextureImage", &tg::MeshTexture::getTextureImage, "Get the texture image resource")
        .def("getUVs", [](tg::MeshTexture& self) {
            auto uvs = self.getUVs();
            if (!uvs) return tc::VectorVector2d();
            return *uvs;
        }, "Get UV coordinates")
        .def("getUVChannel", &tg::MeshTexture::getUVChannel, "Get the mesh's UV channel the coordinates come from")
        .def("getWrapU", &tg::MeshTexture::getWrapU, "Get the wrap mode along U")
        .def("getWrapV", &tg::MeshTexture::getWrapV, "Get the wrap mode along V")
        .def("getMagFilter", &tg::MeshTexture::getMagFilter, "Get the magnification filter")
        .def("getMinFilter", &tg::MeshTexture::getMinFilter, "Get the minification filter")
        .def("setWrap", &tg::MeshTexture::setWrap, "wrap_u"_a, "wrap_v"_a, "Set the wrap modes along U and V")
        .def("setFilters", &tg::MeshTexture::setFilters, "mag_filter"_a, "min_filter"_a,
             "Set the magnification and minification filters")
        .def("__eq__", &tg::MeshTexture::operator==, TNB_EQ_ATTRS)
        .def("__ne__", &tg::MeshTexture::operator!=, TNB_NE_ATTRS);

    nb::exception<MeshFaceCountError>(m, "MeshFaceCountError", PyExc_ValueError).attr("__doc__") =
        "A mesh constructor's face_count disagrees with the number of faces its faces array describes.";

    // PolygonMesh (base for Mesh, ConvexMesh) - inherits shared_ptr holder from Geometry
    bind_mesh_ctors<tg::PolygonMesh, tg::GeometryType>(nb::class_<tg::PolygonMesh, tg::Geometry>(m, "PolygonMesh"),
                                                       "PolygonMesh", "type"_a = tg::GeometryType::POLYGON_MESH)
        .def("getVertexCount", &tg::PolygonMesh::getVertexCount, "Get number of vertices")
        .def("getFaceCount", &tg::PolygonMesh::getFaceCount, "Get number of faces")
        .def("getScale", &tg::PolygonMesh::getScale, "Get mesh scale")
        .def("getVertices", [](const tg::PolygonMesh& self) {
            auto verts = self.getVertices();
            if (!verts) return tc::VectorVector3d();
            return *verts;
        })
        .def("getFaces", [](const tg::PolygonMesh& self) -> Eigen::VectorXi {
            auto faces = self.getFaces();
            if (!faces) return Eigen::VectorXi();
            return *faces;
        })
        .def("getNormals", [](const tg::PolygonMesh& self) -> std::optional<tc::VectorVector3d> {
            auto normals = self.getNormals();
            if (!normals) return std::nullopt;
            return *normals;
        }, "Get vertex normals (optional)")
        .def("getVertexColors", [](const tg::PolygonMesh& self) -> std::optional<tc::VectorVector4d> {
            auto colors = self.getVertexColors();
            if (!colors) return std::nullopt;
            return *colors;
        }, "Get vertex colors (optional)")
        .def("getMaterial", &tg::PolygonMesh::getMaterial, "Get mesh material (optional)")
        .def("getTextures", [](const tg::PolygonMesh& self) -> std::optional<std::vector<std::shared_ptr<tg::MeshTexture>>> {
            auto textures = self.getTextures();
            if (!textures) return std::nullopt;
            return *textures;
        }, "Get mesh textures (optional)")
        .def("getResource", &tg::PolygonMesh::getResource, "Get mesh resource");

    // Mesh
    bind_mesh_ctors<tg::Mesh>(nb::class_<tg::Mesh, tg::PolygonMesh>(m, "Mesh"), "Mesh");

    // ConvexMesh
    // CreationMethod is bound before the constructors and methods that use it, nested as upstream
    // nests it (ConvexMesh.CreationMethod.CONVERTED), with no module-level constants (#176).
    auto convex_mesh = nb::class_<tg::ConvexMesh, tg::PolygonMesh>(m, "ConvexMesh");
    nb::enum_<tg::ConvexMesh::CreationMethod>(convex_mesh, "CreationMethod")
        .value("DEFAULT", tg::ConvexMesh::DEFAULT)
        .value("MESH", tg::ConvexMesh::MESH)
        .value("CONVERTED", tg::ConvexMesh::CONVERTED);
    bind_mesh_ctors<tg::ConvexMesh>(convex_mesh, "ConvexMesh")
        .def("getCreationMethod", &tg::ConvexMesh::getCreationMethod,
             "How the mesh was made; the URDF parser sets CONVERTED for tesseract:make_convex")
        .def("setCreationMethod", &tg::ConvexMesh::setCreationMethod, "method"_a, "Set how the mesh was made");

    nb::enum_<tg::SignedDistanceFieldInterpolation>(m, "SignedDistanceFieldInterpolation",
                                                    "How a grid-backed or sparse field is read between its samples")
        .value("TRILINEAR", tg::SignedDistanceFieldInterpolation::TRILINEAR,
               "2x2x2 samples; the gradient jumps at cell faces (the default)")
        .value("TRICUBIC", tg::SignedDistanceFieldInterpolation::TRICUBIC,
               "4x4x4 samples, Catmull-Rom; the gradient is continuous");

    // SignedDistanceField - volumetric signed distance field (negative inside the surface)
    nb::class_<tg::SignedDistanceField, tg::Geometry>(m, "SignedDistanceField")
        .def("__init__", [](tg::SignedDistanceField* self,
                            const Eigen::Vector3d& domain_min,
                            const Eigen::Vector3d& domain_max,
                            const Eigen::Vector3i& dimensions,
                            const Eigen::VectorXd& distances,
                            const Eigen::Vector3d& scale) {
            new (self) tg::SignedDistanceField(Eigen::AlignedBox3d(domain_min, domain_max),
                                               dimensions,
                                               std::vector<double>(distances.data(), distances.data() + distances.size()),
                                               scale);
        }, "domain_min"_a, "domain_max"_a, "dimensions"_a, "distances"_a, "scale"_a = Eigen::Vector3d::Ones(),
        "Create a field from signed distances sampled on a regular grid.\n\n"
        "domain_min/domain_max bound the sampled axis-aligned domain in the field's local frame,\n"
        "dimensions is the number of samples along each axis (>= 2 per axis), and distances holds\n"
        "dimensions.prod() values, negative inside the surface.\n\n"
        "distances is flat and ordered x-fastest: index = i + nx*(j + ny*k). From a numpy grid built\n"
        "with np.meshgrid(..., indexing='ij'), pass grid.ravel(order='F').")
        .def("__init__", [](tg::SignedDistanceField* self, const nb::bytes& nvdb, double band_clamp,
                            const Eigen::Vector3d& scale) {
            const auto* begin = reinterpret_cast<const std::uint8_t*>(nvdb.c_str());
            new (self) tg::SignedDistanceField(std::vector<std::uint8_t>(begin, begin + nvdb.size()), band_clamp, scale);
        }, "nvdb"_a, "band_clamp"_a, "scale"_a = Eigen::Vector3d::Ones(),
        "Create a sparse field: one NanoVDB FloatGrid (a one-grid file, or the bare grid) read in place.\n\n"
        "band_clamp is the distance, in grid units, past which the stored values stop growing (0: they\n"
        "never do). Where the field cannot answer, or reads at or past the clamp outside the surface, it\n"
        "has no answer: +inf. Use readSparseSignedDistanceFieldNVDB to pick one grid of a file with several.")
        .def("__init__", [](tg::SignedDistanceField* self, const std::vector<tg::SignedDistanceField::ConstPtr>& levels) {
            new (self) tg::SignedDistanceField(levels);
        }, "levels"_a,
        "Stack sparse fields of ONE surface as levels by resolution, finest first.\n\n"
        "A query asks each level in turn, and the first that can answer does; a finer level gives way at\n"
        "its band clamp. This is not a union: separate objects belong in separate fields. Raises if a\n"
        "level is not a sparse single-grid field, has a different scale from the first, or is coarser\n"
        "than the level before it.")
        .def("getDomainMin", [](const tg::SignedDistanceField& self) -> Eigen::Vector3d {
            return self.getDomain().min();
        }, "Get the minimum corner of the sampled domain (local frame)")
        .def("getDomainMax", [](const tg::SignedDistanceField& self) -> Eigen::Vector3d {
            return self.getDomain().max();
        }, "Get the maximum corner of the sampled domain (local frame)")
        .def("getDimensions", &tg::SignedDistanceField::getDimensions,
             "Get the number of samples along each axis")
        .def("getDistances", [](const tg::SignedDistanceField& self) -> Eigen::VectorXd {
            const std::vector<double>& d = self.getDistances();
            return Eigen::Map<const Eigen::VectorXd>(d.data(), static_cast<Eigen::Index>(d.size()));
        }, "Get the sampled signed distances, flat and x-fastest (index = i + nx*(j + ny*k)).\n"
           "Reshape with .reshape(field.getDimensions(), order='F') for a 3D view.\n"
           "Discretizes a function-backed field on first call. Raises for a sparse field, which has no\n"
           "dense grid.")
        .def("getScale", &tg::SignedDistanceField::getScale, "Get the local scaling applied to the field")
        .def("getDistance", &tg::SignedDistanceField::getDistance, "point"_a,
             "Get the signed distance at a point in the field's local frame.\n"
             "A function-backed field evaluates its sampler directly; a grid-backed field interpolates\n"
             "(see setInterpolation), with the point clamped to the domain. A sparse field returns +inf\n"
             "where it has no answer; getDistanceLowerBound tells there whether the surface is far or unknown.")
        .def("getDistanceLowerBound", [](const tg::SignedDistanceField& self, const Eigen::Vector3d& point) {
            bool answered = false;
            const double bound = self.getDistanceLowerBound(point, &answered);
            return std::make_pair(bound, answered);
        }, "point"_a,
             "Get (bound, answered) at a point in the field's local frame. With answered True, bound is\n"
             "getDistance(point). Otherwise it is how near the surface may be: at least the band clamp where\n"
             "a sparse field is saturated outside the surface, -inf where it has no data or the point is\n"
             "outside the domain.")
        .def("mayAnswerIn", [](const tg::SignedDistanceField& self, const Eigen::Vector3d& box_min,
                               const Eigen::Vector3d& box_max) {
            return self.mayAnswerIn(Eigen::AlignedBox3d(box_min, box_max));
        }, "box_min"_a, "box_max"_a,
             "Whether getDistance may be finite somewhere in the box (local frame) within the domain")
        .def("getGradient", &tg::SignedDistanceField::getGradient, "point"_a,
             "Get the gradient of the signed distance at a point in the field's local frame (not normalized)")
        .def("getDistanceAndGradient", [](const tg::SignedDistanceField& self, const Eigen::Vector3d& point) {
            Eigen::Vector3d gradient;
            const double distance = self.getDistanceAndGradient(point, gradient);
            return std::make_pair(distance, gradient);
        }, "point"_a, "Get (distance, gradient) at a point in the field's local frame, from one lookup")
        .def("isSparse", &tg::SignedDistanceField::isSparse,
             "Whether this is a sparse field: one NanoVDB grid, or levels of them")
        .def("getNVDB", [](const tg::SignedDistanceField& self) {
            const std::vector<std::uint8_t>& nvdb = self.getNVDB();
            return nb::bytes(nvdb.data(), nvdb.size());
        }, "A sparse field's grid as its bare NanoVDB grid buffer (empty for a dense, function-backed or\n"
           "multi-level field; a multi-level field's grids are its levels')")
        .def("getBandClamp", &tg::SignedDistanceField::getBandClamp,
             "A sparse field's band clamp (0 for a dense, function-backed or multi-level field)")
        .def("getLevels", &tg::SignedDistanceField::getLevels,
             "A multi-level field's levels, finest first (empty otherwise)")
        .def("setInterpolation", &tg::SignedDistanceField::setInterpolation, "interpolation"_a,
             "Choose how distances (and, unless setGradientInterpolation overrides it, gradients) are read\n"
             "between samples")
        .def("getInterpolation", &tg::SignedDistanceField::getInterpolation, "How the distance is read")
        .def("setGradientInterpolation", &tg::SignedDistanceField::setGradientInterpolation, "interpolation"_a,
             "Read the gradient with a different method from the distance")
        .def("getGradientInterpolation", &tg::SignedDistanceField::getGradientInterpolation,
             "How the gradient is read (defaults to the distance's method)")
        .def("isDiscretized", &tg::SignedDistanceField::isDiscretized,
             "Whether the dense sample grid has been materialized")
        .def("discretize", &tg::SignedDistanceField::discretize,
             "Materialize the dense sample grid from the sampler (idempotent, no-op if already discretized).\n"
             "A function-backed field must be discretized before it can be serialized or compared; that\n"
             "happens automatically at those boundaries, so call this only to pin the snapshot up front.")
        .def("__eq__", &tg::SignedDistanceField::operator==, TNB_EQ_ATTRS)
        .def("__ne__", &tg::SignedDistanceField::operator!=, TNB_NE_ATTRS)
        .def("__repr__", [](const tg::SignedDistanceField& self) {
            const Eigen::Vector3i& d = self.getDimensions();
            return "SignedDistanceField(dimensions=[" + std::to_string(d.x()) + ", " + std::to_string(d.y()) +
                   ", " + std::to_string(d.z()) + "], discretized=" +
                   (self.isDiscretized() ? "True" : "False") + ")";
        });

    // CompoundMesh - container for multiple meshes from a single resource (e.g., .dae file)
    nb::class_<tg::CompoundMesh, tg::Geometry>(m, "CompoundMesh")
        .def("__init__", [](tg::CompoundMesh* self, const std::vector<std::shared_ptr<tg::PolygonMesh>>& meshes) {
            new (self) tg::CompoundMesh(require_non_null(meshes, "CompoundMesh", "meshes", "a PolygonMesh"));
        }, "meshes"_a)
        .def("getMeshes", &tg::CompoundMesh::getMeshes, nb::rv_policy::reference_internal,
             "Get the vector of meshes")
        .def("getResource", &tg::CompoundMesh::getResource, "Get the resource used to create this mesh")
        .def("getScale", &tg::CompoundMesh::getScale, "Get the scale applied to the mesh")
        // #247: compares every mesh; the inherited Geometry.__eq__ compares type and UUID only
        .def("__eq__", &tg::CompoundMesh::operator==, TNB_EQ_ATTRS)
        .def("__ne__", &tg::CompoundMesh::operator!=, TNB_NE_ATTRS);

    // octomap::OcTree - minimal binding so callers can construct/load and
    // pass it to tesseract::geometry::Octree
    nb::class_<octomap::OcTree>(m, "OcTree")
        .def(nb::init<double>(), "resolution"_a,
             "Create an empty octomap OcTree with the given leaf resolution")
        .def(nb::init<std::string>(), "filename"_a,
             "Load an octomap OcTree from a .bt or .ot file")
        .def("getResolution", &octomap::OcTree::getResolution, "Get the leaf resolution")
        .def("size", &octomap::OcTree::size, "Get the total number of nodes")
        .def("getNumLeafNodes", &octomap::OcTree::getNumLeafNodes, "Get the number of leaf nodes")
        .def("updateNode", [](octomap::OcTree& self, double x, double y, double z, bool occupied, bool lazy_eval) {
            self.updateNode(x, y, z, occupied, lazy_eval);
        }, "x"_a, "y"_a, "z"_a, "occupied"_a, "lazy_eval"_a = false,
        "Insert/update a node at the given coordinate")
        .def("updateInnerOccupancy", &octomap::OcTree::updateInnerOccupancy,
             "Recompute inner occupancies after lazy updates")
        .def("toMaxLikelihood", &octomap::OcTree::toMaxLikelihood,
             "Convert occupancy probabilities to a binary maximum-likelihood representation")
        .def("writeBinary", [](octomap::OcTree& self, const std::string& filename) {
            return self.writeBinary(filename);
        }, "filename"_a, "Write the octree to a binary .bt file");

    // OctreeSubType enum
    nb::enum_<tg::OctreeSubType>(m, "OctreeSubType")
        .value("BOX", tg::OctreeSubType::BOX)
        .value("SPHERE_INSIDE", tg::OctreeSubType::SPHERE_INSIDE)
        .value("SPHERE_OUTSIDE", tg::OctreeSubType::SPHERE_OUTSIDE);

    // PointCloud, with its point type nested as in C++ (PointCloud::Point, octree_utils.h:40).
    // The point class is bound before `points` so the stub types it as list[PointCloud.Point].
    auto point_cloud = nb::class_<tg::PointCloud>(m, "PointCloud");
    nb::class_<tg::PointCloud::Point>(point_cloud, "Point")
        .def(nb::init<>())
        .def(nb::init<double, double, double>(), "x"_a, "y"_a, "z"_a)
        .def_rw("x", &tg::PointCloud::Point::x)
        .def_rw("y", &tg::PointCloud::Point::y)
        .def_rw("z", &tg::PointCloud::Point::z);
    point_cloud
        .def(nb::init<>())
        .def_rw("points", &tg::PointCloud::points)
        .def("addPoint", &tg::PointCloud::addPoint, "x"_a, "y"_a, "z"_a,
             "Add a point to the cloud");

    // Octree
    nb::class_<tg::Octree, tg::Geometry>(m, "Octree")
        .def("__init__", [](tg::Octree* self,
                            std::shared_ptr<octomap::OcTree> octree,
                            tg::OctreeSubType sub_type,
                            bool pruned,
                            bool binary_octree) {
            new (self) tg::Octree(std::shared_ptr<const octomap::OcTree>(octree), sub_type, pruned, binary_octree);
        }, "octree"_a, "sub_type"_a, "pruned"_a = false, "binary_octree"_a = false,
        "Create an Octree geometry wrapping an octomap OcTree")
        .def("getOctree", &tg::Octree::getOctree, nb::rv_policy::reference_internal,
             "Get the underlying octomap OcTree")
        .def("getSubType", &tg::Octree::getSubType, "Get the sub-shape type")
        .def("getPruned", &tg::Octree::getPruned, "Whether the octree was pruned")
        .def("calcNumSubShapes", &tg::Octree::calcNumSubShapes,
             "Calculate the number of sub-shapes (expensive)")
        .def("__eq__", &tg::Octree::operator==, TNB_EQ_ATTRS)
        .def("__ne__", &tg::Octree::operator!=, TNB_NE_ATTRS)
        .def_static("prune", &tg::Octree::prune, "octree"_a,
                    "Prune the octomap OcTree using tesseract's occupancy-threshold rule");

    // Octree utility: build an octomap::OcTree from a PointCloud
    m.def("createOctree", [](const tg::PointCloud& point_cloud,
                             double resolution,
                             bool prune,
                             bool binary) -> std::shared_ptr<octomap::OcTree> {
        return tg::createOctree(point_cloud, resolution, prune, binary);
    }, "point_cloud"_a, "resolution"_a, "prune"_a, "binary"_a = true,
    "Build an octomap OcTree from a PointCloud");

    // Mesh loading functions
    def_create_mesh_from_path<tg::Mesh>(m, "createMeshFromPath",
        "Load mesh from file and return vector of Mesh geometries");
    def_create_mesh_from_path<tg::ConvexMesh>(m, "createConvexMeshFromPath",
        "Load mesh from file and return vector of ConvexMesh geometries");

    // Mesh loading from Resource (for package:// URLs)
    def_create_mesh_from_resource<tg::Mesh>(m, "createMeshFromResource",
        "Load Mesh from resource (e.g., package:// URL)");
    def_create_mesh_from_resource<tg::ConvexMesh>(m, "createConvexMeshFromResource",
        "Load ConvexMesh from resource (e.g., package:// URL)");

    // Mesh loading from an in-memory mesh file: url's extension selects the format
    def_create_mesh_from_bytes<tg::Mesh>(m, "createMeshFromBytes",
        "Load Mesh geometries from an in-memory mesh file; url's extension (.stl, .dae, ...) selects the format");
    def_create_mesh_from_bytes<tg::ConvexMesh>(m, "createConvexMeshFromBytes",
        "Load ConvexMesh geometries from an in-memory mesh file; url's extension selects the format");

    // SignedDistanceField factories
    //
    // Both take a Python callable `sdf`. With batched=False it is called once per sample point with
    // a (3,) point and returns a float; with batched=True it is called with an (N, 3) float64 array
    // and must return N distances in the same order - far faster for a numpy/GPU evaluator, and the
    // reason the batched form exists upstream.
    m.def("createDiscreteSignedDistanceField", [](const nb::callable& sdf,
                                                  const Eigen::Vector3d& domain_min,
                                                  const Eigen::Vector3d& domain_max,
                                                  const Eigen::Vector3i& dimensions,
                                                  const Eigen::Vector3d& scale,
                                                  bool batched) {
        return discretizeToGrid(batched ? makeBatchedSampler(sdf) : toBatched(nb::cast<tg::SignedDistanceFunction>(sdf)),
                                domain_min, domain_max, dimensions, scale);
    }, "sdf"_a, "domain_min"_a, "domain_max"_a, "dimensions"_a, "scale"_a = Eigen::Vector3d::Ones(),
       "batched"_a = false,
    "Sample a signed distance function onto a dense grid up front and return the resulting field.\n\n"
    "sdf is negative inside the surface and evaluated in the field's local frame. The grid spans\n"
    "[domain_min, domain_max] inclusive with dimensions samples per axis (>= 2 per axis), so the\n"
    "callable is invoked dimensions.prod() times - pass batched=True to evaluate them in one call.\n\n"
    "Prefer this over createSignedDistanceField: sdf is called only during this call and is not\n"
    "retained, so the returned field is pure data - no GIL taken during collision checking and no\n"
    "reference back into your Python objects.");

    m.def("createSignedDistanceField", [](const nb::callable& sdf,
                                          const Eigen::Vector3d& domain_min,
                                          const Eigen::Vector3d& domain_max,
                                          const Eigen::Vector3i& dimensions,
                                          const Eigen::Vector3d& scale,
                                          bool batched) {
        if (batched)
            return tg::createSignedDistanceField(makeBatchedSampler(sdf), domain_min, domain_max, dimensions, scale);

        return tg::createSignedDistanceField(nb::cast<tg::SignedDistanceFunction>(sdf),
                                             domain_min, domain_max, dimensions, scale);
    }, "sdf"_a, "domain_min"_a, "domain_max"_a, "dimensions"_a, "scale"_a = Eigen::Vector3d::Ones(),
       "batched"_a = false,
    "Create a lazily-evaluated field that keeps the distance function as its source of truth.\n\n"
    "No grid is sampled up front: queries and collision backends call sdf directly (exact, no\n"
    "resampling), and the grid is materialized only for serialization or comparison. dimensions is\n"
    "the resolution used when that happens.\n\n"
    "Use createDiscreteSignedDistanceField unless you specifically need exact sampling. The field\n"
    "keeps sdf alive and re-enters it from C++, which costs you three things.\n\n"
    "1. sdf must be thread-safe.\n"
    "2. Every evaluation takes the GIL, and the collision backends call getDistance() once per\n"
    "   sample point. contactTest releases the GIL precisely so trajectory sweeps can run in\n"
    "   parallel; a lazy field re-acquires it per query, serializing that work back against the\n"
    "   interpreter. discretize() does not change that: it fills the grid for serialization and\n"
    "   comparison, and getDistance() still calls sdf, taking the GIL, every time. For pure data use\n"
    "   createDiscreteSignedDistanceField.\n"
    "3. The field references sdf (and so its __globals__), so storing it in a module-level global\n"
    "   forms a reference cycle the garbage collector cannot see through - drop the field\n"
    "   explicitly or keep it out of module scope.\n\n"
    "Discretizing from a thread that does not hold the GIL is also a deadlock risk: discretize()\n"
    "holds a process-wide static mutex while calling the sampler, so it must not run inside a\n"
    "GIL-released region. The bindings never do that (the VDB writers discretize up front), but do\n"
    "not arrange it yourself by, say, discretizing from inside a C++ callback.");

    // SignedDistanceField serialization to/from the standard VDB grid formats. Both return/accept
    // the raw file bytes, so a .vdb on disk round-trips through Path.read_bytes()/write_bytes().
    // The field's local scale is not stored in the grid and must be supplied again on read.
    m.def("writeSignedDistanceFieldVDB", [](const tg::SignedDistanceField& sdf) {
        return writeBytes([](const tg::SignedDistanceField& f) { return tg::writeSignedDistanceFieldVDB(f); }, sdf);
    }, "sdf"_a,
    "Serialize a field as a standard OpenVDB FloatGrid (raises if the voxel spacing is non-uniform)");

    m.def("readSignedDistanceFieldVDB", [](const nb::bytes& data, const Eigen::Vector3d& scale) {
        return tg::readSignedDistanceFieldVDB(reinterpret_cast<const std::uint8_t*>(data.c_str()), data.size(), scale);
    }, "data"_a, "scale"_a = Eigen::Vector3d::Ones(),
    "Reconstruct a field from OpenVDB FloatGrid bytes (exactly one axis-aligned, uniformly scaled grid)");

    m.def("writeSignedDistanceFieldNVDB", [](const tg::SignedDistanceField& sdf) {
        return writeBytes([](const tg::SignedDistanceField& f) { return tg::writeSignedDistanceFieldNVDB(f); }, sdf);
    }, "sdf"_a,
    "Serialize a field as a standard NanoVDB file: one FloatGrid, or a multi-level field's levels' grids in order");

    m.def("readSignedDistanceFieldNVDB", [](const nb::bytes& data, const Eigen::Vector3d& scale) {
        return tg::readSignedDistanceFieldNVDB(reinterpret_cast<const std::uint8_t*>(data.c_str()), data.size(), scale);
    }, "data"_a, "scale"_a = Eigen::Vector3d::Ones(),
    "Reconstruct a field from NanoVDB FloatGrid bytes (exactly one axis-aligned, uniformly scaled grid)");

    m.def("getSignedDistanceFieldNVDBGridNames", [](const nb::bytes& data) {
        return tg::getSignedDistanceFieldNVDBGridNames(reinterpret_cast<const std::uint8_t*>(data.c_str()), data.size());
    }, "data"_a, "The names of the grids in NanoVDB bytes, in file order");

    m.def("readSparseSignedDistanceFieldNVDB",
          [](const nb::bytes& data, double band_clamp, const Eigen::Vector3d& scale, const std::string& grid_name) {
        return tg::readSparseSignedDistanceFieldNVDB(
            reinterpret_cast<const std::uint8_t*>(data.c_str()), data.size(), band_clamp, scale, grid_name);
    }, "data"_a, "band_clamp"_a, "scale"_a = Eigen::Vector3d::Ones(), "grid_name"_a = "",
    "Read one FloatGrid of NanoVDB bytes as a sparse field kept in its stored form, by name when the\n"
    "file holds several (the name can be left out when it holds one). band_clamp is in grid units.");

    m.def("readSparseSignedDistanceFieldNVDB",
          [](const nb::bytes& data, double band_clamp, const Eigen::Vector3d& scale, std::size_t grid_index) {
        return tg::readSparseSignedDistanceFieldNVDB(
            reinterpret_cast<const std::uint8_t*>(data.c_str()), data.size(), band_clamp, scale, grid_index);
    }, "data"_a, "band_clamp"_a, "scale"_a, "grid_index"_a,
    "Read the FloatGrid at grid_index (file order) of NanoVDB bytes as a sparse field");

    // Utilities
    m.def("isIdentical", &tg::isIdentical, "geom1"_a, "geom2"_a,
          "Check if two geometries are identical");

    m.def("extractVertices", &tg::extractVertices, "geom"_a, "origin"_a,
          "Extract vertices from a geometry, transforming primitives to a mesh first");

    // Conversions
    m.def("toTriangleMesh", [](const tg::Geometry& geom,
                               double tolerance,
                               const Eigen::Isometry3d& origin) {
        return tg::toTriangleMesh(geom, tolerance, origin);
    }, "geom"_a, "tolerance"_a, "origin"_a,
    "Convert a primitive geometry to a triangle Mesh");
}
