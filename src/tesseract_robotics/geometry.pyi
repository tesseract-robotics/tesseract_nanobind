"""tesseract_geometry Python bindings"""

from collections.abc import Callable, Sequence
import enum
from typing import Annotated, overload

import numpy
from numpy.typing import NDArray

import tesseract_robotics.common


class GeometryType(enum.Enum):
    UNINITIALIZED = 0

    SPHERE = 1

    CYLINDER = 2

    CAPSULE = 3

    CONE = 4

    BOX = 5

    PLANE = 6

    MESH = 7

    CONVEX_MESH = 8

    SIGNED_DISTANCE_FIELD = 9

    OCTREE = 10

    POLYGON_MESH = 11

    COMPOUND_MESH = 12

class Geometry:
    def getType(self) -> GeometryType:
        """Get the geometry type"""

    def clone(self) -> Geometry:
        """Create a copy of this geometry"""

    def getUUID(self) -> str:
        """UUID as its canonical string"""

    def setUUID(self, uuid: str) -> None:
        """
        Set the UUID from its canonical string; a malformed string raises ValueError
        """

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

class GeometriesConst:
    def __init__(self) -> None: ...

    def __len__(self) -> int: ...

    def __getitem__(self, arg: int, /) -> Geometry: ...

    def append(self, arg: Geometry, /) -> None: ...

    def clear(self) -> None: ...

class Box(Geometry):
    @overload
    def __init__(self, x: float, y: float, z: float) -> None:
        """Create a box with dimensions x, y, z"""

    @overload
    def __init__(self) -> None:
        """Create a default box"""

    def getX(self) -> float:
        """Get X dimension"""

    def getY(self) -> float:
        """Get Y dimension"""

    def getZ(self) -> float:
        """Get Z dimension"""

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    def __repr__(self) -> str: ...

class Sphere(Geometry):
    @overload
    def __init__(self, r: float) -> None:
        """Create a sphere with radius r"""

    @overload
    def __init__(self) -> None:
        """Create a default sphere"""

    def getRadius(self) -> float:
        """Get the radius"""

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    def __repr__(self) -> str: ...

class Cylinder(Geometry):
    @overload
    def __init__(self, r: float, l: float) -> None:
        """Create a cylinder with radius r and length l"""

    @overload
    def __init__(self) -> None:
        """Create a default cylinder"""

    def getRadius(self) -> float:
        """Get the radius"""

    def getLength(self) -> float:
        """Get the length"""

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    def __repr__(self) -> str: ...

class Capsule(Geometry):
    @overload
    def __init__(self, r: float, l: float) -> None:
        """Create a capsule with radius r and length l"""

    @overload
    def __init__(self) -> None:
        """Create a default capsule"""

    def getRadius(self) -> float:
        """Get the radius"""

    def getLength(self) -> float:
        """Get the length"""

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    def __repr__(self) -> str: ...

class Cone(Geometry):
    @overload
    def __init__(self, r: float, l: float) -> None:
        """Create a cone with radius r and length l"""

    @overload
    def __init__(self) -> None:
        """Create a default cone"""

    def getRadius(self) -> float:
        """Get the radius"""

    def getLength(self) -> float:
        """Get the length"""

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    def __repr__(self) -> str: ...

class Plane(Geometry):
    @overload
    def __init__(self, a: float, b: float, c: float, d: float) -> None:
        """Create a plane with equation ax + by + cz + d = 0"""

    @overload
    def __init__(self) -> None:
        """Create a default plane"""

    def getA(self) -> float:
        """Get coefficient a"""

    def getB(self) -> float:
        """Get coefficient b"""

    def getC(self) -> float:
        """Get coefficient c"""

    def getD(self) -> float:
        """Get coefficient d"""

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    def __repr__(self) -> str: ...

class MeshMaterialAlphaMode(enum.Enum):
    """How the alpha of the base color is read (glTF 2.0 material.alphaMode)"""

    OPAQUE = 0
    """Alpha is ignored"""

    MASK = 1
    """Alpha below the cutoff is discarded, the rest is opaque"""

    BLEND = 2
    """Alpha blends the mesh with the background"""

class MeshMaterial:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, base_color_factor: Annotated[NDArray[numpy.float64], dict(shape=(4), order='C')] | Sequence[float], metallic_factor: float, roughness_factor: float, emissive_factor: Annotated[NDArray[numpy.float64], dict(shape=(4), order='C')] | Sequence[float]) -> None: ...

    def getBaseColorFactor(self) -> Annotated[NDArray[numpy.float64], dict(shape=(4), order='C')]:
        """Get base color (RGBA)"""

    def getMetallicFactor(self) -> float:
        """Get metallic factor (0-1)"""

    def getRoughnessFactor(self) -> float:
        """Get roughness factor (0-1)"""

    def getEmissiveFactor(self) -> Annotated[NDArray[numpy.float64], dict(shape=(4), order='C')]:
        """Get emissive factor (RGBA)"""

    def getAlphaMode(self) -> MeshMaterialAlphaMode:
        """Get how the base color's alpha is read"""

    def getAlphaCutoff(self) -> float:
        """Get the alpha cutoff, used in alpha mode MASK"""

    def getDoubleSided(self) -> bool:
        """Whether both sides of a face are rendered"""

    def getEmissiveStrength(self) -> float:
        """Get the emissive factor's multiplier"""

    def getNormalScale(self) -> float:
        """Get the scale of the normal texture's X and Y"""

    def getOcclusionStrength(self) -> float:
        """Get the occlusion texture's strength (0-1)"""

    def setBaseColorFactor(self, base_color_factor: Annotated[NDArray[numpy.float64], dict(shape=(4), order='C')] | Sequence[float]) -> None:
        """Set base color (RGBA)"""

    def setMetallicFactor(self, metallic_factor: float) -> None:
        """Set metallic factor (0-1)"""

    def setRoughnessFactor(self, roughness_factor: float) -> None:
        """Set roughness factor (0-1)"""

    def setEmissiveFactor(self, emissive_factor: Annotated[NDArray[numpy.float64], dict(shape=(4), order='C')] | Sequence[float]) -> None:
        """Set emissive factor (RGBA)"""

    def setAlphaMode(self, alpha_mode: MeshMaterialAlphaMode) -> None:
        """Set how the base color's alpha is read"""

    def setAlphaCutoff(self, alpha_cutoff: float) -> None:
        """Set the alpha cutoff, used in alpha mode MASK"""

    def setDoubleSided(self, double_sided: bool) -> None:
        """Set whether both sides of a face are rendered"""

    def setEmissiveStrength(self, emissive_strength: float) -> None:
        """Set the emissive factor's multiplier"""

    def setNormalScale(self, normal_scale: float) -> None:
        """Set the scale of the normal texture's X and Y"""

    def setOcclusionStrength(self, occlusion_strength: float) -> None:
        """Set the occlusion texture's strength (0-1)"""

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

class MeshTextureType(enum.Enum):
    """The material slot a MeshTexture is applied to (glTF 2.0)"""

    BASE_COLOR = 0

    METALLIC_ROUGHNESS = 1

    NORMAL = 2

    OCCLUSION = 3

    EMISSIVE = 4

class MeshTextureWrapMode(enum.Enum):
    """Texture coordinates outside 0 to 1 (glTF 2.0 sampler.wrapS / wrapT)"""

    REPEAT = 0

    CLAMP_TO_EDGE = 1

    MIRRORED_REPEAT = 2

class MeshTextureFilter(enum.Enum):
    """Texture filtering (glTF 2.0 sampler.magFilter / minFilter)"""

    DEFAULT = 0
    """Not given in the mesh file; the renderer chooses"""

    NEAREST = 1

    LINEAR = 2

    NEAREST_MIPMAP_NEAREST = 3

    LINEAR_MIPMAP_NEAREST = 4

    NEAREST_MIPMAP_LINEAR = 5

    LINEAR_MIPMAP_LINEAR = 6

class MeshTexture:
    def __init__(self, texture_image: tesseract_robotics.common.Resource, uvs: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(2), order='C')] | Sequence[float]], type: MeshTextureType = MeshTextureType.BASE_COLOR, uv_channel: int = 0) -> None:
        """
        Create a texture from a jpg or png image resource and per-vertex UVs, for one material slot
        """

    def getType(self) -> MeshTextureType:
        """Get the material slot the texture is applied to"""

    def getTextureImage(self) -> tesseract_robotics.common.Resource:
        """Get the texture image resource"""

    def getUVs(self) -> list[Annotated[NDArray[numpy.float64], dict(shape=(2), order='C')]]:
        """Get UV coordinates"""

    def getUVChannel(self) -> int:
        """Get the mesh's UV channel the coordinates come from"""

    def getWrapU(self) -> MeshTextureWrapMode:
        """Get the wrap mode along U"""

    def getWrapV(self) -> MeshTextureWrapMode:
        """Get the wrap mode along V"""

    def getMagFilter(self) -> MeshTextureFilter:
        """Get the magnification filter"""

    def getMinFilter(self) -> MeshTextureFilter:
        """Get the minification filter"""

    def setWrap(self, wrap_u: MeshTextureWrapMode, wrap_v: MeshTextureWrapMode) -> None:
        """Set the wrap modes along U and V"""

    def setFilters(self, mag_filter: MeshTextureFilter, min_filter: MeshTextureFilter) -> None:
        """Set the magnification and minification filters"""

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

class MeshFaceCountError(ValueError):
    """
    A mesh constructor's face_count disagrees with the number of faces its faces array describes.
    """

class PolygonMesh(Geometry):
    @overload
    def __init__(self, vertices: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]], faces: Annotated[NDArray[numpy.int32], dict(shape=(None,), order='C')] | Sequence[int], resource: tesseract_robotics.common.Resource | None = None, scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ..., normals: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]] | None = None, vertex_colors: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(4), order='C')] | Sequence[float]] | None = None, mesh_material: MeshMaterial | None = None, mesh_textures: Sequence[MeshTexture] | None = None, type: GeometryType = GeometryType.POLYGON_MESH) -> None: ...

    @overload
    def __init__(self, vertices: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]], faces: Annotated[NDArray[numpy.int32], dict(shape=(None,), order='C')] | Sequence[int], face_count: int, resource: tesseract_robotics.common.Resource | None = None, scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ..., normals: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]] | None = None, vertex_colors: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(4), order='C')] | Sequence[float]] | None = None, mesh_material: MeshMaterial | None = None, mesh_textures: Sequence[MeshTexture] | None = None, type: GeometryType = GeometryType.POLYGON_MESH) -> None: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    def getVertexCount(self) -> int:
        """Get number of vertices"""

    def getFaceCount(self) -> int:
        """Get number of faces"""

    def getScale(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """Get mesh scale"""

    def getVertices(self) -> list[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]]: ...

    def getFaces(self) -> Annotated[NDArray[numpy.int32], dict(shape=(None,), order='C')]: ...

    def getNormals(self) -> list[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]] | None:
        """Get vertex normals (optional)"""

    def getVertexColors(self) -> list[Annotated[NDArray[numpy.float64], dict(shape=(4), order='C')]] | None:
        """Get vertex colors (optional)"""

    def getMaterial(self) -> MeshMaterial:
        """Get mesh material (optional)"""

    def getTextures(self) -> list[MeshTexture] | None:
        """Get mesh textures (optional)"""

    def getResource(self) -> tesseract_robotics.common.Resource:
        """Get mesh resource"""

class Mesh(PolygonMesh):
    @overload
    def __init__(self, vertices: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]], faces: Annotated[NDArray[numpy.int32], dict(shape=(None,), order='C')] | Sequence[int], resource: tesseract_robotics.common.Resource | None = None, scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ..., normals: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]] | None = None, vertex_colors: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(4), order='C')] | Sequence[float]] | None = None, mesh_material: MeshMaterial | None = None, mesh_textures: Sequence[MeshTexture] | None = None) -> None: ...

    @overload
    def __init__(self, vertices: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]], faces: Annotated[NDArray[numpy.int32], dict(shape=(None,), order='C')] | Sequence[int], face_count: int, resource: tesseract_robotics.common.Resource | None = None, scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ..., normals: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]] | None = None, vertex_colors: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(4), order='C')] | Sequence[float]] | None = None, mesh_material: MeshMaterial | None = None, mesh_textures: Sequence[MeshTexture] | None = None) -> None: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

class ConvexMesh(PolygonMesh):
    @overload
    def __init__(self, vertices: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]], faces: Annotated[NDArray[numpy.int32], dict(shape=(None,), order='C')] | Sequence[int], resource: tesseract_robotics.common.Resource | None = None, scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ..., normals: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]] | None = None, vertex_colors: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(4), order='C')] | Sequence[float]] | None = None, mesh_material: MeshMaterial | None = None, mesh_textures: Sequence[MeshTexture] | None = None) -> None: ...

    @overload
    def __init__(self, vertices: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]], faces: Annotated[NDArray[numpy.int32], dict(shape=(None,), order='C')] | Sequence[int], face_count: int, resource: tesseract_robotics.common.Resource | None = None, scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ..., normals: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]] | None = None, vertex_colors: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(4), order='C')] | Sequence[float]] | None = None, mesh_material: MeshMaterial | None = None, mesh_textures: Sequence[MeshTexture] | None = None) -> None: ...

    class CreationMethod(enum.Enum):
        DEFAULT = 0

        MESH = 1

        CONVERTED = 2

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    def getCreationMethod(self) -> ConvexMesh.CreationMethod:
        """
        How the mesh was made; the URDF parser sets CONVERTED for tesseract:make_convex
        """

    def setCreationMethod(self, method: ConvexMesh.CreationMethod) -> None:
        """Set how the mesh was made"""

class SignedDistanceFieldInterpolation(enum.Enum):
    """How a grid-backed or sparse field is read between its samples"""

    TRILINEAR = 0
    """2x2x2 samples; the gradient jumps at cell faces (the default)"""

    TRICUBIC = 1
    """4x4x4 samples, Catmull-Rom; the gradient is continuous"""

class SignedDistanceField(Geometry):
    @overload
    def __init__(self, domain_min: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], domain_max: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], dimensions: Annotated[NDArray[numpy.int32], dict(shape=(3), order='C')] | Sequence[int], distances: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ...) -> None:
        """
        Create a field from signed distances sampled on a regular grid.

        domain_min/domain_max bound the sampled axis-aligned domain in the field's local frame,
        dimensions is the number of samples along each axis (>= 2 per axis), and distances holds
        dimensions.prod() values, negative inside the surface.

        distances is flat and ordered x-fastest: index = i + nx*(j + ny*k). From a numpy grid built
        with np.meshgrid(..., indexing='ij'), pass grid.ravel(order='F').
        """

    @overload
    def __init__(self, nvdb: bytes, band_clamp: float, scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ...) -> None:
        """
        Create a sparse field: one NanoVDB FloatGrid (a one-grid file, or the bare grid) read in place.

        band_clamp is the distance, in grid units, past which the stored values stop growing (0: they
        never do). Where the field cannot answer, or reads at or past the clamp outside the surface, it
        has no answer: +inf. Use readSparseSignedDistanceFieldNVDB to pick one grid of a file with several.
        """

    @overload
    def __init__(self, levels: Sequence[SignedDistanceField]) -> None:
        """
        Stack sparse fields of ONE surface as levels by resolution, finest first.

        A query asks each level in turn, and the first that can answer does; a finer level gives way at
        its band clamp. This is not a union: separate objects belong in separate fields. Raises if a
        level is not a sparse single-grid field, has a different scale from the first, or is coarser
        than the level before it.
        """

    def getDomainMin(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """Get the minimum corner of the sampled domain (local frame)"""

    def getDomainMax(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """Get the maximum corner of the sampled domain (local frame)"""

    def getDimensions(self) -> Annotated[NDArray[numpy.int32], dict(shape=(3), order='C')]:
        """Get the number of samples along each axis"""

    def getDistances(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """
        Get the sampled signed distances, flat and x-fastest (index = i + nx*(j + ny*k)).
        Reshape with .reshape(field.getDimensions(), order='F') for a 3D view.
        Discretizes a function-backed field on first call. Raises for a sparse field, which has no
        dense grid.
        """

    def getScale(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """Get the local scaling applied to the field"""

    def getDistance(self, point: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> float:
        """
        Get the signed distance at a point in the field's local frame.
        A function-backed field evaluates its sampler directly; a grid-backed field interpolates
        (see setInterpolation), with the point clamped to the domain. A sparse field returns +inf
        where it has no answer; getDistanceLowerBound tells there whether the surface is far or unknown.
        """

    def getDistanceLowerBound(self, point: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> tuple[float, bool]:
        """
        Get (bound, answered) at a point in the field's local frame. With answered True, bound is
        getDistance(point). Otherwise it is how near the surface may be: at least the band clamp where
        a sparse field is saturated outside the surface, -inf where it has no data or the point is
        outside the domain.
        """

    def mayAnswerIn(self, box_min: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], box_max: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> bool:
        """
        Whether getDistance may be finite somewhere in the box (local frame) within the domain
        """

    def getGradient(self, point: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """
        Get the gradient of the signed distance at a point in the field's local frame (not normalized)
        """

    def getDistanceAndGradient(self, point: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> tuple[float, Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]]:
        """
        Get (distance, gradient) at a point in the field's local frame, from one lookup
        """

    def isSparse(self) -> bool:
        """Whether this is a sparse field: one NanoVDB grid, or levels of them"""

    def getNVDB(self) -> bytes:
        """
        A sparse field's grid as its bare NanoVDB grid buffer (empty for a dense, function-backed or
        multi-level field; a multi-level field's grids are its levels')
        """

    def getBandClamp(self) -> float:
        """
        A sparse field's band clamp (0 for a dense, function-backed or multi-level field)
        """

    def getLevels(self) -> list[SignedDistanceField]:
        """A multi-level field's levels, finest first (empty otherwise)"""

    def setInterpolation(self, interpolation: SignedDistanceFieldInterpolation) -> None:
        """
        Choose how distances (and, unless setGradientInterpolation overrides it, gradients) are read
        between samples
        """

    def getInterpolation(self) -> SignedDistanceFieldInterpolation:
        """How the distance is read"""

    def setGradientInterpolation(self, interpolation: SignedDistanceFieldInterpolation) -> None:
        """Read the gradient with a different method from the distance"""

    def getGradientInterpolation(self) -> SignedDistanceFieldInterpolation:
        """How the gradient is read (defaults to the distance's method)"""

    def isDiscretized(self) -> bool:
        """Whether the dense sample grid has been materialized"""

    def discretize(self) -> None:
        """
        Materialize the dense sample grid from the sampler (idempotent, no-op if already discretized).
        A function-backed field must be discretized before it can be serialized or compared; that
        happens automatically at those boundaries, so call this only to pin the snapshot up front.
        """

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    def __repr__(self) -> str: ...

class CompoundMesh(Geometry):
    def __init__(self, meshes: Sequence[PolygonMesh]) -> None: ...

    def getMeshes(self) -> list[PolygonMesh]:
        """Get the vector of meshes"""

    def getResource(self) -> tesseract_robotics.common.Resource:
        """Get the resource used to create this mesh"""

    def getScale(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """Get the scale applied to the mesh"""

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

class OcTree:
    @overload
    def __init__(self, resolution: float) -> None:
        """Create an empty octomap OcTree with the given leaf resolution"""

    @overload
    def __init__(self, filename: str) -> None:
        """Load an octomap OcTree from a .bt or .ot file"""

    def getResolution(self) -> float:
        """Get the leaf resolution"""

    def size(self) -> int:
        """Get the total number of nodes"""

    def getNumLeafNodes(self) -> int:
        """Get the number of leaf nodes"""

    def updateNode(self, x: float, y: float, z: float, occupied: bool, lazy_eval: bool = False) -> None:
        """Insert/update a node at the given coordinate"""

    def updateInnerOccupancy(self) -> None:
        """Recompute inner occupancies after lazy updates"""

    def toMaxLikelihood(self) -> None:
        """
        Convert occupancy probabilities to a binary maximum-likelihood representation
        """

    def writeBinary(self, filename: str) -> bool:
        """Write the octree to a binary .bt file"""

class OctreeSubType(enum.Enum):
    BOX = 0

    SPHERE_INSIDE = 1

    SPHERE_OUTSIDE = 2

class PointCloud:
    def __init__(self) -> None: ...

    class Point:
        @overload
        def __init__(self) -> None: ...

        @overload
        def __init__(self, x: float, y: float, z: float) -> None: ...

        @property
        def x(self) -> float: ...

        @x.setter
        def x(self, arg: float, /) -> None: ...

        @property
        def y(self) -> float: ...

        @y.setter
        def y(self, arg: float, /) -> None: ...

        @property
        def z(self) -> float: ...

        @z.setter
        def z(self, arg: float, /) -> None: ...

    @property
    def points(self) -> list[PointCloud.Point]: ...

    @points.setter
    def points(self, arg: Sequence[PointCloud.Point], /) -> None: ...

    def addPoint(self, x: float, y: float, z: float) -> None:
        """Add a point to the cloud"""

class Octree(Geometry):
    def __init__(self, octree: OcTree, sub_type: OctreeSubType, pruned: bool = False, binary_octree: bool = False) -> None:
        """Create an Octree geometry wrapping an octomap OcTree"""

    def getOctree(self) -> OcTree:
        """Get the underlying octomap OcTree"""

    def getSubType(self) -> OctreeSubType:
        """Get the sub-shape type"""

    def getPruned(self) -> bool:
        """Whether the octree was pruned"""

    def calcNumSubShapes(self) -> int:
        """Calculate the number of sub-shapes (expensive)"""

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    @staticmethod
    def prune(octree: OcTree) -> None:
        """Prune the octomap OcTree using tesseract's occupancy-threshold rule"""

def createOctree(point_cloud: PointCloud, resolution: float, prune: bool, binary: bool = True) -> OcTree:
    """Build an octomap OcTree from a PointCloud"""

def createMeshFromPath(path: str, scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ..., triangulate: bool = True, flatten: bool = False, normals: bool = False, vertex_colors: bool = False, material_and_texture: bool = False) -> list[Mesh]:
    """Load mesh from file and return vector of Mesh geometries"""

def createConvexMeshFromPath(path: str, scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ..., triangulate: bool = True, flatten: bool = False, normals: bool = False, vertex_colors: bool = False, material_and_texture: bool = False) -> list[ConvexMesh]:
    """Load mesh from file and return vector of ConvexMesh geometries"""

def createMeshFromResource(resource: tesseract_robotics.common.Resource, scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ..., triangulate: bool = True, flatten: bool = False, normals: bool = False, vertex_colors: bool = False, material_and_texture: bool = False) -> list[Mesh]:
    """Load Mesh from resource (e.g., package:// URL)"""

def createConvexMeshFromResource(resource: tesseract_robotics.common.Resource, scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ..., triangulate: bool = True, flatten: bool = False, normals: bool = False, vertex_colors: bool = False, material_and_texture: bool = False) -> list[ConvexMesh]:
    """Load ConvexMesh from resource (e.g., package:// URL)"""

def createMeshFromBytes(url: str, data: bytes, scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ..., triangulate: bool = True, flatten: bool = False, normals: bool = False, vertex_colors: bool = False, material_and_texture: bool = False) -> list[Mesh]:
    """
    Load Mesh geometries from an in-memory mesh file; url's extension (.stl, .dae, ...) selects the format
    """

def createConvexMeshFromBytes(url: str, data: bytes, scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ..., triangulate: bool = True, flatten: bool = False, normals: bool = False, vertex_colors: bool = False, material_and_texture: bool = False) -> list[ConvexMesh]:
    """
    Load ConvexMesh geometries from an in-memory mesh file; url's extension selects the format
    """

def createDiscreteSignedDistanceField(sdf: Callable, domain_min: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], domain_max: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], dimensions: Annotated[NDArray[numpy.int32], dict(shape=(3), order='C')] | Sequence[int], scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ..., batched: bool = False) -> SignedDistanceField:
    """
    Sample a signed distance function onto a dense grid up front and return the resulting field.

    sdf is negative inside the surface and evaluated in the field's local frame. The grid spans
    [domain_min, domain_max] inclusive with dimensions samples per axis (>= 2 per axis), so the
    callable is invoked dimensions.prod() times - pass batched=True to evaluate them in one call.

    Prefer this over createSignedDistanceField: sdf is called only during this call and is not
    retained, so the returned field is pure data - no GIL taken during collision checking and no
    reference back into your Python objects.
    """

def createSignedDistanceField(sdf: Callable, domain_min: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], domain_max: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], dimensions: Annotated[NDArray[numpy.int32], dict(shape=(3), order='C')] | Sequence[int], scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ..., batched: bool = False) -> SignedDistanceField:
    """
    Create a lazily-evaluated field that keeps the distance function as its source of truth.

    No grid is sampled up front: queries and collision backends call sdf directly (exact, no
    resampling), and the grid is materialized only for serialization or comparison. dimensions is
    the resolution used when that happens.

    Use createDiscreteSignedDistanceField unless you specifically need exact sampling. The field
    keeps sdf alive and re-enters it from C++, which costs you three things.

    1. sdf must be thread-safe.
    2. Every evaluation takes the GIL, and the collision backends call getDistance() once per
       sample point. contactTest releases the GIL precisely so trajectory sweeps can run in
       parallel; a lazy field re-acquires it per query, serializing that work back against the
       interpreter. discretize() does not change that: it fills the grid for serialization and
       comparison, and getDistance() still calls sdf, taking the GIL, every time. For pure data use
       createDiscreteSignedDistanceField.
    3. The field references sdf (and so its __globals__), so storing it in a module-level global
       forms a reference cycle the garbage collector cannot see through - drop the field
       explicitly or keep it out of module scope.

    Discretizing from a thread that does not hold the GIL is also a deadlock risk: discretize()
    holds a process-wide static mutex while calling the sampler, so it must not run inside a
    GIL-released region. The bindings never do that (the VDB writers discretize up front), but do
    not arrange it yourself by, say, discretizing from inside a C++ callback.
    """

def writeSignedDistanceFieldVDB(sdf: SignedDistanceField) -> bytes:
    """
    Serialize a field as a standard OpenVDB FloatGrid (raises if the voxel spacing is non-uniform)
    """

def readSignedDistanceFieldVDB(data: bytes, scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ...) -> SignedDistanceField:
    """
    Reconstruct a field from OpenVDB FloatGrid bytes (exactly one axis-aligned, uniformly scaled grid)
    """

def writeSignedDistanceFieldNVDB(sdf: SignedDistanceField) -> bytes:
    """
    Serialize a field as a standard NanoVDB file: one FloatGrid, or a multi-level field's levels' grids in order
    """

def readSignedDistanceFieldNVDB(data: bytes, scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ...) -> SignedDistanceField:
    """
    Reconstruct a field from NanoVDB FloatGrid bytes (exactly one axis-aligned, uniformly scaled grid)
    """

def getSignedDistanceFieldNVDBGridNames(data: bytes) -> list[str]:
    """The names of the grids in NanoVDB bytes, in file order"""

@overload
def readSparseSignedDistanceFieldNVDB(data: bytes, band_clamp: float, scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ..., grid_name: str = '') -> SignedDistanceField:
    """
    Read one FloatGrid of NanoVDB bytes as a sparse field kept in its stored form, by name when the
    file holds several (the name can be left out when it holds one). band_clamp is in grid units.
    """

@overload
def readSparseSignedDistanceFieldNVDB(data: bytes, band_clamp: float, scale: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], grid_index: int) -> SignedDistanceField:
    """
    Read the FloatGrid at grid_index (file order) of NanoVDB bytes as a sparse field
    """

def isIdentical(geom1: Geometry, geom2: Geometry) -> bool:
    """Check if two geometries are identical"""

def extractVertices(geom: Geometry, origin: tesseract_robotics.common.Isometry3d) -> list[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]]:
    """
    Extract vertices from a geometry, transforming primitives to a mesh first
    """

def toTriangleMesh(geom: Geometry, tolerance: float, origin: tesseract_robotics.common.Isometry3d) -> Mesh:
    """Convert a primitive geometry to a triangle Mesh"""
