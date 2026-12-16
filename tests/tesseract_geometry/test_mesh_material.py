"""The glTF 2.0 material and texture sampler settings of a mesh."""

import numpy as np
import pytest

from tesseract_robotics import geometry as tg
from tesseract_robotics.common import BytesResource

# The 8-byte PNG signature: MeshTexture stores its image resource without decoding it.
PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"
UVS = [np.array([0.0, 0.0]), np.array([1.0, 0.5])]


def _texture(**kwargs) -> tg.MeshTexture:
    return tg.MeshTexture(BytesResource("tex.png", PNG_SIGNATURE), UVS, **kwargs)


@pytest.mark.parametrize(
    ("field", "default", "value"),
    [
        ("MetallicFactor", None, 0.25),
        ("RoughnessFactor", None, 0.75),
        ("AlphaMode", tg.MeshMaterialAlphaMode.OPAQUE, tg.MeshMaterialAlphaMode.MASK),
        ("AlphaCutoff", 0.5, 0.3),
        ("DoubleSided", False, True),
        ("EmissiveStrength", 1.0, 4.0),
        ("NormalScale", 1.0, 0.5),
        ("OcclusionStrength", 1.0, 0.2),
    ],
)
def test_material_setter_round_trips_and_counts_in_equality(field, default, value):
    material, other = tg.MeshMaterial(), tg.MeshMaterial()
    if default is not None:
        assert getattr(material, f"get{field}")() == default
    assert material == other
    getattr(material, f"set{field}")(value)
    assert getattr(material, f"get{field}")() == value
    assert material != other


@pytest.mark.parametrize("field", ["BaseColorFactor", "EmissiveFactor"])
def test_material_colour_setter_round_trips(field):
    material = tg.MeshMaterial()
    colour = np.array([0.1, 0.2, 0.3, 0.4])
    getattr(material, f"set{field}")(colour)
    np.testing.assert_array_equal(getattr(material, f"get{field}")(), colour)
    assert material != tg.MeshMaterial()


def test_texture_sampler_settings():
    wrap, filters = tg.MeshTextureWrapMode, tg.MeshTextureFilter
    texture = _texture()
    assert (texture.getWrapU(), texture.getWrapV()) == (wrap.REPEAT, wrap.REPEAT)
    assert (texture.getMagFilter(), texture.getMinFilter()) == (filters.DEFAULT, filters.DEFAULT)
    texture.setWrap(wrap_u=wrap.CLAMP_TO_EDGE, wrap_v=wrap.MIRRORED_REPEAT)
    texture.setFilters(mag_filter=filters.NEAREST, min_filter=filters.LINEAR_MIPMAP_LINEAR)
    assert texture.getWrapU() == wrap.CLAMP_TO_EDGE
    assert texture.getWrapV() == wrap.MIRRORED_REPEAT
    assert texture.getMagFilter() == filters.NEAREST
    assert texture.getMinFilter() == filters.LINEAR_MIPMAP_LINEAR
    assert texture != _texture()


def test_texture_uv_channel():
    assert _texture().getUVChannel() == 0
    assert _texture(uv_channel=2).getUVChannel() == 2


def test_texture_equality_compares_contents():
    assert _texture() == _texture()
    assert _texture() != _texture(type=tg.MeshTextureType.NORMAL)
    assert _texture() != "tex.png"
