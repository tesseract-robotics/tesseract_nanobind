"""Tests for tesseract_serialization bindings.

Tests XML/binary serialization roundtrip for root types:
- CompositeInstruction (motion programs)
- Environment (full scene via command replay)
- SceneState (joint/link state snapshots)
"""

import tempfile
from pathlib import Path

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path, get_tesseract_support_path
from tesseract_robotics.command_language import (
    CompositeInstruction,
    JointWaypoint,
    JointWaypointPoly,
    MoveInstruction,
    MoveInstructionPoly,
    MoveInstructionType,
)
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.environment import Environment
from tesseract_robotics.serialization import (
    composite_instruction_from_binary,
    composite_instruction_from_file,
    composite_instruction_from_xml,
    composite_instruction_to_binary,
    composite_instruction_to_file,
    composite_instruction_to_xml,
    environment_from_binary,
    environment_from_file,
    environment_from_xml,
    environment_to_binary,
    environment_to_file,
    environment_to_xml,
)


def make_test_program():
    """Create a simple test program with 3 waypoints."""
    program = CompositeInstruction("DEFAULT")

    joint_names = ["j1", "j2", "j3", "j4", "j5", "j6"]
    positions = [
        np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6]),
        np.array([0.2, 0.4, 0.6, 0.8, 1.0, 1.2]),
    ]

    for pos in positions:
        wp = JointWaypointPoly(JointWaypoint(joint_names, pos))
        mi = MoveInstructionPoly(MoveInstruction(wp, MoveInstructionType.FREESPACE))
        program.push_back(mi)

    return program


class TestCompositeInstructionSerialization:
    """Test CompositeInstruction XML/binary serialization."""

    @pytest.mark.parametrize("binary", [False, True], ids=["xml", "binary"])
    def test_nested_move_keeps_distinct_profile_overrides(self, binary: bool) -> None:
        child = make_test_program()
        move = child[1].asMoveInstruction()
        move.setProfileOverrides({"SIMPLE": "GOAL"})
        move.setPathProfileOverrides({"SIMPLE": "FINE"})
        assert child[1].asMoveInstruction().getPathProfile("SIMPLE") == "FINE"
        program = CompositeInstruction("DEFAULT")
        program.push_back(child)

        if binary:
            result = composite_instruction_from_binary(composite_instruction_to_binary(program))
        else:
            result = composite_instruction_from_xml(composite_instruction_to_xml(program))

        loaded = result[0].asCompositeInstruction()
        assert len(loaded) == 3
        assert loaded[1].asMoveInstruction().getProfile("SIMPLE") == "GOAL"
        assert loaded[1].asMoveInstruction().getPathProfile("SIMPLE") == "FINE"
        assert loaded[0].asMoveInstruction().getPathProfileOverrides() == {}
        assert loaded[2].asMoveInstruction().getPathProfileOverrides() == {}

    def test_xml_roundtrip(self):
        """Test XML string serialization roundtrip."""
        original = make_test_program()

        xml = composite_instruction_to_xml(original)
        assert isinstance(xml, str)
        assert len(xml) > 0
        assert "<?xml" in xml

        restored = composite_instruction_from_xml(xml)
        assert restored.size() == original.size()
        assert restored.getProfile() == original.getProfile()

    def test_file_roundtrip(self):
        """Test file serialization roundtrip."""
        original = make_test_program()

        with tempfile.TemporaryDirectory() as tmpdir:
            path = Path(tmpdir) / "program.xml"

            assert composite_instruction_to_file(original, path) is None
            assert path.exists()
            assert path.stat().st_size > 0

            restored = composite_instruction_from_file(str(path))  # str and PathLike alike
            assert restored.size() == original.size()

    def test_binary_roundtrip(self):
        """Test binary serialization roundtrip."""
        original = make_test_program()

        binary = composite_instruction_to_binary(original)
        assert isinstance(binary, bytes)
        assert len(binary) > 0

        restored = composite_instruction_from_binary(binary)
        assert restored.size() == original.size()

    def test_waypoint_data_preserved(self):
        """Test that waypoint data survives roundtrip."""
        original = make_test_program()

        xml = composite_instruction_to_xml(original)
        restored = composite_instruction_from_xml(xml)

        # Check first waypoint
        orig_inst = original[0].asMoveInstruction()
        rest_inst = restored[0].asMoveInstruction()

        orig_wp = orig_inst.getWaypoint().asJointWaypoint()
        rest_wp = rest_inst.getWaypoint().asJointWaypoint()

        np.testing.assert_array_almost_equal(orig_wp.getPosition(), rest_wp.getPosition())
        assert orig_wp.getJointIds() == rest_wp.getJointIds()

    def test_empty_program(self):
        """Test serialization of empty program."""
        program = CompositeInstruction("EMPTY")

        xml = composite_instruction_to_xml(program)
        restored = composite_instruction_from_xml(xml)

        assert restored.size() == 0
        assert restored.getProfile() == "EMPTY"


def make_test_environment():
    """Build an Environment from the lbr_iiwa support model (tesseract's support data)."""
    base = get_tesseract_support_path() / "urdf"
    env = Environment()
    assert env.init(
        (base / "lbr_iiwa_14_r820.urdf").read_text(),
        (base / "lbr_iiwa_14_r820.srdf").read_text(),
        GeneralResourceLocator(paths=[get_tesseract_resource_path()]),
    )
    return env


def _env_fingerprint(env):
    return (
        sorted(env.getLinkIds()),
        sorted(env.getJointIds()),
        sorted(env.getActiveLinkIds()),
    )


class TestEnvironmentSerialization:
    """Round-trip the full Environment (scene graph + command history + resource locator).

    Regression for a writer/reader type asymmetry: the writers serialized a *concrete*
    `Environment` while the readers deserialized a *polymorphic* `shared_ptr<Environment>`
    (``is_polymorphic<Environment>`` is true), so the reader misparsed the stream and every
    ``environment_from_*`` failed with "Trying to load a registered polymorphic type with an
    unregistered polymorphic cast". Both sides must use ``shared_ptr<Environment>`` — as
    tesseract's own C++ ``EnvironmentSerializeUnit`` test does.
    """

    def test_binary_roundtrip(self):
        env = make_test_environment()
        restored = environment_from_binary(environment_to_binary(env))
        assert _env_fingerprint(restored) == _env_fingerprint(env)

    def test_xml_roundtrip(self):
        env = make_test_environment()
        restored = environment_from_xml(environment_to_xml(env))
        assert _env_fingerprint(restored) == _env_fingerprint(env)

    def test_file_roundtrip(self):
        env = make_test_environment()
        with tempfile.TemporaryDirectory() as d:
            path = str(Path(d) / "env.xml")
            environment_to_file(env, path)
            restored = environment_from_file(path)
        assert _env_fingerprint(restored) == _env_fingerprint(env)

    def test_roundtrip_preserves_contact_manager(self):
        """The deserialized env must still produce a working discrete contact manager —
        the polymorphic ResourceLocator load is exactly what the asymmetry broke."""
        env = make_test_environment()
        restored = environment_from_binary(environment_to_binary(env))
        restored.clearCachedDiscreteContactManager()
        assert restored.getDiscreteContactManager() is not None


class TestFileContract:
    """Every *_to_file writes exactly `path` and raises OSError on failure; *_from_file too."""

    def test_writes_the_path_as_named(self, tmp_path):
        path = tmp_path / "program"  # no suffix: upstream's writer would have appended one
        composite_instruction_to_file(make_test_program(), path)
        assert path.exists()
        assert composite_instruction_from_file(path).size() == make_test_program().size()

    def test_unwritable_path_raises_os_error(self, tmp_path):
        with pytest.raises(OSError) as info:
            composite_instruction_to_file(make_test_program(), tmp_path / "missing" / "program.xml")
        assert info.value.filename == str(tmp_path / "missing" / "program.xml")
        with pytest.raises(OSError):
            environment_to_file(make_test_environment(), tmp_path / "missing" / "env.xml")

    def test_missing_file_raises_os_error(self, tmp_path):
        with pytest.raises(FileNotFoundError):
            composite_instruction_from_file(tmp_path / "nope.xml")
        with pytest.raises(FileNotFoundError):
            environment_from_file(tmp_path / "nope.xml")
