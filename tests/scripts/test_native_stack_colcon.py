"""scripts/native_stack.py: the colcon cmake args the wheel build relies on."""

import importlib.util
import json
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
_spec = importlib.util.spec_from_file_location("native_stack", REPO / "scripts" / "native_stack.py")
native_stack = importlib.util.module_from_spec(_spec)
sys.modules["native_stack"] = native_stack
_spec.loader.exec_module(native_stack)


def _cmake_args(tmp_path: Path, triplet: str, monkeypatch) -> list[str]:
    # The args are under test, not the machine: colcon need not be installed.
    monkeypatch.setattr(native_stack, "require_tool", lambda name: name)
    # openmp_args checks the libomp prefix's two files exist; empty stand-ins satisfy it.
    libomp = tmp_path / "libomp"
    (libomp / "include").mkdir(parents=True)
    (libomp / "lib").mkdir()
    (libomp / "include" / "omp.h").touch()
    (libomp / "lib" / "libomp.dylib").touch()
    stack = native_stack.Stack(
        triplet=triplet,
        root=tmp_path / "root",
        binary_cache=tmp_path / "cache",
        libomp_prefix=libomp,
    )
    args, _env = native_stack.colcon_command(stack)
    return args[args.index("--cmake-args") + 1 :]


def test_macos_build_ignores_homebrew_prefixes(tmp_path, monkeypatch):
    assert "-DCMAKE_IGNORE_PREFIX_PATH=/opt/homebrew;/usr/local" in _cmake_args(
        tmp_path, "arm64-osx-dynamic-release", monkeypatch
    )


def test_coal_is_built_without_python_tests_docs_or_qhull(tmp_path, monkeypatch):
    coal = native_stack.PACKAGE_CMAKE_ARGS["coal"]
    for flag in (
        "-DBUILD_PYTHON_INTERFACE=OFF",
        "-DBUILD_TESTING=OFF",
        "-DINSTALL_DOCUMENTATION=OFF",
        "-DCOAL_HAS_QHULL=OFF",
        "-DCOAL_BACKWARD_COMPATIBILITY_WITH_HPP_FCL=OFF",
    ):
        assert flag in coal
    assert native_stack.PACKAGE_CMAKE_ARGS["tesseract_collision_coal"] == (
        "-DTESSERACT_ENABLE_BENCHMARKING=OFF",
    )


@pytest.mark.parametrize(
    "triplet", ["arm64-osx-dynamic-release", "x64-linux-dynamic-release", "x64-windows-release"]
)
def test_coal_args_reach_coal_only(tmp_path, monkeypatch, triplet):
    """The Coal options go to coal and its plugin through the meta file, not to every package."""
    args = _cmake_args(tmp_path, triplet, monkeypatch)
    for flags in native_stack.PACKAGE_CMAKE_ARGS.values():
        assert not set(flags) & set(args)
    # On osx the stack needs a libomp prefix; _stack's stand-in satisfies it.
    stack = _stack(tmp_path, triplet, monkeypatch)
    full, _env = native_stack.colcon_command(stack)
    assert full[full.index("--metas") + 1] == str(stack.colcon_meta)


def test_colcon_meta_names_each_package_args(tmp_path, monkeypatch):
    monkeypatch.setattr(native_stack, "require_tool", lambda name: name)
    stack = native_stack.Stack(
        triplet="x64-linux-dynamic-release",
        root=tmp_path / "root",
        binary_cache=tmp_path / "cache",
        libomp_prefix=None,
    )
    stack.vcpkg_prefix.mkdir(parents=True)
    stack.src.mkdir(parents=True)
    monkeypatch.setattr(native_stack, "run", lambda args, env=None, cwd=None: None)
    native_stack.build_colcon(stack)
    meta = json.loads(stack.colcon_meta.read_text())
    assert meta == {
        "names": {
            name: {"cmake-args": list(flags)}
            for name, flags in native_stack.PACKAGE_CMAKE_ARGS.items()
        }
    }


def test_colcon_without_sources_names_the_sources_stage(tmp_path, monkeypatch):
    monkeypatch.setattr(native_stack, "require_tool", lambda name: name)
    stack = native_stack.Stack(
        triplet="x64-linux-dynamic-release",
        root=tmp_path / "root",
        binary_cache=tmp_path / "cache",
        libomp_prefix=None,
    )
    stack.vcpkg_prefix.mkdir(parents=True)
    monkeypatch.setattr(native_stack, "run", lambda args, env=None, cwd=None: None)
    with pytest.raises(native_stack.MissingInputError, match="sources stage"):
        native_stack.build_colcon(stack)


@pytest.mark.parametrize(
    "triplet", ["arm64-osx-dynamic-release", "x64-linux-dynamic-release", "x64-windows-release"]
)
def test_no_build_directory_is_the_plugin_search_path(tmp_path, monkeypatch, triplet):
    args = _cmake_args(tmp_path, triplet, monkeypatch)
    for variable in (
        "TESSERACT_CONTACT_MANAGERS_PLUGIN_PATH",
        "TESSERACT_KINEMATICS_PLUGIN_PATH",
        "TESSERACT_VISUALIZATION_PLUGIN_PATH",
        "TESSERACT_TASK_COMPOSER_PLUGIN_PATH",
    ):
        assert f"-D{variable}=@PLUGIN_PATH@" in args


def _stack(tmp_path: Path, triplet: str, monkeypatch) -> "native_stack.Stack":
    monkeypatch.setattr(native_stack, "require_tool", lambda name: name)
    libomp = tmp_path / "libomp"
    (libomp / "include").mkdir(parents=True, exist_ok=True)
    (libomp / "lib").mkdir(exist_ok=True)
    (libomp / "include" / "omp.h").touch()
    (libomp / "lib" / "libomp.dylib").touch()
    return native_stack.Stack(
        triplet=triplet,
        root=tmp_path / "root",
        binary_cache=tmp_path / "cache",
        libomp_prefix=libomp,
    )


@pytest.mark.parametrize("triplet", ["arm64-osx-dynamic-release", "x64-osx-dynamic-release"])
def test_macos_colcon_environment_carries_the_deployment_target(tmp_path, monkeypatch, triplet):
    """Every compiler and nested CMake configure colcon starts inherits the target.

    trajopt's osqp, osqp_eigen_ext, piqp and qpoases build through ExternalProject_Add, which
    forwards no CMAKE_OSX_DEPLOYMENT_TARGET: without the environment variable those libraries
    were built for the host's macOS and the repaired wheel's tag rose with them.
    """
    _args, env = native_stack.colcon_command(_stack(tmp_path, triplet, monkeypatch))
    assert env["MACOSX_DEPLOYMENT_TARGET"] == native_stack.OSX_DEPLOYMENT_TARGET


@pytest.mark.parametrize("triplet", ["arm64-osx-dynamic-release", "x64-osx-dynamic-release"])
def test_macos_binding_build_carries_the_deployment_target(tmp_path, monkeypatch, triplet):
    """The binding's pip build gets the same target (scikit-build-core tags the wheel from it)."""
    env = _stack(tmp_path, triplet, monkeypatch).binding_env()
    assert env["MACOSX_DEPLOYMENT_TARGET"] == native_stack.OSX_DEPLOYMENT_TARGET


@pytest.mark.parametrize("triplet", ["x64-linux-dynamic-release", "x64-windows-release"])
def test_other_platforms_get_no_macos_deployment_target(tmp_path, monkeypatch, triplet):
    stack = _stack(tmp_path, triplet, monkeypatch)
    _args, env = native_stack.colcon_command(stack)
    assert "MACOSX_DEPLOYMENT_TARGET" not in env
    assert "MACOSX_DEPLOYMENT_TARGET" not in stack.binding_env()


@pytest.mark.parametrize("triplet", ["arm64-osx-dynamic-release", "x64-osx-dynamic-release"])
def test_vcpkg_osx_triplets_declare_the_same_deployment_target(triplet):
    """vcpkg reads its target from the triplet overlay, a CMake file; it must agree."""
    text = (native_stack.TRIPLET_OVERLAYS / f"{triplet}.cmake").read_text()
    assert f"set(VCPKG_OSX_DEPLOYMENT_TARGET {native_stack.OSX_DEPLOYMENT_TARGET})" in text
