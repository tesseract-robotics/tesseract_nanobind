"""scripts/native_stack.py: every platform's vcpkg install gets the shared port overlays."""

import importlib.util
import json
import re
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
_spec = importlib.util.spec_from_file_location("native_stack", REPO / "scripts" / "native_stack.py")
native_stack = importlib.util.module_from_spec(_spec)
sys.modules["native_stack"] = native_stack
_spec.loader.exec_module(native_stack)

OMPL_PORT = native_stack.PORT_OVERLAYS_COMMON / "ompl"
TRIPLETS = ["arm64-osx-dynamic-release", "x64-linux-dynamic-release", "x64-windows-release"]


def _stack(tmp_path: Path, triplet: str, monkeypatch) -> "native_stack.Stack":
    monkeypatch.setattr(native_stack, "require_tool", lambda name: name)
    libomp = tmp_path / "libomp"
    (libomp / "include").mkdir(parents=True, exist_ok=True)
    (libomp / "lib").mkdir(exist_ok=True)
    (libomp / "include" / "omp.h").touch()
    (libomp / "lib" / "libomp.dylib").touch()
    stack = native_stack.Stack(
        triplet=triplet,
        root=tmp_path / "root",
        binary_cache=tmp_path / "cache",
        libomp_prefix=libomp,
    )
    stack.planning_port_overlays().mkdir(parents=True)
    return stack


@pytest.mark.parametrize("triplet", TRIPLETS)
def test_vcpkg_install_gets_the_common_port_overlays(tmp_path, monkeypatch, triplet):
    """The common overlays (kubazip's pinned archive) reach the install on every host."""
    stack = _stack(tmp_path, triplet, monkeypatch)
    calls = []
    monkeypatch.setattr(native_stack, "ensure_vcpkg", lambda stack, revision, repository: None)
    monkeypatch.setattr(native_stack, "run", lambda args, env=None, cwd=None: calls.append(args))
    native_stack.build_vcpkg(stack)
    (args,) = calls
    assert f"--overlay-ports={native_stack.PORT_OVERLAYS_COMMON}" in args


@pytest.mark.parametrize("triplet", TRIPLETS)
def test_vcpkg_identity_covers_the_common_port_overlays(tmp_path, monkeypatch, triplet):
    """Editing a common overlay changes the vcpkg stage's identity on every host."""
    stack = _stack(tmp_path, triplet, monkeypatch)
    monkeypatch.setattr(native_stack, "tool_version", lambda *args: args[0])
    digested = []
    monkeypatch.setattr(native_stack, "digest_paths", lambda *paths: digested.append(paths) or "")
    native_stack.vcpkg_identity(stack)
    assert any(native_stack.PORT_OVERLAYS_COMMON in paths for paths in digested)


def test_kubazip_overlay_pins_its_source_by_commit():
    """kubazip's archive is fetched by commit, not by a tag upstream can move.

    kuba--/zip rewrote its history on 2026-11-20 and re-created every tag on the rewritten
    commits; GitHub's archive of `v0.3.15` changed bytes, and the SHA512 in vcpkg 2026.10.16's
    port no longer matched it (microsoft/vcpkg#55200).
    """
    port = native_stack.PORT_OVERLAYS_COMMON / "kubazip"
    portfile = (port / "portfile.cmake").read_text()
    (ref,) = re.findall(r"^\s*REF\s+(\S+)\s*$", portfile, re.MULTILINE)
    assert re.fullmatch(r"[0-9a-f]{40}", ref), ref
    (sha512,) = re.findall(r"^\s*SHA512\s+(\S+)\s*$", portfile, re.MULTILINE)
    assert re.fullmatch(r"[0-9a-f]{128}", sha512), sha512
    manifest = json.loads((port / "vcpkg.json").read_text())
    assert manifest["name"] == "kubazip"


def test_vcpkg_stage_installs_into_a_fresh_tree(tmp_path, monkeypatch):
    """A tree installed from other inputs is dropped before `vcpkg install`.

    vcpkg install leaves an installed port as it is, whatever version the overlays now declare:
    on a tree with OMPL 1.7.0 it reports "already installed", and the stage would then record the
    identity of the new inputs over the old library.
    """
    stack = _stack(tmp_path, TRIPLETS[0], monkeypatch)
    stale = stack.vcpkg_prefix / "lib" / "libompl.1.7.0.dylib"
    stale.parent.mkdir(parents=True)
    stale.touch()
    present_at_install = []
    monkeypatch.setattr(native_stack, "ensure_vcpkg", lambda stack, revision, repository: None)
    monkeypatch.setattr(
        native_stack,
        "run",
        lambda args, env=None, cwd=None: present_at_install.append(stale.exists()),
    )
    native_stack.build_vcpkg(stack)
    assert present_at_install == [False]


def test_one_ompl_2_port_serves_every_platform():
    """The common overlay is the only ompl port, so no platform can stay behind on another one."""
    ports = sorted(native_stack.WORKFLOWS.glob("vcpkg_overlays*/ompl"))
    assert ports == [OMPL_PORT]
    assert json.loads((OMPL_PORT / "vcpkg.json").read_text())["version"] == "2.0.3"
    portfile = (OMPL_PORT / "portfile.cmake").read_text()
    assert re.search(r'^\s*REF\s+"\$\{VERSION\}"\s*$', portfile, re.MULTILINE)


def test_ompl_port_builds_neither_vamp_nor_the_python_module():
    """Both are ON by default in OMPL 2 and need submodules a release archive does not carry."""
    portfile = (OMPL_PORT / "portfile.cmake").read_text()
    assert "-DOMPL_BUILD_VAMP=OFF" in portfile
    assert "-DOMPL_BUILD_PYTHON_BINDINGS=OFF" in portfile


def test_ompl_port_shares_the_rng_state_on_msvc():
    """MSVC gets a static planner library and the shared ompl_runtime DLL.

    x64-windows-release links dynamically, so OMPL 2's OMPL_BUILD_SHARED has to be forced off:
    a shared ompl.dll exports no symbols. The runtime patch adds its DLL in the static branch.
    """
    portfile = (OMPL_PORT / "portfile.cmake").read_text()
    (msvc,) = re.findall(
        r"if\(VCPKG_TARGET_IS_WINDOWS AND NOT VCPKG_TARGET_IS_MINGW\)\n(.*?)\nendif\(\)",
        portfile,
        re.DOTALL,
    )
    assert "vcpkg_check_linkage(ONLY_DYNAMIC_LIBRARY)" in msvc
    assert "set(OMPL_BUILD_SHARED OFF)" in msvc
    # The computed value must not be assigned again after the MSVC override.
    assert portfile.index("string(COMPARE EQUAL") < portfile.index("set(OMPL_BUILD_SHARED OFF)")
    for patch in ("0001-disable-pkgconfig.patch", "0002-msvc-shared.patch"):
        assert re.search(rf"^\s*{re.escape(patch)}\s*$", portfile, re.MULTILINE), patch
    runtime = (OMPL_PORT / "0002-msvc-shared.patch").read_text()
    for source in ("RandomNumbers", "ProlateHyperspheroid", "GeometricEquations", "Console"):
        assert f"/util/src/{source}.cpp" in runtime, source
