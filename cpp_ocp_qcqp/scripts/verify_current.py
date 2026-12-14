"""Read and check the formal installed artifact; does not run a closed-loop study.

Loads only the selected installed DLL and its colocated runtime to inspect real
native mode arguments. Run build_current.py first to generate the local release
and build manifests; this source distribution ships no controller binary.
"""
from __future__ import annotations
import argparse
import json
import re
from pathlib import Path
from build_current import CPP, ROOT, sha, verify_package, inspect_dll

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--dll", type=Path, default=CPP / "build/current/rss_cpp_bridge.dll")
    args = ap.parse_args()
    dll = args.dll.resolve()
    manifest = json.loads((dll.parent / "build_manifest.json").read_text())
    release = json.loads((CPP / "current_release.json").read_text())
    assert sha(dll) == manifest["sha256"] == release["sha256"], "DLL/release hash mismatch"
    deps = Path(manifest["dependency_package"])
    deps = deps if deps.is_absolute() else CPP / deps
    verify_package(deps)
    assert sha(deps / "provenance.json") == manifest["dependency_provenance_sha256"]
    for rel, expected in manifest["source_sha256"].items():
        assert sha(ROOT / rel) == expected, f"Source drift: {rel}"
    assert sha(CPP / "CMakeLists.txt") == manifest["cmake_sha256"]
    for name, expected in manifest["runtime_dependencies"].items():
        assert sha(dll.parent / name) == expected, f"Runtime hash mismatch: {name}"
    inspected = inspect_dll(dll)
    assert inspected["native_settings"] == manifest["native_settings"]
    assert inspected["abi_sizes"] == manifest["abi_sizes"] == release["abi_sizes"]
    assert inspected["horizon"] == manifest["horizon"] == release["horizon"] == 20
    assert inspected["abi_info"] == manifest["abi_info"] == release["abi_info"]
    assert inspected['velocity_dimensions'] == manifest['velocity_dimensions'] == release['velocity_dimensions'], "Native velocity dimensions mismatch"
    assert inspected['position_dimensions'] == manifest['position_dimensions'] == release['position_dimensions']
    assert inspected['velocity_entry_dimensions'] == manifest['velocity_entry_dimensions'] == release['velocity_entry_dimensions']
    assert inspected['velocity_native_settings'] == manifest['velocity_native_settings'] == release['velocity_native_settings']
    assert inspected['removed_velocity6_rejected'] == manifest['removed_velocity6_rejected'] == release['removed_velocity6_rejected'] is True
    records = json.loads((dll.parent / 'build.log').read_text(encoding='utf-8'))
    ctest = [r for r in records if Path(r['command'][0]).stem.lower() == 'ctest']
    assert ctest and ctest[-1]['exit_code'] == 0, 'Missing successful CTest record'
    counts = re.search(r'(\d+) tests? failed out of (\d+)', ctest[-1]['stdout'])
    assert counts and int(counts.group(1)) == 0 and int(counts.group(2)) > 0, 'Invalid CTest result'
    assert manifest["native_tests_passed"] == release["native_tests_passed"] == int(counts.group(2))
    assert manifest['tracking_modes'] == release['tracking_modes'] == ['position', 'velocity']
    assert manifest['default_tracking_mode'] == release['default_tracking_mode'] == 'position'
    assert manifest['tracking_state_dimensions'] == release['tracking_state_dimensions'] == {'position':6, 'velocity':3}
    assert manifest['velocity_implementation'] == release['velocity_implementation'] == 'reduced3_only'
    assert manifest['velocity_state_dimension'] == release['velocity_state_dimension'] == 3
    assert manifest['legacy_velocity_6d_available'] == release['legacy_velocity_6d_available'] is False
    assert manifest['velocity_selection'] == release['velocity_selection'] == 'tracking_mode_only'
    print(json.dumps(dict(verified=True, dll=str(dll), sha256=sha(dll),
                         scope="artifact/source/dependency/ABI and real default arguments; no timing or hardware claim",
                         **inspected), indent=2))

if __name__ == "__main__":
    main()
