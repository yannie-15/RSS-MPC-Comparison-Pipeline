"""Build/check the formal SPEED_ABS bridge with project-local matched native inputs.

A fresh staging directory is configured with GCC; --no-install leaves current
untouched. The default installs the checked DLL and its runtime dependency.
Production dependencies never use historical experiment builds or research
directories. All native test sources are project-local, including the velocity objective test.
"""
from __future__ import annotations
import argparse
import ctypes
import datetime
import hashlib
import json
import os
import re
from pathlib import Path
import shutil
import subprocess

CPP = Path(__file__).resolve().parents[1]
ROOT = CPP.parent

def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def tool(name, explicit=None):
    p = Path(explicit) if explicit else Path("C:/msys64/ucrt64/bin") / (name + ".exe")
    if p.is_file():
        return p.resolve().as_posix()
    found = shutil.which(name)
    if not found:
        raise RuntimeError(f"Required tool {name} was not found; specify its path.")
    return Path(found).resolve().as_posix()

def ninja_tool(explicit=None):
    candidate = explicit or shutil.which("ninja")
    if not candidate:
        raise RuntimeError("Ninja was not found on PATH; pass --ninja /path/to/ninja.exe.")
    path = Path(candidate).resolve()
    if not path.is_file():
        raise RuntimeError(f"Ninja executable does not exist: {path}")
    return path.as_posix()

def verify_package(deps):
    data = json.loads((deps / "provenance.json").read_text(encoding="utf-8"))
    failures = [rel for rel, expected in data["files_sha256"].items()
                if not (deps / rel).is_file() or sha(deps / rel) != expected]
    if failures:
        raise RuntimeError(f"Native dependency hash mismatch: {failures}")
    return data

class Config(ctypes.Structure):
    _fields_ = [("dt", ctypes.c_double), ("wheels", ctypes.c_double * 8),
                ("q", ctypes.c_double * 9), ("r", ctypes.c_double * 9),
                ("vmax", ctypes.c_double), ("rate", ctypes.c_double),
                ("prox", ctypes.c_double), ("legacy_tol", ctypes.c_double),
                ("legacy_iter", ctypes.c_int32)]

def inspect_dll(path):
    # Keep the handle alive for every load/inspection, including Python 3.8+.
    directory = os.add_dll_directory(str(path.parent)) if hasattr(os, "add_dll_directory") else None
    lib = ctypes.CDLL(str(path))
    for name in ("rss_cpp_config_size", "rss_cpp_result_size", "rss_cpp_result_v2_size"):
        getattr(lib, name).restype = ctypes.c_size_t
    lib.rss_cpp_horizon.restype = ctypes.c_int32
    lib.rss_cpp_wheel_count.restype = ctypes.c_int32
    lib.rss_cpp_abi_info_json.restype = ctypes.c_char_p
    horizon = lib.rss_cpp_horizon()
    abi_info = json.loads(lib.rss_cpp_abi_info_json())
    if horizon <= 0 or abi_info['horizon'] != horizon or lib.rss_cpp_wheel_count() != 4:
        raise RuntimeError('Compiled horizon metadata mismatch')
    lib.rss_cpp_create_with_hpipm_mode.argtypes = [ctypes.POINTER(Config), ctypes.c_int32, ctypes.c_char_p]
    lib.rss_cpp_create_with_hpipm_mode.restype = ctypes.c_void_p
    lib.rss_cpp_hpipm_settings_json.argtypes = [ctypes.c_void_p]
    lib.rss_cpp_hpipm_settings_json.restype = ctypes.c_char_p
    lib.rss_cpp_destroy.argtypes = [ctypes.c_void_p]
    lib.rss_cpp_create_v2.argtypes = [ctypes.POINTER(Config), ctypes.c_int32,
        ctypes.c_char_p, ctypes.c_char_p, ctypes.c_char_p, ctypes.POINTER(ctypes.c_double)]
    lib.rss_cpp_create_v2.restype = ctypes.c_void_p
    lib.rss_cpp_create_with_tracking_mode.argtypes = [ctypes.POINTER(Config), ctypes.c_int32,
        ctypes.c_char_p, ctypes.c_char_p, ctypes.POINTER(ctypes.c_double)]
    lib.rss_cpp_create_with_tracking_mode.restype = ctypes.c_void_p
    lib.rss_cpp_dimensions_json.argtypes = [ctypes.c_void_p]
    lib.rss_cpp_dimensions_json.restype = ctypes.c_char_p
    config = Config(.01, (ctypes.c_double * 8)(.3275,.1675,-.3275,.1675,-.3275,-.1675,.3275,-.1675),
                    (ctypes.c_double * 9)(30,0,0,0,30,0,0,0,1),
                    (ctypes.c_double * 9)(.3,0,0,0,.3,0,0,0,.3), 5, 15.707963267948966, .01, 123, 999)
    settings = {}
    position_dimensions = None
    for name in (None, b"default", b"speed_abs", b"robust"):
        handle = lib.rss_cpp_create_with_hpipm_mode(ctypes.byref(config), 2, name)
        if not handle:
            raise RuntimeError(f"Could not construct mode {name!r}")
        try:
            settings["null" if name is None else name.decode()] = json.loads(lib.rss_cpp_hpipm_settings_json(handle))
            if name is None:
                position_dimensions = json.loads(lib.rss_cpp_dimensions_json(handle))
        finally:
            lib.rss_cpp_destroy(handle)
    if not all(settings[k]["mode"] == "speed_abs" for k in ("null", "default", "speed_abs")):
        raise RuntimeError("Formal default is not SPEED_ABS")
    if settings["robust"]["mode"] != "robust":
        raise RuntimeError("Explicit ROBUST selection failed")
    if len(position_dimensions['stages']) != horizon + 1:
        raise RuntimeError('Live problem does not have the reported horizon')
    if any(stage['nx'] != 6 for stage in position_dimensions['stages']):
        raise RuntimeError("Position must retain the six-state native OCP")
    dimensions = {}
    qv = (ctypes.c_double * 9)(1,0,0,0,1,0,0,0,1)
    constructors = {
        'task_constructor': lambda: lib.rss_cpp_create_with_tracking_mode(
            ctypes.byref(config), 2, b'speed_abs', b'velocity', qv),
        'v2_default': lambda: lib.rss_cpp_create_v2(
            ctypes.byref(config), 2, b'speed_abs', b'velocity', None, qv),
        'v2_reduced3_compatibility': lambda: lib.rss_cpp_create_v2(
            ctypes.byref(config), 2, b'speed_abs', b'velocity', b'reduced3', qv),
    }
    for name, constructor in constructors.items():
        handle = constructor()
        if not handle: raise RuntimeError(f"Could not construct velocity entry {name}")
        try:
            dimensions[name] = json.loads(lib.rss_cpp_dimensions_json(handle))
            if len(dimensions[name]['stages']) != horizon + 1:
                raise RuntimeError('Velocity live horizon mismatch')
            if any(s['nx'] != 3 for s in dimensions[name]['stages']):
                raise RuntimeError("Every velocity entry must use the three-state native OCP")
        finally: lib.rss_cpp_destroy(handle)
    if not all(value == dimensions['v2_default'] for value in dimensions.values()):
        raise RuntimeError('Velocity entry points have inconsistent live dimensions or memory')
    removed = lib.rss_cpp_create_v2(ctypes.byref(config), 2, b'speed_abs', b'velocity', b'legacy6', qv)
    if removed:
        lib.rss_cpp_destroy(removed)
        raise RuntimeError('Removed six-state velocity request was accepted')
    velocity_settings = {}
    for name in (None, b'default', b'speed_abs', b'robust'):
        handle = lib.rss_cpp_create_v2(ctypes.byref(config), 2, name, b'velocity', None, qv)
        if not handle: raise RuntimeError(f'Could not construct velocity native mode {name!r}')
        try:
            velocity_settings['null' if name is None else name.decode()] = json.loads(lib.rss_cpp_hpipm_settings_json(handle))
        finally: lib.rss_cpp_destroy(handle)
    if not all(velocity_settings[k]['mode'] == 'speed_abs' for k in ('null', 'default', 'speed_abs')):
        raise RuntimeError('Velocity formal default is not SPEED_ABS')
    if velocity_settings['robust']['mode'] != 'robust':
        raise RuntimeError('Velocity explicit ROBUST selection failed')
    return dict(horizon=horizon, abi_info=abi_info,
                abi_sizes=dict(config=lib.rss_cpp_config_size(), result=lib.rss_cpp_result_size(), result_v2=lib.rss_cpp_result_v2_size()),
                native_settings=settings, velocity_native_settings=velocity_settings,
                position_dimensions=position_dimensions, velocity_dimensions={'reduced3': dimensions['v2_default']},
                velocity_entry_dimensions=dimensions, removed_velocity6_rejected=True)

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--build-dir", type=Path, default=CPP / "build/staging_speed_abs_k20")
    ap.add_argument("--native-deps", type=Path, default=CPP / "deps/speed_abs_native_20261209")
    ap.add_argument("--cxx")
    ap.add_argument("--ninja")
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--horizon", type=int, default=20)
    ap.add_argument("--no-install", action="store_true")
    args = ap.parse_args()
    if args.horizon < 1: raise ValueError("horizon must be positive")
    if not args.no_install and args.horizon != 20:
        raise ValueError("Only the formal K20 build may be installed; use --no-install for another horizon")
    build, deps = args.build_dir.resolve(), args.native_deps.resolve()
    current = CPP / "build/current"
    if build == current.resolve():
        raise RuntimeError("Use a staging build directory; current is an installed artifact directory.")
    package = verify_package(deps)
    cxx = tool("g++", args.cxx)
    ninja = ninja_tool(args.ninja)
    build.mkdir(parents=True, exist_ok=True)
    commands = [["cmake", "-S", str(CPP), "-B", str(build), "-G", "Ninja",
                 f"-DCMAKE_MAKE_PROGRAM={ninja}", f"-DCMAKE_CXX_COMPILER={cxx}",
                 "-DCMAKE_BUILD_TYPE=Release", "-DRSS_BUILD_TESTS=ON", "-DRSS_BUILD_PIPELINE_BRIDGE=ON",
                 f"-DRSS_NATIVE_DEPENDENCY_DIR={deps.as_posix()}", f"-DRSS_CPP_PREDICTION_HORIZON={args.horizon}"],
                ["cmake", "--build", str(build), "--parallel", str(args.jobs)],
                ["ctest", "--test-dir", str(build), "--output-on-failure", "--timeout", "60"],
                [os.sys.executable, "-B", str(CPP / "scripts/audit_horizon.py"), "--dll", str(build / "rss_cpp_bridge.dll")]]
    records = []
    env = os.environ.copy()
    # Compiler subprocesses need GCC's own support DLLs. Native test processes
    # receive only the staged runtime plus the caller's ordinary PATH.
    runtime_env = env.copy()
    runtime_env["PATH"] = str(build) + os.pathsep + env.get("PATH", "")
    env["PATH"] = str(Path(cxx).parent) + os.pathsep + runtime_env["PATH"]
    for index, command in enumerate(commands):
        result = subprocess.run(command, capture_output=True, text=True, errors="replace",
                                env=runtime_env if index >= 2 else env)
        records.append(dict(command=command, exit_code=result.returncode, stdout=result.stdout, stderr=result.stderr))
        (build / "build.log").write_text(json.dumps(records, indent=2) + "\n", encoding="utf-8")
        if result.returncode:
            raise RuntimeError(f"Build/check failed; see {build / 'build.log'}")
    dll = build / "rss_cpp_bridge.dll"
    inspection = inspect_dll(dll)
    if inspection["horizon"] != args.horizon:
        raise RuntimeError("The built DLL does not match the requested horizon")
    test_count_match = re.search(r'\d+ tests? failed out of (\d+)', records[2]['stdout'])
    native_tests_passed = int(test_count_match.group(1)) if test_count_match else None
    manifest = dict(profile=f"formal_speed_abs_FZ_wheel1e5_velocity3_only_K{args.horizon}", tracking_modes=['position', 'velocity'],
                    tracking_state_dimensions={'position':6, 'velocity':3}, velocity_implementation='reduced3_only',
                    velocity_state_dimension=3, legacy_velocity_6d_available=False,
                    velocity_selection='tracking_mode_only',
                    default_tracking_mode='position', created_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
                    dll=str(current / dll.name) if not args.no_install else str(dll), sha256=sha(dll),
                    compiler=subprocess.check_output([cxx, "--version"], text=True).splitlines()[0],
                    compiler_path=cxx, commands=commands, native_tests_passed=native_tests_passed,
                    flags="-O2 -DNDEBUG -DTARGET_GENERIC -DUSE_C99_MATH -std=c++17; static libgcc/libstdc++",
                    dependency_package=str(deps.relative_to(CPP)) if deps.is_relative_to(CPP) else str(deps),
                    dependency_provenance_sha256=sha(deps / "provenance.json"),
                    prebuilt_native_inputs=package.get("prebuilt_inputs", {}),
                    runtime_dependencies={"libwinpthread-1.dll":sha(build / "libwinpthread-1.dll")},
                    source_sha256={str(p.relative_to(ROOT)):sha(p) for folder in ("src", "include", "tests", "examples", "scripts")
                                   for p in sorted((CPP / folder).rglob("*")) if p.is_file() and p.suffix in (".cpp", ".hpp", ".h", ".py")},
                    cmake_sha256=sha(CPP / "CMakeLists.txt"), no_native_parameter_overrides=True,
                    thresholds=dict(original_wheel_mps=1e-5, original_cone_m2ps2=1e-6,
                                    state_consistency=1e-8, convex_anchor=1e-8, actuator_relative_factor=1.000001),
                    **inspection)
    manifest["horizon_diagnostic_audit"] = json.loads(records[3]["stdout"])
    (build / "build_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    if not args.no_install:
        current.mkdir(parents=True, exist_ok=True)
        for name in ("rss_cpp_bridge.dll", "libwinpthread-1.dll", "build_manifest.json", "build.log", "bridge.map"):
            shutil.copy2(build / name, current / name)
        release = dict(profile=manifest["profile"], horizon=inspection["horizon"], abi_info=inspection["abi_info"],
                       abi_sizes=inspection["abi_sizes"], tracking_modes=manifest['tracking_modes'],
                       tracking_state_dimensions=manifest['tracking_state_dimensions'],
                       velocity_implementation=manifest['velocity_implementation'],
                       velocity_state_dimension=3, legacy_velocity_6d_available=False,
                       velocity_selection='tracking_mode_only',
                       velocity_dimensions=inspection['velocity_dimensions'],
                       position_dimensions=inspection['position_dimensions'],
                       velocity_entry_dimensions=inspection['velocity_entry_dimensions'],
                       velocity_native_settings=inspection['velocity_native_settings'],
                       removed_velocity6_rejected=inspection['removed_velocity6_rejected'],
                       default_tracking_mode='position', dll="build/current/rss_cpp_bridge.dll", sha256=manifest["sha256"],
                       default_hpipm_mode="speed_abs", native_argument_policy="selected mode set_default only; no overrides",
                       hpipm=dict(mode="SPEED_ABS", native_arguments=inspection["native_settings"]["speed_abs"],
                                  explicit_robust_native_arguments=inspection["native_settings"]["robust"]),
                       explicit_robust_available=True, outer_iterations_default=2,
                       legacy_c_constructor_outer_iterations=3, build_manifest="build/current/build_manifest.json",
                       dependency_package=manifest["dependency_package"], runtime_dependencies=manifest["runtime_dependencies"],
                       source_sha256=manifest["source_sha256"], thresholds=manifest["thresholds"],
                       native_tests_passed=native_tests_passed,
                       hardware_validation="Not performed; numerical simulation is not a robot deployment guarantee")
        (CPP / "current_release.json").write_text(json.dumps(release, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({k:manifest[k] for k in ("profile", "dll", "sha256", "abi_sizes", "native_tests_passed", "native_settings")}, indent=2))

if __name__ == "__main__":
    main()
