"""Rebuild the corrected native package from its complete project-local sources.

The shipped package contains explicitly identified prebuilt inputs. This command
extracts the frozen sources into a NEW work directory, builds BLASFEO and HPIPM,
and writes a separate dependency prefix. It never changes vendor or experiments.
Use build_current.py --native-deps <output-prefix> to test a rebuilt package.
"""
from __future__ import annotations
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tarfile

CPP = Path(__file__).resolve().parents[1]


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--work-dir", type=Path, required=True)
    ap.add_argument("--output-dir", type=Path)
    ap.add_argument("--gcc", type=Path, default=Path("C:/msys64/ucrt64/bin/gcc.exe"))
    ap.add_argument("--ninja", type=Path)
    ap.add_argument("--jobs", type=int, default=2)
    args = ap.parse_args()
    package = CPP / "deps/speed_abs_native_20261209"
    original = json.loads((package / "provenance.json").read_text())
    work = args.work_dir.resolve()
    output = (args.output_dir or work / "install").resolve()
    if work.exists() or output.exists():
        raise RuntimeError("Choose new work/output directories; existing artifacts are preserved.")
    gcc = args.gcc.resolve()
    ninja_path = args.ninja or shutil.which("ninja")
    if not ninja_path:
        raise RuntimeError("Ninja was not found on PATH; pass --ninja /path/to/ninja.exe.")
    ninja = Path(ninja_path).resolve()
    if not ninja.is_file():
        raise RuntimeError(f"Ninja executable does not exist: {ninja}")
    env = os.environ.copy()
    env["PATH"] = str(gcc.parent) + os.pathsep + env.get("PATH", "")
    work.mkdir(parents=True)
    output.mkdir(parents=True)
    source = work / "source"
    source.mkdir()
    for name in ("blasfeo", "hpipm"):
        entry = original["source_archives"][name]
        archive = package / entry["path"]
        if sha(archive) != entry["sha256"]:
            raise RuntimeError(f"Source archive hash mismatch: {archive}")
        with tarfile.open(archive) as tar:
            for member in tar.getmembers():
                if not (source / member.name).resolve().is_relative_to(source.resolve()):
                    raise RuntimeError("Source archive path escapes extraction directory")
            tar.extractall(source, filter="data")
        for rel, expected in entry["files_sha256"].items():
            if sha(source / name / rel) != expected:
                raise RuntimeError(f"Extracted source mismatch: {name}/{rel}")
    commands = []

    def run(command):
        command = [str(x) for x in command]
        result = subprocess.run(command, env=env, capture_output=True, text=True, errors="replace")
        commands.append(dict(command=command, exit_code=result.returncode,
                             stdout=result.stdout, stderr=result.stderr))
        (work / "build.log").write_text(json.dumps(commands, indent=2) + "\n")
        if result.returncode:
            raise RuntimeError(f"Native build failed; see {work / 'build.log'}")

    common = ["-G", "Ninja", f"-DCMAKE_MAKE_PROGRAM={ninja.resolve().as_posix()}",
              f"-DCMAKE_C_COMPILER={gcc.as_posix()}", "-DCMAKE_BUILD_TYPE=Release",
              "-DTARGET=GENERIC", "-DBUILD_SHARED_LIBS=OFF", f"-DCMAKE_INSTALL_PREFIX={output.as_posix()}"]
    for name in ("blasfeo", "hpipm"):
        build = work / (name + "_build")
        extra = (["-DLA=HIGH_PERFORMANCE", "-DMF=PANELMAJ", "-DBLAS_API=ON", "-DFORTRAN_BLAS_API=OFF",
                  "-DBLASFEO_TESTING=OFF"] if name == "blasfeo" else
                 [f"-DBLASFEO_PATH={output.as_posix()}", "-DHPIPM_TESTING=OFF"])
        run(["cmake", "-S", source / name, "-B", build, *common, *extra])
        run(["cmake", "--build", build, "--parallel", args.jobs])
        run(["cmake", "--install", build])
    # Preserve the validated linkage convention even when the rebuilt archive
    # already contains the same corrected OCP implementation.
    obj = output / "lib/hpipm_ocp_qcqp_corrected.obj"
    run([gcc, "-O2", "-fPIC", "-DTARGET_GENERIC", "-DUSE_C99_MATH", "-DRUNTIME_CHECKS",
         "-O3", "-DNDEBUG", "-I" + str(output / "include"),
         "-I" + str(source / "hpipm/include"), "-c",
         source / "hpipm/ocp_qp/d_ocp_qcqp_ipm.c", "-o", obj])
    runtime = output / "runtime/libwinpthread-1.dll"
    runtime.parent.mkdir(parents=True)
    shutil.copy2(package / "runtime/libwinpthread-1.dll", runtime)
    manifest = dict(kind="rebuilt_from_frozen_complete_sources", source_package_sha256=sha(package / "provenance.json"),
                    upstream_hpipm=original["upstream_hpipm"], upstream_blasfeo=original["upstream_blasfeo"],
                    lineage=original["lineage"], commands=commands, no_native_parameter_overrides=True,
                    prebuilt_inputs={}, files_sha256={str(p.relative_to(output)):sha(p)
                        for p in sorted(output.rglob("*")) if p.is_file()})
    (output / "provenance.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(json.dumps(dict(output=str(output), provenance_sha256=sha(output / "provenance.json")), indent=2))


if __name__ == "__main__":
    main()
