# Matched generic HPIPM / BLASFEO dependencies

This is the matched Windows x64 MinGW-w64 GCC 15.2.0 package used by the
controller. `provenance.json` records upstream revisions, correction lineage,
source archive contents and SHA256 hashes of distributed files.

- `lib/libhpipm.a`: HMG + T0 static archive.
- `lib/hpipm_ocp_qcqp_corrected.obj`: corrected OCP implementation. It must be
  linked before the archive; do not silently remove it or replace it with an
  unmodified upstream object.
- `lib/libblasfeo.a` and `include/`: matched GENERIC / HIGH_PERFORMANCE /
  PANELMAJ library and headers. No AVX2 is enabled by the supported build.
- `runtime/libwinpthread-1.dll`: copied beside the controller DLL. GCC and C++
  runtimes are linked statically. License notices are in `../../licenses/`.
- `source/*.tar.gz`: complete matching source, build configuration and licenses.
- `patches/`: exact native corrections, including the combined upstream diff.

The binary inputs, headers, patches and archives are unchanged from the local
matched package. Historical experiment reports and absolute workstation paths
are omitted from this distribution; the file manifest is updated accordingly.
These metadata changes do not change the solver, its native defaults or robot
checks. All available HPIPM modes use their own `set_default` parameters.

## Rebuild from source

From the repository root, use Python 3.12+, CMake, MinGW UCRT64 GCC and Ninja:

```powershell
python -B cpp_ocp_qcqp/scripts/rebuild_native.py --work-dir C:/your/new_native_build --jobs 2
python -B cpp_ocp_qcqp/scripts/build_current.py --native-deps C:/your/new_native_build/install --build-dir C:/your/new_bridge_build --no-install
```

Pass `--ninja` when Ninja is not on PATH. The rebuild uses the included archives,
not a research directory or vendor checkout. A new build produces its own
manifest; compiler variation is not a claim of bit identical output. Keep the
original input package and independently validate rebuilt binaries before use.
