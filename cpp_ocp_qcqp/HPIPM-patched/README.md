# HPIPM and BLASFEO for Windows x64

This package supplies the native solver used by the RSS planner. The libraries target MinGW-w64 UCRT64 and the generic BLASFEO architecture. The [CMake target](../CMakeLists.txt) sets the compile definitions, link order and runtime location.

| Path | Purpose |
| --- | --- |
| `include/` | Matching HPIPM and BLASFEO headers |
| `lib/hpipm_ocp_qcqp_corrected.obj` | Patched OCP-QCQP implementation, linked before the static libraries |
| `lib/libhpipm.a` | HPIPM solver library |
| `lib/libblasfeo.a` | BLASFEO linear algebra kernels |
| `runtime/libwinpthread-1.dll` | Threading runtime copied alongside each native target |
| `source/` | HPIPM and BLASFEO source archives with build configuration and licenses |
| `patches/` | Native solver patches and their combined diff |

[provenance.json](provenance.json) records upstream revisions, compiler inputs and SHA-256 digests. The patched OCP implementation and archives form a single link configuration. Use the complete package for both tracking modes.

See [third-party notices](../licenses/README.md) for licensing details.
