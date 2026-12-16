# HPIPM and BLASFEO

The [CMake build](../cmake/SinglePrecision.cmake) extracts the HPIPM and BLASFEO archives under the build directory and compiles the single-precision OCP-QCQP solver with generic BLASFEO kernels. Both planners use the native `SPEED_ABS` parameters.

| Path | Contents |
| --- | --- |
| `source/` | HPIPM and BLASFEO source archives, build configuration and licenses |
| `runtime/libwinpthread-1.dll` | Threading runtime copied into the MinGW build directory |
| `patches/` | Solver patch files and combined diff |
| `include/` and `lib/` | Headers and prebuilt artifacts from the dependency package |

[provenance.json](provenance.json) records the upstream revisions and SHA-256 digests of the packaged files. See [third-party notices](../licenses/README.md) for licensing details.
