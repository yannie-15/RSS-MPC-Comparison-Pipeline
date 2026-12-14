# Third-party notices

These files reproduce notices for the bundled native dependencies and compiler runtime components. They do not assign a new license to this project's own source code.

- `HPIPM-LICENSE.txt` and `BLASFEO-LICENSE.txt`: exact `LICENSE.txt` contents from the frozen dependency source archives in `deps/speed_abs_native_20261209/source/` (BSD 2-Clause).
- `Winpthreads-COPYING.txt`: copied from the MinGW-w64 UCRT64 distribution's `share/licenses/libwinpthread/COPYING`; applies to the supplied `libwinpthread-1.dll`.
- `GCC-COPYING3.txt`, `GCC-RUNTIME-EXCEPTION.txt`, and `GCC-runtime-README.txt`: GCC runtime notices from `share/licenses/gcc-libs/`; the bridge statically links libgcc and libstdc++.
- `MinGW-w64-COPYING.txt`, `MinGW-w64-runtime.txt`, and `MinGW-w64-notice.txt`: MinGW-w64 CRT notices from `share/licenses/crt/`.

The source archives retain the original per-file notices and other upstream notices. Native input and source archive bytes and hashes are unchanged. Publication metadata omits local historical experiment reports and absolute workstation paths; its file manifest is updated accordingly. The expanded notices here are supplemental distribution materials.
