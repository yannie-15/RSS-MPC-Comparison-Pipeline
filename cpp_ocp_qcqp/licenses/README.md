# Third-party notices

These files reproduce notices for the bundled native dependencies and compiler runtime components. They do not assign a new license to this project's own source code.

- `HPIPM-LICENSE.txt` and `BLASFEO-LICENSE.txt`: exact `LICENSE.txt` contents from the source archives in [HPIPM-patched/source](../HPIPM-patched/source/) (BSD 2-Clause).
- `Winpthreads-COPYING.txt`: copied from the MinGW-w64 UCRT64 distribution's `share/licenses/libwinpthread/COPYING`; applies to the supplied `libwinpthread-1.dll`.
- `GCC-COPYING3.txt`, `GCC-RUNTIME-EXCEPTION.txt`, and `GCC-runtime-README.txt`: GCC runtime notices from `share/licenses/gcc-libs/`; the bridge statically links libgcc and libstdc++.
- `MinGW-w64-COPYING.txt`, `MinGW-w64-runtime.txt`, and `MinGW-w64-notice.txt`: MinGW-w64 CRT notices from `share/licenses/crt/`.

The source archives include the per-file and upstream license notices. See the [dependency manifest](../HPIPM-patched/provenance.json) for the corresponding source revisions and checksums.
