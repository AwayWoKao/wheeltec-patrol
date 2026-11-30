# Licences and provenance

`cbgl_ros2` is a port. Almost none of the C++ under `include/utils/` and
`src/utils/` is new: it is Alexandros Philotheou's CBGL and the third-party code
CBGL vendors, copied with their licence headers intact. This file records what
came from where and under what terms, and what was changed.

## The package's own code

| Files | Licence |
| --- | --- |
| `include/cbgl_ros2/cbgl_core.hpp`, `src/cbgl_ros2/*.cpp`, `CMakeLists.txt`, `package.xml`, `config/*`, `launch/*`, `tools/*`, the `*.md` files | MIT (see `LICENSE.MIT`) |
| `src/cbgl_ros2/cbgl_core.cpp` in particular | MIT, but the algorithm it implements is CBGL's, MIT, Copyright (c) 2024 Alexandros PHILOTHEOU — the file says so at the top and cites the `cbgl.cpp` line range of every function |

## Vendored, copied verbatim

| Path | Origin | Licence | Header |
| --- | --- | --- | --- |
| `include/utils/fsm_core.h` | CBGL `cbgl/include/utils/fsm_core.h`; originally the author's `fsm` library | MIT, Copyright (c) 2022 Alexandros PHILOTHEOU | kept; **one line added**, see below |
| `include/utils/map/map.h`, `src/utils/map/map.c` | CBGL, itself from Player/AMCL | LGPL-2.1 (see `COPYING.LGPL`) | kept, "Player - One Hell of a Robot Server, Copyright (C) 2000 Brian Gerkey & Kasper Stoy" |
| `include/utils/pf/*.h`, `src/utils/pf/*.c` | CBGL, itself from Player/AMCL | LGPL-2.1 | kept, same notice; `eig3.c`/`eig3.h` carry their own attribution |
| `include/utils/range_libc/**` | CBGL, itself vendoring Corey H. Walsh's `range_libc` | Apache-2.0 (see `LICENSE.APACHE` and `include/utils/range_libc/license.txt`) | kept |
| `include/utils/range_libc/vendor/lodepng/*` (and `lodepng.cpp`, compiled from the include tree as CBGL does) | Lode Vandevenne, vendored by `range_libc` | zlib (see the header) | kept |
| `include/utils/range_libc/vendor/distance_transform.h` | Giorgio Marcias, vendored by `range_libc` | Apache-2.0 (stated in the header) | kept |
| `include/utils/range_libc/includes/lru_cache.h` | Alexander Ponomarev / lamerman, vendored by `range_libc` | BSD 2-clause (see the header) | kept; not compiled (`_USE_LRU_CACHE` is 0) |
| `include/utils/range_libc/includes/CudaRangeLib.h`, `includes/kernels.cu` | `range_libc` | Apache-2.0 | kept; not compiled (`USE_CUDA` is 0) |
| `include/utils/occupancy_grid_utils/**`, `src/utils/occupancy_grid_utils/*.cpp` | CBGL, itself from Willow Garage's `occupancy_grid_utils` | BSD (see the headers, "Copyright (c) 2008, Willow Garage, Inc.") | kept; **vendored but not built**, see `PORT-NOTES.md` §V3 |

`COPYING.LGPL`, `LICENSE.APACHE` and `LICENSE.MIT` are CBGL's own copies of those
licences, carried over so the vendored trees ship with their terms.

## The one modified vendored file

`include/utils/fsm_core.h` is byte-identical to CBGL's except for a twelve-line
addition after its line 29: `#include <random>`, preceded by a comment block
naming the deviation. Without it the header does not compile with GCC 13.3 on
Ubuntu 24.04, because it uses `std::random_device`, `std::mt19937` and
`std::uniform_real_distribution` (lines 586–596, 618–627, 693–696, 722–728)
without including `<random>`; the author's toolchain supplied it transitively.

Everything else under `include/utils/` and `src/utils/` is byte-identical to
CBGL `master` (31 files checked, SHA-256), and
`tools/check_vendored_hashes.sh` re-checks that against `third_party/cbgl`.

**Line endings.** The clone in `third_party/cbgl` was checked out with
`core.autocrlf=true`, so the vendored files here carry CRLF line endings, exactly
as the clone has them. The twelve inserted lines in `fsm_core.h` are CRLF too, so
the file is uniform. GCC does not care; a diff against GitHub's LF blobs will
show every line as changed, which is the clone's doing and not this package's.
`check_vendored_hashes.sh` compares against the clone, not against GitHub.

The files this package authors (everything outside `include/utils/` and
`src/utils/`, plus the `*.md`, `CMakeLists.txt`, `package.xml`, `config/`,
`launch/` and `tools/` trees) are LF.

## Not vendored

* `range_libc/vendor/gflags/**` — vendored by `range_libc` for its own build,
  never compiled by CBGL, BSD-3-Clause. Left out to avoid shipping a library
  nothing uses.
* `range_libc/docs/RangeLibcUsageandInformation.pdf`, `main.cpp`,
  `make_plots.py`, `visualize.py`, `generate_serialized.sh`, `CMakeLists.txt` —
  range_libc's own documentation, demo and benchmark scaffolding.
* `cbgl/include/cbgl_node/egsl.h`, `egsl_macros.h` — exist to bridge `csm`'s
  `egsl` types; `csm` is dropped from this port.
* CBGL's ROS 1 node itself (`cbgl/src/cbgl_node/cbgl.cpp`, `cbgl.h`): it is the
  source of the port, not a vendored dependency.

## Dependencies the port links against, not vendored

| Dependency | Why | Licence |
| --- | --- | --- |
| Eigen3 | `fsm_core.h:43` includes `<eigen3/Eigen/Geometry>` | MPL-2.0 |
| CGAL | `fsm_core.h:34-42` includes eight CGAL headers | GPL-3.0-or-later / LGPL-3.0-or-later (CGAL's dual licensing; CGAL's kernel here also needs GMP and MPFR) |
| FFTW3 | `fsm_core.h:33` | GPL-2.0-or-later (FFTW is GPL; the FFTW project sells a non-GPL licence) |
| GMP, MPFR | pulled in by CGAL's exact kernel | LGPL-3.0 / LGPL-3.0 |

**Worth knowing before shipping this on a product:** the FSM scan matcher needs
FFTW3, which is GPL, and CGAL's default kernel is GPL too. CBGL itself is MIT,
but a binary that links `fsm_core.h` inherits those terms. The ROS 1 original had
the same property — `cbgl/src/cbgl_node/CMakeLists.txt:17-18` links `fftw3` and
`CGAL::CGAL_Core`.
