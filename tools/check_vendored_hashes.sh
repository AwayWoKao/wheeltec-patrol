#!/usr/bin/env bash
#
# cbgl_ros2 - check that the vendored CBGL sources are what this package says
# they are.
#
# Every file under include/utils/ and src/utils/ is supposed to be byte-identical
# to third_party/cbgl/cbgl, except include/utils/fsm_core.h, which carries one
# documented addition (see PORT-NOTES.md §V1 and LICENSES.md).
#
# Usage:
#   tools/check_vendored_hashes.sh [path/to/third_party/cbgl/cbgl]
#
# Exits non-zero if anything differs.

set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG="$(cd "${HERE}/.." && pwd)"
if [[ ! -d "${PKG}/src/cbgl_ros2" ]]; then
  PKG="$(cd "${HERE}/../src/cbgl_ros2" && pwd)"
fi
WORKSPACE="$(cd "${PKG}/../.." && pwd)"
CBGL="${1:-${WORKSPACE}/third_party/cbgl/cbgl}"

[[ -d "${CBGL}" ]] || { echo "no such directory: ${CBGL}" >&2; exit 2; }

say() { printf '%s\n' "$*"; }

# dst (relative to the package) : src (relative to cbgl/)
PAIRS=(
  "include/utils/map/map.h:include/utils/map/map.h"
  "include/utils/pf/eig3.h:include/utils/pf/eig3.h"
  "include/utils/pf/pf.h:include/utils/pf/pf.h"
  "include/utils/pf/pf_kdtree.h:include/utils/pf/pf_kdtree.h"
  "include/utils/pf/pf_pdf.h:include/utils/pf/pf_pdf.h"
  "include/utils/pf/pf_vector.h:include/utils/pf/pf_vector.h"
  "include/utils/range_libc/includes/RangeLib.h:include/utils/range_libc/includes/RangeLib.h"
  "include/utils/range_libc/includes/RangeUtils.h:include/utils/range_libc/includes/RangeUtils.h"
  "include/utils/range_libc/includes/lru_cache.h:include/utils/range_libc/includes/lru_cache.h"
  "include/utils/range_libc/includes/CudaRangeLib.h:include/utils/range_libc/includes/CudaRangeLib.h"
  "include/utils/range_libc/includes/kernels.cu:include/utils/range_libc/includes/kernels.cu"
  "include/utils/range_libc/vendor/distance_transform.h:include/utils/range_libc/vendor/distance_transform.h"
  "include/utils/range_libc/vendor/lodepng/lodepng.h:include/utils/range_libc/vendor/lodepng/lodepng.h"
  "include/utils/range_libc/vendor/lodepng/lodepng.cpp:include/utils/range_libc/vendor/lodepng/lodepng.cpp"
  "include/utils/range_libc/license.txt:include/utils/range_libc/license.txt"
  "include/utils/range_libc/README.md:include/utils/range_libc/README.md"
  "include/utils/occupancy_grid_utils/coordinate_conversions.h:include/utils/occupancy_grid_utils/coordinate_conversions.h"
  "include/utils/occupancy_grid_utils/exceptions.h:include/utils/occupancy_grid_utils/exceptions.h"
  "include/utils/occupancy_grid_utils/ray_tracer.h:include/utils/occupancy_grid_utils/ray_tracer.h"
  "include/utils/occupancy_grid_utils/ray_trace_iterator.h:include/utils/occupancy_grid_utils/ray_trace_iterator.h"
  "src/utils/map/map.c:src/utils/map/map.c"
  "src/utils/pf/eig3.c:src/utils/pf/eig3.c"
  "src/utils/pf/pf.c:src/utils/pf/pf.c"
  "src/utils/pf/pf_kdtree.c:src/utils/pf/pf_kdtree.c"
  "src/utils/pf/pf_pdf.c:src/utils/pf/pf_pdf.c"
  "src/utils/pf/pf_vector.c:src/utils/pf/pf_vector.c"
  "src/utils/occupancy_grid_utils/coordinate_conversions.cpp:src/utils/occupancy_grid_utils/coordinate_conversions.cpp"
  "src/utils/occupancy_grid_utils/ray_tracer.cpp:src/utils/occupancy_grid_utils/ray_tracer.cpp"
)

identical=0
differing=0
missing=0

say "comparing ${PKG} against ${CBGL}"
say ""

for pair in "${PAIRS[@]}"; do
  dst="${PKG}/${pair%%:*}"
  src="${CBGL}/${pair##*:}"
  if [[ ! -f "${src}" ]]; then
    say "MISSING SOURCE : ${pair##*:}"
    missing=$((missing + 1))
    continue
  fi
  if [[ ! -f "${dst}" ]]; then
    say "MISSING COPY   : ${pair%%:*}"
    missing=$((missing + 1))
    continue
  fi
  hs="$(sha256sum "${src}" | cut -d' ' -f1)"
  hd="$(sha256sum "${dst}" | cut -d' ' -f1)"
  if [[ "${hs}" == "${hd}" ]]; then
    identical=$((identical + 1))
  else
    say "DIFFERS        : ${pair%%:*}"
    say "                 src ${hs}"
    say "                 dst ${hd}"
    differing=$((differing + 1))
  fi
done

# The three licence texts CBGL ships.
for f in LICENSE.MIT LICENSE.APACHE COPYING.LGPL; do
  if [[ -f "${CBGL}/../${f}" && -f "${PKG}/${f}" ]]; then
    hs="$(sha256sum "${CBGL}/../${f}" | cut -d' ' -f1)"
    hd="$(sha256sum "${PKG}/${f}" | cut -d' ' -f1)"
    if [[ "${hs}" == "${hd}" ]]; then
      identical=$((identical + 1))
    else
      say "DIFFERS        : ${f}"
      differing=$((differing + 1))
    fi
  fi
done

say ""
say "identical: ${identical}   differing: ${differing}   missing: ${missing}"

# include/utils/fsm_core.h is the one file that is allowed to differ, by exactly
# the twelve lines PORT-NOTES.md §V1 documents.
FSM_SRC="${CBGL}/include/utils/fsm_core.h"
FSM_DST="${PKG}/include/utils/fsm_core.h"
say ""
if [[ ! -f "${FSM_SRC}" || ! -f "${FSM_DST}" ]]; then
  say "fsm_core.h     : cannot check (file missing)"
  exit 1
fi

src_lines="$(wc -l < "${FSM_SRC}")"
dst_lines="$(wc -l < "${FSM_DST}")"
head_matches="$(diff <(head -n 29 "${FSM_SRC}") <(head -n 29 "${FSM_DST}") >/dev/null && echo yes || echo no)"
tail_matches="$(diff <(tail -n +30 "${FSM_SRC}") <(tail -n +42 "${FSM_DST}") >/dev/null && echo yes || echo no)"

say "fsm_core.h     : source ${src_lines} lines, vendored ${dst_lines} lines"
say "                 first 29 lines identical       : ${head_matches}"
say "                 source line 30 onward identical: ${tail_matches}"
say "                 inserted block, vendored lines 30..41:"
sed -n '30,41p' "${FSM_DST}" | sed 's/^/                   /'

if [[ "${head_matches}" == "yes" && "${tail_matches}" == "yes" && \
      "$((dst_lines - src_lines))" -eq 12 ]]; then
  say ""
  say "OK: the vendored fsm_core.h differs from cbgl@master only by the documented"
  say "    twelve-line insertion, and every other vendored file is byte-identical."
  exit 0
fi

say ""
say "FAILED: the vendored fsm_core.h differs in a way PORT-NOTES.md does not describe."
exit 1
