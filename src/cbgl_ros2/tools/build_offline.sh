#!/usr/bin/env bash
#
# cbgl_ros2 - build and run the offline harness.
#
# Target: Raspberry Pi, Ubuntu 24.04, ROS 2 Jazzy, g++ 13, CGAL 5.6, FFTW 3.3.10.
#
# This script installs nothing. It checks for what the harness needs, builds
# only the offline harness (never the ROS node), and runs it against the
# recorded data in the workspace's real_data/ directory.
#
# Usage:
#   tools/build_offline.sh                    # build, then a dry run and frame 0
#   tools/build_offline.sh --all-frames       # extra arguments go to offline_check
#   tools/build_offline.sh --beam-start 194 --beam-end 830 --no-fsm --allow-uncentred
#   CBGL_DATA_DIR=/somewhere/else tools/build_offline.sh
#   JOBS=2 tools/build_offline.sh
#
# Anything after the script name is passed to offline_check as-is, in addition
# to the --map/--yaml/--scan/--truth the script supplies. offline_check --help
# lists them all.

set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG="$(cd "${HERE}/.." && pwd)"

# The package lives at <workspace>/src/cbgl_ros2. If this copy of the script is
# the one at <workspace>/tools/, the package is found the other way round.
if [[ ! -f "${PKG}/CMakeLists.txt" || ! -d "${PKG}/src/cbgl_ros2" ]]; then
  if [[ -f "${HERE}/../src/cbgl_ros2/CMakeLists.txt" ]]; then
    PKG="$(cd "${HERE}/../src/cbgl_ros2" && pwd)"
  else
    echo "build_offline.sh: cannot find the cbgl_ros2 package from ${HERE}" >&2
    exit 2
  fi
fi

WORKSPACE="$(cd "${PKG}/../.." && pwd)"
DATA="${CBGL_DATA_DIR:-${WORKSPACE}/real_data}"
BUILD_DIR="${CBGL_BUILD_DIR:-${PKG}/build_offline}"
JOBS="${JOBS:-$( (command -v nproc >/dev/null && nproc) || echo 2 )}"

MAP="${DATA}/my_map_20260922.pgm"
MAP_YAML="${DATA}/my_map_20260922.yaml"
SCAN="${DATA}/realscan.json"

# The robot was parked at patrol point 3 of real_data/patrol_missions.json.
TRUTH_X=11.574
TRUTH_Y=7.048
TRUTH_YAW=-29.0

say() { printf '%s\n' "$*"; }
die() { printf 'build_offline.sh: %s\n' "$*" >&2; exit 1; }

say "=== cbgl_ros2 offline harness ==="
say "package   : ${PKG}"
say "workspace : ${WORKSPACE}"
say "data      : ${DATA}"
say "build dir : ${BUILD_DIR}"
say ""

# -----------------------------------------------------------------------------
# 1. What is here
# -----------------------------------------------------------------------------

say "--- toolchain ---"
command -v cmake >/dev/null 2>&1 || die "cmake not found"
command -v g++   >/dev/null 2>&1 || die "g++ not found"
say "cmake     : $(cmake --version | head -n1)"
say "g++       : $(g++ --version | head -n1)"
say "nproc     : ${JOBS}"

say ""
say "--- dependencies ---"

missing=0

# Eigen3: fsm_core.h includes <eigen3/Eigen/Geometry>, so the include root must
# contain an eigen3/ directory -- /usr/include does on Ubuntu.
if [[ -f /usr/include/eigen3/Eigen/Geometry || -f /usr/local/include/eigen3/Eigen/Geometry ]]; then
  say "Eigen3    : found"
else
  say "Eigen3    : NOT FOUND (<eigen3/Eigen/Geometry>)"
  say "            install libeigen3-dev"
  missing=1
fi

# CGAL: fsm_core.h includes eight CGAL headers.
CGAL_OK=0
for d in /usr/include/CGAL /usr/local/include/CGAL; do
  if [[ -f "${d}/Exact_predicates_inexact_constructions_kernel.h" ]]; then
    say "CGAL      : found in ${d}"
    CGAL_OK=1
    break
  fi
done
if [[ "${CGAL_OK}" -eq 0 ]]; then
  say "CGAL      : NOT FOUND (Exact_predicates_inexact_constructions_kernel.h)"
  say "            install libcgal-dev"
  missing=1
fi

# FFTW3: the scan matcher links against it; CGAL's kernel needs gmp and mpfr.
if pkg-config --exists fftw3 2>/dev/null; then
  say "FFTW3     : found ($(pkg-config --modversion fftw3))"
  FFTW_CFLAGS="$(pkg-config --cflags fftw3)"
  FFTW_LIBS="$(pkg-config --libs fftw3)"
  say "            cflags: ${FFTW_CFLAGS:-<none>}"
  say "            libs  : ${FFTW_LIBS}"
else
  say "FFTW3     : NOT FOUND via pkg-config"
  if [[ -f /usr/include/fftw3.h ]]; then
    say "            but /usr/include/fftw3.h is present; pkg-config file missing?"
  else
    say "            install libfftw3-dev"
    missing=1
  fi
fi

if [[ "${missing}" -ne 0 ]]; then
  say ""
  die "dependencies missing; nothing was built. This script installs nothing on purpose."
fi

say ""
say "--- data ---"
for f in "${MAP}" "${MAP_YAML}" "${SCAN}"; do
  if [[ -f "${f}" ]]; then
    say "found     : ${f} ($(stat -c%s "${f}") bytes)"
  else
    die "missing: ${f} (set CBGL_DATA_DIR to point at the directory that holds it)"
  fi
done

# -----------------------------------------------------------------------------
# 2. Build only the harness
# -----------------------------------------------------------------------------
#
# -DBUILD_ROS_NODE=OFF keeps the rclcpp node out of it, and
# -DCMAKE_DISABLE_FIND_PACKAGE_ament_cmake=ON makes find_package(ament_cmake)
# fail even when a ROS 2 environment is sourced, so nothing ROS is pulled in and
# ament_package() is not called. The harness itself has no ROS dependency.

say ""
say "--- configuring (offline harness only) ---"
cmake -S "${PKG}" -B "${BUILD_DIR}" \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_OFFLINE_HARNESS=ON \
  -DBUILD_ROS_NODE=OFF \
  -DCMAKE_DISABLE_FIND_PACKAGE_ament_cmake=ON

say ""
say "--- building offline_check ---"
cmake --build "${BUILD_DIR}" --target offline_check --parallel "${JOBS}"

BIN="${BUILD_DIR}/offline_check"
[[ -x "${BIN}" ]] || die "offline_check was not produced at ${BIN}"

# -----------------------------------------------------------------------------
# 3. Run it
# -----------------------------------------------------------------------------

say ""
say "=== dry run: how many hypotheses would be drawn ==="
"${BIN}" --map "${MAP}" --yaml "${MAP_YAML}" --scan "${SCAN}" \
  --truth "${TRUTH_X}" "${TRUTH_Y}" "${TRUTH_YAW}" --dry-run "$@"

say ""
say "=== frame 0, full turn (the way the node is meant to be fed) ==="
"${BIN}" --map "${MAP}" --yaml "${MAP_YAML}" --scan "${SCAN}" \
  --frame 0 --truth "${TRUTH_X}" "${TRUTH_Y}" "${TRUTH_YAW}" "$@"

cat <<'EOF'

=== what else to run ===

  All 30 frames (this is the real measurement; each frame is the same parked
  pose, so the spread across frames is the algorithm's spread, not the robot's):

    BIN=build_offline/offline_check
    $BIN --all-frames --truth 11.574 7.048 -29.0

  One 180-degree-ish frame instead of the full turn. The lidar's usable arc is
  about 230 degrees; in this recording's beam indexing it is beams 194..830
  (0 deg is beam 500). The FSM refinement assumes a full turn, so a sub-range
  is sifted only:

    $BIN --beam-start 194 --beam-end 830 --no-fsm --allow-uncentred \
         --truth 11.574 7.048 -29.0

  The same sub-range with a SYNTHETIC full turn (the measured arc mirrored into
  the blind sector), which is the only way to exercise the FSM path end to end
  from this recording. Not a measurement:

    $BIN --beam-start 194 --beam-end 830 --fill-360 --truth 11.574 7.048 -29.0

  Fewer hypotheses, for a quick look:

    $BIN --frame 0 --dl 5 --da 16 --top-k 5 --truth 11.574 7.048 -29.0

  Note on free space: with free_thresh 0.25 (the map's own YAML) every 205
  "unknown" pixel classifies as FREE, so 404.55 m^2 of free space and 6068
  drawn positions. free_thresh 0.196 leaves only the mapped interior, 115.65 m^2
  and 1734 positions -- 3.5x fewer hypotheses and 3.5x less time:

    $BIN --frame 0 --free-thresh 0.196 --truth 11.574 7.048 -29.0

  The ROS 2 node, once you want it (this one does need the ROS environment):

    cd <workspace> && colcon build --packages-select cbgl_ros2
    source install/setup.bash
    ros2 launch cbgl_ros2 cbgl.launch.xml
    ros2 service call /robot/global_localization std_srvs/srv/Trigger

EOF
