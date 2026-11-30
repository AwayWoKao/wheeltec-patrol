cmake_minimum_required(VERSION 3.16)

# The C sources are the vendored amcl/player map and particle filter, which CBGL
# compiles as C (cbgl/CMakeLists.txt:44-61). Keep them as C.
project(cbgl_ros2 C CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# -----------------------------------------------------------------------------
# Options
# -----------------------------------------------------------------------------

# The offline harness needs nothing but a compiler, Eigen3, CGAL and FFTW3. With
# it ON and the ROS packages absent, `cmake .. && make offline_check` builds the
# harness alone; that is how tools/build_offline.sh works.
option(BUILD_OFFLINE_HARNESS "Build the ROS-free offline check harness" ON)

# The rclcpp node. Turned off automatically when ament_cmake is not found, so
# that the harness can be built outside a ROS environment.
option(BUILD_ROS_NODE "Build the ROS 2 node" ON)

# cbgl/CMakeLists.txt:7 uses -Ofast, which is -ffast-math and therefore
# -ffinite-math-only: with it, std::isfinite() is assumed to be true, and this
# algorithm tests exactly that on every range it receives (cbgl.cpp:1762, :1796,
# :1277). The author's own ROS 2 package disables that part of -Ofast
# (fsm_lidar_odometry/CMakeLists.txt:18), and so does this port.
option(CBGL_ROS2_EXACT_FP "Forbid floating point reassociation and contraction" OFF)

# FFTW_ESTIMATE instead of FFTW_MEASURE: no timing search at plan time, and the
# same plan every run. Mirrors FSM_LIDAR_ODOMETRY_FFTW_ESTIMATE.
option(CBGL_ROS2_FFTW_ESTIMATE "Select FFTW plans by heuristic, not by timing" OFF)

if(CBGL_ROS2_EXACT_FP)
  add_compile_options(-O2 -fno-fast-math -ffp-contract=off)
else()
  add_compile_options(-Ofast -fno-finite-math-only)
endif()

# -----------------------------------------------------------------------------
# Dependencies that are the same with or without ROS
# -----------------------------------------------------------------------------

find_package(Eigen3 REQUIRED)
find_package(CGAL REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(FFTW3 REQUIRED IMPORTED_TARGET fftw3)

# -----------------------------------------------------------------------------
# The vendored CBGL sources, and the ROS-free core on top of them
# -----------------------------------------------------------------------------

set(CBGL_ROS2_VENDORED_SOURCES
  # include/utils/fsm_core.h is header-only (the FSM scan matcher)
  src/utils/map/map.c
  src/utils/pf/pf.c
  src/utils/pf/pf_kdtree.c
  src/utils/pf/pf_pdf.c
  src/utils/pf/pf_vector.c
  src/utils/pf/eig3.c
  # range_libc is header-only apart from lodepng, which CBGL compiles from its
  # include tree (cbgl/src/cbgl_node/CMakeLists.txt:4-7)
  include/utils/range_libc/vendor/lodepng/lodepng.cpp)

# include/utils/occupancy_grid_utils/* is deliberately absent. It is vendored
# verbatim for provenance, but it is ROS-coupled in its public API (nav_msgs,
# geometry_msgs, tf1) and it exists in CBGL for one thing only: the "vanilla"
# map_scan_method, which this port does not offer. See PORT-NOTES.md.

add_library(cbgl_ros2_core STATIC
  src/cbgl_ros2/cbgl_core.cpp
  ${CBGL_ROS2_VENDORED_SOURCES})

target_include_directories(cbgl_ros2_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_link_libraries(cbgl_ros2_core PUBLIC
  Eigen3::Eigen
  CGAL::CGAL
  PkgConfig::FFTW3)

if(CBGL_ROS2_FFTW_ESTIMATE)
  target_compile_definitions(cbgl_ros2_core PUBLIC CBGL_ROS2_FFTW_ESTIMATE)
endif()

# -----------------------------------------------------------------------------
# The offline harness
# -----------------------------------------------------------------------------

if(BUILD_OFFLINE_HARNESS)
  add_executable(offline_check src/cbgl_ros2/offline_check.cpp)
  target_link_libraries(offline_check PRIVATE cbgl_ros2_core)
endif()

# -----------------------------------------------------------------------------
# The ROS 2 node
# -----------------------------------------------------------------------------

find_package(ament_cmake QUIET)

if(BUILD_ROS_NODE AND NOT ament_cmake_FOUND)
  message(STATUS
    "cbgl_ros2: ament_cmake not found, so the ROS 2 node is not being built. "
    "The offline harness is unaffected; build it with "
    "`cmake -DBUILD_OFFLINE_HARNESS=ON ..`.")
endif()

if(BUILD_ROS_NODE AND ament_cmake_FOUND)
  find_package(rclcpp REQUIRED)
  find_package(builtin_interfaces REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(std_srvs REQUIRED)
  find_package(tf2 REQUIRED)
  find_package(tf2_ros REQUIRED)
  find_package(tf2_geometry_msgs REQUIRED)

  add_executable(cbgl_node src/cbgl_ros2/cbgl_node.cpp)

  target_link_libraries(cbgl_node
    cbgl_ros2_core
    rclcpp::rclcpp
    tf2::tf2
    tf2_ros::tf2_ros
    tf2_geometry_msgs::tf2_geometry_msgs
    ${builtin_interfaces_TARGETS}
    ${sensor_msgs_TARGETS}
    ${std_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${std_srvs_TARGETS})

  install(TARGETS
    cbgl_node
    RUNTIME DESTINATION lib/${PROJECT_NAME})

  install(DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME})

  ament_export_dependencies(
    rclcpp
    builtin_interfaces
    sensor_msgs
    std_msgs
    geometry_msgs
    nav_msgs
    std_srvs
    tf2
    tf2_ros
    tf2_geometry_msgs
    Eigen3
    CGAL)
endif()

# -----------------------------------------------------------------------------
# Install / export
# -----------------------------------------------------------------------------

install(TARGETS cbgl_ros2_core
  EXPORT export_cbgl_ros2
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  INCLUDES DESTINATION include)

if(BUILD_OFFLINE_HARNESS)
  install(TARGETS offline_check
    RUNTIME DESTINATION lib/${PROJECT_NAME})
endif()

install(DIRECTORY include/
  DESTINATION include)

if(ament_cmake_FOUND)
  ament_export_targets(export_cbgl_ros2 HAS_LIBRARY_TARGET)
  ament_package(CONFIG_EXTRAS cmake/cbgl_ros2-extras.cmake)
endif()
