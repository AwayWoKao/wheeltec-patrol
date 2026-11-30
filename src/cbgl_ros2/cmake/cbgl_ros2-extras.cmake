# Copyright 2026 <the port's authors>
#
# Kept so that a downstream package that finds cbgl_ros2 also gets the FFTW3
# target cbgl_ros2_core was linked against. Same shape as
# fsm_lidar_odometry/cmake/fsm_lidar_odometry-extras.cmake.

find_package(PkgConfig REQUIRED)

if(NOT TARGET PkgConfig::FFTW3)
  pkg_check_modules(FFTW3 REQUIRED IMPORTED_TARGET fftw3)
endif()
