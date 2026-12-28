# Package:   voxel_3d
# Filename:  CMakeLists.txt
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License

cmake_minimum_required(VERSION 3.8)
project(voxel_3d)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)  # about 10x slower without optimisation
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

add_library(voxel_core SHARED src/core/voxel_core.cpp)
target_compile_features(voxel_core PUBLIC cxx_std_17)
target_compile_options(voxel_core PRIVATE -O3 -Wall -Wextra)
target_include_directories(voxel_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

ament_python_install_package(${PROJECT_NAME})
# Next to _native.py, which loads it from its own folder.
install(TARGETS voxel_core LIBRARY DESTINATION ${PYTHON_INSTALL_DIR}/${PROJECT_NAME}/core)
install(DIRECTORY include/ DESTINATION include)
install(PROGRAMS scripts/voxel_3d scripts/cloud_to_base DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_voxel_3d test)
endif()

ament_package()
