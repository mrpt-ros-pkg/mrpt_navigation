cmake_minimum_required(VERSION 3.22...3.31)  # Ubuntu 22.04+
project(mrpt_msgs_bridge)

find_program(CCACHE_PROGRAM ccache)
if(CCACHE_PROGRAM)
  set(CMAKE_C_COMPILER_LAUNCHER "${CCACHE_PROGRAM}")
  set(CMAKE_CXX_COMPILER_LAUNCHER "${CCACHE_PROGRAM}")
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(mrpt_msgs REQUIRED)

# Optional:
find_package(marker_msgs QUIET)
if(marker_msgs_FOUND)
    set(MARKER_SRC src/marker_msgs.cpp)
endif()

find_package(mrpt_libros_bridge REQUIRED)
# Ensure workspace mrpt_libros_bridge headers take priority over system ones:
include_directories(BEFORE ${mrpt_libros_bridge_INCLUDE_DIRS})
find_package(mrpt_obs REQUIRED)
find_package(mrpt_graphs REQUIRED)
# mrpt_graphs headers may require Eigen, which it does not export to users:
find_package(Eigen3 REQUIRED)

message(STATUS "MRPT_VERSION: ${mrpt_obs_VERSION}")

if(CMAKE_COMPILER_IS_GNUCXX)
  # High level of warnings.
  # The -Wno-long-long is required in 64bit systems when including sytem headers.
  # The -Wno-variadic-macros was needed for Eigen3, StdVector.h
  add_compile_options(-Wall -Wno-long-long -Wno-variadic-macros)
  # Workaround: Eigen <3.4 produces *tons* of warnings in GCC >=6. See http://eigen.tuxfamily.org/bz/show_bug.cgi?id=1221
  if(NOT ${CMAKE_CXX_COMPILER_VERSION} LESS "6.0")
    add_compile_options(-Wno-ignored-attributes -Wno-int-in-bool-context)
  endif()
endif()

if(CMAKE_COMPILER_IS_GNUCXX AND NOT CMAKE_BUILD_TYPE MATCHES "Debug")
  add_compile_options(-O3)
endif()

###########
## Build ##
###########

add_library(${PROJECT_NAME} SHARED
  src/beacon.cpp
  ${MARKER_SRC}
  src/landmark.cpp
  src/network_of_poses.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Dependencies used in the public headers must be PUBLIC and exported:
target_link_libraries(${PROJECT_NAME}
  PUBLIC
    mrpt::mrpt_obs
    mrpt::mrpt_graphs
    Eigen3::Eigen
    ${geometry_msgs_TARGETS}
    ${mrpt_msgs_TARGETS}
    ${marker_msgs_TARGETS}
  PRIVATE
    mrpt_libros_bridge::mrpt_libros_bridge
    rclcpp::rclcpp
    tf2::tf2
)

#############
## Install ##
#############

if(NOT marker_msgs_FOUND)
  set(EXCLUDE_MARKER_HEADER PATTERN "marker_msgs.hpp" EXCLUDE)
endif()
install(DIRECTORY include/${PROJECT_NAME}
  DESTINATION include
  FILES_MATCHING PATTERN "*.hpp"
  ${EXCLUDE_MARKER_HEADER}
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_targets(${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(mrpt_obs mrpt_graphs Eigen3 geometry_msgs mrpt_msgs)
if(marker_msgs_FOUND)
  ament_export_dependencies(marker_msgs)
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
