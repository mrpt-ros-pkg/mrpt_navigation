cmake_minimum_required(VERSION 3.22...3.31)  # Ubuntu 22.04+
project(mrpt_route_planner)

find_program(CCACHE_PROGRAM ccache)
if(CCACHE_PROGRAM)
  set(CMAKE_C_COMPILER_LAUNCHER "${CCACHE_PROGRAM}")
  set(CMAKE_CXX_COMPILER_LAUNCHER "${CCACHE_PROGRAM}")
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(mrpt_msgs REQUIRED)
find_package(mrpt_nav_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(mrpt_math REQUIRED)
find_package(mrpt_topography REQUIRED)
find_package(nlohmann_json REQUIRED)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX)
  add_compile_options(-Wall -Wextra)
endif()

###########
## Build ##
###########

# Node implementation (and the ROS-independent RouteGraph), loadable as a
# composable node:
add_library(${PROJECT_NAME}_component SHARED
  src/RoadAlignment.cpp
  src/RouteGraph.cpp
  src/${PROJECT_NAME}_component.cpp
)
target_include_directories(${PROJECT_NAME}_component
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(${PROJECT_NAME}_component PUBLIC
  mrpt::mrpt_math
  mrpt::mrpt_topography
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${rclcpp_components_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${mrpt_msgs_TARGETS}
  ${mrpt_nav_interfaces_TARGETS}
  tf2::tf2
  ${tf2_ros_TARGETS}
  ${tf2_geometry_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
)
target_link_libraries(${PROJECT_NAME}_component PRIVATE nlohmann_json::nlohmann_json)

rclcpp_components_register_node(
  ${PROJECT_NAME}_component
  PLUGIN "mrpt_route_planner::RoutePlannerNode"
  EXECUTABLE ${PROJECT_NAME}_composable
)

# Standalone executable:
add_executable(${PROJECT_NAME}_node src/main.cpp)
target_link_libraries(${PROJECT_NAME}_node PRIVATE ${PROJECT_NAME}_component rclcpp::rclcpp)

#############
## Install ##
#############

install(TARGETS ${PROJECT_NAME}_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS ${PROJECT_NAME}_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

#############
## Testing ##
#############
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_route_graph
    test/test_route_graph.cpp
    test/test_road_alignment.cpp
    src/RoadAlignment.cpp
    src/RouteGraph.cpp)
  target_include_directories(test_route_graph PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_route_graph mrpt::mrpt_math mrpt::mrpt_topography
    nlohmann_json::nlohmann_json)

  # (in its own ROS domain: it publishes TF and uses global names)
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_gtest(test_node_route_planner
    test/test_node_route_planner.cpp
    TIMEOUT 180)
  target_link_libraries(test_node_route_planner ${PROJECT_NAME}_component)
endif()

ament_package()
