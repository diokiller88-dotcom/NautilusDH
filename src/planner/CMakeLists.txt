cmake_minimum_required(VERSION 3.8)
project(planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(data REQUIRED)

add_library(planner_core SHARED
  src/pgm_map_loader.cpp
  src/path_planner.cpp
)
target_include_directories(planner_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(planner_core
  nav_msgs
  geometry_msgs
)

add_library(planner_node_lib SHARED src/planner_node.cpp)
target_include_directories(planner_node_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(planner_node_lib planner_core)
ament_target_dependencies(planner_node_lib
  rclcpp
  nav_msgs
  geometry_msgs
  ament_index_cpp
  data
)

add_executable(planner_node src/main.cpp)
target_link_libraries(planner_node planner_node_lib)
ament_target_dependencies(planner_node rclcpp)

install(TARGETS planner_core planner_node_lib planner_node
  EXPORT export_planner
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  INCLUDES DESTINATION include
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_pgm_map_loader test/test_pgm_map_loader.cpp)
  if(TARGET test_pgm_map_loader)
    target_link_libraries(test_pgm_map_loader planner_core)
  endif()

  ament_add_gtest(test_path_planner test/test_path_planner.cpp)
  if(TARGET test_path_planner)
    target_link_libraries(test_path_planner planner_core)
  endif()
endif()

ament_export_targets(export_planner HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp nav_msgs geometry_msgs ament_index_cpp data)
ament_package()
