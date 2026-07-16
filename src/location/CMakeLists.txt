cmake_minimum_required(VERSION 3.8)
project(location)

if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(data REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)

add_library(location_core SHARED
  src/location_algorithm.cpp
  src/point_cloud_tools.cpp
  src/pose_tools.cpp
)
target_include_directories(location_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(location_core
  ${PCL_COMMON_LIBRARIES}
  ${PCL_IO_LIBRARIES}
)
ament_target_dependencies(location_core
  sensor_msgs
  geometry_msgs
  pcl_conversions
  livox_ros_driver2
)

add_library(location_node_lib SHARED src/location_node.cpp)
target_include_directories(location_node_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(location_node_lib location_core)
ament_target_dependencies(location_node_lib
  rclcpp
  sensor_msgs
  geometry_msgs
  visualization_msgs
  pcl_conversions
  ament_index_cpp
  livox_ros_driver2
  data
)

add_executable(location_node src/main.cpp)
target_link_libraries(location_node location_node_lib)
ament_target_dependencies(location_node rclcpp)

install(TARGETS location_core location_node_lib location_node
  EXPORT export_location
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  INCLUDES DESTINATION include
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_location_algorithm test/test_location_algorithm.cpp)
  if(TARGET test_location_algorithm)
    target_link_libraries(test_location_algorithm location_core)
  endif()

  ament_add_gtest(test_point_cloud_tools test/test_point_cloud_tools.cpp)
  if(TARGET test_point_cloud_tools)
    target_link_libraries(test_point_cloud_tools location_core)
    ament_target_dependencies(test_point_cloud_tools ament_index_cpp data)
  endif()

  ament_add_gtest(test_pose_tools test/test_pose_tools.cpp)
  if(TARGET test_pose_tools)
    target_link_libraries(test_pose_tools location_core)
  endif()

  set(location_test_library_path
    "/lib/x86_64-linux-gnu:/usr/lib/x86_64-linux-gnu:$ENV{LD_LIBRARY_PATH}")
  foreach(location_test
      test_location_algorithm
      test_point_cloud_tools
      test_pose_tools)
    if(TARGET ${location_test})
      set_tests_properties(${location_test} PROPERTIES
        ENVIRONMENT "LD_LIBRARY_PATH=${location_test_library_path}")
    endif()
  endforeach()
endif()

ament_export_targets(export_location HAS_LIBRARY_TARGET)
ament_export_dependencies(
  rclcpp sensor_msgs geometry_msgs visualization_msgs pcl_conversions
  ament_index_cpp livox_ros_driver2 data)
ament_package()
