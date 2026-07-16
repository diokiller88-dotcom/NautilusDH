cmake_minimum_required(VERSION 3.8)
project(map)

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
find_package(nav_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(data REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)

add_library(map_core SHARED
  src/occupancy_grid_builder.cpp
  src/pgm_writer.cpp
)
target_include_directories(map_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(map_core ${PCL_COMMON_LIBRARIES})
ament_target_dependencies(map_core
  nav_msgs
)

add_library(map_cloud_io SHARED src/point_cloud_io.cpp)
target_include_directories(map_cloud_io PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(map_cloud_io
  ${PCL_COMMON_LIBRARIES}
  ${PCL_IO_LIBRARIES}
)
ament_target_dependencies(map_cloud_io
  sensor_msgs
  pcl_conversions
)

add_library(map_node_lib SHARED src/map_node.cpp)
target_include_directories(map_node_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(map_node_lib map_core map_cloud_io)
ament_target_dependencies(map_node_lib
  rclcpp
  sensor_msgs
  nav_msgs
  pcl_conversions
  ament_index_cpp
  data
)

add_executable(map_node src/main.cpp)
target_link_libraries(map_node map_node_lib)
ament_target_dependencies(map_node rclcpp)

install(TARGETS map_core map_cloud_io map_node_lib map_node
  EXPORT export_map
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  INCLUDES DESTINATION include
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_occupancy_grid_builder
    test/test_occupancy_grid_builder.cpp)
  if(TARGET test_occupancy_grid_builder)
    target_link_libraries(test_occupancy_grid_builder map_core)
  endif()

  ament_add_gtest(test_pgm_writer test/test_pgm_writer.cpp)
  if(TARGET test_pgm_writer)
    target_link_libraries(test_pgm_writer map_core)
  endif()

  ament_add_gtest(test_point_cloud_io test/test_point_cloud_io.cpp)
  if(TARGET test_point_cloud_io)
    target_link_libraries(test_point_cloud_io map_cloud_io)
    ament_target_dependencies(test_point_cloud_io ament_index_cpp data)
  endif()

  # MVS installs an older libusb in the host LD_LIBRARY_PATH. Put the system
  # libusb first so PCL IO can resolve libusb_set_option during tests.
  set(map_test_library_path
    "/lib/x86_64-linux-gnu:/usr/lib/x86_64-linux-gnu:$ENV{LD_LIBRARY_PATH}")
  foreach(map_test
      test_occupancy_grid_builder
      test_pgm_writer
      test_point_cloud_io)
    if(TARGET ${map_test})
      set_tests_properties(${map_test} PROPERTIES
        ENVIRONMENT "LD_LIBRARY_PATH=${map_test_library_path}")
    endif()
  endforeach()
endif()

ament_export_targets(export_map HAS_LIBRARY_TARGET)
ament_export_dependencies(
  rclcpp sensor_msgs nav_msgs pcl_conversions ament_index_cpp data)
ament_package()
