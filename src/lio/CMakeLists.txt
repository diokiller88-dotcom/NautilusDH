cmake_minimum_required(VERSION 3.8)
project(lio)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)

add_library(lio_core SHARED
  src/lio_algorithm.cpp
  src/measurement_synchronizer.cpp
)
target_include_directories(lio_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(lio_core
  rclcpp
  sensor_msgs
  nav_msgs
  livox_ros_driver2
)

add_library(lio_node_lib SHARED
  src/lio_node.cpp
)
target_include_directories(lio_node_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(lio_node_lib lio_core)
ament_target_dependencies(lio_node_lib
  rclcpp
  sensor_msgs
  nav_msgs
  livox_ros_driver2
)

add_executable(lio_node src/main.cpp)
target_link_libraries(lio_node lio_node_lib)
ament_target_dependencies(lio_node rclcpp)

install(TARGETS lio_core lio_node_lib lio_node
  EXPORT export_lio
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  INCLUDES DESTINATION include
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_lio_algorithm test/test_lio_algorithm.cpp)
  if(TARGET test_lio_algorithm)
    target_link_libraries(test_lio_algorithm lio_core)
    ament_target_dependencies(test_lio_algorithm
      sensor_msgs
      nav_msgs
      livox_ros_driver2
    )
  endif()

  ament_add_gtest(test_measurement_synchronizer
    test/test_measurement_synchronizer.cpp
  )
  if(TARGET test_measurement_synchronizer)
    target_link_libraries(test_measurement_synchronizer lio_core)
    ament_target_dependencies(test_measurement_synchronizer
      rclcpp
      sensor_msgs
      livox_ros_driver2
    )
  endif()
endif()

ament_export_targets(export_lio HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp sensor_msgs nav_msgs livox_ros_driver2)
ament_package()
