cmake_minimum_required(VERSION 3.8)
project(data)

find_package(ament_cmake REQUIRED)

# Add future teaching messages to this list, then enable the two lines below.
# No custom message schema is defined in this step.
set(data_message_files
  # "msg/Example.msg"
)

if(data_message_files)
  find_package(rosidl_default_generators REQUIRED)
  rosidl_generate_interfaces(${PROJECT_NAME} ${data_message_files})
  ament_export_dependencies(rosidl_default_runtime)
endif()

install(DIRECTORY pcd occmap msg
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_data_layout test/test_data_layout.py)
endif()

ament_package()
