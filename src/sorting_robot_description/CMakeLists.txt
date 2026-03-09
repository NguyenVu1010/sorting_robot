cmake_minimum_required(VERSION 3.8)
project(sorting_robot_description)

find_package(ament_cmake REQUIRED)

# Install directories to share
install(
  DIRECTORY urdf meshes rviz config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_pytest_test(test_urdf_valid test/test_urdf_valid.py
    TIMEOUT 30
  )
  ament_add_pytest_test(test_xacro_generation test/test_xacro_generation.py
    TIMEOUT 30
  )
endif()

ament_package()
