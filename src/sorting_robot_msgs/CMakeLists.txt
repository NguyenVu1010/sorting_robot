cmake_minimum_required(VERSION 3.8)
project(sorting_robot_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(action_msgs REQUIRED)

# Generate interfaces
rosidl_generate_interfaces(${PROJECT_NAME}
  # Messages
  "msg/Product.msg"
  "msg/ProductArray.msg"
  "msg/ProductReady.msg"
  "msg/ConveyorState.msg"
  "msg/SortingState.msg"
  "msg/PickPlaceStatus.msg"
  "msg/SortingBin.msg"
  # Services
  "srv/GetProductInfo.srv"
  "srv/RemoveProduct.srv"
  "srv/SpawnProduct.srv"
  "srv/SetConveyorSpeed.srv"
  "srv/SetFrame.srv"
  "srv/SetGripperPosition.srv"
  "srv/ClassifyProduct.srv"
  "srv/GetSortingBins.srv"
  "srv/PlaceInBin.srv"
  # Actions
  "action/PickPlace.action"
  "action/MoveToNamedPose.action"
  DEPENDENCIES
    geometry_msgs
    std_msgs
    action_msgs
)

# Install test files
install(
  DIRECTORY test/
  DESTINATION share/${PROJECT_NAME}/test
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  ament_add_pytest_test(test_msg_generation
    test/test_msg_generation.py
    TIMEOUT 60
  )
endif()

ament_package()
