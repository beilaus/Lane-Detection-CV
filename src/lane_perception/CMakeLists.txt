cmake_minimum_required(VERSION 3.8)
project(lane_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED)

# Add the executable
add_executable(video_publisher src/video_publisher.cpp)

add_executable(lane_perception src/lane_perception.cpp)

# Link dependencies
ament_target_dependencies(video_publisher
  rclcpp
  sensor_msgs
  cv_bridge
  image_transport
  OpenCV
)

ament_target_dependencies(lane_perception
  rclcpp
  sensor_msgs
  cv_bridge
  image_transport
  OpenCV
)

# Install the executable
install(TARGETS
  video_publisher
  lane_perception
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
