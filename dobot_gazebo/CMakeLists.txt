cmake_minimum_required(VERSION 3.5)
project(dobot_gazebo)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
# Gazebo Harmonic (gz-transport 13, gz-msgs 10) through the ROS 2 Jazzy vendor packages.
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# Gazebo -> ROS /clock at a fixed rate of sim time (see source).
add_executable(clock_bridge src/clock_bridge.cpp)
target_link_libraries(clock_bridge
  rclcpp::rclcpp
  ${rosgraph_msgs_TARGETS}
  gz-transport::core
  gz-msgs::core
)
install(TARGETS clock_bridge RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)
install(DIRECTORY worlds
  DESTINATION share/${PROJECT_NAME}
)
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)
ament_package()
