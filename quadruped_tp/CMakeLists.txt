cmake_minimum_required(VERSION 3.5)
project(quadruped_tp)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(quadruped_interfaces REQUIRED)

add_subdirectory(lib/tinyspline)


add_executable(quadruped_tp_node src/quadruped_tp_node.cpp)
target_link_libraries(quadruped_tp_node tinysplinecxx)
ament_target_dependencies(quadruped_tp_node rclcpp geometry_msgs std_msgs quadruped_interfaces std_srvs)

install(TARGETS
  quadruped_tp_node
  DESTINATION lib/${PROJECT_NAME})

ament_package()
