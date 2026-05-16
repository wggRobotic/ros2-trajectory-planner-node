cmake_minimum_required(VERSION 3.5)
project(quadruped_tp)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(quadruped_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2_eigen REQUIRED)


file(GLOB_RECURSE src src/*.cpp)
add_executable(quadruped_tp_node ${src})
ament_target_dependencies(quadruped_tp_node rclcpp geometry_msgs std_msgs quadruped_interfaces trajectory_msgs std_srvs tf2_eigen)
target_link_libraries(quadruped_tp_node Eigen3::Eigen)
target_include_directories(quadruped_tp_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

install(DIRECTORY include/
  DESTINATION include)

install(TARGETS
  quadruped_tp_node
  DESTINATION lib/${PROJECT_NAME})

ament_package()
