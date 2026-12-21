cmake_minimum_required(VERSION 3.8)
project(robot_arm_kinematics_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(angles REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(inverse_kinematics_node src/inverse_kinematics_node.cpp)
target_include_directories(inverse_kinematics_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(inverse_kinematics_node angles rclcpp std_msgs)

add_executable(forward_kinematics_node src/forward_kinematics_node.cpp)
target_include_directories(forward_kinematics_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(forward_kinematics_node rclcpp std_msgs)

install(TARGETS
  inverse_kinematics_node
  forward_kinematics_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
