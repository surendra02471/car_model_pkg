cmake_minimum_required(VERSION 3.8)
project(car_model_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(urdf REQUIRED)
find_package(xacro REQUIRED)
find_package(robot_state_publisher REQUIRED)

add_executable(car_node src/car_node.cpp)
add_executable(controller_node src/controller_node.cpp)
ament_target_dependencies(car_node rclcpp std_msgs)
ament_target_dependencies(controller_node rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs tf2 tf2_ros)


install(TARGETS
  car_node
  controller_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY 
  launch 
  config 
  urdf 
  worlds
  DESTINATION share/${PROJECT_NAME}/
)
# Install behavior tree files
install(DIRECTORY config/behavior_trees
  DESTINATION share/${PROJECT_NAME}/config
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()