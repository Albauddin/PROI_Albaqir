cmake_minimum_required(VERSION 3.8)
project(sensor_models)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)

find_package(geometry_msgs REQUIRED)

# Wheel odometry node
add_executable(wheel_odometry_node
  src/wheel_odometry_node.cpp
)

target_include_directories(wheel_odometry_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

ament_target_dependencies(wheel_odometry_node
  rclcpp
  sensor_msgs
  std_srvs
  nav_msgs
  tf2
  tf2_geometry_msgs
)

install(TARGETS
  wheel_odometry_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_wheel_odometry
    test/test_wheel_odometry.cpp
  )

  target_include_directories(test_wheel_odometry PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )

  ament_add_gtest(
    test_lidar_observation
    test/test_lidar_observation.cpp
  )

  target_include_directories(
    test_lidar_observation PRIVATE include
  )


  ament_add_gtest(test_icp
    test/test_icp.cpp
  )

  target_include_directories(test_icp PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )

  target_link_libraries(test_icp
    Eigen3::Eigen
  )

  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()


# LiDAR observation node
add_executable(lidar_observation_node
  src/lidar_observation_node.cpp
)

target_include_directories(lidar_observation_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

ament_target_dependencies(lidar_observation_node
  geometry_msgs
  rclcpp
  sensor_msgs
  nav_msgs
  tf2
  tf2_ros
)

target_link_libraries(lidar_observation_node
  Eigen3::Eigen
)

install(TARGETS
  lidar_observation_node
  DESTINATION lib/${PROJECT_NAME}
)


ament_package()
