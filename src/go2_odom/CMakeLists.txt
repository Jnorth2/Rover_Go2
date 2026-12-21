cmake_minimum_required(VERSION 3.8)
project(go2_odom)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)   # optimized unless asked otherwise
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

# C++ covariance nodes used by odom.launch.py. They handle every IMU and odometry
# message from the Go2; the Python versions in scripts/ do the same but cost far
# more CPU and are kept only as a fallback.
add_executable(imu_covariance_node src/imu_covariance_node.cpp)
target_link_libraries(imu_covariance_node PUBLIC
  rclcpp::rclcpp ${sensor_msgs_TARGETS})
target_compile_features(imu_covariance_node PUBLIC cxx_std_17)

add_executable(odom_covariance_node src/odom_covariance_node.cpp)
target_link_libraries(odom_covariance_node PUBLIC
  rclcpp::rclcpp ${nav_msgs_TARGETS})
target_compile_features(odom_covariance_node PUBLIC cxx_std_17)

install(TARGETS imu_covariance_node odom_covariance_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/imu_covariance_node.py
  scripts/odom_covariance_node.py
  scripts/gps_base_node.py
  scripts/gps_fix_filter_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
